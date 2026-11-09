/*
 * This file was originally part of Black Magic Debug project.
 *
 * Modified for MioLink project.
 *
 * Copyright (C) 2011  Black Sphere Technologies Ltd.
 * Written by Gareth McMullin <gareth@blacksphere.co.nz>
 * Modified by Dmitry Rezvanov <dmitry.rezvanov@yandex.ru>
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

/**********************************************************************************************************************
 * Private Includes
 **********************************************************************************************************************/

#include "general.h"

#include "hardware/gpio.h"
#include "hardware/timer.h"
#include "hardware/watchdog.h"
#include "pico/bootrom.h"

#if defined(PICO_CYW43_SUPPORTED)
#include "pico/cyw43_arch.h"
#include "pico/async_context.h"
#endif

#include "platform.h"
#include "platform_timing.h"

#include "FreeRTOS.h"
#include "task.h"

#include "tap_pio.h"
#include "morse.h"
#include "serialno.h"

/**********************************************************************************************************************
 * Private Functions Prototypes
 **********************************************************************************************************************/

#if defined(PICO_CYW43_SUPPORTED)
/**
 * \brief async_context worker body: applies the last requested Pico W LED state from the CYW43 task.
 *
 * \param[in] context Owning async context (unused).
 * \param[in] worker  Worker descriptor (unused).
 */
static void platform_wifi_led_worker_fn(async_context_t *context, async_when_pending_worker_t *worker);

/**
 * \brief Queue a Pico W LED change without blocking the caller.
 *
 * \c cyw43_arch_gpio_put is an SPI transaction under the CYW43 lock; the GDB task toggles the
 * idle LED twice per packet and the timer task toggles it while running, so the state is only
 * recorded here and applied later by \ref platform_wifi_led_worker_fn in the CYW43 task.
 *
 * \param[in] state Requested LED level.
 */
static void platform_wifi_led_request(bool state);
#endif

/**********************************************************************************************************************
 * Private Data
 **********************************************************************************************************************/

static bool idle_state = false; /**< Cached idle-LED state used to drive Pico W virtual LED through CYW43. */

/**
 * \brief Per-writer serial activity; see \ref platform_set_serial_activity.
 */
static volatile bool s_serial_activity[PLATFORM_SERIAL_SOURCE_COUNT] = {false};

#if defined(PICO_CYW43_SUPPORTED)
static volatile bool s_wifi_led_state = false; /**< Last LED level requested for the Pico W CYW43 LED. */

/**
 * \brief "When pending" worker that applies \ref s_wifi_led_state; registered once in \ref platform_init.
 */
static async_when_pending_worker_t s_wifi_led_worker = {.do_work = platform_wifi_led_worker_fn};
#endif

/**********************************************************************************************************************
 * Private Functions
 **********************************************************************************************************************/

#if defined(PICO_CYW43_SUPPORTED)
static void platform_wifi_led_worker_fn(async_context_t *context, async_when_pending_worker_t *worker)
{
    (void)context;
    (void)worker;

    cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, s_wifi_led_state);
}

static void platform_wifi_led_request(const bool state)
{
    s_wifi_led_state = state;

    async_context_t *const context = cyw43_arch_async_context();
    if ((context != NULL) && (platform_cyw43_is_ready())) {
        async_context_set_work_pending(context, &s_wifi_led_worker);
    }
}
#endif

/**********************************************************************************************************************
 * Public Functions
 **********************************************************************************************************************/

/**
 * \brief Pico SDK panic replacement (\c PICO_PANIC_FUNCTION): breaks under a debugger in Debug, reboots in Release.
 *
 * The probe has no console for the message, and a stopped core leaves USB enumerated on a dead probe with core 0 still
 * feeding the watchdog, so a Release build resets the whole chip right away.
 *
 * \param[in] fmt printf-style message (unused).
 */
void __attribute__((noreturn)) miolink_panic(const char *fmt, ...)
{
    (void)fmt;

#if ENABLE_DEBUG == 1
    __breakpoint();
#else
    watchdog_reboot(0, 0, 0);
#endif

    while (1) {
        tight_loop_contents();
    }
}

/**
 * \brief HardFault handler: sends faults on either core, including the \c configASSERT trap, to \ref miolink_panic.
 *
 * Replaces the SDK default, a bare \c bkpt that locks the faulting core up: on core 1 that would leave the GDB task
 * dead while the timer task on core 0 keeps feeding the watchdog.
 */
void isr_hardfault(void)
{
    miolink_panic(NULL);
}

/**
 * \brief FreeRTOS stack-overflow hook: stops the firmware through \c panic.
 *
 * Deliberately a \c panic and not an \c assert: Release builds compile \c assert out, and a
 * task that overflowed its stack has already corrupted memory, so continuing is never safe.
 *
 * \param[in] pxTask     Handle of the offending task (unused).
 * \param[in] pcTaskName Name of the offending task.
 */
void vApplicationStackOverflowHook(TaskHandle_t pxTask, char *pcTaskName)
{
    (void)pxTask;

    panic("Stack overflow in task %s", pcTaskName);
}

/**
 * \brief FreeRTOS malloc-failed hook: stops the firmware through \c panic instead of letting a NULL handle propagate.
 */
void vApplicationMallocFailedHook(void)
{
    panic("FreeRTOS heap exhausted");
}

void platform_set_idle_state(const bool state)
{
    const platform_led_pins_t *p_pins = platform_get_led_pins();
    if (p_pins != NULL) {
        if (p_pins->act != PIN_NOT_CONNECTED) {
            gpio_put(p_pins->act, state);
        }
#if defined(PICO_CYW43_SUPPORTED)
        else if (platform_hwtype() == PLATFORM_DEVICE_TYPE_PICO_W) {
            if (idle_state != state) {
                platform_wifi_led_request(state);
            }
        }
#endif
    }

    idle_state = state;
}

void platform_toggle_idle_state(void)
{
    const platform_led_pins_t *p_pins = platform_get_led_pins();
    idle_state = !idle_state;

    if (p_pins != NULL) {
        if (p_pins->act != PIN_NOT_CONNECTED) {
            gpio_xor_mask(1UL << p_pins->act);
        }
#if defined(PICO_CYW43_SUPPORTED)
        else if (platform_hwtype() == PLATFORM_DEVICE_TYPE_PICO_W) {
            platform_wifi_led_request(idle_state);
        }
#endif
    }
}

void platform_set_error_state(const bool state)
{
    const platform_led_pins_t *p_pins = platform_get_led_pins();

    if ((p_pins != NULL) && (p_pins->err != PIN_NOT_CONNECTED)) {
        gpio_put(p_pins->err, state);
    }
}

void platform_set_serial_activity(const platform_serial_source_t source, const bool state)
{
    if (source >= PLATFORM_SERIAL_SOURCE_COUNT) {
        return;
    }

    s_serial_activity[source] = state;

    bool any_active = false;
    for (size_t i = 0; i < PLATFORM_SERIAL_SOURCE_COUNT; i++) {
        any_active = ((any_active) || (s_serial_activity[i]));
    }

    const platform_led_pins_t *p_pins = platform_get_led_pins();

    if ((p_pins != NULL) && (p_pins->ser != PIN_NOT_CONNECTED)) {
        gpio_put(p_pins->ser, any_active);
    }
}

/**
 * \brief Detect board, configure LEDs and target reset GPIO, then start VTref + timing helpers.
 */
void platform_init(void)
{
    /* Reserve the TAP's PIO block before any other PIO user (CYW43 on Pico W) picks a machine. */
    tap_pio_claim_block(TAP_PIO_SWD);
    tap_pio_claim_block(TAP_PIO_JTAG);

    platform_update_hwtype();
    assert(platform_hwtype() != PLATFORM_DEVICE_TYPE_NOT_SET);

#if defined(PICO_CYW43_SUPPORTED)
    if ((platform_hwtype() == PLATFORM_DEVICE_TYPE_PICO_W) && (platform_cyw43_is_ready())) {
        async_context_add_when_pending_worker(cyw43_arch_async_context(), &s_wifi_led_worker);
    }
#endif

    platform_make_board_ident();
    read_serial_number();

    /* An unidentified board keeps running so USB and the monitor commands stay reachable for
     * diagnosis, but every pin reads as PIN_NOT_CONNECTED, so nothing below drives a GPIO. The
     * pattern is sticky: USB state changes only replace the "NO USB HOST." message. */
    if (platform_board_is_identified() == false) {
        morse("UNKNOWN HARDWARE", true);
    }

    const platform_led_pins_t *led_pins = platform_get_led_pins();
    assert(led_pins != NULL);

    if (led_pins->act != PIN_NOT_CONNECTED) {
        gpio_init(led_pins->act);
        gpio_set_dir(led_pins->act, GPIO_OUT);
        gpio_put(led_pins->act, false);
    }

    if (led_pins->ser != PIN_NOT_CONNECTED) {
        gpio_init(led_pins->ser);
        gpio_set_dir(led_pins->ser, GPIO_OUT);
        gpio_put(led_pins->ser, false);
    }

    if (led_pins->err != PIN_NOT_CONNECTED) {
        gpio_init(led_pins->err);
        gpio_set_dir(led_pins->err, GPIO_OUT);
        gpio_put(led_pins->err, false);
    }

    const platform_target_pins_t *target_pins = platform_get_target_pins();
    assert(target_pins != NULL);

    if (target_pins->reset != PIN_NOT_CONNECTED) {
        gpio_init(target_pins->reset);
        gpio_set_dir(target_pins->reset, GPIO_OUT);
        gpio_put(target_pins->reset, !target_pins->reset_state);
    }

    platform_vtref_init();
    platform_timing_init();

    platform_max_frequency_set(PLATFORM_DEFAULT_FREQUENCY);
}

/**
 * \brief Drive nRST. Assertion holds the target in reset for 10 ms before returning.
 *
 * \param[in] assert_reset \c true to assert reset; \c false to release.
 */
void platform_nrst_set_val(bool assert_reset)
{
    const platform_target_pins_t *target_pins = platform_get_target_pins();
    assert(target_pins != NULL);

    if (target_pins->reset != PIN_NOT_CONNECTED) {
        if (assert_reset) {
            gpio_put(target_pins->reset, target_pins->reset_state);
            platform_delay(10);
        } else {
            gpio_put(target_pins->reset, !target_pins->reset_state);
        }
    }
}

/**
 * \brief Read the current nRST state.
 *
 * \return \c true if reset is currently asserted, accounting for active-low/active-high boards.
 */
bool platform_nrst_get_val(void)
{
    const platform_target_pins_t *target_pins = platform_get_target_pins();
    assert(target_pins != NULL);

    if (target_pins->reset != PIN_NOT_CONNECTED) {
        return gpio_get(target_pins->reset) == target_pins->reset_state;
    }

    return false;
}

/**
 * \brief Enable / disable the target clock output. No-op on this platform; clock is always driven.
 *
 * \param[in] enable Ignored.
 */
void platform_target_clk_output_enable(bool enable)
{
    (void)enable;
}

/**
 * \brief SPI bus initialise stub. Returns failure since no SPI bus is wired on this platform.
 *
 * \param[in] bus Bus id (ignored).
 * \return Always \c false.
 */
bool platform_spi_init(const spi_bus_e bus)
{
    (void)bus;
    return false;
}

/**
 * \brief SPI bus deinitialise stub.
 *
 * \param[in] bus Bus id (ignored).
 * \return Always \c false.
 */
bool platform_spi_deinit(const spi_bus_e bus)
{
    (void)bus;
    return false;
}

/**
 * \brief SPI chip-select stub.
 *
 * \param[in] device_select Device identifier (ignored).
 * \return Always \c false.
 */
bool platform_spi_chip_select(const uint8_t device_select)
{
    (void)device_select;
    return false;
}

/**
 * \brief SPI transfer stub: echoes the request byte unchanged.
 *
 * \param[in] bus   Bus id (ignored).
 * \param[in] value Byte to send.
 * \return The same byte.
 */
uint8_t platform_spi_xfer(const spi_bus_e bus, const uint8_t value)
{
    (void)bus;
    return value;
}

#if defined(ENABLE_SEGGER_SYSVIEW)
/**
 * \brief SystemView timestamp source: free-running microseconds from the RP2040 timer.
 *
 * \return Current value of the 32-bit microsecond counter.
 */
uint32_t SEGGER_SYSVIEW_X_GetTimestamp(void)
{
    return time_us_32();
}
#endif

/**
 * \brief DFU runtime callback: light the err/act LED as a "rebooted into bootloader" cue, then reset to BOOTSEL.
 */
void tud_dfu_runtime_reboot_to_dfu_cb(void)
{
    const platform_led_pins_t *p_pins = platform_get_led_pins();
    uint32_t pin_mask = 0;

    if (p_pins != NULL) {
        if (p_pins->err == PIN_NOT_CONNECTED) {
            if (p_pins->act != PIN_NOT_CONNECTED) {
                pin_mask |= (1UL << p_pins->act);
            }
        } else {
            pin_mask |= (1UL << p_pins->err);
        }
    }

    /* The bootrom reboots through the watchdog after a short delay, and BOOTSEL must survive a long UF2 copy, so the
     * application timer must not feed it again: masking this core keeps the timer task, pinned here, off the CPU. */
    taskENTER_CRITICAL();
    watchdog_disable();

    /* Error pin is used as boot activity pin, enable all boot modes */
    reset_usb_boot(pin_mask, 0);
}
