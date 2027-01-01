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
#include "hardware/resets.h"
#include "hardware/sync.h"
#include "hardware/timer.h"
#include "hardware/watchdog.h"
#include "pico/bootrom.h"
#include "pico/multicore.h"

#if defined(MIOLINK_CYW43_DRIVER) && (MIOLINK_CYW43_DRIVER == 1)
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

#include <assert.h>

/**********************************************************************************************************************
 * Private Definitions
 **********************************************************************************************************************/

#if defined(PICO_RP2350)
#define ARM_COREDEBUG_DHCSR_ADDR    (0xE000EDF0U) /**< ARMv8-M Debug Halting Control and Status Register. */
#define ARM_COREDEBUG_C_DEBUGEN_BIT (1UL << 0U)   /**< Halting debug enabled by an attached external debugger. */
#endif

#if (ENABLE_DEBUG == 1) && defined(PICO_RP2040)
#define MIOLINK_PANIC_DEBUG_REBOOT_MS (100U) /**< Watchdog fallback timeout when RP2040 faults without a debugger. */
#endif

/**********************************************************************************************************************
 * Private Data
 **********************************************************************************************************************/

static volatile bool s_panic_halted = false; /**< Set by \ref miolink_panic so core 0 stops feeding the watchdog. */
static bool idle_state = false; /**< Cached idle-LED state used to drive Pico W virtual LED through CYW43. */

/**
 * \brief Per-writer serial activity; see \ref platform_set_serial_activity.
 */
static volatile bool s_serial_activity[PLATFORM_SERIAL_SOURCE_COUNT] = {false};

static int32_t s_ser_led_pin = PIN_NOT_CONNECTED; /**< Cached SER LED GPIO for RAM/ISR-safe updates. */
static spin_lock_t *s_ser_led_lock = NULL;        /**< Hardware spinlock guarding \ref s_serial_activity. */
#if defined(PLATFORM_HAS_POWER_SWITCH)
static uint8_t s_tpwr_enable_pin = PIN_NOT_CONNECTED; /**< Cached TPWR enable GPIO for RAM-safe panic shutdown. */
#endif

#if defined(MIOLINK_CYW43_DRIVER) && (MIOLINK_CYW43_DRIVER == 1)
static volatile bool s_wifi_led_state = false; /**< Last LED level requested for the Pico W CYW43 LED. */
#endif

/**********************************************************************************************************************
 * Private Functions Prototypes
 **********************************************************************************************************************/

#if defined(MIOLINK_CYW43_DRIVER) && (MIOLINK_CYW43_DRIVER == 1)
/**
 * \brief async_context worker body: applies the last requested Pico W LED state from the CYW43 task.
 *
 * \param[in] context Owning async context (unused).
 * \param[in] worker  Worker descriptor (unused).
 */
static void platform_wifi_led_worker_fn(async_context_t *context, async_when_pending_worker_t *worker);

/**
 * \brief Notify the CYW43 async_context worker that \ref s_wifi_led_state changed.
 *
 * \c cyw43_arch_gpio_put is an SPI transaction under the CYW43 lock; the GDB task toggles the
 * idle LED twice per packet and the timer task toggles it while running, so the state is
 * recorded under \c portENTER_CRITICAL() and applied asynchronously by \ref platform_wifi_led_worker_fn.
 */
static void platform_wifi_led_notify(void);

/**
 * \brief "When pending" worker that applies \ref s_wifi_led_state; registered once in \ref platform_init.
 */
static async_when_pending_worker_t s_wifi_led_worker = {.do_work = platform_wifi_led_worker_fn};
#endif

/**
 * \brief Put the nRST GPIO into its asserted or released state.
 *
 * With \c reset_state set the pin drives a transistor stage and stays a push-pull output. Otherwise it is the
 * target's nRST line itself and works as open drain: held high it would override the target's own reset sources.
 *
 * \param[in] target_pins  Active pin map; its \c reset pin must be connected.
 * \param[in] assert_reset \c true to assert reset, \c false to release it.
 */
static void platform_nrst_drive(const platform_target_pins_t *target_pins, bool assert_reset);

/**********************************************************************************************************************
 * Private Functions
 **********************************************************************************************************************/

#if defined(MIOLINK_CYW43_DRIVER) && (MIOLINK_CYW43_DRIVER == 1)
static void platform_wifi_led_worker_fn(async_context_t *context, async_when_pending_worker_t *worker)
{
    (void)context;
    (void)worker;

    cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, s_wifi_led_state);
}

static void platform_wifi_led_notify(void)
{
    async_context_t *const context = cyw43_arch_async_context();
    if ((context != NULL) && (platform_cyw43_is_ready())) {
        async_context_set_work_pending(context, &s_wifi_led_worker);
    }
}
#endif

static void platform_nrst_drive(const platform_target_pins_t *const target_pins, const bool assert_reset)
{
    if (target_pins->reset_state) {
        gpio_put(target_pins->reset, assert_reset);
        gpio_set_dir(target_pins->reset, GPIO_OUT);
    } else {
        /* The output latch stays low and only the direction changes, so the pin never drives the line high. */
        gpio_put(target_pins->reset, false);
        gpio_set_dir(target_pins->reset, assert_reset ? GPIO_OUT : GPIO_IN);
    }
}

/**********************************************************************************************************************
 * Public Functions
 **********************************************************************************************************************/

bool platform_is_panic_halted(void)
{
    return s_panic_halted;
}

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

    (void)save_and_disable_interrupts();
    s_panic_halted = true;
    __dmb();

#if defined(PLATFORM_HAS_POWER_SWITCH)
    /* Drop target power immediately before halting or rebooting on a fault (RAM-cached pin for isr_hardfault). */
    if (s_tpwr_enable_pin != PIN_NOT_CONNECTED) {
        /* SIO may still be written by an in-flight command on the other core. Keep the pad low until reset.
         * TPWR always uses normal OUTOVER. The atomic SET alias is idempotent if both cores panic. */
        hw_set_bits(&io_bank0_hw->io[s_tpwr_enable_pin].ctrl,
            IO_BANK0_GPIO0_CTRL_OUTOVER_VALUE_LOW << IO_BANK0_GPIO0_CTRL_OUTOVER_LSB);
        gpio_put(s_tpwr_enable_pin, false);
    }
#endif

#if (ENABLE_DEBUG == 1)
#if defined(PICO_RP2350)
    const uint32_t dhcsr = *(const volatile uint32_t *)ARM_COREDEBUG_DHCSR_ADDR;
    if ((dhcsr & ARM_COREDEBUG_C_DEBUGEN_BIT) != 0U) {
        __breakpoint();
    } else {
        watchdog_reboot(0U, 0U, 0U);
    }
#else
    /* ARMv6-M (Cortex-M0+) forbids CPU reads of DHCSR (always reads 0). Arm a short watchdog
     * with pause_on_debug=true before BKPT: an attached debugger halts here and freezes the
     * watchdog; without a debugger, non-HardFault callers escalate to isr_hardfault (which
     * sees s_panic_halted and reboots immediately), and HardFault callers lock up until the
     * watchdog resets the whole chip (core 0 stops feeding it via s_panic_halted). */
    watchdog_enable(MIOLINK_PANIC_DEBUG_REBOOT_MS, true);
    __breakpoint();
#endif
#else
    watchdog_reboot(0U, 0U, 0U);
#endif

    while (1) {
        tight_loop_contents();
    }
}

/**
 * \brief Standard C assertion hook replacement: routes Debug \c assert() through \ref miolink_panic.
 *
 * Prevents Pico SDK's weak \c __assert_func() from calling Core 1-only newlib stdio (\c weak_raw_printf)
 * on Core 0 or inside ISRs, and guarantees target power is dropped and the probe halts/reboots cleanly.
 *
 * \param[in] file       Source file name (unused).
 * \param[in] line       Line number (unused).
 * \param[in] func       Function name (unused).
 * \param[in] failedexpr Failed assertion expression (unused).
 */
void __attribute__((noreturn)) __assert_func(
    const char *const file, const int line, const char *const func, const char *const failedexpr)
{
    (void)file;
    (void)line;
    (void)func;
    (void)failedexpr;

    miolink_panic(NULL);
}

/**
 * \brief HardFault handler: sends faults on either core, including the \c configASSERT trap, to \ref miolink_panic.
 *
 * Replaces the SDK default, a bare \c bkpt that locks the faulting core up: on core 1 that would leave the GDB task
 * dead while the timer task on core 0 keeps feeding the watchdog.
 */
void isr_hardfault(void)
{
#if (ENABLE_DEBUG == 1) && defined(PICO_RP2040)
    /* Escalated from miolink_panic()'s BKPT probe with no debugger attached: reboot at once. */
    if (s_panic_halted) {
        watchdog_reboot(0U, 0U, 0U);
        while (1) {
            tight_loop_contents();
        }
    }
#endif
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
    const platform_led_pins_t *const p_pins = platform_get_led_pins();
#if defined(MIOLINK_CYW43_DRIVER) && (MIOLINK_CYW43_DRIVER == 1)
    bool need_wifi_update = false;
#endif

    portENTER_CRITICAL();
    const bool changed = (idle_state != state);
    idle_state = state;

    if (p_pins != NULL) {
        if (p_pins->act != PIN_NOT_CONNECTED) {
            gpio_put(p_pins->act, state);
        }
#if defined(MIOLINK_CYW43_DRIVER) && (MIOLINK_CYW43_DRIVER == 1)
        else if ((platform_hwtype() == PLATFORM_DEVICE_TYPE_PICO_W) && (changed)) {
            s_wifi_led_state = state;
            need_wifi_update = true;
        }
#endif
    }
    portEXIT_CRITICAL();

#if defined(MIOLINK_CYW43_DRIVER) && (MIOLINK_CYW43_DRIVER == 1)
    if (need_wifi_update) {
        platform_wifi_led_notify();
    }
#else
    (void)changed;
#endif
}

void platform_toggle_idle_state(void)
{
    const platform_led_pins_t *const p_pins = platform_get_led_pins();
#if defined(MIOLINK_CYW43_DRIVER) && (MIOLINK_CYW43_DRIVER == 1)
    bool need_wifi_update = false;
#endif

    portENTER_CRITICAL();
    idle_state = !idle_state;
    const bool new_state = idle_state;

    if (p_pins != NULL) {
        if (p_pins->act != PIN_NOT_CONNECTED) {
            gpio_put(p_pins->act, new_state);
        }
#if defined(MIOLINK_CYW43_DRIVER) && (MIOLINK_CYW43_DRIVER == 1)
        else if (platform_hwtype() == PLATFORM_DEVICE_TYPE_PICO_W) {
            s_wifi_led_state = new_state;
            need_wifi_update = true;
        }
#endif
    }
    portEXIT_CRITICAL();

#if defined(MIOLINK_CYW43_DRIVER) && (MIOLINK_CYW43_DRIVER == 1)
    if (need_wifi_update) {
        platform_wifi_led_notify();
    }
#endif
}

void platform_set_error_state(const bool state)
{
    const platform_led_pins_t *p_pins = platform_get_led_pins();

    if ((p_pins != NULL) && (p_pins->err != PIN_NOT_CONNECTED)) {
        gpio_put(p_pins->err, state);
    }
}

void __not_in_flash_func(platform_set_serial_activity)(const platform_serial_source_t source, const bool state)
{
    if ((source >= PLATFORM_SERIAL_SOURCE_COUNT) || (s_ser_led_lock == NULL)) {
        return;
    }

    const uint32_t irq_state = spin_lock_blocking(s_ser_led_lock);
    s_serial_activity[source] = state;

    bool any_active = false;
    for (size_t i = 0U; i < PLATFORM_SERIAL_SOURCE_COUNT; i++) {
        any_active = ((any_active) || (s_serial_activity[i]));
    }

    if (s_ser_led_pin != PIN_NOT_CONNECTED) {
        gpio_put((uint)s_ser_led_pin, any_active);
    }
    spin_unlock(s_ser_led_lock, irq_state);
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

#if defined(MIOLINK_CYW43_DRIVER) && (MIOLINK_CYW43_DRIVER == 1)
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

    s_ser_led_lock = spin_lock_init(spin_lock_claim_unused(true));
    s_ser_led_pin = led_pins->ser;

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
        if (target_pins->reset_state == false) {
            /* Released level of the open-drain line; the pad default is a pull-down. */
            gpio_set_pulls(target_pins->reset, true, false);
        }
        platform_nrst_drive(target_pins, false);
    }

    /* Replace the RP2040/RP2350 power-on pull-down on TDI/TDO and main UART TX/RX with weak pull-ups
     * so the 74LVC2T45DC A->B buffers on MioLink/MioLink_Pico hold idle TX lines HIGH instead of
     * driving a continuous low (UART break) when unbound or switched between MAIN and TDI/TDO. */
    if (target_pins->tdi != PIN_NOT_CONNECTED) {
        gpio_init(target_pins->tdi);
        gpio_set_pulls(target_pins->tdi, true, false);
    }
    if (target_pins->tdo != PIN_NOT_CONNECTED) {
        gpio_init(target_pins->tdo);
        gpio_set_pulls(target_pins->tdo, true, false);
    }
    if (target_pins->uart_tx != PIN_NOT_CONNECTED) {
        gpio_init(target_pins->uart_tx);
        gpio_set_pulls(target_pins->uart_tx, true, false);
    }
    if (target_pins->uart_rx != PIN_NOT_CONNECTED) {
        gpio_init(target_pins->uart_rx);
        gpio_set_pulls(target_pins->uart_rx, true, false);
    }

    platform_vtref_init();
#if defined(PLATFORM_HAS_POWER_SWITCH)
    const platform_vtref_info_t *const p_vtref_info = platform_get_vtref_info();
    s_tpwr_enable_pin = (p_vtref_info != NULL) ? p_vtref_info->enable_pin : PIN_NOT_CONNECTED;
#endif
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
        platform_nrst_drive(target_pins, assert_reset);
        if (assert_reset) {
            platform_delay(10);
        }
    }
}

/**
 * \brief Read the current nRST state.
 *
 * On boards that wire the GPIO straight to the target this is the level of the line itself, so it also reports a
 * reset held by the target or by a reset button.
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
 * \brief SPI transfer stub: reads back an idle bus (all ones), as an unpopulated flash footprint would.
 *
 * Upstream \c onboard_flash_scan ignores the \ref platform_spi_init result and only rejects a JEDEC ID of 0xFF,
 * so an echoing stub made \c monitor \c spi_scan report a non-existent "Onboard SPI Flash" target.
 *
 * \param[in] bus   Bus id (ignored).
 * \param[in] value Byte to send (ignored).
 * \return Always \c 0xFF.
 */
uint8_t platform_spi_xfer(const spi_bus_e bus, const uint8_t value)
{
    (void)bus;
    (void)value;
    return 0xFFU;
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

void platform_dfu_reboot_now(void)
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

    /* Park core 1 and halt DMA/ADC/PIO/UART before releasing target lines and entering the ROM
     * bootloader: on RP2040 reset_usb_boot() runs in place without a chip reset and keeps GPIO
     * latches intact while stopping the TPWR fault supervision timer, and an in-flight GDB command
     * on core 1 must not re-drive nRST or TPWR after they are released. */
    (void)save_and_disable_interrupts();
    multicore_reset_core1();
#if defined(PLATFORM_HAS_POWER_SWITCH)
    const platform_vtref_info_t *const p_vtref_info = platform_get_vtref_info();
    if ((p_vtref_info != NULL) && (p_vtref_info->enable_pin != PIN_NOT_CONNECTED)) {
        gpio_put(p_vtref_info->enable_pin, false);
    }
#endif
    const platform_target_pins_t *const target_pins = platform_get_target_pins();
    if ((target_pins != NULL) && (target_pins->reset != PIN_NOT_CONNECTED)) {
        platform_nrst_drive(target_pins, false);
    }
    uint32_t reset_mask = (RESETS_RESET_DMA_BITS | RESETS_RESET_ADC_BITS | RESETS_RESET_PIO0_BITS |
        RESETS_RESET_PIO1_BITS | RESETS_RESET_UART0_BITS | RESETS_RESET_UART1_BITS);
#if defined(RESETS_RESET_PIO2_BITS)
    reset_mask |= RESETS_RESET_PIO2_BITS;
#endif
    reset_block(reset_mask);
    watchdog_disable();

    /* Error pin is used as boot activity pin, enable all boot modes */
    reset_usb_boot(pin_mask, 0);
}

/**
 * \brief DFU runtime callback: defer BOOTSEL entry briefly so TinyUSB completes the EP0 status stage.
 */
void tud_dfu_runtime_reboot_to_dfu_cb(void)
{
    platform_timing_schedule_dfu_reboot();
}
