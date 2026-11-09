/*
 * This file was originally part of Black Magic Debug project.
 *
 * Modified for MioLink project.
 *
 * Copyright (C) 2015 Gareth McMullin <gareth@blacksphere.co.nz>
 * Copyright (C) 2023 1BitSquared <info@1bitsquared.com>
 * Modified by Rachel Mant <git@dragonmux.network>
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

#include "hardware/pio.h"
#include "hardware/clocks.h"
#include "hardware/watchdog.h"
#include "pico/time.h"

#include "platform.h"
#include "platform_timing.h"

#include "FreeRTOS.h"
#include "timers.h"

#include "tap_pio.h"
#include "usb.h"
#include "morse.h"

/**********************************************************************************************************************
 * Private Definitions
 **********************************************************************************************************************/

/**
 * \brief TPWR / VTref health check period, in application-timer callbacks.
 *
 * One callback is \c SYSTICKMS rounded up to whole FreeRTOS ticks, so the real period is
 * \c 3 * SYSTICKMS only at tick rates where \c SYSTICKMS is a whole number of ticks.
 */
#define TPWR_CHECK_PERIOD_TICKS (3)
#define TPWR_FAULT_STREAK_LIMIT (5) /**< Consecutive VTref fault observations required to trip TPWR shutdown. */

/**
 * \brief Hardware watchdog timeout, in milliseconds.
 *
 * Fed by the application timer, which runs in the highest-priority task on core 0, so expiry means core 0 stopped
 * scheduling. Core 1 cannot be covered this way: the GDB task may legitimately stay busy or blocked for a long time.
 */
#define PLATFORM_WATCHDOG_TIMEOUT_MS (2000U)

/**********************************************************************************************************************
 * Public Data
 **********************************************************************************************************************/

bool running_status = false; /**< Whether a target is currently being driven by GDB. */

/**********************************************************************************************************************
 * Private Data
 **********************************************************************************************************************/

static size_t morse_tick = 0; /**< Tick counter to time morse status updates. */

/**
 * \brief USB status morse message; compared by address so only this message is replaced by USB state changes.
 */
static const char s_morse_no_usb_host[] = "NO USB HOST.";

#if defined(PLATFORM_HAS_POWER_SWITCH)
/**
 * \brief Sticky TPWR fault pattern; cleared by \ref platform_tpwr_error_clear when power is re-enabled.
 */
static const char s_morse_tpwr_error[] = "TPWR ERROR";
#endif

#if defined(PLATFORM_HAS_POWER_SWITCH)
/**
 * \brief Sub-tick counter pacing the periodic VTref health check; wraps at \c TPWR_CHECK_PERIOD_TICKS.
 */
static uint8_t tpwr_check_period_ticks = 0;

/**
 * \brief Consecutive VTref fault observations; triggers TPWR shutdown when above \c TPWR_FAULT_STREAK_LIMIT.
 */
static uint8_t tpwr_consecutive_faults = 0;
#endif

/**********************************************************************************************************************
 * Private Functions Prototypes
 **********************************************************************************************************************/

/**
 * \brief Pull pending USB configuration changes and emit / clear matching morse status messages.
 */
static void usb_config_morse_msg_update(void);

/**
 * \brief FreeRTOS software-timer callback: drives the morse status pattern and the VTref monitor.
 *
 * \param[in] xTimer Timer handle that fired (unused).
 */
static void timing_application_timer_cb(TimerHandle_t xTimer);

/**
 * \brief Compute the peripheral clock used to derive PIO state-machine dividers (\c clk_sys / 8).
 *
 * \return Peripheral clock frequency in Hz.
 */
static uint32_t platform_get_interface_periph_clk(void);

/**********************************************************************************************************************
 * Private Functions
 **********************************************************************************************************************/

static void usb_config_morse_msg_update(void)
{
    if (usb_config_is_updated() == false) {
        return;
    }

    /* Clear before sampling the state: an event landing after this point re-arms the latch and is handled on the
     * next callback, instead of being swallowed by a clear that follows the sample. */
    usb_config_clear_updated();

    /* Error patterns (TPWR ERROR, UNKNOWN HARDWARE, TARGET LOST.) are sticky: a USB
     * re-enumeration only sets or clears the USB status message itself. */
    if (usb_get_config() != USB_CONFIG_STATE_CONFIGURED) {
        if ((morse_msg == NULL) || (morse_msg == s_morse_no_usb_host)) {
            morse(s_morse_no_usb_host, true);
        }
    } else if (morse_msg == s_morse_no_usb_host) {
        morse(NULL, false);
    }
}

static void timing_application_timer_cb(TimerHandle_t xTimer)
{
    (void)xTimer;

    watchdog_update();

    if (morse_tick >= MORSECNT) {
        if (running_status) {
            platform_toggle_idle_state();
        }
        usb_config_morse_msg_update();
        SET_ERROR_STATE(morse_update());
        morse_tick = 0;
    } else {
        ++morse_tick;
    }

#if defined(PLATFORM_HAS_POWER_SWITCH)
    /* First check if target power is presently enabled */
    if (platform_target_get_power()) {
        /* Every TPWR_CHECK_PERIOD_TICKS callbacks, check the power fault pin */
        if (++tpwr_check_period_ticks == TPWR_CHECK_PERIOD_TICKS) {
            tpwr_check_period_ticks = 0;

            /* Now compare the reference against the known good range */
            if (platform_target_is_power_ok() == false) {
                tpwr_consecutive_faults++;
            } else if (tpwr_consecutive_faults) {
                tpwr_consecutive_faults--;
            }

            /* Something's wrong, and it is not a glitch, so turn tpwr off and set the morse blink pattern */
            if (tpwr_consecutive_faults >= TPWR_FAULT_STREAK_LIMIT) {
                tpwr_consecutive_faults = 0;

                platform_target_set_power(false);
                morse(s_morse_tpwr_error, true);
            }
        }
    } else {
        tpwr_check_period_ticks = 0;
    }
#endif
}

static uint32_t platform_get_interface_periph_clk(void)
{
    return clock_get_hz(clk_sys) / 8;
}

/**********************************************************************************************************************
 * Public Functions
 **********************************************************************************************************************/

#if defined(PLATFORM_HAS_POWER_SWITCH)
void platform_tpwr_error_clear(void)
{
    if (morse_msg == s_morse_tpwr_error) {
        morse(NULL, false);
    }
}
#endif

void platform_timing_init(void)
{
    TimerHandle_t application_timer =
        xTimerCreate("app_timer", PLATFORM_MS_TO_TICKS(SYSTICKMS), true, NULL, timing_application_timer_cb);
    if ((application_timer == NULL) || (xTimerStart(application_timer, 0) != pdPASS)) {
        /* Without this timer there is no morse output and no TPWR fault supervision. */
        panic("platform_timing: application timer");
    }

    /* Armed only now that its feeder exists. pause_on_debug keeps it quiet while the RP2040 sits under a debugger. */
    watchdog_enable(PLATFORM_WATCHDOG_TIMEOUT_MS, true);
}

/**
 * \brief Block the calling task for the requested number of milliseconds.
 *
 * \param[in] ms Number of milliseconds to wait.
 */
void platform_delay(uint32_t ms)
{
    vTaskDelay(PLATFORM_MS_TO_TICKS(ms));
}

/**
 * \brief Current free-running millisecond counter value.
 *
 * Derived from the RP2040 timer rather than from a tick-driven counter: the software timer that
 * used to advance it fires on a tick boundary, so at tick rates where SYSTICKMS is not a whole
 * number of ticks the counter gained up to 50%. This reading is 1 ms granular, which the Black
 * Magic \c platform_timeout_* helpers and the RTT retry loop rely on (the TAP watchdog uses
 * \c time_us_32 directly).
 *
 * \return Milliseconds since boot, wrapping every 2^32 ms; compare with modular arithmetic.
 */
uint32_t platform_time_ms(void)
{
    return (uint32_t)(time_us_64() / 1000U);
}

/**
 * \brief Program the SWD and JTAG PIO state machines to the closest divider for \a freq.
 *
 * Only the machines the TAP actually uses are touched; SWD and JTAG share one block, so this
 * is two or three divider writes, not one per machine per transport.
 *
 * \param[in] freq Requested interface frequency in Hz.
 */
void platform_max_frequency_set(uint32_t freq)
{
    const uint32_t periph_clk = platform_get_interface_periph_clk();

    tap_pio_set_sm_freq(TAP_PIO_SWD, TAP_PIO_SM_SWD, freq, periph_clk);
    tap_pio_set_sm_freq(TAP_PIO_JTAG, TAP_PIO_SM_JTAG_TDI_TDO_SEQ, freq, periph_clk);
    tap_pio_set_sm_freq(TAP_PIO_JTAG, TAP_PIO_SM_JTAG_TMS_SEQ, freq, periph_clk);
}

/**
 * \brief Effective interface frequency derived from the current PIO state-machine divider.
 *
 * Reads the divider register live so the reported value matches the rate actually generated
 * by the hardware after divider quantisation - not the value most recently requested via
 * \ref platform_max_frequency_set. SWD and JTAG share \c pio0 with identical dividers, so
 * \ref TAP_PIO_SM_SWD on \ref TAP_PIO_SWD is used as the canonical source.
 *
 * \return Frequency in Hz.
 */
uint32_t platform_max_frequency_get(void)
{
    return tap_pio_get_sm_freq(TAP_PIO_SWD, TAP_PIO_SM_SWD, platform_get_interface_periph_clk());
}

uint32_t platform_timeout_time_left(const platform_timeout_s *const timeout)
{
    /* Wrap-safe if timeout intervals are below 2^31 ms (~24.8 days). */
    const int32_t left = (int32_t)(timeout->time - platform_time_ms());
    return (left > 0) ? (uint32_t)left : 0U;
}
