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

/* This file provides the platform specific declarations for the native implementation. */

#ifndef MIOLINK_PLATFORM_H
#define MIOLINK_PLATFORM_H

/**********************************************************************************************************************
 * Public Includes
 **********************************************************************************************************************/

#include "platform_boards.h"
#include "platform_periph.h"
#include "platform_threads.h"
#include "usb.h"

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

/**********************************************************************************************************************
 * Public Definitions
 **********************************************************************************************************************/

#define TARGET_SWD_IDLE_CYCLES (8) /**< Minimum idle SWD clock cycles between transactions */
#if (TARGET_SWD_IDLE_CYCLES < 8) || (TARGET_SWD_IDLE_CYCLES > 31)
#error "TARGET_SWD_IDLE_CYCLES must be in the range 8..31"
#endif

/**
 * \brief Stringify the raw token \p macro without expanding it. Helper for \ref MACRO_VALUE_STR.
 *
 * \param[in] macro Token to stringify.
 */
#define MACRO_VALUE_STR_WRAP(macro) #macro

/**
 * \brief Stringify the expanded value of \p macro (two-level expansion: expand, then stringify).
 *
 * \param[in] macro Macro whose expanded value is converted to a string literal.
 */
#define MACRO_VALUE_STR(macro) MACRO_VALUE_STR_WRAP(macro)

#if ENABLE_DEBUG == 1
#define PLATFORM_HAS_DEBUG
#endif

#define PLATFORM_HAS_TRACESWO        /**< Platform has traceswo support. */
#define PLATFORM_HAS_CUSTOM_COMMANDS /**< Platform has custom commands support. */

#define MIOLINK_MONITOR_MAX_TOKENS (64U) /**< Patched BMP command parser capacity, including the command name. */

#if PLATFORM_IS_MIOLINK_BOARD
#define PLATFORM_HAS_POWER_SWITCH /**< Platform has power switch support */
#endif

#define GDB_ENDPOINT_NOTIF (0x04) /**< GDB CDC notification endpoint number; usb.c adds the IN bit */
#define GDB_ENDPOINT       (0x01) /**< GDB CDC bulk OUT/IN endpoint number; usb.c adds the IN bit */

#define SERIAL_ENDPOINT_NOTIF (0x05) /**< Target serial CDC notification endpoint number; usb.c adds the IN bit */
#define SERIAL_ENDPOINT       (0x02) /**< Target serial CDC bulk OUT/IN endpoint number; usb.c adds the IN bit */

#if defined(PLATFORM_HAS_TRACESWO)
#define PLATFORM_HAS_SWO                            /**< Enable SWO monitor commands in Black Magic. */
#define SWO_ENCODING_MANCHESTER (1)                 /**< Manchester encoding */
#define SWO_ENCODING_UART       (2)                 /**< UART encoding */
#define SWO_ENCODING            (SWO_ENCODING_UART) /**< Active SWO line code (NRZ UART on RP2040) */
#define SWO_ENDPOINT            (0x03)              /**< SWO stream endpoint number; usb.c adds the IN bit */
#endif

#if defined(ENABLE_RTT)
#define RTT_UP_BUF_SIZE   (1024U + 8U) /**< RTT target->host staging buffer (+8 B alignment/padding). */
#define RTT_DOWN_BUF_SIZE (2048U)      /**< RTT host->target ring buffer (matches CDC RX FIFO). */
#endif

/**
 * \brief Storage length (bytes) for the composite ASCII board identification string.
 *
 * Sized to \ref USB_STRING_DESCRIPTOR_MAX_CHARS payload bytes plus one slot for the NUL
 * written by \c snprintf: the iProduct USB string descriptor cannot carry more than
 * \ref USB_STRING_DESCRIPTOR_MAX_CHARS characters, so any ASCII payload past that limit
 * would be silently truncated by \c tud_descriptor_string_cb anyway.
 */
#define BOARD_IDENT_LENGTH (USB_STRING_DESCRIPTOR_MAX_CHARS + 1U)

#define SET_RUN_STATE(state)   running_status = (state)          /**< Target run-state hint for UI. */
#define SET_IDLE_STATE(state)  platform_set_idle_state((state))  /**< Idle LED / morse path. */
#define SET_ERROR_STATE(state) platform_set_error_state((state)) /**< Error LED path. */

/**********************************************************************************************************************
 * Public Types
 **********************************************************************************************************************/

/**
 * \brief Target connector / probe signals (JTAG/SWD + UART + SRST).
 */
typedef struct {
    uint8_t tck;      /**< SWCLK / JTAG TCK GPIO. */
    uint8_t tms;      /**< SWDIO / JTAG TMS GPIO. */
    uint8_t tms_dir;  /**< Direction control for level-shifted TMS/SWDIO; \ref PIN_NOT_CONNECTED when absent. */
    uint8_t tdi;      /**< JTAG TDI GPIO. */
    uint8_t tdo;      /**< JTAG TDO / SWO input GPIO. */
    uint8_t uart_tx;  /**< Target UART TX GPIO. */
    uint8_t uart_rx;  /**< Target UART RX GPIO. */
    uint8_t reset;    /**< Target reset (nRST) GPIO; \ref PIN_NOT_CONNECTED when absent. */
    bool reset_state; /**< Level on \c reset that asserts it; \c false is a direct nRST line, driven open drain. */
    /* SWD PIO state-machine configuration; consumed by \c swdptap_init. */
    uint8_t swd_pio_set_pin_base;      /**< First GPIO controlled by PIO \c set (TMS on all current boards). */
    uint8_t swd_pio_set_pin_count;     /**< Number of consecutive pins driven by PIO \c set. */
    uint8_t swd_pio_sideset_pin_count; /**< Sideset pin count (excluding the optional bit). */
    uint8_t swd_pio_sideset_pin_base;  /**< First GPIO carried by PIO sideset. */
} platform_target_pins_t;

/**
 * \brief Activity / error / serial status LED GPIO numbers.
 */
typedef struct {
    uint8_t act; /**< Activity / idle LED GPIO; \ref PIN_NOT_CONNECTED when absent. */
    uint8_t ser; /**< Serial-activity LED GPIO; \ref PIN_NOT_CONNECTED when absent. */
    uint8_t err; /**< Error / fault LED GPIO; \ref PIN_NOT_CONNECTED when absent. */
} platform_led_pins_t;

/**
 * \brief Writers of the serial-activity LED; each keeps its own state so neither can switch the other's off.
 */
typedef enum {
    PLATFORM_SERIAL_SOURCE_TARGET_UART = 0, /**< Target-serial CDC bridge (\c target_serial.c). */
    PLATFORM_SERIAL_SOURCE_SWO,             /**< SWO capture (\c traceswoasync.c). */
    PLATFORM_SERIAL_SOURCE_COUNT,           /**< Number of writers. */
} platform_serial_source_t;

/**
 * \brief Target power (VTref) enable, fault input, and ADC-capable GPIO for monitoring.
 */
typedef struct {
    uint8_t enable_pin; /**< GPIO enabling the target power switch. */
    uint8_t fault_pin;  /**< GPIO that reports a power-switch fault (active level is board-specific). */
    uint8_t adc_pin;    /**< ADC-capable GPIO sampling the target VTref divider. */
} platform_vtref_info_t;

/**********************************************************************************************************************
 * Public Data
 **********************************************************************************************************************/

extern volatile bool running_status; /**< BMP "target running" LED / morse hint state. */

#if ENABLE_DEBUG == 1
extern bool debug_bmp; /**< Verbose BMP logging when \c ENABLE_DEBUG is on. */
#endif

/**********************************************************************************************************************
 * Public Functions Prototypes
 **********************************************************************************************************************/

/**
 * \brief Whether \c miolink_panic has halted the firmware and watchdog feeding must stop.
 *
 * \return \c true once \c miolink_panic has been entered; \c false during normal execution.
 */
bool platform_is_panic_halted(void);

#if defined(PLATFORM_HAS_POWER_SWITCH)
/**
 * \brief Read the switch fault input independently of VTref.
 *
 * Assumes an active-LOW fault input on every supported board, matched by the internal
 * pull-up applied in \ref platform_vtref_init. A board with active-HIGH fault polarity
 * would need a per-board polarity field in \ref platform_vtref_info_t.
 *
 * \return \c true if no fault is asserted, including boards without a switch.
 */
bool platform_target_is_power_ok(void);

/**
 * \brief Update the VTref monitor from the core 0 timer under the TPWR lock, including when EN is low.
 *
 * \return True for a timeout of the 3.3 V rail monitor. Only act on this result while EN is high.
 */
bool platform_target_rail_timed_out(void);

/**
 * \brief Check the board-level restrictions for sourcing target power.
 *
 * \return \c true for boards with a switch and a supported current-limit circuit.
 */
bool platform_target_can_source_power(void);

/**
 * \brief Read and clear the sticky fault latch armed on a failed TPWR enable.
 *
 * \return \c true if enabling target power failed due to a fault since the previous consume/toggle; \c false otherwise.
 */
bool platform_target_consume_power_fault(void);
#endif

/**
 * \brief Cached device type from board ID GPIOs / compile-time selection.
 *
 * \return Cached \c platform_device_type_t resolved at boot or by the last call to \c platform_update_hwtype()
 */
platform_device_type_t platform_hwtype(void);

/**
 * \brief Re-run hardware detection and update \c platform_hwtype() state.
 */
void platform_update_hwtype(void);

/**
 * \brief Active target pin map for the running board type.
 *
 * \return Pointer to the active target pin map
 */
const platform_target_pins_t *platform_get_target_pins(void);

/**
 * \brief LED pin map for the running board type.
 *
 * \return Pointer to the LED pin map
 */
const platform_led_pins_t *platform_get_led_pins(void);

/**
 * \brief VTref control pins and ADC channel, or \c NULL if the board has no monitor circuit.
 *
 * \return Pointer to the VTref control pins and ADC channel, or \c NULL if the board has no monitor circuit
 */
const platform_vtref_info_t *platform_get_vtref_info(void);

/**
 * \brief Fill USB descriptor / ident string with board name and revision.
 */
void platform_make_board_ident(void);

#if defined(MIOLINK_CYW43_DRIVER) && (MIOLINK_CYW43_DRIVER == 1)
/**
 * \brief Whether the CYW43 driver initialised, i.e. whether the Pico W LED can be driven.
 *
 * \return \c true after a successful \c cyw43_arch_init.
 */
bool platform_cyw43_is_ready(void);
#endif

/**
 * \brief Start ADC+DMA average monitor for target rail voltage (when \c platform_get_vtref_info() is non-NULL).
 */
void platform_vtref_init(void);

/**
 * \brief Install the VTref DMA handler and enable \c DMA_IRQ_1 on the calling core.
 *
 * Call once from \c main on core 0 before the scheduler starts: the NVIC enable is per-core, and
 * \ref platform_vtref_init runs in the GDB task, which would put the line on core 1.
 */
void platform_vtref_irq_init(void);

#if defined(PLATFORM_HAS_POWER_SWITCH)
/**
 * \brief Arm the sticky "TPWR ERROR" morse pattern after a target power fault shutdown.
 */
void platform_tpwr_error_set(void);

/**
 * \brief Clear the sticky "TPWR ERROR" morse pattern, if it is the active one.
 */
void platform_tpwr_error_clear(void);
#endif

/**
 * \brief Drive idle (not actively talking to GDB) LED indication.
 *
 * \param[in] state \c true to set the idle state, \c false to clear it
 */
void platform_set_idle_state(bool state);

/**
 * \brief Toggle idle LED (heartbeat / activity).
 */
void platform_toggle_idle_state(void);

/**
 * \brief Drive fault / error LED line.
 *
 * \param[in] state \c true to set the error state, \c false to clear it
 */
void platform_set_error_state(bool state);

/**
 * \brief Report one writer's serial activity; the LED is on while any writer is active.
 *
 * ISR-safe: each writer owns one byte, and the LED is recomputed from all of them after the store, so a
 * racing writer can at most leave the LED one update behind.
 *
 * \param[in] source Writer reporting its state.
 * \param[in] state  \c true while that writer moves data, \c false when it is idle.
 */
void platform_set_serial_activity(platform_serial_source_t source, bool state);

/**
 * \brief Atomically replace the Morse message only when the active pointer matches \p expected.
 *
 * Avoids cross-core TOCTOU races where one core checks \c morse_msg before calling \c morse(),
 * overwriting a sticky error queued concurrently by the other core. Safe to call before or under the
 * scheduler.
 *
 * \param[in] expected Required current \c morse_msg pointer (\c NULL matches idle).
 * \param[in] msg      New Morse message string, or \c NULL to stop playing/repeating.
 * \param[in] repeat   \c true to repeat \p msg indefinitely.
 * \return \c true when \c morse_msg matched \p expected and was updated.
 */
bool morse_replace_if(const char *expected, const char *msg, bool repeat);

/**
 * \brief Immediately tear down probe peripherals and reboot into the ROM USB bootloader.
 */
void platform_dfu_reboot_now(void);

#endif /* MIOLINK_PLATFORM_H */
