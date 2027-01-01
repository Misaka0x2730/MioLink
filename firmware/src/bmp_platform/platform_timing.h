/*
 * This file was originally part of Black Magic Debug project.
 *
 * Modified for MioLink project.
 *
 * Copyright (C) 2015 Gareth McMullin <gareth@blacksphere.co.nz>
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

#ifndef MIOLINK_PLATFORM_TIMING_H
#define MIOLINK_PLATFORM_TIMING_H

/**********************************************************************************************************************
 * Public Includes
 **********************************************************************************************************************/

#include "general.h"

#include "FreeRTOS.h"

/**********************************************************************************************************************
 * Public Definitions
 **********************************************************************************************************************/

/**
 * \brief Default SWD/JTAG interface frequency (Hz) when nothing else is configured.
 */
#define PLATFORM_DEFAULT_FREQUENCY (4000000UL)

/**
 * \brief Convert milliseconds to FreeRTOS ticks, rounding up instead of down.
 *
 * \c pdMS_TO_TICKS truncates, so with \c CONFIG_FREERTOS_TICK_RATE_HZ below 1000 every delay
 * shorter than one tick period collapses to zero: \c vTaskDelay(0) turns into a busy-spin and a
 * zero software-timer period is invalid. Rounding up yields at least one tick for any non-zero
 * \a ms, which keeps the whole 100..1000 Hz range configurable in \c cmake/options.cmake usable.
 *
 * \param[in] ms Interval in milliseconds.
 * \return Tick count, never 0 unless \a ms is 0.
 */
#define PLATFORM_MS_TO_TICKS(ms) ((TickType_t)((((uint64_t)(ms) * (uint64_t)configTICK_RATE_HZ) + 999ULL) / 1000ULL))

/**********************************************************************************************************************
 * Public Functions Prototypes
 **********************************************************************************************************************/

/**
 * \brief Initialise platform timing helpers (timers used by \c platform_timeout_*).
 */
void platform_timing_init(void);

/**
 * \brief Reapply the last requested SWD/JTAG interface frequency to PIO state machines.
 *
 * Avoids cumulative rounding drift from reading back the quantised divider and feeding it back
 * into \c platform_max_frequency_set() across repeated transport re-initialisations.
 */
void platform_max_frequency_restore(void);

/**
 * \brief Arm a short deferred reboot into the ROM DFU bootloader so TinyUSB finishes the EP0 status ZLP.
 */
void platform_timing_schedule_dfu_reboot(void);

/**
 * \brief Milliseconds remaining until \a target expires.
 *
 * \param[in] target Timeout object previously armed with \c platform_timeout_set.
 * \return Approximate milliseconds left; \c 0 if already expired.
 */
uint32_t platform_timeout_time_left(const platform_timeout_s *target);

#endif /* MIOLINK_PLATFORM_TIMING_H */
