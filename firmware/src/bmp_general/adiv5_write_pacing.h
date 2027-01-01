/*
 * This file is part of the MioLink project.
 *
 * Copyright (C) 2026 Dmitry Rezvanov <dmitry.rezvanov@yandex.ru>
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

#ifndef MIOLINK_ADIV5_WRITE_PACING_H
#define MIOLINK_ADIV5_WRITE_PACING_H

/**********************************************************************************************************************
 * Public Includes
 **********************************************************************************************************************/

#include "adiv5.h"

#include <stdint.h>

/**********************************************************************************************************************
 * Public Functions Prototypes
 **********************************************************************************************************************/

/**
 * \brief Call before a low-level ADIv5 access: keeps halfword AP DRW writes apart from each other.
 *
 * STM32F0/F1/F3 flash is programmed with halfword DRW writes sent back to back. A write that reaches the flash right
 * as the previous halfword finishes programming is lost without any error flag, so these writes are spaced by more
 * than the longest programming time. Every other access passes through untouched.
 *
 * \param[in] dp   Debug port performing the access (isolates tracked state across multiple DPs).
 * \param[in] rnw  \c ADIV5_LOW_READ or \c ADIV5_LOW_WRITE.
 * \param[in] addr DP/AP register address of the access.
 */
void adiv5_write_pacing_before(const adiv5_debug_port_s *dp, uint8_t rnw, uint16_t addr);

/**
 * \brief Call after an accepted low-level ADIv5 access: tracks CSW size and timestamps halfword AP DRW writes.
 *
 * \param[in] dp    Debug port that completed the access.
 * \param[in] rnw   \c ADIV5_LOW_READ or \c ADIV5_LOW_WRITE.
 * \param[in] addr  DP/AP register address of the access.
 * \param[in] value Value written; only the size field of an AP CSW write is inspected.
 */
void adiv5_write_pacing_after(const adiv5_debug_port_s *dp, uint8_t rnw, uint16_t addr, uint32_t value);

/**
 * \brief Reset the tracked AP CSW halfword-access state when starting a new target scan.
 */
void adiv5_write_pacing_reset(void);

/**
 * \brief Reset only DP-side bank/AP selection (\c DP_SELECT -> 0) after an SWD line reset.
 *
 * An SWD line reset resets \c DP.SELECT on the target to bank 0 of AP0 without disturbing MEM-AP
 * \c CSW or \c TAR state or an ongoing STM32F0/F1/F3 flash halfword write cycle.
 *
 * \param[in] dp Debug port undergoing line reset.
 */
void adiv5_write_pacing_dp_reset(const adiv5_debug_port_s *dp);

#endif /* MIOLINK_ADIV5_WRITE_PACING_H */
