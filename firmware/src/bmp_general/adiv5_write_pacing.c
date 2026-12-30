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

/**********************************************************************************************************************
 * Private Includes
 **********************************************************************************************************************/

#include "general.h"

#include "hardware/timer.h"

#include "adiv5.h"
#include "adiv5_write_pacing.h"

/**********************************************************************************************************************
 * Private Definitions
 **********************************************************************************************************************/

/**
 * \brief Minimum time (us) from one accepted halfword AP DRW write to the start of the next one.
 *
 * Longer than the 70 us maximum halfword programming time of STM32F0/F1/F3 flash, so the next write always finds
 * the flash idle instead of racing the end of the previous programming cycle.
 */
#define ADIV5_WRITE_PACING_GAP_US        (75U)         /**< Gap (us) between STM32F0/F1/F3 flash halfword writes. */
#define ADIV5_WRITE_PACING_PACKED_GAP_US (150U)        /**< Gap (us) for packed DRW writes (two 16-bit halfwords). */
#define ADIV5_PACING_STM32_FLASH_BASE    (0x08000000U) /**< Start of STM32/GD32 main flash address window. */
#define ADIV5_PACING_STM32_FLASH_END     (0x08300000U) /**< Exclusive end of STM32/GD32 main flash address window. */
#define ADIV5_PACING_STM32_OPT_BASE      (0x1FFFF800U) /**< Start of STM32F0/F1/F3 option-byte address window. */
#define ADIV5_PACING_STM32_OPT_END       (0x1FFFF900U) /**< Exclusive end of STM32F0/F1/F3 option-byte window. */
#define ADIV5_DP_SELECT_APSEL_MASK       (0xFF000000U) /**< APSEL field mask in \c ADIV5_DP_SELECT. */
#define ADIV5_DP_SELECT_APBANK_MASK      (0x000000F0U) /**< APBANKSEL field mask in \c ADIV5_DP_SELECT. */
#define ADIV5_AP_BANK_MEM_CTRL           (0x00000000U) /**< MEM-AP bank 0x0 hosting CSW, TAR, and DRW. */
#define ADIV5_AP_BANK_BANKED_DATA        (0x00000010U) /**< MEM-AP bank 0x1 hosting BD0..BD3. */
#define ADIV5_AP_ADDR_BANK_MASK          (0x00F0U)     /**< Explicit bank bits A[7:4] carried in \c addr, if any. */
#define ADIV5_AP_ADDR_REG_MASK           (0x000CU)     /**< Wire register selector A[3:2] carried in \c addr. */
#define ADIV5_AP_REG_CSW_LOW             (0x0000U)     /**< A[3:2] offset of \c CSW within MEM-AP bank 0x0. */
#define ADIV5_AP_REG_TAR_LOW             (0x0004U)     /**< A[3:2] offset of \c TAR_LOW within MEM-AP bank 0x0. */
#define ADIV5_AP_REG_TAR_HIGH            (0x0008U)     /**< A[3:2] offset of \c TAR_HIGH within MEM-AP bank 0x0. */
#define ADIV5_AP_REG_DRW_LOW             (0x000CU)     /**< A[3:2] offset of \c DRW within MEM-AP bank 0x0. */
#define ADIV5_AP_BD_WINDOW_MASK          (0x0000000FU) /**< 16-byte address window spanned by MEM-AP BD0..BD3. */
#define ADIV5_AP_TAR_AUTOINC_MASK        (0x000003FFU) /**< 1 KiB page mask for MEM-AP TAR auto-increment. */

/**********************************************************************************************************************
 * Private Data
 **********************************************************************************************************************/

/**
 * \brief \c true while the access size last written to an AP CSW register is a halfword.
 */
static bool s_halfword_access = false;

/**
 * \brief \c true while AP CSW is configured for packed transfers (2 halfwords per 32-bit DRW write).
 */
static bool s_packed_access = false;

/**
 * \brief TAR auto-increment step in bytes per DRW access, or \c 0 when auto-increment is disabled.
 */
static uint32_t s_autoinc_stride = 0U;

/**
 * \brief Current low 32-bit target address tracked from \c ADIV5_AP_TAR_LOW writes and auto-increment.
 */
static uint32_t s_current_tar = 0U;

/**
 * \brief Current high 32-bit target address tracked from \c ADIV5_AP_TAR_HIGH writes (64-bit LPAE MEM-AP).
 */
static uint32_t s_current_tar_high = 0U;

/**
 * \brief Last selected AP and AP bank (\c ADIV5_DP_SELECT APSEL | APBANKSEL).
 */
static uint32_t s_last_ap_select = 0U;

/**
 * \brief \c time_us_32 value taken when the last paced halfword AP DRW write was accepted.
 */
static uint32_t s_last_write_us = 0U;

/**
 * \brief Required post-write pacing interval (us) for the write recorded in \ref s_last_write_us.
 */
static uint32_t s_last_write_gap_us = 0U;

/**
 * \brief \c true once \ref s_last_write_us holds a recorded paced halfword write timestamp.
 */
static bool s_has_last_write = false;

/**
 * \brief Debug-port instance whose \c DP_SELECT / \c AP0 state is currently tracked.
 */
static const adiv5_debug_port_s *s_tracked_dp = NULL;

/**********************************************************************************************************************
 * Private Functions Prototypes
 **********************************************************************************************************************/

/**
 * \brief Reset tracked \c DP_SELECT / \c CSW / \c TAR state when switching to a different debug port.
 *
 * \param[in] dp Debug-port instance performing the current access.
 */
static void adiv5_sync_tracked_dp(const adiv5_debug_port_s *dp);

/**
 * \brief Return whether \a addr_low / \a addr_high lies in STM32F0/F1/F3 flash or option-byte ranges.
 *
 * \param[in] addr_low  Low 32 bits of target memory address tracked from \c ADIV5_AP_TAR_LOW.
 * \param[in] addr_high High 32 bits of target memory address tracked from \c ADIV5_AP_TAR_HIGH.
 * \return \c true if halfword writes to the tracked address should be paced; \c false otherwise.
 */
static bool adiv5_addr_needs_halfword_pacing(uint32_t addr_low, uint32_t addr_high);

/**
 * \brief Resolve whether \a addr targets AP0 at \a expected_bank (supporting both local and BMDA raw addresses).
 *
 * \param[in] addr          ADIv5 low-level register address passed to \c low_access.
 * \param[in] expected_bank Expected \c APBANKSEL value (\ref ADIV5_AP_BANK_MEM_CTRL or \ref ADIV5_AP_BANK_BANKED_DATA).
 * \return \c true when \a addr is an AP access to AP0 on \a expected_bank; \c false otherwise.
 */
static bool adiv5_is_ap0_bank_access(uint16_t addr, uint32_t expected_bank);

/**
 * \brief Return whether a write to \a addr writes halfword target memory in a paced STM32 flash/option region.
 *
 * \param[in] addr ADIv5 low-level register address passed to \c low_access.
 * \return \c true when the access is a halfword AP0 DRW or BD0..BD3 write to paced flash memory.
 */
static bool adiv5_write_hits_paced_flash(uint16_t addr);

/**
 * \brief Advance tracked \ref s_current_tar within the 1 KiB ADIv5 TAR auto-increment window.
 *
 * \param[in] stride Increment in bytes for the completed DRW access.
 */
static void adiv5_advance_tar(uint32_t stride);

/**********************************************************************************************************************
 * Private Functions
 **********************************************************************************************************************/

static bool adiv5_addr_needs_halfword_pacing(const uint32_t addr_low, const uint32_t addr_high)
{
    if (addr_high != 0U) {
        return false;
    }

    return (((addr_low >= ADIV5_PACING_STM32_FLASH_BASE) && (addr_low < ADIV5_PACING_STM32_FLASH_END)) ||
        ((addr_low >= ADIV5_PACING_STM32_OPT_BASE) && (addr_low < ADIV5_PACING_STM32_OPT_END)));
}

static bool adiv5_is_ap0_bank_access(const uint16_t addr, const uint32_t expected_bank)
{
    if (((addr & ADIV5_APnDP) == 0U) || ((s_last_ap_select & ADIV5_DP_SELECT_APSEL_MASK) != 0U)) {
        return false;
    }

    const uint32_t selected_bank = (s_last_ap_select & ADIV5_DP_SELECT_APBANK_MASK);
    const uint32_t addr_bank = ((uint32_t)addr & ADIV5_AP_ADDR_BANK_MASK);

    /* BMDA REMOTE_ADIV5_RAW_ACCESS strips A[11:8] and relies on DP_SELECT.APBANKSEL; local calls also
     * carry bank bits in addr, which must not conflict with expected_bank. */
    return ((selected_bank == expected_bank) && ((addr_bank == 0U) || (addr_bank == expected_bank)));
}

static bool adiv5_write_hits_paced_flash(const uint16_t addr)
{
    if (!s_halfword_access) {
        return false;
    }

    const uint16_t reg_low = (addr & ADIV5_AP_ADDR_REG_MASK);
    if ((adiv5_is_ap0_bank_access(addr, ADIV5_AP_BANK_MEM_CTRL)) && (reg_low == ADIV5_AP_REG_DRW_LOW)) {
        return adiv5_addr_needs_halfword_pacing(s_current_tar, s_current_tar_high);
    }

    if (adiv5_is_ap0_bank_access(addr, ADIV5_AP_BANK_BANKED_DATA)) {
        const uint32_t bd_addr = ((s_current_tar & ~ADIV5_AP_BD_WINDOW_MASK) | (uint32_t)reg_low);
        return adiv5_addr_needs_halfword_pacing(bd_addr, s_current_tar_high);
    }

    return false;
}

static void adiv5_sync_tracked_dp(const adiv5_debug_port_s *const dp)
{
    if (dp != s_tracked_dp) {
        s_tracked_dp = dp;
        s_halfword_access = false;
        s_packed_access = false;
        s_autoinc_stride = 0U;
        s_current_tar = 0U;
        s_current_tar_high = 0U;
        s_last_ap_select = 0U;
        s_last_write_us = 0U;
        s_last_write_gap_us = 0U;
        s_has_last_write = false;
    }
}

static void adiv5_advance_tar(const uint32_t stride)
{
    const uint32_t page_base = (s_current_tar & ~ADIV5_AP_TAR_AUTOINC_MASK);
    const uint32_t page_offset = ((s_current_tar + stride) & ADIV5_AP_TAR_AUTOINC_MASK);
    s_current_tar = (page_base | page_offset);
}

/**********************************************************************************************************************
 * Public Functions
 **********************************************************************************************************************/

void adiv5_write_pacing_before(const adiv5_debug_port_s *const dp, const uint8_t rnw, const uint16_t addr)
{
    adiv5_sync_tracked_dp(dp);

    if ((s_has_last_write) && (rnw == ADIV5_LOW_WRITE) && (adiv5_write_hits_paced_flash(addr))) {
        /* Wait against the previous write's recorded gap (75 us single vs 150 us packed) so
         * switching CSW from packed to single mid-sequence never shortens the in-flight margin.
         * Modular compare: the 32-bit microsecond counter wraps about every 71 minutes. */
        while ((time_us_32() - s_last_write_us) < s_last_write_gap_us) {
            tight_loop_contents();
        }
        s_has_last_write = false;
    } else if ((s_has_last_write) && ((time_us_32() - s_last_write_us) >= s_last_write_gap_us)) {
        /* Clear expired write history promptly so a 71-minute timer wrap cannot re-trigger a stall. */
        s_has_last_write = false;
    }
}

void adiv5_write_pacing_after(
    const adiv5_debug_port_s *const dp, const uint8_t rnw, const uint16_t addr, const uint32_t value)
{
    adiv5_sync_tracked_dp(dp);
    if ((rnw == ADIV5_LOW_WRITE) && (addr == ADIV5_DP_SELECT)) {
        /* Preserve AP0's tracked CSW/TAR across switches to other APs or banks: STM32F0/F1/F3 flash
         * always lives on AP0, so reading IDR (bank 0xF) or probing other APs must not drop AP0 state. */
        s_last_ap_select = (value & (ADIV5_DP_SELECT_APSEL_MASK | ADIV5_DP_SELECT_APBANK_MASK));
        return;
    }

    if ((rnw == ADIV5_LOW_WRITE) && (adiv5_write_hits_paced_flash(addr))) {
        const bool is_drw_write = (adiv5_is_ap0_bank_access(addr, ADIV5_AP_BANK_MEM_CTRL) &&
            ((addr & ADIV5_AP_ADDR_REG_MASK) == ADIV5_AP_REG_DRW_LOW));
        s_last_write_us = time_us_32();
        s_last_write_gap_us =
            ((is_drw_write) && (s_packed_access)) ? ADIV5_WRITE_PACING_PACKED_GAP_US : ADIV5_WRITE_PACING_GAP_US;
        s_has_last_write = true;
    }

    if (!adiv5_is_ap0_bank_access(addr, ADIV5_AP_BANK_MEM_CTRL)) {
        return;
    }

    const uint16_t reg_low = (addr & ADIV5_AP_ADDR_REG_MASK);
    if (reg_low == ADIV5_AP_REG_DRW_LOW) {
        if (s_autoinc_stride > 0U) {
            adiv5_advance_tar(s_autoinc_stride);
        }
        return;
    }

    if (rnw != ADIV5_LOW_WRITE) {
        return;
    }

    if (reg_low == ADIV5_AP_REG_CSW_LOW) {
        const uint32_t size_field = (value & ADIV5_AP_CSW_SIZE_MASK);
        const uint32_t addrinc_field = (value & ADIV5_AP_CSW_ADDRINC_MASK);

        s_halfword_access = (size_field == ADIV5_AP_CSW_SIZE_HALFWORD);
        s_packed_access = (addrinc_field == ADIV5_AP_CSW_ADDRINC_PACKED);
        if (addrinc_field == ADIV5_AP_CSW_ADDRINC_SINGLE) {
            s_autoinc_stride = (size_field <= ADIV5_AP_CSW_SIZE_WORD) ? (1U << size_field) : 0U;
        } else if (addrinc_field == ADIV5_AP_CSW_ADDRINC_PACKED) {
            s_autoinc_stride = 4U;
        } else {
            s_autoinc_stride = 0U;
        }
    } else if (reg_low == ADIV5_AP_REG_TAR_LOW) {
        s_current_tar = value;
    } else if (reg_low == ADIV5_AP_REG_TAR_HIGH) {
        s_current_tar_high = value;
    }
}

void adiv5_write_pacing_reset(void)
{
    s_tracked_dp = NULL;
    s_halfword_access = false;
    s_packed_access = false;
    s_autoinc_stride = 0U;
    s_current_tar = 0U;
    s_current_tar_high = 0U;
    s_last_ap_select = 0U;
    s_last_write_us = 0U;
    s_last_write_gap_us = 0U;
    s_has_last_write = false;
}

void adiv5_write_pacing_dp_reset(const adiv5_debug_port_s *const dp)
{
    if (dp != s_tracked_dp) {
        adiv5_sync_tracked_dp(dp);
        return;
    }

    s_last_ap_select = 0U;
}
