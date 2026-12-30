/*
 * This file was originally part of Black Magic Debug project.
 *
 * Modified for MioLink project.
 *
 * Copyright (C) 2011  Black Sphere Technologies Ltd.
 * Written by Gareth McMullin <gareth@blacksphere.co.nz>
 * Copyright (C) 2022-2026 1BitSquared <info@1bitsquared.com>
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

/*
 * This file implements the JTAG-DP specific functions of the
 * ARM Debug Interface v5 Architecture Specification, ARM doc IHI0031A.
 */

/**********************************************************************************************************************
 * Private Includes
 **********************************************************************************************************************/

#include "general.h"

#include "exception.h"
#include "jep106.h"
#include "adiv5.h"
#include "target_internal.h"
#include "jtag_scan.h"
#include "jtagtap.h"
#include "tap_pio.h"
#include "morse.h"
#include "adiv5_write_pacing.h"

/**********************************************************************************************************************
 * Private Definitions
 **********************************************************************************************************************/

#define JTAG_ACK_WAIT        (0x01U) /**< ADIv5 JTAG-DP ACK: target busy, retry. */
#define JTAG_ADIv5_ACK_OK    (0x02U) /**< ADIv5 JTAG-DPv0 ACK: transaction OK. */
#define JTAG_ADIv6_ACK_FAULT (0x02U) /**< ADIv6 JTAG-DPv1 ACK: target fault. */
#define JTAG_ADIv6_ACK_OK    (0x04U) /**< ADIv6 JTAG-DPv1 ACK: transaction OK. */

/* 35-bit registers that control the ADIv5 DP */
#define IR_ABORT (0x8U) /**< JTAG IR value selecting the ABORT 35-bit DR. */
#define IR_DPACC (0xaU) /**< JTAG IR value selecting the DPACC 35-bit DR (DP-bank access). */
#define IR_APACC (0xbU) /**< JTAG IR value selecting the APACC 35-bit DR (AP-bank access). */

/**********************************************************************************************************************
 * Public Functions
 **********************************************************************************************************************/

/**
 * \brief Initialise an ADIv5/ADIv6 JTAG-DP for the JTAG device at \a dev_index and run \c adiv5_dp_init.
 *
 * \param[in] dev_index Index into \c jtag_devs of the scanned JTAG device hosting the DP.
 */
void adiv5_jtag_dp_handler(const uint8_t dev_index)
{
    adiv5_write_pacing_reset();

    adiv5_debug_port_s *dp = calloc(1, sizeof(*dp));
    if (!dp) { /* calloc failed: heap exhaustion */
        DEBUG_ERROR("calloc: failed in %s\n", __func__);
        return;
    }

    dp->dev_index = dev_index;

    dp->dp_read = adiv5_jtag_read;
    dp->low_access = adiv5_jtag_raw_access;
    dp->error = adiv5_jtag_clear_error;
    dp->abort = adiv5_jtag_abort;
    dp->ensure_idle = adiv5_jtag_ensure_idle;
#if CONFIG_BMDA == 1
    bmda_jtag_dp_init(dp);
#endif

    /* Grab the ID code that was scanned */
    const uint32_t idcode = jtag_devs[dev_index].jd_idcode;
    /*
     * Pulling out the designer code which will be used to attempt to detect a DPv0 DP.
     * This will get overridden later by DPIDR if the DP turns out to be DPv1+.
     */
    const uint16_t designer = (idcode & JTAG_IDCODE_DESIGNER_MASK) >> JTAG_IDCODE_DESIGNER_OFFSET;
    /*
     * Now extract the part number and sort out the designer code.
     * The JTAG ID code designer is in the form:
     * Bits 10:7 - JEP-106 Continuation Code
     * Bits 6:0 - JEP-106 Identity Code
     * So here we convert that into our internal representation.
     * See the JEP-106 code list (jep106.h) for more on that.
     */
    dp->designer_code =
        ((designer & ADIV5_DP_DESIGNER_JEP106_CONT_MASK) << 1U) | (designer & ADIV5_DP_DESIGNER_JEP106_CODE_MASK);
    dp->partno = (idcode & JTAG_IDCODE_PARTNO_MASK) >> JTAG_IDCODE_PARTNO_OFFSET;

    /* Check which version of DP we have here, if it's an ARM-made DP, and set up `dp->version` accordingly */
    if (dp->designer_code == JEP106_MANUFACTURER_ARM) {
        if ((dp->partno == JTAG_IDCODE_PARTNO_SOC400_4BIT) || (dp->partno == JTAG_IDCODE_PARTNO_SOC400_8BIT)) {
            dp->version = 0U;
        } else if ((dp->partno == JTAG_IDCODE_PARTNO_SOC400_4BIT_CM33) ||
            (dp->partno == JTAG_IDCODE_PARTNO_SOC400_4BIT_LPC43xx)) {
            dp->version = 1U;
        } else if ((dp->partno == JTAG_IDCODE_PARTNO_SOC600_4BIT) || (dp->partno == JTAG_IDCODE_PARTNO_SOC600_8BIT)) {
            dp->version = 3U;
        } else {
            DEBUG_WARN("Unknown JTAG-DP found, please report partno code %04x\n", dp->partno);
        }
    }
    dp->quirks |= ADIV5_DP_JTAG;

    target_s *const prev_tail = target_list_get_last();
    TRY (EXCEPTION_ALL) {
        if (dp->version == 0) {
            adiv5_dp_error(dp);
        } else {
            adiv5_dp_abort(dp, ADIV5_DP_ABORT_STKERRCLR);
        }
        adiv5_dp_init(dp);
    }
    CATCH () {
    default: {
        const uint32_t saved_type = exception_frame.type;
        const char *const saved_msg = exception_frame.msg;
        /* Release dp if an exception unwound before adiv5_dp_init() or left its local refcnt++ dangling. */
        if (dp->refcnt <= 1) {
            free(dp);
        } else {
            dp->refcnt--;
        }
        /* Only wipe targets added during this failing DP init so earlier chain positions stay intact. */
        if (dev_index == 0U) {
            target_list_free();
        } else {
            target_s *extra = (prev_tail != NULL) ? prev_tail->next : target_list;
            if (prev_tail != NULL) {
                prev_tail->next = NULL;
            } else {
                target_list = NULL;
            }
            while (extra != NULL) {
                target_s *const next_target = extra->next;
                if ((extra->tc != NULL) && (extra->tc->destroy_callback != NULL)) {
                    extra->tc->destroy_callback(extra->tc, extra);
                }
                if ((extra->priv != NULL) && (extra->priv_free != NULL)) {
                    extra->priv_free(extra->priv);
                }
                while (extra->commands != NULL) {
                    target_command_s *const tc = extra->commands->next;
                    free(extra->commands);
                    extra->commands = tc;
                }
                free(extra->target_storage);
                target_mem_map_free(extra);
                while (extra->bw_list != NULL) {
                    void *const next_bw = extra->bw_list->next;
                    free(extra->bw_list);
                    extra->bw_list = next_bw;
                }
                free(extra);
                extra = next_target;
            }
        }
        raise_exception(saved_type, saved_msg);
        break;
    }
    }
}

/**
 * \brief Read a DP register through JTAG-DP (posted-read pattern via RDBUFF).
 *
 * \param[in,out] dp   ADIv5 debug-port instance.
 * \param[in]     addr DP register address.
 * \return Register value.
 */
uint32_t adiv5_jtag_read(adiv5_debug_port_s *dp, uint16_t addr)
{
    adiv5_jtag_raw_access(dp, ADIV5_LOW_READ, addr, 0);
    /* No response was posted after a fault or an aborted WAIT. */
    if (dp->fault != 0U) {
        return 0U;
    }
    return adiv5_jtag_raw_access(dp, ADIV5_LOW_READ, ADIV5_DP_RDBUFF, 0);
}

/**
 * \brief Clear sticky error bits in \c CTRL/STAT and return the previously latched error mask.
 *
 * \param[in,out] dp                ADIv5 debug-port instance.
 * \param[in]     protocol_recovery Unused on JTAG; kept for vtable compatibility with SWD.
 * \return Sticky bits read before clearing, or a nonzero mask on a transport fault.
 */
uint32_t adiv5_jtag_clear_error(adiv5_debug_port_s *dp, const bool protocol_recovery)
{
    (void)protocol_recovery;
    const bool had_fault = (dp->fault != 0U);
    dp->fault = 0U;
    const uint32_t status = adiv5_dp_read(dp, ADIV5_DP_CTRLSTAT) & ADIV5_DP_CTRLSTAT_ERRMASK;
    if (dp->fault != 0U) {
        return ADIV5_DP_CTRLSTAT_ERRMASK;
    }

    /* The write shifts out the preceding RDBUFF response, not the CTRL/STAT value. */
    adiv5_dp_write(dp, ADIV5_DP_CTRLSTAT, status);
    if ((had_fault) || (dp->fault != 0U)) {
        return ADIV5_DP_CTRLSTAT_ERRMASK;
    }
    return status & (ADIV5_DP_CTRLSTAT_STICKYORUN | ADIV5_DP_CTRLSTAT_STICKYCMP | ADIV5_DP_CTRLSTAT_STICKYERR);
}

/**
 * \brief Single low-level JTAG-DP transaction with WAIT retry / fault propagation.
 *
 * \param[in,out] dp    ADIv5 debug-port instance.
 * \param[in]     rnw   \c ADIV5_LOW_READ for read, \c ADIV5_LOW_WRITE for write.
 * \param[in]     addr  DP/AP register address (DP/AP bank is selected via \c IR_DPACC / \c IR_APACC).
 * \param[in]     value Value to write for writes; ignored for reads.
 * \return Result data on success; \c 0 on WAIT/FAULT after marking \c dp->fault.
 */
uint32_t adiv5_jtag_raw_access(
    adiv5_debug_port_s *const dp, const uint8_t rnw, const uint16_t addr, const uint32_t value)
{
    if (((addr & ADIV5_APnDP) != 0U) && (dp->fault != 0U)) {
        return 0U;
    }

    const uint8_t reg = addr & 0x0cU;
    const uint64_t request = ((uint64_t)value << 3U) | (reg >> 1U) | (rnw ? 1U : 0U);

    uint32_t result = 0;
    uint8_t ack = 0;

    adiv5_write_pacing_before(dp, rnw, addr);

    /* Set the instruction to the correct one for the kind of access needed */
    jtag_dev_write_ir(dp->dev_index, (addr & ADIV5_APnDP) ? IR_APACC : IR_DPACC);

    platform_timeout_s timeout = {0};
    platform_timeout_set(&timeout, 250);
    do {
        uint64_t response = 0;
        /* Send the request and see what response we get back */
        jtag_dev_shift_dr(dp->dev_index, (uint8_t *)&response, (const uint8_t *)&request, 35);
        /* Even a valid ACK precedes Update-DR and the final TMS return to Idle. */
        if (!jtagtap_is_ready()) {
            dp->fault = SWD_ACK_WAIT;
            return 0U;
        }
        /* Extract the data portion of the response */
        result = (uint32_t)(response >> 3U);
        /* Then the acknowledgement code */
        ack = (uint8_t)(response & 0x07U);
    } while ((!platform_timeout_is_expired(&timeout)) && (ack == JTAG_ACK_WAIT));

    /*
     * If even after waiting for the 250ms we still get a WAIT response,
     * we're done - abort the request, mark it failed.
     */
    if (ack == JTAG_ACK_WAIT) {
        DEBUG_ERROR("JTAG access resulted in wait, aborting\n");
        dp->abort(dp, ADIV5_DP_ABORT_DAPABORT);
        /* Use the SWD ack codes for the fault code to be completely consistent between JTAG-vs-SWD */
        dp->fault = SWD_ACK_WAIT;
        return 0;
    }

    /* If this is an ADIv6 JTAG-DPv1, check for fault */
    if ((dp->version > 2) && (ack == JTAG_ADIv6_ACK_FAULT)) {
        DEBUG_ERROR("JTAG access resulted in fault\n");
        /* Use the SWD ack codes for the fault code to be completely consistent between JTAG-vs-SWD */
        dp->fault = SWD_ACK_FAULT;
        return 0;
    }

    /* Check for a not-OK ack under ADIv5 JTAG-DPv0, or ADIv6 JTAG-DPv1 */
    if (((dp->version < 3) && (ack != JTAG_ADIv5_ACK_OK)) || ((dp->version > 2) && (ack != JTAG_ADIv6_ACK_OK))) {
        DEBUG_ERROR("JTAG access resulted in: %" PRIx32 ":%x\n", result, ack);
        raise_exception(EXCEPTION_ERROR, "JTAG-DP invalid ACK");
    }

    /* ADIv6 needs 8 idle cycles run after we get done to ensure the state machine is idle */
    if (dp->version > 2) {
        jtag_proc.jtagtap_cycle(false, false, 8);
        if (!jtagtap_is_ready()) {
            dp->fault = SWD_ACK_WAIT;
            return 0U;
        }
    }

    adiv5_write_pacing_after(dp, rnw, addr, value);

    return result;
}

/**
 * \brief Issue a JTAG-DP ABORT request (\c IR_ABORT scan).
 *
 * \param[in,out] dp    ADIv5 debug-port instance.
 * \param[in]     abort \c DP_ABORT bits to assert (e.g. \c ADIV5_DP_ABORT_DAPABORT).
 */
void adiv5_jtag_abort(adiv5_debug_port_s *dp, uint32_t abort)
{
    uint64_t request = (uint64_t)abort << 3U;
    jtag_dev_write_ir(dp->dev_index, IR_ABORT);
    jtag_dev_shift_dr(dp->dev_index, NULL, (const uint8_t *)&request, 35);
    if (!jtagtap_is_ready()) {
        dp->fault = SWD_ACK_WAIT;
    }
}

/**
 * \brief Recover the JTAG-DP TAP after a target-induced reset.
 *
 * When the target resets and pulls TRST low (or otherwise forces an IR reset
 * to IDCODE), the cached IR shadow no longer reflects the device state and
 * the TAP state machine may be off Run-Test/Idle. Invalidate the cached IR
 * so the next access refreshes it (with daisy-chained neighbours defaulting
 * to BYPASS), then drive the TAP back to Run-Test/Idle via a soft reset.
 *
 * \param[in,out] dp ADIv5 debug-port instance whose JTAG device must be reset.
 */
void adiv5_jtag_ensure_idle(adiv5_debug_port_s *dp)
{
    (void)dp;
    jtag_proc.jtagtap_reset();
}
