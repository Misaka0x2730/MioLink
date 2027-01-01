/*
 * This file was originally part of Black Magic Debug project.
 *
 * Modified for MioLink project.
 *
 * Copyright (C) 2011  Black Sphere Technologies Ltd.
 * Written by Gareth McMullin <gareth@blacksphere.co.nz>
 * Copyright (C) 2022-2023 1BitSquared <info@1bitsquared.com>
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

/* This file implements the low-level JTAG TAP interface.  */

/**********************************************************************************************************************
 * Private Includes
 **********************************************************************************************************************/

#include "general.h"

#include "platform.h"
#include "platform_timing.h"
#include "target_serial.h"

#include "tap_pio.h"
#include "adiv5_write_pacing.h"
#include "jtagtap.h"
#include "jtag_scan.h"
#include "adiv5.h"
#include "target.h"
#include "gdb_packet.h"
#if defined(PLATFORM_HAS_TRACESWO)
#include "swo.h"
#endif

#include "pio_jtag.pio.h"

/**********************************************************************************************************************
 * Private Definitions
 **********************************************************************************************************************/

#define TARGET_JTAG_TICKS_NO_FINAL(ticks) ((ticks) - 1) /**< Encode \a ticks for sequences without a final TMS bit. */
#define TARGET_JTAG_TICKS_FINAL(ticks)    ((ticks) - 2) /**< Encode \a ticks for sequences with a final TMS bit. */

/**
 * \brief Number of bits per byte used when packing payload bytes into the PIO command buffer.
 */
#define JTAG_BITS_PER_BYTE (8U)

/**
 * \brief Width of the \c tms_states pattern accepted by \ref jtagtap_tms_seq.
 *
 * Bounded by the type of the parameter (\c uint32_t), which holds the TMS bit pattern packed
 * LSB-first. Ticks past this count shift out as zeros, as in the generic Black Magic
 * implementation.
 */
#define JTAG_TMS_SEQ_PATTERN_BITS (32U)

/**
 * \brief Bytes of every PIO command consumed by its header (tick count, initial and final level).
 */
#define JTAG_PIO_CMD_HEADER_BYTES (3U)

/**
 * \brief Payload bytes that fit into one PIO command after the header.
 */
#define JTAG_PIO_CMD_DATA_BYTES (TAP_PIO_DMA_BUF_SIZE - JTAG_PIO_CMD_HEADER_BYTES)

/**
 * \brief Maximum number of ticks issued by a single PIO command.
 *
 * Longer sequences are split into several commands. The split is byte-aligned, so payload bytes
 * never straddle two commands and only the last command can carry a partial byte.
 */
#define JTAG_MAX_TICKS_PER_CMD (JTAG_PIO_CMD_DATA_BYTES * JTAG_BITS_PER_BYTE)

/**
 * \brief Payload bytes needed to carry \a ticks TMS/TDI bits.
 *
 * \param[in] ticks Tick count.
 * \return Byte count, rounded up to whole bytes.
 */
#define JTAG_TICKS_TO_BYTES(ticks) (((ticks) + JTAG_BITS_PER_BYTE - 1U) / JTAG_BITS_PER_BYTE)

/* The PIO program loads its tick count with "out x, 8", so the encoded count must fit one byte. */
_Static_assert(TARGET_JTAG_TICKS_NO_FINAL(JTAG_MAX_TICKS_PER_CMD) <= UINT8_MAX,
    "JTAG tick count per PIO command must fit the 8-bit command field");

/**********************************************************************************************************************
 * Private Types
 **********************************************************************************************************************/

/**
 * \brief Initial TMS/TDI level encoded in the PIO command stream.
 */
typedef enum {
    TARGET_JTAG_SET_INITIAL_0 = 0, /**< Drive the controlled line low for the initial bit. */
    TARGET_JTAG_SET_INITIAL_1 = 1, /**< Drive the controlled line high for the initial bit. */
} target_jtag_set_initial_t;

/**
 * \brief Final TMS/TDI level encoded in the PIO command stream.
 */
typedef enum {
    TARGET_JTAG_SET_FINAL_NO = 0, /**< Do not change the line at the final tick. */
    TARGET_JTAG_SET_FINAL_0 = 1,  /**< Drive the controlled line low for the final tick. */
    TARGET_JTAG_SET_FINAL_1 = 2,  /**< Drive the controlled line high for the final tick. */
} target_jtag_set_final_t;

/**********************************************************************************************************************
 * Private Data
 **********************************************************************************************************************/

/**
 * \brief \c true once \ref jtagtap_init has programmed the PIO for an identified board.
 *
 * While \c false the vtable functions act as an empty chain (TDO reads as all ones), so upstream
 * \c jtag_scan reports "no devices" instead of dereferencing a \c NULL procedure.
 */
static bool s_jtag_ready = false;

/**
 * \brief The PIO recovered mid-command and the target TAP state is unknown until reset.
 */
static bool s_jtag_needs_reset = false;

/**********************************************************************************************************************
 * Private Functions Prototypes
 **********************************************************************************************************************/

/**
 * \brief \ref tap_pio_set_recover_hook callback: restore JTAG output pins (TCK/TDI/TMS low) after watchdog recovery.
 */
static void jtagtap_recover_hook(void);

/**
 * \brief Soft-reset the TAP via a TMS-high sequence (delegates to \c jtagtap_soft_reset).
 */
static void jtagtap_reset(void);

/**
 * \brief Shift \a ticks bits of \a tms_states out on TMS to drive the TAP state machine.
 *
 * Any tick count is accepted: the sequence is split into \ref JTAG_MAX_TICKS_PER_CMD sized PIO
 * commands, and ticks past \ref JTAG_TMS_SEQ_PATTERN_BITS shift out as zeros.
 *
 * \param[in] tms_states Packed TMS bit pattern (LSB first).
 * \param[in] ticks      Number of bits to shift; 0 does nothing.
 */
static void jtagtap_tms_seq(uint32_t tms_states, size_t ticks);

/**
 * \brief Issue one TDI/TDO PIO command shifting at most \ref JTAG_MAX_TICKS_PER_CMD bits.
 *
 * The state machine must already be enabled by the caller, which is also responsible for splitting
 * longer sequences and for asserting \a final_tms on the last command only.
 *
 * \param[out] data_out  Destination for the sampled TDO bits; \c NULL discards them.
 * \param[in]  final_tms If \c true, assert TMS on the last tick of this command.
 * \param[in]  data_in   Source TDI bits (LSB-first byte stream); \c NULL shifts zeros out.
 * \param[in]  ticks     Number of bits to shift; must be non-zero and at most
 *                       \ref JTAG_MAX_TICKS_PER_CMD.
 * \return \c false when the PIO watchdog fired and the state machine was recovered, so the
 *         caller stops feeding the remaining commands of a split sequence.
 */
static bool jtagtap_tdi_tdo_cmd(uint8_t *data_out, bool final_tms, const uint8_t *data_in, size_t ticks);

/**
 * \brief Bidirectional TDI/TDO shift of \a clock_cycles bits with optional final TMS=1.
 *
 * Any bit count is accepted; the shift is split into byte-aligned PIO commands and only the last
 * one carries \a final_tms.
 *
 * \param[out] data_out      Destination for shifted-in TDO bits; \c NULL discards them.
 * \param[in]  final_tms     If \c true, assert TMS on the last tick to exit Shift state.
 * \param[in]  data_in       Source TDI bits (LSB-first byte stream); \c NULL shifts zeros out.
 * \param[in]  clock_cycles  Number of bits to shift; 0 does nothing.
 */
static void jtagtap_tdi_tdo_seq(uint8_t *data_out, bool final_tms, const uint8_t *data_in, size_t clock_cycles);

/**
 * \brief Like \c jtagtap_tdi_tdo_seq but discards the TDO data.
 *
 * \param[in] final_tms     If \c true, assert TMS on the last tick.
 * \param[in] data_in       Source TDI bits; \c NULL shifts zeros out.
 * \param[in] clock_cycles  Number of bits to shift; 0 does nothing.
 */
static void jtagtap_tdi_seq(bool final_tms, const uint8_t *data_in, size_t clock_cycles);

/**
 * \brief Step one TAP clock with the given TMS / TDI levels and sample TDO.
 *
 * \param[in] tms TMS level.
 * \param[in] tdi TDI level.
 * \return Sampled TDO bit.
 */
static bool jtagtap_next(bool tms, bool tdi);

/**
 * \brief Run \a clock_cycles idle clocks with fixed TMS / TDI.
 *
 * Any clock count is accepted; runs longer than \ref JTAG_MAX_TICKS_PER_CMD are split into
 * several PIO commands.
 *
 * \param[in] tms          TMS level held for the run.
 * \param[in] tdi          TDI level held for the run.
 * \param[in] clock_cycles Number of clocks to run; 0 does nothing.
 */
static void jtagtap_cycle(bool tms, bool tdi, size_t clock_cycles);

/**********************************************************************************************************************
 * Public Data
 **********************************************************************************************************************/

/**
 * \brief Black Magic JTAG procedure vtable, pre-populated with safe guarded handlers from boot.
 *
 * Pre-populating prevents a HardFault when upstream BMDA \c remote.c dispatches \c !JR#,
 * \c !JT..#, \c !Jc..#, \c !JD..#, \c !Jd..#, or \c !JN..# before the first \ref jtagtap_init.
 */
jtag_proc_s jtag_proc = {
    .jtagtap_reset = jtagtap_reset,
    .jtagtap_next = jtagtap_next,
    .jtagtap_tms_seq = jtagtap_tms_seq,
    .jtagtap_tdi_tdo_seq = jtagtap_tdi_tdo_seq,
    .jtagtap_tdi_seq = jtagtap_tdi_seq,
    .jtagtap_cycle = jtagtap_cycle,
    .tap_idle_cycles = 1U,
};

/**********************************************************************************************************************
 * Private Functions
 **********************************************************************************************************************/

static void jtagtap_recover_hook(void)
{
    if (jtagtap_is_ready()) {
        s_jtag_needs_reset = true;
        const platform_target_pins_t *const target_pins = platform_get_target_pins();
        if ((target_pins != NULL) && (target_pins->tck != PIN_NOT_CONNECTED) &&
            (target_pins->tdi != PIN_NOT_CONNECTED) && (target_pins->tdo != PIN_NOT_CONNECTED) &&
            (target_pins->tms != PIN_NOT_CONNECTED)) {
            const uint32_t pindirs_value =
                (1U << target_pins->tck) | (1U << target_pins->tdi) | (1U << target_pins->tms);
            const uint32_t pindirs_mask = pindirs_value | (1U << target_pins->tdo);
            pio_sm_set_pindirs_with_mask(TAP_PIO_JTAG, TAP_PIO_SM_JTAG_TDI_TDO_SEQ, pindirs_value, pindirs_mask);
            pio_sm_set_pins_with_mask(TAP_PIO_JTAG, TAP_PIO_SM_JTAG_TDI_TDO_SEQ, 0U, pindirs_value);
        }
    }
}

static void jtagtap_reset(void)
{
    if ((!s_jtag_ready) || (tap_pio_get_transport() != TAP_PIO_TRANSPORT_JTAG)) {
        return;
    }

    /* Allow the reset sequence itself. A timeout will latch the fault again. */
    s_jtag_needs_reset = false;
    /* Test-Logic-Reset changes the IR on every device, including those cached by BMDA. */
    for (size_t i = 0U; i < JTAG_MAX_DEVS; ++i) {
        jtag_devs[i].current_ir = UINT32_MAX;
    }
    jtagtap_soft_reset();
}

static bool jtagtap_next(const bool tms, const bool tdi)
{
    if (!jtagtap_is_ready()) {
        return true;
    }

    uint8_t pio_buffer[TAP_PIO_DMA_BUF_SIZE] = {0};
    uint8_t data_amount = 0;

    pio_sm_set_enabled(TAP_PIO_JTAG, TAP_PIO_SM_JTAG_TDI_TDO_SEQ, true);

    pio_buffer[data_amount++] = TARGET_JTAG_TICKS_NO_FINAL(1);
    pio_buffer[data_amount++] = (tms ? TARGET_JTAG_SET_INITIAL_1 : TARGET_JTAG_SET_INITIAL_0);
    pio_buffer[data_amount++] = TARGET_JTAG_SET_FINAL_NO;
    pio_buffer[data_amount++] = (tdi ? 1 : 0);

    uint32_t tdo_word = 0;
    const bool read_ok =
        ((tap_pio_dma_send_uint8(TAP_PIO_JTAG, TAP_PIO_SM_JTAG_TDI_TDO_SEQ, pio_buffer, data_amount)) &&
            (tap_pio_get_rx_timeout(TAP_PIO_JTAG, TAP_PIO_SM_JTAG_TDI_TDO_SEQ, &tdo_word)) &&
            (tap_pio_wait_for_tx_stall(TAP_PIO_JTAG, TAP_PIO_SM_JTAG_TDI_TDO_SEQ)));

    pio_sm_clear_fifos(TAP_PIO_JTAG, TAP_PIO_SM_JTAG_TDI_TDO_SEQ);
    pio_sm_set_enabled(TAP_PIO_JTAG, TAP_PIO_SM_JTAG_TDI_TDO_SEQ, false);

    return ((!read_ok) || (tdo_word != 0));
}

static void jtagtap_tms_seq(const uint32_t tms_states, const size_t ticks)
{
    if ((!jtagtap_is_ready()) || (ticks == 0)) {
        return;
    }

    pio_sm_set_enabled(TAP_PIO_JTAG, TAP_PIO_SM_JTAG_TMS_SEQ, true);

    size_t issued_ticks = 0;

    while (issued_ticks < ticks) {
        const size_t remaining_ticks = ticks - issued_ticks;
        const size_t cmd_ticks =
            ((remaining_ticks > JTAG_MAX_TICKS_PER_CMD) ? (size_t)JTAG_MAX_TICKS_PER_CMD : remaining_ticks);
        const size_t data_bytes = JTAG_TICKS_TO_BYTES(cmd_ticks);

        uint8_t pio_buffer[TAP_PIO_DMA_BUF_SIZE] = {0};
        uint8_t data_amount = 0;

        pio_buffer[data_amount++] = TARGET_JTAG_TICKS_NO_FINAL(cmd_ticks);
        pio_buffer[data_amount++] = TARGET_JTAG_SET_INITIAL_1;
        pio_buffer[data_amount++] = TARGET_JTAG_SET_FINAL_NO;

        /* Only the last command can be a partial byte, so issued_ticks is byte-aligned here. */
        for (size_t i = 0; (i < data_bytes); i++) {
            const size_t bit_offset = issued_ticks + (i * JTAG_BITS_PER_BYTE);
            pio_buffer[data_amount++] =
                ((bit_offset < JTAG_TMS_SEQ_PATTERN_BITS) ? ((tms_states >> bit_offset) & 0xFF) : 0);
        }

        const bool stalled = ((tap_pio_dma_send_recv_uint8(TAP_PIO_JTAG, TAP_PIO_SM_JTAG_TMS_SEQ, pio_buffer, NULL,
                                  data_amount, data_bytes, NULL)) &&
            (tap_pio_wait_for_tx_stall(TAP_PIO_JTAG, TAP_PIO_SM_JTAG_TMS_SEQ)));

        pio_sm_clear_fifos(TAP_PIO_JTAG, TAP_PIO_SM_JTAG_TMS_SEQ);

        if (stalled == false) {
            break;
        }

        issued_ticks += cmd_ticks;
    }

    pio_sm_set_enabled(TAP_PIO_JTAG, TAP_PIO_SM_JTAG_TMS_SEQ, false);
}

static bool jtagtap_tdi_tdo_cmd(
    uint8_t *const data_out, const bool final_tms, const uint8_t *const data_in, const size_t ticks)
{
    if ((ticks == 0) || (ticks > JTAG_MAX_TICKS_PER_CMD)) {
        return false;
    }

    uint8_t pio_buffer[TAP_PIO_DMA_BUF_SIZE] = {0};
    uint8_t data_amount = 0;
    const size_t data_bytes = JTAG_TICKS_TO_BYTES(ticks);

    /* The final-TMS encoding spends one tick on the loop and one on the final clock, so a
     * single-tick command carries the requested TMS level as the initial level instead. */
    if (ticks == 1) {
        pio_buffer[data_amount++] = TARGET_JTAG_TICKS_NO_FINAL(1);
        pio_buffer[data_amount++] = (final_tms ? TARGET_JTAG_SET_INITIAL_1 : TARGET_JTAG_SET_INITIAL_0);
        pio_buffer[data_amount++] = TARGET_JTAG_SET_FINAL_NO;
    } else {
        pio_buffer[data_amount++] = TARGET_JTAG_TICKS_FINAL(ticks);
        pio_buffer[data_amount++] = TARGET_JTAG_SET_INITIAL_0;
        pio_buffer[data_amount++] = (final_tms ? TARGET_JTAG_SET_FINAL_1 : TARGET_JTAG_SET_FINAL_0);
    }

    if (data_in != NULL) {
        memcpy(&(pio_buffer[data_amount]), data_in, data_bytes);
    }

    data_amount += data_bytes;

    uint32_t data_out_cnt = 0;
    const bool completed = tap_pio_dma_send_recv_uint8(
        TAP_PIO_JTAG, TAP_PIO_SM_JTAG_TDI_TDO_SEQ, pio_buffer, data_out, data_amount, data_bytes, &data_out_cnt);

    /* tap_pio_dma_send_recv_uint8 keeps draining the RX FIFO while the TX DMA is busy and
     * may return more reads than data_bytes; surplus bytes are discarded but counted. Clamp
     * to data_bytes so the final-byte shift below does not index past data_out. */
    if (data_out_cnt > data_bytes) {
        data_out_cnt = data_bytes;
    }

    if ((completed) && (data_out != NULL) && (data_out_cnt > 0) && ((ticks % JTAG_BITS_PER_BYTE) != 0)) {
        data_out[data_out_cnt - 1] >>= (JTAG_BITS_PER_BYTE - (ticks % JTAG_BITS_PER_BYTE));
    }

    /* A recovered SM stalls on its first 'out' at once, so the stall wait alone would report
     * success after a watchdog timeout; the DMA result has to be folded in. */
    const bool stalled = ((completed) && (tap_pio_wait_for_tx_stall(TAP_PIO_JTAG, TAP_PIO_SM_JTAG_TDI_TDO_SEQ)));

    pio_sm_clear_fifos(TAP_PIO_JTAG, TAP_PIO_SM_JTAG_TDI_TDO_SEQ);

    return stalled;
}

static void jtagtap_tdi_tdo_seq(
    uint8_t *const data_out, const bool final_tms, const uint8_t *const data_in, const size_t clock_cycles)
{
    if (clock_cycles == 0) {
        return;
    }

    if (!jtagtap_is_ready()) {
        /* Behave like an empty chain so jtag_scan terminates with "no devices". */
        if (data_out != NULL) {
            memset(data_out, 0xFF, JTAG_TICKS_TO_BYTES(clock_cycles));
        }
        return;
    }

    pio_sm_set_enabled(TAP_PIO_JTAG, TAP_PIO_SM_JTAG_TDI_TDO_SEQ, true);

    size_t issued_ticks = 0;

    while (issued_ticks < clock_cycles) {
        const size_t remaining_ticks = clock_cycles - issued_ticks;
        const size_t cmd_ticks =
            ((remaining_ticks > JTAG_MAX_TICKS_PER_CMD) ? (size_t)JTAG_MAX_TICKS_PER_CMD : remaining_ticks);
        /* Commands are byte-aligned, so issued_ticks / 8 is the payload offset of this command. */
        const size_t byte_offset = (issued_ticks / JTAG_BITS_PER_BYTE);

        if (jtagtap_tdi_tdo_cmd(((data_out != NULL) ? &(data_out[byte_offset]) : NULL),
                ((final_tms) && (cmd_ticks == remaining_ticks)), ((data_in != NULL) ? &(data_in[byte_offset]) : NULL),
                cmd_ticks) == false) {
            /* A partial DR may already contain an OK ACK. Discard the entire response so
             * the void TAP callback reports an empty chain or an invalid DP ACK. */
            if (data_out != NULL) {
                memset(data_out, 0xFF, JTAG_TICKS_TO_BYTES(clock_cycles));
            }
            break;
        }

        issued_ticks += cmd_ticks;
    }

    pio_sm_set_enabled(TAP_PIO_JTAG, TAP_PIO_SM_JTAG_TDI_TDO_SEQ, false);
}

static void jtagtap_tdi_seq(const bool final_tms, const uint8_t *const data_in, const size_t clock_cycles)
{
    jtagtap_tdi_tdo_seq(NULL, final_tms, data_in, clock_cycles);
}

static void jtagtap_cycle(const bool tms, const bool tdi, const size_t clock_cycles)
{
    if ((!jtagtap_is_ready()) || (clock_cycles == 0)) {
        return;
    }

    pio_sm_set_enabled(TAP_PIO_JTAG, TAP_PIO_SM_JTAG_TDI_TDO_SEQ, true);

    size_t remaining_ticks = clock_cycles;

    while (remaining_ticks > 0) {
        const size_t cmd_ticks =
            ((remaining_ticks > JTAG_MAX_TICKS_PER_CMD) ? (size_t)JTAG_MAX_TICKS_PER_CMD : remaining_ticks);
        const size_t data_bytes = JTAG_TICKS_TO_BYTES(cmd_ticks);

        uint8_t pio_buffer[TAP_PIO_DMA_BUF_SIZE] = {0};
        uint8_t data_amount = 0;

        pio_buffer[data_amount++] = TARGET_JTAG_TICKS_NO_FINAL(cmd_ticks);
        pio_buffer[data_amount++] = (tms ? TARGET_JTAG_SET_INITIAL_1 : TARGET_JTAG_SET_INITIAL_0);
        pio_buffer[data_amount++] = TARGET_JTAG_SET_FINAL_NO;

        memset(&(pio_buffer[data_amount]), (tdi ? 0xFF : 0), data_bytes);

        data_amount += data_bytes;

        const bool stalled = ((tap_pio_dma_send_recv_uint8(TAP_PIO_JTAG, TAP_PIO_SM_JTAG_TDI_TDO_SEQ, pio_buffer, NULL,
                                  data_amount, data_bytes, NULL)) &&
            (tap_pio_wait_for_tx_stall(TAP_PIO_JTAG, TAP_PIO_SM_JTAG_TDI_TDO_SEQ)));

        pio_sm_clear_fifos(TAP_PIO_JTAG, TAP_PIO_SM_JTAG_TDI_TDO_SEQ);

        if (stalled == false) {
            break;
        }

        remaining_ticks -= cmd_ticks;
    }

    pio_sm_set_enabled(TAP_PIO_JTAG, TAP_PIO_SM_JTAG_TDI_TDO_SEQ, false);
}

/**********************************************************************************************************************
 * Public Functions
 **********************************************************************************************************************/

bool jtagtap_is_ready(void)
{
    return ((s_jtag_ready) && (!s_jtag_needs_reset) && (tap_pio_get_transport() == TAP_PIO_TRANSPORT_JTAG));
}

/**
 * \brief Configure the JTAG PIO program/state machines and populate the \c jtag_proc vtable.
 */
void jtagtap_init(void)
{
    /* Populate the vtable before the board check: the functions bail out while s_jtag_ready is
     * false, so upstream jtag_scan (which calls jtag_proc right after this) never sees NULL. */
    jtag_proc.jtagtap_reset = jtagtap_reset;
    jtag_proc.jtagtap_next = jtagtap_next;
    jtag_proc.jtagtap_tms_seq = jtagtap_tms_seq;
    jtag_proc.jtagtap_tdi_tdo_seq = jtagtap_tdi_tdo_seq;
    jtag_proc.jtagtap_tdi_seq = jtagtap_tdi_seq;
    jtag_proc.jtagtap_cycle = jtagtap_cycle;
    jtag_proc.tap_idle_cycles = 1;
    adiv5_write_pacing_reset();

    /* See swdptap_init: an unidentified board has no usable pin numbers. Check before asserting the
     * TDI/TDO lockout so unknown boards do not latch tdi_tdo_held_by_tap = true or tear down SWO/PIO.
     * Not gdb_out: BMDA's "!JS#" lands here too, and an unsolicited 'O' packet stalls its reply
     * for 6 s. */
    if (platform_board_is_identified() == false) {
        s_jtag_ready = false;
        DEBUG_WARN("Board not identified (unknown hardware revision straps): JTAG is unavailable\n");
        return;
    }

    const platform_target_pins_t *target_pins = platform_get_target_pins();
    assert(target_pins != NULL);

    if ((target_pins->tck == PIN_NOT_CONNECTED) || (target_pins->tdi == PIN_NOT_CONNECTED) ||
        (target_pins->tdo == PIN_NOT_CONNECTED) || (target_pins->tms == PIN_NOT_CONNECTED)) {
        s_jtag_ready = false;
        DEBUG_WARN("JTAG is unavailable on this board (missing JTAG pin)\n");
        return;
    }

    /* Detach while the previous transport is still active, before reprogramming PIO0 or resetting
     * the TAP: upstream jtag_discover() calls target_list_free() after jtagtap_reset(), leaving IR
     * away from IDCODE on repeat scans. */
    target_list_free();
    s_jtag_ready = false;

    /* JTAG reuses TDI/TDO, which the target-serial bridge may currently drive as a UART and SWO
     * may currently receive on. Assert the TAP lockout BEFORE releasing SWO so Core 0 cannot
     * rebind target_serial onto TDI/TDO in the window between swo_deinit()'s rebind wake-up and
     * the lockout store. */
    target_serial_tap_acquire_tdi_tdo();
#if defined(PLATFORM_HAS_TRACESWO)
    /* Not gdb_out: BMDA's "!JS#" lands here too, and an unsolicited 'O' packet holds its reply through three 2 s
     * ACK waits. A later "monitor swo enable" says why SWO is off. */
    if (swo_current_mode != swo_none) {
        DEBUG_WARN("SWO disabled: JTAG uses TDO\n");
    }
    swo_deinit(false);
#endif

    tap_pio_disable_all_machines(TAP_PIO_JTAG);

    if (target_pins->tms_dir != PIN_NOT_CONNECTED) {
        gpio_disable_pulls(target_pins->tms_dir);
        gpio_put(target_pins->tms_dir, true);
        gpio_set_dir(target_pins->tms_dir, GPIO_OUT);
        gpio_set_function(target_pins->tms_dir, GPIO_FUNC_SIO);
    }

    const uint32_t pindirs_value = (1U << target_pins->tck) | (1U << target_pins->tdi) | (1U << target_pins->tms);
    const uint32_t pindirs_mask =
        (1U << target_pins->tck) | (1U << target_pins->tdi) | (1U << target_pins->tdo) | (1U << target_pins->tms);
    const uint32_t pins_value = 0;
    const uint32_t pins_mask = (1U << target_pins->tck) | (1U << target_pins->tdi) | (1U << target_pins->tms);

    /* Configure pads and PIO baseline before switching pad muxes to PIO0, avoiding a transient SIO-input float. */
    gpio_disable_pulls(target_pins->tck);
    gpio_set_slew_rate(target_pins->tck, GPIO_SLEW_RATE_FAST);
    gpio_set_pulls(target_pins->tdo, true, false);
    gpio_disable_pulls(target_pins->tdi);
    gpio_set_slew_rate(target_pins->tdi, GPIO_SLEW_RATE_FAST);
    gpio_disable_pulls(target_pins->tms);
    gpio_set_slew_rate(target_pins->tms, GPIO_SLEW_RATE_FAST);

    pio_sm_set_pindirs_with_mask(TAP_PIO_JTAG, TAP_PIO_SM_JTAG_TDI_TDO_SEQ, pindirs_value, pindirs_mask);
    pio_sm_set_pins_with_mask(TAP_PIO_JTAG, TAP_PIO_SM_JTAG_TDI_TDO_SEQ, pins_value, pins_mask);

    pio_gpio_init(TAP_PIO_JTAG, target_pins->tck);
    pio_gpio_init(TAP_PIO_JTAG, target_pins->tdo);
    pio_gpio_init(TAP_PIO_JTAG, target_pins->tdi);
    pio_gpio_init(TAP_PIO_JTAG, target_pins->tms);

    pio_clear_instruction_memory(TAP_PIO_JTAG);

    tap_pio_enable_input_sync(TAP_PIO_JTAG, target_pins->tms);
    tap_pio_disable_input_sync(TAP_PIO_JTAG, target_pins->tdo);

    pio_add_program_at_offset(TAP_PIO_JTAG, &target_jtag_program, target_jtag_program.origin);

    pio_sm_config prog_config = target_jtag_program_get_default_config(0);

    /* JTAG TDI/TDO sequence SM */
    sm_config_set_in_pins(&prog_config, target_pins->tdo);
    sm_config_set_out_pins(&prog_config, target_pins->tdi, 1);
    sm_config_set_sideset_pins(&prog_config, target_pins->tck);
    sm_config_set_set_pins(&prog_config, target_pins->tms, 1);
    sm_config_set_out_shift(&prog_config, true, true, JTAG_BITS_PER_BYTE);
    sm_config_set_in_shift(&prog_config, true, true, JTAG_BITS_PER_BYTE);

    tap_pio_set_restart_pc(TAP_PIO_JTAG, TAP_PIO_SM_JTAG_TDI_TDO_SEQ, (uint32_t)target_jtag_program.origin);
    tap_pio_set_recover_hook(TAP_PIO_JTAG, TAP_PIO_SM_JTAG_TDI_TDO_SEQ, jtagtap_recover_hook);
    pio_sm_init(TAP_PIO_JTAG, TAP_PIO_SM_JTAG_TDI_TDO_SEQ, target_jtag_program.origin, &prog_config);
    pio_sm_set_enabled(TAP_PIO_JTAG, TAP_PIO_SM_JTAG_TDI_TDO_SEQ, false);

    /* JTAG TMS sequence SM */
    sm_config_set_in_pins(&prog_config, target_pins->tdo);
    sm_config_set_out_pins(&prog_config, target_pins->tms, 1);
    sm_config_set_sideset_pins(&prog_config, target_pins->tck);
    sm_config_set_set_pins(&prog_config, target_pins->tdi, 1);
    sm_config_set_out_shift(&prog_config, true, true, JTAG_BITS_PER_BYTE);
    sm_config_set_in_shift(&prog_config, true, true, JTAG_BITS_PER_BYTE);

    tap_pio_set_restart_pc(TAP_PIO_JTAG, TAP_PIO_SM_JTAG_TMS_SEQ, (uint32_t)target_jtag_program.origin);
    tap_pio_set_recover_hook(TAP_PIO_JTAG, TAP_PIO_SM_JTAG_TMS_SEQ, jtagtap_recover_hook);
    pio_sm_init(TAP_PIO_JTAG, TAP_PIO_SM_JTAG_TMS_SEQ, target_jtag_program.origin, &prog_config);
    pio_sm_set_enabled(TAP_PIO_JTAG, TAP_PIO_SM_JTAG_TMS_SEQ, false);

    /* Reapply the exact requested frequency after pio_sm_init() resets CLKDIV to 1.0. */
    platform_max_frequency_restore();

    s_jtag_needs_reset = false;
    s_jtag_ready = true;
    tap_pio_set_transport(TAP_PIO_TRANSPORT_JTAG);

    /* Ensure we're in JTAG mode. Start with a complete SWD reset of at least 50 cycles. */
    jtagtap_cycle(true, false, 51U);
    /* Try the deprecated 16-bit SWD-to-JTAG select sequence first. */
    jtagtap_tms_seq(ADIV5_SWD_TO_JTAG_SELECT_SEQUENCE, 16U);
    /* Another full SWD reset to complete the legacy path. */
    jtagtap_cycle(true, false, 51U);
    /*
     * Parts that do not implement the deprecated sequence require the
     * SWD-to-Dormant transition followed by the 128-bit Selection Alert
     * and the ARM JTAG-DP activation code to leave dormant state.
     */
    jtagtap_tms_seq(ADIV5_SWD_TO_DORMANT_SEQUENCE, 16U);
    jtagtap_tms_seq(0xffU, 8U); /* 8 reset cycles to ensure target is in a happy place */
    jtagtap_tms_seq(ADIV5_SELECTION_ALERT_SEQUENCE_0, 32U);
    jtagtap_tms_seq(ADIV5_SELECTION_ALERT_SEQUENCE_1, 32U);
    jtagtap_tms_seq(ADIV5_SELECTION_ALERT_SEQUENCE_2, 32U);
    jtagtap_tms_seq(ADIV5_SELECTION_ALERT_SEQUENCE_3, 32U);
    /*
     * 4 SWDIOTMS LOW cycles followed by the 8-bit ARM JTAG-DP activation code,
     * combined into a single 12-bit shift (activation code shifted left by 4).
     */
    jtagtap_tms_seq(ADIV5_ACTIVATION_CODE_ARM_JTAG_DP << 4U, 12U);
}
