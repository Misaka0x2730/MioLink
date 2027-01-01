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

/* This file implements the SW-DP interface. */

/**********************************************************************************************************************
 * Private Includes
 **********************************************************************************************************************/

#include "general.h"

#include "hardware/pio.h"

#include "platform.h"
#include "platform_swdtap.h"
#include "platform_timing.h"
#include "target_serial.h"

#include "tap_pio.h"
#include "adiv5_write_pacing.h"
#include "swd.h"
#include "maths_utils.h"
#include "gdb_packet.h"

#if PLATFORM_AUTO_DETECT || PLATFORM_BOARD_MIOLINK
#include "pio_swd_miolink_rev_a.pio.h"
#include "pio_swd_miolink_rev_b.pio.h"
#endif
#if PLATFORM_AUTO_DETECT || PLATFORM_BOARD_MIOLINK_PICO
#include "pio_swd_miolink_pico.pio.h"
#endif
#if PLATFORM_AUTO_DETECT || PLATFORM_PICO_BOARD || PLATFORM_PICO_W_BOARD
#include "pio_swd_pico.pio.h"
#endif

/**********************************************************************************************************************
 * Private Definitions
 **********************************************************************************************************************/

#define SWDP_ACK_OK (0x01U) /**< Three-bit SWD ACK value indicating OK. */
/** Three-bit SWD ACK reported when the PIO read times out; handled by \c adiv5_swd_clear_error. */
#define SWDP_ACK_NO_RESPONSE (0x07U)

/**
 * \brief Sideset optional-bit cost in PIO instruction encoding.
 *
 * When a PIO program is declared with \c ".side_set N opt", the SDK API
 * (\c sm_config_set_sideset) expects \c bit_count = N + 1: the extra bit selects whether the
 * instruction carries a sideset value or not. All SWD PIO programs in this module use
 * \c opt sideset, so this constant is added to each board's pin count when configuring the SM.
 */
#define SWD_PIO_SIDESET_OPTIONAL_BIT (1U)

#define SWD_REQUEST_BITS         (8U)  /**< SWD request packet length in bits. */
#define SWD_ACK_BITS             (3U)  /**< SWD acknowledge response length in bits (OK / WAIT / FAULT). */
#define SWD_DATA_BITS            (32U) /**< SWD data phase length in bits (one 32-bit word). */
#define SWD_PARITY_BITS          (1U)  /**< Parity bit count appended after the SWD data phase. */
#define SWD_DATA_AND_PARITY_BITS (SWD_DATA_BITS + SWD_PARITY_BITS) /**< Data + parity tick count. */
#define SWD_IDLE_DATA            (0U) /**< TMS pattern driven during idle cycles (line held low). */

_Static_assert((SWD_REQUEST_BITS % TAP_PIO_MAX_TICKS_PER_TRANSFER) != 0U,
    "Chained swd_seq_out in ADIv5 request requires non-multiple-of-32 bit count");

/**
 * \brief TX FIFO words queued after the ADIv5 ACK check for a read transaction.
 *
 * Encoded as \c N-1 into the \c check_ack PIO program's X register; on ACK mismatch the program
 * discards exactly this many TX FIFO words to keep the bus state consistent.
 */
#define SWD_ADIV5_READ_DATA_PHASE_WORDS (5U)

/**
 * \brief TX FIFO words queued after the ADIv5 ACK check for a write transaction.
 *
 * Encoded as \c N-1 into the \c check_ack PIO program's X register; on ACK mismatch the program
 * discards exactly this many TX FIFO words to keep the bus state consistent.
 */
#define SWD_ADIV5_WRITE_DATA_PHASE_WORDS (4U)

/**
 * \brief Extract the 3-bit SWD ACK from the 32-bit RX FIFO word produced by the SWD PIO.
 *
 * The SM left-justifies the response inside its ISR (autopush MSB-first with 32-bit threshold),
 * so the ACK lives in the top \ref SWD_ACK_BITS bits - i.e. \c bits[31:29] in the FIFO word.
 *
 * \param[in] fifo_word 32-bit word pulled from the SWD PIO RX FIFO.
 */
#define SWD_ACK_FROM_FIFO_WORD(fifo_word) \
    ((uint8_t)(((fifo_word) >> (SWD_DATA_BITS - SWD_ACK_BITS)) & ((1U << SWD_ACK_BITS) - 1U)))

/**
 * \brief Words of a SWD PIO command consumed by its header (program origin and tick count).
 */
#define SWD_PIO_CMD_HEADER_WORDS (2U)

/**
 * \brief Payload words that fit into one SWD PIO command after the header.
 */
#define SWD_PIO_CMD_DATA_WORDS (TAP_PIO_DMA_BUF_SIZE - SWD_PIO_CMD_HEADER_WORDS)

/**
 * \brief Maximum number of bits shifted out by a single \ref swdptap_seq_out_buffer PIO command.
 *
 * Longer sequences are split into several commands. The split is word-aligned, so payload words
 * never straddle two commands.
 */
#define SWD_SEQ_OUT_BUFFER_MAX_CYCLES (SWD_PIO_CMD_DATA_WORDS * TAP_PIO_MAX_TICKS_PER_TRANSFER)

/**
 * \brief Payload words needed to carry \a cycles SWD bits.
 *
 * \param[in] cycles Bit count.
 * \return Word count, rounded up to whole words.
 */
#define SWD_CYCLES_TO_WORDS(cycles) (((cycles) + TAP_PIO_MAX_TICKS_PER_TRANSFER - 1U) / TAP_PIO_MAX_TICKS_PER_TRANSFER)

/**
 * \brief Encode the expected SWD ACK as the 32-bit comparator the \c swd_adiv5_check_ack PIO
 *        program loads into its Y register.
 *
 * Inverse of \ref SWD_ACK_FROM_FIFO_WORD: the SM compares the captured response (already
 * left-justified inside its ISR) against this comparator, so the expected ACK must be
 * shifted to the same top \ref SWD_ACK_BITS bits of a 32-bit word.
 *
 * \param[in] ack Three-bit SWD ACK value (e.g. \ref SWDP_ACK_OK).
 */
#define SWD_ACK_TO_PIO_X(ack) ((uint32_t)(ack) << (SWD_DATA_BITS - SWD_ACK_BITS))

/**********************************************************************************************************************
 * Private Types
 **********************************************************************************************************************/

/**
 * \brief Set of PIO programs implementing the SWD low-level sequences for one board flavour.
 */
typedef struct {
    const struct pio_program *swd_start_prog;                /**< Initial start-up program. */
    const struct pio_program *swd_seq_out_turnaround;        /**< SWD sequence-out path including turnaround. */
    const struct pio_program *swd_seq_out;                   /**< SWD sequence-out without turnaround. */
    const struct pio_program *swd_seq_in_turnaround;         /**< SWD sequence-in path including turnaround. */
    const struct pio_program *swd_seq_in;                    /**< SWD sequence-in without turnaround. */
    const struct pio_program *swd_adiv5_check_ack;           /**< ADIv5 ACK check-and-branch helper program. */
    const struct pio_program *swd_turnaround_float_to_drive; /**< Float->drive SWDIO turnaround. */
} swd_board_program_t;

/**
 * \brief Whether SWDIO is currently driven by the probe or left floating for the target.
 */
typedef enum swdio_status_e {
    SWDIO_STATUS_FLOAT = 0, /**< Probe SWDIO line is high-Z, listening to the target. */
    SWDIO_STATUS_DRIVE      /**< Probe is actively driving SWDIO. */
} swdio_status_t;

/**********************************************************************************************************************
 * Private Data
 **********************************************************************************************************************/

#if PLATFORM_AUTO_DETECT || PLATFORM_BOARD_MIOLINK
/**
 * \brief SWD PIO programs for MioLink rev A.
 */
static const swd_board_program_t miolink_rev_a_programs = {
    .swd_start_prog = &miolink_rev_a_swd_start_program,
    .swd_seq_out_turnaround = &miolink_rev_a_swd_seq_out_turnaround_program,
    .swd_seq_out = &miolink_rev_a_swd_seq_out_program,
    .swd_seq_in_turnaround = &miolink_rev_a_swd_seq_in_turnaround_program,
    .swd_seq_in = &miolink_rev_a_swd_seq_in_program,
    .swd_adiv5_check_ack = &miolink_rev_a_swd_adiv5_check_ack_program,
    .swd_turnaround_float_to_drive = &miolink_rev_a_swd_turnaround_float_to_drive_program,
};

/**
 * \brief SWD PIO programs for MioLink rev B.
 */
static const swd_board_program_t miolink_rev_b_programs = {
    .swd_start_prog = &miolink_rev_b_swd_start_program,
    .swd_seq_out_turnaround = &miolink_rev_b_swd_seq_out_turnaround_program,
    .swd_seq_out = &miolink_rev_b_swd_seq_out_program,
    .swd_seq_in_turnaround = &miolink_rev_b_swd_seq_in_turnaround_program,
    .swd_seq_in = &miolink_rev_b_swd_seq_in_program,
    .swd_adiv5_check_ack = &miolink_rev_b_swd_adiv5_check_ack_program,
    .swd_turnaround_float_to_drive = &miolink_rev_b_swd_turnaround_float_to_drive_program,
};
#endif

#if PLATFORM_AUTO_DETECT || PLATFORM_BOARD_MIOLINK_PICO
/**
 * \brief SWD PIO programs for MioLink_Pico.
 */
static const swd_board_program_t miolink_pico_programs = {
    .swd_start_prog = &miolink_pico_swd_start_program,
    .swd_seq_out_turnaround = &miolink_pico_swd_seq_out_turnaround_program,
    .swd_seq_out = &miolink_pico_swd_seq_out_program,
    .swd_seq_in_turnaround = &miolink_pico_swd_seq_in_turnaround_program,
    .swd_seq_in = &miolink_pico_swd_seq_in_program,
    .swd_adiv5_check_ack = &miolink_pico_swd_adiv5_check_ack_program,
    .swd_turnaround_float_to_drive = &miolink_pico_swd_turnaround_float_to_drive_program,
};
#endif

#if PLATFORM_AUTO_DETECT || PLATFORM_PICO_BOARD || PLATFORM_PICO_W_BOARD
/**
 * \brief SWD PIO programs for Raspberry Pi Pico / Pico W.
 */
static const swd_board_program_t pico_programs = {
    .swd_start_prog = &pico_swd_start_program,
    .swd_seq_out_turnaround = &pico_swd_seq_out_turnaround_program,
    .swd_seq_out = &pico_swd_seq_out_program,
    .swd_seq_in_turnaround = &pico_swd_seq_in_turnaround_program,
    .swd_seq_in = &pico_swd_seq_in_program,
    .swd_adiv5_check_ack = &pico_swd_adiv5_check_ack_program,
    .swd_turnaround_float_to_drive = &pico_swd_turnaround_float_to_drive_program,
};
#endif

static swdio_status_t tms_dir = SWDIO_STATUS_FLOAT; /**< Cached SWDIO driver state to elide redundant turnarounds. */

/**
 * \brief \c true once \ref swdptap_init has programmed the PIO for an identified board.
 *
 * Every transport entry point bails out while this is \c false, so an unidentified board (no pin
 * map, no PIO program) answers "no response" instead of dereferencing a \c NULL program table.
 */
static bool s_swd_ready = false;

/**********************************************************************************************************************
 * Private Functions Prototypes
 **********************************************************************************************************************/

/**
 * \brief Whether the SWD programs are loaded and SM0 still belongs to SWD.
 *
 * \c jtagtap_init clears the shared instruction memory and reprograms SM0, so \ref s_swd_ready alone is stale
 * after a JTAG scan; a command issued then would feed SWD words to the JTAG program.
 *
 * \return \c true when SWD commands may be issued.
 */
static bool swdptap_is_ready(void);

/**
 * \brief Resolve the SWD PIO program set for the active board.
 *
 * \return Pointer to the board-specific program table.
 */
static const swd_board_program_t *swdtap_get_board_programs(void);

/**
 * \brief Drive the SWD pins to the post-init baseline: TCK low, SWDIO floating, TMS_DIR (if any) low.
 *
 * Shared by \ref swdptap_init and the PIO recovery hook, so the \ref tms_dir cache and the real
 * pin state cannot drift apart after a watchdog recovery interrupted a command half-way.
 *
 * \param[in] target_pins Active board pin map.
 */
static void swdptap_set_pin_baseline(const platform_target_pins_t *target_pins);

/**
 * \brief \ref tap_pio_set_recover_hook callback: restore the pin baseline and reset \ref tms_dir.
 */
static void swdptap_recover_hook(void);

/**
 * \brief Build a PIO command stream for a single seq-in/seq-out (with optional parity).
 *
 * \param[out] buffer       Destination buffer (must hold at least \ref TAP_PIO_DMA_BUF_SIZE words).
 * \param[in]  clock_cycles Number of bits to shift (0 < cycles <= 32).
 * \param[in]  data         Data word (for seq-out only).
 * \param[in]  in           \c true for seq-in, \c false for seq-out.
 * \param[in]  parity       Append parity handling sequence.
 * \return Number of words written to \a buffer.
 */
static uint8_t swdtap_prepare_pio_seq(uint32_t *buffer, uint32_t clock_cycles, uint32_t data, bool in, bool parity);

/**
 * \brief SWD bare seq-in helper (no parity) - wired into \c swd_proc.seq_in.
 *
 * \param[in] clock_cycles Number of bits to shift in; must be in 1..\ref TAP_PIO_MAX_TICKS_PER_TRANSFER.
 * \return Received value, or 0 when \a clock_cycles is out of range.
 */
static uint32_t swdptap_seq_in(size_t clock_cycles);

/**
 * \brief SWD seq-in with parity check - wired into \c swd_proc.seq_in_parity.
 *
 * \param[out] ret          Receives the value.
 * \param[in]  clock_cycles Number of bits to shift in; must be in 1..\ref TAP_PIO_MAX_TICKS_PER_TRANSFER.
 * \return \c true if parity matched; \c false on a parity mismatch or an out-of-range request.
 */
static bool swdptap_seq_in_parity(uint32_t *ret, size_t clock_cycles);

/**
 * \brief SWD seq-out helper (no parity) - wired into \c swd_proc.seq_out.
 *
 * \param[in] tms_states   Value to shift out (<= 32 bits).
 * \param[in] clock_cycles Number of bits to shift; out-of-range requests are ignored.
 */
static void swdptap_seq_out(uint32_t tms_states, size_t clock_cycles);

/**
 * \brief SWD seq-out with parity - wired into \c swd_proc.seq_out_parity.
 *
 * \param[in] tms_states   Value to shift out.
 * \param[in] clock_cycles Number of bits to shift; out-of-range requests are ignored.
 */
static void swdptap_seq_out_parity(uint32_t tms_states, size_t clock_cycles);

/**
 * \brief Build a PIO command stream that performs a complete ADIv5 read/write transaction.
 *
 * \param[out] buffer    Destination buffer.
 * \param[in]  request   ADIv5 packet request byte.
 * \param[in]  data      Word to write (write transactions only).
 * \param[in]  rnw       \c true for read, \c false for write.
 * \param[in]  check_ack Insert the ACK-check program after the request.
 * \return Number of words written to \a buffer.
 */
static uint8_t swdtap_adiv5_prepare_pio_seq(uint32_t *buffer, uint8_t request, uint32_t data, bool rnw, bool check_ack);

/**********************************************************************************************************************
 * Public Data
 **********************************************************************************************************************/

/**
 * \brief Black Magic SWD procedure vtable, pre-populated with safe guarded handlers from boot.
 *
 * Pre-populating prevents a HardFault when upstream BMDA \c remote.c dispatches \c !SI..#,
 * \c !Si..#, \c !So..#, or \c !SO..# before the first \ref swdptap_init call.
 */
swd_proc_s swd_proc = {
    .seq_in = swdptap_seq_in,
    .seq_in_parity = swdptap_seq_in_parity,
    .seq_out = swdptap_seq_out,
    .seq_out_parity = swdptap_seq_out_parity,
};

/**********************************************************************************************************************
 * Private Functions
 **********************************************************************************************************************/

static bool swdptap_is_ready(void)
{
    return ((s_swd_ready) && (tap_pio_get_transport() == TAP_PIO_TRANSPORT_SWD));
}

static const swd_board_program_t *swdtap_get_board_programs(void)
{
    const swd_board_program_t *p_board_program = NULL;
    const platform_device_type_t device_type = platform_hwtype();
    assert(device_type != PLATFORM_DEVICE_TYPE_NOT_SET);

    switch (device_type) {
#if PLATFORM_AUTO_DETECT || PLATFORM_BOARD_MIOLINK
    case PLATFORM_DEVICE_TYPE_MIOLINK: {
        const int platform_hw_version = platform_hwversion();
        if (platform_hw_version == PLATFORM_MIOLINK_REV_A) {
            p_board_program = &miolink_rev_a_programs;
        } else if (platform_hw_version == PLATFORM_MIOLINK_REV_B) {
            p_board_program = &miolink_rev_b_programs;
        } else {
            assert(false);
        }
        break;
    }
#endif

#if PLATFORM_AUTO_DETECT || PLATFORM_BOARD_MIOLINK_PICO
    case PLATFORM_DEVICE_TYPE_MIOLINK_PICO:
        if (platform_hwversion() == PLATFORM_MIOLINK_REV_A) {
            p_board_program = &miolink_pico_programs;
        } else {
            assert(false);
        }
        break;
#endif

#if PLATFORM_AUTO_DETECT || PLATFORM_PICO_BOARD || PLATFORM_PICO_W_BOARD
    case PLATFORM_DEVICE_TYPE_PICO:
    case PLATFORM_DEVICE_TYPE_PICO_W:
        p_board_program = &pico_programs;
        break;
#endif

    default:
        assert(false);
        break;
    }

    assert(p_board_program != NULL);

    return p_board_program;
}

static void swdptap_set_pin_baseline(const platform_target_pins_t *target_pins)
{
    uint32_t tms_dir_mask = 0;
    if (target_pins->tms_dir != PIN_NOT_CONNECTED) {
        tms_dir_mask = (1U << target_pins->tms_dir);
    }

    pio_sm_set_pindirs_with_mask(TAP_PIO_SWD, TAP_PIO_SM_SWD, tms_dir_mask | (1U << target_pins->tck),
        tms_dir_mask | (1U << target_pins->tck) | (1U << target_pins->tms));
    pio_sm_set_pins_with_mask(
        TAP_PIO_SWD, TAP_PIO_SM_SWD, 0, tms_dir_mask | (1U << target_pins->tck) | (1U << target_pins->tms));

    tms_dir = SWDIO_STATUS_FLOAT;
}

static void swdptap_recover_hook(void)
{
    if (swdptap_is_ready()) {
        swdptap_set_pin_baseline(platform_get_target_pins());
    }
}

static uint8_t swdtap_prepare_pio_seq(
    uint32_t *buffer, const uint32_t clock_cycles, const uint32_t data, const bool in, const bool parity)
{
    assert(buffer != NULL);
    assert((clock_cycles > 0) && (clock_cycles <= TAP_PIO_MAX_TICKS_PER_TRANSFER));

    const swd_board_program_t *p_board_programs = swdtap_get_board_programs();
    assert(p_board_programs != NULL);

    uint8_t pos = 0;

    if (in) {
        if (tms_dir == SWDIO_STATUS_DRIVE) {
            buffer[pos++] = (uint32_t)(p_board_programs->swd_seq_in_turnaround->origin);
            tms_dir = SWDIO_STATUS_FLOAT;
        } else {
            buffer[pos++] = (uint32_t)(p_board_programs->swd_seq_in->origin);
        }
    } else {
        if (tms_dir == SWDIO_STATUS_FLOAT) {
            buffer[pos++] = (uint32_t)(p_board_programs->swd_seq_out_turnaround->origin);
            tms_dir = SWDIO_STATUS_DRIVE;
        } else {
            buffer[pos++] = (uint32_t)(p_board_programs->swd_seq_out->origin);
        }
    }

    buffer[pos++] = parity ? clock_cycles : (clock_cycles - 1);

    if (parity) {
        if (in) {
            buffer[pos++] = (uint32_t)(p_board_programs->swd_turnaround_float_to_drive->origin);
            tms_dir = SWDIO_STATUS_DRIVE;
        } else {
            if (clock_cycles < TAP_PIO_MAX_TICKS_PER_TRANSFER) {
                const uint32_t mask = (1UL << clock_cycles) - 1U;
                const uint32_t masked_data = data & mask;
                const bool parity_value = (calculate_odd_parity(masked_data) != 0);
                buffer[pos++] = masked_data | (parity_value ? (1UL << clock_cycles) : 0UL);
            } else {
                const bool parity_value = (calculate_odd_parity(data) != 0);
                buffer[pos++] = data;
                buffer[pos++] = parity_value ? (1UL << 0) : 0UL;
            }
        }
    } else if (!in) {
        buffer[pos++] = data;
    }

    return pos;
}

static uint32_t swdptap_seq_in(const size_t clock_cycles)
{
    if ((!swdptap_is_ready()) || (clock_cycles == 0) || (clock_cycles > TAP_PIO_MAX_TICKS_PER_TRANSFER)) {
        return 0;
    }

    uint32_t pio_buffer[TAP_PIO_DMA_BUF_SIZE] = {0};
    const uint8_t data_amount = swdtap_prepare_pio_seq(pio_buffer, clock_cycles, 0, true, false);

    if (tap_pio_dma_send_uint32(TAP_PIO_SWD, TAP_PIO_SM_SWD, pio_buffer, data_amount) == false) {
        return 0;
    }

    uint32_t raw_value = 0;
    if (tap_pio_get_rx_timeout(TAP_PIO_SWD, TAP_PIO_SM_SWD, &raw_value) == false) {
        /* The state machine has been recovered; skip the stall wait it can no longer satisfy. */
        return 0;
    }

    const uint32_t value = (raw_value >> (TAP_PIO_MAX_TICKS_PER_TRANSFER - clock_cycles));
    const bool stall_ok = tap_pio_wait_for_tx_stall(TAP_PIO_SWD, TAP_PIO_SM_SWD);

    pio_sm_clear_fifos(TAP_PIO_SWD, TAP_PIO_SM_SWD);

    if (!stall_ok) {
        return 0;
    }

    return value;
}

static bool swdptap_seq_in_parity(uint32_t *ret, const size_t clock_cycles)
{
    if (ret == NULL) {
        return false;
    }

    if ((!swdptap_is_ready()) || (clock_cycles == 0) || (clock_cycles > TAP_PIO_MAX_TICKS_PER_TRANSFER)) {
        *ret = 0;
        return false;
    }

    uint32_t pio_buffer[TAP_PIO_DMA_BUF_SIZE] = {0};
    const uint8_t data_amount = swdtap_prepare_pio_seq(pio_buffer, clock_cycles, 0, true, true);

    if (tap_pio_dma_send_uint32(TAP_PIO_SWD, TAP_PIO_SM_SWD, pio_buffer, data_amount) == false) {
        *ret = 0;
        return false;
    }

    uint32_t value = 0;
    bool parity_read = false;

    if (clock_cycles == TAP_PIO_MAX_TICKS_PER_TRANSFER) {
        uint32_t parity_word = 0;
        if ((tap_pio_get_rx_timeout(TAP_PIO_SWD, TAP_PIO_SM_SWD, &value) == false) ||
            (tap_pio_get_rx_timeout(TAP_PIO_SWD, TAP_PIO_SM_SWD, &parity_word) == false)) {
            *ret = 0;
            return false;
        }
        parity_read = (parity_word != 0);
    } else {
        uint32_t packed = 0;
        if (tap_pio_get_rx_timeout(TAP_PIO_SWD, TAP_PIO_SM_SWD, &packed) == false) {
            *ret = 0;
            return false;
        }
        packed >>= (TAP_PIO_MAX_TICKS_PER_TRANSFER - clock_cycles - 1U);
        parity_read = ((packed & (1UL << clock_cycles)) != 0);
        value = packed & ((1UL << clock_cycles) - 1U);
    }

    const bool stall_ok = tap_pio_wait_for_tx_stall(TAP_PIO_SWD, TAP_PIO_SM_SWD);

    pio_sm_clear_fifos(TAP_PIO_SWD, TAP_PIO_SM_SWD);

    if (!stall_ok) {
        *ret = 0;
        return false;
    }

    const bool parity = (calculate_odd_parity(value) != 0);
    *ret = value;
    return parity == parity_read;
}

static void swdptap_seq_out(const uint32_t tms_states, const size_t clock_cycles)
{
    if ((!swdptap_is_ready()) || (clock_cycles == 0) || (clock_cycles > TAP_PIO_MAX_TICKS_PER_TRANSFER)) {
        return;
    }

    uint32_t pio_buffer[TAP_PIO_DMA_BUF_SIZE] = {0};
    const uint8_t data_amount = swdtap_prepare_pio_seq(pio_buffer, clock_cycles, tms_states, false, false);

    if (tap_pio_dma_send_uint32(TAP_PIO_SWD, TAP_PIO_SM_SWD, pio_buffer, data_amount)) {
        tap_pio_wait_for_tx_stall(TAP_PIO_SWD, TAP_PIO_SM_SWD);
    }

    pio_sm_clear_fifos(TAP_PIO_SWD, TAP_PIO_SM_SWD);
}

static void swdptap_seq_out_parity(const uint32_t tms_states, const size_t clock_cycles)
{
    if ((!swdptap_is_ready()) || (clock_cycles == 0) || (clock_cycles > TAP_PIO_MAX_TICKS_PER_TRANSFER)) {
        return;
    }

    uint32_t pio_buffer[TAP_PIO_DMA_BUF_SIZE] = {0};
    const uint8_t data_amount = swdtap_prepare_pio_seq(pio_buffer, clock_cycles, tms_states, false, true);

    if (tap_pio_dma_send_uint32(TAP_PIO_SWD, TAP_PIO_SM_SWD, pio_buffer, data_amount)) {
        tap_pio_wait_for_tx_stall(TAP_PIO_SWD, TAP_PIO_SM_SWD);
    }

    pio_sm_clear_fifos(TAP_PIO_SWD, TAP_PIO_SM_SWD);
}

static uint8_t swdtap_adiv5_prepare_pio_seq(
    uint32_t *buffer, const uint8_t request, const uint32_t data, const bool rnw, const bool check_ack)
{
    assert(buffer != NULL);

    const swd_board_program_t *p_board_programs = swdtap_get_board_programs();
    assert(p_board_programs != NULL);

    uint8_t pos = 0;

    if (tms_dir == SWDIO_STATUS_FLOAT) {
        buffer[pos++] = (uint32_t)(p_board_programs->swd_seq_out_turnaround->origin);
        tms_dir = SWDIO_STATUS_DRIVE;
    } else {
        buffer[pos++] = (uint32_t)(p_board_programs->swd_seq_out->origin);
    }

    buffer[pos++] = SWD_REQUEST_BITS - 1;
    buffer[pos++] = request;
    buffer[pos++] = (uint32_t)(p_board_programs->swd_seq_in_turnaround->origin);
    buffer[pos++] = SWD_ACK_BITS - 1;

    if (check_ack) {
        buffer[pos++] = (uint32_t)(p_board_programs->swd_adiv5_check_ack->origin);
        buffer[pos++] = SWD_ACK_TO_PIO_X(SWDP_ACK_OK);

        if (rnw) {
            buffer[pos++] = SWD_ADIV5_READ_DATA_PHASE_WORDS - 1;
        } else {
            buffer[pos++] = SWD_ADIV5_WRITE_DATA_PHASE_WORDS - 1;
        }
    }

    if (rnw) {
        buffer[pos++] = (uint32_t)(p_board_programs->swd_seq_in->origin);
        buffer[pos++] = SWD_DATA_AND_PARITY_BITS - 1;
        buffer[pos++] = (uint32_t)(p_board_programs->swd_seq_out_turnaround->origin);
        buffer[pos++] = TARGET_SWD_IDLE_CYCLES - 1;
        buffer[pos++] = SWD_IDLE_DATA;
    } else {
        buffer[pos++] = (uint32_t)(p_board_programs->swd_seq_out_turnaround->origin);
        buffer[pos++] = SWD_DATA_AND_PARITY_BITS + TARGET_SWD_IDLE_CYCLES - 1;
        buffer[pos++] = data;
        buffer[pos++] = ((calculate_odd_parity(data) != 0) ? (1 << 0) : 0);
    }

    return pos;
}

/**********************************************************************************************************************
 * Public Functions
 **********************************************************************************************************************/

/**
 * \brief Configure the SWD PIO program/state machine for the active board and populate \c swd_proc.
 */
void swdptap_init(void)
{
    adiv5_write_pacing_reset();

    const platform_target_pins_t *target_pins = platform_get_target_pins();
    assert(target_pins != NULL);

    /* Without an identified board every pin is PIN_NOT_CONNECTED; check before touching TDI/TDO
     * or PIO machines. Not gdb_out: BMDA's "!SS#" calls here too, while GDB's "monitor swdp_scan"
     * already reports the refusal in adiv5_swd_scan_targetid. */
    if (platform_board_is_identified() == false) {
        s_swd_ready = false;
        swd_proc.seq_in = swdptap_seq_in;
        swd_proc.seq_in_parity = swdptap_seq_in_parity;
        swd_proc.seq_out = swdptap_seq_out;
        swd_proc.seq_out_parity = swdptap_seq_out_parity;
        DEBUG_WARN("Board not identified (unknown hardware revision straps): SWD is unavailable\n");
        return;
    }

    /* Release JTAG's PIO ownership of TDI/TDO before waking target_serial so TDI is not left
     * actively driven low by PIO0 when UART-on-TDI/TDO is disabled. Keep weak pull-ups enabled so
     * the 74LVC2T45DC input on MioLink/MioLink_Pico never floats next to TCK and holds idle HIGH. */
    if (tap_pio_get_transport() == TAP_PIO_TRANSPORT_JTAG) {
        if (target_pins->tdi != PIN_NOT_CONNECTED) {
            gpio_init(target_pins->tdi);
            gpio_set_pulls(target_pins->tdi, true, false);
        }
        if (target_pins->tdo != PIN_NOT_CONNECTED) {
            gpio_init(target_pins->tdo);
            gpio_set_pulls(target_pins->tdo, true, false);
        }
    }

    /* SWD does not use TDI/TDO; release the JTAG-side lockout so the target-serial bridge
     * can rebind TDI/TDO as a UART if the user has previously enabled UART-on-TDI/TDO. */
    target_serial_tap_release_tdi_tdo();

    tap_pio_disable_all_machines(TAP_PIO_SWD);

    /* The vtable always points at real functions; they bail out while s_swd_ready is false, so
     * upstream code that calls through swd_proc after a refused init cannot hit a NULL pointer. */
    s_swd_ready = false;
    swd_proc.seq_in = swdptap_seq_in;
    swd_proc.seq_in_parity = swdptap_seq_in_parity;
    swd_proc.seq_out = swdptap_seq_out;
    swd_proc.seq_out_parity = swdptap_seq_out_parity;

    /* Replace the default power-on pad pull-down with an internal pull-up on TMS so both
     * direct-wired SWDIO and the 74LVC2T45DC MCU-side input stay HIGH when TMS floats. */
    gpio_disable_pulls(target_pins->tck);
    gpio_set_slew_rate(target_pins->tck, GPIO_SLEW_RATE_FAST);
    gpio_set_pulls(target_pins->tms, true, false);
    gpio_set_slew_rate(target_pins->tms, GPIO_SLEW_RATE_FAST);

    swdptap_set_pin_baseline(target_pins);

    if (target_pins->tms_dir != PIN_NOT_CONNECTED) {
        gpio_disable_pulls(target_pins->tms_dir);
        gpio_set_slew_rate(target_pins->tms_dir, GPIO_SLEW_RATE_FAST);
        pio_gpio_init(TAP_PIO_SWD, target_pins->tms_dir);
    }

    pio_gpio_init(TAP_PIO_SWD, target_pins->tck);
    pio_gpio_init(TAP_PIO_SWD, target_pins->tms);

    pio_sm_config swd_program_config = pio_get_default_sm_config();

    const swd_board_program_t *p_board_programs = swdtap_get_board_programs();
    assert(p_board_programs != NULL);

    if (target_pins->tdo != PIN_NOT_CONNECTED) {
        tap_pio_enable_input_sync(TAP_PIO_SWD, target_pins->tdo);
    }
    tap_pio_disable_input_sync(TAP_PIO_SWD, target_pins->tms);

    pio_clear_instruction_memory(TAP_PIO_SWD);

    pio_add_program_at_offset(TAP_PIO_SWD, p_board_programs->swd_start_prog, p_board_programs->swd_start_prog->origin);
    pio_add_program_at_offset(
        TAP_PIO_SWD, p_board_programs->swd_seq_out_turnaround, p_board_programs->swd_seq_out_turnaround->origin);
    pio_add_program_at_offset(TAP_PIO_SWD, p_board_programs->swd_seq_out, p_board_programs->swd_seq_out->origin);
    pio_add_program_at_offset(
        TAP_PIO_SWD, p_board_programs->swd_seq_in_turnaround, p_board_programs->swd_seq_in_turnaround->origin);
    pio_add_program_at_offset(TAP_PIO_SWD, p_board_programs->swd_seq_in, p_board_programs->swd_seq_in->origin);
    pio_add_program_at_offset(
        TAP_PIO_SWD, p_board_programs->swd_adiv5_check_ack, p_board_programs->swd_adiv5_check_ack->origin);
    pio_add_program_at_offset(TAP_PIO_SWD, p_board_programs->swd_turnaround_float_to_drive,
        p_board_programs->swd_turnaround_float_to_drive->origin);

    sm_config_set_set_pins(&swd_program_config, target_pins->swd_pio_set_pin_base, target_pins->swd_pio_set_pin_count);
    sm_config_set_sideset(
        &swd_program_config, target_pins->swd_pio_sideset_pin_count + SWD_PIO_SIDESET_OPTIONAL_BIT, true, false);
    sm_config_set_sideset_pins(&swd_program_config, target_pins->swd_pio_sideset_pin_base);
    sm_config_set_in_pins(&swd_program_config, target_pins->tms);
    sm_config_set_out_pins(&swd_program_config, target_pins->tms, 1);
    sm_config_set_out_shift(&swd_program_config, true, true, 32);
    sm_config_set_in_shift(&swd_program_config, true, true, 32);
    sm_config_set_wrap(&swd_program_config, p_board_programs->swd_start_prog->origin,
        p_board_programs->swd_turnaround_float_to_drive->origin +
            p_board_programs->swd_turnaround_float_to_drive->length - 1);

    tap_pio_set_restart_pc(TAP_PIO_SWD, TAP_PIO_SM_SWD, (uint32_t)p_board_programs->swd_start_prog->origin);
    tap_pio_set_recover_hook(TAP_PIO_SWD, TAP_PIO_SM_SWD, swdptap_recover_hook);

    pio_sm_init(TAP_PIO_SWD, TAP_PIO_SM_SWD, p_board_programs->swd_start_prog->origin, &swd_program_config);
    /* Reapply the exact requested frequency after pio_sm_init() resets CLKDIV to 1.0. */
    platform_max_frequency_restore();
    pio_sm_set_enabled(TAP_PIO_SWD, TAP_PIO_SM_SWD, true);

    tms_dir = SWDIO_STATUS_FLOAT;
    s_swd_ready = true;
    tap_pio_set_transport(TAP_PIO_TRANSPORT_SWD);
}

void swdptap_seq_out_buffer(const uint32_t *const tms_states, const size_t clock_cycles)
{
    if ((!swdptap_is_ready()) || (tms_states == NULL) || (clock_cycles == 0)) {
        return;
    }

    const swd_board_program_t *p_board_programs = swdtap_get_board_programs();
    assert(p_board_programs != NULL);

    size_t issued_cycles = 0;

    while (issued_cycles < clock_cycles) {
        const size_t remaining_cycles = clock_cycles - issued_cycles;
        const size_t cmd_cycles =
            ((remaining_cycles > SWD_SEQ_OUT_BUFFER_MAX_CYCLES) ? (size_t)SWD_SEQ_OUT_BUFFER_MAX_CYCLES :
                                                                  remaining_cycles);
        const size_t data_count = SWD_CYCLES_TO_WORDS(cmd_cycles);

        uint32_t pio_buffer[TAP_PIO_DMA_BUF_SIZE] = {0};
        uint8_t data_amount = 0;

        if (tms_dir == SWDIO_STATUS_FLOAT) {
            pio_buffer[data_amount++] = (uint32_t)(p_board_programs->swd_seq_out_turnaround->origin);
            tms_dir = SWDIO_STATUS_DRIVE;
        } else {
            pio_buffer[data_amount++] = (uint32_t)(p_board_programs->swd_seq_out->origin);
        }

        pio_buffer[data_amount++] = cmd_cycles - 1;

        /* Commands are word-aligned, so issued_cycles / 32 is this command's payload offset. */
        memcpy(&(pio_buffer[data_amount]), &(tms_states[issued_cycles / TAP_PIO_MAX_TICKS_PER_TRANSFER]),
            data_count * sizeof(pio_buffer[0]));

        data_amount += data_count;

        const bool stalled = ((tap_pio_dma_send_uint32(TAP_PIO_SWD, TAP_PIO_SM_SWD, pio_buffer, data_amount)) &&
            (tap_pio_wait_for_tx_stall(TAP_PIO_SWD, TAP_PIO_SM_SWD)));

        pio_sm_clear_fifos(TAP_PIO_SWD, TAP_PIO_SM_SWD);

        if (stalled == false) {
            /* Recovered by the watchdog; the remaining commands would only time out too. */
            break;
        }

        issued_cycles += cmd_cycles;
    }
}

uint8_t swdtap_adiv5_write_no_check(const uint8_t request, const uint32_t data)
{
    if (!swdptap_is_ready()) {
        return SWDP_ACK_NO_RESPONSE;
    }

    uint32_t pio_buffer[TAP_PIO_DMA_BUF_SIZE] = {0};
    const uint8_t data_amount = swdtap_adiv5_prepare_pio_seq(pio_buffer, request, data, false, false);

    if (tap_pio_dma_send_uint32(TAP_PIO_SWD, TAP_PIO_SM_SWD, pio_buffer, data_amount) == false) {
        return SWDP_ACK_NO_RESPONSE;
    }

    uint32_t ack_word = 0;
    if (tap_pio_get_rx_timeout(TAP_PIO_SWD, TAP_PIO_SM_SWD, &ack_word) == false) {
        return SWDP_ACK_NO_RESPONSE;
    }

    const uint8_t ack = SWD_ACK_FROM_FIFO_WORD(ack_word);
    if (tap_pio_wait_for_tx_stall(TAP_PIO_SWD, TAP_PIO_SM_SWD) == false) {
        return SWDP_ACK_NO_RESPONSE;
    }

    pio_sm_clear_fifos(TAP_PIO_SWD, TAP_PIO_SM_SWD);

    return ack;
}

uint8_t swdtap_adiv5_read_no_check(const uint8_t request, uint32_t *data)
{
    assert(data != NULL);

    *data = 0;
    if (!swdptap_is_ready()) {
        return SWDP_ACK_NO_RESPONSE;
    }

    uint32_t pio_buffer[TAP_PIO_DMA_BUF_SIZE] = {0};
    const uint8_t data_amount = swdtap_adiv5_prepare_pio_seq(pio_buffer, request, 0, true, false);

    if (tap_pio_dma_send_uint32(TAP_PIO_SWD, TAP_PIO_SM_SWD, pio_buffer, data_amount) == false) {
        return SWDP_ACK_NO_RESPONSE;
    }

    uint32_t ack_word = 0;
    uint32_t parity_word = 0;
    if ((tap_pio_get_rx_timeout(TAP_PIO_SWD, TAP_PIO_SM_SWD, &ack_word) == false) ||
        (tap_pio_get_rx_timeout(TAP_PIO_SWD, TAP_PIO_SM_SWD, data) == false) ||
        (tap_pio_get_rx_timeout(TAP_PIO_SWD, TAP_PIO_SM_SWD, &parity_word) == false)) {
        *data = 0;
        return SWDP_ACK_NO_RESPONSE;
    }

    const uint8_t ack = SWD_ACK_FROM_FIFO_WORD(ack_word);
    if (tap_pio_wait_for_tx_stall(TAP_PIO_SWD, TAP_PIO_SM_SWD) == false) {
        *data = 0U;
        return SWDP_ACK_NO_RESPONSE;
    }

    pio_sm_clear_fifos(TAP_PIO_SWD, TAP_PIO_SM_SWD);

    const bool parity_ok = ((parity_word != 0U) == (calculate_odd_parity(*data) != 0U));
    if ((ack == SWDP_ACK_OK) && (!parity_ok)) {
        *data = 0U;
        return SWDP_ACK_NO_RESPONSE;
    }

    return ack;
}

uint8_t swdtap_adiv5_write_check(const uint8_t request, const uint32_t data)
{
    if (!swdptap_is_ready()) {
        return SWDP_ACK_NO_RESPONSE;
    }

    uint32_t pio_buffer[TAP_PIO_DMA_BUF_SIZE] = {0};
    const uint8_t data_amount = swdtap_adiv5_prepare_pio_seq(pio_buffer, request, data, false, true);

    if (tap_pio_dma_send_uint32(TAP_PIO_SWD, TAP_PIO_SM_SWD, pio_buffer, data_amount) == false) {
        return SWDP_ACK_NO_RESPONSE;
    }

    uint32_t ack_word = 0;
    if (tap_pio_get_rx_timeout(TAP_PIO_SWD, TAP_PIO_SM_SWD, &ack_word) == false) {
        return SWDP_ACK_NO_RESPONSE;
    }

    const uint8_t ack = SWD_ACK_FROM_FIFO_WORD(ack_word);
    if (tap_pio_wait_for_tx_stall(TAP_PIO_SWD, TAP_PIO_SM_SWD) == false) {
        return SWDP_ACK_NO_RESPONSE;
    }

    pio_sm_clear_fifos(TAP_PIO_SWD, TAP_PIO_SM_SWD);

    return ack;
}

uint8_t swdtap_adiv5_read_check(const uint8_t request, uint32_t *data, bool *parity)
{
    assert(data != NULL);

    *data = 0U;
    if (parity != NULL) {
        *parity = false;
    }

    if (!swdptap_is_ready()) {
        return SWDP_ACK_NO_RESPONSE;
    }

    uint32_t pio_buffer[TAP_PIO_DMA_BUF_SIZE] = {0};
    const uint8_t data_amount = swdtap_adiv5_prepare_pio_seq(pio_buffer, request, 0, true, true);

    if (tap_pio_dma_send_uint32(TAP_PIO_SWD, TAP_PIO_SM_SWD, pio_buffer, data_amount) == false) {
        return SWDP_ACK_NO_RESPONSE;
    }

    uint32_t ack_word = 0;
    if (tap_pio_get_rx_timeout(TAP_PIO_SWD, TAP_PIO_SM_SWD, &ack_word) == false) {
        return SWDP_ACK_NO_RESPONSE;
    }

    const uint8_t ack = SWD_ACK_FROM_FIFO_WORD(ack_word);

    if (ack == SWDP_ACK_OK) {
        uint32_t parity_word = 0;
        if ((tap_pio_get_rx_timeout(TAP_PIO_SWD, TAP_PIO_SM_SWD, data) == false) ||
            (tap_pio_get_rx_timeout(TAP_PIO_SWD, TAP_PIO_SM_SWD, &parity_word) == false)) {
            *data = 0;
            return SWDP_ACK_NO_RESPONSE;
        }

        const bool parity_value = ((parity_word != 0) == (calculate_odd_parity(*data) != 0));
        if (parity != NULL) {
            *parity = parity_value;
        }
    }

    if (tap_pio_wait_for_tx_stall(TAP_PIO_SWD, TAP_PIO_SM_SWD) == false) {
        *data = 0U;
        if (parity != NULL) {
            *parity = false;
        }
        return SWDP_ACK_NO_RESPONSE;
    }

    pio_sm_clear_fifos(TAP_PIO_SWD, TAP_PIO_SM_SWD);

    return ack;
}
