/*
 * This file is part of the MioLink project.
 *
 * Copyright (C) 2024 Dmitry Rezvanov <dmitry.rezvanov@yandex.ru>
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

#ifndef MIOLINK_TAP_PIO_H
#define MIOLINK_TAP_PIO_H

/**********************************************************************************************************************
 * Public Includes
 **********************************************************************************************************************/

#include "general.h"

#include "hardware/pio.h"
#include "pico/time.h"

/**********************************************************************************************************************
 * Public Definitions
 **********************************************************************************************************************/

#define TAP_PIO_DMA_BUF_SIZE (16) /**< Size of the DMA buffer for PIO operations. */

/**
 * \brief Fixed part of the watchdog budget for one PIO TAP operation, in microseconds.
 *
 * Covers task preemption and the per-command PIO / DMA overhead. The transfer's own duration is
 * added on top by \ref tap_pio_operation_timeout_us, because the interface clock is
 * user-selectable down to \c max_interface_freq/65536 - a few hundred Hz - where a full staging
 * buffer legitimately takes seconds and any fixed bound would abort valid transfers.
 */
#define TAP_PIO_OPERATION_TIMEOUT_BASE_US (500U * 1000U)

/**
 * \brief Maximum number of SWD/JTAG shift ticks carried by one 32-bit PIO FIFO word.
 *
 * PIO TX/RX FIFO entries are 32-bit, so one entry drives at most 32 clock cycles. Per-call
 * \c clock_cycles / \c ticks arguments to the TAP shift helpers are bounded by this value;
 * longer sequences are split into multiple words by the caller.
 */
#define TAP_PIO_MAX_TICKS_PER_TRANSFER (32)

/**
 * \brief Upper bound on the interface clocks one full staging buffer can request.
 *
 * Used to size the watchdog budget without threading a per-call tick count through every helper.
 */
#define TAP_PIO_MAX_TICKS_PER_BUFFER (TAP_PIO_DMA_BUF_SIZE * TAP_PIO_MAX_TICKS_PER_TRANSFER)

/**********************************************************************************************************************
 * Public Types
 **********************************************************************************************************************/

/**
 * \brief State machine index for SWD and JTAG operations.
 */
typedef enum {
    TAP_PIO_SM_SWD = 0,              /**< State machine slot for the SWD program. */
    TAP_PIO_SM_JTAG_TDI_TDO_SEQ = 0, /**< State machine slot for the JTAG TDI/TDO shift program (shared with SWD). */
    TAP_PIO_SM_JTAG_TMS_SEQ = 1,     /**< State machine slot for the JTAG TMS shift program. */
} tap_pio_sm_t;

/**
 * \brief Transport whose programs currently occupy the TAP PIO block.
 */
typedef enum {
    TAP_PIO_TRANSPORT_NONE = 0, /**< No transport has programmed the block yet. */
    TAP_PIO_TRANSPORT_SWD,      /**< \c swdptap_init ran last; SM0 executes the SWD programs. */
    TAP_PIO_TRANSPORT_JTAG,     /**< \c jtagtap_init ran last; SM0/SM1 execute the JTAG program. */
} tap_pio_transport_t;

/**********************************************************************************************************************
 * Public Functions
 **********************************************************************************************************************/

/**
 * \brief Bypass input synchronizers for one GPIO used as a PIO input.
 *
 * \param[in] pio PIO block instance.
 * \param[in] pin Pin index (0-based) within the PIO GPIO mapping.
 */
static inline void tap_pio_disable_input_sync(PIO pio, uint32_t pin)
{
    check_pio_param(pio);

    pio->input_sync_bypass |= (1UL << pin);
}

/**
 * \brief Re-enable 2-stage input synchronizers for one GPIO on the given PIO block.
 *
 * \param[in] pio PIO block instance.
 * \param[in] pin Pin index (0-based) within the PIO GPIO mapping.
 */
static inline void tap_pio_enable_input_sync(PIO pio, uint32_t pin)
{
    check_pio_param(pio);

    pio->input_sync_bypass &= ~(1UL << pin);
}

/**
 * \brief Disable every state machine on the given PIO block.
 *
 * \param[in] pio PIO block instance.
 */
static inline void tap_pio_disable_all_machines(PIO pio)
{
    check_pio_param(pio);

    for (uint32_t i = 0; i < NUM_PIO_STATE_MACHINES; i++) {
        pio_sm_set_enabled(pio, i, false);
    }
}

/**
 * \brief Read PIO interrupt status register \c ints0.
 *
 * \param[in] pio PIO block instance.
 * \return Raw \c INTS0 value (pending IRQ flags for IRQ0 mapping).
 */
static inline uint32_t tap_pio_get_irq0_status(PIO pio)
{
    check_pio_param(pio);

    return pio->ints0;
}

/**********************************************************************************************************************
 * Public Functions Prototypes
 **********************************************************************************************************************/

/**
 * \brief Watchdog budget for one PIO TAP operation, in microseconds.
 *
 * \ref TAP_PIO_OPERATION_TIMEOUT_BASE_US plus the time a full staging buffer needs at the
 * programmed interface frequency, so lowering the SWD/JTAG clock cannot turn a valid transfer into
 * a timeout. Cached and refreshed by \ref tap_pio_set_sm_freq, since the polling loops read it
 * several times per transaction.
 *
 * \return Budget in microseconds, to be compared against a \c time_us_32 delta.
 */
uint32_t tap_pio_operation_timeout_us(void);

/**
 * \brief Recovery hook type; see \ref tap_pio_set_recover_hook.
 */
typedef void (*tap_pio_recover_hook_t)(void);

/**
 * \brief Record which transport programmed the TAP PIO block last.
 *
 * SWD and JTAG share the block and each init clears its instruction memory, so the other transport's
 * entry points must refuse to run until their own init has programmed it again.
 *
 * \param[in] transport Transport whose init just completed.
 */
void tap_pio_set_transport(tap_pio_transport_t transport);

/**
 * \brief Transport that programmed the TAP PIO block last.
 *
 * \return Value recorded by \ref tap_pio_set_transport; \ref TAP_PIO_TRANSPORT_NONE before the first init.
 */
tap_pio_transport_t tap_pio_get_transport(void);

/**
 * \brief Check the JTAG transport after a multi-step operation using void TAP callbacks.
 *
 * \return \c true when JTAG owns the block and no PIO timeout requires a TAP reset.
 */
bool jtagtap_is_ready(void);

/**
 * \brief Claim every state machine of \a pio for the TAP, once.
 *
 * The TAP owns the whole block: it clears its instruction memory and reprograms all dividers, so
 * no other SDK user (e.g. the CYW43 PIO SPI on Pico W) may be handed a machine on it. Claiming
 * all four machines makes \c pio_claim_free_sm_and_add_program_for_gpio_range skip the block
 * regardless of the SDK's search order. Call before any other PIO user initialises.
 *
 * \param[in] pio PIO block instance.
 */
void tap_pio_claim_block(PIO pio);

/**
 * \brief Return a stuck PIO state machine to a known state.
 *
 * Stops the SM, drains both FIFOs, runs \c pio_sm_restart (clears the shift counters, delay,
 * latched \c EXEC instruction and IRQ wait; X/Y and the PC are left alone), restarts the clock
 * divider, jumps the PC back to the entry point registered by \ref tap_pio_set_restart_pc, then
 * calls the transport's recovery hook (\ref tap_pio_set_recover_hook) while the SM is still
 * stopped. The SM's enable state is preserved, since SWD keeps its machine running between
 * commands while JTAG does not.
 *
 * \param[in] pio PIO block instance.
 * \param[in] sm  State machine index.
 */
void tap_pio_recover_sm(PIO pio, uint32_t sm);

/**
 * \brief Register a transport callback run by \ref tap_pio_recover_sm after the PC jump.
 *
 * The transport uses it to force its pins and any cached pin state (e.g. the SWDIO direction
 * cache) back to the post-init baseline, since a recovery can interrupt a command half-way.
 *
 * \param[in] pio  PIO block instance.
 * \param[in] sm   State machine index.
 * \param[in] hook Callback, or \c NULL to clear.
 */
void tap_pio_set_recover_hook(PIO pio, uint32_t sm, tap_pio_recover_hook_t hook);

/**
 * \brief Register the instruction \ref tap_pio_recover_sm jumps to for a state machine.
 *
 * Call from the transport's init (\c swdptap_init / \c jtagtap_init) with the same program entry
 * point passed to \c pio_sm_init. Defaults to 0 when never set.
 *
 * \param[in] pio PIO block instance.
 * \param[in] sm  State machine index.
 * \param[in] pc  Program-memory address to resume from after a recovery.
 */
void tap_pio_set_restart_pc(PIO pio, uint32_t sm, uint32_t pc);

/**
 * \brief Busy-wait until the TX stall sticky flag is set for a state machine.
 *
 * Clears the sticky flag first, then polls until the SM stalls on an empty TX FIFO. On expiry of
 * \ref tap_pio_operation_timeout_us the SM is recovered rather than left wedged.
 *
 * \param[in] pio PIO block instance.
 * \param[in] sm  State machine index.
 * \return \c true when the stall was observed; \c false on timeout, after recovering the SM.
 */
bool tap_pio_wait_for_tx_stall(PIO pio, uint32_t sm);

/**
 * \brief Read one word from a state machine's RX FIFO, bounded by the TAP watchdog budget.
 *
 * Replaces \c pio_sm_get_blocking on the TAP paths: an unbounded read lets a wedged SM hang the
 * GDB task forever.
 *
 * \param[in]  pio   PIO block instance.
 * \param[in]  sm    State machine index.
 * \param[out] value Receives the word read; set to 0 on timeout.
 * \return \c true when a word was read; \c false on timeout, after recovering the SM.
 */
bool tap_pio_get_rx_timeout(PIO pio, uint32_t sm, uint32_t *value);

/**
 * \brief DMA-transfer 32-bit words from RAM into a PIO TX FIFO (blocking).
 *
 * \param[in] pio          PIO block instance.
 * \param[in] sm           State machine index driving the TX FIFO.
 * \param[in] buffer_send  Source buffer; must not be \c NULL.
 * \param[in] data_amount  Number of 32-bit words to send; must be greater than 0 and at most \ref TAP_PIO_DMA_BUF_SIZE.
 * \return \c true when the DMA drained; \c false when the watchdog fired and the SM was recovered,
 *         in which case the caller must not wait for the results of this command.
 */
bool tap_pio_dma_send_uint32(PIO pio, uint32_t sm, const uint32_t *buffer_send, const uint32_t data_amount);

/**
 * \brief DMA-send 32-bit words to PIO TX while draining the RX FIFO (blocking).
 *
 * \param[in]  pio                 PIO block instance.
 * \param[in]  sm                  State machine index.
 * \param[in]  buffer_send         Source buffer for TX; must not be \c NULL.
 * \param[out] buffer_recv         Optional buffer for captured RX words; may be \c NULL to discard.
 * \param[in]  data_amount         Number of 32-bit words to DMA to TX; must be greater than 0 and
 *                                 at most \ref TAP_PIO_DMA_BUF_SIZE.
 * \param[in]  data_amount_to_read Maximum number of RX words to store in \a buffer_recv.
 * \param[out] received            Number of 32-bit words read from the RX FIFO; may be \c NULL. Can
 *                                 exceed \a data_amount_to_read because the loop keeps draining the
 *                                 RX FIFO while the TX DMA is busy; surplus words are discarded.
 * \return \c true when the transfer completed; \c false when the watchdog fired and the SM was recovered.
 */
bool tap_pio_dma_send_recv_uint32(PIO pio, uint32_t sm, const uint32_t *buffer_send, uint32_t *buffer_recv,
    const uint32_t data_amount, const uint32_t data_amount_to_read, uint32_t *received);

/**
 * \brief DMA-transfer bytes from RAM into a PIO TX FIFO (blocking).
 *
 * \param[in] pio          PIO block instance.
 * \param[in] sm           State machine index.
 * \param[in] buffer_send  Source buffer; must not be \c NULL.
 * \param[in] data_amount  Byte count; must be greater than 0 and at most \ref TAP_PIO_DMA_BUF_SIZE.
 * \return \c true when the DMA drained; \c false when the watchdog fired and the SM was recovered.
 */
bool tap_pio_dma_send_uint8(PIO pio, uint32_t sm, const uint8_t *buffer_send, uint32_t data_amount);

/**
 * \brief DMA-send bytes to PIO TX while draining the RX FIFO (blocking).
 *
 * Each stored RX byte is taken from the high byte of the 32-bit word read from the SM RX FIFO.
 *
 * \param[in]  pio                 PIO block instance.
 * \param[in]  sm                  State machine index.
 * \param[in]  buffer_send         Source buffer for TX; must not be \c NULL.
 * \param[out] buffer_recv         Optional buffer for captured RX bytes; may be \c NULL to discard.
 * \param[in]  data_amount         Bytes to DMA to TX; must be greater than 0 and at most \ref TAP_PIO_DMA_BUF_SIZE.
 * \param[in]  data_amount_to_read Maximum number of RX bytes to store in \a buffer_recv.
 * \param[out] received            Number of RX FIFO reads performed; may be \c NULL. Can exceed
 *                                 \a data_amount_to_read (see \ref tap_pio_dma_send_recv_uint32).
 * \return \c true when the transfer completed; \c false when the watchdog fired and the SM was recovered.
 */
bool tap_pio_dma_send_recv_uint8(PIO pio, uint32_t sm, const uint8_t *buffer_send, uint8_t *buffer_recv,
    uint32_t data_amount, uint32_t data_amount_to_read, uint32_t *received);

/**
 * \brief Set a state machine clock divider from a desired frequency and hardware limits.
 *
 * Clamps \a freq to the range from \c max_interface_freq/65536 through \a max_interface_freq, computes
 * the integer/fractional divider (rounded up in 16.8 fixed point so the resulting clock never exceeds
 * \a freq), applies it, restarts the SM clock divider, and updates the transfer watchdog timeout.
 *
 * \param[in] pio                PIO block instance.
 * \param[in] sm                 State machine index.
 * \param[in] freq               Requested SM frequency (Hz), clamped as above.
 * \param[in] max_interface_freq Upper frequency bound used for divider math (Hz); also caps \a freq.
 * \return Effective SM frequency in Hz after clamping and 16.8 fixed-point divider quantisation.
 */
uint32_t tap_pio_set_sm_freq(PIO pio, uint32_t sm, uint32_t freq, uint32_t max_interface_freq);

/**
 * \brief Read the actual SM frequency back from the current \c CLKDIV register value.
 *
 * Inverts the 16.8 fixed-point divider programmed by \ref tap_pio_set_sm_freq. Use this in
 * place of caching the requested frequency: the divider math quantises to a 1/256 step,
 * so the achievable rate differs slightly from the value originally passed in.
 *
 * \param[in] pio                PIO block instance.
 * \param[in] sm                 State machine index.
 * \param[in] max_interface_freq Same value most recently passed to \ref tap_pio_set_sm_freq
 *                               for this SM. The function does not derive it from hardware.
 * \return Currently active interface frequency in Hz, derived from the SM's \c CLKDIV register.
 */
uint32_t tap_pio_get_sm_freq(PIO pio, uint32_t sm, uint32_t max_interface_freq);

#endif /* MIOLINK_TAP_PIO_H */
