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

/**********************************************************************************************************************
 * Private Includes
 **********************************************************************************************************************/

#include "general.h"

#include "hardware/dma.h"
#include "hardware/pio.h"
#include "hardware/sync.h"
#include "dma_ex.h"

#include "platform.h"

#include "tap_pio.h"

/**********************************************************************************************************************
 * Private Data
 **********************************************************************************************************************/

/**
 * \brief DMA channel claimed for PIO TX transfers; \ref DMA_EX_CHANNEL_UNCLAIMED until first use.
 *
 * \note A single channel is shared by both SWD and JTAG TAP transports. This is safe only because
 *       Black Magic drives the TAP exclusively from the GDB task (BMP probes never run SWD and
 *       JTAG concurrently - selecting one transport reconfigures the same \c pio0 block via
 *       \c swdptap_init / \c jtagtap_init, and only one is active at a time). If a future caller
 *       ever needs concurrent TAP DMA - including from a different task or core - this channel
 *       must be split per transport (and per state machine) before any concurrent submission.
 */
static int pio_dma_channel = DMA_EX_CHANNEL_UNCLAIMED;

/**
 * \brief Program entry point \ref tap_pio_recover_sm jumps to, per PIO block and state machine.
 *
 * Populated by \ref tap_pio_set_restart_pc from the transport init; 0 until then, which is the
 * first instruction of every TAP program anyway.
 */
static uint16_t s_restart_pc[NUM_PIOS][NUM_PIO_STATE_MACHINES] = {0};

/**
 * \brief Transport recovery hooks, per PIO block and state machine; \c NULL when none is registered.
 */
static tap_pio_recover_hook_t s_recover_hook[NUM_PIOS][NUM_PIO_STATE_MACHINES] = {0};

/**
 * \brief Bitmask of PIO block indices whose state machines \ref tap_pio_claim_block already claimed.
 */
static uint32_t s_claimed_blocks = 0;

/**
 * \brief Cached watchdog budget, refreshed by \ref tap_pio_set_sm_freq.
 *
 * Recomputed on every frequency change rather than per transfer: the TAP polling loops read it
 * several times per SWD transaction, and deriving it involves two 64-bit divisions.
 * \ref TAP_PIO_OPERATION_TIMEOUT_BASE_US alone until the first frequency is programmed.
 */
static uint32_t s_operation_timeout_us = TAP_PIO_OPERATION_TIMEOUT_BASE_US;

/**
 * \brief Transport whose programs occupy the TAP PIO block; see \ref tap_pio_set_transport.
 */
static tap_pio_transport_t s_transport = TAP_PIO_TRANSPORT_NONE;

/**********************************************************************************************************************
 * Private Functions Prototypes
 **********************************************************************************************************************/

/**
 * \brief Wait for the shared TAP DMA channel to drain, bounded by the watchdog budget.
 *
 * \param[in] pio PIO block instance fed by the channel.
 * \param[in] sm  State machine index fed by the channel.
 * \return \c true when the channel drained; \c false after a timeout, with the SM recovered.
 */
static bool tap_pio_dma_wait_for_finish(PIO pio, uint32_t sm);

/**
 * \brief Program the shared TAP DMA channel for one TX FIFO transfer and start it.
 *
 * \param[in] pio         PIO block instance.
 * \param[in] sm          State machine index.
 * \param[in] buffer_send Source buffer.
 * \param[in] data_amount Number of transfers.
 * \param[in] size        DMA transfer width.
 */
static void tap_pio_dma_start(
    PIO pio, uint32_t sm, const void *buffer_send, uint32_t data_amount, enum dma_channel_transfer_size size);

/**********************************************************************************************************************
 * Private Functions
 **********************************************************************************************************************/

static bool tap_pio_dma_wait_for_finish(PIO pio, uint32_t sm)
{
    const uint32_t timeout_us = tap_pio_operation_timeout_us();
    const uint32_t start_us = time_us_32();

    while (dma_channel_is_busy(pio_dma_channel)) {
        if ((time_us_32() - start_us) >= timeout_us) {
            dma_ex_channel_abort_safe((uint32_t)pio_dma_channel);
            tap_pio_recover_sm(pio, sm);
            return false;
        }
    }

    return true;
}

static void tap_pio_dma_start(PIO pio, uint32_t sm, const void *buffer_send, const uint32_t data_amount,
    const enum dma_channel_transfer_size size)
{
    dma_ex_claim_channel_if_unclaimed(&pio_dma_channel);

    dma_channel_config tx_config = dma_channel_get_default_config(pio_dma_channel);
    channel_config_set_transfer_data_size(&tx_config, size);
    channel_config_set_read_increment(&tx_config, true);
    channel_config_set_write_increment(&tx_config, false);

    channel_config_set_dreq(&tx_config, pio_get_dreq(pio, sm, true));

    /* Ensure non-volatile caller writes to buffer_send are visible before DMA reads them. */
    __dmb();
    dma_channel_configure(pio_dma_channel, &tx_config, &(pio->txf[sm]), buffer_send, data_amount, true);
}

/**********************************************************************************************************************
 * Public Functions
 **********************************************************************************************************************/

uint32_t tap_pio_operation_timeout_us(void)
{
    return s_operation_timeout_us;
}

void tap_pio_set_transport(const tap_pio_transport_t transport)
{
    s_transport = transport;
}

tap_pio_transport_t tap_pio_get_transport(void)
{
    return s_transport;
}

void tap_pio_claim_block(PIO pio)
{
    check_pio_param(pio);

    const uint32_t block_bit = (1UL << pio_get_index(pio));
    if ((s_claimed_blocks & block_bit) != 0U) {
        return;
    }

    pio_claim_sm_mask(pio, (1U << NUM_PIO_STATE_MACHINES) - 1U);
    s_claimed_blocks |= block_bit;
}

void tap_pio_set_restart_pc(PIO pio, uint32_t sm, uint32_t pc)
{
    check_pio_param(pio);
    check_sm_param(sm);

    s_restart_pc[pio_get_index(pio)][sm] = (uint16_t)pc;
}

void tap_pio_set_recover_hook(PIO pio, uint32_t sm, tap_pio_recover_hook_t hook)
{
    check_pio_param(pio);
    check_sm_param(sm);

    s_recover_hook[pio_get_index(pio)][sm] = hook;
}

void tap_pio_recover_sm(PIO pio, uint32_t sm)
{
    check_pio_param(pio);
    check_sm_param(sm);

    const uint pio_index = pio_get_index(pio);

    /* SWD leaves its machine enabled between commands while JTAG enables it per command, so the
     * enable state has to be restored rather than assumed. */
    const bool was_enabled = ((pio->ctrl & (1UL << (PIO_CTRL_SM_ENABLE_LSB + sm))) != 0);

    pio_sm_set_enabled(pio, sm, false);
    pio_sm_clear_fifos(pio, sm);
    pio_sm_restart(pio, sm);
    pio_sm_clkdiv_restart(pio, sm);

    /* pio_sm_restart does not touch the PC, so force the jump: executing an instruction on a
     * stopped SM takes effect immediately. */
    pio_sm_exec(pio, sm, pio_encode_jmp(s_restart_pc[pio_index][sm]));

    /* Pins may have been left half-way through a command; let the transport restore its baseline
     * while the SM is stopped. */
    if (s_recover_hook[pio_index][sm] != NULL) {
        s_recover_hook[pio_index][sm]();
    }

    if (was_enabled) {
        pio_sm_set_enabled(pio, sm, true);
    }
}

bool tap_pio_wait_for_tx_stall(PIO pio, uint32_t sm)
{
    check_pio_param(pio);
    check_sm_param(sm);

    pio->fdebug = (1UL << (PIO_FDEBUG_TXSTALL_LSB + sm));

    const uint32_t timeout_us = tap_pio_operation_timeout_us();
    const uint32_t start_us = time_us_32();

    while ((pio->fdebug & (1UL << (PIO_FDEBUG_TXSTALL_LSB + sm))) == 0) {
        if ((time_us_32() - start_us) >= timeout_us) {
            tap_pio_recover_sm(pio, sm);
            return false;
        }
    }

    return true;
}

bool tap_pio_get_rx_timeout(PIO pio, uint32_t sm, uint32_t *value)
{
    check_pio_param(pio);
    check_sm_param(sm);

    if (value == NULL) {
        return false;
    }

    *value = 0;

    const uint32_t timeout_us = tap_pio_operation_timeout_us();
    const uint32_t start_us = time_us_32();

    while (pio_sm_is_rx_fifo_empty(pio, sm)) {
        if ((time_us_32() - start_us) >= timeout_us) {
            tap_pio_recover_sm(pio, sm);
            return false;
        }
    }

    *value = pio_sm_get(pio, sm);

    return true;
}

bool tap_pio_dma_send_uint32(PIO pio, uint32_t sm, const uint32_t *buffer_send, const uint32_t data_amount)
{
    assert(buffer_send != NULL);
    assert((data_amount > 0) && (data_amount <= TAP_PIO_DMA_BUF_SIZE));

    check_pio_param(pio);
    check_sm_param(sm);

    tap_pio_dma_start(pio, sm, buffer_send, data_amount, DMA_SIZE_32);

    return tap_pio_dma_wait_for_finish(pio, sm);
}

bool tap_pio_dma_send_recv_uint32(PIO pio, uint32_t sm, const uint32_t *buffer_send, uint32_t *buffer_recv,
    const uint32_t data_amount, const uint32_t data_amount_to_read, uint32_t *received)
{
    assert(buffer_send != NULL);
    assert((data_amount > 0) && (data_amount <= TAP_PIO_DMA_BUF_SIZE));

    check_pio_param(pio);
    check_sm_param(sm);

    tap_pio_dma_start(pio, sm, buffer_send, data_amount, DMA_SIZE_32);

    const uint32_t timeout_us = tap_pio_operation_timeout_us();
    const uint32_t start_us = time_us_32();
    uint32_t recv_data_amount = 0;
    bool completed = true;
    while ((dma_channel_is_busy(pio_dma_channel)) || (recv_data_amount < data_amount_to_read)) {
        if (pio_sm_is_rx_fifo_empty(pio, sm) == false) {
            const uint32_t read_value = pio_sm_get(pio, sm);
            if ((buffer_recv != NULL) && (recv_data_amount < data_amount_to_read)) {
                buffer_recv[recv_data_amount] = read_value;
            }
            recv_data_amount++;
        }
        /* Watchdog: a stuck SM or a wrong data_amount_to_read would otherwise loop forever and
         * hang the TAP task. Abort the DMA so the channel is reusable, then recover the SM so the
         * next caller starts from the program entry point instead of mid-instruction. */
        if ((time_us_32() - start_us) >= timeout_us) {
            dma_ex_channel_abort_safe((uint32_t)pio_dma_channel);
            tap_pio_recover_sm(pio, sm);
            completed = false;
            break;
        }
    }

    __compiler_memory_barrier();

    if (received != NULL) {
        *received = recv_data_amount;
    }

    return completed;
}

bool tap_pio_dma_send_uint8(PIO pio, uint32_t sm, const uint8_t *buffer_send, const uint32_t data_amount)
{
    assert(buffer_send != NULL);
    assert((data_amount > 0) && (data_amount <= TAP_PIO_DMA_BUF_SIZE));

    check_pio_param(pio);
    check_sm_param(sm);

    tap_pio_dma_start(pio, sm, buffer_send, data_amount, DMA_SIZE_8);

    return tap_pio_dma_wait_for_finish(pio, sm);
}

bool tap_pio_dma_send_recv_uint8(PIO pio, uint32_t sm, const uint8_t *buffer_send, uint8_t *buffer_recv,
    const uint32_t data_amount, const uint32_t data_amount_to_read, uint32_t *received)
{
    assert(buffer_send != NULL);
    assert((data_amount > 0) && (data_amount <= TAP_PIO_DMA_BUF_SIZE));

    check_pio_param(pio);
    check_sm_param(sm);

    tap_pio_dma_start(pio, sm, buffer_send, data_amount, DMA_SIZE_8);

    const uint32_t timeout_us = tap_pio_operation_timeout_us();
    const uint32_t start_us = time_us_32();
    uint32_t recv_data_amount = 0;
    bool completed = true;
    while ((dma_channel_is_busy(pio_dma_channel)) || (recv_data_amount < data_amount_to_read)) {
        if (pio_sm_is_rx_fifo_empty(pio, sm) == false) {
            const uint8_t read_value = (uint8_t)((pio_sm_get(pio, sm) >> 24) & 0xFF);
            if ((buffer_recv != NULL) && (recv_data_amount < data_amount_to_read)) {
                buffer_recv[recv_data_amount] = read_value;
            }
            recv_data_amount++;
        }
        /* Watchdog: see tap_pio_dma_send_recv_uint32. */
        if ((time_us_32() - start_us) >= timeout_us) {
            dma_ex_channel_abort_safe((uint32_t)pio_dma_channel);
            tap_pio_recover_sm(pio, sm);
            completed = false;
            break;
        }
    }

    __compiler_memory_barrier();

    if (received != NULL) {
        *received = recv_data_amount;
    }

    return completed;
}

uint32_t tap_pio_set_sm_freq(PIO pio, uint32_t sm, uint32_t freq, uint32_t max_interface_freq)
{
    check_pio_param(pio);
    check_sm_param(sm);

    uint32_t min_freq = (max_interface_freq >> 16U); /* Max divider = 65536 */
    if (min_freq == 0U) {
        min_freq = 1U;
    }

    if (freq < min_freq) {
        freq = min_freq;
    } else if (freq > max_interface_freq) {
        freq = max_interface_freq;
    }

    assert(freq != 0U);

    /* Round the 16.8 fixed-point divider UP so actual clock never exceeds the requested maximum. */
    uint64_t divider_fp8 = ((((uint64_t)max_interface_freq) << 8U) + (uint64_t)(freq - 1U)) / (uint64_t)freq;
    const uint64_t min_divider_fp8 = (1ULL << 8U);
    const uint64_t max_divider_fp8 = (65536ULL << 8U);

    if (divider_fp8 < min_divider_fp8) {
        divider_fp8 = min_divider_fp8;
    } else if (divider_fp8 > max_divider_fp8) {
        divider_fp8 = max_divider_fp8;
    }

    uint32_t clkdiv_int = (uint32_t)(divider_fp8 >> 8U);
    uint32_t clkdiv_frac = (uint32_t)(divider_fp8 & 0xFFU);

    if (clkdiv_int > ((uint32_t)UINT16_MAX)) {
        clkdiv_int = 0U;
        clkdiv_frac = 0U;
    }

    pio_sm_set_clkdiv_int_frac8(pio, sm, clkdiv_int, clkdiv_frac);
    pio_sm_clkdiv_restart(pio, sm);

    uint32_t actual_freq = (uint32_t)((((uint64_t)max_interface_freq) << 8U) / divider_fp8);
    if (actual_freq == 0U) {
        actual_freq = 1U;
    }

    /* All TAP state machines are programmed to the same rate, so a single budget covers them. */
    const uint64_t transfer_budget_us = (((uint64_t)TAP_PIO_MAX_TICKS_PER_BUFFER * 1000000ULL) / (uint64_t)actual_freq);
    s_operation_timeout_us = (TAP_PIO_OPERATION_TIMEOUT_BASE_US + (uint32_t)transfer_budget_us);

    return actual_freq;
}

uint32_t tap_pio_get_sm_freq(PIO pio, uint32_t sm, uint32_t max_interface_freq)
{
    check_pio_param(pio);
    check_sm_param(sm);

    /* CLKDIV layout (RP2040 §3.5.5): bits 31:16 = INT, 15:8 = FRAC, 7:0 = reserved.
     * Combined view is 16.8 fixed-point; shifting the register right by 8 yields the
     * 24-bit divider with 8 fractional bits. The hardware treats INT=FRAC=0 specially
     * as divisor = 65536. */
    const uint32_t divider_fp8 = (pio->sm[sm].clkdiv) >> 8U;

    if (divider_fp8 == 0U) {
        return max_interface_freq / (UINT16_MAX + 1U);
    }

    return (uint32_t)(((uint64_t)max_interface_freq * 256U) / divider_fp8);
}