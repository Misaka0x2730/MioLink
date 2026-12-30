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

#include "hardware/dma.h"
#include "hardware/gpio.h"
#include "hardware/irq.h"
#include "hardware/resets.h"
#include "hardware/sync.h"
#include "hardware/uart.h"
#include "uart_ex.h"
#include "dma_ex.h"

#include "FreeRTOS.h"
#include "semphr.h"
#include "task.h"
#include "timers.h"

#include "platform_timing.h"
#include "uart_bridge.h"

/**********************************************************************************************************************
 * Private Definitions
 **********************************************************************************************************************/

/**
 * \brief DMA IRQ index used by the bridge's DMA dispatcher.
 *
 * Selects which of \c DMA_IRQ_0 / \c DMA_IRQ_1 (i.e. which \c INTE / \c INTS bank)
 * the bridge's RX/TX channels are routed through. Change this single definition
 * to retarget the bridge onto the other DMA IRQ line.
 */
#define UART_BRIDGE_DMA_IRQ_INDEX (0u)

/**
 * \brief Pre-increment a wrap-around ring index in place and reset it to zero when it reaches \a count.
 *
 * Encapsulates the "++idx; if (idx >= count) idx = 0;" rotation used by the bridge's RX paths -
 * both the DMA buffer-slot counters (current-buffer / next-buffer-to-send) and the INT-mode flat
 * byte position into the RX buffer pool. Both arguments are evaluated more than once and must
 * therefore be free of side effects, apart from the intended pre-increment on \a idx.
 *
 * \param[in,out] idx   Ring index l-value to advance.
 * \param[in]     count Wrap modulus (exclusive upper bound).
 */
#define UART_BRIDGE_RX_BUFFER_ADVANCE(idx, count) \
    do {                                          \
        if (++(idx) >= (count)) {                 \
            (idx) = 0;                            \
        }                                         \
    } while (0)

/**
 * \brief Compile-time-friendly check that \a v is a non-zero power of two.
 *
 * Used to validate \ref uart_bridge_config_t::rx_buffer_count, whose value must be expressible
 * as a single set bit so the DMA ring-wrap is encodable as \c log2(count * sizeof(pointer)).
 * \a v is evaluated twice; pass an expression free of side effects.
 *
 * \param[in] v Value to test.
 * \return \c true if \a v is a non-zero power of two.
 */
#define UART_BRIDGE_IS_POWER_OF_2(v) (((v) != 0U) && (((v) & ((v) - 1U)) == 0U))

/**
 * \brief Minimum interval (ms) between periodic RX-idle timer resets during continuous DMA draining.
 */
#define UART_BRIDGE_RX_DMA_TIMER_REFRESH_MS (5U)

/**
 * \brief Polling interval (ms) for DMA RX idle-stasis detection.
 *
 * At the lowest DMA baud rate (38400 bps = 3.84 B/ms) a continuous stream advances by ~15 bytes
 * per 4 ms tick, so two identical snapshots reliably detect line silence while keeping interactive
 * single-byte latency around 8 ms instead of waiting for a full 256-byte slot timeout.
 */
#define UART_BRIDGE_RX_DMA_IDLE_POLL_MS (4U)

/**
 * \brief Whether a binding pin slot names a real bank-0 GPIO.
 *
 * Rejects \ref UART_BRIDGE_PIN_UNUSED and any out-of-range number (such as the platform's
 * \c PIN_NOT_CONNECTED = 0xFF leaking in unconverted), so the bridge never indexes the IO/PADS
 * register arrays past their end.
 *
 * \param[in] gpio Pin slot value to test.
 * \return \c true if \a gpio is a valid bank-0 GPIO index.
 */
#define UART_BRIDGE_PIN_IS_VALID(gpio) (((gpio) >= 0) && ((gpio) < (int)NUM_BANK0_GPIOS))

/**********************************************************************************************************************
 * Private Types
 **********************************************************************************************************************/

/**
 * \brief One slot in the UART ownership table.
 */
typedef struct {
    uart_inst_t *uart;        /**< UART instance currently held in this slot, \c NULL when free. */
    uart_bridge_ctx_t *owner; /**< Context owning the slot, \c NULL when free. */
} uart_bridge_owner_slot_t;

/**
 * \brief RX path an owner-task handler is written for; \ref uart_bridge_enter_handler rejects a mismatch.
 */
typedef enum {
    UART_BRIDGE_RX_PATH_ANY = 0, /**< Handler does not depend on the RX path (TX side). */
    UART_BRIDGE_RX_PATH_INT,     /**< Handler only valid while \c rx_use_dma is \c false. */
    UART_BRIDGE_RX_PATH_DMA,     /**< Handler only valid while \c rx_use_dma is \c true. */
} uart_bridge_rx_path_e;

/**********************************************************************************************************************
 * Private Data
 **********************************************************************************************************************/

/**
 * \brief RX FIFO occupancy that asserts \c RXIM for each \ref uart_ex_rx_fifo_level_e.
 *
 * Expressed as fractions of \ref UART_EX_FIFO_DEPTH so the relationship to the underlying PL011
 * FIFO size stays explicit. Kept in RAM so the INT-mode UART ISR never incurs an XIP miss.
 */
static const uint8_t __not_in_flash("uart_bridge_rodata") s_rx_fifo_trigger_bytes[UART_EX_RX_FIFO_LEVEL_COUNT] = {
    [UART_EX_RX_FIFO_LEVEL_1_8] = UART_EX_FIFO_DEPTH / 8U,
    [UART_EX_RX_FIFO_LEVEL_1_4] = UART_EX_FIFO_DEPTH / 4U,
    [UART_EX_RX_FIFO_LEVEL_1_2] = UART_EX_FIFO_DEPTH / 2U,
    [UART_EX_RX_FIFO_LEVEL_3_4] = (UART_EX_FIFO_DEPTH * 3U) / 4U,
    [UART_EX_RX_FIFO_LEVEL_7_8] = (UART_EX_FIFO_DEPTH * 7U) / 8U,
};

/* The INT-mode RX ISR drains at most (trigger - 1) bytes per pass. A trigger of zero
 * would underflow the loop bound to UINT32_MAX, so the table must keep every entry
 * strictly positive. Enforce the invariant here so a too-shallow UART_EX_FIFO_DEPTH
 * (or a new RX-level enum value) is rejected at compile time. */
_Static_assert((UART_EX_FIFO_DEPTH / 8U) >= 1U, "UART_EX_FIFO_DEPTH too small for LEVEL_1_8 trigger");
_Static_assert((UART_EX_FIFO_DEPTH / 4U) >= 1U, "UART_EX_FIFO_DEPTH too small for LEVEL_1_4 trigger");
_Static_assert((UART_EX_FIFO_DEPTH / 2U) >= 1U, "UART_EX_FIFO_DEPTH too small for LEVEL_1_2 trigger");
_Static_assert(((UART_EX_FIFO_DEPTH * 3U) / 4U) >= 1U, "UART_EX_FIFO_DEPTH too small for LEVEL_3_4 trigger");
_Static_assert(((UART_EX_FIFO_DEPTH * 7U) / 8U) >= 1U, "UART_EX_FIFO_DEPTH too small for LEVEL_7_8 trigger");

/* rx_dma_buffer_full_mask is a uint32_t bitmap with one bit per RX slot, mutated via
 * RAM-inlined interrupt-masked helpers. The DMA paths use (1UL << buffer_index) shifts whose
 * index can grow up to rx_buffer_count - 1; bounding the maximum at 32 keeps every shift
 * well-defined and the mask wide enough to hold all bits. Raising this requires a wider
 * mask plus a matching atomic primitive. */
_Static_assert(UART_BRIDGE_RX_BUFFER_COUNT_MAX <= 32U,
    "UART_BRIDGE_RX_BUFFER_COUNT_MAX must fit in the uint32_t rx_dma_buffer_full_mask");

/**
 * \brief Set bits in a core-0-shared bitmask while masking local interrupts (always inlined into RAM).
 *
 * \param[in,out] mask Pointer to the target bitmask.
 * \param[in]     bits Bits to OR into \a *mask.
 */
static inline __attribute__((always_inline)) void uart_bridge_mask_or_u32(
    volatile uint32_t *const mask, const uint32_t bits)
{
    const uint32_t irq_state = save_and_disable_interrupts();
    *mask |= bits;
    restore_interrupts(irq_state);
}

/**
 * \brief Mask bits in a core-0-shared bitmask while masking local interrupts (always inlined into RAM).
 *
 * \param[in,out] mask Pointer to the target bitmask.
 * \param[in]     bits Bitmask to AND into \a *mask.
 */
static inline __attribute__((always_inline)) void uart_bridge_mask_and_u32(
    volatile uint32_t *const mask, const uint32_t bits)
{
    const uint32_t irq_state = save_and_disable_interrupts();
    *mask &= bits;
    restore_interrupts(irq_state);
}

/**
 * \brief UART ownership table.
 *
 * Concurrency model and lock hierarchy:
 *  - \ref s_bridge_mutex serialises global table mutations (\ref s_owners lookups/updates,
 *    \ref uart_bridge_try_claim, \ref uart_bridge_release, \ref uart_bridge_get_owner,
 *    \ref uart_bridge_deinit_uart_if_bound, \ref uart_bridge_deinit).
 *  - Each context has its own \c ctx->ctx_mutex serialising its UART/DMA hardware, data
 *    handlers, \c rx_sink / \c tx_source callbacks, \ref uart_bridge_configure_uart, and
 *    \ref uart_bridge_deinit_uart so one channel's USB back-pressure never starves the other.
 *  - Lock order: acquire \ref s_bridge_mutex before any \c ctx->ctx_mutex, and never hold two
 *    \c ctx->ctx_mutex locks simultaneously.
 *  - The table is never read or written from an ISR, so no additional ISR-vs-task
 *    interlock is required.
 */
static uart_bridge_owner_slot_t s_owners[UART_BRIDGE_MAX_OWNERS] = {0};

/**
 * \brief List of contexts that participate in the bridge's DMA dispatcher (see \ref UART_BRIDGE_DMA_IRQ_INDEX).
 *
 * Filled lazily by \ref uart_bridge_init; each context occupies a single slot for life.
 *
 * The dispatcher (\ref uart_bridge_dma_irq_handler) reads this array from ISR
 * context, so mutations from task context use a short \c portENTER_CRITICAL section
 * to prevent the dispatcher from observing a half-updated slot.
 */
static uart_bridge_ctx_t *s_registered[UART_BRIDGE_MAX_CONTEXTS] = {0};

/**
 * \brief Per-UART dispatcher slot consulted by the bridge's central UART ISR thunks.
 *
 * Indexed by \c UART_NUM(uart) (0 for \c uart0, 1 for \c uart1).  The bridge publishes
 * a context pointer here under \c portENTER_CRITICAL whenever ownership of a UART
 * changes; the per-UART thunk reads its slot from ISR context and dispatches into
 * \ref uart_bridge_uart_isr_handler. A \c NULL entry means the UART has no current owner
 * and the thunk returns without touching the peripheral - the NVIC line itself stays
 * enabled for the life of the firmware (see \ref uart_bridge_arm_shared_irqs).
 */
static uart_bridge_ctx_t *s_uart_ctx[NUM_UARTS] = {0};

/**
 * \brief Per-UART "ISR in progress" flag, set by the UART ISR thunks around the handler.
 *
 * The bridge ISRs run on core 0 while structural operations can arrive from the GDB task on
 * core 1. Masking IMSC and clearing the dispatcher slot stop new ISR entries, but not one that
 * has already loaded its slot; teardown spins on this flag (\ref uart_bridge_wait_uart_isr_idle)
 * before it resets the context or the UART block.
 */
static volatile uint32_t s_uart_isr_active[NUM_UARTS] = {0};

/**
 * \brief "DMA dispatcher in progress" flag; same role as \ref s_uart_isr_active for \ref uart_bridge_dma_irq_handler.
 */
static volatile uint32_t s_dma_isr_active = 0;

/**
 * \brief Bridge structural-operations mutex.
 *
 * Created once by \ref uart_bridge_common_init before the scheduler starts (or before
 * any task that calls into the bridge is created).  \c NULL until that call returns.
 */
static SemaphoreHandle_t s_bridge_mutex = NULL;

/**********************************************************************************************************************
 * Private Functions Prototypes
 **********************************************************************************************************************/

/**
 * \brief Acquire the bridge structural-operations mutex.
 *
 * Asserts that \ref uart_bridge_common_init has created the mutex; the bridge API must not be
 * entered before that.
 */
static void uart_bridge_lock(void);

/**
 * \brief Release the bridge structural-operations mutex; mirror of \ref uart_bridge_lock.
 */
static void uart_bridge_unlock(void);

/**
 * \brief Acquire a context's per-channel mutex (\c ctx->ctx_mutex).
 *
 * Must follow the lock order \ref s_bridge_mutex -> \c ctx->ctx_mutex when both are taken.
 *
 * \param[in,out] ctx Bridge context whose mutex to acquire.
 */
static void uart_bridge_ctx_lock(uart_bridge_ctx_t *ctx);

/**
 * \brief Release a context's per-channel mutex; mirror of \ref uart_bridge_ctx_lock.
 *
 * \param[in,out] ctx Bridge context whose mutex to release.
 */
static void uart_bridge_ctx_unlock(uart_bridge_ctx_t *ctx);

/**
 * \brief Add \a ctx to the list of contexts consulted by the bridge's DMA dispatcher.
 *
 * No-op when \a ctx is already registered. Hits \c assert(false) when
 * \ref UART_BRIDGE_MAX_CONTEXTS is exhausted, since that is a static configuration
 * error rather than a runtime condition. Caller must serialise concurrent mutations
 * of \ref s_registered with \c portENTER_CRITICAL so the DMA dispatcher cannot
 * observe a half-updated slot.
 *
 * \param[in] ctx Bridge context to register; must remain valid for the lifetime of the registration.
 */
static void uart_bridge_register_ctx(uart_bridge_ctx_t *ctx);

/**
 * \brief Remove \a ctx from \ref s_registered; mirror of \ref uart_bridge_register_ctx.
 *
 * No-op when \a ctx is not currently registered.
 *
 * \param[in] ctx Bridge context to unregister.
 */
static void uart_bridge_unregister_ctx(uart_bridge_ctx_t *ctx);

/**
 * \brief Locate the ownership-table slot currently bound to \a uart.
 *
 * \param[in] uart UART instance to search for.
 * \return Slot index in \ref s_owners, or \c -1 when \a uart has no slot in the table.
 */
static int uart_bridge_find_slot_for_uart(uart_inst_t *uart);

/**
 * \brief Locate the first free slot in the ownership table.
 *
 * \return Slot index in \ref s_owners, or \c -1 when the table is full.
 */
static int uart_bridge_find_free_slot(void);

/**
 * \brief Clear every ownership-table slot owned by \a ctx.
 *
 * Defensive against pathological states where \a ctx may have ended up in more
 * than one slot; iterates the full table and resets every match.
 *
 * \param[in] ctx Bridge context whose entries should be removed.
 */
static void uart_bridge_drop_owner_entries(uart_bridge_ctx_t *ctx);

/**
 * \brief Look up the binding describing the GPIO + IRQ wiring for \a uart inside \a cfg.
 *
 * \param[in] cfg  Owner's bridge configuration whose bindings should be searched.
 * \param[in] uart UART instance to match against \c cfg->bindings.
 * \return Pointer to the matching binding, or \c NULL when \a uart is not declared
 *         by the owner.
 */
static const uart_bridge_binding_t *uart_bridge_find_binding(const uart_bridge_config_t *cfg, uart_inst_t *uart);

/**
 * \brief Apply a binding's GPIO functions and publish \a ctx as the binding UART's owner
 *        for the bridge dispatcher.
 *
 * Called from \ref uart_bridge_try_claim under \ref s_bridge_mutex and \c ctx->ctx_mutex when the context
 * transitions to a new UART. The dispatcher-slot publish races with hardware IRQ
 * delivery on the other core, so the register and slot writes happen under a brief
 * \c portENTER_CRITICAL section. Shared UART NVIC lines are armed once in
 * \ref uart_bridge_common_init and stay enabled for the life of the firmware.
 *
 * \param[in,out] ctx     Bridge context being published into the dispatcher slot.
 * \param[in]     binding Binding to activate; its UART and GPIO map become the new active hardware.
 */
static void uart_bridge_apply_binding_locked(uart_bridge_ctx_t *ctx, const uart_bridge_binding_t *binding);

/**
 * \brief Revert a previously applied binding: mask its UART IRQ line, retract the
 *        bridge dispatcher slot for the binding's UART, and return its GPIO pins
 *        to \c GPIO_FUNC_SIO.
 *
 * Called from \ref uart_bridge_deinit_uart_locked (so the deinit and reconfigure
 * paths share the teardown), under \c ctx->ctx_mutex (and \ref s_bridge_mutex when
 * called from ownership-table teardown). The bridge's central UART ISR thunk itself
 * is not removed - once installed it stays for the lifetime of the bridge.
 *
 * \param[in] binding Binding to deactivate; its UART IRQ is masked and its pins are returned to SIO.
 */
static void uart_bridge_revert_binding_locked(const uart_bridge_binding_t *binding);
/**
 * \brief Mutex-held helper for \ref uart_bridge_release.
 *
 * Caller must hold \ref s_bridge_mutex and \c ctx->ctx_mutex.
 *
 * \param[in,out] ctx Bridge context whose ownership is being released.
 */
static void uart_bridge_release_locked(uart_bridge_ctx_t *ctx);

/**
 * \brief Spin until no UART ISR for \a idx is executing on any core.
 *
 * Call only after the ISR can no longer be re-entered (IMSC masked and/or dispatcher slot
 * cleared) and never from inside \c portENTER_CRITICAL: the ISR takes the FreeRTOS ISR lock in
 * \c xTaskNotifyFromISR, so spinning while holding it would deadlock. On the ISR's own core
 * the flag is always clear by the time task code runs.
 *
 * \param[in] idx UART index (\c UART_NUM).
 */
static void uart_bridge_wait_uart_isr_idle(uint idx);

/**
 * \brief Spin until \ref uart_bridge_dma_irq_handler is not executing; see \ref uart_bridge_wait_uart_isr_idle.
 */
static void uart_bridge_wait_dma_isr_idle(void);

/**
 * \brief Spin until an active \ref uart_bridge_rx_timeout_callback for \a ctx exits.
 *
 * Call after setting \c rx_ongoing = false under critical section; safe because \c Tmr Svc
 * runs at the highest task priority and the callback never blocks or acquires any mutex.
 *
 * \param[in] ctx Bridge context being quiesced.
 */
static void uart_bridge_wait_rx_timeout_cb_idle(const uart_bridge_ctx_t *ctx);

/**
 * \brief Sink every byte between the INT-mode ring tail and the current head.
 *
 * Reads the head once; bytes the ISR appends afterwards are picked up by the next call. Stops
 * early (leaving the tail in place) when the sink does not accept a chunk. Chunks are at most one
 * RX slot, because a no-drop sink takes a chunk only as a whole and a larger one might never fit
 * its downstream FIFO. As on the DMA path, the sink may truncate once \c rx_drop_threshold slots
 * are pending.
 *
 * \param[in,out] ctx   Bridge context in INT mode.
 * \param[in]     flush Passed to the sink with the last chunk.
 * \return Sink status: \c UART_BRIDGE_SINK_OK when drained and flushed; \c UART_BRIDGE_SINK_RETRY or
 *         \c UART_BRIDGE_SINK_STALL when the sink refused a chunk or trailing flush.
 */
static uart_bridge_sink_result_e uart_bridge_rx_int_drain_ring(uart_bridge_ctx_t *ctx, bool flush);

/**
 * \brief Store one raw \c DR entry into the INT-mode ring, counting erroneous characters.
 *
 * Erroneous characters are still stored (a break arrives as 0x00, as on common USB-UART bridges);
 * only the diagnostic counter records them. A full ring drops the character and counts it as an
 * overrun: overwriting would make the ring look empty and lose all of it. Caller must be the
 * ring-head writer of the moment.
 *
 * \param[in,out] ctx        Bridge context in INT mode.
 * \param[in]     dr         Raw \c DR value from \ref uart_ex_read_raw.
 * \param[in]     total_size Size of the flat RX pool in bytes.
 * \return \c true when stored, \c false when the ring is already full (byte dropped as overrun).
 */
static bool uart_bridge_rx_int_store(uart_bridge_ctx_t *ctx, uint32_t dr, uint32_t total_size);

/**
 * \brief Whether the INT-mode circular RX buffer has zero free byte slots remaining.
 *
 * Safe from both ISR and task context when checking whether PL011 \c RXIM can be armed.
 *
 * \param[in] ctx        Bridge context in INT mode.
 * \param[in] total_size Size of the flat RX pool in bytes.
 * \return \c true when advancing \c rx_int_buf_pos by 1 byte would equal \c rx_int_buf_tail.
 */
static bool uart_bridge_rx_int_ring_full(const uart_bridge_ctx_t *ctx, uint32_t total_size);

/**
 * \brief Re-arm the RX data + control DMA pair on \c ctx->rx_dma_current_buffer and restore UART RX/timeout IRQs.
 *
 * Caller must hold \c ctx->ctx_mutex and have cleared any pending slot occupancy on \c ctx->rx_dma_current_buffer.
 *
 * \param[in,out] ctx Bridge context in DMA RX mode.
 */
static void uart_bridge_rearm_rx_dma(uart_bridge_ctx_t *ctx);

/**
 * \brief Return the recorded payload length for a queued DMA RX slot, clamped to \c rx_buffer_size.
 *
 * \param[in] ctx  Bridge context in DMA RX mode.
 * \param[in] slot RX ring slot index.
 * \return Valid byte count for \a slot.
 */
static size_t uart_bridge_dma_slot_len(const uart_bridge_ctx_t *ctx, uint32_t slot);

/**
 * \brief Abort both RX DMA channels so the pair cannot re-arm itself.
 *
 * Aborting the data channel while it chains to the control channel can restart the pair: the control channel reloads
 * the data channel, which then waits for a DREQ that is already masked, and \c dma_channel_abort spins on its BUSY.
 *
 * \param[in,out] ctx Bridge context with both RX channels claimed.
 */
static void uart_bridge_rx_dma_abort(uart_bridge_ctx_t *ctx);

/**
 * \brief Ask the owner task to re-run an INT-mode handler after a one-tick back-off.
 *
 * Used when the sink refused part of the ring: without a new IRQ nothing else would retry it.
 * Call without the bridge mutex held.
 *
 * \param[in,out] ctx  Bridge context.
 * \param[in]     bits Notification bit of the handler to re-run.
 */
static void uart_bridge_rx_int_retry_later(uart_bridge_ctx_t *ctx, uint32_t bits);

/**
 * \brief Mutex-held helper for \ref uart_bridge_deinit_uart.
 *
 * Caller must hold \c ctx->ctx_mutex (and \ref s_bridge_mutex when called from ownership-table
 * teardown). Reused by \ref uart_bridge_try_claim and \ref uart_bridge_deinit.
 *
 * \param[in,out] ctx Bridge context whose UART/DMA state is being torn down.
 */
static void uart_bridge_deinit_uart_locked(uart_bridge_ctx_t *ctx);

/**
 * \brief FreeRTOS timer callback for the RX-idle timeout on the DMA RX path.
 *
 * Posts \c cfg->notif_rx_timeout to the owner task when DMA RX is currently armed.
 * INT mode uses the UART RX-timeout interrupt instead, so the timer is only
 * meaningful for the DMA path; the \c rx_use_dma / \c rx_ongoing guards also
 * suppress stale callbacks delivered after a concurrent reconfigure / deinit
 * (\c xTimerStop is asynchronous w.r.t. the timer-service task).
 *
 * \param[in] timer Timer handle whose ID is the owning \ref uart_bridge_ctx_t pointer.
 */
static void uart_bridge_rx_timeout_callback(TimerHandle_t timer);

/**
 * \brief Switch the UART from IRQ-armed standby to an active DMA RX session.
 *
 * Disables the UART RX/timeout IRQs, enables UART DMA requests, kicks the RX
 * DMA channel, and (re)starts the RX-idle timer from ISR context. The caller
 * must guarantee that no RX session is currently in flight on \a ctx.
 *
 * \param[in,out] ctx Bridge context owning the UART being switched to DMA RX.
 * \return \c pdTRUE when the timer reset signals that a higher-priority task was
 *         woken and the caller's \c portYIELD_FROM_ISR should follow; \c pdFALSE otherwise.
 */
static BaseType_t uart_bridge_rx_dma_start_receiving(uart_bridge_ctx_t *ctx);

/**
 * \brief Shared DMA IRQ dispatcher for every registered bridge context.
 *
 * Installed once on \ref UART_BRIDGE_DMA_IRQ_INDEX by the first \ref uart_bridge_init
 * call and uninstalled by the last \ref uart_bridge_deinit. Walks \ref s_registered
 * and, for each context, acknowledges TX-completion and RX-buffer-full events on
 * its DMA channels and posts the matching task notifications.
 */
static void uart_bridge_dma_irq_handler(void);

/**
 * \brief Per-channel UART ISR body.
 *
 * Reads \c MIS, drains the RX FIFO (INT-mode) or starts a DMA RX session, and notifies
 * the owner task.  Invoked from the bridge's per-UART thunks (\ref uart_bridge_uart0_isr,
 * \ref uart_bridge_uart1_isr) with the current dispatcher slot value as \a ctx.
 *
 * \param[in,out] ctx Bridge context owning the UART that raised the IRQ.
 */
static void uart_bridge_uart_isr_handler(uart_bridge_ctx_t *ctx);

/**
 * \brief Take the context mutex and verify \a ctx still drives a UART on the expected RX path.
 *
 * Entry gate for the owner-task handlers: structural operations on the same context reach the
 * bridge from the GDB task on the other core (\c swo_init, \c jtagtap_init), so without this a
 * handler could reprogram DMA that teardown just aborted, touch a UART left held in reset, or run
 * an INT-mode handler on a UART a reconfigure has just switched to DMA (or the other way round).
 *
 * \param[in,out] ctx  Bridge context; \c NULL is rejected.
 * \param[in]     path RX path the calling handler is written for.
 * \return \c true with \c ctx->ctx_mutex held, when \a ctx currently drives a UART on \a path;
 *         \c false with the mutex not held otherwise, in which case the caller must return.
 */
static bool uart_bridge_enter_handler(uart_bridge_ctx_t *ctx, uart_bridge_rx_path_e path);

/**
 * \brief Install the bridge's ISRs and enable its NVIC lines on the calling core, once.
 *
 * Covers both UART IRQ lines and \ref UART_BRIDGE_DMA_IRQ_INDEX. The Pico SDK NVIC API is
 * per-core (\c irq_set_enabled writes the calling core's NVIC, and the same hardware line is
 * routed to both cores), so arming must happen exactly once from one known core: a line
 * enabled on one core cannot be masked from the other, and enabling it on both would let the
 * same ISR run concurrently on two cores. Ownership changes therefore never touch the NVIC -
 * they gate the ISR through \ref s_uart_ctx and the UART's own \c IMSC mask, both of which are
 * core-independent. Called from \ref uart_bridge_common_init, which runs on core 0 before the
 * scheduler starts, so no critical section is needed and no other core is running yet.
 */
static void uart_bridge_arm_shared_irqs(void);

/**
 * \brief Deliver a frame during DMA finish without blocking on the hardware-idle path.
 *
 * \param[in,out] ctx   Bridge context.
 * \param[in]     buf   Data buffer to forward.
 * \param[in]     len   Number of bytes in \a buf.
 * \param[in]     flush Whether to flush downstream after writing.
 */
static void uart_bridge_finish_sink_nonblocking(uart_bridge_ctx_t *ctx, uint8_t *buf, size_t len, bool flush);

/**
 * \brief Dispatch a UART interrupt for \a idx while tracking active ISR entry.
 *
 * \param[in] idx Hardware UART index (\c 0 or \c 1).
 */
static void uart_bridge_uart_isr_dispatch(uint idx);

/**
 * \brief NVIC thunk for \c uart0; dispatches to \ref uart_bridge_uart_isr_handler.
 */
static void uart_bridge_uart0_isr(void);

/**
 * \brief NVIC thunk for \c uart1; dispatches to \ref uart_bridge_uart_isr_handler.
 */
static void uart_bridge_uart1_isr(void);

/**
 * \brief Lookup table of the bridge's per-UART ISR thunks, indexed by \c UART_NUM(uart).
 */
static const irq_handler_t s_uart_bridge_isrs[NUM_UARTS] = {
    uart_bridge_uart0_isr,
    uart_bridge_uart1_isr,
};

/**********************************************************************************************************************
 * Private Functions
 **********************************************************************************************************************/

static void uart_bridge_lock(void)
{
    assert(s_bridge_mutex != NULL);

    xSemaphoreTake(s_bridge_mutex, portMAX_DELAY);
}

static void uart_bridge_unlock(void)
{
    assert(s_bridge_mutex != NULL);

    xSemaphoreGive(s_bridge_mutex);
}

static void uart_bridge_ctx_lock(uart_bridge_ctx_t *ctx)
{
    assert(ctx != NULL);
    assert(ctx->ctx_mutex != NULL);

    xSemaphoreTake(ctx->ctx_mutex, portMAX_DELAY);
}

static void uart_bridge_ctx_unlock(uart_bridge_ctx_t *ctx)
{
    assert(ctx != NULL);
    assert(ctx->ctx_mutex != NULL);

    xSemaphoreGive(ctx->ctx_mutex);
}

static void uart_bridge_register_ctx(uart_bridge_ctx_t *ctx)
{
    for (uint32_t i = 0; i < UART_BRIDGE_MAX_CONTEXTS; i++) {
        if (s_registered[i] == ctx) {
            return;
        }
    }

    for (uint32_t i = 0; i < UART_BRIDGE_MAX_CONTEXTS; i++) {
        if (s_registered[i] == NULL) {
            s_registered[i] = ctx;
            return;
        }
    }

    /* Configuration error: bumping UART_BRIDGE_MAX_CONTEXTS is required. */
    assert(false);
}

static void uart_bridge_unregister_ctx(uart_bridge_ctx_t *ctx)
{
    for (uint32_t i = 0; i < UART_BRIDGE_MAX_CONTEXTS; i++) {
        if (s_registered[i] == ctx) {
            s_registered[i] = NULL;
            return;
        }
    }
}

static int uart_bridge_find_slot_for_uart(uart_inst_t *uart)
{
    for (int i = 0; i < (int)UART_BRIDGE_MAX_OWNERS; i++) {
        if (s_owners[i].uart == uart) {
            return i;
        }
    }
    return -1;
}

static int uart_bridge_find_free_slot(void)
{
    for (int i = 0; i < (int)UART_BRIDGE_MAX_OWNERS; i++) {
        if ((s_owners[i].uart == NULL) && (s_owners[i].owner == NULL)) {
            return i;
        }
    }
    return -1;
}

static void uart_bridge_drop_owner_entries(uart_bridge_ctx_t *ctx)
{
    for (uint32_t i = 0; i < UART_BRIDGE_MAX_OWNERS; i++) {
        if (s_owners[i].owner == ctx) {
            s_owners[i].uart = NULL;
            s_owners[i].owner = NULL;
        }
    }
}

static const uart_bridge_binding_t *uart_bridge_find_binding(const uart_bridge_config_t *cfg, uart_inst_t *uart)
{
    if ((cfg == NULL) || (cfg->bindings == NULL) || (uart == NULL)) {
        return NULL;
    }
    for (uint32_t i = 0; i < cfg->bindings_count; i++) {
        if (cfg->bindings[i].uart == uart) {
            return &cfg->bindings[i];
        }
    }
    return NULL;
}

static void uart_bridge_apply_binding_locked(uart_bridge_ctx_t *ctx, const uart_bridge_binding_t *binding)
{
    if ((binding == NULL) || (binding->uart == NULL)) {
        return;
    }

    const uint idx = UART_NUM(binding->uart);

    /* uart_deinit leaves the block held in reset, and from here on the owner handlers and
     * uart_bridge_configure_uart touch its registers before uart_init runs. Reset values keep IMSC
     * and DMACR clear, so this cannot raise an IRQ or a DREQ. */
    unreset_block_num_wait_blocking(UART_RESET_NUM(binding->uart));

    portENTER_CRITICAL();

    for (uint32_t i = 0; i < UART_BRIDGE_MAX_PINS_PER_BINDING; i++) {
        if (UART_BRIDGE_PIN_IS_VALID(binding->pins[i].gpio)) {
            gpio_set_function((uint)binding->pins[i].gpio, binding->pins[i].function);
        }
    }

    const int rx_gpio = binding->pins[UART_BRIDGE_BINDING_PIN_RX].gpio;
    if (UART_BRIDGE_PIN_IS_VALID(rx_gpio)) {
        gpio_set_pulls((uint)rx_gpio, true, false);
    }

    /* Claiming a UART never touches the NVIC (see uart_bridge_arm_shared_irqs): the line is
     * already enabled, and publishing the slot is what makes the ISR dispatch to us. Safe to do
     * before the peripheral is configured - uart_bridge_configure_uart arms IMSC afterwards, so
     * no IRQ can be raised in between. */
    s_uart_ctx[idx] = ctx;

    portEXIT_CRITICAL();
}

static void uart_bridge_revert_binding_locked(const uart_bridge_binding_t *binding)
{
    if ((binding == NULL) || (binding->uart == NULL)) {
        return;
    }

    const uint idx = UART_NUM(binding->uart);

    portENTER_CRITICAL();

    /* Losing a UART never touches the NVIC either. The caller masks IMSC first, so no new IRQ is
     * raised; one the NVIC latched just before can still enter, finds MIS == 0 or this cleared
     * slot, and returns without touching the peripheral. */
    s_uart_ctx[idx] = NULL;

    /* Return the binding's GPIOs to SIO so the next owner starts from a clean state
     * (and so an idle TDI/TDO pair does not keep driving lines as a peripheral). Keep a weak
     * pull-up on the TX pin so external level shifters (74LVC2T45DC) see idle HIGH instead of
     * a continuous low (UART break) after reverting to SIO input. */
    for (uint32_t i = 0; i < UART_BRIDGE_MAX_PINS_PER_BINDING; i++) {
        if (UART_BRIDGE_PIN_IS_VALID(binding->pins[i].gpio)) {
            gpio_set_function((uint)binding->pins[i].gpio, GPIO_FUNC_SIO);
        }
    }

    const int tx_gpio = binding->pins[UART_BRIDGE_BINDING_PIN_TX].gpio;
    if (UART_BRIDGE_PIN_IS_VALID(tx_gpio)) {
        gpio_set_pulls((uint)tx_gpio, true, false);
    }

    portEXIT_CRITICAL();
}

static void uart_bridge_wait_uart_isr_idle(const uint idx)
{
    __dmb();
    while (s_uart_isr_active[idx] != 0U) {
        tight_loop_contents();
    }
}

static void uart_bridge_wait_dma_isr_idle(void)
{
    __dmb();
    while (s_dma_isr_active != 0U) {
        tight_loop_contents();
    }
}

static void uart_bridge_wait_rx_timeout_cb_idle(const uart_bridge_ctx_t *const ctx)
{
    __dmb();
    while (ctx->rx_timeout_cb_active != 0U) {
        tight_loop_contents();
    }
}

static uart_bridge_sink_result_e uart_bridge_rx_int_drain_ring(uart_bridge_ctx_t *ctx, const bool flush)
{
    const uint32_t total_size = ctx->cfg->rx_buffer_size * ctx->cfg->rx_buffer_count;
    const uint32_t head = ctx->rx_int_buf_pos;
    /* Acquire barrier: ensure bytes written by the ISR before publishing rx_int_buf_pos are visible. */
    __compiler_memory_barrier();
    uint32_t tail = ctx->rx_int_buf_tail;

    const uint32_t pending = (head >= tail) ? (head - tail) : ((total_size - tail) + head);
    const bool allow_drop = (pending >= (ctx->cfg->rx_drop_threshold * ctx->cfg->rx_buffer_size));
    bool flushed = false;

    while (tail != head) {
        const uint32_t end = (head > tail) ? head : total_size;
        const uint32_t chunk = MIN(end - tail, ctx->cfg->rx_buffer_size);
        const uint32_t next = ((tail + chunk) >= total_size) ? 0U : (tail + chunk);
        const bool last = (next == head);
        const bool chunk_flush = ((flush) && (last));
        const uart_bridge_sink_result_e result =
            ctx->cfg->rx_sink(ctx, ctx->cfg->rx_buffers_base + tail, chunk, chunk_flush, allow_drop);
        if (result != UART_BRIDGE_SINK_OK) {
            return result;
        }
        if (chunk_flush) {
            flushed = true;
        }
        tail = next;

        /* Published per chunk: the ISR tests this for a full ring, so it should see the room as soon as it exists.
         * Barrier prevents the compiler from advancing tail before rx_sink() finishes reading the chunk. */
        __compiler_memory_barrier();
        ctx->rx_int_buf_tail = tail;
    }

    /* Flush buffered sink state (e.g. ITM decoder) even when all bytes were drained on an earlier RXIM pass. */
    if ((flush) && (!flushed)) {
        return ctx->cfg->rx_sink(ctx, ctx->cfg->rx_buffers_base, 0U, UART_BRIDGE_SINK_FLUSH, allow_drop);
    }

    return UART_BRIDGE_SINK_OK;
}

static bool __not_in_flash_func(uart_bridge_rx_int_ring_full)(
    const uart_bridge_ctx_t *const ctx, const uint32_t total_size)
{
    uint32_t next = ctx->rx_int_buf_pos;
    UART_BRIDGE_RX_BUFFER_ADVANCE(next, total_size);
    return (next == ctx->rx_int_buf_tail);
}

static bool __not_in_flash_func(uart_bridge_rx_int_store)(
    uart_bridge_ctx_t *ctx, const uint32_t dr, const uint32_t total_size)
{
    uint32_t next = ctx->rx_int_buf_pos;
    UART_BRIDGE_RX_BUFFER_ADVANCE(next, total_size);

    if (next == ctx->rx_int_buf_tail) {
        ctx->rx_overruns++;
        return false;
    }

    if ((dr & UART_EX_DR_DATA_ERROR_BITS) != 0U) {
        ctx->rx_frame_errors++;
    }

    ctx->cfg->rx_buffers_base[ctx->rx_int_buf_pos] = (uint8_t)dr;
    /* Release barrier: prevent the compiler from publishing rx_int_buf_pos before storing the byte. */
    __compiler_memory_barrier();
    ctx->rx_int_buf_pos = next;
    return true;
}

static void uart_bridge_rx_dma_abort(uart_bridge_ctx_t *ctx)
{
    /* RP2350-E5: disable EN and sever chaining on both channels before aborting either one. */
    dma_irqn_set_channel_enabled(UART_BRIDGE_DMA_IRQ_INDEX, (uint)ctx->rx_dma_channel, false);
    dma_irqn_set_channel_enabled(UART_BRIDGE_DMA_IRQ_INDEX, (uint)ctx->rx_dma_ctrl_channel, false);
    dma_ex_set_channel_enabled((uint32_t)ctx->rx_dma_channel, false, false);
    dma_ex_set_channel_enabled((uint32_t)ctx->rx_dma_ctrl_channel, false, false);
    dma_ex_set_chain_to((uint32_t)ctx->rx_dma_channel, (uint32_t)ctx->rx_dma_channel);
    dma_ex_set_chain_to((uint32_t)ctx->rx_dma_ctrl_channel, (uint32_t)ctx->rx_dma_ctrl_channel);

    dma_channel_abort((uint)ctx->rx_dma_ctrl_channel);
    dma_channel_abort((uint)ctx->rx_dma_channel);

    dma_irqn_acknowledge_channel(UART_BRIDGE_DMA_IRQ_INDEX, (uint)ctx->rx_dma_ctrl_channel);
    dma_irqn_acknowledge_channel(UART_BRIDGE_DMA_IRQ_INDEX, (uint)ctx->rx_dma_channel);
    dma_ex_set_chain_to((uint32_t)ctx->rx_dma_channel, (uint32_t)ctx->rx_dma_ctrl_channel);
}

static void uart_bridge_rx_int_retry_later(uart_bridge_ctx_t *ctx, const uint32_t bits)
{
    vTaskDelay(PLATFORM_MS_TO_TICKS(1));
    xTaskNotify(ctx->owner_task, bits, eSetBits);
}

static void uart_bridge_rx_timeout_callback(TimerHandle_t timer)
{
    uart_bridge_ctx_t *ctx = (uart_bridge_ctx_t *)pvTimerGetTimerID(timer);
    if (ctx == NULL) {
        return;
    }

    ctx->rx_timeout_cb_active = 1U;
    __dmb();

    /* INT mode uses the UART RX-timeout interrupt; the FreeRTOS timer fires only for the DMA path.
     * Compare (slot, remaining) across two ticks: when DMA has not moved a single byte for a full
     * poll interval, the line is idle and finish_receiving() flushes the partial tail promptly. */
    bool notify_timeout = false;
    bool restart_timer = false;

    portENTER_CRITICAL();
    if ((ctx->rx_use_dma) && (ctx->rx_ongoing) && (ctx->rx_dma_channel != DMA_EX_CHANNEL_UNCLAIMED)) {
        const uint32_t cur_slot = ctx->rx_dma_current_buffer;
        const uint32_t cur_remaining = dma_ex_get_trans_count((uint32_t)ctx->rx_dma_channel);

        if ((ctx->rx_dma_idle_primed) && (cur_slot == ctx->rx_dma_idle_last_slot) &&
            (cur_remaining == ctx->rx_dma_idle_last_remaining)) {
            ctx->rx_dma_idle_primed = false;
            notify_timeout = true;
        } else {
            ctx->rx_dma_idle_last_slot = cur_slot;
            ctx->rx_dma_idle_last_remaining = cur_remaining;
            ctx->rx_dma_idle_primed = true;
            restart_timer = true;
        }
    }
    portEXIT_CRITICAL();

    if (notify_timeout) {
        xTaskNotify(ctx->owner_task, ctx->cfg->notif_rx_timeout, eSetBits);
    } else if (restart_timer) {
        if (xTimerReset(ctx->rx_timeout_timer, 0) != pdPASS) {
            /* Timer command queue full: a stopped one-shot timer would strand any partial RX tail
             * indefinitely, so hand the session to the owner task to finish and re-arm UART IRQs. */
            portENTER_CRITICAL();
            ctx->rx_dma_idle_primed = false;
            portEXIT_CRITICAL();
            xTaskNotify(ctx->owner_task, ctx->cfg->notif_rx_timeout, eSetBits);
        }
    }

    __dmb();
    ctx->rx_timeout_cb_active = 0U;
}

static BaseType_t __not_in_flash_func(uart_bridge_rx_dma_start_receiving)(uart_bridge_ctx_t *ctx)
{
    assert(ctx->rx_ongoing == false);

    ctx->rx_ongoing = true;
    ctx->rx_dma_idle_primed = false;

    uart_ex_set_rx_and_timeout_irq_enabled(ctx->uart, false, false);
    uart_ex_clear_rx_and_rx_timeout_irq_flags(ctx->uart);

    dma_irqn_acknowledge_channel(UART_BRIDGE_DMA_IRQ_INDEX, (uint)ctx->rx_dma_channel);
    dma_irqn_set_channel_enabled(UART_BRIDGE_DMA_IRQ_INDEX, (uint)ctx->rx_dma_channel, true);

    BaseType_t higher_priority_task_woken = pdFALSE;
    if (xTimerResetFromISR(ctx->rx_timeout_timer, &higher_priority_task_woken) != pdPASS) {
        /* Timer command queue full: without the idle timer a burst shorter than one slot would never be
         * flushed, so hand the session straight to the owner task, which finishes it with what has arrived. */
        xTaskNotifyFromISR(ctx->owner_task, ctx->cfg->notif_rx_timeout, eSetBits, &higher_priority_task_woken);
    }

    uart_ex_set_dma_req_enabled(ctx->uart, true, ctx->cfg->tx_buffer != NULL);

    return higher_priority_task_woken;
}

static void __not_in_flash_func(uart_bridge_dma_irq_handler)(void)
{
    traceISR_ENTER();

    BaseType_t higher_priority_task_woken = pdFALSE;

    s_dma_isr_active = 1U;
    __dmb();

    for (uint32_t i = 0; i < UART_BRIDGE_MAX_CONTEXTS; i++) {
        uart_bridge_ctx_t *ctx = s_registered[i];
        if (ctx == NULL) {
            continue;
        }

        if ((ctx->tx_dma_channel != DMA_EX_CHANNEL_UNCLAIMED) &&
            (dma_irqn_get_channel_status(UART_BRIDGE_DMA_IRQ_INDEX, (uint)ctx->tx_dma_channel))) {
            dma_irqn_set_channel_enabled(UART_BRIDGE_DMA_IRQ_INDEX, (uint)ctx->tx_dma_channel, false);
            dma_irqn_acknowledge_channel(UART_BRIDGE_DMA_IRQ_INDEX, (uint)ctx->tx_dma_channel);
            xTaskNotifyFromISR(ctx->owner_task, ctx->cfg->notif_tx_complete, eSetBits, &higher_priority_task_woken);
        }

        if ((ctx->rx_dma_channel != DMA_EX_CHANNEL_UNCLAIMED) &&
            (dma_irqn_get_channel_status(UART_BRIDGE_DMA_IRQ_INDEX, (uint)ctx->rx_dma_channel))) {
            dma_irqn_acknowledge_channel(UART_BRIDGE_DMA_IRQ_INDEX, (uint)ctx->rx_dma_channel);

            const uint32_t completed_slot = ctx->rx_dma_current_buffer;
            const uint32_t full_bit = (1UL << completed_slot);

            /* The slot was still waiting for the owner task, so this fill overwrote its data: the
             * same loss the INT path counts when its ring is full. */
            if ((ctx->rx_dma_buffer_full_mask & full_bit) != 0U) {
                ctx->rx_overruns++;
                ctx->rx_dma_overrun_resync = true;
            }

            /* Masking local IRQs is sufficient because the owner tasks are pinned to core 0
             * alongside this dispatcher (see uart_bridge_common_init), and the helper stays
             * inlined in RAM in both Debug and Release builds. */
            ctx->rx_dma_slot_len[completed_slot] = (uint16_t)ctx->cfg->rx_buffer_size;
            uart_bridge_mask_and_u32(&ctx->rx_dma_flush_mask, ~full_bit);
            uart_bridge_mask_or_u32(&ctx->rx_dma_buffer_full_mask, full_bit);
            UART_BRIDGE_RX_BUFFER_ADVANCE(ctx->rx_dma_current_buffer, ctx->cfg->rx_buffer_count);

            /* Guard slot: DMA is now filling the new rx_dma_current_buffer. If that slot still
             * carries unread data, clear its full bit and flag resync immediately so the consumer
             * task never reads a slot while DMA is overwriting it. */
            const uint32_t next_bit = (1UL << ctx->rx_dma_current_buffer);
            if ((ctx->rx_dma_buffer_full_mask & next_bit) != 0U) {
                uart_bridge_mask_and_u32(&ctx->rx_dma_buffer_full_mask, ~next_bit);
                uart_bridge_mask_and_u32(&ctx->rx_dma_flush_mask, ~next_bit);
                ctx->rx_overruns++;
                ctx->rx_dma_overrun_resync = true;
            }

            xTaskNotifyFromISR(ctx->owner_task, ctx->cfg->notif_rx_available, eSetBits, &higher_priority_task_woken);
        }
    }

    __dmb();
    s_dma_isr_active = 0U;

    portYIELD_FROM_ISR(higher_priority_task_woken);
}

static bool uart_bridge_enter_handler(uart_bridge_ctx_t *ctx, const uart_bridge_rx_path_e path)
{
    if (ctx == NULL) {
        return false;
    }

    uart_bridge_ctx_lock(ctx);

    /* The owner task picked this handler from rx_use_dma read without the mutex; a reconfigure
     * from the other core may have switched the path meanwhile. */
    const bool path_ok = ((path == UART_BRIDGE_RX_PATH_ANY) || ((path == UART_BRIDGE_RX_PATH_DMA) == ctx->rx_use_dma));

    if ((ctx->uart == NULL) || (ctx->configured_uart == NULL) || (path_ok == false)) {
        uart_bridge_ctx_unlock(ctx);
        return false;
    }

    return true;
}

static void uart_bridge_arm_shared_irqs(void)
{
    for (uint32_t i = 0; i < NUM_UARTS; i++) {
        const uint irq_num = UART_BRIDGE_UART_IRQ_NUM(uart_get_instance(i));

        irq_set_exclusive_handler(irq_num, s_uart_bridge_isrs[i]);
        irq_set_enabled(irq_num, true);
    }

    const uint dma_irq_num = dma_get_irq_num(UART_BRIDGE_DMA_IRQ_INDEX);

    irq_set_exclusive_handler(dma_irq_num, uart_bridge_dma_irq_handler);
    irq_set_enabled(dma_irq_num, true);
}

static void uart_bridge_finish_sink_nonblocking(
    uart_bridge_ctx_t *ctx, uint8_t *buf, const size_t len, const bool flush)
{
    (void)ctx->cfg->rx_sink(ctx, buf, len, flush, UART_BRIDGE_SINK_ALLOW_DROP);
}

static void __not_in_flash_func(uart_bridge_uart_isr_handler)(uart_bridge_ctx_t *ctx)
{
    const uint32_t uart_int_status = uart_ex_get_int_status(ctx->uart);
    if (uart_int_status == 0U) {
        /* The owner task masked IMSC after the NVIC had already latched the line. */
        return;
    }

    traceISR_ENTER();

    uint32_t notify_bits = 0;
    BaseType_t higher_priority_task_woken = pdFALSE;

    if (uart_int_status & RP_UART_INT_OE_BITS) {
        /* Diagnostics only: the lost character cannot be recovered, the stream goes on. */
        uart_ex_clear_overrun(ctx->uart);
        ctx->rx_overruns++;
    }

    if (ctx->rx_use_dma == false) {
        const uint32_t total_size = ctx->cfg->rx_buffer_size * ctx->cfg->rx_buffer_count;

        if (uart_int_status & RP_UART_INT_RX_BITS) {
            /* Intentionally drain at most (trigger - 1) bytes to leave at least one byte in the FIFO.
             * RX_TIMEOUT only asserts while the FIFO is non-empty; the trailing byte ensures it fires
             * after the burst ends, which is the trigger for rx_int_finish() to flush the residual
             * FIFO contents and sink them. */
            const uint8_t fifo_trigger_bytes = s_rx_fifo_trigger_bytes[ctx->cfg->rx_int_fifo_level];
            /* Hard-guard the (trigger - 1) underflow path: a zero trigger would wrap the
             * loop bound to UINT32_MAX and either hang this ISR or stream past the RX
             * buffer pool. Static asserts on s_rx_fifo_trigger_bytes catch the current
             * table, but a future entry could regress; keep the runtime check too. */
            assert(fifo_trigger_bytes >= 1U);
            bool ring_full = false;
            for (uint32_t i = 0; i < (uint32_t)(fifo_trigger_bytes - 1U); i++) {
                if (!uart_is_readable(ctx->uart)) {
                    break;
                }

                if (!uart_bridge_rx_int_store(ctx, uart_ex_read_raw(ctx->uart), total_size)) {
                    ring_full = true;
                    break;
                }
            }

            if (!ring_full) {
                ring_full = uart_bridge_rx_int_ring_full(ctx, total_size);
            }

            uart_ex_clear_rx_irq_flag(ctx->uart);
            if (ring_full) {
                uart_ex_set_rx_irq_enabled(ctx->uart, false);
            }
            notify_bits |= ctx->cfg->notif_rx_available;
        }

        if (uart_int_status & RP_UART_INT_RX_TIMEOUT_BITS) {
            uart_ex_clear_rx_timeout_irq_flag(ctx->uart);
            uart_ex_set_rx_timeout_irq_enabled(ctx->uart, false);
            notify_bits |= ctx->cfg->notif_rx_timeout;
        }

        if (notify_bits != 0U) {
            if (ctx->cfg->on_rx_active != NULL) {
                ctx->cfg->on_rx_active(ctx);
            }
            xTaskNotifyFromISR(ctx->owner_task, notify_bits, eSetBits, &higher_priority_task_woken);
        }
    } else if ((uart_int_status & (RP_UART_INT_RX_BITS | RP_UART_INT_RX_TIMEOUT_BITS)) != 0U) {
        /* RXIM/RTIM are only armed between DMA sessions; an overrun alone must not start one. */
        higher_priority_task_woken = uart_bridge_rx_dma_start_receiving(ctx);
        uart_ex_clear_rx_and_rx_timeout_irq_flags(ctx->uart);

        if (ctx->cfg->on_rx_active != NULL) {
            ctx->cfg->on_rx_active(ctx);
        }
    }

    portYIELD_FROM_ISR(higher_priority_task_woken);
}

static void __not_in_flash_func(uart_bridge_uart_isr_dispatch)(const uint idx)
{
    /* Publish "active" before loading the slot so a teardown that clears the slot and then
     * reads the flag either sees us active or we see the cleared slot. */
    s_uart_isr_active[idx] = 1U;
    __dmb();

    uart_bridge_ctx_t *const ctx = s_uart_ctx[idx];
    if (ctx != NULL) {
        uart_bridge_uart_isr_handler(ctx);
    }

    __dmb();
    s_uart_isr_active[idx] = 0U;
}

static void __not_in_flash_func(uart_bridge_uart0_isr)(void)
{
    uart_bridge_uart_isr_dispatch(0);
}

static void __not_in_flash_func(uart_bridge_uart1_isr)(void)
{
    uart_bridge_uart_isr_dispatch(1);
}

static void uart_bridge_release_locked(uart_bridge_ctx_t *ctx)
{
    uart_bridge_drop_owner_entries(ctx);
    ctx->configured_uart = NULL;
    ctx->uart = NULL;
}

static void uart_bridge_deinit_uart_locked(uart_bridge_ctx_t *ctx)
{
    ctx->configured_uart = NULL;
    /* 1. Silence UART interrupt and DMA request generation and drain any UART ISR already
     *    entered on core 0 BEFORE aborting DMA or stopping the RX-idle timer; otherwise an
     *    in-flight start_receiving() could re-arm DMA IRQ / RXDMAE / timer after teardown. */
    if (ctx->uart != NULL) {
        const uint uart_idx = UART_NUM(ctx->uart);

        uart_ex_set_dma_req_enabled(ctx->uart, false, false);
        uart_ex_set_rx_and_timeout_irq_enabled(ctx->uart, false, false);
        uart_ex_set_overrun_irq_enabled(ctx->uart, false);
        uart_ex_clear_rx_and_rx_timeout_irq_flags(ctx->uart);
        uart_ex_clear_overrun(ctx->uart);

        /* Roll back the active binding: drop the dispatcher slot and return its GPIO pins to
         * SIO so the next owner starts from a clean state. The ISR handler itself stays
         * installed and its NVIC line stays enabled for the life of the firmware. */
        uart_bridge_revert_binding_locked(uart_bridge_find_binding(ctx->cfg, ctx->uart));

        /* An ISR that loaded its slot before it was cleared may still be inside the handler on
         * core 0; it must leave before DMA abort or resetting the UART block. */
        uart_bridge_wait_uart_isr_idle(uart_idx);
    }

    /* 2. Disable and abort all DMA channels once no UART ISR can re-arm them. */
    if ((ctx->rx_dma_ctrl_channel != DMA_EX_CHANNEL_UNCLAIMED) && (ctx->rx_dma_channel != DMA_EX_CHANNEL_UNCLAIMED)) {
        uart_bridge_rx_dma_abort(ctx);
    }
    if (ctx->tx_dma_channel != DMA_EX_CHANNEL_UNCLAIMED) {
        dma_ex_channel_abort_and_disable_irq((uint32_t)ctx->tx_dma_channel, UART_BRIDGE_DMA_IRQ_INDEX);
    }

    uart_bridge_wait_dma_isr_idle();

    /* 3. Quiesce the RX-idle timer: mark the session inactive, wait for any running callback
     *    to exit, and stop pending timer expirations. */
    portENTER_CRITICAL();
    ctx->rx_ongoing = false;
    ctx->rx_dma_idle_primed = false;
    portEXIT_CRITICAL();

    uart_bridge_wait_rx_timeout_cb_idle(ctx);
    (void)xTimerStop(ctx->rx_timeout_timer, portMAX_DELAY);

    /* 4. Hold the UART peripheral in reset only after all ISRs, DMA, and timer callbacks are idle. */
    if (ctx->uart != NULL) {
        uart_deinit(ctx->uart);
    }

    /* Reset all runtime state so a subsequent uart_bridge_configure_uart starts
     * from a known baseline. No ISR or timer callback can touch these fields any more. */
    ctx->rx_use_dma = false;
    ctx->rx_int_flush_pending = false;
    ctx->session_seq++;
    ctx->rx_dma_overrun_resync = false;
    ctx->rx_int_buf_pos = 0;
    ctx->rx_int_buf_tail = 0;
    ctx->rx_dma_buffer_full_mask = 0;
    ctx->rx_dma_flush_mask = 0U;
    memset(ctx->rx_dma_slot_len, 0, sizeof(ctx->rx_dma_slot_len));
    ctx->rx_dma_current_buffer = 0;
    ctx->rx_dma_next_buffer_to_send = 0;
    ctx->rx_dma_idle_last_slot = 0U;
    ctx->rx_dma_idle_last_remaining = 0U;
    ctx->tx_ongoing = false;
    ctx->tx_dma_finished = false;

    /* uart_deinit left the block held in reset, so the context must stop advertising it: this is
     * the predicate uart_bridge_enter_handler gates on, and it also keeps uart_bridge_try_claim
     * from tearing the same already-reset UART down a second time. */
    ctx->uart = NULL;
}

/**********************************************************************************************************************
 * Public Functions
 **********************************************************************************************************************/

void uart_bridge_common_init(void)
{
    assert(s_bridge_mutex == NULL);

    for (uint32_t i = 0; i < UART_BRIDGE_MAX_OWNERS; i++) {
        s_owners[i].uart = NULL;
        s_owners[i].owner = NULL;
    }

    for (uint32_t i = 0; i < UART_BRIDGE_MAX_CONTEXTS; i++) {
        s_registered[i] = NULL;
    }

    for (uint32_t i = 0; i < NUM_UARTS; i++) {
        s_uart_ctx[i] = NULL;
    }

    s_bridge_mutex = xSemaphoreCreateMutex();
    assert(s_bridge_mutex != NULL);

    /* Arm the shared lines only after the slots above are NULL and s_registered is cleared, so a
     * line that fires before the first claim dispatches nothing. */
    uart_bridge_arm_shared_irqs();
}

void uart_bridge_init(uart_bridge_ctx_t *ctx, const uart_bridge_config_t *cfg, TaskHandle_t owner_task)
{
    assert(ctx != NULL);
    assert(cfg != NULL);
    assert(cfg->rx_buffers_base != NULL);
    assert(cfg->rx_buffer_size > 0);
    if (cfg->rx_buffer_size > sizeof(ctx->rx_dma_snapshot)) {
        panic("uart_bridge: RX slot exceeds snapshot");
    }
    assert(cfg->rx_buffer_count > 0);
    assert(cfg->rx_buffer_count <= UART_BRIDGE_RX_BUFFER_COUNT_MAX);
    /* rx_buffer_count must be a power of 2 so the DMA ring-wrap, encoded as log2 of the
     * wrap region in bytes, is exact. */
    assert(UART_BRIDGE_IS_POWER_OF_2(cfg->rx_buffer_count));
    assert(cfg->rx_ctrl_block_info != NULL);
    /* channel_config_set_ring wraps the control-block read pointer on a count * 4 byte boundary,
     * so the owner's array must be aligned to it (owners declare it with aligned(...)). */
    assert((((uintptr_t)cfg->rx_ctrl_block_info) &
               ((cfg->rx_buffer_count * (uint32_t)sizeof(cfg->rx_ctrl_block_info[0])) - 1U)) == 0U);
    assert(cfg->rx_sink != NULL);
    assert(cfg->bindings != NULL);
    assert(cfg->bindings_count > 0);
    assert(cfg->rx_int_fifo_level < UART_EX_RX_FIFO_LEVEL_COUNT);

    ctx->cfg = cfg;
    ctx->owner_task = owner_task;

    /* Hardware stays detached until the first uart_bridge_try_claim: the bridge
     * does not pre-configure any binding here, and the ownership table is left
     * untouched so a subsequent claim takes the full setup path. */
    ctx->uart = NULL;

    ctx->rx_dma_channel = DMA_EX_CHANNEL_UNCLAIMED;
    ctx->rx_dma_ctrl_channel = DMA_EX_CHANNEL_UNCLAIMED;
    ctx->tx_dma_channel = DMA_EX_CHANNEL_UNCLAIMED;

    dma_ex_claim_channel_if_unclaimed(&ctx->rx_dma_channel);
    dma_ex_claim_channel_if_unclaimed(&ctx->rx_dma_ctrl_channel);
    if (cfg->tx_buffer != NULL) {
        dma_ex_claim_channel_if_unclaimed(&ctx->tx_dma_channel);
    }

    ctx->configured_uart = NULL;
    ctx->rx_use_dma = false;
    ctx->rx_int_flush_pending = false;
    ctx->session_seq = 0U;
    ctx->rx_ongoing = false;
    ctx->rx_dma_overrun_resync = false;
    ctx->rx_int_buf_pos = 0;
    ctx->rx_int_buf_tail = 0;
    ctx->rx_dma_buffer_full_mask = 0;
    ctx->rx_dma_flush_mask = 0U;
    memset(ctx->rx_dma_slot_len, 0, sizeof(ctx->rx_dma_slot_len));
    ctx->rx_dma_current_buffer = 0;
    ctx->rx_dma_next_buffer_to_send = 0;
    ctx->rx_dma_idle_last_slot = 0U;
    ctx->rx_dma_idle_last_remaining = 0U;
    ctx->rx_dma_idle_primed = false;
    ctx->tx_ongoing = false;
    ctx->tx_dma_finished = false;
    ctx->rx_overruns = 0;
    ctx->rx_frame_errors = 0;
    ctx->rx_timeout_cb_active = 0U;

    ctx->ctx_mutex = xSemaphoreCreateMutex();
    assert(ctx->ctx_mutex != NULL);

    for (uint32_t i = 0; i < cfg->rx_buffer_count; i++) {
        cfg->rx_ctrl_block_info[i] = cfg->rx_buffers_base + i * cfg->rx_buffer_size;
    }

    const TickType_t timer_period_ticks = PLATFORM_MS_TO_TICKS(cfg->rx_dma_max_timeout_ms);
    ctx->rx_timeout_timer =
        xTimerCreate(cfg->timer_name, timer_period_ticks, pdFALSE, ctx, uart_bridge_rx_timeout_callback);
    assert(ctx->rx_timeout_timer != NULL);

    /* s_registered[] is read by uart_bridge_dma_irq_handler from ISR context, so publishing a
     * new entry must be atomic with respect to that ISR; portENTER_CRITICAL is the primitive.
     *
     * SMP model: the NVIC lines were armed on core 0 by uart_bridge_common_init, so the UART
     * ISRs and the DMA dispatcher run on core 0, the same core the owner tasks are pinned to.
     * The Atomic_* helpers of the RP2040 port only mask IRQs on the calling core, which is
     * sufficient exactly because of that co-location. Structural operations arriving from
     * core 1 (swo_init, jtagtap_init) must instead mask the IRQ sources and wait for an
     * in-flight ISR to leave (uart_bridge_wait_*_isr_idle) before touching shared state. */
    portENTER_CRITICAL();
    uart_bridge_register_ctx(ctx);
    portEXIT_CRITICAL();
}

bool uart_bridge_configure_uart(uart_bridge_ctx_t *ctx, uint32_t baudrate, uint8_t data_bits, uint8_t stop_bits,
    uart_parity_t parity, bool stick_parity)
{
    assert(ctx != NULL);
    assert(baudrate > 0U);
    if (baudrate == 0U) {
        return false;
    }

    /* Hold the per-context mutex across the entire reconfigure so a concurrent eviction or
     * handler cannot touch ctx->uart or DMA mid-flight without stalling the other bridge channel. */
    uart_bridge_ctx_lock(ctx);

    /* Re-validate under the mutex: the claim may have been undone from another task or core
     * since the caller's uart_bridge_try_claim (uart_init(NULL) would reset uart0). */
    if (ctx->uart == NULL) {
        uart_bridge_ctx_unlock(ctx);
        return false;
    }

    ctx->configured_uart = NULL;
    const uint uart_idx = UART_NUM(ctx->uart);

    /* 1. Disable UART IRQ/DMA request sources and drain an already-entered UART ISR on core 0
     *    FIRST so an in-flight start_receiving() cannot re-arm DMA IRQ or timer after abort. */
    uart_ex_set_dma_req_enabled(ctx->uart, false, false);
    uart_ex_set_rx_and_timeout_irq_enabled(ctx->uart, false, false);
    uart_ex_set_overrun_irq_enabled(ctx->uart, false);
    uart_ex_clear_rx_and_rx_timeout_irq_flags(ctx->uart);
    uart_ex_clear_overrun(ctx->uart);

    uart_bridge_wait_uart_isr_idle(uart_idx);

    /* 2. Abort DMA channels and wait for any active DMA ISR to exit. */
    uart_bridge_rx_dma_abort(ctx);

    if (ctx->tx_dma_channel != DMA_EX_CHANNEL_UNCLAIMED) {
        dma_ex_channel_abort_and_disable_irq((uint32_t)ctx->tx_dma_channel, UART_BRIDGE_DMA_IRQ_INDEX);
    }

    uart_bridge_wait_dma_isr_idle();

    /* 3. Quiesce the RX-idle timer before resetting channel state so a stale callback cannot
     *    re-post notifications or reset the timer across the transition. */
    portENTER_CRITICAL();
    ctx->rx_ongoing = false;
    ctx->rx_dma_idle_primed = false;
    portEXIT_CRITICAL();

    uart_bridge_wait_rx_timeout_cb_idle(ctx);
    (void)xTimerStop(ctx->rx_timeout_timer, portMAX_DELAY);

    ctx->rx_int_buf_pos = 0;
    ctx->rx_int_buf_tail = 0;
    ctx->rx_int_flush_pending = false;
    ctx->rx_dma_overrun_resync = false;
    ctx->rx_dma_buffer_full_mask = 0;
    ctx->rx_dma_flush_mask = 0U;
    memset(ctx->rx_dma_slot_len, 0, sizeof(ctx->rx_dma_slot_len));
    ctx->rx_dma_current_buffer = 0;
    ctx->rx_dma_next_buffer_to_send = 0;
    ctx->rx_dma_idle_last_slot = 0U;
    ctx->rx_dma_idle_last_remaining = 0U;
    ctx->tx_ongoing = false;
    ctx->tx_dma_finished = false;

    /* Wipe the RX buffer pool before re-enabling hardware so the owner never observes
     * leftovers from a previous configuration. Safe here: DMA is aborted and no IRQ source
     * is armed yet. */
    memset(ctx->cfg->rx_buffers_base, 0, ctx->cfg->rx_buffer_size * ctx->cfg->rx_buffer_count);

    uart_init(ctx->uart, baudrate);

    /* uart_init leaves the UART enabled, and uart_set_format then busy-waits 15 bit times under the bridge mutex
     * (up to ~100 ms at the lowest rates). The UART was just reset, so nothing is in flight: disable it instead. */
    hw_clear_bits(&uart_get_hw(ctx->uart)->cr, UART_UARTCR_UARTEN_BITS);
    uart_set_format(ctx->uart, data_bits, stop_bits, parity);
    if (stick_parity) {
        /* PL011 stick parity: the parity bit is sent and checked as 1 with odd (mark) and as 0 with even (space). */
        hw_set_bits(&uart_get_hw(ctx->uart)->lcr_h, UART_UARTLCR_H_SPS_BITS);
    }
    hw_set_bits(&uart_get_hw(ctx->uart)->cr, UART_UARTCR_UARTEN_BITS);

    if (ctx->tx_dma_channel != DMA_EX_CHANNEL_UNCLAIMED) {
        dma_channel_config tx_config = dma_channel_get_default_config((uint)ctx->tx_dma_channel);
        channel_config_set_transfer_data_size(&tx_config, DMA_SIZE_8);
        channel_config_set_read_increment(&tx_config, true);
        channel_config_set_write_increment(&tx_config, false);
        channel_config_set_dreq(&tx_config, uart_get_dreq(ctx->uart, true));

        dma_channel_configure((uint)ctx->tx_dma_channel, &tx_config, uart_ex_get_dr_address(ctx->uart),
            ctx->cfg->tx_buffer, ctx->cfg->tx_buffer_size, false);
    }

    if (baudrate >= ctx->cfg->rx_dma_baudrate_threshold) {
        /* RX DMA path. */
        dma_channel_config rx_ctrl_config = dma_channel_get_default_config((uint)ctx->rx_dma_ctrl_channel);
        channel_config_set_transfer_data_size(&rx_ctrl_config, DMA_SIZE_32);
        channel_config_set_read_increment(&rx_ctrl_config, true);
        channel_config_set_write_increment(&rx_ctrl_config, false);
        channel_config_set_high_priority(&rx_ctrl_config, true);
        /* Ring the rx_ctrl_block_info read pointer over the count slots. The hardware encodes the wrap
         * as log2 of the region size in bytes; rx_buffer_count is asserted to be a power of 2 in
         * uart_bridge_init so __builtin_ctz gives the exact log2. */
        const uint32_t ring_wrap_bytes = ctx->cfg->rx_buffer_count * (uint32_t)sizeof(ctx->cfg->rx_ctrl_block_info[0]);
        channel_config_set_ring(&rx_ctrl_config, false, (uint)__builtin_ctz(ring_wrap_bytes));

        dma_channel_configure((uint)ctx->rx_dma_ctrl_channel, &rx_ctrl_config,
            dma_ex_get_al2_write_addr_trig((uint32_t)ctx->rx_dma_channel),
            (const volatile void *)ctx->cfg->rx_ctrl_block_info, 1, false);

        dma_channel_config rx_config = dma_channel_get_default_config((uint)ctx->rx_dma_channel);
        channel_config_set_transfer_data_size(&rx_config, DMA_SIZE_8);
        channel_config_set_read_increment(&rx_config, false);
        channel_config_set_write_increment(&rx_config, true);
        channel_config_set_dreq(&rx_config, uart_get_dreq(ctx->uart, false));
        channel_config_set_high_priority(&rx_config, true);
        channel_config_set_chain_to(&rx_config, (uint)ctx->rx_dma_ctrl_channel);

        dma_channel_configure((uint)ctx->rx_dma_channel, &rx_config, ctx->cfg->rx_buffers_base,
            uart_ex_get_dr_address(ctx->uart), ctx->cfg->rx_buffer_size, false);

        ctx->rx_use_dma = true;

        uart_ex_set_dma_req_enabled(ctx->uart, false, ctx->cfg->tx_buffer != NULL);
        dma_ex_set_channel_enabled((uint32_t)ctx->rx_dma_channel, true, false);
        dma_irqn_set_channel_enabled(UART_BRIDGE_DMA_IRQ_INDEX, (uint)ctx->rx_dma_channel, true);

        dma_channel_set_read_addr((uint)ctx->rx_dma_ctrl_channel, (void *)ctx->cfg->rx_ctrl_block_info, true);
        dma_channel_wait_for_finish_blocking((uint)ctx->rx_dma_ctrl_channel);

        /* Poll DMA progress on a short fixed cadence (stasis check in uart_bridge_rx_timeout_callback)
         * so interactive bursts flush within ~2 ticks while continuous streams stay uninterrupted. */
        uint32_t timer_period = UART_BRIDGE_RX_DMA_IDLE_POLL_MS;
        if (timer_period > ctx->cfg->rx_dma_min_timeout_ms) {
            timer_period = ctx->cfg->rx_dma_min_timeout_ms;
        }
        if (timer_period == 0U) {
            timer_period = 1U;
        }

        (void)xTimerChangePeriod(ctx->rx_timeout_timer, PLATFORM_MS_TO_TICKS(timer_period), portMAX_DELAY);
        /* xTimerChangePeriod also starts a dormant timer, but no RX session exists yet: park it
         * again. The ISR arms it with xTimerResetFromISR on the first received byte. */
        (void)xTimerStop(ctx->rx_timeout_timer, portMAX_DELAY);

        uart_ex_set_rx_and_timeout_irq_enabled(ctx->uart, true, true);
    } else {
        /* RX INT path. */
        ctx->rx_use_dma = false;

        /* uart_init() enables both RXDMAE and TXDMAE; disable RX DMA requests while INT mode owns RX. */
        uart_ex_set_dma_req_enabled(ctx->uart, false, ctx->cfg->tx_buffer != NULL);

        /* TX side is DMA-driven and never enables TXIM; the trigger field is set to a sentinel only. */
        uart_ex_set_int_fifo_levels(ctx->uart, ctx->cfg->rx_int_fifo_level, UART_EX_TX_FIFO_LEVEL_1_8);
        uart_ex_set_rx_and_timeout_irq_enabled(ctx->uart, true, true);
    }

    /* Overruns are only counted (diagnostics); the interrupt stays armed on both RX paths. */
    uart_ex_set_overrun_irq_enabled(ctx->uart, true);

    ctx->session_seq++;
    ctx->configured_uart = ctx->uart;

    uart_bridge_ctx_unlock(ctx);
    return true;
}

void uart_bridge_rx_int_process(uart_bridge_ctx_t *ctx)
{
    if (uart_bridge_enter_handler(ctx, UART_BRIDGE_RX_PATH_INT) == false) {
        return;
    }

    const uint32_t total_size = ctx->cfg->rx_buffer_size * ctx->cfg->rx_buffer_count;
    const bool flush = ctx->rx_int_flush_pending;
    const bool had_data = (ctx->rx_int_buf_pos != ctx->rx_int_buf_tail);
    /* The ISR owns the head; consuming up to a snapshot of it needs no masking. */
    const uart_bridge_sink_result_e result = uart_bridge_rx_int_drain_ring(ctx, flush);

    if (result == UART_BRIDGE_SINK_OK) {
        if (flush) {
            ctx->rx_int_flush_pending = false;
            ctx->rx_ongoing = (ctx->rx_int_buf_pos != ctx->rx_int_buf_tail);
        } else if (had_data) {
            /* A late USB wake-up after the timeout drained the ring must not relight the SER LED. */
            ctx->rx_ongoing = true;
        }
    } else {
        ctx->rx_ongoing = true;
    }

    /* Only re-arm RXIM when the RAM ring has space (avoid an ISR storm on a still-full ring). */
    if (!uart_bridge_rx_int_ring_full(ctx, total_size)) {
        uart_ex_set_rx_irq_enabled(ctx->uart, true);
    }

    uart_bridge_ctx_unlock(ctx);

    if (result == UART_BRIDGE_SINK_RETRY) {
        uart_bridge_rx_int_retry_later(ctx, ctx->cfg->notif_rx_available);
    }
}

void uart_bridge_rx_int_finish(uart_bridge_ctx_t *ctx)
{
    if (uart_bridge_enter_handler(ctx, UART_BRIDGE_RX_PATH_INT) == false) {
        return;
    }

    const uint32_t total_size = ctx->cfg->rx_buffer_size * ctx->cfg->rx_buffer_count;

    /* Mask RXIM briefly ONLY while draining the hardware FIFO so the task is the sole ring-head
     * writer; re-arm RXIM immediately afterwards (when space exists) before draining to USB so slow
     * USB writes never starve incoming bytes in the 32-byte PL011 FIFO. */
    uart_ex_set_rx_irq_enabled(ctx->uart, false);

    while (uart_is_readable(ctx->uart)) {
        if (!uart_bridge_rx_int_store(ctx, uart_ex_read_raw(ctx->uart), total_size)) {
            break;
        }
    }

    if (!uart_bridge_rx_int_ring_full(ctx, total_size)) {
        uart_ex_set_rx_irq_enabled(ctx->uart, true);
    }

    const uart_bridge_sink_result_e result = uart_bridge_rx_int_drain_ring(ctx, UART_BRIDGE_SINK_FLUSH);

    ctx->rx_int_flush_pending = (result == UART_BRIDGE_SINK_STALL);
    ctx->rx_ongoing = ((result != UART_BRIDGE_SINK_OK) || (ctx->rx_int_buf_pos != ctx->rx_int_buf_tail));
    /* If draining freed space from a full ring, ensure RXIM is armed again (without re-arming if the
     * ISR itself filled and masked RXIM during drain_ring()). */
    if (!uart_bridge_rx_int_ring_full(ctx, total_size)) {
        uart_ex_set_rx_irq_enabled(ctx->uart, true);
    }
    uart_ex_set_rx_timeout_irq_enabled(ctx->uart, true);

    uart_bridge_ctx_unlock(ctx);

    if (result == UART_BRIDGE_SINK_RETRY) {
        /* The tail still needs its end-of-frame flush, so retry the finish itself. */
        uart_bridge_rx_int_retry_later(ctx, ctx->cfg->notif_rx_timeout);
    }
}

static size_t uart_bridge_dma_slot_len(const uart_bridge_ctx_t *const ctx, const uint32_t slot)
{
    const uint16_t raw_len = ctx->rx_dma_slot_len[slot];
    if ((raw_len > 0U) && (raw_len <= ctx->cfg->rx_buffer_size)) {
        return (size_t)raw_len;
    }
    return (size_t)ctx->cfg->rx_buffer_size;
}

static void uart_bridge_rearm_rx_dma(uart_bridge_ctx_t *ctx)
{
    dma_ex_set_chain_to((uint32_t)ctx->rx_dma_channel, (uint32_t)ctx->rx_dma_ctrl_channel);
    dma_ex_set_channel_enabled((uint32_t)ctx->rx_dma_channel, true, false);
    dma_ex_set_channel_enabled((uint32_t)ctx->rx_dma_ctrl_channel, true, false);
    dma_channel_set_read_addr(
        (uint)ctx->rx_dma_ctrl_channel, (void *)(ctx->cfg->rx_ctrl_block_info + ctx->rx_dma_current_buffer), true);
    dma_channel_wait_for_finish_blocking((uint)ctx->rx_dma_ctrl_channel);
    uart_ex_set_rx_and_timeout_irq_enabled(ctx->uart, true, true);
}

void uart_bridge_rx_dma_process_buffers(uart_bridge_ctx_t *ctx)
{
    if (uart_bridge_enter_handler(ctx, UART_BRIDGE_RX_PATH_DMA) == false) {
        return;
    }

    if (ctx->rx_ongoing) {
        (void)xTimerReset(ctx->rx_timeout_timer, 0);
    }
    uint32_t last_timer_reset_ms = platform_time_ms();
    const uint32_t session_seq = ctx->session_seq;
    uint32_t budget = ctx->cfg->rx_buffer_count;

    while (1) {
        /* A continuous producer can refill each slot before the next iteration. Give TX, line
         * changes and other users of ctx_mutex a turn after at most one ring of work. */
        if (budget == 0U) {
            if (ctx->rx_dma_buffer_full_mask != 0U) {
                xTaskNotify(ctx->owner_task, ctx->cfg->notif_rx_available, eSetBits);
            }
            break;
        }
        budget--;

        if (ctx->rx_dma_overrun_resync) {
            /* DMA wrapped past the unread tail; drop the active slot's stale full bit (DMA is
             * overwriting it now) and advance to the oldest still-intact slot right after it. */
            portENTER_CRITICAL();
            ctx->rx_dma_overrun_resync = false;
            const uint32_t active_slot = ctx->rx_dma_current_buffer;
            ctx->rx_dma_buffer_full_mask &= ~(1UL << active_slot);
            ctx->rx_dma_flush_mask &= ~(1UL << active_slot);
            uint32_t oldest = active_slot;
            UART_BRIDGE_RX_BUFFER_ADVANCE(oldest, ctx->cfg->rx_buffer_count);
            ctx->rx_dma_next_buffer_to_send = oldest;
            portEXIT_CRITICAL();
        }

        const uint32_t buffer_state = ctx->rx_dma_buffer_full_mask;
        const uint32_t slot = ctx->rx_dma_next_buffer_to_send;
        const uint32_t buffer_bit = (1UL << slot);
        const bool allow_drop = (__builtin_popcount(buffer_state) >= (int)ctx->cfg->rx_drop_threshold);

        if ((buffer_state & buffer_bit) == 0U) {
            break;
        }

        const size_t slot_len = uart_bridge_dma_slot_len(ctx, slot);
        const bool slot_flush = ((ctx->rx_dma_flush_mask & buffer_bit) != 0U);
        const uint8_t *const buf = ctx->cfg->rx_buffers_base + ((size_t)slot * ctx->cfg->rx_buffer_size);

        /* DMA wraps independently of ctx_mutex. Never pass a live slot into deferred USB or the decoder. */
        memcpy(ctx->rx_dma_snapshot, buf, slot_len);
        __dmb();
        if (ctx->rx_dma_overrun_resync) {
            continue;
        }
        const uart_bridge_sink_result_e result = ctx->cfg->rx_sink(ctx, ctx->rx_dma_snapshot, slot_len,
            slot_flush ? UART_BRIDGE_SINK_FLUSH : UART_BRIDGE_SINK_NO_FLUSH, allow_drop);

        if (result == UART_BRIDGE_SINK_OK) {
            portENTER_CRITICAL();
            if (!ctx->rx_dma_overrun_resync) {
                ctx->rx_dma_buffer_full_mask &= ~buffer_bit;
                ctx->rx_dma_flush_mask &= ~buffer_bit;
                UART_BRIDGE_RX_BUFFER_ADVANCE(ctx->rx_dma_next_buffer_to_send, ctx->cfg->rx_buffer_count);
            }
            portEXIT_CRITICAL();

            /* Keep the RX-idle timer from expiring mid-stream during long back-to-back DMA drains. */
            const uint32_t now_ms = platform_time_ms();
            if ((ctx->rx_ongoing) && ((now_ms - last_timer_reset_ms) >= UART_BRIDGE_RX_DMA_TIMER_REFRESH_MS)) {
                portENTER_CRITICAL();
                ctx->rx_dma_idle_primed = false;
                portEXIT_CRITICAL();
                (void)xTimerReset(ctx->rx_timeout_timer, 0);
                last_timer_reset_ms = now_ms;
            }
        } else if (result == UART_BRIDGE_SINK_RETRY) {
            if (ctx->rx_ongoing) {
                (void)xTimerReset(ctx->rx_timeout_timer, 0);
                last_timer_reset_ms = platform_time_ms();
            }

            /* Back-pressure can persist for an unbounded number of retries, so do not hold the
             * context mutex across the delay, and re-validate ownership and RX path after it. */
            uart_bridge_ctx_unlock(ctx);
            vTaskDelay(PLATFORM_MS_TO_TICKS(1));
            uart_bridge_ctx_lock(ctx);

            if ((ctx->uart == NULL) || (ctx->configured_uart == NULL) ||
                (ctx->rx_use_dma == false) || (ctx->session_seq != session_seq)) {
                break;
            }
        } else {
            /* Refresh the idle timer before exiting on transient USB back-pressure so an imminent
             * idle expiry does not immediately drop buffered slots while USB drains. */
            if (ctx->rx_ongoing) {
                portENTER_CRITICAL();
                ctx->rx_dma_idle_primed = false;
                portEXIT_CRITICAL();
                (void)xTimerReset(ctx->rx_timeout_timer, 0);
            }
            break; /* UART_BRIDGE_SINK_STALL */
        }
    }

    uart_bridge_ctx_unlock(ctx);
}

void uart_bridge_rx_dma_finish_receiving(uart_bridge_ctx_t *ctx)
{
    if (uart_bridge_enter_handler(ctx, UART_BRIDGE_RX_PATH_DMA) == false) {
        return;
    }

    /* Runtime check rather than an assert: the caller tests rx_ongoing before notifying us, but
     * a concurrent reconfigure on core 1 can clear it before we get the mutex. */
    if (ctx->rx_ongoing == false) {
        uart_bridge_ctx_unlock(ctx);
        return;
    }

    /* 1. Stop new RX DREQs; under critical section sever chaining (RP2350-E5), disable ctrl and data
     *    channel EN, and mask the RX DMA IRQ before any ISR can be suppressed behind our back. */
    uart_ex_set_dma_req_enabled(ctx->uart, false, ctx->cfg->tx_buffer != NULL);
    portENTER_CRITICAL();
    dma_ex_set_chain_to((uint32_t)ctx->rx_dma_channel, (uint32_t)ctx->rx_dma_channel);
    dma_ex_set_channel_enabled((uint32_t)ctx->rx_dma_ctrl_channel, false, false);
    dma_ex_set_channel_enabled((uint32_t)ctx->rx_dma_channel, false, false);
    dma_irqn_set_channel_enabled(UART_BRIDGE_DMA_IRQ_INDEX, (uint)ctx->rx_dma_channel, false);
    portEXIT_CRITICAL();

    /* The dispatcher cannot be re-entered for this channel now; wait for an instance that had
     * already entered so it cannot still advance rx_dma_current_buffer under the copy below. */
    uart_bridge_wait_dma_isr_idle();

    /* Sample WRITE_ADDR, TRANS_COUNT, and unhandled completion flag BEFORE aborting: on RP2040/RP2350
     * asserting CHAN_ABORT clears TRANS_COUNT to 0, which would otherwise make every partial slot
     * appear 100% full (rx_buffer_size - 0). Because RX DMA DREQ and CTRL.EN are already disabled,
     * no further DMA transfers can start while we sample and abort. */
    const uintptr_t write_addr = (uintptr_t)dma_hw->ch[ctx->rx_dma_channel].write_addr;
    const uint32_t remaining = dma_ex_get_trans_count((uint32_t)ctx->rx_dma_channel);
    const bool completed_unhandled = ((dma_hw->intr & (1UL << (uint)ctx->rx_dma_channel)) != 0U);

    dma_channel_abort((uint)ctx->rx_dma_ctrl_channel);
    dma_channel_abort((uint)ctx->rx_dma_channel);
    dma_irqn_acknowledge_channel(UART_BRIDGE_DMA_IRQ_INDEX, (uint)ctx->rx_dma_ctrl_channel);
    dma_irqn_acknowledge_channel(UART_BRIDGE_DMA_IRQ_INDEX, (uint)ctx->rx_dma_channel);

    uint32_t current_buffer = ctx->rx_dma_current_buffer;
    const uintptr_t slot_start =
        (uintptr_t)(ctx->cfg->rx_buffers_base + ((size_t)current_buffer * ctx->cfg->rx_buffer_size));
    const uintptr_t slot_end = (slot_start + ctx->cfg->rx_buffer_size);

    /* If slot K finished and ctrl already reloaded rx_dma_channel to slot K+1 while DMA IRQ was masked,
     * account for the full slot K first so its bytes are never lost (including when K+1 also filled to
     * remaining == 0). Distinguish a reloaded K+1 from an un-reloaded wrap/completion at slot K end. */
    uint32_t next_slot = current_buffer;
    UART_BRIDGE_RX_BUFFER_ADVANCE(next_slot, ctx->cfg->rx_buffer_count);
    const uintptr_t next_slot_start =
        (uintptr_t)(ctx->cfg->rx_buffers_base + ((size_t)next_slot * ctx->cfg->rx_buffer_size));
    const uintptr_t next_slot_end = (next_slot_start + ctx->cfg->rx_buffer_size);
    const bool in_next_slot = ((write_addr >= next_slot_start) && (write_addr <= next_slot_end));
    const bool at_k_end_unreloaded = ((write_addr == slot_end) && (remaining == 0U));
    const bool reloaded_next_slot = ((completed_unhandled) && (in_next_slot) && (!at_k_end_unreloaded));

    if (reloaded_next_slot) {
        const uint32_t completed_bit = (1UL << current_buffer);
        if ((ctx->rx_dma_buffer_full_mask & completed_bit) != 0U) {
            ctx->rx_overruns++;
            ctx->rx_dma_overrun_resync = true;
        }
        ctx->rx_dma_slot_len[current_buffer] = (uint16_t)ctx->cfg->rx_buffer_size;
        uart_bridge_mask_and_u32(&ctx->rx_dma_flush_mask, ~completed_bit);
        uart_bridge_mask_or_u32(&ctx->rx_dma_buffer_full_mask, completed_bit);
        UART_BRIDGE_RX_BUFFER_ADVANCE(current_buffer, ctx->cfg->rx_buffer_count);
    }

    const uint32_t data_in_buffer = (ctx->cfg->rx_buffer_size - remaining);
    uint32_t next_dma_buffer = current_buffer;
    if (data_in_buffer > 0U) {
        UART_BRIDGE_RX_BUFFER_ADVANCE(next_dma_buffer, ctx->cfg->rx_buffer_count);
    }
    ctx->rx_dma_current_buffer = next_dma_buffer;

    portENTER_CRITICAL();
    ctx->rx_ongoing = false;
    ctx->rx_dma_idle_primed = false;
    portEXIT_CRITICAL();
    (void)xTimerStop(ctx->rx_timeout_timer, portMAX_DELAY);

    /* 2. Handle overrun resync and any overwritten unread slot at current_buffer.
     *    When a burst ends on a slot boundary (data_in_buffer == 0), the DMA ISR may have
     *    already cleared current_buffer's guard bit; in that case the oldest intact full slot
     *    sits at (current_buffer + 1) % rx_buffer_count, not at current_buffer. */
    if (ctx->rx_dma_overrun_resync) {
        ctx->rx_dma_overrun_resync = false;
        uint32_t oldest = next_dma_buffer;
        if ((data_in_buffer == 0U) && ((ctx->rx_dma_buffer_full_mask & (1UL << current_buffer)) == 0U)) {
            UART_BRIDGE_RX_BUFFER_ADVANCE(oldest, ctx->cfg->rx_buffer_count);
        }
        ctx->rx_dma_next_buffer_to_send = oldest;
    }

    if (data_in_buffer > 0U) {
        const uint32_t current_bit = (1UL << current_buffer);
        if ((ctx->rx_dma_buffer_full_mask & current_bit) != 0U) {
            uart_bridge_mask_and_u32(&ctx->rx_dma_buffer_full_mask, ~current_bit);
            uart_bridge_mask_and_u32(&ctx->rx_dma_flush_mask, ~current_bit);
            ctx->rx_overruns++;
            ctx->rx_dma_next_buffer_to_send = next_dma_buffer;
        }
    }

    /* Fast path when nothing is queued and the partial slot is empty: re-arm RX DMA right away. */
    if ((ctx->rx_dma_buffer_full_mask == 0U) && (data_in_buffer == 0U)) {
        ctx->rx_dma_next_buffer_to_send = next_dma_buffer;
        uart_bridge_rearm_rx_dma(ctx);
        uart_bridge_ctx_unlock(ctx);
        return;
    }

    /* Slow path: queued full slots or a partial tail remain. Enqueue any partial
     * tail into the DMA slot ring with its flush marker, free the single target DMA slot only if
     * all 32 slots are occupied, re-arm RX DMA immediately, and let rx_dma_process_buffers()
     * drain the ring asynchronously under normal rx_drop_threshold / USB TX wakeup control. */
    if (data_in_buffer > 0U) {
        const uint32_t tail_bit = (1UL << current_buffer);
        ctx->rx_dma_slot_len[current_buffer] = (uint16_t)data_in_buffer;
        uart_bridge_mask_or_u32(&ctx->rx_dma_flush_mask, tail_bit);
        uart_bridge_mask_or_u32(&ctx->rx_dma_buffer_full_mask, tail_bit);
    } else if (ctx->rx_dma_buffer_full_mask != 0U) {
        const uint32_t count = ctx->cfg->rx_buffer_count;
        uint32_t last_slot = (current_buffer + count - 1U) % count;
        for (uint32_t step = 0U; step < count; step++) {
            if ((ctx->rx_dma_buffer_full_mask & (1UL << last_slot)) != 0U) {
                uart_bridge_mask_or_u32(&ctx->rx_dma_flush_mask, (1UL << last_slot));
                break;
            }
            last_slot = (last_slot + count - 1U) % count;
        }
    }

    uint8_t *const evict_buf = ctx->rx_dma_snapshot;
    size_t evict_len = 0U;
    bool evict_flush = false;
    bool have_evict_buf = false;

    if (((ctx->rx_dma_buffer_full_mask & (1UL << next_dma_buffer)) != 0U) &&
        (ctx->rx_dma_next_buffer_to_send == next_dma_buffer)) {
        const uint32_t slot = ctx->rx_dma_next_buffer_to_send;
        const uint32_t buffer_bit = (1UL << slot);
        evict_len = uart_bridge_dma_slot_len(ctx, slot);
        evict_flush = ((ctx->rx_dma_flush_mask & buffer_bit) != 0U);
        const uint8_t *const buf = ctx->cfg->rx_buffers_base + ((size_t)slot * ctx->cfg->rx_buffer_size);
        memcpy(evict_buf, buf, evict_len);
        uart_bridge_mask_and_u32(&ctx->rx_dma_buffer_full_mask, ~buffer_bit);
        uart_bridge_mask_and_u32(&ctx->rx_dma_flush_mask, ~buffer_bit);
        UART_BRIDGE_RX_BUFFER_ADVANCE(ctx->rx_dma_next_buffer_to_send, ctx->cfg->rx_buffer_count);
        have_evict_buf = true;
    }

    while ((ctx->rx_dma_buffer_full_mask & (1UL << next_dma_buffer)) != 0U) {
        const uint32_t slot = ctx->rx_dma_next_buffer_to_send;
        const uint32_t buffer_bit = (1UL << slot);
        if ((ctx->rx_dma_buffer_full_mask & buffer_bit) == 0U) {
            /* Unexpected gap in ring order: clear the target slot so DMA never aliases live data. */
            const uint32_t target_bit = (1UL << next_dma_buffer);
            uart_bridge_mask_and_u32(&ctx->rx_dma_buffer_full_mask, ~target_bit);
            uart_bridge_mask_and_u32(&ctx->rx_dma_flush_mask, ~target_bit);
            break;
        }
        const size_t slot_len = uart_bridge_dma_slot_len(ctx, slot);
        const bool slot_flush = ((ctx->rx_dma_flush_mask & buffer_bit) != 0U);
        uart_bridge_mask_and_u32(&ctx->rx_dma_buffer_full_mask, ~buffer_bit);
        uart_bridge_mask_and_u32(&ctx->rx_dma_flush_mask, ~buffer_bit);
        UART_BRIDGE_RX_BUFFER_ADVANCE(ctx->rx_dma_next_buffer_to_send, ctx->cfg->rx_buffer_count);
        uint8_t *const buf = ctx->cfg->rx_buffers_base + ((size_t)slot * ctx->cfg->rx_buffer_size);
        uart_bridge_finish_sink_nonblocking(ctx, buf, slot_len, slot_flush);
    }

    uart_bridge_rearm_rx_dma(ctx);

    if (have_evict_buf) {
        uart_bridge_finish_sink_nonblocking(ctx, evict_buf, evict_len, evict_flush);
    }

    const bool have_queued_slots = (ctx->rx_dma_buffer_full_mask != 0U);
    uart_bridge_ctx_unlock(ctx);

    if (have_queued_slots) {
        xTaskNotify(ctx->owner_task, ctx->cfg->notif_rx_available, eSetBits);
    }
}

void uart_bridge_rx_discard_backlog(uart_bridge_ctx_t *ctx)
{
    if (ctx->rx_use_dma) {
        /* Retire the partially filled slot before draining queued slots with the output muted. */
        if (ctx->rx_ongoing) {
            uart_bridge_rx_dma_finish_receiving(ctx);
        }
        uart_bridge_rx_dma_process_buffers(ctx);
    } else {
        uart_bridge_rx_int_finish(ctx);
    }
}

void uart_bridge_tx_dma_send(uart_bridge_ctx_t *ctx)
{
    if (uart_bridge_enter_handler(ctx, UART_BRIDGE_RX_PATH_ANY) == false) {
        return;
    }

    /* A busy channel means this is a TX_COMPLETE left by a transfer that a reconfigure or rebind aborted: the
     * transfer started since then still reads tx_buffer and will notify again when it ends. */
    if ((ctx->tx_dma_channel == DMA_EX_CHANNEL_UNCLAIMED) || (ctx->cfg->tx_source == NULL) ||
        (dma_channel_is_busy((uint)ctx->tx_dma_channel))) {
        uart_bridge_ctx_unlock(ctx);
        return;
    }

    const size_t read_count = ctx->cfg->tx_source(ctx, ctx->cfg->tx_buffer, ctx->cfg->tx_buffer_size);

    if (read_count != 0) {
        dma_irqn_acknowledge_channel(UART_BRIDGE_DMA_IRQ_INDEX, (uint)ctx->tx_dma_channel);
        dma_irqn_set_channel_enabled(UART_BRIDGE_DMA_IRQ_INDEX, (uint)ctx->tx_dma_channel, false);

        dma_channel_set_read_addr((uint)ctx->tx_dma_channel, ctx->cfg->tx_buffer, false);
        dma_channel_set_write_addr((uint)ctx->tx_dma_channel, uart_ex_get_dr_address(ctx->uart), false);
        __dmb();
        dma_channel_set_trans_count((uint)ctx->tx_dma_channel, read_count, true);

        ctx->tx_ongoing = true;
        ctx->tx_dma_finished = false;

        dma_irqn_set_channel_enabled(UART_BRIDGE_DMA_IRQ_INDEX, (uint)ctx->tx_dma_channel, true);
    } else if (ctx->tx_ongoing) {
        ctx->tx_dma_finished = true;
    }

    uart_bridge_ctx_unlock(ctx);
}

bool uart_bridge_tx_dma_check_finished(uart_bridge_ctx_t *ctx)
{
    /* No UART bound means there is nothing left to drain, so report the line as idle. */
    if (uart_bridge_enter_handler(ctx, UART_BRIDGE_RX_PATH_ANY) == false) {
        return true;
    }

    const bool finished =
        ((ctx->tx_dma_channel == DMA_EX_CHANNEL_UNCLAIMED) || (uart_ex_is_transmitting(ctx->uart) == false));
    if (finished) {
        ctx->tx_ongoing = false;
        ctx->tx_dma_finished = false;
    }

    uart_bridge_ctx_unlock(ctx);

    return finished;
}

uint32_t uart_bridge_set_break(uart_bridge_ctx_t *ctx, const bool enabled)
{
    if (uart_bridge_enter_handler(ctx, UART_BRIDGE_RX_PATH_ANY) == false) {
        return 0U;
    }

    uart_ex_set_break(ctx->uart, enabled);
    const uint32_t baud = uart_ex_get_baudrate(ctx->uart);
    uart_bridge_ctx_unlock(ctx);
    return baud;
}

bool uart_bridge_try_claim(uart_bridge_ctx_t *ctx, uart_inst_t *new_uart, bool force)
{
    if ((ctx == NULL) || (new_uart == NULL)) {
        return false;
    }

    /* Resolve the binding for the requested UART up front: the bridge needs the
     * binding both for the IRQ line and for the GPIO + ISR install sequence below.
     * A missing binding is a configuration error on the owner side. */
    const uart_bridge_binding_t *new_binding = uart_bridge_find_binding(ctx->cfg, new_uart);
    if (new_binding == NULL) {
        assert(false);
        return false;
    }

    uart_bridge_lock();

    /* Check the caller's veto hook BEFORE touching or evicting the current owner: a lockout raised
     * between the caller's decision and this point aborts the claim with every binding intact. */
    if ((ctx->cfg->claim_allowed != NULL) && (ctx->cfg->claim_allowed(ctx, new_uart) == false)) {
        uart_bridge_unlock();
        return false;
    }

    int slot = uart_bridge_find_slot_for_uart(new_uart);
    uart_bridge_ctx_t *current_owner = (slot >= 0) ? s_owners[slot].owner : NULL;
    uart_bridge_ctx_t *evicted_owner = NULL;

    if ((current_owner != NULL) && (current_owner != ctx)) {
        /* The UART is owned by a different context. */
        if ((!force) || (current_owner->cfg == NULL) || (current_owner->cfg->on_release_request == NULL)) {
            uart_bridge_unlock();
            return false;
        }

        /* Detach hardware and drop table ownership atomically under s_bridge_mutex and the
         * evicted owner's ctx_mutex (released before acquiring ctx->ctx_mutex to preserve lock order). */
        uart_bridge_ctx_lock(current_owner);
        if (current_owner->uart == new_uart) {
            uart_bridge_deinit_uart_locked(current_owner);
        }
        uart_bridge_release_locked(current_owner);
        uart_bridge_ctx_unlock(current_owner);
        evicted_owner = current_owner;
    }

    uart_bridge_ctx_lock(ctx);

    if (ctx->uart == new_uart) {
        uart_bridge_ctx_unlock(ctx);
        uart_bridge_unlock();
        return true;
    }

    /* Tear down the hardware on our previously-bound UART, if any.  This masks the
     * old binding's UART IRQ line, retracts the bridge dispatcher slot, returns its
     * GPIO pins to SIO, and resets per-context runtime state so the subsequent
     * uart_bridge_configure_uart starts from a known baseline. */
    if (ctx->uart != NULL) {
        uart_bridge_deinit_uart_locked(ctx);
    }
    /* Always drop any stale ownership entries for ctx so a single context never
     * occupies more than one slot, regardless of prior pathological state. */
    uart_bridge_release_locked(ctx);

    slot = uart_bridge_find_slot_for_uart(new_uart);
    if (slot < 0) {
        slot = uart_bridge_find_free_slot();
    }
    if (slot < 0) {
        uart_bridge_ctx_unlock(ctx);
        uart_bridge_unlock();
        return false;
    }

    s_owners[slot].uart = new_uart;
    s_owners[slot].owner = ctx;
    ctx->configured_uart = NULL;
    ctx->uart = new_uart;

    /* Apply the new binding's GPIO functions, publish ctx as the new dispatcher
     * slot owner for binding->uart, and enable the UART IRQ line in the NVIC.
     * The UART peripheral itself is configured by the subsequent
     * uart_bridge_configure_uart call. */
    uart_bridge_apply_binding_locked(ctx, new_binding);

    uart_bridge_ctx_unlock(ctx);
    uart_bridge_unlock();

    /* Notify the evicted owner only after the new owner holds the slot and the mutex is free. */
    if (evicted_owner != NULL) {
        (void)evicted_owner->cfg->on_release_request(evicted_owner);
    }

    return true;
}

void uart_bridge_release(uart_bridge_ctx_t *ctx)
{
    if (ctx == NULL) {
        return;
    }

    uart_bridge_lock();
    uart_bridge_ctx_lock(ctx);
    uart_bridge_release_locked(ctx);
    uart_bridge_ctx_unlock(ctx);
    uart_bridge_unlock();
}

uart_bridge_ctx_t *uart_bridge_get_owner(uart_inst_t *uart)
{
    if (uart == NULL) {
        return NULL;
    }

    uart_bridge_ctx_t *owner = NULL;

    uart_bridge_lock();
    const int slot = uart_bridge_find_slot_for_uart(uart);
    if (slot >= 0) {
        owner = s_owners[slot].owner;
    }
    uart_bridge_unlock();

    return owner;
}

void uart_bridge_deinit_uart(uart_bridge_ctx_t *ctx)
{
    if (ctx == NULL) {
        return;
    }

    uart_bridge_ctx_lock(ctx);
    uart_bridge_deinit_uart_locked(ctx);
    uart_bridge_ctx_unlock(ctx);
}

bool uart_bridge_deinit_uart_if_bound(uart_bridge_ctx_t *ctx, uart_inst_t *uart)
{
    if ((ctx == NULL) || (uart == NULL)) {
        return false;
    }

    uart_bridge_lock();
    uart_bridge_ctx_lock(ctx);

    if (ctx->uart != uart) {
        uart_bridge_ctx_unlock(ctx);
        uart_bridge_unlock();
        return false;
    }

    uart_bridge_deinit_uart_locked(ctx);
    uart_bridge_release_locked(ctx);

    uart_bridge_ctx_unlock(ctx);
    uart_bridge_unlock();
    return true;
}

void uart_bridge_get_rx_errors(const uart_bridge_ctx_t *ctx, uart_bridge_rx_errors_t *errors)
{
    if (errors == NULL) {
        return;
    }

    errors->overruns = (ctx != NULL) ? ctx->rx_overruns : 0U;
    errors->frame_errors = (ctx != NULL) ? ctx->rx_frame_errors : 0U;
}

void uart_bridge_deinit(uart_bridge_ctx_t *ctx)
{
    if (ctx == NULL) {
        return;
    }

    uart_bridge_lock();
    uart_bridge_ctx_lock(ctx);

    uart_bridge_deinit_uart_locked(ctx);
    uart_bridge_release_locked(ctx);

    if (ctx->rx_timeout_timer != NULL) {
        xTimerDelete(ctx->rx_timeout_timer, portMAX_DELAY);
        ctx->rx_timeout_timer = NULL;
    }

    if (ctx->rx_dma_channel != DMA_EX_CHANNEL_UNCLAIMED) {
        dma_channel_unclaim((uint)ctx->rx_dma_channel);
        ctx->rx_dma_channel = DMA_EX_CHANNEL_UNCLAIMED;
    }
    if (ctx->rx_dma_ctrl_channel != DMA_EX_CHANNEL_UNCLAIMED) {
        dma_channel_unclaim((uint)ctx->rx_dma_ctrl_channel);
        ctx->rx_dma_ctrl_channel = DMA_EX_CHANNEL_UNCLAIMED;
    }
    if (ctx->tx_dma_channel != DMA_EX_CHANNEL_UNCLAIMED) {
        dma_channel_unclaim((uint)ctx->tx_dma_channel);
        ctx->tx_dma_channel = DMA_EX_CHANNEL_UNCLAIMED;
    }

    /* Remove from the DMA dispatcher. The window must be atomic w.r.t. the dispatcher, which
     * runs in IRQ context; the bridge mutex alone is insufficient there. The shared IRQ lines
     * are deliberately left armed: they belong to uart_bridge_arm_shared_irqs and can only be
     * masked from the core that enabled them, which is not necessarily this one. Dropping the
     * dispatcher entry is what stops delivery to this context. */
    portENTER_CRITICAL();
    uart_bridge_unregister_ctx(ctx);
    portEXIT_CRITICAL();

    SemaphoreHandle_t ctx_mutex = ctx->ctx_mutex;
    ctx->ctx_mutex = NULL;
    if (ctx_mutex != NULL) {
        xSemaphoreGive(ctx_mutex);
        vSemaphoreDelete(ctx_mutex);
    }

    uart_bridge_unlock();
}
