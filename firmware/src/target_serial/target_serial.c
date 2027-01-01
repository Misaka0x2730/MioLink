/*
 * This file was originally part of Black Magic Debug project.
 *
 * Modified for MioLink project.
 *
 * Copyright (C) 2011 Black Sphere Technologies Ltd.
 * Written by Gareth McMullin <gareth@blacksphere.co.nz>
 * Copyright (C) 2022-2024 1BitSquared <info@1bitsquared.com>
 * Written by Rachel Mant <git@dragonmux.network>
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

/**********************************************************************************************************************
 * Private Includes
 **********************************************************************************************************************/

#include "general.h"

#include "hardware/uart.h"

#include "platform.h"
#include "platform_timing.h"

#include "FreeRTOS.h"
#include "semphr.h"
#include "task.h"
#include "timers.h"

#include "tusb.h"
#include "device/usbd_pvt.h"

#include "uart_bridge.h"
#include "usb.h"
#include "usb_cdc.h"
#include "target_serial.h"

#if defined(ENABLE_SEGGER_RTT)
#include "SEGGER_RTT.h"
#endif

#if defined(ENABLE_RTT)
#include "rtt_if_ex.h"
#endif

#if defined(PLATFORM_HAS_TRACESWO)
#include "swo.h"
#endif

#include <stdatomic.h>

/**********************************************************************************************************************
 * Private Definitions
 **********************************************************************************************************************/

#define TARGET_SERIAL_UART_RX_INT_FIFO_LEVEL \
    (UART_BRIDGE_DEFAULT_RX_INT_FIFO_LEVEL) /**< UART RX FIFO trigger level used in IRQ mode. */

#define TARGET_SERIAL_UART_DMA_RX_TOTAL_BUFFERS_SIZE (8 * 1024) /**< Total RX DMA staging area, in bytes. */
#define TARGET_SERIAL_UART_DMA_RX_NUMBER_OF_BUFFERS  (32)       /**< Number of DMA RX ring buffers. */
#define TARGET_SERIAL_UART_DMA_RX_BUFFER_SIZE       \
    (TARGET_SERIAL_UART_DMA_RX_TOTAL_BUFFERS_SIZE / \
        TARGET_SERIAL_UART_DMA_RX_NUMBER_OF_BUFFERS) /**< Single RX buffer size. */

/**
 * \brief Drop-buffer threshold for the target-serial RX DMA ring.
 */
#define TARGET_SERIAL_UART_DMA_RX_DROP_BUFFER_THRESHOLD \
    (UART_BRIDGE_DEFAULT_RX_DROP_THRESHOLD(TARGET_SERIAL_UART_DMA_RX_NUMBER_OF_BUFFERS))

#if (TARGET_SERIAL_UART_DMA_RX_NUMBER_OF_BUFFERS < 4)
#error "TARGET_SERIAL_UART_DMA_RX_NUMBER_OF_BUFFERS should be at least 4"
#endif

#define TARGET_SERIAL_UART_DMA_RX_BAUDRATE_THRESHOLD \
    (UART_BRIDGE_DEFAULT_RX_DMA_BAUDRATE_THRESHOLD) /**< Below this baud, use IRQ RX path instead of DMA. */
/** Minimum DMA RX idle timeout, ms. */
#define TARGET_SERIAL_UART_DMA_RX_MIN_TIMEOUT (UART_BRIDGE_DEFAULT_RX_DMA_MIN_TIMEOUT_MS)
/** Maximum DMA RX idle timeout, ms. */
#define TARGET_SERIAL_UART_DMA_RX_MAX_TIMEOUT (UART_BRIDGE_DEFAULT_RX_DMA_MAX_TIMEOUT_MS)

#define TARGET_SERIAL_UART_DMA_TX_BUFFER_SIZE (256) /**< TX DMA staging buffer size, bytes. */
#define TARGET_SERIAL_UART_DMA_TX_CHECK_FINISHED_PERIOD_MS \
    (UART_BRIDGE_DEFAULT_TX_DMA_CHECK_FINISHED_PERIOD_MS) /**< Polling period for TX-finished check, ms. */

#define TARGET_SERIAL_TASK_NOTIFY_WAIT_PERIOD (portMAX_DELAY) /**< FreeRTOS task notify wait period. */

/**
 * \brief Baud rate applied when the host sends an unusable \c bit_rate (some terminals send 0 on open).
 */
#define TARGET_SERIAL_DEFAULT_BAUDRATE        (115200U)
#define TARGET_SERIAL_MIN_DATA_BITS           (5U)      /**< PL011 word length lower bound. */
#define TARGET_SERIAL_MAX_DATA_BITS           (8U)      /**< PL011 word length upper bound. */
#define TARGET_SERIAL_USB_SYNC_TIMEOUT_MS     (100U)    /**< Bounded wait (ms) for synchronous CDC 1 USB I/O. */
#define TARGET_SERIAL_BREAK_INDEFINITE_MS     (0xFFFFU) /**< CDC SEND_BREAK sentinel meaning hold until cleared. */
#define TARGET_SERIAL_LINE_CODING_DEBOUNCE_MS (10U)     /**< Coalesce window (ms) for back-to-back SET_LINE_CODING. */

/**********************************************************************************************************************
 * Private Types
 **********************************************************************************************************************/

/**
 * \brief Slot indices into \c s_serial_bindings.
 *
 * \c SERIAL_BINDING_COUNT trails the named entries and doubles as the array size
 * and as \ref uart_bridge_config_t::bindings_count.
 */
typedef enum serial_binding {
    SERIAL_BINDING_MAIN = 0, /**< Main USB-serial UART binding. */
    SERIAL_BINDING_TDI_TDO,  /**< TDI/TDO UART binding. */
    SERIAL_BINDING_COUNT,    /**< Number of entries in \c s_serial_bindings. */
} serial_binding_e;

/**
 * \brief Deferred USB CDC 1 operation type executed on the TinyUSB device task.
 */
typedef enum {
    TARGET_SERIAL_USB_OP_WRITE = 0,     /**< Write and optionally flush bytes to CDC 1 IN. */
    TARGET_SERIAL_USB_OP_READ = 1,      /**< Read available bytes from CDC 1 OUT. */
    TARGET_SERIAL_USB_OP_GET_AVAIL = 2, /**< Query available space in CDC 1 IN FIFO. */
    TARGET_SERIAL_USB_OP_FLUSH_RX = 3,  /**< Drop pending CDC 1 OUT bytes and re-arm the endpoint. */
} target_serial_usb_op_e;

/**
 * \brief Normalized hardware UART parameters derived from \c cdc_line_coding_t.
 */
typedef struct {
    uint32_t baudrate;    /**< Clamped target baud rate in bps. */
    uint8_t data_bits;    /**< Clamped word length in bits (5..8). */
    uint8_t stop_bits;    /**< Normalized stop bits (1 or 2). */
    uart_parity_t parity; /**< PL011 parity selector. */
    bool stick_parity;    /**< Enable PL011 stick parity (\c SPS) for mark/space. */
} serial_uart_format_t;

/**
 * \brief Deferred CDC 1 request executed in \c usb_task context via \c usbd_defer_func.
 */
typedef struct {
    target_serial_usb_op_e op; /**< Requested operation type. */
    const uint8_t *tx_data;    /**< Source byte buffer for \ref TARGET_SERIAL_USB_OP_WRITE. */
    uint8_t *rx_data;          /**< Destination byte buffer for \ref TARGET_SERIAL_USB_OP_READ. */
    size_t len;                /**< Buffer length in bytes. */
    bool from_uart;            /**< Physical UART RX data, muted during RTT or ITM decoding. */
    bool for_rtt;              /**< Read for RTT rather than UART TX. */
    uint32_t generation;       /**< RTT generation for reads or CDC 1 session for writes. */
    bool flush;                /**< Whether to flush CDC 1 after writing. */
    bool allow_drop;           /**< Allow partial writes when CDC 1 TX FIFO is full. */
    bool count_drops;          /**< Record unaccepted bytes in \ref s_usb_dropped_bytes on partial write. */
    bool write_ok;             /**< Result of \ref TARGET_SERIAL_USB_OP_WRITE. */
    uint32_t count_result;     /**< Bytes transferred/written or FIFO space returned by the deferred op. */
} target_serial_usb_req_t;

/**********************************************************************************************************************
 * Private Data
 **********************************************************************************************************************/

/**
 * \brief Ring of DMA RX staging buffers receiving target UART bytes.
 */
static uint8_t uart_rx_buf[TARGET_SERIAL_UART_DMA_RX_NUMBER_OF_BUFFERS][TARGET_SERIAL_UART_DMA_RX_BUFFER_SIZE] = {0};
static uint8_t uart_tx_dma_buf[TARGET_SERIAL_UART_DMA_TX_BUFFER_SIZE] = {0}; /**< Single DMA TX staging buffer. */

/**
 * \brief Control-block list for the chained RX DMA.
 *
 * Alignment matches the ring-wrap window (count * sizeof(uint32_t)) used by
 * \c channel_config_set_ring inside the bridge.
 */
static uint8_t *uart_dma_rx_ctrl_block_info[TARGET_SERIAL_UART_DMA_RX_NUMBER_OF_BUFFERS]
    __attribute__((aligned(TARGET_SERIAL_UART_DMA_RX_NUMBER_OF_BUFFERS * sizeof(uint32_t)))) = {0};

static uart_bridge_ctx_t s_serial_ctx = {0}; /**< Bridge context for the target-serial UART. */

/**
 * \brief \c true when target serial is routed through TDI/TDO instead of MAIN.
 *
 * Written from the GDB task (core 1) by \ref target_serial_use_uart_on_tdi_tdo and read by
 * \c target_serial_thread on core 0; \c volatile forces a fresh load on the consumer side.
 */
static volatile bool use_uart_on_tdi_tdo = false;

/**
 * \brief \c true while the JTAG TAP holds TDI/TDO; suppresses the TDI/TDO UART binding.
 *
 * Asserted by \ref target_serial_tap_acquire_tdi_tdo from \c jtagtap_init (core 1) and
 * cleared by \ref target_serial_tap_release_tdi_tdo from \c swdptap_init.  Read by
 * \c target_serial_thread (core 0) when computing the desired UART; while set, the bridge
 * binds \c TARGET_SERIAL_UART_MAIN regardless of \ref use_uart_on_tdi_tdo so the JTAG PIO
 * has exclusive ownership of the TDI/TDO GPIOs.
 */
static volatile bool tdi_tdo_held_by_tap = false;

/**
 * \brief \c true during brief SWD-mode \c TDI pulses (e.g. \c tdi_low_reset) that must not bounce to MAIN.
 */
static volatile bool tdi_tdo_paused = false;

static TaskHandle_t usb_uart_task = NULL; /**< Handle of the target-serial worker FreeRTOS task. */

/**
 * \brief Normalized UART format most recently programmed into the UART by \ref serial_update_config.
 *
 * Hosts resend SET_LINE_CODING with unchanged or equivalently normalized values (macOS when pyserial
 * updates timeouts, or out-of-range fields clamped identically); only real hardware format changes
 * reprogram the UART.
 */
static serial_uart_format_t s_applied_format = {0};

/**
 * \brief UART that \ref s_applied_line_coding was programmed into; \c NULL after a failed or undone configure.
 */
static uart_inst_t *s_applied_uart = NULL;

/**
 * \brief Retry a failed ownership-boundary flush before the first read by the new CDC 1 consumer.
 *
 * A failure to acquire s_usb_write_mutex must still invalidate the FIFO. Only the USB task
 * clears this latch, immediately before dropping input from the old route.
 */
static _Atomic(bool) s_rx_flush_required = false;

/**
 * \brief Set when the UART sink was refused by a full CDC IN FIFO; cleared when the next IN packet leaves.
 */
static volatile bool s_usb_tx_stalled = false;

/**
 * \brief Serialises the "space check + write + flush" sequence of \ref target_serial_send_to_usb.
 *
 * The target-serial CDC has several writers on both cores (UART sink, SWO decoder, RTT up-channel,
 * BMP debug output); TinyUSB's FIFO is not atomic across a separate availability check, and a
 * partial write followed by a full retry would duplicate the prefix.
 *
 * Lock order: the bridge sinks run under the bridge mutex and take this one inside it; nothing that
 * holds this mutex calls back into the bridge.
 */
static SemaphoreHandle_t s_usb_write_mutex = NULL;

/**
 * \brief Bytes truncated because the target-serial CDC IN FIFO was full; updated under \ref s_usb_write_mutex.
 */
static volatile uint32_t s_usb_dropped_bytes = 0;

static SemaphoreHandle_t s_usb_io_done = NULL; /**< Signals completion of a deferred CDC 1 operation. */
static usb_sync_ctx_t s_usb_sync_ctx = {0};    /**< Sync-call context guarding \ref s_usb_io_req on \c usb_task. */
static volatile bool s_cdc_rx_pending = false; /**< Set on CDC 1 RX and refreshed on every read in \c usb_task. */
/** CDC 1 output generation. Only usb_task advances it on close or USB reset. */
static _Atomic(uint32_t) s_tx_session = 0U;
static uint32_t s_uart_rx_session = 0U;      /**< CDC reader owning the UART RX queue, updated by target_uart only. */
static volatile bool s_cdc_dtr_open = false; /**< Local RAM mirror of CDC 1 DTR for RAM-resident UART ISR. */
/** Duration of the latest CDC SEND_BREAK request, including the indefinite sentinel. */
static volatile uint16_t s_break_duration_ms = 0U;
static volatile bool s_break_active = false; /**< Desired UART TX break state set by CDC SEND_BREAK. */
static volatile bool s_break_timed = false;  /**< \c true while \ref s_break_timer owns the active break pulse. */
static volatile uint32_t s_break_gen = 0U;   /**< Monotonic generation guarding timed \c SEND_BREAK reschedules. */
static volatile TickType_t s_break_expiry_tick = 0U; /**< Expected FreeRTOS tick when timed break expires. */
static TimerHandle_t s_break_timer = NULL;           /**< One-shot timer ending timed CDC SEND_BREAK pulses. */
static volatile target_serial_tx_unblock_cb_t s_tx_unblock_cb = NULL; /**< Optional unblock listener for CDC 1 TX. */
/**
 * \brief Hold off new TX DMA chunks while a \c SET_LINE_CODING change is pending/debouncing.
 *
 * Read and written only by \c target_serial_thread (and its synchronous \ref serial_tx_source callback),
 * so \c TX_COMPLETE cannot keep chaining chunks at the old baud rate and starve \ref serial_update_config.
 */
static bool s_hold_tx_for_line_coding = false;

/**
 * \brief Active deferred CDC 1 request guarded by \c s_usb_write_mutex.
 */
static target_serial_usb_req_t s_usb_io_req = {0};

/**
 * Hardware bindings consumed by the bridge.  Pin numbers are filled at runtime in
 * \ref target_serial_init from \c platform_get_target_pins(); the bridge treats this
 * array as read-only afterwards.  Both bindings share the bridge's central UART
 * dispatcher; the NVIC handler is owned by the bridge and resolves the active
 * context from the per-UART dispatcher slot updated on every claim.
 */
static uart_bridge_binding_t s_serial_bindings[SERIAL_BINDING_COUNT] = {
    [SERIAL_BINDING_MAIN] =
        {
            .uart = TARGET_SERIAL_UART_MAIN,
            .pins =
                {
                    [UART_BRIDGE_BINDING_PIN_TX] = {-1, GPIO_FUNC_UART},
                    [UART_BRIDGE_BINDING_PIN_RX] = {-1, GPIO_FUNC_UART},
                },
        },
    [SERIAL_BINDING_TDI_TDO] =
        {
            .uart = TARGET_SERIAL_UART_TDI_TDO,
            .pins =
                {
                    [UART_BRIDGE_BINDING_PIN_TX] = {-1, GPIO_FUNC_UART},
                    [UART_BRIDGE_BINDING_PIN_RX] = {-1, GPIO_FUNC_UART},
                },
        },
};

/**********************************************************************************************************************
 * Private Functions Prototypes
 **********************************************************************************************************************/

/**
 * \brief Acquire \ref s_usb_write_mutex safely without deadlocking \c usb_task.
 *
 * When invoked from \c usb_task itself (e.g. \c printf() / \c _write() in Debug builds),
 * blocking on a mutex owned by another task waiting inside \ref usb_exec_sync would create
 * an AB-BA deadlock until the sync timeout fires. Use a zero-tick try-lock on \c usb_task.
 *
 * \return \c true when \ref s_usb_write_mutex was acquired; \c false otherwise.
 */
static bool target_serial_usb_mutex_take(void);

/**
 * \brief FreeRTOS one-shot timer callback that ends a timed CDC \c SEND_BREAK condition.
 *
 * \param[in] timer Timer handle (unused).
 */
static void target_serial_break_timer_cb(TimerHandle_t timer);

/**
 * \brief Apply the latest host break request on the UART task before starting its timeout.
 */
static void target_serial_apply_break(void);

/**
 * \brief Invoke the registered CDC 1 unblock listener (\ref s_tx_unblock_cb), if any.
 */
static void target_serial_notify_tx_unblock(void);

/**
 * \brief Execute a CDC 1 write directly on the USB core (caller must hold \c s_usb_write_mutex).
 *
 * \param[in]  data              Buffer to transmit.
 * \param[in]  len               Length of \a data in bytes.
 * \param[in]  flush             Whether to flush CDC 1 after writing.
 * \param[in]  allow_drop_buffer Allow partial writes when CDC 1 TX FIFO has insufficient space.
 * \param[in]  count_drops       Record discarded bytes in \ref s_usb_dropped_bytes on partial write.
 * \param[out] written_out       Optional byte count accepted (or \a len if disconnected).
 * \return \c true if accepted; \c false on back-pressure when \a allow_drop_buffer is \c false.
 */
static bool target_serial_send_to_usb_core0(
    const uint8_t *data, size_t len, bool flush, bool allow_drop_buffer, bool count_drops, uint32_t *written_out);

/**
 * \brief TinyUSB deferred callback: run a CDC 1 operation strictly inside \c usb_task.
 *
 * \param[in] param Pointer to \ref target_serial_usb_req_t.
 */
static void target_serial_usb_io_on_usb_task(void *param);

/**
 * \brief UART-bridge sink callback: forward target-UART RX bytes to the USB CDC.
 *
 * \param[in,out] ctx        Bridge context (unused).
 * \param[in]     data       Bytes received from the target UART.
 * \param[in]     len        Number of bytes in \a data.
 * \param[in]     flush      Hint to flush the USB FIFO after the call.
 * \param[in]     allow_drop Allow dropping bytes when USB stalls.
 * \return \c UART_BRIDGE_SINK_OK on accept, \c UART_BRIDGE_SINK_STALL otherwise.
 */
static uart_bridge_sink_result_e serial_sink(
    uart_bridge_ctx_t *ctx, uint8_t *data, size_t len, bool flush, bool allow_drop);

/**
 * \brief UART-bridge TX source callback: pull bytes from the USB CDC into the bridge TX buffer.
 *
 * \param[in,out] ctx Bridge context (unused).
 * \param[out]    dst Destination buffer in the bridge.
 * \param[in]     cap Capacity of \a dst in bytes.
 * \return Number of bytes consumed from the USB CDC.
 */
static size_t serial_tx_source(uart_bridge_ctx_t *ctx, uint8_t *dst, size_t cap);

/**
 * \brief "RX became active" hook used to refresh the activity LED.
 *
 * \param[in,out] ctx Bridge context (unused).
 */
static void serial_on_rx_active(uart_bridge_ctx_t *ctx);

/**
 * \brief Cooperative-release hook: invoked by the bridge when another module (e.g. SWO) wants the UART.
 *
 * \param[in,out] ctx Bridge context.
 * \return Always \c true (we relinquish the UART unconditionally).
 */
static bool serial_on_release_request(uart_bridge_ctx_t *ctx);

/**
 * \brief Bridge veto hook: refuse the TDI/TDO UART while the JTAG TAP holds those pins.
 *
 * Runs under the bridge mutex. \ref target_serial_tap_acquire_tdi_tdo raises the lockout before it
 * takes that mutex, so a claim that gets the mutex later always sees the lockout, and one that got
 * it earlier is torn down by the TAP before the pins are switched to PIO.
 *
 * \param[in,out] ctx  Bridge context (unused).
 * \param[in]     uart UART about to be bound.
 * \return \c false for \c TARGET_SERIAL_UART_TDI_TDO while the lockout is in effect; \c true otherwise.
 */
static bool serial_claim_allowed(uart_bridge_ctx_t *ctx, uart_inst_t *uart);

/**
 * \brief Normalize a host USB CDC \c cdc_line_coding_t into hardware UART settings.
 *
 * \param[in]  line_coding USB CDC line-coding descriptor from the host.
 * \param[out] format      Normalized UART format parameters.
 */
static void serial_decode_line_coding(const cdc_line_coding_t *line_coding, serial_uart_format_t *format);

/**
 * \brief Compare two normalized UART formats for hardware equality.
 *
 * \param[in] lhs First format descriptor.
 * \param[in] rhs Second format descriptor.
 * \return \c true when both descriptors program identical PL011 settings; \c false otherwise.
 */
static bool serial_uart_format_equal(const serial_uart_format_t *lhs, const serial_uart_format_t *rhs);

/**
 * \brief Shared CDC 1 write path supporting explicit control over drop-counter accounting.
 *
 * \param[in] data              Bytes to transmit.
 * \param[in] len               Length of \a data in bytes. Pass 0 to flush only.
 * \param[in] flush             Whether to flush CDC 1 after writing.
 * \param[in] allow_drop_buffer Allow partial writes when the CDC 1 IN FIFO is full.
 * \param[in] from_uart         True for input received on the physical UART.
 * \param[in] count_drops       Increment \ref s_usb_dropped_bytes for discarded bytes.
 * \param[in] session           CDC 1 generation captured before the first write attempt.
 * \return \c true if accepted or dropped as permitted; \c false on stall/timeout.
 */
static bool target_serial_send_to_usb_ex(const uint8_t *data, size_t len, bool flush, bool allow_drop_buffer,
    bool from_uart, bool count_drops, uint32_t session);

/**
 * \brief Apply a new CDC line coding to the bound UART, switching binding (MAIN <-> TDI/TDO) if needed.
 *
 * \param[in] line_coding USB CDC line-coding descriptor from the host.
 */
static void serial_update_config(cdc_line_coding_t *line_coding);

/**
 * \brief Route host bytes queued in the target-serial CDC to their current sink.
 *
 * Both callers in \c target_serial_thread must pick the same sink, otherwise enabling the
 * target-RTT proxy while a UART transfer is still draining would let the UART path steal CDC
 * bytes that belong to the RTT down-channel.
 *
 * \param[in] rtt_active Snapshot of \c rtt_if_is_enabled() from the enclosing \c target_serial_thread pass.
 */
static void serial_process_usb_rx(bool rtt_active);

/**
 * \brief Target-serial FreeRTOS task body: drives the UART bridge and reacts to line-state changes.
 *
 * \param[in] params Unused FreeRTOS parameter.
 */
static void target_serial_thread(void *params);

/**
 * \brief UART-bridge configuration for the target-serial CDC channel.
 *
 * Wires the shared DMA-driven RX/TX buffers, drop thresholds, baud-rate-based DMA threshold,
 * USB-CDC notification bits, and binding table to the bridge core. The bridge treats this
 * struct as immutable; per-claim state lives in the bridge's own context.
 */
static const uart_bridge_config_t s_serial_cfg = {
    .rx_buffers_base = (uint8_t *)uart_rx_buf,
    .rx_buffer_size = TARGET_SERIAL_UART_DMA_RX_BUFFER_SIZE,
    .rx_buffer_count = TARGET_SERIAL_UART_DMA_RX_NUMBER_OF_BUFFERS,
    .rx_ctrl_block_info = uart_dma_rx_ctrl_block_info,
    .rx_drop_threshold = TARGET_SERIAL_UART_DMA_RX_DROP_BUFFER_THRESHOLD,
    .rx_int_fifo_level = TARGET_SERIAL_UART_RX_INT_FIFO_LEVEL,
    .rx_dma_baudrate_threshold = TARGET_SERIAL_UART_DMA_RX_BAUDRATE_THRESHOLD,
    .rx_dma_min_timeout_ms = TARGET_SERIAL_UART_DMA_RX_MIN_TIMEOUT,
    .rx_dma_max_timeout_ms = TARGET_SERIAL_UART_DMA_RX_MAX_TIMEOUT,
    .tx_buffer = uart_tx_dma_buf,
    .tx_buffer_size = sizeof(uart_tx_dma_buf),
    .tx_dma_check_finished_period_ms = TARGET_SERIAL_UART_DMA_TX_CHECK_FINISHED_PERIOD_MS,
    .notif_rx_available = USB_CDC_NOTIF_SERIAL_RX_AVAILABLE,
    .notif_rx_timeout = USB_CDC_NOTIF_SERIAL_RX_TIMEOUT,
    .notif_tx_complete = USB_CDC_NOTIF_SERIAL_TX_COMPLETE,
    .rx_sink = serial_sink,
    .tx_source = serial_tx_source,
    .on_rx_active = serial_on_rx_active,
    .on_release_request = serial_on_release_request,
    .claim_allowed = serial_claim_allowed,
    .bindings = s_serial_bindings,
    .bindings_count = SERIAL_BINDING_COUNT,
    .timer_name = "SERIAL_UART_RX",
    .user_ctx = NULL,
};

/**********************************************************************************************************************
 * Private Functions
 **********************************************************************************************************************/

static bool target_serial_usb_mutex_take(void)
{
    const TickType_t wait_ticks = usb_is_usb_task() ? 0U : portMAX_DELAY;
    return (xSemaphoreTake(s_usb_write_mutex, wait_ticks) == pdTRUE);
}

static void target_serial_break_timer_cb(TimerHandle_t timer)
{
    const uint32_t timer_gen = (uint32_t)(uintptr_t)pvTimerGetTimerID(timer);

    bool notify_break = false;
    portENTER_CRITICAL();
    /* Guard against an expired previous timer firing just after a new timed SEND_BREAK rescheduled it. */
    if ((s_break_timed) && (timer_gen == s_break_gen) &&
        ((TickType_t)(xTaskGetTickCount() - s_break_expiry_tick) < (portMAX_DELAY / 2U))) {
        s_break_timed = false;
        s_break_active = false;
        notify_break = true;
    }
    portEXIT_CRITICAL();

    if ((notify_break) && (usb_uart_task != NULL)) {
        xTaskNotify(usb_uart_task, USB_CDC_NOTIF_SERIAL_BREAK, eSetBits);
    }
}

static void target_serial_apply_break(void)
{
    portENTER_CRITICAL();
    const uint32_t gen = s_break_gen;
    const bool active = s_break_active;
    const uint16_t duration_ms = s_break_duration_ms;
    portEXIT_CRITICAL();

    const uint32_t baud = uart_bridge_set_break(&s_serial_ctx, active);
    if ((!active) || (baud == 0U) || (duration_ms == TARGET_SERIAL_BREAK_INDEFINITE_MS)) {
        return;
    }

    /* PL011 requires at least two frames. Use a lower bound for the rounded baud rate
     * and allow for a first tick that can arrive immediately after the BRK write. */
    const uint32_t parity_bits = (s_applied_format.parity == UART_PARITY_NONE) ? 0U : 1U;
    const uint32_t frame_bits = 1U + s_applied_format.data_bits + parity_bits + s_applied_format.stop_bits;
    const uint32_t baud_floor = (baud > 1U) ? (baud - 1U) : 1U;
    const uint32_t min_ms = ((2000U * frame_bits) + baud_floor - 1U) / baud_floor;
    const TickType_t period_ticks = PLATFORM_MS_TO_TICKS(MAX(duration_ms, min_ms)) + 1U;

    portENTER_CRITICAL();
    if ((!s_break_active) || (s_break_timed) || (gen != s_break_gen)) {
        /* Cancelled, already timed before UART reconfiguration, or superseded. */
        portEXIT_CRITICAL();
        return;
    }
    s_break_timed = true;
    s_break_expiry_tick = xTaskGetTickCount() + period_ticks;
    portEXIT_CRITICAL();

    vTimerSetTimerID(s_break_timer, (void *)(uintptr_t)gen);
    if (xTimerChangePeriod(s_break_timer, period_ticks, 0) != pdPASS) {
        portENTER_CRITICAL();
        const bool cancel = (s_break_gen == gen);
        if (cancel) {
            s_break_active = false;
            s_break_timed = false;
        }
        portEXIT_CRITICAL();
        if (cancel) {
            (void)uart_bridge_set_break(&s_serial_ctx, false);
        }
    }
}

static void target_serial_notify_tx_unblock(void)
{
    const target_serial_tx_unblock_cb_t cb = s_tx_unblock_cb;
    if (cb != NULL) {
        cb();
    }
}

static bool target_serial_send_to_usb_core0(const uint8_t *data, const size_t len, bool flush,
    const bool allow_drop_buffer, const bool count_drops, uint32_t *const written_out)
{
    if ((usb_get_config() != USB_CONFIG_STATE_CONFIGURED) || (target_serial_get_dtr() == USB_CDC_DTR_DEASSERTED)) {
        if (written_out != NULL) {
            *written_out = (uint32_t)len;
        }
        return true;
    }

    /* A non-dropping write requires the entire buffer to fit inside CDC TX FIFO at once. */
    assert((allow_drop_buffer) || (len <= (size_t)CFG_TUD_CDC_TX_BUFSIZE));

    bool result = false;
    uint32_t written = 0U;
    uint32_t write_available = tud_cdc_n_write_available(USB_CDC_TARGET_SERIAL);

    if (write_available < len) {
        /* Flush any short unflushed packet so TinyUSB kicks an IN transfer and tx_complete_cb wakes us. */
        (void)tud_cdc_n_write_flush(USB_CDC_TARGET_SERIAL);
        write_available = tud_cdc_n_write_available(USB_CDC_TARGET_SERIAL);
    }

    if (write_available < len) {
        if (allow_drop_buffer) {
            if (write_available > 0U) {
                written = tud_cdc_n_write(USB_CDC_TARGET_SERIAL, data, write_available);
            }
            if (count_drops) {
                s_usb_dropped_bytes += (uint32_t)(len - written);
            }
            result = true;
        }
    } else if (len > 0U) {
        written = tud_cdc_n_write(USB_CDC_TARGET_SERIAL, data, len);
        result = (written == len);
    } else {
        result = true;
        flush = true;
    }

    if ((result) && (flush)) {
        (void)tud_cdc_n_write_flush(USB_CDC_TARGET_SERIAL);
    }

    if (written_out != NULL) {
        *written_out = written;
    }

    return result;
}

static void target_serial_usb_io_on_usb_task(void *param)
{
    target_serial_usb_req_t *const req = (target_serial_usb_req_t *)param;
    if (req != NULL) {
        switch (req->op) {
        case TARGET_SERIAL_USB_OP_WRITE: {
            /* Check at the final write, including UART bytes deferred before the route changed. */
            bool muted = false;
#if defined(ENABLE_RTT)
            muted = rtt_if_is_enabled();
#endif
#if defined(PLATFORM_HAS_TRACESWO)
            muted = (muted) || (traceswo_uses_cdc());
#endif
            if (((req->from_uart) && (muted)) || (req->generation != s_tx_session)) {
                req->write_ok = true;
                req->count_result = (uint32_t)req->len;
                break;
            }
            uint32_t written = 0U;
            req->write_ok = target_serial_send_to_usb_core0(
                req->tx_data, req->len, req->flush, req->allow_drop, req->count_drops, &written);
            req->count_result = written;
            break;
        }

        case TARGET_SERIAL_USB_OP_READ:
            /* A deferred read may follow BUS_RESET in the same TinyUSB event batch. */
            if (!usb_is_mounted()) {
                s_cdc_rx_pending = false;
                break;
            }
#if defined(ENABLE_RTT)
            /* A deferred read can outlive a route change or a full disable/enable cycle. */
            if (req->for_rtt ? !rtt_if_accepts_read(req->generation) : rtt_if_is_enabled()) {
                if (tud_cdc_n_available(USB_CDC_TARGET_SERIAL) > 0U) {
                    target_serial_request_usb_rx_poll();
                }
                break;
            }
#endif
            if (s_rx_flush_required) {
                s_rx_flush_required = false;
                tud_cdc_n_read_flush(USB_CDC_TARGET_SERIAL);
                s_cdc_rx_pending = false;
                break;
            }
            if (!req->for_rtt) {
                /* SET_LINE_CODING may have overtaken this deferred read. The serial task is waiting
                 * for us, so its applied format is stable and the coding notification is still pending. */
                cdc_line_coding_t coding = {0};
                serial_uart_format_t desired = {0};
                (void)usb_cdc_get_line_coding(USB_CDC_TARGET_SERIAL, &coding);
                serial_decode_line_coding(&coding, &desired);
                if (!serial_uart_format_equal(&s_applied_format, &desired)) {
                    s_cdc_rx_pending = (tud_cdc_n_available(USB_CDC_TARGET_SERIAL) > 0U);
                    break;
                }
            }
            req->count_result = tud_cdc_n_read(USB_CDC_TARGET_SERIAL, req->rx_data, (uint32_t)req->len);
            s_cdc_rx_pending = (tud_cdc_n_available(USB_CDC_TARGET_SERIAL) > 0U);
            break;

        case TARGET_SERIAL_USB_OP_FLUSH_RX:
            /* A reset may already have cleared the old FIFO before this callback ran. */
            if (s_rx_flush_required) {
                s_rx_flush_required = false;
                tud_cdc_n_read_flush(USB_CDC_TARGET_SERIAL);
                s_cdc_rx_pending = false;
            }
            break;

        case TARGET_SERIAL_USB_OP_GET_AVAIL:
            req->count_result = tud_cdc_n_write_available(USB_CDC_TARGET_SERIAL);
            break;

        default:
            break;
        }
    }
}

static uart_bridge_sink_result_e serial_sink(
    uart_bridge_ctx_t *ctx, uint8_t *data, size_t len, bool flush, bool allow_drop)
{
    (void)ctx;

    /* A close/reopen between attempts must not move this block into a new terminal session. */
    const uint32_t session = s_uart_rx_session;
    if (session != s_tx_session) {
        return UART_BRIDGE_SINK_OK;
    }
    if (target_serial_send_to_usb_ex(data, len, flush, allow_drop, true, true, session)) {
        s_usb_tx_stalled = false;
        return UART_BRIDGE_SINK_OK;
    }

    /* Arm the stall flag first, then retry once: if usb_task drained the last packet before
     * s_usb_tx_stalled became visible, the retry succeeds instead of sleeping on an empty FIFO. */
    s_usb_tx_stalled = true;
    __dmb();
    if (target_serial_send_to_usb_ex(data, len, flush, allow_drop, true, true, session)) {
        s_usb_tx_stalled = false;
        return UART_BRIDGE_SINK_OK;
    }

    return UART_BRIDGE_SINK_STALL;
}

static size_t serial_tx_source(uart_bridge_ctx_t *ctx, uint8_t *dst, size_t cap)
{
    (void)ctx;
#if defined(ENABLE_RTT)
    /* With the RTT proxy on, host bytes belong to the RTT down-channel; TX_COMPLETE reaches this
     * source directly, so leave them in the CDC FIFO for serial_process_usb_rx. */
    if (rtt_if_is_enabled()) {
        return 0;
    }
#endif
    /* While a SET_LINE_CODING change is pending/debouncing, return 0 so uart_bridge_tx_dma_send()
     * marks tx_dma_finished = true and lets the shift register drain before switching baud rate. */
    if (s_hold_tx_for_line_coding) {
        s_cdc_rx_pending = true;
        return 0;
    }
    return target_serial_read(dst, cap, false, 0U);
}

static void __not_in_flash_func(serial_on_rx_active)(uart_bridge_ctx_t *ctx)
{
    (void)ctx;

    /* Called from UART ISR: avoid TinyUSB/flash APIs and update SER LED only while CDC 1 is open. */
    if (s_cdc_dtr_open) {
        platform_set_serial_activity(PLATFORM_SERIAL_SOURCE_TARGET_UART, true);
    }
}

static bool serial_on_release_request(uart_bridge_ctx_t *ctx)
{
    (void)ctx;

    /* The bridge has already detached the UART under its mutex; just kick the serial task
     * so its polling path re-attempts the claim once the requesting owner finishes. */
    if (usb_uart_task != NULL) {
        xTaskNotify(usb_uart_task, USB_CDC_NOTIF_DUMMY, eSetBits);
    }
    return true;
}

static bool serial_claim_allowed(uart_bridge_ctx_t *ctx, uart_inst_t *uart)
{
    (void)ctx;
    return ((uart != TARGET_SERIAL_UART_TDI_TDO) || ((!tdi_tdo_held_by_tap) && (!tdi_tdo_paused)));
}

static void serial_decode_line_coding(const cdc_line_coding_t *const line_coding, serial_uart_format_t *const format)
{
    uint8_t stop_bits = 2U;
    switch (line_coding->stop_bits) {
    case CDC_LINE_CODING_STOP_BITS_1:
        stop_bits = 1U;
        break;
    case CDC_LINE_CODING_STOP_BITS_1_5:
    case CDC_LINE_CODING_STOP_BITS_2:
    default:
        break;
    }

    uart_parity_t parity = UART_PARITY_NONE;
    bool stick_parity = false;
    switch (line_coding->parity) {
    case CDC_LINE_CODING_PARITY_ODD:
        parity = UART_PARITY_ODD;
        break;
    case CDC_LINE_CODING_PARITY_EVEN:
        parity = UART_PARITY_EVEN;
        break;
    case CDC_LINE_CODING_PARITY_MARK:
        parity = UART_PARITY_ODD;
        stick_parity = true;
        break;
    case CDC_LINE_CODING_PARITY_SPACE:
        parity = UART_PARITY_EVEN;
        stick_parity = true;
        break;
    case CDC_LINE_CODING_PARITY_NONE:
    default:
        break;
    }

    /* The SDK parameter checks are compiled out: bit_rate == 0 would divide by zero in
     * uart_set_baudrate and a word length below 5 would underflow LCR_H.WLEN. */
    uint32_t baudrate = line_coding->bit_rate;
    if (baudrate == 0U) {
        baudrate = TARGET_SERIAL_DEFAULT_BAUDRATE;
    }

    uint8_t data_bits = TARGET_SERIAL_MAX_DATA_BITS;
    if ((line_coding->data_bits >= TARGET_SERIAL_MIN_DATA_BITS) &&
        (line_coding->data_bits <= TARGET_SERIAL_MAX_DATA_BITS)) {
        data_bits = line_coding->data_bits;
    }

    format->baudrate = baudrate;
    format->data_bits = data_bits;
    format->stop_bits = stop_bits;
    format->parity = parity;
    format->stick_parity = stick_parity;
}

static bool serial_uart_format_equal(const serial_uart_format_t *const lhs, const serial_uart_format_t *const rhs)
{
    return ((lhs->baudrate == rhs->baudrate) && (lhs->data_bits == rhs->data_bits) &&
        (lhs->stop_bits == rhs->stop_bits) && (lhs->parity == rhs->parity) && (lhs->stick_parity == rhs->stick_parity));
}

static void serial_update_config(cdc_line_coding_t *line_coding)
{
    serial_uart_format_t desired_format = {0};
    serial_decode_line_coding(line_coding, &desired_format);

    uart_inst_t *const desired_uart =
        ((use_uart_on_tdi_tdo) && (!tdi_tdo_held_by_tap)) ? TARGET_SERIAL_UART_TDI_TDO : TARGET_SERIAL_UART_MAIN;

    /* Same UART, same normalized format: nothing to do. A teardown by the TAP or SWO clears
     * s_serial_ctx.uart, so the comparison fails and the UART is programmed again. */
    if ((s_serial_ctx.uart == desired_uart) && (s_applied_uart == desired_uart) &&
        (serial_uart_format_equal(&s_applied_format, &desired_format))) {
        return;
    }

    /* NO_FORCE: never evict the SWO owner; if it currently holds the contested UART we retry from
     * the polling section of target_serial_thread. A TAP lockout raised after the desired_uart
     * read is caught by serial_claim_allowed under the bridge mutex. */
    if (!uart_bridge_try_claim(&s_serial_ctx, desired_uart, UART_BRIDGE_CLAIM_NO_FORCE)) {
        return;
    }

    /* A false return means the claim was undone meanwhile; the polling section rebinds. */
    s_usb_tx_stalled = false;
    if (uart_bridge_configure_uart(&s_serial_ctx, desired_format.baudrate, desired_format.data_bits,
            desired_format.stop_bits, desired_format.parity, desired_format.stick_parity)) {
        s_applied_uart = desired_uart;
        s_applied_format = desired_format;
        if (s_break_active) {
            /* uart_init() resets PL011 and clears LCR_H.BRK; restore an active host break. */
            target_serial_apply_break();
        }
    } else {
        s_applied_uart = NULL;
    }
}

static void serial_process_usb_rx(const bool rtt_active)
{
#if defined(ENABLE_RTT)
    if (rtt_active) {
        rtt_serial_receive_callback();
        return;
    }
#else
    (void)rtt_active;
#endif

    uart_bridge_tx_dma_send(&s_serial_ctx);
}

static void target_serial_thread(void *params)
{
    (void)params;

    usb_wait_ready();

    uint32_t notification_value = 0;
    uint32_t wait_time = TARGET_SERIAL_TASK_NOTIFY_WAIT_PERIOD;
    bool line_coding_debouncing = false;
    serial_uart_format_t debounce_format = {0};
    uint32_t line_coding_debounce_start_ms = 0U;

    while (1) {
        bool usb_rx_notified = false;

        /* A cancelled USB dispatch leaves no IN transfer to wake the stalled sink. */
        const TickType_t wait_ticks =
            s_usb_tx_stalled ? MIN(wait_time, PLATFORM_MS_TO_TICKS(TARGET_SERIAL_USB_SYNC_TIMEOUT_MS)) : wait_time;
        if (xTaskNotifyWait(0, UINT32_MAX, &notification_value, wait_ticks) != pdPASS) {
            notification_value = s_usb_tx_stalled ? USB_CDC_NOTIF_SERIAL_RX_AVAILABLE : 0U;
        }
        /* DTR may drop and rise before this task runs. Retire queued bytes with the old session token. */
        const uint32_t session = s_tx_session;
        if (session != s_uart_rx_session) {
            uart_bridge_rx_discard_backlog(&s_serial_ctx);
            s_uart_rx_session = session;
        }
        if (notification_value != 0U) {
            if (notification_value & USB_CDC_NOTIF_SERIAL_RX_AVAILABLE) {
                if (s_serial_ctx.rx_use_dma == false) {
                    uart_bridge_rx_int_process(&s_serial_ctx);
                } else {
                    uart_bridge_rx_dma_process_buffers(&s_serial_ctx);
                }
            }

            if (notification_value & USB_CDC_NOTIF_SERIAL_RX_TIMEOUT) {
                /* INT mode: a burst shorter than the FIFO trigger raises only the timeout IRQ,
                 * so rx_ongoing is not set yet and the finish must run unconditionally (it also
                 * re-arms the timeout IRQ the ISR masked). DMA mode sets rx_ongoing in the ISR. */
                if (s_serial_ctx.rx_use_dma == false) {
                    uart_bridge_rx_int_finish(&s_serial_ctx);
                } else if (s_serial_ctx.rx_ongoing != false) {
                    uart_bridge_rx_dma_finish_receiving(&s_serial_ctx);
                }
            }

            if (notification_value & USB_CDC_NOTIF_SERIAL_TX_COMPLETE) {
                /* Check whether a normalized line-coding change is already debouncing or just arrived
                 * in this wake-up before chaining another TX DMA chunk at the old baud rate. */
                cdc_line_coding_t pending_coding = {0};
                bool coding_differs = false;
                if (usb_cdc_get_line_coding(USB_CDC_TARGET_SERIAL, &pending_coding)) {
                    serial_uart_format_t pending_format = {0};
                    serial_decode_line_coding(&pending_coding, &pending_format);
                    coding_differs = !serial_uart_format_equal(&s_applied_format, &pending_format);
                }
                s_hold_tx_for_line_coding = ((line_coding_debouncing) || (coding_differs));
                uart_bridge_tx_dma_send(&s_serial_ctx);
            }

            if (notification_value & USB_CDC_NOTIF_SERIAL_BREAK) {
                target_serial_apply_break();
            }

            usb_rx_notified = ((notification_value & USB_CDC_NOTIF_USB_RX_AVAILABLE) != 0U);
        }

        if (s_serial_ctx.tx_dma_finished) {
            if (uart_bridge_tx_dma_check_finished(&s_serial_ctx)) {
                wait_time = TARGET_SERIAL_TASK_NOTIFY_WAIT_PERIOD;
            } else {
                wait_time = PLATFORM_MS_TO_TICKS(TARGET_SERIAL_UART_DMA_TX_CHECK_FINISHED_PERIOD_MS);
            }
        } else {
            /* A reconfigure can clear tx_dma_finished while the drain poll is armed. */
            wait_time = TARGET_SERIAL_TASK_NOTIFY_WAIT_PERIOD;
        }

        /* Apply line coding immediately when unbound or switching UART bindings. When the same UART is
         * already configured and normalized format changed, coalesce back-to-back SET_LINE_CODING pairs (e.g.
         * macOS tcsetattr(B38400) + ioctl(IOSSIOSPEED) on pyserial timeout updates) so transient pairs
         * do not reset the UART and drop bytes in flight. */
        cdc_line_coding_t line_coding = {0};
        if ((platform_board_is_identified()) && (usb_cdc_get_line_coding(USB_CDC_TARGET_SERIAL, &line_coding))) {
            uart_inst_t *const desired_uart = ((use_uart_on_tdi_tdo) && (!tdi_tdo_held_by_tap)) ?
                TARGET_SERIAL_UART_TDI_TDO :
                TARGET_SERIAL_UART_MAIN;
            if ((desired_uart == TARGET_SERIAL_UART_TDI_TDO) && (tdi_tdo_paused)) {
                /* Wait for target_serial_resume_tdi_tdo() instead of transiently rebinding MAIN. */
            } else {
                serial_uart_format_t desired_format = {0};
                serial_decode_line_coding(&line_coding, &desired_format);
                const bool coding_matches = serial_uart_format_equal(&s_applied_format, &desired_format);

                if ((s_serial_ctx.uart != desired_uart) || (s_applied_uart != desired_uart)) {
                    line_coding_debouncing = false;
                    s_hold_tx_for_line_coding = false;
                    serial_update_config(&line_coding);
                } else if (coding_matches) {
                    line_coding_debouncing = false;
                    s_hold_tx_for_line_coding = false;
                } else {
                    const uint32_t now_ms = platform_time_ms();
                    /* An identical repeat must not postpone the switch indefinitely. */
                    if ((!line_coding_debouncing) || (!serial_uart_format_equal(&debounce_format, &desired_format))) {
                        line_coding_debouncing = true;
                        debounce_format = desired_format;
                        line_coding_debounce_start_ms = now_ms;
                    }
                    const uint32_t elapsed_ms = (now_ms - line_coding_debounce_start_ms);
                    if ((elapsed_ms >= TARGET_SERIAL_LINE_CODING_DEBOUNCE_MS) && (s_serial_ctx.tx_ongoing == false)) {
                        line_coding_debouncing = false;
                        s_hold_tx_for_line_coding = false;
                        serial_update_config(&line_coding);
                    } else {
                        s_hold_tx_for_line_coding = true;
                        if (elapsed_ms < TARGET_SERIAL_LINE_CODING_DEBOUNCE_MS) {
                            const TickType_t rem_ticks =
                                PLATFORM_MS_TO_TICKS(TARGET_SERIAL_LINE_CODING_DEBOUNCE_MS - elapsed_ms);
                            if (rem_ticks < wait_time) {
                                wait_time = rem_ticks;
                            }
                        }
                    }
                }
            }
        }

#if defined(ENABLE_RTT)
        const bool rtt_active = rtt_if_is_enabled();
        const bool tx_dma_ready = ((s_serial_ctx.tx_ongoing == false) || (s_serial_ctx.tx_dma_finished));
        const bool can_drain_usb_rx =
            (rtt_active) ? rtt_if_can_accept_rx() : ((tx_dma_ready) && (!line_coding_debouncing));
#else
        const bool rtt_active = false;
        const bool tx_dma_ready = ((s_serial_ctx.tx_ongoing == false) || (s_serial_ctx.tx_dma_finished));
        const bool can_drain_usb_rx = ((tx_dma_ready) && (!line_coding_debouncing));
#endif

        /* Drain USB RX only after line coding has converged above so newly arrived bytes cannot leave
         * under an intermediate baud rate before a concurrent SET_LINE_CODING is applied. */
        if ((can_drain_usb_rx) && ((s_cdc_rx_pending) || (usb_rx_notified))) {
            serial_process_usb_rx(rtt_active);
        }

        target_serial_update_led();
    }
}

/**********************************************************************************************************************
 * Public Functions
 **********************************************************************************************************************/

void target_serial_usb_rx_cb(void)
{
    s_cdc_rx_pending = true;
}

void target_serial_usb_tx_complete_cb(void)
{
    if (s_usb_tx_stalled) {
        s_usb_tx_stalled = false;
        if (usb_uart_task != NULL) {
            xTaskNotify(usb_uart_task, USB_CDC_NOTIF_SERIAL_RX_AVAILABLE, eSetBits);
        }
    }
    target_serial_notify_tx_unblock();
}

void target_serial_usb_line_state_cb(const bool dtr)
{
    s_cdc_dtr_open = dtr;
    if (dtr == false) {
        s_tx_session = s_tx_session + 1U;
        uint32_t notify_bits = 0U;
        if (s_usb_tx_stalled) {
            s_usb_tx_stalled = false;
            notify_bits |= USB_CDC_NOTIF_SERIAL_RX_AVAILABLE;
        }
        portENTER_CRITICAL();
        if (s_break_active) {
            s_break_active = false;
            s_break_timed = false;
            notify_bits |= USB_CDC_NOTIF_SERIAL_BREAK;
        }
        portEXIT_CRITICAL();
        if ((notify_bits & USB_CDC_NOTIF_SERIAL_BREAK) != 0U) {
            if (s_break_timer != NULL) {
                (void)xTimerStop(s_break_timer, 0);
            }
        }
        if ((notify_bits != 0U) && (usb_uart_task != NULL)) {
            xTaskNotify(usb_uart_task, notify_bits, eSetBits);
        }
        (void)tud_cdc_n_write_clear(USB_CDC_TARGET_SERIAL);
        target_serial_notify_tx_unblock();
    }
}

void target_serial_usb_umount_cb(void)
{
    s_cdc_dtr_open = false;
    s_tx_session = s_tx_session + 1U;
    s_cdc_rx_pending = false;
    uint32_t notify_bits = 0U;
    if (s_usb_tx_stalled) {
        s_usb_tx_stalled = false;
        notify_bits |= USB_CDC_NOTIF_SERIAL_RX_AVAILABLE;
    }
    portENTER_CRITICAL();
    if (s_break_active) {
        s_break_active = false;
        s_break_timed = false;
        notify_bits |= USB_CDC_NOTIF_SERIAL_BREAK;
    }
    portEXIT_CRITICAL();
    if ((notify_bits & USB_CDC_NOTIF_SERIAL_BREAK) != 0U) {
        if (s_break_timer != NULL) {
            (void)xTimerStop(s_break_timer, 0);
        }
    }
    if ((notify_bits != 0U) && (usb_uart_task != NULL)) {
        xTaskNotify(usb_uart_task, notify_bits, eSetBits);
    }
    /* This flush also satisfies a cancelled route change in the previous USB session. */
    s_rx_flush_required = false;
    tud_cdc_n_read_flush(USB_CDC_TARGET_SERIAL);
    (void)tud_cdc_n_write_clear(USB_CDC_TARGET_SERIAL);
    target_serial_notify_tx_unblock();
#if defined(ENABLE_RTT)
    rtt_if_reset_buffers();
#endif
}

void target_serial_usb_send_break_cb(const uint16_t duration_ms)
{
    portENTER_CRITICAL();
    s_break_gen++;
    s_break_duration_ms = duration_ms;
    s_break_active = (duration_ms != 0U);
    s_break_timed = false;
    portEXIT_CRITICAL();

    if (s_break_timer != NULL) {
        (void)xTimerStop(s_break_timer, 0);
    }
    if (usb_uart_task != NULL) {
        xTaskNotify(usb_uart_task, USB_CDC_NOTIF_SERIAL_BREAK, eSetBits);
    }
}

bool target_serial_get_dtr(void)
{
    return usb_cdc_get_dtr(USB_CDC_TARGET_SERIAL);
}

void target_serial_update_led(void)
{
    if (target_serial_get_dtr() == USB_CDC_DTR_DEASSERTED) {
        platform_set_serial_activity(PLATFORM_SERIAL_SOURCE_TARGET_UART, false);
    } else {
        platform_set_serial_activity(
            PLATFORM_SERIAL_SOURCE_TARGET_UART, ((s_serial_ctx.rx_ongoing) || (s_serial_ctx.tx_ongoing)));
    }
}

uint32_t target_serial_get_available(void)
{
    uint32_t avail = 0U;

    if ((s_usb_write_mutex == NULL) || (s_usb_io_done == NULL) || (xPortIsInsideInterrupt() != pdFALSE)) {
        return 0U;
    }

    if (!target_serial_usb_mutex_take()) {
        return 0U;
    }
    s_usb_io_req.op = TARGET_SERIAL_USB_OP_GET_AVAIL;
    s_usb_io_req.count_result = 0U;
    __dmb();

    if (usb_exec_sync(
            &s_usb_sync_ctx, target_serial_usb_io_on_usb_task, &s_usb_io_req, TARGET_SERIAL_USB_SYNC_TIMEOUT_MS)) {
        avail = s_usb_io_req.count_result;
    }
    xSemaphoreGive(s_usb_write_mutex);

    return avail;
}

uint32_t target_serial_read(uint8_t *data, const uint32_t buffer_size, const bool for_rtt, const uint32_t generation)
{
    uint32_t read_bytes = 0U;

    if ((data == NULL) || (buffer_size == 0U) || (s_usb_write_mutex == NULL) || (s_usb_io_done == NULL) ||
        (xPortIsInsideInterrupt() != pdFALSE)) {
        return 0U;
    }

    if (!target_serial_usb_mutex_take()) {
        return 0U;
    }
    s_usb_io_req.op = TARGET_SERIAL_USB_OP_READ;
    s_usb_io_req.for_rtt = for_rtt;
    s_usb_io_req.generation = generation;
    s_usb_io_req.tx_data = NULL;
    s_usb_io_req.rx_data = data;
    s_usb_io_req.len = buffer_size;
    s_usb_io_req.count_result = 0U;
    __dmb();

    if (usb_exec_sync(
            &s_usb_sync_ctx, target_serial_usb_io_on_usb_task, &s_usb_io_req, TARGET_SERIAL_USB_SYNC_TIMEOUT_MS)) {
        read_bytes = s_usb_io_req.count_result;
    } else {
        /* A full OUT FIFO cannot generate another RX interrupt after a cancelled deferred read. */
        target_serial_request_usb_rx_poll();
    }
    xSemaphoreGive(s_usb_write_mutex);

    return read_bytes;
}

static bool target_serial_send_to_usb_ex(const uint8_t *const data, const size_t len, const bool flush,
    const bool allow_drop_buffer, const bool from_uart, const bool count_drops, const uint32_t session)
{
    bool result = false;

    if ((usb_get_config() != USB_CONFIG_STATE_CONFIGURED) || (target_serial_get_dtr() == USB_CDC_DTR_DEASSERTED)) {
        return true;
    }

    if ((s_usb_write_mutex == NULL) || (s_usb_io_done == NULL) || (xPortIsInsideInterrupt() != pdFALSE)) {
        return false;
    }

    /* Task context only. The mutex and deferred usb_task execution serialize all CDC 1 FIFO
     * and endpoint access against usb_task preemption as well as cross-core writers. */
    if (!target_serial_usb_mutex_take()) {
        return false;
    }
    s_usb_io_req.op = TARGET_SERIAL_USB_OP_WRITE;
    s_usb_io_req.generation = session;
    s_usb_io_req.tx_data = data;
    s_usb_io_req.rx_data = NULL;
    s_usb_io_req.len = len;
    s_usb_io_req.flush = flush;
    s_usb_io_req.allow_drop = allow_drop_buffer;
    s_usb_io_req.from_uart = from_uart;
    s_usb_io_req.count_drops = count_drops;
    s_usb_io_req.write_ok = false;
    s_usb_io_req.count_result = 0U;
    __dmb();

    if (usb_exec_sync(
            &s_usb_sync_ctx, target_serial_usb_io_on_usb_task, &s_usb_io_req, TARGET_SERIAL_USB_SYNC_TIMEOUT_MS)) {
        result = s_usb_io_req.write_ok;
    }
    xSemaphoreGive(s_usb_write_mutex);

    return result;
}

bool target_serial_send_to_usb(const uint8_t *data, const size_t len, bool flush, const bool allow_drop_buffer)
{
    return target_serial_send_to_usb_ex(data, len, flush, allow_drop_buffer, false, true, s_tx_session);
}

uint32_t target_serial_get_tx_session(void)
{
    return s_tx_session;
}

uint32_t target_serial_write_to_usb(
    const uint8_t *data, const size_t len, bool flush, const bool allow_partial, const uint32_t session)
{
    uint32_t written = 0U;

    if ((usb_get_config() != USB_CONFIG_STATE_CONFIGURED) || (target_serial_get_dtr() == USB_CDC_DTR_DEASSERTED)) {
        return (uint32_t)len;
    }

    if ((s_usb_write_mutex == NULL) || (s_usb_io_done == NULL) || (xPortIsInsideInterrupt() != pdFALSE)) {
        return 0U;
    }

    if (!target_serial_usb_mutex_take()) {
        return 0U;
    }
    s_usb_io_req.op = TARGET_SERIAL_USB_OP_WRITE;
    s_usb_io_req.generation = session;
    s_usb_io_req.tx_data = data;
    s_usb_io_req.rx_data = NULL;
    s_usb_io_req.len = len;
    s_usb_io_req.flush = flush;
    s_usb_io_req.allow_drop = allow_partial;
    s_usb_io_req.from_uart = false;
    s_usb_io_req.count_drops = false;
    s_usb_io_req.write_ok = false;
    s_usb_io_req.count_result = 0U;
    __dmb();

    if (usb_exec_sync(
            &s_usb_sync_ctx, target_serial_usb_io_on_usb_task, &s_usb_io_req, TARGET_SERIAL_USB_SYNC_TIMEOUT_MS)) {
        written = s_usb_io_req.count_result;
    }
    xSemaphoreGive(s_usb_write_mutex);

    return written;
}

void target_serial_use_uart_on_tdi_tdo(const bool new_state)
{
    use_uart_on_tdi_tdo = new_state;
    if (usb_uart_task != NULL) {
        xTaskNotify(usb_uart_task, USB_CDC_NOTIF_DUMMY, eSetBits);
    }
}

bool target_serial_uart_on_tdi_tdo_is_used(void)
{
    return use_uart_on_tdi_tdo;
}

bool target_serial_uart_route_is_ready(const bool on_tdi_tdo)
{
    uart_inst_t *const requested = on_tdi_tdo ? TARGET_SERIAL_UART_TDI_TDO : TARGET_SERIAL_UART_MAIN;
    return s_serial_ctx.configured_uart == requested;
}

void target_serial_get_rx_errors(uart_bridge_rx_errors_t *errors)
{
    uart_bridge_get_rx_errors(&s_serial_ctx, errors);
}

uint32_t target_serial_get_usb_dropped(void)
{
    return s_usb_dropped_bytes;
}

bool target_serial_tap_holds_tdi_tdo(void)
{
    return tdi_tdo_held_by_tap;
}

void target_serial_request_rebind(void)
{
    if (usb_uart_task != NULL) {
        xTaskNotify(usb_uart_task, USB_CDC_NOTIF_DUMMY, eSetBits);
    }
}

void target_serial_request_usb_rx_poll(void)
{
    s_cdc_rx_pending = true;
    __dmb();
    if (usb_uart_task != NULL) {
        xTaskNotify(usb_uart_task, USB_CDC_NOTIF_USB_RX_AVAILABLE, eSetBits);
    }
}

bool target_serial_flush_usb_rx(void)
{
    /* A reset may retire this request while we wait for either the mutex or the USB task. */
    s_rx_flush_required = true;
    if ((s_usb_write_mutex == NULL) || (s_usb_io_done == NULL) || (!target_serial_usb_mutex_take())) {
        return false;
    }
    s_usb_io_req.op = TARGET_SERIAL_USB_OP_FLUSH_RX;
    __dmb();
    const bool ok = usb_exec_sync(
        &s_usb_sync_ctx, target_serial_usb_io_on_usb_task, &s_usb_io_req, TARGET_SERIAL_USB_SYNC_TIMEOUT_MS);
    xSemaphoreGive(s_usb_write_mutex);
    return ok;
}

void target_serial_tap_acquire_tdi_tdo(void)
{
    /* Assert the lockout first: serial_update_config re-checks it after every claim, so any
     * claim of TDI/TDO that completes after this store undoes itself. */
    tdi_tdo_held_by_tap = true;

    /* Detach the UART and return TDI/TDO to SIO only if we still hold that UART. The check and
     * the teardown share the bridge mutex, so a serial task that already swapped to MAIN cannot
     * get MAIN torn down instead. */
    (void)uart_bridge_deinit_uart_if_bound(&s_serial_ctx, TARGET_SERIAL_UART_TDI_TDO);

    /* Wake the serial task so it picks up MAIN without waiting for the polling timeout. */
    if (usb_uart_task != NULL) {
        xTaskNotify(usb_uart_task, USB_CDC_NOTIF_DUMMY, eSetBits);
    }
}

void target_serial_tap_release_tdi_tdo(void)
{
    tdi_tdo_held_by_tap = false;

    /* If the user previously enabled UART-on-TDI/TDO the polling loop will see the
     * lockout drop and rebind TDI/TDO; a notify just shortens the latency. */
    if (usb_uart_task != NULL) {
        xTaskNotify(usb_uart_task, USB_CDC_NOTIF_DUMMY, eSetBits);
    }
}

void target_serial_pause_tdi_tdo(void)
{
    tdi_tdo_paused = true;
    (void)uart_bridge_deinit_uart_if_bound(&s_serial_ctx, TARGET_SERIAL_UART_TDI_TDO);
}

void target_serial_resume_tdi_tdo(void)
{
    tdi_tdo_paused = false;

    if (usb_uart_task != NULL) {
        xTaskNotify(usb_uart_task, USB_CDC_NOTIF_DUMMY, eSetBits);
    }
}

void target_serial_set_tx_unblock_cb(const target_serial_tx_unblock_cb_t cb)
{
    s_tx_unblock_cb = cb;
}

void target_serial_init(void)
{
    /* Materialise the board-specific pin numbers into the bindings before the bridge
     * task can call \ref uart_bridge_try_claim.  The bindings array is treated as
     * read-only by the bridge after this point. */
    const platform_target_pins_t *const target_pins = platform_get_target_pins();
    assert(target_pins != NULL);

    s_serial_bindings[SERIAL_BINDING_MAIN].pins[UART_BRIDGE_BINDING_PIN_TX].gpio =
        PLATFORM_PIN_TO_GPIO(target_pins->uart_tx);
    s_serial_bindings[SERIAL_BINDING_MAIN].pins[UART_BRIDGE_BINDING_PIN_RX].gpio =
        PLATFORM_PIN_TO_GPIO(target_pins->uart_rx);
    s_serial_bindings[SERIAL_BINDING_TDI_TDO].pins[UART_BRIDGE_BINDING_PIN_TX].gpio =
        PLATFORM_PIN_TO_GPIO(target_pins->tdi);
    s_serial_bindings[SERIAL_BINDING_TDI_TDO].pins[UART_BRIDGE_BINDING_PIN_RX].gpio =
        PLATFORM_PIN_TO_GPIO(target_pins->tdo);

    s_usb_write_mutex = xSemaphoreCreateMutex();
    if (s_usb_write_mutex == NULL) {
        panic("target_serial: CDC write mutex");
    }

    s_usb_io_done = xSemaphoreCreateBinary();
    if (s_usb_io_done == NULL) {
        panic("target_serial: USB IO sem");
    }
    s_usb_sync_ctx.done_sem = s_usb_io_done;

    s_break_timer =
        xTimerCreate("SERIAL_BREAK", PLATFORM_MS_TO_TICKS(100U), pdFALSE, NULL, target_serial_break_timer_cb);
    if (s_break_timer == NULL) {
        panic("target_serial: break timer");
    }

#if configUSE_CORE_AFFINITY
    const BaseType_t result = xTaskCreateAffinitySet(target_serial_thread, "target_uart", TARGET_SERIAL_TASK_STACK_SIZE,
        NULL, TARGET_SERIAL_TASK_PRIORITY, TARGET_SERIAL_TASK_CORE_AFFINITY, &usb_uart_task);
#else
    const BaseType_t result = xTaskCreate(target_serial_thread, "target_uart", TARGET_SERIAL_TASK_STACK_SIZE, NULL,
        TARGET_SERIAL_TASK_PRIORITY, &usb_uart_task);
#endif

    if (result != pdPASS) {
        panic("target_serial: task create");
    }

    /* Initialise the bridge here, after the task handle is known but before the
     * scheduler is resumed in \c main.  This guarantees \c s_serial_ctx is fully
     * set up before any task can call into \c uart_bridge_try_claim against it. */
    uart_bridge_init(&s_serial_ctx, &s_serial_cfg, usb_uart_task);

    /* LINE_STATE has no handler of its own: the wake-up alone lets the polling section bind the UART and refresh the
     * LED when a host opens the port without sending SET_LINE_CODING. */
    usb_cdc_register_listener(USB_CDC_TARGET_SERIAL, usb_uart_task,
        USB_CDC_NOTIF_USB_RX_AVAILABLE | USB_CDC_NOTIF_LINE_CODING_UPDATE | USB_CDC_NOTIF_LINE_STATE_UPDATE);
}

/**
 * \brief Black Magic debug-stdout sink: forward bytes onto the target-serial CDC with flush.
 *
 * \param[in] data Bytes to send.
 * \param[in] len  Length of \a data in bytes.
 */
void debug_serial_send_stdout(const uint8_t *const data, const size_t len)
{
    (void)target_serial_send_to_usb_ex(data, len, true, true, false, false, s_tx_session);
}

#if ENABLE_DEBUG == 1
/**
 * \brief Black Magic DEBUG sink: forward debug bytes onto the target-serial CDC.
 *
 * \param[in] buf Bytes to send.
 * \param[in] len Length of \a buf.
 * \return \a len on success; \c 0 on failure.
 */
size_t debug_serial_debug_write(const char *buf, const size_t len)
{
    return target_serial_send_to_usb_ex((const uint8_t *)buf, len, true, true, false, false, s_tx_session) ? len : 0;
}

/**
 * \brief Newlib \c _write hook routing stdout to either the BMP debug stream or SEGGER RTT.
 *
 * \param[in] file Ignored.
 * \param[in] ptr  Source bytes.
 * \param[in] len  Number of bytes to write.
 * \return Bytes written on success, \c -1 on partial write.
 */
__attribute__((used)) int _write(const int file, const void *const ptr, const size_t len)
{
    (void)file;
#if defined(PLATFORM_HAS_DEBUG)
    size_t bytes_written = 0;

    if (debug_bmp) {
        bytes_written = debug_serial_debug_write(ptr, len);
    }
#if defined(ENABLE_SEGGER_RTT)
    else {
        bytes_written = SEGGER_RTT_Write(0, ptr, len);
    }
#else
    else {
        /* Dual-core Debug builds disable SEGGER RTT; sink logs silently while debug_bmp is off. */
        bytes_written = len;
    }
#endif

    return (bytes_written == len) ? (int)bytes_written : -1;
#else
    (void)ptr;
    return len;
#endif
}
#endif
