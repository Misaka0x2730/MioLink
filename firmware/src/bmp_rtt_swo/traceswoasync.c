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
#include "uart_ex.h"

#include "platform.h"
#include "platform_timing.h"

#include "FreeRTOS.h"
#include "semphr.h"
#include "task.h"
#include "tusb.h"
#include "device/usbd_pvt.h"

#include "uart_bridge.h"
#include "usb.h"
#include "usb_cdc.h"
#include "target_serial.h"
#include "swo.h"
#include "gdb_packet.h"

#include <stdatomic.h>

/**********************************************************************************************************************
 * Private Definitions
 **********************************************************************************************************************/

#define TRACESWO_UART_RX_INT_FIFO_LEVEL \
    (UART_BRIDGE_DEFAULT_RX_INT_FIFO_LEVEL) /**< UART RX FIFO trigger level used in IRQ mode. */

#define TRACESWO_RX_DMA_TOTAL_BUFFERS_SIZE (8 * 1024) /**< Total RX DMA staging area, in bytes. */
#define TRACESWO_RX_DMA_NUMBER_OF_BUFFERS  (32)       /**< Number of DMA ring buffers. */
#define TRACESWO_RX_DMA_BUFFER_SIZE \
    (TRACESWO_RX_DMA_TOTAL_BUFFERS_SIZE / TRACESWO_RX_DMA_NUMBER_OF_BUFFERS) /**< Single DMA buffer size, in bytes. */

#define TRACESWO_RX_DMA_DROP_BUFFER_THRESHOLD \
    (UART_BRIDGE_DEFAULT_RX_DROP_THRESHOLD(TRACESWO_RX_DMA_NUMBER_OF_BUFFERS)) /**< Drop threshold. */

#if (TRACESWO_RX_DMA_NUMBER_OF_BUFFERS < 4)
#error "TRACESWO_RX_DMA_NUMBER_OF_BUFFERS should be at least 4"
#endif

#define TRACESWO_RX_DMA_BAUDRATE_THRESHOLD \
    (UART_BRIDGE_DEFAULT_RX_DMA_BAUDRATE_THRESHOLD) /**< Below this baud, use IRQ path instead of DMA. */
/** Lower bound on DMA RX timeout, in ms. */
#define TRACESWO_RX_DMA_MIN_TIMEOUT (UART_BRIDGE_DEFAULT_RX_DMA_MIN_TIMEOUT_MS)
/** Upper bound on DMA RX timeout, in ms. */
#define TRACESWO_RX_DMA_MAX_TIMEOUT      (UART_BRIDGE_DEFAULT_RX_DMA_MAX_TIMEOUT_MS)
#define TRACESWO_TASK_NOTIFY_WAIT_PERIOD (portMAX_DELAY) /**< Notification wait period for the trace task. */

#define TRACESWO_VENDOR_INTERFACE    (0)    /**< TinyUSB vendor interface index used to stream SWO bytes. */
#define TRACESWO_USB_SYNC_TIMEOUT_MS (100U) /**< Bounded wait (ms) for synchronous vendor USB operations. */

/**********************************************************************************************************************
 * Private Types
 **********************************************************************************************************************/

/**
 * \brief Slot indices into \ref s_trace_bindings.
 *
 * \c TRACE_BINDING_COUNT trails the named entries and doubles as the array size
 * and as \ref uart_bridge_config_t::bindings_count.
 */
typedef enum trace_binding {
    TRACE_BINDING_IDX_SWO = 0, /**< SWO UART binding. */
    TRACE_BINDING_COUNT,       /**< Number of entries in \ref s_trace_bindings. */
} trace_binding_e;

/**
 * \brief Deferred vendor endpoint TX request executed on \c usb_task.
 */
typedef struct {
    const uint8_t *data; /**< Buffer to transmit. */
    size_t len;          /**< Number of bytes in \c data. */
    bool flush;          /**< Whether to flush the vendor endpoint after writing. */
    bool allow_drop;     /**< Allow partial writes when vendor TX FIFO is full. */
    bool result;         /**< Resulting status set by the deferred callback. */
} traceswo_vendor_tx_req_t;

/**********************************************************************************************************************
 * Private Data
 **********************************************************************************************************************/

/**
 * \brief Ring of DMA RX buffers receiving raw SWO bytes from the UART.
 */
static uint8_t uart_rx_buf[TRACESWO_RX_DMA_NUMBER_OF_BUFFERS][TRACESWO_RX_DMA_BUFFER_SIZE] = {0};

/**
 * \brief Control-block list for the chained RX DMA.
 *
 * Alignment matches the ring-wrap window (count * sizeof(uint32_t)) used by
 * \c channel_config_set_ring inside the bridge.
 */
static uint8_t *uart_dma_rx_ctrl_block_info[TRACESWO_RX_DMA_NUMBER_OF_BUFFERS]
    __attribute__((aligned(TRACESWO_RX_DMA_NUMBER_OF_BUFFERS * sizeof(uint32_t)))) = {0};

static uart_bridge_ctx_t s_trace_ctx = {0}; /**< UART-bridge context for the SWO RX path. */

static _Atomic(bool) traceswo_decoding = false; /**< When \c true, decode ITM stream instead of raw forwarding. */
static TaskHandle_t traceswo_task = NULL;       /**< Handle of the SWO worker task. */

/**
 * \brief Binary semaphore signalling completion of a Core 0 deferred vendor FIFO clear.
 */
static SemaphoreHandle_t s_vendor_clear_done = NULL;
static usb_sync_ctx_t s_vendor_clear_sync_ctx = {0}; /**< Sync-call context for vendor FIFO clear on \c usb_task. */

/**
 * \brief Binary semaphore signalling completion of a deferred vendor endpoint TX operation on \c usb_task.
 */
static SemaphoreHandle_t s_vendor_tx_done = NULL;
static usb_sync_ctx_t s_vendor_tx_sync_ctx = {0}; /**< Sync-call context for vendor TX on \c usb_task. */

/**
 * \brief Active vendor TX request executed in \c usb_task context for \c target_trace.
 */
static traceswo_vendor_tx_req_t s_vendor_tx_req = {0};

static volatile uint32_t s_usb_dropped_bytes = 0; /**< Raw SWO bytes truncated because the vendor FIFO was full. */

/**
 * \brief Set when the raw SWO sink was refused by a full vendor IN FIFO; cleared when the next IN packet leaves.
 */
static volatile bool s_usb_tx_stalled = false;
static _Atomic(uint32_t) s_vendor_session = 0U;    /**< Raw trace session published by the USB task. */
static _Atomic(uint32_t) s_raw_rx_session = 0U;    /**< Vendor session owning queued SWO bytes. */
static _Atomic(uint32_t) s_decode_rx_session = 0U; /**< CDC reader owning queued ITM bytes. */

/**
 * \brief Set when decoded SWO was refused by a full CDC 1 IN FIFO; cleared on TX complete / close / unmount.
 */
static volatile bool s_cdc_tx_stalled = false;

/**
 * \brief Mutex serialising \c traceswo_decoding and \c traceswodecode state across Core 0 (\c traceswo_thread) and
 * Core 1 (\c gdb_thread).
 */
static SemaphoreHandle_t s_decode_mutex = NULL;

/**
 * \brief Active SWO mode after the last \c swo_init / \c swo_deinit.
 */
volatile swo_coding_e swo_current_mode = swo_none;

/**
 * Single hardware binding for the SWO UART.  Pin numbers are filled in
 * \ref traceswo_task_init from \c platform_get_target_pins(); the bridge treats this
 * array as read-only after that.  \c tdi is intentionally forced back to \c SIO when
 * the binding becomes active so the pin does not drive while \c uart0 is in SWO mode.
 *
 * The UART NVIC handler is owned by the bridge and dispatched from its central
 * per-UART ISR thunk; this binding only describes the GPIO map and the target UART.
 */
static uart_bridge_binding_t s_trace_bindings[TRACE_BINDING_COUNT] = {
    [TRACE_BINDING_IDX_SWO] =
        {
            .uart = TRACESWO_UART,
            .pins =
                {
                    [UART_BRIDGE_BINDING_PIN_TX] = {-1, GPIO_FUNC_SIO},
                    [UART_BRIDGE_BINDING_PIN_RX] = {-1, GPIO_FUNC_UART},
                },
        },
};

/**********************************************************************************************************************
 * Private Functions Prototypes
 **********************************************************************************************************************/

/**
 * \brief Core 0 USB-task callback clearing the vendor TX FIFO safely on the USB owner core.
 *
 * \param[out] param Pointer to a boolean set if the endpoint is ready after clearing the FIFO.
 */
static void traceswo_vendor_clear_on_usb_core(void *param);

/**
 * \brief Write and optionally flush raw SWO bytes directly inside \c usb_task.
 *
 * \param[in] data              Buffer of SWO bytes to forward.
 * \param[in] len               Number of bytes in \a data.
 * \param[in] flush             Force USB FIFO flush after writing.
 * \param[in] allow_drop_buffer Allow partial transmission when USB write space is insufficient.
 * \return \c true if the call was accepted (full or partial); \c false on stall.
 */
static bool traceswo_send_to_usb_on_usb_core(
    const uint8_t *data, const size_t len, const bool flush, const bool allow_drop_buffer);

/**
 * \brief Core 0 USB-task deferred callback executing \ref traceswo_send_to_usb_on_usb_core.
 *
 * \param[in] param Pointer to \ref traceswo_vendor_tx_req_t.
 */
static void traceswo_vendor_tx_cb_on_usb_core(void *param);

/**
 * \brief Update the serial-activity LED based on the bridge \c rx_ongoing flag.
 */
static void traceswo_update_led(void);

/**
 * \brief Resume a stalled decoded-SWO sink when CDC 1 IN drains or back-pressure clears on close/unmount.
 */
static void traceswo_cdc_tx_unblock_cb(void);

/**
 * \brief Flush staged ITM output after an RX event or when a burst ended on an exact DMA slot boundary.
 */
static void traceswo_flush_pending(void);

/**
 * \brief Push raw SWO bytes into the TinyUSB vendor interface, optionally dropping on back-pressure.
 *
 * \param[in] data              Buffer of SWO bytes to forward.
 * \param[in] len               Number of bytes in \a data.
 * \param[in] flush             Force USB FIFO flush after writing.
 * \param[in] allow_drop_buffer Allow partial transmission when USB write space is insufficient.
 * \return \c true if the call was accepted (full or partial); \c false on stall.
 */
static bool traceswo_send_to_usb(const uint8_t *data, size_t len, bool flush, bool allow_drop_buffer);

/**
 * \brief UART-bridge sink callback: either decode ITM or forward raw bytes to USB.
 *
 * \param[in,out] ctx        Bridge context (unused).
 * \param[in]     data       Bytes from the UART receiver.
 * \param[in]     len        Number of bytes in \a data.
 * \param[in]     flush      Hint to flush downstream now.
 * \param[in]     allow_drop Allow dropping bytes when downstream is full.
 * \return \c UART_BRIDGE_SINK_OK on success; \c UART_BRIDGE_SINK_RETRY or \c UART_BRIDGE_SINK_STALL on back-pressure.
 */
static uart_bridge_sink_result_e trace_sink(
    uart_bridge_ctx_t *ctx, uint8_t *data, size_t len, bool flush, bool allow_drop);

/**
 * \brief UART-bridge "RX became active" hook used to refresh the activity LED.
 *
 * \param[in,out] ctx Bridge context (unused).
 */
static void trace_on_rx_active(uart_bridge_ctx_t *ctx);

/**
 * \brief SWO FreeRTOS task body: pumps the UART bridge in response to task notifications.
 *
 * \param[in] params Unused FreeRTOS parameter.
 */
static void traceswo_thread(void *params);

/**
 * \brief UART-bridge configuration for the SWO trace channel.
 *
 * TX is unused (SWO is RX-only), so the TX buffer fields are zeroed. \c on_release_request is
 * \c NULL, making the binding non-evictable: a cooperative claim from another channel must
 * fail until \c swo_deinit releases the UART explicitly.
 */
static const uart_bridge_config_t s_trace_cfg = {
    .rx_buffers_base = (uint8_t *)uart_rx_buf,
    .rx_buffer_size = TRACESWO_RX_DMA_BUFFER_SIZE,
    .rx_buffer_count = TRACESWO_RX_DMA_NUMBER_OF_BUFFERS,
    .rx_ctrl_block_info = uart_dma_rx_ctrl_block_info,
    .rx_drop_threshold = TRACESWO_RX_DMA_DROP_BUFFER_THRESHOLD,
    .rx_int_fifo_level = TRACESWO_UART_RX_INT_FIFO_LEVEL,
    .rx_dma_baudrate_threshold = TRACESWO_RX_DMA_BAUDRATE_THRESHOLD,
    .rx_dma_min_timeout_ms = TRACESWO_RX_DMA_MIN_TIMEOUT,
    .rx_dma_max_timeout_ms = TRACESWO_RX_DMA_MAX_TIMEOUT,
    .tx_buffer = NULL,
    .tx_buffer_size = 0,
    .tx_dma_check_finished_period_ms = 0,
    .notif_rx_available = USB_CDC_NOTIF_SERIAL_RX_AVAILABLE,
    .notif_rx_timeout = USB_CDC_NOTIF_SERIAL_RX_TIMEOUT,
    .notif_tx_complete = USB_CDC_NOTIF_SERIAL_TX_COMPLETE,
    .rx_sink = trace_sink,
    .tx_source = NULL,
    .on_rx_active = trace_on_rx_active,
    /* SWO is intentionally non-evictable: a cooperative claim from another channel
     * must fail until \c swo_deinit releases the UART explicitly. */
    .on_release_request = NULL,
    .claim_allowed = NULL,
    .bindings = s_trace_bindings,
    .bindings_count = TRACE_BINDING_COUNT,
    .timer_name = "TRACE_RX_TIMEOUT",
    .user_ctx = NULL,
};

/**********************************************************************************************************************
 * Private Functions
 **********************************************************************************************************************/

static void traceswo_update_led(void)
{
    platform_set_serial_activity(PLATFORM_SERIAL_SOURCE_SWO, s_trace_ctx.rx_ongoing);
}

static void traceswo_cdc_tx_unblock_cb(void)
{
    const bool reset = (traceswo_decoding) && (target_serial_get_tx_session() != s_decode_rx_session);
    if ((s_cdc_tx_stalled) || (reset)) {
        s_cdc_tx_stalled = false;
        if (traceswo_task != NULL) {
            xTaskNotify(traceswo_task, USB_CDC_NOTIF_SERIAL_RX_AVAILABLE, eSetBits);
        }
    }
}

static bool traceswo_send_to_usb_on_usb_core(
    const uint8_t *data, const size_t len, bool flush, const bool allow_drop_buffer)
{
    if ((s_raw_rx_session != s_vendor_session) || (usb_get_config() != USB_CONFIG_STATE_CONFIGURED)) {
        return true;
    }

    bool result = false;
    uint32_t written = 0U;
    uint32_t write_available = tud_vendor_n_write_available(TRACESWO_VENDOR_INTERFACE);

    if (write_available < len) {
        /* Flush any short unflushed packet so TinyUSB starts an IN transfer and tx_cb can wake us. */
        (void)tud_vendor_n_write_flush(TRACESWO_VENDOR_INTERFACE);
        write_available = tud_vendor_n_write_available(TRACESWO_VENDOR_INTERFACE);
    }

    if (write_available < len) {
        if (allow_drop_buffer) {
            if (write_available > 0U) {
                written = tud_vendor_n_write(TRACESWO_VENDOR_INTERFACE, data, write_available);
            }
            s_usb_dropped_bytes += (uint32_t)(len - written);
            result = true;
        }
    } else if (len > 0U) {
        written = tud_vendor_n_write(TRACESWO_VENDOR_INTERFACE, data, len);
        result = (written == len);
    } else {
        result = true;
        flush = true;
    }

    if ((result) && (flush)) {
        (void)tud_vendor_n_write_flush(TRACESWO_VENDOR_INTERFACE);
    }

    return result;
}

static void traceswo_vendor_tx_cb_on_usb_core(void *param)
{
    traceswo_vendor_tx_req_t *const req = (traceswo_vendor_tx_req_t *)param;
    if (req != NULL) {
        req->result = traceswo_send_to_usb_on_usb_core(req->data, req->len, req->flush, req->allow_drop);
    }
}

static bool traceswo_send_to_usb(const uint8_t *data, const size_t len, const bool flush, const bool allow_drop_buffer)
{
    if (s_vendor_tx_done == NULL) {
        return false;
    }

    s_vendor_tx_req.data = data;
    s_vendor_tx_req.len = len;
    s_vendor_tx_req.flush = flush;
    s_vendor_tx_req.allow_drop = allow_drop_buffer;
    s_vendor_tx_req.result = false;
    __dmb();

    if (usb_exec_sync(
            &s_vendor_tx_sync_ctx, traceswo_vendor_tx_cb_on_usb_core, &s_vendor_tx_req, TRACESWO_USB_SYNC_TIMEOUT_MS)) {
        return s_vendor_tx_req.result;
    }

    return false;
}

static uart_bridge_sink_result_e trace_sink(
    uart_bridge_ctx_t *ctx, uint8_t *data, size_t len, bool flush, bool allow_drop)
{
    (void)ctx;

    if (s_decode_mutex != NULL) {
        (void)xSemaphoreTake(s_decode_mutex, portMAX_DELAY);
    }
    if (traceswo_decoding) {
        bool accepted = traceswo_decode(data, len, flush, allow_drop);
        if ((!accepted) || ((flush) && (traceswo_decode_has_pending()))) {
            /* The last TX completion may have raced a failed final write. Arm before retrying.
             * Once the decoder consumed the frame, only retry its pending output. */
            s_cdc_tx_stalled = true;
            __dmb();
            if (accepted) {
                (void)traceswo_decode(NULL, 0U, true, allow_drop);
            } else {
                accepted = traceswo_decode(data, len, flush, allow_drop);
            }
        }
        if ((accepted) && ((!flush) || (!traceswo_decode_has_pending()))) {
            s_cdc_tx_stalled = false;
        }
        if (s_decode_mutex != NULL) {
            (void)xSemaphoreGive(s_decode_mutex);
        }
        return accepted ? UART_BRIDGE_SINK_OK : UART_BRIDGE_SINK_STALL;
    }
    if (s_decode_mutex != NULL) {
        (void)xSemaphoreGive(s_decode_mutex);
    }

    if ((s_raw_rx_session != s_vendor_session) || (traceswo_send_to_usb(data, len, flush, allow_drop))) {
        s_usb_tx_stalled = false;
        return UART_BRIDGE_SINK_OK;
    }

    /* Arm the stall flag first, then retry once: if usb_task drained the last packet before
     * s_usb_tx_stalled became visible, the retry succeeds instead of sleeping on an empty FIFO. */
    s_usb_tx_stalled = true;
    __dmb();
    if (traceswo_send_to_usb(data, len, flush, allow_drop)) {
        s_usb_tx_stalled = false;
        return UART_BRIDGE_SINK_OK;
    }

    return UART_BRIDGE_SINK_STALL;
}

static void traceswo_vendor_clear_on_usb_core(void *param)
{
    bool *const ready = (bool *)param;
    const uint8_t ep = tu_edpt_addr(SWO_ENDPOINT, TUSB_DIR_IN);
    /* Clearing TinyUSB's FIFO cannot cancel an IN packet already owned by the controller. */
    *ready = (tud_vendor_n_write_clear(TRACESWO_VENDOR_INTERFACE)) && (usbd_edpt_ready(BOARD_DEVICE_RHPORT_NUM, ep));
}

static void __not_in_flash_func(trace_on_rx_active)(uart_bridge_ctx_t *ctx)
{
    (void)ctx;

    /* Called from UART ISR: update SER LED directly via RAM-resident spinlock. */
    platform_set_serial_activity(PLATFORM_SERIAL_SOURCE_SWO, true);
}

static void traceswo_flush_pending(void)
{
    if (s_decode_mutex != NULL) {
        (void)xSemaphoreTake(s_decode_mutex, portMAX_DELAY);
    }
    if ((traceswo_decoding) && (traceswo_decode_has_pending())) {
        /* Arm before writing: an IN completion during the call may be the last one. */
        s_cdc_tx_stalled = true;
        __dmb();
        (void)traceswo_decode(NULL, 0U, true, false);
        if (!traceswo_decode_has_pending()) {
            s_cdc_tx_stalled = false;
        }
    }
    if (s_decode_mutex != NULL) {
        (void)xSemaphoreGive(s_decode_mutex);
    }
}

static void traceswo_thread(void *params)
{
    (void)params;

    usb_wait_ready();

    uint32_t notification_value = 0;

    while (1) {
        /* A cancelled USB dispatch leaves no IN transfer to wake either stalled sink. */
        const bool stalled = ((s_usb_tx_stalled) || (s_cdc_tx_stalled));
        const TickType_t wait_ticks =
            stalled ? PLATFORM_MS_TO_TICKS(TRACESWO_USB_SYNC_TIMEOUT_MS) : TRACESWO_TASK_NOTIFY_WAIT_PERIOD;
        if (xTaskNotifyWait(0, UINT32_MAX, &notification_value, wait_ticks) != pdPASS) {
            notification_value = stalled ? USB_CDC_NOTIF_SERIAL_RX_AVAILABLE : 0U;
        }
        const uint32_t session = s_vendor_session;
        const uint32_t reader = target_serial_get_tx_session();
        if ((session != s_raw_rx_session) || ((traceswo_decoding) && (reader != s_decode_rx_session))) {
            uart_bridge_rx_discard_backlog(&s_trace_ctx);
            /* A new capture may have claimed a clean bridge while the old queue was draining. */
            portENTER_CRITICAL();
            if (session == s_vendor_session) {
                s_raw_rx_session = session;
            }
            if (reader == target_serial_get_tx_session()) {
                s_decode_rx_session = reader;
            }
            portEXIT_CRITICAL();
        }
        if (notification_value != 0U) {
            if (notification_value & USB_CDC_NOTIF_SERIAL_RX_AVAILABLE) {
                traceswo_flush_pending();
                if (s_trace_ctx.rx_use_dma == false) {
                    uart_bridge_rx_int_process(&s_trace_ctx);
                } else {
                    uart_bridge_rx_dma_process_buffers(&s_trace_ctx);
                }
            }

            if (notification_value & USB_CDC_NOTIF_SERIAL_RX_TIMEOUT) {
                /* INT mode: see target_serial_thread; the finish must run even when
                 * rx_ongoing is still false, otherwise the timeout IRQ stays masked. */
                if (s_trace_ctx.rx_use_dma == false) {
                    uart_bridge_rx_int_finish(&s_trace_ctx);
                } else if (s_trace_ctx.rx_ongoing != false) {
                    uart_bridge_rx_dma_finish_receiving(&s_trace_ctx);
                    /* No partial slot means no follow-up RX event to flush the final decoded bytes. */
                    traceswo_flush_pending();
                }
            }
        }

        traceswo_update_led();
    }
}

/**********************************************************************************************************************
 * Public Functions
 **********************************************************************************************************************/

bool traceswo_prepare_raw_capture(void)
{
    /* Stop the producer before checking the endpoint. The monitor wrapper can still reject
     * the request here, before upstream prints its unconditional success message. */
    swo_deinit(false);
    bool ready = false;
    const bool completed = usb_exec_sync(
        &s_vendor_clear_sync_ctx, traceswo_vendor_clear_on_usb_core, &ready, TRACESWO_USB_SYNC_TIMEOUT_MS);
    return (completed) && (ready);
}

bool traceswo_decode_session_is_current(const uint32_t session)
{
    return session == s_decode_rx_session;
}

bool traceswo_uses_cdc(void)
{
    return traceswo_decoding;
}

void swo_init(swo_coding_e swo_mode, uint32_t baudrate, uint32_t itm_stream_bitmask)
{
    if (platform_board_is_identified() == false) {
        gdb_out("SWO not enabled: board not identified (unknown hardware revision straps)\n");
        return;
    }

    /* TDI/TDO ownership policy: JTAG needs both pins to scan at all, so it wins and SWO refuses
     * rather than reconfiguring TDO underneath a running scan. Against the target-serial UART the
     * refusal is symmetric with "monitor uart_on_tdi_tdo", which already declines while SWO runs;
     * previously this path silently evicted that UART instead. Checked before swo_deinit so a
     * rejected request leaves a running SWO session untouched. */
    if (target_serial_tap_holds_tdi_tdo()) {
        gdb_out("SWO not enabled: TDI and TDO are in use by JTAG, switch to SWD first!\n");
        return;
    }

    if (target_serial_uart_on_tdi_tdo_is_used()) {
        gdb_out("SWO not enabled: disable UART on TDI and TDO first (monitor uart_on_tdi_tdo disable)!\n");
        return;
    }

    /* swo_deinit invokes uart_bridge_deinit_uart / uart_bridge_release, both of
     * which take the bridge mutex; that cannot happen inside portENTER_CRITICAL,
     * so the deinit runs at task priority. */
    swo_deinit(false);

    if (baudrate == 0) {
        baudrate = SWO_DEFAULT_BAUD;
    }

    if (swo_mode != swo_nrz_uart) {
        gdb_out("SWO not enabled: only UART/NRZ encoding is supported\n");
        return;
    }

    /* Claim the UART before publishing swo_current_mode: the mode is what other modules test to
     * detect an active SWO session, so it must not be visible while the claim can still fail.
     * FORCE still cooperatively evicts a stale target-serial binding on the same UART - the
     * conflict checks above have already ruled out an intentional one. */
    if (uart_bridge_try_claim(&s_trace_ctx, TRACESWO_UART, UART_BRIDGE_CLAIM_FORCE) == false) {
        gdb_out("SWO not enabled: failed to claim the SWO UART\n");
        return;
    }

    if (s_decode_mutex != NULL) {
        (void)xSemaphoreTake(s_decode_mutex, portMAX_DELAY);
    }
    portENTER_CRITICAL();
    s_decode_rx_session = target_serial_get_tx_session();
    s_raw_rx_session = s_vendor_session;
    traceswo_decoding = itm_stream_bitmask != 0;
    portEXIT_CRITICAL();
    traceswo_setmask(itm_stream_bitmask);
    traceswo_decode_reset();
    s_usb_tx_stalled = false;
    s_cdc_tx_stalled = false;
    __dmb();
    if (s_decode_mutex != NULL) {
        (void)xSemaphoreGive(s_decode_mutex);
    }

    /* configure_uart re-checks the binding under the bridge mutex; a false return means the
     * claim was undone by a concurrent structural operation. */
    if (uart_bridge_configure_uart(&s_trace_ctx, baudrate, 8, 1, UART_PARITY_NONE, false) == false) {
        if (s_decode_mutex != NULL) {
            (void)xSemaphoreTake(s_decode_mutex, portMAX_DELAY);
        }
        traceswo_decoding = false;
        traceswo_decode_reset();
        s_usb_tx_stalled = false;
        s_cdc_tx_stalled = false;
        __dmb();
        if (s_decode_mutex != NULL) {
            (void)xSemaphoreGive(s_decode_mutex);
        }
        uart_bridge_release(&s_trace_ctx);
        traceswo_update_led();
        target_serial_request_rebind();
        gdb_out("SWO not enabled: lost the SWO UART during setup\n");
        return;
    }

    swo_current_mode = swo_mode;
    __dmb();

    gdb_outf("Baudrate: %" PRIu32 " ", swo_get_baudrate());
}

void swo_deinit(bool deallocate)
{
    (void)deallocate;

    if (swo_current_mode != swo_none) {
        uart_bridge_deinit_uart(&s_trace_ctx);
        if (s_decode_mutex != NULL) {
            (void)xSemaphoreTake(s_decode_mutex, portMAX_DELAY);
        }
        s_usb_tx_stalled = false;
        s_cdc_tx_stalled = false;
        if (traceswo_decoding) {
            /* Flush any decoded ITM bytes buffered below the 1 KiB threshold before releasing the channel. */
            (void)traceswo_decode(NULL, 0U, true, true);
            traceswo_decode_reset();
            traceswo_decoding = false;
        }
        if (s_decode_mutex != NULL) {
            (void)xSemaphoreGive(s_decode_mutex);
        }
        uart_bridge_release(&s_trace_ctx);

        /* The SWO task, which normally refreshes the SER LED, gets no further event after this. */
        traceswo_update_led();

        /* Clear mode before waking target_serial so a pending TDI/TDO rebind sees SWO inactive. */
        swo_current_mode = swo_none;
        __dmb();

        /* The UART is free again; wake target serial so a UART-on-TDI/TDO setting that was
         * waiting for it rebinds now instead of on the next USB event. */
        target_serial_request_rebind();
    }

    swo_current_mode = swo_none;
}

void traceswo_task_init(void)
{
    /* Materialise the board-specific pin numbers into the binding before the bridge task can call
     * \ref uart_bridge_try_claim.  Slots go by UART direction: SWO arrives on tdo, which carries
     * the UART RX function of its GPIO, so it takes \ref UART_BRIDGE_BINDING_PIN_RX and gets the
     * bridge's receive pull-up.  tdi takes the TX slot only to be forced back to \c SIO, so the
     * pin stops driving when SWO takes over \c uart0 from a prior target-serial TDI/TDO session. */
    const platform_target_pins_t *const target_pins = platform_get_target_pins();
    assert(target_pins != NULL);

    s_trace_bindings[TRACE_BINDING_IDX_SWO].pins[UART_BRIDGE_BINDING_PIN_RX].gpio =
        PLATFORM_PIN_TO_GPIO(target_pins->tdo);
    s_trace_bindings[TRACE_BINDING_IDX_SWO].pins[UART_BRIDGE_BINDING_PIN_TX].gpio =
        PLATFORM_PIN_TO_GPIO(target_pins->tdi);

    s_vendor_clear_done = xSemaphoreCreateBinary();
    if (s_vendor_clear_done == NULL) {
        panic("traceswo: vendor clear sem");
    }
    s_vendor_clear_sync_ctx.done_sem = s_vendor_clear_done;

    s_vendor_tx_done = xSemaphoreCreateBinary();
    if (s_vendor_tx_done == NULL) {
        panic("traceswo: vendor TX sem");
    }
    s_vendor_tx_sync_ctx.done_sem = s_vendor_tx_done;

    s_decode_mutex = xSemaphoreCreateMutex();
    if (s_decode_mutex == NULL) {
        panic("traceswo: decode mutex");
    }

#if configUSE_CORE_AFFINITY
    const BaseType_t result = xTaskCreateAffinitySet(traceswo_thread, "target_trace", TRACESWO_TASK_STACK_SIZE, NULL,
        TRACESWO_TASK_PRIORITY, TRACESWO_TASK_CORE_AFFINITY, &traceswo_task);
#else
    const BaseType_t result = xTaskCreate(
        traceswo_thread, "target_trace", TRACESWO_TASK_STACK_SIZE, NULL, TRACESWO_TASK_PRIORITY, &traceswo_task);
#endif
    if (result != pdPASS) {
        panic("traceswo: task create");
    }

    /* Initialise the bridge here, after the task handle is known but before the
     * scheduler is resumed in \c main.  This guarantees \c s_trace_ctx is fully
     * set up before \c swo_init can reach \c uart_bridge_try_claim from another task. */
    uart_bridge_init(&s_trace_ctx, &s_trace_cfg, traceswo_task);
    target_serial_set_tx_unblock_cb(traceswo_cdc_tx_unblock_cb);
}

/**
 * \brief TinyUSB callback: a vendor IN packet left the device; resumes a raw SWO sink that a full FIFO refused.
 *
 * Runs in the USB task; see \c tud_cdc_tx_complete_cb in \c target_serial.c for the gating rationale.
 *
 * \param[in] idx        Vendor interface index whose IN transfer completed.
 * \param[in] sent_bytes Number of bytes the transfer carried (unused).
 */
void tud_vendor_tx_cb(uint8_t idx, uint32_t sent_bytes)
{
    (void)sent_bytes;

    if ((idx == TRACESWO_VENDOR_INTERFACE) && (s_usb_tx_stalled)) {
        s_usb_tx_stalled = false;
        if (traceswo_task != NULL) {
            xTaskNotify(traceswo_task, USB_CDC_NOTIF_SERIAL_RX_AVAILABLE, eSetBits);
        }
    }
}

void traceswo_usb_umount_cb(void)
{
    s_usb_tx_stalled = false;
    s_cdc_tx_stalled = false;
    (void)tud_vendor_n_write_clear(TRACESWO_VENDOR_INTERFACE);
    /* An IN completion for the previous configuration will never arrive after BUS_RESET. */
    s_vendor_session = s_vendor_session + 1U;
    if (traceswo_task != NULL) {
        xTaskNotify(traceswo_task, USB_CDC_NOTIF_SERIAL_RX_AVAILABLE, eSetBits);
    }
}

void traceswo_usb_resume_cb(void)
{
    tud_vendor_tx_cb(TRACESWO_VENDOR_INTERFACE, 0U);
    traceswo_cdc_tx_unblock_cb();
}

void traceswo_get_rx_errors(struct uart_bridge_rx_errors *errors)
{
    uart_bridge_get_rx_errors(&s_trace_ctx, errors);
}

uint32_t traceswo_get_usb_dropped(void)
{
    return s_usb_dropped_bytes + traceswo_decode_get_dropped();
}

uint32_t swo_get_baudrate(void)
{
    if (swo_current_mode == swo_nrz_uart) {
        return uart_ex_get_baudrate(TRACESWO_UART);
    }
    return 0;
}
