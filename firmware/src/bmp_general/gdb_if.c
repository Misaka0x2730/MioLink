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

/*
 * This file implements a transparent channel over which the GDB Remote
 * Serial Debugging protocol is implemented. This implementation for STM32
 * uses the USB CDC-ACM device bulk endpoints to implement the channel.
 */

/**********************************************************************************************************************
 * Private Includes
 **********************************************************************************************************************/

#include "general.h"

#include "platform.h"
#include "platform_timing.h"

#include "FreeRTOS.h"
#include "task.h"
#include "tusb.h"
#include "device/usbd_pvt.h"

#include "usb_cdc.h"
#include "usb.h"
#include "gdb_if.h"
#include "gdb_if_ex.h"

/**********************************************************************************************************************
 * Private Definitions
 **********************************************************************************************************************/

#if !defined(CONFIG_GDB_IF_BUFFER_SIZE)
#error "CONFIG_GDB_IF_BUFFER_SIZE must be defined by the build system"
#endif

_Static_assert(
    (CONFIG_GDB_IF_BUFFER_SIZE > 0U) && ((CONFIG_GDB_IF_BUFFER_SIZE & (CONFIG_GDB_IF_BUFFER_SIZE - 1U)) == 0U),
    "CONFIG_GDB_IF_BUFFER_SIZE must be a non-zero power of two");

#define GDB_IF_RING_MASK     ((uint32_t)(CONFIG_GDB_IF_BUFFER_SIZE - 1U)) /**< Power-of-two index wrap mask. */
#define GDB_IF_RING_CAPACITY ((uint32_t)(CONFIG_GDB_IF_BUFFER_SIZE - 1U)) /**< Maximum occupied bytes in SPSC ring. */
#define GDB_IF_TX_PUMP_THRESHOLD \
    ((GDB_IF_RING_CAPACITY < 64U) ? (CONFIG_GDB_IF_BUFFER_SIZE / 2U) : 64U) /**< Kick Core 0 USB pump threshold. */
#define GDB_IF_RX_PUMP_FREE_SPACE \
    ((GDB_IF_RING_CAPACITY < 64U) ? (CONFIG_GDB_IF_BUFFER_SIZE / 2U) : 64U) /**< Free-space threshold for RX pump. */
#define GDB_IF_PUMP_STALE_MS (50U) /**< Re-defer TX/RX USB pump if queued latch exceeds this interval (ms). */
#define GDB_IF_TX_WAIT_MS    (1U)  /**< Back-off delay (ms) when the outbound SPSC ring is full. */

_Static_assert((GDB_IF_TX_PUMP_THRESHOLD > 0U) && (GDB_IF_TX_PUMP_THRESHOLD <= GDB_IF_RING_CAPACITY),
    "GDB_IF_TX_PUMP_THRESHOLD must fit inside ring capacity");
_Static_assert((GDB_IF_RX_PUMP_FREE_SPACE > 0U) && (GDB_IF_RX_PUMP_FREE_SPACE <= GDB_IF_RING_CAPACITY),
    "GDB_IF_RX_PUMP_FREE_SPACE must fit inside ring capacity");

/**
 * \brief Back-off delay (ms) while DTR stays asserted but the USB device is not configured.
 *
 * Guards \ref gdb_if_getchar against a busy-loop in the pathological window where the host
 * has driven DTR=1 without (or before) a valid USB configuration; a tick-sized wait yields
 * the CPU while we wait for either \c USB_CDC_NOTIF_LINE_STATE_UPDATE or enumeration to
 * complete.
 */
#define GDB_IF_UNCONFIGURED_WAIT_MS (5U)

/**
 * \brief Longest sleep (ms) of \ref gdb_if_getchar before it looks at the DTR and USB state again.
 *
 * Port closed: upstream asks for the next byte right after each \c '\x04', so without a sleep the GDB task spins
 * for as long as no debugger is connected. Port open: a bus reset clears DTR inside TinyUSB without a line-state
 * callback, so an unbounded wait would sleep through the end of the session and leave the target attached.
 */
#define GDB_IF_IDLE_POLL_MS (100U)

/**
 * \brief \c '\x04' answers given at once after the GDB port closes, before \ref GDB_IF_IDLE_POLL_MS pacing starts.
 *
 * Upstream stores each \c '\x04' in a packet the close cut short and drops that packet only when the buffer
 * overflows, so a paced stream would keep the target attached for about 14 minutes. The worst case is a close right
 * after \c '$': one answer per buffer byte, then one that ends the session. The second extra answer is a spare.
 */
#define GDB_IF_CLOSED_UNPACED_ANSWERS (GDB_PACKET_BUFFER_SIZE + 2U)

/**********************************************************************************************************************
 * Private Types
 **********************************************************************************************************************/

/**
 * \brief Lock-free single-producer / single-consumer byte ring between Core 0 (USB) and Core 1 (GDB).
 */
typedef struct {
    uint8_t buf[CONFIG_GDB_IF_BUFFER_SIZE]; /**< Ring byte storage. */
    volatile uint32_t head;                 /**< Write index owned by the producer core. */
    volatile uint32_t tail;                 /**< Read index owned by the consumer core. */
} gdb_if_spsc_ring_t;

/**********************************************************************************************************************
 * Private Data
 **********************************************************************************************************************/

static gdb_if_spsc_ring_t s_tx_ring = {0}; /**< Outbound SPSC ring: Core 1 GDB -> Core 0 USB. */
static gdb_if_spsc_ring_t s_rx_ring = {0}; /**< Inbound SPSC ring: Core 0 USB -> Core 1 GDB. */

static volatile bool s_tx_pump_queued = false; /**< Guards against flooding TinyUSB's deferred queue (TX). */
static uint32_t s_tx_pump_queued_ms = 0U;      /**< Timestamp when \ref s_tx_pump_queued was set (ms). */
static volatile bool s_tx_usb_stalled = false; /**< Set while TinyUSB CDC 0 TX FIFO is full; cleared on TX complete. */
static volatile uint32_t s_tx_flush_seq = 0U;  /**< Monotonic flush counter written only by Core 1 after head. */
static uint32_t s_tx_flushed_seq = 0U;         /**< Last \ref s_tx_flush_seq flushed by Core 0 USB pump. */
static volatile bool s_rx_pump_queued = false; /**< Guards against flooding TinyUSB's deferred queue (RX). */
static uint32_t s_rx_pump_queued_ms = 0U;      /**< Timestamp when \ref s_rx_pump_queued was set (ms). */
static volatile bool s_rx_usb_more = false;    /**< Set by Core 0 when TinyUSB RX FIFO still holds unread bytes. */
static volatile uint32_t s_dtr_drop_seq = 0U;  /**< Incremented by Core 0 on every DTR=0 / unmount edge. */
static volatile uint32_t s_dtr_drop_seen_seq = 0U; /**< Last \ref s_dtr_drop_seq acknowledged by Core 1 GDB task. */

/**
 * \brief Number of \c '\x04' answers \ref gdb_if_getchar gave in the current closed-port period, saturating.
 *
 * The first \ref GDB_IF_CLOSED_UNPACED_ANSWERS go out at once so an attached target is detached without delay
 * even when the close cut a packet short; only the later answers are paced.
 */
static uint32_t s_port_closed_answers = 0U;

/**********************************************************************************************************************
 * Private Functions Prototypes
 **********************************************************************************************************************/

/**
 * \brief Drain \ref s_tx_ring into TinyUSB CDC 0 on Core 0 and flush on packet boundary.
 *
 * \param[in] from_deferred \c true when invoked from TinyUSB's deferred queue (clears \ref s_tx_pump_queued).
 */
static void gdb_if_usb_tx_pump_impl(bool from_deferred);

/**
 * \brief Pull bytes from TinyUSB CDC 0 RX FIFO into \ref s_rx_ring on Core 0.
 *
 * \param[in] from_deferred \c true when invoked from TinyUSB's deferred queue (clears \ref s_rx_pump_queued).
 */
static void gdb_if_usb_rx_pump_impl(bool from_deferred);

/**
 * \brief Core 0 callback: drain \ref s_tx_ring into TinyUSB CDC 0 and flush on packet boundary.
 *
 * \param[in] param Unused TinyUSB deferred callback parameter.
 */
static void gdb_if_usb_tx_pump_core0(void *param);

/**
 * \brief Core 0 callback: pull bytes from TinyUSB CDC 0 RX FIFO into \ref s_rx_ring.
 *
 * \param[in] param Unused TinyUSB deferred callback parameter.
 */
static void gdb_if_usb_rx_pump_core0(void *param);

/**
 * \brief Schedule \ref gdb_if_usb_tx_pump_core0 on Core 0 if not already queued.
 */
static void gdb_if_request_tx_pump(void);

/**
 * \brief Schedule \ref gdb_if_usb_rx_pump_core0 on Core 0 if TinyUSB still has buffered RX bytes.
 */
static void gdb_if_request_rx_pump(void);

/**
 * \brief Pop one received byte from \ref s_rx_ring on Core 1.
 *
 * \param[out] out Destination for the popped byte.
 * \return \c true if a byte was available and stored in \a out; \c false if the ring is empty.
 */
static bool gdb_if_rx_pop_byte(char *out);

/**
 * \brief Detect an unacknowledged Core 0 DTR-drop edge on Core 1 and discard stale RX ring bytes.
 *
 * \note Intentionally leaves \ref s_dtr_drop_seen_seq unchanged so \c main.c handles the synthetic
 *       disconnect through \c gdb_main() before unblocking Core 0 RX pumping via
 *       \ref gdb_if_ack_disconnect.
 * \return \c true if a disconnect edge is pending acknowledgment (caller should emit \c '\x04').
 */
static bool gdb_if_handle_pending_disconnect(void);

/**
 * \brief Discard buffered RX bytes when DTR is currently deasserted.
 *
 * \return \c true if DTR remained deasserted; \c false if DTR rose again.
 */
static bool gdb_if_drain_on_dtr_deasserted(void);

/**********************************************************************************************************************
 * Private Functions
 **********************************************************************************************************************/

static void gdb_if_usb_tx_pump_impl(const bool from_deferred)
{
    portENTER_CRITICAL();
    if (from_deferred) {
        s_tx_pump_queued = false;
    }
    s_tx_usb_stalled = false;
    portEXIT_CRITICAL();
    __dmb();

    const uint32_t drop_seq = s_dtr_drop_seq;
    __dmb();
    if ((!usb_is_mounted()) || (gdb_serial_get_dtr() == USB_CDC_DTR_DEASSERTED) || (s_dtr_drop_seen_seq != drop_seq)) {
        portENTER_CRITICAL();
        s_tx_ring.tail = s_tx_ring.head;
        s_tx_flushed_seq = s_tx_flush_seq;
        portEXIT_CRITICAL();
        (void)tud_cdc_n_write_clear(USB_CDC_GDB);
        return;
    }

    if (usb_get_config() != USB_CONFIG_STATE_CONFIGURED) {
        /* Mounted with DTR asserted but USB bus is suspended: keep queued reply bytes intact until tud_resume_cb(). */
        portENTER_CRITICAL();
        s_tx_usb_stalled = true;
        portEXIT_CRITICAL();
        return;
    }

    uint32_t tail = s_tx_ring.tail;
    uint32_t target_flush_seq = s_tx_flushed_seq;
    bool tx_stalled = false;

    while (!tx_stalled) {
        /* Sample flush_seq BEFORE head: Core 1 updates head then increments flush_seq, so every
         * byte belonging to flush_seq_snap is guaranteed to be at or before head. */
        const uint32_t flush_seq_snap = s_tx_flush_seq;
        __dmb();
        const uint32_t head = s_tx_ring.head;
        __dmb();

        const uint32_t pending = ((head - tail) & GDB_IF_RING_MASK);
        if (pending == 0U) {
            target_flush_seq = flush_seq_snap;
            break;
        }

        uint32_t usb_avail = tud_cdc_n_write_available(USB_CDC_GDB);
        if (usb_avail == 0U) {
            (void)tud_cdc_n_write_flush(USB_CDC_GDB);
            usb_avail = tud_cdc_n_write_available(USB_CDC_GDB);
        }

        uint32_t to_write = MIN(pending, usb_avail);
        if (to_write == 0U) {
            tx_stalled = true;
            break;
        }

        while (to_write > 0U) {
            const uint32_t idx = (tail & GDB_IF_RING_MASK);
            const uint32_t linear = MIN(to_write, (uint32_t)CONFIG_GDB_IF_BUFFER_SIZE - idx);
            const uint32_t written = tud_cdc_n_write(USB_CDC_GDB, &s_tx_ring.buf[idx], linear);
            if (written == 0U) {
                tx_stalled = true;
                break;
            }
            tail = ((tail + written) & GDB_IF_RING_MASK);
            to_write -= written;
        }

        /* Publish freed ring slots immediately so Core 1 does not spin while we continue draining. */
        __dmb();
        s_tx_ring.tail = tail;

        if (tail == head) {
            target_flush_seq = flush_seq_snap;
        }
    }

    if (tx_stalled) {
        (void)tud_cdc_n_write_flush(USB_CDC_GDB);
        /* Gate further Core 1 pump requests until tud_cdc_tx_complete_cb() drains an IN packet. */
        portENTER_CRITICAL();
        s_tx_usb_stalled = true;
        portEXIT_CRITICAL();
    } else if (target_flush_seq != s_tx_flushed_seq) {
        s_tx_flushed_seq = target_flush_seq;
        (void)tud_cdc_n_write_flush(USB_CDC_GDB);
    }
}

static void gdb_if_usb_rx_pump_impl(const bool from_deferred)
{
    if (from_deferred) {
        portENTER_CRITICAL();
        s_rx_pump_queued = false;
        portEXIT_CRITICAL();
    }
    __dmb();

    if ((!usb_is_mounted()) || (gdb_serial_get_dtr() == USB_CDC_DTR_DEASSERTED)) {
        tud_cdc_n_read_flush(USB_CDC_GDB);
        s_rx_usb_more = false;
        return;
    }

    if (usb_get_config() != USB_CONFIG_STATE_CONFIGURED) {
        s_rx_usb_more = (tud_cdc_n_available(USB_CDC_GDB) > 0U);
        return;
    }

    /* Wait until Core 1 has acknowledged the previous disconnect and drained s_rx_ring. */
    if (s_dtr_drop_seen_seq != s_dtr_drop_seq) {
        s_rx_usb_more = (tud_cdc_n_available(USB_CDC_GDB) > 0U);
        __dmb();
        if (s_dtr_drop_seen_seq != s_dtr_drop_seq) {
            return;
        }
    }

    for (uint32_t pass = 0U; pass < 2U; pass++) {
        uint32_t head = s_rx_ring.head;
        const uint32_t tail = s_rx_ring.tail;
        __dmb();

        const uint32_t free_space = ((uint32_t)(CONFIG_GDB_IF_BUFFER_SIZE - 1U)) - ((head - tail) & GDB_IF_RING_MASK);
        const uint32_t avail = tud_cdc_n_available(USB_CDC_GDB);
        uint32_t to_read = MIN(free_space, avail);
        bool pushed = false;

        while (to_read > 0U) {
            const uint32_t idx = (head & GDB_IF_RING_MASK);
            const uint32_t linear = MIN(to_read, (uint32_t)CONFIG_GDB_IF_BUFFER_SIZE - idx);
            const uint32_t got = tud_cdc_n_read(USB_CDC_GDB, &s_rx_ring.buf[idx], linear);
            if (got == 0U) {
                break;
            }
            head = ((head + got) & GDB_IF_RING_MASK);
            to_read -= got;
            pushed = true;
        }

        const bool more = (tud_cdc_n_available(USB_CDC_GDB) > 0U);
        /* Publish s_rx_usb_more before s_rx_ring.head so Core 1 cannot drain to tail == head
         * and miss scheduling a follow-up RX pump. */
        s_rx_usb_more = more;
        __dmb();

        if (pushed) {
            s_rx_ring.head = head;
            __dmb();
            usb_cdc_notify_listener(USB_CDC_GDB, USB_CDC_NOTIF_USB_RX_AVAILABLE);
            break;
        }

        if ((!more) || (s_rx_ring.tail == tail)) {
            break;
        }
    }
}

static void gdb_if_usb_tx_pump_core0(void *param)
{
    (void)param;

    gdb_if_usb_tx_pump_impl(true);
}

static void gdb_if_usb_rx_pump_core0(void *param)
{
    (void)param;

    gdb_if_usb_rx_pump_impl(true);
}

static void gdb_if_request_tx_pump(void)
{
    if (!tud_inited()) {
        return;
    }

    const uint32_t now_ms = platform_time_ms();
    bool need_defer = false;
    portENTER_CRITICAL();
    if ((!s_tx_usb_stalled) && ((!s_tx_pump_queued) || ((now_ms - s_tx_pump_queued_ms) >= GDB_IF_PUMP_STALE_MS))) {
        s_tx_pump_queued = true;
        s_tx_pump_queued_ms = now_ms;
        need_defer = true;
    }
    portEXIT_CRITICAL();

    if (need_defer) {
        usbd_defer_func(gdb_if_usb_tx_pump_core0, NULL, false);
    }
}

static void gdb_if_request_rx_pump(void)
{
    if (!tud_inited()) {
        return;
    }

    const uint32_t now_ms = platform_time_ms();
    bool need_defer = false;
    portENTER_CRITICAL();
    if ((s_rx_usb_more) && ((!s_rx_pump_queued) || ((now_ms - s_rx_pump_queued_ms) >= GDB_IF_PUMP_STALE_MS))) {
        s_rx_pump_queued = true;
        s_rx_pump_queued_ms = now_ms;
        need_defer = true;
    }
    portEXIT_CRITICAL();

    if (need_defer) {
        usbd_defer_func(gdb_if_usb_rx_pump_core0, NULL, false);
    }
}

static bool gdb_if_handle_pending_disconnect(void)
{
    const uint32_t drop_seq = s_dtr_drop_seq;
    __dmb();
    if (s_dtr_drop_seen_seq != drop_seq) {
        s_rx_ring.tail = s_rx_ring.head;
        __dmb();
        return true;
    }
    return false;
}

static bool gdb_if_drain_on_dtr_deasserted(void)
{
    const uint32_t head = s_rx_ring.head;
    __dmb();
    if (gdb_serial_get_dtr() != USB_CDC_DTR_ASSERTED) {
        s_rx_ring.tail = head;
        __dmb();
        return true;
    }
    return false;
}

static bool gdb_if_rx_pop_byte(char *const out)
{
    const uint32_t tail = s_rx_ring.tail;
    const uint32_t head = s_rx_ring.head;
    __dmb();

    if (tail == head) {
        gdb_if_request_rx_pump();
        return false;
    }

    *out = (char)s_rx_ring.buf[tail & GDB_IF_RING_MASK];
    const uint32_t next_tail = ((tail + 1U) & GDB_IF_RING_MASK);
    __dmb();
    s_rx_ring.tail = next_tail;
    __dmb();

    if (s_rx_usb_more) {
        const uint32_t free_space =
            ((uint32_t)(CONFIG_GDB_IF_BUFFER_SIZE - 1U)) - ((s_rx_ring.head - next_tail) & GDB_IF_RING_MASK);
        if (free_space >= GDB_IF_RX_PUMP_FREE_SPACE) {
            gdb_if_request_rx_pump();
        }
    }

    return true;
}

/**********************************************************************************************************************
 * Public Functions
 **********************************************************************************************************************/

bool gdb_serial_get_dtr(void)
{
    return usb_cdc_get_dtr(USB_CDC_GDB);
}

void gdb_if_usb_rx_cb(void)
{
    gdb_if_usb_rx_pump_impl(false);
}

void gdb_if_usb_tx_complete_cb(void)
{
    gdb_if_usb_tx_pump_impl(false);
}

void gdb_if_usb_line_state_cb(const bool dtr)
{
    if (dtr == false) {
        /* Keep s_tx_pump_queued and s_rx_pump_queued untouched: if a pump callback is already
         * sitting in TinyUSB's deferred queue, usb_task will run it and clear the flag itself. */
        portENTER_CRITICAL();
        s_tx_usb_stalled = false;
        s_tx_ring.tail = s_tx_ring.head;
        s_tx_flushed_seq = s_tx_flush_seq;
        s_dtr_drop_seq++;
        portEXIT_CRITICAL();

        s_rx_usb_more = false;
        tud_cdc_n_read_flush(USB_CDC_GDB);
        (void)tud_cdc_n_write_clear(USB_CDC_GDB);
        __dmb();
    } else {
        gdb_if_usb_rx_pump_impl(false);
    }
}

/**
 * \brief Enqueue a single GDB protocol byte; flush to USB on \a flush or when the ring reaches a packet boundary.
 *
 * \param[in] character Byte to enqueue.
 * \param[in] flush     Force flush to USB after appending.
 */
void gdb_if_putchar(const char character, const bool flush)
{
    while (1) {
        bool ring_full = false;
        bool need_pump = false;

        portENTER_CRITICAL();
        if ((!usb_is_mounted()) || (gdb_serial_get_dtr() == USB_CDC_DTR_DEASSERTED) ||
            (s_dtr_drop_seen_seq != s_dtr_drop_seq)) {
            portEXIT_CRITICAL();
            return;
        }

        const uint32_t head = s_tx_ring.head;
        const uint32_t tail = s_tx_ring.tail;
        const uint32_t next_head = ((head + 1U) & GDB_IF_RING_MASK);

        if (next_head == tail) {
            ring_full = true;
        } else {
            s_tx_ring.buf[head] = (uint8_t)character;
            __dmb();
            s_tx_ring.head = next_head;
            if (flush) {
                s_tx_flush_seq++;
            }
            const uint32_t used = ((next_head - tail) & GDB_IF_RING_MASK);
            need_pump = ((flush) || (used >= GDB_IF_TX_PUMP_THRESHOLD));
        }
        portEXIT_CRITICAL();

        if (!ring_full) {
            if (need_pump) {
                gdb_if_request_tx_pump();
            }
            return;
        }

        if (usb_get_config() != USB_CONFIG_STATE_CONFIGURED) {
            /* While suspended (mounted with DTR asserted), wait instead of dropping bytes mid-packet;
             * the top of the loop aborts immediately on DTR drop or USB unmount. */
            vTaskDelay(PLATFORM_MS_TO_TICKS(GDB_IF_UNCONFIGURED_WAIT_MS));
            continue;
        }

        gdb_if_request_tx_pump();
        vTaskDelay(PLATFORM_MS_TO_TICKS(GDB_IF_TX_WAIT_MS));
    }
}

/**
 * \brief Blocking read of one GDB protocol byte from the host.
 *
 * \return Next received byte, or \c '\x04' if DTR is dropped (treated as end-of-stream by GDB).
 */
char gdb_if_getchar(void)
{
    uint32_t notification_value = 0U;

    do {
        if (gdb_if_handle_pending_disconnect()) {
            return '\x04';
        }

        if (gdb_serial_get_dtr() != USB_CDC_DTR_ASSERTED) {
            if (!gdb_if_drain_on_dtr_deasserted()) {
                continue;
            }
            if (s_port_closed_answers >= GDB_IF_CLOSED_UNPACED_ANSWERS) {
                (void)xTaskNotifyWait(0, UINT32_MAX, &notification_value, PLATFORM_MS_TO_TICKS(GDB_IF_IDLE_POLL_MS));
                if (gdb_serial_get_dtr() == USB_CDC_DTR_ASSERTED) {
                    continue;
                }
            } else {
                s_port_closed_answers++;
            }
            return '\x04';
        }
        s_port_closed_answers = 0U;

        if (usb_get_config() != USB_CONFIG_STATE_CONFIGURED) {
            vTaskDelay(PLATFORM_MS_TO_TICKS(GDB_IF_UNCONFIGURED_WAIT_MS));
            continue;
        }

        char ch = 0;
        if (gdb_if_rx_pop_byte(&ch)) {
            return ch;
        }

        /* Bounded: on a timeout the loop re-reads DTR and the USB state instead of trusting the callbacks alone. */
        (void)xTaskNotifyWait(0, UINT32_MAX, &notification_value, PLATFORM_MS_TO_TICKS(GDB_IF_IDLE_POLL_MS));
    } while (1);
}

/**
 * \brief Read one GDB protocol byte with a millisecond timeout.
 *
 * \param[in] timeout Maximum time to wait, in milliseconds. \c 0 waits up to one RTOS tick
 *                    via task notification without overshooting to two ticks, while waking immediately on
 *                    incoming RX or DTR drop.
 * \return Next received byte, \c '\x04' if DTR is dropped, or \c -1 on timeout / no configured device.
 */
char gdb_if_getchar_to(const uint32_t timeout)
{
    uint32_t notification_value = 0U;

    if ((gdb_serial_get_dtr() != USB_CDC_DTR_ASSERTED) && (gdb_if_drain_on_dtr_deasserted())) {
        return '\x04';
    }

    if (gdb_if_handle_pending_disconnect()) {
        return '\x04';
    }

    if (usb_get_config() != USB_CONFIG_STATE_CONFIGURED) {
        return -1;
    }

    char ch = 0;
    if (gdb_if_rx_pop_byte(&ch)) {
        return ch;
    }

    if (timeout == 0U) {
        /* Wait at most one tick instead of platform_timeout_set(0) + platform_timeout_is_expired(),
         * whose strict (counter > now + 1) comparison would sleep through two ticks. */
        (void)xTaskNotifyWait(0, UINT32_MAX, &notification_value, (TickType_t)1U);
        if ((gdb_serial_get_dtr() != USB_CDC_DTR_ASSERTED) && (gdb_if_drain_on_dtr_deasserted())) {
            return '\x04';
        }
        if (gdb_if_handle_pending_disconnect()) {
            return '\x04';
        }
        if (usb_get_config() != USB_CONFIG_STATE_CONFIGURED) {
            return -1;
        }
        return gdb_if_rx_pop_byte(&ch) ? ch : (char)-1;
    }

    platform_timeout_s receive_timeout = {0};
    platform_timeout_set(&receive_timeout, timeout);

    while (!platform_timeout_is_expired(&receive_timeout)) {
        if ((gdb_serial_get_dtr() != USB_CDC_DTR_ASSERTED) && (gdb_if_drain_on_dtr_deasserted())) {
            return '\x04';
        }

        if (gdb_if_handle_pending_disconnect()) {
            return '\x04';
        }

        if (usb_get_config() != USB_CONFIG_STATE_CONFIGURED) {
            return -1;
        }

        if (gdb_if_rx_pop_byte(&ch)) {
            return ch;
        }

        const uint32_t timeout_left = platform_timeout_time_left(&receive_timeout);
        if (timeout_left == 0U) {
            break;
        }

        if (xTaskNotifyWait(0, UINT32_MAX, &notification_value, PLATFORM_MS_TO_TICKS(timeout_left)) != pdFALSE) {
            /* Same end-of-stream answer as on entry, without waiting out the whole timeout. */
            if (((notification_value & USB_CDC_NOTIF_LINE_STATE_UPDATE) != 0U) &&
                (gdb_serial_get_dtr() != USB_CDC_DTR_ASSERTED) && (gdb_if_drain_on_dtr_deasserted())) {
                return '\x04';
            }
            if (gdb_if_handle_pending_disconnect()) {
                return '\x04';
            }
        }

        if (gdb_if_rx_pop_byte(&ch)) {
            return ch;
        }
    }

    if (gdb_if_rx_pop_byte(&ch)) {
        return ch;
    }

    return -1;
}

bool gdb_if_has_pending_disconnect(uint32_t *const drop_seq_out)
{
    const uint32_t drop_seq = s_dtr_drop_seq;
    __dmb();
    if (drop_seq_out != NULL) {
        *drop_seq_out = drop_seq;
    }
    return (s_dtr_drop_seen_seq != drop_seq);
}

void gdb_if_ack_disconnect(const uint32_t drop_seq)
{
    s_rx_ring.tail = s_rx_ring.head;
    __dmb();
    s_dtr_drop_seen_seq = drop_seq;
    __dmb();
    if (s_dtr_drop_seen_seq == s_dtr_drop_seq) {
        gdb_if_request_rx_pump();
    }
}
