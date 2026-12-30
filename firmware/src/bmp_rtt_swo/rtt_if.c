/*
 * This file was originally part of Black Magic Debug project.
 *
 * Modified for MioLink project.
 *
 * MIT License
 *
 * Copyright (c) 2021 Koen De Vleeschauwer
 * Modified by Dmitry Rezvanov <dmitry.rezvanov@yandex.ru>
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */

/**********************************************************************************************************************
 * Private Includes
 **********************************************************************************************************************/

#include "general.h"

#include "hardware/sync.h"

#include "FreeRTOS.h"
#include "task.h"

#include "tusb.h"

#include "platform_timing.h"
#include "usb.h"
#include "usb_cdc.h"
#include "target_serial.h"
#include "gdb_if_ex.h"
#include "rtt.h"
#include "rtt_if.h"
#include "rtt_if_ex.h"

#include <stdatomic.h>
#include <string.h>

/**********************************************************************************************************************
 * Private Definitions
 **********************************************************************************************************************/

#define RTT_IF_USB_PACKET_SIZE \
    (CFG_TUD_CDC_EP_BUFSIZE)             /**< USB CDC bulk endpoint packet size used for RX back-pressure hysteresis. */
#define RTT_IF_WRITE_CHUNK_SIZE   (256U) /**< Target->host CDC write chunk size (cuts cross-core sync round-trips). */
#define RTT_IF_TX_TIMEOUT_MS      (25U)  /**< Maximum wait, in ms, for USB CDC to accept a chunk before dropping it. */
#define RTT_IF_TX_RETRY_DELAY_MS  (1U)   /**< Yield delay (ms) between USB CDC retries in \ref rtt_write. */
#define RTT_IF_MODE_MASK          (0x03U) /**< SEGGER RTT channel mode bitfield mask (bits [1:0]). */
#define RTT_IF_MODE_NO_BLOCK_SKIP (0U)    /**< SEGGER RTT non-blocking skip mode value. */

#define RTT_IF_HEADER_SIZE (24U) /**< Six 32-bit words before the target's RTT channel array. */

_Static_assert(sizeof(rtt_channel_s) == 24U, "Unexpected Black Magic RTT descriptor size");
_Static_assert(offsetof(rtt_channel_s, head) == 12U, "Unexpected Black Magic RTT WrOff offset");
_Static_assert(
    RTT_DOWN_BUF_SIZE > RTT_IF_USB_PACKET_SIZE, "RTT_DOWN_BUF_SIZE must exceed one USB packet for backpressure");

/**********************************************************************************************************************
 * Private Types
 **********************************************************************************************************************/

/** Input routing published by the sole owner of the BMP control block. */
typedef enum rtt_input {
    RTT_INPUT_OFF,    /**< CDC 1 is available to the UART. */
    RTT_INPUT_SWITCH, /**< Both readers are blocked until the USB task flushes the old route. */
    RTT_INPUT_DRAIN,  /**< No selected down channel on an identified target. */
    RTT_INPUT_BUFFER, /**< Buffer with back-pressure, including during discovery. */
    RTT_INPUT_SKIP,   /**< Drop on overflow, as requested by the first down channel. */
} rtt_input_t;

/**
 * \brief RTT down-channel (host->target) receive ring buffer state.
 *
 * \note Protected across core 0 (\c rtt_serial_receive_callback) and core 1 (\c rtt_getchar,
 *       \c rtt_nodata, \c rtt_if_reset, \c rtt_if_set_target_attached) via short \c portENTER_CRITICAL
 *       sections around \c head, \c tail, \c backpressure, and \c reset_gen updates, paired with
 *       \c __dmb() barriers for ring buffer data visibility.
 */
typedef struct rtt_recv_state {
    char buf[RTT_DOWN_BUF_SIZE + 1U]; /**< Circular buffer holding host->target RTT bytes (+1 sentinel slot). */
    volatile uint32_t head;           /**< Write cursor for \c buf; CDC and monitor writers share the lock. */
    volatile uint32_t tail;           /**< Read cursor for \c buf; only the consumer (plus resets) writes it. */
    volatile uint32_t reset_gen;      /**< Monotonic reset/attach-transition generation counter (guards ABA). */
    /**
     * \brief Set by the producer when it left host bytes in the CDC FIFO for lack of room here.
     *
     * TinyUSB raises no new RX callback while its FIFO stays full, so the consumer asks the serial
     * task for a re-poll once a packet's worth of room is free again.
     */
    volatile bool backpressure;
} rtt_recv_state_t;

/**********************************************************************************************************************
 * Private Data
 **********************************************************************************************************************/

/** Only the GDB task stages bytes. The serial producer must not reuse their slots until WrOff is visible. */
static struct {
    uint32_t generation;       /**< Receive generation at the previous descriptor read. */
    uint32_t cbaddr;           /**< Control block that owns the pending write. */
    uint32_t index;            /**< Absolute index of the selected down channel. */
    uint32_t address;          /**< Down ring selected for that batch. */
    uint32_t size;             /**< Ring size used to calculate WrOff. */
    uint32_t head;             /**< Last confirmed WrOff, or starting offset of an ambiguous batch. */
    uint32_t count;            /**< Bytes handed to BMP since the last descriptor read. */
    bool head_write_attempted; /**< True when BMP tried to write WrOff and its outcome was ambiguous. */
} s_batch = {0};

/** Queued bytes abandoned after an unexpected target-side descriptor change. GDB task only. */
static uint32_t s_uncertain = 0U;

/** BMP successfully read the active header for comparison during this poll. GDB task only. */
static bool s_header_checked = false;

/** The last descriptor read completed, so the GDB task can publish the channel mode. */
static bool s_descriptors_valid = false;

/** Manual descriptor indices before filtering for the current layout. Only used by the GDB task. */
static bool s_requested[MAX_RTT_CHAN] = {false};

/** Snapshot read on either core. Only the GDB task publishes changes. */
static _Atomic(rtt_input_t) s_input = RTT_INPUT_OFF;

/** Overflow bytes discarded by the serial task. */
static _Atomic(uint32_t) s_skipped = 0U;

/** Initial terminal output awaiting the first CDC 1 reader. Owned by the GDB task only. */
static uint8_t s_greeting[RTT_IF_WRITE_CHUNK_SIZE] = {0};
/** Number of startup bytes not yet queued for USB. */
static uint32_t s_greeting_len = 0U;
/** Once opened, preserve the existing discard policy on subsequent DTR drops. */
static bool s_reader_seen = false;
/** Channel 0 output lost before the first reader or on a CDC timeout. */
static uint32_t s_up_dropped = 0U;

/**
 * \brief RTT down-channel receive state shared between the serial task and \ref rtt_getchar.
 */
static rtt_recv_state_t s_rtt_recv = {.buf = {0}, .head = 0, .tail = 0, .reset_gen = 0, .backpressure = false};

/**
 * \brief \c true while GDB holds an attached target (\c cur_target != NULL); gates down-channel acceptance.
 */
static volatile bool s_rtt_target_attached = false;

/**********************************************************************************************************************
 * Private Functions Prototypes
 **********************************************************************************************************************/

/**
 * \brief Compute free byte count in \ref s_rtt_recv from a consistent (\a head, \a tail) snapshot.
 *
 * \param[in] head Producer write cursor in \c [0, RTT_DOWN_BUF_SIZE - 1].
 * \param[in] tail Consumer read cursor in \c [0, RTT_DOWN_BUF_SIZE - 1].
 * \return Number of free bytes available (one slot reserved to disambiguate full/empty).
 */
inline static uint32_t recv_bytes_free_from(const uint32_t head, const uint32_t tail);

/**
 * \brief Fence input and account for abandoned data with the receive lock held.
 */
static void rtt_abandon_batch_locked(void);

/**
 * \brief Flush any buffered startup greeting once the first CDC 1 reader opens.
 *
 * \param[in] wait_for_tx When \c true, retry up to \ref RTT_IF_TX_TIMEOUT_MS if the CDC TX FIFO is busy.
 * \return \c true if the greeting was flushed or none was pending; \c false otherwise.
 */
static bool rtt_if_try_flush_greeting(const bool wait_for_tx);

/**********************************************************************************************************************
 * Private Functions
 **********************************************************************************************************************/

inline static uint32_t recv_bytes_free_from(const uint32_t head, const uint32_t tail)
{
    if (tail <= head) {
        return (uint32_t)sizeof(s_rtt_recv.buf) - head + tail - 1U;
    }
    return tail - head - 1U;
}

static void rtt_abandon_batch_locked(void)
{
    s_input = RTT_INPUT_SWITCH;
    s_uncertain += RTT_DOWN_BUF_SIZE - recv_bytes_free_from(s_rtt_recv.head, s_rtt_recv.tail);
    s_batch.count = 0U;
    s_batch.head_write_attempted = false;
}

static bool rtt_if_try_flush_greeting(const bool wait_for_tx)
{
    if ((s_reader_seen) || (!s_rtt_target_attached) || (target_serial_get_dtr() != USB_CDC_DTR_ASSERTED) ||
        (usb_get_config() != USB_CONFIG_STATE_CONFIGURED) || (gdb_serial_get_dtr() != USB_CDC_DTR_ASSERTED)) {
        return false;
    }
    if (s_greeting_len == 0U) {
        s_reader_seen = true;
        return true;
    }

    const uint32_t start_ms = platform_time_ms();
    const uint32_t session = target_serial_get_tx_session();
    while (target_serial_write_to_usb(s_greeting, s_greeting_len, true, false, session) != s_greeting_len) {
        if ((!wait_for_tx) || ((platform_time_ms() - start_ms) >= RTT_IF_TX_TIMEOUT_MS)) {
            return false;
        }
        vTaskDelay(PLATFORM_MS_TO_TICKS(RTT_IF_TX_RETRY_DELAY_MS));
        if ((!s_rtt_target_attached) || (target_serial_get_dtr() != USB_CDC_DTR_ASSERTED) ||
            (usb_get_config() != USB_CONFIG_STATE_CONFIGURED) || (gdb_serial_get_dtr() != USB_CDC_DTR_ASSERTED)) {
            return false;
        }
    }

    s_greeting_len = 0U;
    s_reader_seen = true;
    return true;
}

/**********************************************************************************************************************
 * Public Functions
 **********************************************************************************************************************/

bool miolink_rtt_read(target_s *const target, void *const dest, const target_addr_t src, const size_t len)
{
    const bool failed = target_mem32_read(target, dest, src, len);
    if ((rtt_found) && (src == rtt_cbaddr) && (len == RTT_IF_HEADER_SIZE)) {
        s_header_checked = !failed;
    }
    if (dest == rtt_channel) {
        s_descriptors_valid = !failed;
        if (failed) {
            return true;
        }
        /* A manual index can be an unsupported Up today and the first Down after rediscovery.
         * Keep the selection separate from the effective mask used before BMP advances RdOff. */
        if (!rtt_auto_channel) {
            memcpy(rtt_channel_enabled, s_requested, sizeof(s_requested));
        }
        for (uint32_t i = 1U; i < MAX_RTT_CHAN; i++) {
            if ((i != rtt_num_up_chan) || (rtt_num_down_chan == 0U)) {
                rtt_channel_enabled[i] = false;
            }
        }
    }
    return failed;
}

bool miolink_rtt_write(target_s *const target, const target_addr_t dest, const void *const src, const size_t len)
{
    const bool failed = target_mem32_write(target, dest, src, len);
    if ((s_batch.count != 0U) && (rtt_found) && (rtt_cbaddr != 0U) && (rtt_num_up_chan < MAX_RTT_CHAN) &&
        (rtt_num_down_chan > 0U) && (len == sizeof(uint32_t))) {
        const target_addr_t head_addr =
            rtt_cbaddr + RTT_IF_HEADER_SIZE + (rtt_num_up_chan * sizeof(rtt_channel_s)) + offsetof(rtt_channel_s, head);
        if (dest == head_addr) {
            if (!failed) {
                bool request_poll = false;
                portENTER_CRITICAL();
                if (s_batch.generation == s_rtt_recv.reset_gen) {
                    s_rtt_recv.tail = (s_rtt_recv.tail + s_batch.count) % sizeof(s_rtt_recv.buf);
                    if ((s_rtt_recv.backpressure) &&
                        ((s_input == RTT_INPUT_SKIP) ||
                            (recv_bytes_free_from(s_rtt_recv.head, s_rtt_recv.tail) >= RTT_IF_USB_PACKET_SIZE))) {
                        s_rtt_recv.backpressure = false;
                        request_poll = true;
                    }
                }
                s_batch.head = rtt_channel[rtt_num_up_chan].head;
                s_batch.count = 0U;
                s_batch.head_write_attempted = false;
                portEXIT_CRITICAL();
                if (request_poll) {
                    target_serial_request_usb_rx_poll();
                }
            } else {
                s_batch.head_write_attempted = true;
            }
        }
    }
    return failed;
}

void rtt_if_set_target_attached(const bool attached)
{
    bool changed = false;
    bool was_backpressured = false;

    /* Only the GDB task changes attachment. Drain detached input before accepting a new session. */
    if ((attached) && (!s_rtt_target_attached) && (rtt_if_is_enabled())) {
        (void)target_serial_flush_usb_rx();
    }

    portENTER_CRITICAL();
    if (s_rtt_target_attached != attached) {
        s_reader_seen = false;
        s_greeting_len = 0U;
        s_rtt_target_attached = attached;
        rtt_poll_ms = 0U;
        s_rtt_recv.head = 0U;
        s_rtt_recv.tail = 0U;
        s_rtt_recv.reset_gen++;
        was_backpressured = s_rtt_recv.backpressure;
        s_rtt_recv.backpressure = false;
        if (!attached) {
            rtt_found = false;
            rtt_flag_skip = false;
            rtt_flag_block = false;
        }
        changed = true;
    }
    portEXIT_CRITICAL();

    if ((changed) && ((was_backpressured) || (rtt_if_is_enabled()))) {
        target_serial_request_usb_rx_poll();
    }
}

void rtt_if_reset_buffers(void)
{
    bool was_backpressured = false;

    portENTER_CRITICAL();
    s_rtt_recv.head = 0U;
    s_rtt_recv.tail = 0U;
    s_rtt_recv.reset_gen++;
    was_backpressured = s_rtt_recv.backpressure;
    s_rtt_recv.backpressure = false;
    portEXIT_CRITICAL();

    /* Wake CDC 1 RX polling outside the critical section when clearing a latched stall, so
     * TinyUSB does not remain wedged on full FIFOs when RTT is re-enabled or turned off. */
    if (was_backpressured) {
        target_serial_request_usb_rx_poll();
    }
}

void rtt_if_reset(void)
{
    bool was_backpressured = false;

    portENTER_CRITICAL();
    s_rtt_recv.head = 0U;
    s_rtt_recv.tail = 0U;
    s_rtt_recv.reset_gen++;
    was_backpressured = s_rtt_recv.backpressure;
    s_rtt_recv.backpressure = false;
    rtt_flag_skip = false;
    rtt_flag_block = false;
    portEXIT_CRITICAL();

    /* Wake CDC 1 RX polling outside the critical section when clearing a latched stall, so
     * TinyUSB does not remain wedged on full FIFOs when RTT is re-enabled or turned off. */
    if (was_backpressured) {
        target_serial_request_usb_rx_poll();
    }
}

uint32_t rtt_if_up_dropped(void)
{
    return s_up_dropped;
}

bool miolink_rtt_send(const char *const data, const size_t len)
{
    if ((!rtt_enabled) || (!rtt_found) || (!s_descriptors_valid) || (len == 0U) || (len > RTT_IF_USB_PACKET_SIZE)) {
        return false;
    }

    const uint32_t down = rtt_num_up_chan;
    if ((down >= MAX_RTT_CHAN) || (rtt_num_down_chan == 0U) || (!rtt_channel_enabled[down]) ||
        (rtt_channel[down].head >= rtt_channel[down].buf_size) ||
        (rtt_channel[down].tail >= rtt_channel[down].buf_size)) {
        return false;
    }

    /* The serial task may have sampled free space and started one CDC read outside this lock. */
    portENTER_CRITICAL();
    const uint32_t head = s_rtt_recv.head;
    const bool ready = ((s_rtt_target_attached) && ((s_input == RTT_INPUT_BUFFER) || (s_input == RTT_INPUT_SKIP)) &&
        (recv_bytes_free_from(head, s_rtt_recv.tail) >= (len + RTT_IF_USB_PACKET_SIZE)));
    if (ready) {
        const size_t first = MIN(len, sizeof(s_rtt_recv.buf) - head);
        memcpy(s_rtt_recv.buf + head, data, first);
        memcpy(s_rtt_recv.buf, data + first, len - first);
        s_rtt_recv.head = (head + len) % sizeof(s_rtt_recv.buf);
    }
    portEXIT_CRITICAL();
    return ready;
}

void rtt_if_save_channels(const bool was_auto)
{
    /* During discovery the active route is BUFFER regardless of the mask. Never release old
     * input to a newly selected channel. Repeating the same selection must preserve pending data. */
    const bool changed = ((!rtt_auto_channel) && (memcmp(s_requested, rtt_channel_enabled, sizeof(s_requested)) != 0));
    if (((!rtt_found) || (!s_descriptors_valid)) && ((was_auto != rtt_auto_channel) || (changed))) {
        rtt_if_restart_input();
    }
    if (!rtt_auto_channel) {
        memcpy(s_requested, rtt_channel_enabled, sizeof(s_requested));
    }
}

void rtt_if_restart_input(void)
{
    if (rtt_if_is_enabled()) {
        /* The following publish must flush the CDC FIFO even if the effective route is unchanged. */
        s_input = RTT_INPUT_SWITCH;
    }
}

void rtt_if_publish_rx(void)
{
    /* A successful comparison read followed by loss of rtt_found means BMP saw a different
     * header. Even WrOff and the buffer address can repeat after reinitialisation. */
    if ((s_header_checked) && (!rtt_found) && (s_rtt_target_attached) && (rtt_enabled)) {
        portENTER_CRITICAL();
        rtt_abandon_batch_locked();
        portEXIT_CRITICAL();
    }
    s_header_checked = false;
    if ((!rtt_enabled) || (!rtt_found) || (!s_rtt_target_attached)) {
        s_greeting_len = 0U;
        s_reader_seen = false;
    } else {
        (void)rtt_if_try_flush_greeting(false);
    }

    rtt_input_t next = RTT_INPUT_OFF;
    if (rtt_enabled) {
        next = RTT_INPUT_BUFFER;
        /* An incomplete table (including the first read after discovery) says nothing about
         * a missing Down channel. Keep queued data until a good descriptor is available. */
        if ((rtt_found) && (s_descriptors_valid)) {
            const uint32_t down = rtt_num_up_chan;
            /* MaxNumDownBuffers includes unconfigured slots. One byte is reserved in each live ring. */
            if ((rtt_num_down_chan == 0U) || (down >= MAX_RTT_CHAN) || (!rtt_channel_enabled[down]) ||
                (rtt_channel[down].buf_addr == 0U) || (rtt_channel[down].buf_size < 2U)) {
                next = RTT_INPUT_DRAIN;
            } else if ((rtt_channel[down].flag & RTT_IF_MODE_MASK) == RTT_IF_MODE_NO_BLOCK_SKIP) {
                next = RTT_INPUT_SKIP;
            }
        }
    }
    const rtt_input_t prev = s_input;
    if (next == prev) {
        return;
    }
    /* Invalidate deferred reads before flushing. A full local ring can leave a suffix in TinyUSB. */
    const bool switching = ((next == RTT_INPUT_OFF) || (prev == RTT_INPUT_OFF) || (prev == RTT_INPUT_SWITCH) ||
        (next == RTT_INPUT_DRAIN) || (prev == RTT_INPUT_DRAIN));
    portENTER_CRITICAL();
    if (switching) {
        s_rtt_recv.head = 0U;
        s_rtt_recv.tail = 0U;
        s_rtt_recv.reset_gen++;
        s_rtt_recv.backpressure = false;
    }
    s_input = switching ? RTT_INPUT_SWITCH : next;
    portEXIT_CRITICAL();
    if (switching) {
        /* One USB task operation bounds the discard. On failure the next read retries it first. */
        (void)target_serial_flush_usb_rx();
        s_input = next;
    }
    target_serial_request_usb_rx_poll();
}

bool rtt_if_is_enabled(void)
{
    return s_input != RTT_INPUT_OFF;
}

bool rtt_if_accepts_read(const uint32_t generation)
{
    portENTER_CRITICAL();
    const bool current =
        ((s_input != RTT_INPUT_OFF) && (s_input != RTT_INPUT_SWITCH) && (generation == s_rtt_recv.reset_gen));
    portEXIT_CRITICAL();
    return current;
}

uint32_t rtt_if_uncertain_bytes(void)
{
    return s_uncertain;
}

uint32_t rtt_if_skipped_bytes(void)
{
    return s_skipped;
}

bool rtt_if_can_accept_rx(void)
{
    portENTER_CRITICAL();
    __dmb();
    const bool accept = ((!s_rtt_target_attached) || (!s_rtt_recv.backpressure) || (s_input == RTT_INPUT_SKIP) ||
        (s_input == RTT_INPUT_DRAIN));
    portEXIT_CRITICAL();
    return accept;
}

void rtt_serial_receive_callback(void)
{
    char usb_buf[RTT_IF_USB_PACKET_SIZE] = {0};

    while (true) {
        portENTER_CRITICAL();
        const rtt_input_t input = s_input;
        const bool drain = ((!s_rtt_target_attached) || (input == RTT_INPUT_DRAIN));
        const uint32_t gen_snap = s_rtt_recv.reset_gen;
        const uint32_t room = recv_bytes_free_from(s_rtt_recv.head, s_rtt_recv.tail);
        const bool stalled = ((!drain) && (room == 0U) && (input == RTT_INPUT_BUFFER));
        s_rtt_recv.backpressure = stalled;
        portEXIT_CRITICAL();

        if ((input == RTT_INPUT_OFF) || (input == RTT_INPUT_SWITCH) || (stalled)) {
            break;
        }
        const uint32_t want = ((!drain) && (room > 0U)) ? MIN(room, (uint32_t)sizeof(usb_buf)) : sizeof(usb_buf);
        const uint32_t len = target_serial_read((uint8_t *)usb_buf, want, true, gen_snap);
        if (len == 0U) {
            break;
        }
        if (drain) {
            continue;
        }

        uint32_t dropped = 0U;
        portENTER_CRITICAL();
        __dmb();
        const rtt_input_t cur_input = s_input;
        /* Re-validate generation under the lock so a reset + refill ABA drops stale read bytes. */
        if (((cur_input == RTT_INPUT_BUFFER) || (cur_input == RTT_INPUT_SKIP)) && (s_rtt_target_attached) &&
            (s_rtt_recv.reset_gen == gen_snap)) {
            const uint32_t free_room = recv_bytes_free_from(s_rtt_recv.head, s_rtt_recv.tail);
            const uint32_t store = MIN(len, free_room);
            if (store > 0U) {
                uint32_t head = s_rtt_recv.head;
                for (uint32_t i = 0; i < store; i++) {
                    s_rtt_recv.buf[head] = usb_buf[i];
                    head++;
                    if (head >= sizeof(s_rtt_recv.buf)) {
                        head = 0U;
                    }
                }
                __dmb();
                s_rtt_recv.head = head;
            }
            /* A SKIP read may complete after a new poll changes the policy to BUFFER. Its
             * bytes have already left the FIFO, so account the loss against the original read. */
            if ((store < len) && (input == RTT_INPUT_SKIP)) {
                dropped = len - store;
            }
        }
        portEXIT_CRITICAL();
        __dmb();

        if (dropped > 0U) {
            /* Single writer, no read-modify-write helper required on Cortex-M0+. */
            s_skipped = s_skipped + dropped;
        }
    }
}

/**
 * \brief Stage a down byte for BMP without releasing the slot before the WrOff update succeeds.
 *
 * \param[in] channel Down channel number, relative to the start of the down descriptors.
 * \return Byte value or -1 if no more data can be provided in this batch.
 */
int32_t rtt_getchar(const uint32_t channel)
{
    if (channel != 0U) {
        return -1;
    }
    int32_t value = -1;
    portENTER_CRITICAL();
    const uint32_t cursor = (s_rtt_recv.tail + s_batch.count) % sizeof(s_rtt_recv.buf);
    if ((s_batch.generation == s_rtt_recv.reset_gen) && (cursor != s_rtt_recv.head)) {
        value = (uint8_t)s_rtt_recv.buf[cursor];
        s_batch.count++;
    }
    portEXIT_CRITICAL();
    return value;
}

/**
 * \brief Reconcile the previous batch against the freshly read target descriptor before the next BMP transfer.
 *
 * \param[in] channel Down channel number, relative to the start of the down descriptors.
 * \return True if there are no bytes ready or the target ring is full.
 */
bool rtt_nodata(const uint32_t channel)
{
    if ((channel != 0U) || (rtt_num_up_chan >= MAX_RTT_CHAN)) {
        return true;
    }
    const rtt_channel_s *const down = &rtt_channel[rtt_num_up_chan];
    const bool valid = ((down->buf_addr != 0U) && (down->buf_size > 1U) && (down->head < down->buf_size) &&
        (down->tail < down->buf_size));
    const bool full = ((valid) && (((down->head + 1U) % down->buf_size) == down->tail));
    bool request_poll = false;
    bool empty = false;

    /* Only the probe writes WrOff. Unexpected movement or a different ring invalidates queued input,
     * except when the new offset confirms a write whose acknowledgement was lost. */
    portENTER_CRITICAL();
    const bool known = ((s_batch.cbaddr != 0U) && (s_batch.generation == s_rtt_recv.reset_gen));
    const bool same = ((s_batch.cbaddr == rtt_cbaddr) && (s_batch.index == rtt_num_up_chan) &&
        (s_batch.address == down->buf_addr) && (s_batch.size == down->buf_size));
    bool replaced = (known) && (!same);
    if ((known) && (same) && (s_batch.head != down->head)) {
        const uint32_t remaining = s_batch.size - s_batch.head;
        const uint32_t expected =
            (s_batch.count < remaining) ? (s_batch.head + s_batch.count) : (s_batch.count - remaining);
        if ((s_batch.head_write_attempted) && (s_batch.count != 0U) && (down->head == expected)) {
            s_rtt_recv.tail = (s_rtt_recv.tail + s_batch.count) % sizeof(s_rtt_recv.buf);
        } else {
            replaced = true;
        }
    }
    if (replaced) {
        /* No suffix of a command for the previous terminal may reach the new one. Fence the
         * producer before leaving the lock. The route transition also drains TinyUSB OUT. */
        rtt_abandon_batch_locked();
        portEXIT_CRITICAL();
        rtt_if_publish_rx();
        return true;
    }
    s_batch.generation = s_rtt_recv.reset_gen;
    s_batch.cbaddr = rtt_cbaddr;
    s_batch.index = rtt_num_up_chan;
    s_batch.address = down->buf_addr;
    s_batch.size = down->buf_size;
    s_batch.head = down->head;
    s_batch.count = 0U;
    s_batch.head_write_attempted = false;
    empty = (s_rtt_recv.head == s_rtt_recv.tail);
    if ((s_rtt_recv.backpressure) &&
        ((s_input == RTT_INPUT_SKIP) ||
            (recv_bytes_free_from(s_rtt_recv.head, s_rtt_recv.tail) >= RTT_IF_USB_PACKET_SIZE))) {
        s_rtt_recv.backpressure = false;
        request_poll = true;
    }
    portEXIT_CRITICAL();
    if (request_poll) {
        target_serial_request_usb_rx_poll();
    }
    const bool usable = ((down->buf_addr != 0U) && (down->buf_size > 1U));
    return (empty) || (full) || (!usable);
}

/**
 * \brief Forward RTT target->host bytes over the USB serial CDC, in \ref RTT_IF_WRITE_CHUNK_SIZE chunks.
 *
 * \param[in] channel RTT channel index (only \c 0 is implemented).
 * \param[in] buf     Source buffer.
 * \param[in] len     Number of bytes to send.
 * \return Number of bytes accepted (\a len on success, or partial count if USB stayed full
 *         for \ref RTT_IF_TX_TIMEOUT_MS milliseconds).
 */
uint32_t rtt_write(const uint32_t channel, const char *buf, uint32_t len)
{
    /* only support writing to up channel 0 */
    if (channel != 0U) {
        return len;
    }

    /* BMP advances the target tail before calling us. Save a bounded startup banner without
     * holding the target or stopping down-channel polling while the terminal is closed. If the
     * first reader opened since the previous rtt_if_publish_rx(), flush the greeting first so new
     * live output is never dropped behind a full s_greeting buffer. */
    const uint32_t session = target_serial_get_tx_session();
    if ((!s_reader_seen) && (len != 0U) && (s_rtt_target_attached)) {
        if (!rtt_if_try_flush_greeting(true)) {
            const uint32_t take = MIN((uint32_t)sizeof(s_greeting) - s_greeting_len, len);
            memcpy(s_greeting + s_greeting_len, buf, take);
            s_greeting_len += take;
            s_up_dropped += len - take;
            return take;
        }
    }

    if ((len != 0) && (usb_get_config() == USB_CONFIG_STATE_CONFIGURED) &&
        (gdb_serial_get_dtr() == USB_CDC_DTR_ASSERTED) && (target_serial_get_dtr() == USB_CDC_DTR_ASSERTED)) {
        for (uint32_t pos = 0; pos < len; pos += RTT_IF_WRITE_CHUNK_SIZE) {
            uint32_t plen = MIN(RTT_IF_WRITE_CHUNK_SIZE, len - pos);
            /* TinyUSB only starts a transfer once the CDC FIFO holds a full packet, so a trailing
             * short chunk has to be flushed explicitly or it sits in the FIFO until the next
             * write. Full chunks are handed over by that same threshold, so only the last one
             * needs the flush. */
            const bool flush = ((pos + plen) >= len);
            uint32_t start_ms = platform_time_ms();
            while (target_serial_write_to_usb((const uint8_t *)(buf + pos), plen, flush, false, session) != plen) {
                if (platform_time_ms() - start_ms >= RTT_IF_TX_TIMEOUT_MS) {
                    if (pos > 0U) {
                        (void)target_serial_write_to_usb((const uint8_t *)buf, 0U, true, false, session);
                    }
                    s_up_dropped += len - pos;
                    return pos;
                }
                vTaskDelay(PLATFORM_MS_TO_TICKS(RTT_IF_TX_RETRY_DELAY_MS));
            }
        }
    }
    return len;
}
