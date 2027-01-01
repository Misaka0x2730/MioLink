/*
 * This file was originally part of Black Magic Debug project.
 *
 * Modified for MioLink project.
 *
 * Modified by Dmitry Rezvanov <dmitry.rezvanov@yandex.ru>
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.     See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.     If not, see <http://www.gnu.org/licenses/>.
 */

/* Print decoded swo stream on the usb serial */

/**********************************************************************************************************************
 * Private Includes
 **********************************************************************************************************************/

#include "general.h"

#include "tusb_config.h"

#include "swo.h"
#include "usb.h"
#include "target_serial.h"

/**********************************************************************************************************************
 * Private Definitions
 **********************************************************************************************************************/

#if !defined(CONFIG_SWO_DECODE_BUFFER_SIZE)
#error "CONFIG_SWO_DECODE_BUFFER_SIZE must be defined by the build system"
#endif

/* The decoder only runs when the whole staging buffer fits into the CDC TX FIFO and can hold
 * at least one full SWO DMA slot; check both bounds at compile time. */
_Static_assert(
    CONFIG_SWO_DECODE_BUFFER_SIZE >= 256U, "CONFIG_SWO_DECODE_BUFFER_SIZE must hold at least one 256-byte SWO slot");
_Static_assert(CONFIG_SWO_DECODE_BUFFER_SIZE <= CFG_TUD_CDC_TX_BUFSIZE,
    "CONFIG_SWO_DECODE_BUFFER_SIZE must not exceed CFG_TUD_CDC_TX_BUFSIZE");

/* ITM/DWT packet protocol (ARMv7-M ARM, appendix D4 "Debug ITM and DWT Packet Protocol"). */
#define SWO_PKT_SYNC_BYTE         (0x00U) /**< Synchronisation packet: at least five 0x00 then 0x80. */
#define SWO_PKT_SYNC_END          (0x80U) /**< Last byte of a synchronisation packet. */
#define SWO_PKT_OVERFLOW          (0x70U) /**< Overflow packet, one byte. */
#define SWO_PKT_GTS1              (0x94U) /**< Global timestamp 1 header. */
#define SWO_PKT_GTS2              (0xB4U) /**< Global timestamp 2 header. */
#define SWO_PKT_CONTINUATION_BIT  (0x80U) /**< Set in a header or payload byte when another byte follows. */
#define SWO_PKT_SOURCE_SIZE_MASK  (0x03U) /**< Source packet payload-size field. */
#define SWO_PKT_SOURCE_HW_BIT     (0x04U) /**< Source packet: 1 = hardware (DWT), 0 = instrumentation (ITM). */
#define SWO_PKT_SOURCE_PORT_SHIFT (3U)    /**< Source packet: stimulus port / discriminator shift. */
#define SWO_PKT_LTS_MASK          (0x0FU) /**< Local-timestamp headers have the low nibble clear. */
#define SWO_PKT_LTS1_MASK         (0xCFU) /**< LTS1 header mask: 0b11TC_0000 (0xC0, 0xD0, 0xE0, 0xF0). */
#define SWO_PKT_LTS1_VALUE        (0xC0U) /**< LTS1 header pattern after masking. */
#define SWO_PKT_EXT_MASK          (0x0BU) /**< Extension packet header mask ... */
#define SWO_PKT_EXT_VALUE         (0x08U) /**< ... and value (bits [3:0] = 1x00). */
#define SWO_PKT_EXT_SRC_BIT       (0x04U) /**< Extension packet SH bit: 0 = ITM page extension, 1 = hardware. */
#define SWO_PKT_EXT_PAGE_SHIFT    (4U)    /**< ITM extension packet EX[2:0] bit position (bits [6:4]). */
#define SWO_PKT_EXT_PAGE_MASK     (0x07U) /**< ITM extension packet EX[2:0] field mask. */
#define SWO_PKT_CONTINUATION_MAX  (6U)    /**< Longest continuation-coded payload (GTS2) in bytes. */

/**********************************************************************************************************************
 * Private Types
 **********************************************************************************************************************/

/**
 * \brief State of the ITM/SWO decoder shared across \c traceswo_decode invocations.
 *
 * A packet may be split across two UART RX buffers, so the framing state persists between calls.
 */
typedef struct {
    uint8_t buf[CONFIG_SWO_DECODE_BUFFER_SIZE]; /**< Decoded ITM payload bytes pending USB forwarding. */
    uint32_t buf_len;                           /**< Number of valid bytes currently in \c buf. */
    uint32_t tx_session;                        /**< CDC 1 session that owns the buffered payload. */
    volatile uint32_t decode_mask;              /**< Bitmask of ITM stimulus ports being forwarded. */
    uint32_t pkt_len;                           /**< Remaining payload bytes of the current packet. */
    uint8_t stimulus_page;                      /**< Active ITM stimulus port page (EX[2:0]); 0 = ports 0..31. */
    volatile uint32_t dropped_bytes;            /**< Decoded bytes discarded for lack of CDC room, since boot. */
    bool continuation;                          /**< Payload is continuation-coded (ends on a byte with bit 7 clear). */
    bool print;                                 /**< Current packet is an enabled-port SWIT packet. */
    bool in_sync;                               /**< Inside a synchronisation packet, waiting for 0x80. */
} swo_decoder_s;

/**********************************************************************************************************************
 * Private Data
 **********************************************************************************************************************/

static swo_decoder_s swo_decoder = {.decode_mask = 1U}; /**< Persistent ITM/SWO decoder state. */

/**********************************************************************************************************************
 * Private Functions Prototypes
 **********************************************************************************************************************/

/**
 * \brief Classify a packet header byte and arm the payload state for it.
 *
 * \param[in] header    Header byte.
 * \param[in] port_open True if this CDC reader can receive the entire packet.
 */
static void traceswo_decode_header(uint8_t header, bool port_open);

/**
 * \brief Flush the decoded ITM staging buffer to the target-serial CDC when the port is open.
 *
 * \param[in] flush            Force USB CDC flush after writing.
 * \param[in] port_open        \c true when USB is configured and CDC DTR is asserted.
 * \param[in] drop_if_no_space \c true to discard buffered bytes if CDC TX FIFO is full.
 * \return \c true if flushed or discarded; \c false if kept buffered under back-pressure.
 */
static bool traceswo_decode_flush_buf(bool flush, bool port_open, bool drop_if_no_space);

/**
 * \brief Append one decoded payload byte, forwarding a full staging buffer to the CDC.
 *
 * \param[in] ch               Payload byte.
 * \param[in] port_open        \c true when USB is configured and CDC DTR is asserted.
 * \param[in] drop_if_no_space \c true to discard buffered bytes if CDC TX FIFO is full.
 */
static void traceswo_decode_emit(uint8_t ch, bool port_open, bool drop_if_no_space);

/**********************************************************************************************************************
 * Private Functions
 **********************************************************************************************************************/

static void traceswo_decode_header(const uint8_t header, const bool port_open)
{
    swo_decoder.pkt_len = 0;
    swo_decoder.continuation = false;
    swo_decoder.print = false;

    if (header == SWO_PKT_SYNC_BYTE) {
        swo_decoder.in_sync = true;
        swo_decoder.stimulus_page = 0U;
        return;
    }
    if (header == SWO_PKT_OVERFLOW) {
        return;
    }

    const uint32_t size_bits = header & SWO_PKT_SOURCE_SIZE_MASK;
    if (size_bits != 0U) {
        /* Instrumentation (SWIT) or hardware (DWT) source packet: 1, 2 or 4 payload bytes. */
        swo_decoder.pkt_len = (size_bits == 3U) ? 4U : size_bits;
        if ((port_open) && ((header & SWO_PKT_SOURCE_HW_BIT) == 0U)) {
            const uint32_t port = header >> SWO_PKT_SOURCE_PORT_SHIFT;
            /* ARMv7-M D4.2.4: ITM page extension (EX[2:0]) stays active until changed or resynchronised. */
            swo_decoder.print =
                ((swo_decoder.stimulus_page == 0U) && ((swo_decoder.decode_mask & (1UL << port)) != 0UL));
        }
        return;
    }

    if ((header & SWO_PKT_LTS1_MASK) == SWO_PKT_LTS1_VALUE) {
        swo_decoder.pkt_len = SWO_PKT_CONTINUATION_MAX;
        swo_decoder.continuation = true;
        return;
    }

    if (((header & SWO_PKT_LTS_MASK) == 0U) && ((header & SWO_PKT_CONTINUATION_BIT) == 0U)) {
        /* Single-byte LTS2 (0x10..0x60). */
        return;
    }

    if ((header == SWO_PKT_GTS1) || (header == SWO_PKT_GTS2)) {
        swo_decoder.pkt_len = SWO_PKT_CONTINUATION_MAX;
        swo_decoder.continuation = true;
        return;
    }

    if ((header & SWO_PKT_EXT_MASK) == SWO_PKT_EXT_VALUE) {
        if ((header & SWO_PKT_CONTINUATION_BIT) != 0U) {
            swo_decoder.pkt_len = SWO_PKT_CONTINUATION_MAX;
            swo_decoder.continuation = true;
        } else if ((header & SWO_PKT_EXT_SRC_BIT) == 0U) {
            swo_decoder.stimulus_page = (uint8_t)((header >> SWO_PKT_EXT_PAGE_SHIFT) & SWO_PKT_EXT_PAGE_MASK);
        }
        return;
    }

    /* Reserved header: skip the byte and resynchronise on the next one. */
}

static bool traceswo_decode_flush_buf(const bool flush, const bool port_open, const bool drop_if_no_space)
{
    if (swo_decoder.buf_len == 0U) {
        if ((flush) && (port_open)) {
            (void)target_serial_send_to_usb(swo_decoder.buf, 0U, true, false);
        }
        return true;
    }

    if (port_open) {
        /* A full DMA slot may contain only filtered packets. If this pre-drain empties staging,
         * the idle handler will see no pending output and cannot kick a short CDC packet later. */
        const bool kick = ((flush) || (swo_decoder.buf_len < CFG_TUD_CDC_EP_BUFSIZE));
        const uint32_t written = target_serial_write_to_usb(
            swo_decoder.buf, swo_decoder.buf_len, kick, drop_if_no_space, swo_decoder.tx_session);
        if (written < swo_decoder.buf_len) {
            if (!drop_if_no_space) {
                return false;
            }
            swo_decoder.dropped_bytes += (swo_decoder.buf_len - written);
        }
    }
    swo_decoder.buf_len = 0U;
    return true;
}

static void traceswo_decode_emit(const uint8_t ch, const bool port_open, const bool drop_if_no_space)
{
    if (swo_decoder.buf_len == sizeof(swo_decoder.buf)) {
        if (!traceswo_decode_flush_buf(false, port_open, drop_if_no_space)) {
            if (!drop_if_no_space) {
                /* Cannot hold more bytes when CDC TX FIFO was claimed concurrently; account loss explicitly. */
                swo_decoder.dropped_bytes++;
                return;
            }
            (void)traceswo_decode_flush_buf(false, port_open, true);
        }
    }

    swo_decoder.buf[swo_decoder.buf_len++] = ch;

    if (swo_decoder.buf_len == sizeof(swo_decoder.buf)) {
        (void)traceswo_decode_flush_buf(false, port_open, drop_if_no_space);
    }
}

/**********************************************************************************************************************
 * Public Functions
 **********************************************************************************************************************/

bool traceswo_decode(const void *buf, const size_t len, const bool flush, const bool drop_if_no_space)
{
    const uint8_t *const data = (const uint8_t *)buf;
    const uint32_t session = target_serial_get_tx_session();
    const bool port_open = ((usb_get_config() == USB_CONFIG_STATE_CONFIGURED) &&
        (target_serial_get_dtr() == USB_CDC_DTR_ASSERTED) && (traceswo_decode_session_is_current(session)));
    if ((!port_open) || (session != swo_decoder.tx_session)) {
        /* Preserve packet framing across a terminal close, but never replay a previous reader's payload. */
        swo_decoder.buf_len = 0U;
        swo_decoder.print = false;
        swo_decoder.tx_session = session;
    }

    if (len > 0U) {
        /* If existing buffered bytes plus this frame could reach the staging capacity, flush the
         * existing staging buffer first BEFORE mutating packet state on the new frame. */
        if (((swo_decoder.buf_len + len) >= sizeof(swo_decoder.buf)) &&
            (traceswo_decode_flush_buf(false, port_open, drop_if_no_space) == false)) {
            return false;
        }

        /* Only query CDC FIFO headroom when this call can actually flush to USB (either on an explicit
         * end-of-frame flush or when the newly decoded bytes can fill the staging buffer). Skipping the
         * synchronous USB check while bytes stay in the local staging buffer avoids per-slot cross-core
         * round-trips and prevents false stalls when CONFIG_SWO_DECODE_BUFFER_SIZE == CFG_TUD_CDC_TX_BUFSIZE. */
        size_t worst_case_bytes = (swo_decoder.buf_len + len);
        const bool may_write_usb = ((flush) || (worst_case_bytes >= sizeof(swo_decoder.buf)));
        if ((port_open) && (!drop_if_no_space) && (may_write_usb)) {
            uint32_t avail = target_serial_get_available();
            if ((avail < worst_case_bytes) && (swo_decoder.buf_len > 0U)) {
                /* Drain the already-buffered staging bytes first if the FIFO can take them so
                 * worst_case_bytes drops to len instead of demanding an almost-empty CDC FIFO. */
                if (traceswo_decode_flush_buf(false, port_open, false)) {
                    worst_case_bytes = (swo_decoder.buf_len + len);
                    avail = target_serial_get_available();
                }
            }
            if (avail < worst_case_bytes) {
                (void)target_serial_send_to_usb(swo_decoder.buf, 0U, true, false);
                if (target_serial_get_available() < worst_case_bytes) {
                    return false;
                }
            }
        }

        for (size_t i = 0; i < len; i++) {
            const uint8_t ch = data[i];

            if (swo_decoder.in_sync) {
                if (ch == SWO_PKT_SYNC_END) {
                    swo_decoder.in_sync = false;
                } else if (ch != SWO_PKT_SYNC_BYTE) {
                    /* Malformed sync: treat this byte as the next header. */
                    swo_decoder.in_sync = false;
                    traceswo_decode_header(ch, port_open);
                }
                continue;
            }

            if (swo_decoder.pkt_len == 0U) {
                traceswo_decode_header(ch, port_open);
                continue;
            }

            if ((swo_decoder.print) && (port_open)) {
                traceswo_decode_emit(ch, port_open, drop_if_no_space);
            }

            swo_decoder.pkt_len--;
            if ((swo_decoder.continuation) && ((ch & SWO_PKT_CONTINUATION_BIT) == 0U)) {
                swo_decoder.pkt_len = 0;
            }
        }
    }

    if (flush) {
        if ((traceswo_decode_flush_buf(true, port_open, drop_if_no_space) == false) &&
            (swo_decoder.buf_len >= sizeof(swo_decoder.buf))) {
            /* Only fall back to partial/drop flush when the staging buffer itself is completely full. */
            (void)traceswo_decode_flush_buf(true, port_open, true);
        }
    }

    return true;
}

bool traceswo_decode_has_pending(void)
{
    return (swo_decoder.buf_len > 0U);
}

void traceswo_decode_reset(void)
{
    swo_decoder.buf_len = 0;
    swo_decoder.pkt_len = 0;
    swo_decoder.stimulus_page = 0U;
    swo_decoder.continuation = false;
    swo_decoder.print = false;
    swo_decoder.in_sync = false;
}

uint32_t traceswo_decode_get_dropped(void)
{
    return swo_decoder.dropped_bytes;
}

void traceswo_setmask(uint32_t mask)
{
    swo_decoder.decode_mask = mask;
}
