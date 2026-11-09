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
#include "gdb_if_ex.h"

/**********************************************************************************************************************
 * Private Definitions
 **********************************************************************************************************************/

#if !defined(CONFIG_SWO_DECODE_BUFFER_SIZE)
#error "CONFIG_SWO_DECODE_BUFFER_SIZE must be defined by the build system"
#endif

/* The decoder only runs when the whole staging buffer fits into the CDC TX FIFO; a buffer larger
 * than the FIFO could therefore never be flushed and decoding would stall forever. */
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
#define SWO_PKT_EXT_MASK          (0x0BU) /**< Extension packet header mask ... */
#define SWO_PKT_EXT_VALUE         (0x08U) /**< ... and value (bits [3:0] = 1x00). */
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
    uint32_t decode_mask;                       /**< Bitmask of ITM stimulus ports being forwarded. */
    uint32_t pkt_len;                           /**< Remaining payload bytes of the current packet. */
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
 * \param[in] header Header byte.
 */
static void traceswo_decode_header(uint8_t header);

/**
 * \brief Append one decoded payload byte, forwarding a full staging buffer to the CDC.
 *
 * \param[in] ch         Payload byte.
 * \param[in] have_space \c false drops the buffer instead of forwarding it (framing stays in sync).
 */
static void traceswo_decode_emit(uint8_t ch, bool have_space);

/**********************************************************************************************************************
 * Private Functions
 **********************************************************************************************************************/

static void traceswo_decode_header(const uint8_t header)
{
    swo_decoder.pkt_len = 0;
    swo_decoder.continuation = false;
    swo_decoder.print = false;

    if (header == SWO_PKT_SYNC_BYTE) {
        swo_decoder.in_sync = true;
        return;
    }
    if (header == SWO_PKT_OVERFLOW) {
        return;
    }

    const uint32_t size_bits = header & SWO_PKT_SOURCE_SIZE_MASK;
    if (size_bits != 0U) {
        /* Instrumentation (SWIT) or hardware (DWT) source packet: 1, 2 or 4 payload bytes. */
        swo_decoder.pkt_len = (size_bits == 3U) ? 4U : size_bits;
        if ((header & SWO_PKT_SOURCE_HW_BIT) == 0U) {
            const uint32_t port = header >> SWO_PKT_SOURCE_PORT_SHIFT;
            swo_decoder.print = ((swo_decoder.decode_mask & (1UL << port)) != 0UL);
        }
        return;
    }

    if ((header & SWO_PKT_LTS_MASK) == 0U) {
        /* Local timestamp: LTS2 is a single byte; LTS1 (bit 7 set) carries continuation bytes. */
        if ((header & SWO_PKT_CONTINUATION_BIT) != 0U) {
            swo_decoder.pkt_len = SWO_PKT_CONTINUATION_MAX;
            swo_decoder.continuation = true;
        }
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
        }
        return;
    }

    /* Reserved header: skip the byte and resynchronise on the next one. */
}

static void traceswo_decode_emit(const uint8_t ch, const bool have_space)
{
    swo_decoder.buf[swo_decoder.buf_len++] = ch;

    if (swo_decoder.buf_len == sizeof(swo_decoder.buf)) {
        if (have_space) {
            target_serial_send_to_usb(swo_decoder.buf, swo_decoder.buf_len, false, true);
        } else {
            swo_decoder.dropped_bytes += swo_decoder.buf_len;
        }
        swo_decoder.buf_len = 0;
    }
}

/**********************************************************************************************************************
 * Public Functions
 **********************************************************************************************************************/

bool traceswo_decode(const void *buf, const size_t len, const bool flush, const bool drop_if_no_space)
{
    const uint8_t *const data = (const uint8_t *)buf;

    /* Without room for a full staging buffer the output cannot be forwarded. A caller that may
     * not drop gets a retry; a caller that may drop still has the bytes parsed, so the packet
     * framing stays in sync and only the decoded payload is lost. */
    const bool have_space = (target_serial_get_available() >= sizeof(swo_decoder.buf));
    if ((!have_space) && (!drop_if_no_space)) {
        return false;
    }

    for (size_t i = 0; i < len; i++) {
        const uint8_t ch = data[i];

        if (swo_decoder.in_sync) {
            if (ch == SWO_PKT_SYNC_END) {
                swo_decoder.in_sync = false;
            } else if (ch != SWO_PKT_SYNC_BYTE) {
                /* Malformed sync: treat this byte as the next header. */
                swo_decoder.in_sync = false;
                traceswo_decode_header(ch);
            }
            continue;
        }

        if (swo_decoder.pkt_len == 0U) {
            traceswo_decode_header(ch);
            continue;
        }

        if (swo_decoder.print) {
            traceswo_decode_emit(ch, have_space);
        }

        swo_decoder.pkt_len--;
        if ((swo_decoder.continuation) && ((ch & SWO_PKT_CONTINUATION_BIT) == 0U)) {
            swo_decoder.pkt_len = 0;
        }
    }

    if (flush) {
        if ((usb_get_config() == USB_CONFIG_STATE_CONFIGURED) && (target_serial_get_dtr() == USB_CDC_DTR_ASSERTED)) {
            if (have_space) {
                target_serial_send_to_usb(swo_decoder.buf, swo_decoder.buf_len, flush, true);
            } else {
                swo_decoder.dropped_bytes += swo_decoder.buf_len;
            }
        }
        swo_decoder.buf_len = 0;
    }

    return true;
}

void traceswo_decode_reset(void)
{
    swo_decoder.buf_len = 0;
    swo_decoder.pkt_len = 0;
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
