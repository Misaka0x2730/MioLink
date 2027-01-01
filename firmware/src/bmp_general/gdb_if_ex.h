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

#ifndef MIOLINK_GDB_IF_EX_H
#define MIOLINK_GDB_IF_EX_H

/**********************************************************************************************************************
 * Public Includes
 **********************************************************************************************************************/

#include "usb_cdc.h"

#include <stdbool.h>

/**********************************************************************************************************************
 * Public Functions Prototypes
 **********************************************************************************************************************/

/**
 * \brief GDB CDC: query whether the host has asserted DTR.
 *
 * Local extension to the upstream Black Magic \c gdb_if.h interface; implemented
 * alongside \c gdb_if_putchar / \c gdb_if_getchar in \c gdb_if.c.
 *
 * \return \ref USB_CDC_DTR_ASSERTED when DTR is active (port "open" from the host perspective),
 *         \ref USB_CDC_DTR_DEASSERTED otherwise.
 */
bool gdb_serial_get_dtr(void);

/**
 * \brief Core 0 USB callback: drain incoming GDB CDC bytes into the SPSC ring for Core 1.
 */
void gdb_if_usb_rx_cb(void);

/**
 * \brief Core 0 USB callback: continue draining the outbound GDB SPSC ring after an IN packet completes.
 */
void gdb_if_usb_tx_complete_cb(void);

/**
 * \brief Core 0 USB callback: handle CDC 0 line-state / unmount transitions for the GDB SPSC bridge.
 *
 * \param[in] dtr Current DTR state (\c true when asserted).
 */
void gdb_if_usb_line_state_cb(bool dtr);

/**
 * \brief Query from Core 1 whether a CDC 0 DTR-drop disconnect edge is pending acknowledgment.
 *
 * \param[out] drop_seq_out Optional destination receiving the current \c s_dtr_drop_seq sequence number.
 * \return \c true if Core 0 observed at least one unacknowledged disconnect edge; \c false otherwise.
 */
bool gdb_if_has_pending_disconnect(uint32_t *drop_seq_out);

/**
 * \brief Acknowledge from Core 1 that target detach / noack cleanup for \a drop_seq completed.
 *
 * Drains stale bytes from the GDB RX SPSC ring, advances the seen-sequence watermark, and unblocks
 * Core 0 USB RX pumping if no newer disconnect edge arrived concurrently.
 *
 * \param[in] drop_seq Sequence token previously obtained from \ref gdb_if_has_pending_disconnect.
 */
void gdb_if_ack_disconnect(uint32_t drop_seq);

#endif /* MIOLINK_GDB_IF_EX_H */
