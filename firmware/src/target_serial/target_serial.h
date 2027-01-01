/*
 * This file was originally part of Black Magic Debug project.
 *
 * Modified for MioLink project.
 *
 * Copyright (C) 2022 1BitSquared <info@1bitsquared.com>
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

#ifndef MIOLINK_TARGET_SERIAL_H
#define MIOLINK_TARGET_SERIAL_H

/**********************************************************************************************************************
 * Public Includes
 **********************************************************************************************************************/

#include "hardware/uart.h"

#include "usb_cdc.h"
#include "uart_bridge.h"

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

/**********************************************************************************************************************
 * Public Types
 **********************************************************************************************************************/

/**
 * \brief Callback invoked when CDC 1 TX FIFO space frees up or back-pressure clears on close/unmount.
 */
typedef void (*target_serial_tx_unblock_cb_t)(void);

/**********************************************************************************************************************
 * Public Functions Prototypes
 **********************************************************************************************************************/

/**
 * \brief Target-serial CDC: host DTR asserted.
 *
 * \return \ref USB_CDC_DTR_ASSERTED when DTR is active (port "open" from the host perspective),
 *         \ref USB_CDC_DTR_DEASSERTED otherwise.
 */
bool target_serial_get_dtr(void);

/**
 * \brief Refresh activity/error LEDs from UART / USB serial state.
 */
void target_serial_update_led(void);

/**
 * \brief Free space in the target-serial USB CDC IN FIFO available for \ref target_serial_send_to_usb.
 *
 * Reports how many bytes can currently be enqueued for transmission from the probe to the host
 * over the target-serial CDC IN endpoint; it does \b not describe RX/host-to-target buffering.
 *
 * \return Number of bytes the caller may write before the CDC IN FIFO is full.
 */
uint32_t target_serial_get_available(void);

/**
 * \brief Read CDC 1 OUT bytes only if the consumer is still current on the USB task.
 *
 * \param[out] data        Destination buffer.
 * \param[in]  buffer_size Capacity of \a data in bytes.
 * \param[in]  for_rtt     True for the RTT proxy, false for UART TX.
 * \param[in]  generation  RTT generation captured before deciding to read, ignored for UART.
 * \return Bytes copied, zero if the route changed or the read failed.
 */
uint32_t target_serial_read(uint8_t *data, uint32_t buffer_size, bool for_rtt, uint32_t generation);

/**
 * \brief Enqueue payload to the target-serial CDC IN endpoint.
 *
 * Calling with \a len == 0 is treated as an explicit flush request: the call is reported
 * as successful and the CDC IN endpoint is flushed regardless of the \a flush argument.
 *
 * \param[in] data              Bytes to send; may be consumed or copied depending on path.
 *                              Ignored when \a len is 0.
 * \param[in] len               Length of \a data. Pass 0 to flush only.
 * \param[in] flush             Force immediate start / short packet if applicable. Implicitly
 *                              forced to \c true when \a len is 0.
 * \param[in] allow_drop_buffer Allow dropping when USB TX is stalled (back-pressure policy).
 * \return \c false if the frame could not be accepted.
 */
bool target_serial_send_to_usb(const uint8_t *data, size_t len, bool flush, bool allow_drop_buffer);

/**
 * \brief Capture the current CDC 1 output session before staging decoded ITM bytes.
 *
 * \return Generation advanced on port close or USB reset.
 */
uint32_t target_serial_get_tx_session(void);

/**
 * \brief Atomically write up to \a len bytes to the target-serial CDC IN endpoint without drop counting.
 *
 * Unlike \ref target_serial_send_to_usb, when \a allow_partial is \c true only as many bytes as fit
 * into the CDC IN FIFO are written and returned without incrementing the UART-bridge drop counter,
 * letting callers such as the SWO decoder maintain their own loss accounting without TOCTOU races.
 *
 * \param[in] data          Bytes to transmit.
 * \param[in] len           Requested byte count.
 * \param[in] flush         Whether to flush the CDC IN endpoint if any bytes are written.
 * \param[in] allow_partial Accept a partial write when the CDC IN FIFO holds fewer than \a len bytes.
 * \param[in] session       CDC 1 output generation returned by \ref target_serial_get_tx_session.
 * \return Number of bytes accepted into the CDC IN FIFO (\a len if disconnected or the session changed).
 */
uint32_t target_serial_write_to_usb(const uint8_t *data, size_t len, bool flush, bool allow_partial, uint32_t session);

/**
 * \brief Route target serial to UART on TDI/TDO pins instead of the main UART.
 *
 * \param[in] new_state \c true to use TDI/TDO UART; \c false for main UART.
 */
void target_serial_use_uart_on_tdi_tdo(const bool new_state);

/**
 * \brief Whether the TDI/TDO UART is currently selected for target serial.
 *
 * \return \c true if the TDI/TDO-pin UART is the active sink/source; \c false for the main UART.
 */
bool target_serial_uart_on_tdi_tdo_is_used(void);

/**
 * \brief Check the route published by the bridge after UART setup completes.
 *
 * \param[in] on_tdi_tdo Select the alternate pins when true or the dedicated UART when false.
 * \return True when the selected UART is configured and ready for I/O.
 */
bool target_serial_uart_route_is_ready(bool on_tdi_tdo);

/**
 * \brief Snapshot the target-serial UART receive error counters.
 *
 * \param[out] errors Receives the overrun and break/parity/framing error counts since boot.
 */
void target_serial_get_rx_errors(uart_bridge_rx_errors_t *errors);

/**
 * \brief Bytes lost on the target UART RX path to the CDC IN endpoint because its IN FIFO was full.
 *
 * Counts overflow drops from the target UART RX sink only; decoded SWO tracks its own drops
 * separately, and BMP stdout / debug writers discard excess bytes without inflating this counter.
 * Output discarded while the host keeps the port closed is not counted. Lock-free snapshot, for
 * diagnostics.
 *
 * \return Cumulative byte count since boot.
 */
uint32_t target_serial_get_usb_dropped(void);

/**
 * \brief Ask the serial task to re-read host bytes queued in the target-serial CDC.
 *
 * Used by consumers that left data in the CDC FIFO for back-pressure (RTT down-channel) once
 * they have room again; TinyUSB raises no new RX callback while the FIFO stays full.
 * Safe from any task on any core.
 */
void target_serial_request_usb_rx_poll(void);

/**
 * \brief Clear pending CDC 1 input on the USB task at an RTT restart boundary.
 *
 * \return True if the USB task completed the flush.
 */
bool target_serial_flush_usb_rx(void);

/**
 * \brief Surrender the TDI/TDO UART so that the JTAG TAP can repurpose the pins.
 *
 * Asserts a sticky lockout that suppresses the user-visible UART-on-TDI/TDO selection until
 * \ref target_serial_tap_release_tdi_tdo clears it.  If the bridge currently owns the TDI/TDO
 * UART, the call synchronously detaches the UART peripheral and returns the GPIOs to SIO so
 * that JTAG can reassign them to PIO immediately on return.  Intended to be invoked from
 * \c jtagtap_init before it touches TDI/TDO GPIOs.
 */
void target_serial_tap_acquire_tdi_tdo(void);

/**
 * \brief Release the TDI/TDO UART lockout previously asserted by \ref target_serial_tap_acquire_tdi_tdo.
 *
 * After this call, if the user has enabled UART-on-TDI/TDO via
 * \ref target_serial_use_uart_on_tdi_tdo, the serial task will rebind TDI/TDO at its next
 * polling iteration.  Intended to be invoked from \c swdptap_init when SWD reclaims control
 * of the TAP pins (SWD does not touch TDI/TDO, so they become available for UART again).
 */
void target_serial_tap_release_tdi_tdo(void);

/**
 * \brief Temporarily pause UART-on-TDI/TDO without bouncing the bridge onto the main UART.
 *
 * Used by short SWD-mode pin operations (e.g. \c tdi_low_reset) that drive \c TDI briefly and
 * return the pin immediately, avoiding a transient fallback to \c TARGET_SERIAL_UART_MAIN.
 */
void target_serial_pause_tdi_tdo(void);

/**
 * \brief Resume UART-on-TDI/TDO after \ref target_serial_pause_tdi_tdo and wake the serial task.
 */
void target_serial_resume_tdi_tdo(void);

/**
 * \brief Whether the JTAG TAP currently holds the TDI/TDO pins.
 *
 * Lets the SWO module refuse to claim the shared UART while JTAG owns those pins, instead of
 * silently reconfiguring TDO and breaking the scan.
 *
 * \return \c true while \ref target_serial_tap_acquire_tdi_tdo is in effect.
 */
bool target_serial_tap_holds_tdi_tdo(void);

/**
 * \brief Wake the target-serial task so it re-evaluates which UART it should own.
 *
 * Called after another module gives the shared UART back (\c swo_deinit); without it the binding
 * is only restored on the next USB event.
 */
void target_serial_request_rebind(void);

/**
 * \brief Core 0 USB callback: mark that CDC 1 OUT FIFO has unread host bytes.
 */
void target_serial_usb_rx_cb(void);

/**
 * \brief Core 0 USB callback: resume a stalled target-serial DMA RX sink after a CDC 1 IN packet leaves.
 */
void target_serial_usb_tx_complete_cb(void);

/**
 * \brief Core 0 USB callback: handle CDC 1 DTR transitions, clearing stale TX state on close.
 *
 * \param[in] dtr New DTR state (\c true when asserted).
 */
void target_serial_usb_line_state_cb(bool dtr);

/**
 * \brief Core 0 USB callback: clear pending CDC 1 OUT hint and TX state when the device is unmounted.
 */
void target_serial_usb_umount_cb(void);

/**
 * \brief Core 0 USB callback: forward a host CDC \c SEND_BREAK request to the target UART.
 *
 * \param[in] duration_ms Break duration in ms (\c 0 clears, \c 0xFFFF holds indefinitely, \c 1..0xFFFE timed).
 */
void target_serial_usb_send_break_cb(uint16_t duration_ms);

/**
 * \brief Register a companion callback notified when CDC 1 TX back-pressure clears.
 *
 * Allows consumers writing to CDC 1 (e.g. decoded SWO) to return \c UART_BRIDGE_SINK_STALL and
 * sleep until a CDC 1 IN transfer completes, DTR drops, or USB unmounts.
 *
 * \param[in] cb Callback invoked from Core 0 USB callbacks, or \c NULL to unregister.
 */
void target_serial_set_tx_unblock_cb(target_serial_tx_unblock_cb_t cb);

/**
 * \brief Start FreeRTOS task(s) and DMA for USB<->UART bridging.
 */
void target_serial_init(void);

#endif /* MIOLINK_TARGET_SERIAL_H */
