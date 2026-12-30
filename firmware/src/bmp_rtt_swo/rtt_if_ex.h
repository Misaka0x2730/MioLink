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

#ifndef MIOLINK_RTT_IF_EX_H
#define MIOLINK_RTT_IF_EX_H

/**********************************************************************************************************************
 * Public Includes
 **********************************************************************************************************************/

#include "target.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/**********************************************************************************************************************
 * Public Functions Prototypes
 **********************************************************************************************************************/

/**
 * \brief Report a stop observed by either GDB or a temporary RTT halt, without polling the target twice.
 *
 * \param[in] reason Stop reason returned by the target driver.
 * \param[in] watch Address reported for a watchpoint, otherwise zero.
 */
void miolink_gdb_report_halt(target_halt_reason_e reason, target_addr64_t watch);

/**
 * \brief Restrict the BMP descriptor snapshot to the up channel connected to CDC 1.
 *
 * \param[in] target Active debug target.
 * \param[out] dest Data requested by the BMP RTT poller.
 * \param[in] src Target address.
 * \param[in] len Transfer size in bytes.
 * \return True on target read error, as for target_mem32_read.
 */
bool miolink_rtt_read(target_s *target, void *dest, target_addr_t src, size_t len);

/**
 * \brief Observe BMP RTT writes to commit down-channel batches synchronously on WrOff success.
 *
 * \param[in] target Active debug target.
 * \param[in] dest   Target memory address.
 * \param[in] src    Source bytes written by BMP.
 * \param[in] len    Transfer size in bytes.
 * \return True on target write error, as for target_mem32_write.
 */
bool miolink_rtt_write(target_s *target, target_addr_t dest, const void *src, size_t len);

/**
 * \brief Check the most recent BMP poll before reporting a terminal to the debugger.
 *
 * \return True while the terminal is active and the last poll completed without an I/O error.
 */
bool miolink_rtt_poll_ok(void);

/**
 * \brief Validate Down 0 against the latest poll and current channel selection before accepting a token.
 *
 * \param[in] target Attached debug target.
 * \return True if the selected ring is usable and lies in target RAM.
 */
bool miolink_rtt_down_ready(const target_s *target);

/**
 * \brief Queue one monitor token on a detected down channel, with room for an in-flight CDC packet.
 *
 * \param[in] data Token bytes, without a line terminator.
 * \param[in] len Token length, at most one USB packet.
 * \return True if the complete token was queued.
 */
bool miolink_rtt_send(const char *data, size_t len);

/**
 * \brief Preserve the requested descriptor mask and fence a changed selection during discovery.
 *
 * \param[in] was_auto Whether the previous selection was automatic.
 */
void rtt_if_save_channels(bool was_auto);

/**
 * \brief Fence CDC input across a new search or restart requested by the GDB task.
 */
void rtt_if_restart_input(void);

/**
 * \brief Publish the GDB task's current RTT input policy to the serial task.
 */
void rtt_if_publish_rx(void);

/**
 * \brief Query the CDC 1 owner without reading Black Magic globals from another core.
 *
 * \return \c true when RTT owns CDC 1 OUT.
 */
bool rtt_if_is_enabled(void);

/**
 * \brief Validate a deferred RTT read immediately before removing bytes from CDC 1 OUT.
 *
 * \param[in] generation Receive generation captured by the caller.
 * \return True while the same RTT session still owns the input.
 */
bool rtt_if_accepts_read(uint32_t generation);

/**
 * \brief Count locally queued bytes abandoned when the target changed the down descriptor unexpectedly.
 *
 * \return Unconfirmed bytes since boot, modulo 2^32.
 */
uint32_t rtt_if_uncertain_bytes(void);

/**
 * \brief Count input discarded by the probe in non-blocking skip mode.
 *
 * \return Bytes skipped on overflow since boot, modulo 2^32.
 */
uint32_t rtt_if_skipped_bytes(void);

/**
 * \brief Query losses from the initial RTT banner or a timed-out up transfer on the GDB task.
 *
 * \return Number of dropped channel 0 bytes since boot, modulo 2^32.
 */
uint32_t rtt_if_up_dropped(void);

/**
 * \brief Move host bytes queued in the target-serial CDC into the RTT down-channel buffer.
 *
 * Local replacement for the libopencm3-based upstream callback in \c rtt_if.h. Called from
 * \c target_serial_thread (core 0) whenever the CDC has data and the RTT proxy is enabled. Drains
 * everything that fits; with \c rtt_flag_skip clear the rest stays in the CDC FIFO as back-pressure
 * and is fetched again when \c rtt_nodata frees room, with the flag set it is discarded.
 */
void rtt_serial_receive_callback(void);

/**
 * \brief Update RTT host-to-target attachment state and clear down-channel buffers on transitions.
 *
 * Clears buffered bytes and back-pressure on both detach and attach transitions so stale bytes sent
 * over CDC 1 while detached cannot carry into the next attached target session.
 *
 * \param[in] attached \c true when a target is currently attached (\c cur_target != NULL).
 */
void rtt_if_set_target_attached(bool attached);

/**
 * \brief Discard buffered RTT down-channel bytes and clear latched back-pressure, preserving RTT flags.
 */
void rtt_if_reset_buffers(void);

/**
 * \brief Discard buffered RTT down-channel bytes, clear back-pressure, and reset RTT flow flags.
 */
void rtt_if_reset(void);

/**
 * \brief Whether \ref rtt_serial_receive_callback can currently drain CDC 1 OUT bytes without stalling.
 *
 * \return \c true when the down-channel ring is not back-pressured or \c rtt_flag_skip allows dropping.
 */
bool rtt_if_can_accept_rx(void);

#endif /* MIOLINK_RTT_IF_EX_H */
