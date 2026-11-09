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
 * Public Functions Prototypes
 **********************************************************************************************************************/

/**
 * \brief Move host bytes queued in the target-serial CDC into the RTT down-channel buffer.
 *
 * Local replacement for the libopencm3-based upstream callback in \c rtt_if.h. Called from
 * \c target_serial_thread (core 0) whenever the CDC has data and the RTT proxy is enabled. Drains
 * everything that fits; with \c rtt_flag_skip clear the rest stays in the CDC FIFO as back-pressure
 * and is fetched again when \c rtt_getchar frees room, with the flag set it is discarded.
 */
void rtt_serial_receive_callback(void);

#endif /* MIOLINK_RTT_IF_EX_H */
