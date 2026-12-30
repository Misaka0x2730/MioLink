/*
 * This file was originally part of Black Magic Debug project.
 *
 * Modified for MioLink project.
 *
 * Copyright (C) 2015  Black Sphere Technologies Ltd.
 * Copyright (C) 2017-2021 Uwe Bonnes <bon@elektron.ikp.physik.tu-darmstadt.de>
 * Copyright (C) 2022-2024 1BitSquared <info@1bitsquared.com>
 * Written by Gareth McMullin <gareth@blacksphere.co.nz>
 * Modified by Uwe Bonnes <bon@elektron.ikp.physik.tu-darmstadt.de>
 * Modified by Rachel Mant <git@dragonmux.network>
 * Modified by ALTracer <tolstov_den@mail.ru>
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

#include "pico/unique_id.h"

#include "serialno.h"

#include <string.h>

/**********************************************************************************************************************
 * Private Definitions
 **********************************************************************************************************************/

/**
 * \brief Storage for the full board ID as hex digits plus the terminating NUL.
 */
#define SERIALNO_BOARD_ID_STRING_SIZE ((PICO_UNIQUE_BOARD_ID_SIZE_BYTES * 2U) + 1U)

/* macOS names a CDC port after the serial number only up to 14 characters; longer ones get a location-based name. */
_Static_assert(DFU_SERIAL_LENGTH <= 15U, "serial number too long for serial-based port names on macOS");
_Static_assert(DFU_SERIAL_LENGTH <= SERIALNO_BOARD_ID_STRING_SIZE, "serial number longer than the board ID");

/**********************************************************************************************************************
 * Public Data
 **********************************************************************************************************************/

char serial_no[DFU_SERIAL_LENGTH] = {0}; /**< USB / DFU serial number string filled by \c read_serial_number(). */

/**********************************************************************************************************************
 * Public Functions
 **********************************************************************************************************************/

/**
 * \brief Populate \c serial_no with the low-order hex digits of the unique board ID.
 */
void read_serial_number(void)
{
    char board_id[SERIALNO_BOARD_ID_STRING_SIZE] = {0};

    pico_get_unique_board_id_string(board_id, sizeof(board_id));
    memcpy(serial_no, &(board_id[sizeof(board_id) - sizeof(serial_no)]), sizeof(serial_no));
}
