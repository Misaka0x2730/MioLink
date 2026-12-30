/*
 * This file is part of the MioLink project.
 *
 * Copyright (C) 2024 Dmitry Rezvanov <dmitry.rezvanov@yandex.ru>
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

#ifndef MIOLINK_USB_CDC_H
#define MIOLINK_USB_CDC_H

/**********************************************************************************************************************
 * Public Includes
 **********************************************************************************************************************/

#include "FreeRTOS.h"
#include "semphr.h"
#include "task.h"
#include "tusb.h"

#include <stdint.h>
#include <stdbool.h>

/**********************************************************************************************************************
 * Public Definitions
 **********************************************************************************************************************/

#define USB_CDC_NOTIF_USB_RX_AVAILABLE    (0x01) /**< Host->device USB OUT data available (task notify bit). */
#define USB_CDC_NOTIF_LINE_STATE_UPDATE   (0x02) /**< DTR/RTS line state change from host. */
#define USB_CDC_NOTIF_LINE_CODING_UPDATE  (0x04) /**< Baud/format (\c line_coding) update from host. */
#define USB_CDC_NOTIF_SERIAL_RX_AVAILABLE (0x08) /**< Target UART RX data ready (DMA or IRQ path). */
#define USB_CDC_NOTIF_SERIAL_RX_TIMEOUT   (0x10) /**< Target UART RX idle timeout. */
#define USB_CDC_NOTIF_SERIAL_TX_COMPLETE  (0x20) /**< Target UART TX DMA finished. */
#define USB_CDC_NOTIF_SERIAL_BREAK        (0x40) /**< Host CDC SEND_BREAK state changed. */
#define USB_CDC_NOTIF_DUMMY               (0x80) /**< Placeholder / internal notify bit. */

/**
 * \brief \ref gdb_serial_get_dtr / \ref target_serial_get_dtr return value when the host has asserted DTR
 *        (port "open").
 */
#define USB_CDC_DTR_ASSERTED (true)

/**
 * \brief \ref gdb_serial_get_dtr / \ref target_serial_get_dtr return value when the host has not asserted DTR
 *        (port "closed").
 */
#define USB_CDC_DTR_DEASSERTED (false)

/**********************************************************************************************************************
 * Public Types
 **********************************************************************************************************************/

/**
 * \brief Logical CDC interface index for composite USB (GDB, target UART, ...).
 */
typedef enum {
    USB_CDC_GDB = 0,       /**< CDC 0: GDB remote serial protocol channel. */
    USB_CDC_TARGET_SERIAL, /**< CDC 1: target UART bridge channel. */
    USB_CDC_NUM,           /**< Number of CDC interfaces; must match TinyUSB \c CFG_TUD_CDC. */
} usb_cdc_t;

_Static_assert(USB_CDC_NUM == CFG_TUD_CDC, "USB_CDC_NUM must match CFG_TUD_CDC");

/**
 * \brief Callback signature executed synchronously in \c usb_task context via \ref usb_exec_sync.
 *
 * \param[in,out] param Caller-supplied request pointer.
 */
typedef void (*usb_sync_fn_t)(void *param);

/**
 * \brief Lifecycle state of a synchronous \ref usb_exec_sync request.
 */
typedef enum {
    USB_SYNC_STATE_IDLE = 0,  /**< No trampoline in flight; safe to submit a new request. */
    USB_SYNC_STATE_PENDING,   /**< Trampoline queued in TinyUSB, waiting to start on \c usb_task. */
    USB_SYNC_STATE_RUNNING,   /**< Trampoline is currently executing \c fn on \c usb_task. */
    USB_SYNC_STATE_CANCELLED, /**< Caller timed out before start; trampoline must discard itself. */
} usb_sync_state_e;

/**
 * \brief Caller-owned state backing one synchronous \ref usb_exec_sync request.
 *
 * Each independent caller (e.g. \c target_serial under its write mutex, \c traceswo) keeps its
 * own instance so concurrent callers never alias one another.
 */
typedef struct {
    usb_sync_fn_t fn;                /**< Callback to invoke on \c usb_task. */
    void *param;                     /**< Caller argument forwarded to \c fn. */
    SemaphoreHandle_t done_sem;      /**< Binary semaphore signalled when \c fn or cancellation finishes. */
    volatile usb_sync_state_e state; /**< Synchronised lifecycle state guarding \c fn and \c param. */
    uint32_t req_seq;                /**< Monotonic request sequence assigned by \ref usb_exec_sync. */
    volatile uint32_t done_seq;      /**< Last completed/cancelled sequence published before semaphore give. */
} usb_sync_ctx_t;

/**********************************************************************************************************************
 * Public Functions Prototypes
 **********************************************************************************************************************/

/**
 * \brief Block until \c tusb_init() inside \c usb_task has created TinyUSB's internal event queue.
 */
void usb_wait_ready(void);

/**
 * \brief Whether the caller is currently running inside \c usb_task.
 *
 * Allows callers that serialize USB requests under a mutex to avoid blocking \c usb_task
 * on a mutex held by another task waiting inside \ref usb_exec_sync (AB-BA deadlock).
 *
 * \return \c true when executing in \c usb_task context; \c false otherwise.
 */
bool usb_is_usb_task(void);

/**
 * \brief Execute \a fn on \c usb_task synchronously with a cancellable pending phase.
 *
 * Safe from any task context (including \c usb_task itself, where \a fn runs directly to prevent
 * self-deadlock). Returns \c false immediately from ISR context or before TinyUSB is initialised.
 *
 * \param[in,out] ctx        Caller-owned sync context (must outlive the call; \c done_sem must be valid).
 * \param[in]     fn         Callback to run in \c usb_task context.
 * \param[in,out] param      Argument forwarded to \a fn.
 * \note Enqueue may block. Draining a cancelled call and awaiting dispatch have separate budgets.
 *       Once running, the callback must finish before the caller can release its argument.
 *
 * \param[in]     timeout_ms Pending wait budget per phase, in milliseconds.
 * \return \c true if \a fn completed; \c false on timeout or invalid context.
 */
bool usb_exec_sync(usb_sync_ctx_t *ctx, usb_sync_fn_t fn, void *param, uint32_t timeout_ms);

/**
 * \brief Register a FreeRTOS task as the listener for CDC events on a given interface.
 *
 * Registration must be visible by the time the USB task delivers a TinyUSB callback for the
 * interface. In practice, call this either before \ref blackmagic_usb_init for the interface,
 * or with the FreeRTOS scheduler suspended across init and registration so the USB task cannot
 * run in between. Only one listener per interface is tracked; a second call overwrites the
 * previous binding. The mask filters which \c USB_CDC_NOTIF_* bits reach the task - bits
 * absent from the mask are silently dropped at the callback site.
 *
 * \param[in] cdc         Target CDC interface.
 * \param[in] task        FreeRTOS task to notify; \c NULL disables the slot.
 * \param[in] accept_mask Bitmask of \c USB_CDC_NOTIF_* bits the task is willing to receive.
 */
void usb_cdc_register_listener(usb_cdc_t cdc, TaskHandle_t task, uint32_t accept_mask);

/**
 * \brief Deliver a notification bitmask to the registered listener for \a cdc, if any.
 *
 * \param[in] cdc  Target CDC interface.
 * \param[in] bits \c USB_CDC_NOTIF_* bitmask to raise.
 */
void usb_cdc_notify_listener(usb_cdc_t cdc, uint32_t bits);

/**
 * \brief Return the latest DTR state reported by TinyUSB for \a cdc (SMP-safe).
 *
 * \param[in] cdc Target CDC interface.
 * \return \ref USB_CDC_DTR_ASSERTED if DTR is asserted; \ref USB_CDC_DTR_DEASSERTED otherwise.
 */
bool usb_cdc_get_dtr(usb_cdc_t cdc);

/**
 * \brief Atomically copy the latest host line-coding descriptor for \a cdc.
 *
 * Snapshots the descriptor captured in \c tud_cdc_line_coding_cb() under a critical section so
 * lower-priority tasks never observe a torn 7-byte structure while \c usb_task handles
 * \c SET_LINE_CODING.
 *
 * \param[in]  cdc Target CDC interface.
 * \param[out] out Destination for the copied line-coding descriptor.
 * \return \c true on success; \c false if \a cdc is out of range or \a out is \c NULL.
 */
bool usb_cdc_get_line_coding(usb_cdc_t cdc, cdc_line_coding_t *out);

#endif /* MIOLINK_USB_CDC_H */
