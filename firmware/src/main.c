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

/* Provides main entry point. Initialise subsystems and enter GDB protocol loop. */

/**********************************************************************************************************************
 * Private Includes
 **********************************************************************************************************************/

#include "general.h"

#include "pico/multicore.h"

#include "platform.h"

#include "FreeRTOS.h"
#include "task.h"

#include "uart_bridge.h"
#include "target_serial.h"
#include "usb.h"
#include "usb_cdc.h"
#include "gdb_if.h"
#include "gdb_if_ex.h"
#include "gdb_main.h"
#include "target.h"
#include "exception.h"
#include "gdb_packet.h"
#include "morse.h"

#if defined(ENABLE_RTT)
#include "rtt.h"
#include "target_internal.h"
#include "rtt_if_ex.h"
#endif

#if defined(PLATFORM_HAS_TRACESWO)
#include "swo.h"
#endif

#if defined(ENABLE_SEGGER_RTT)
#include "SEGGER_RTT.h"
#endif

/**********************************************************************************************************************
 * Private Data
 **********************************************************************************************************************/

static TaskHandle_t gdb_task = NULL; /**< Handle of the GDB worker task. */

/**********************************************************************************************************************
 * Private Functions Prototypes
 **********************************************************************************************************************/

/**
 * \brief Run one iteration of GDB protocol handling: drive target while running, then process one packet.
 */
static void bmp_poll_loop(void);

/**
 * \brief GDB worker task entry - initialises USB/serial/SWO subsystems and loops over the protocol.
 *
 * \param[in] params Unused FreeRTOS task parameter.
 */
_Noreturn static void gdb_thread(void *params);

/**********************************************************************************************************************
 * Private Functions
 **********************************************************************************************************************/

static void bmp_poll_loop(void)
{
#if defined(ENABLE_RTT)
    bool halt_pending = false;
#endif
    SET_IDLE_STATE(false);
    while ((gdb_target_running) && (cur_target)) {
        gdb_poll_target();

        /* Check again, as `gdb_poll_target()` may
         * alter these variables. */
        if ((!gdb_target_running) || (!cur_target)) {
            break;
        }
        const char c = gdb_if_getchar_to(0);
        const bool halt_requested = ((c == '\x03') || (c == '\x04'));
        if (halt_requested) {
            target_halt_request(cur_target);
        }
#if defined(ENABLE_RTT)
        /* A halt can take several polls. RTT must not resume a target GDB is still waiting to stop. */
        halt_pending = (halt_pending) || (halt_requested);
        if ((!halt_pending) && (rtt_enabled) && (!cur_target->flash_mode)) {
            poll_rtt(cur_target);
            rtt_if_publish_rx();
            if (!rtt_enabled) {
                rtt_if_reset();
            }
        }
#endif
    }

#if defined(ENABLE_RTT)
    /* Update attachment immediately if cur_target was destroyed inside gdb_poll_target() so CDC 1
     * does not buffer down-channel bytes while gdb_packet_receive() blocks for the next command. */
    rtt_if_set_target_attached((cur_target != NULL) && (!cur_target->flash_mode));
#endif

    SET_IDLE_STATE(true);
    gdb_packet_s *const packet = gdb_packet_receive();
    uint32_t disconnect_seq = 0U;
    const bool disconnect_pending = gdb_if_has_pending_disconnect(&disconnect_seq);
    const bool dtr_dropped = (gdb_serial_get_dtr() != USB_CDC_DTR_ASSERTED);
    if ((disconnect_pending) || (dtr_dropped)) {
        /* A DTR drop or USB bus reset arriving inside CHECKSUM_UPPER/LOWER (noackmode) lets
         * gdb_packet_receive() return a partial command; replace it in-place with synthetic EOT so
         * gdb_main() detaches and resets noackmode before Core 0 unblocks the next session's RX FIFO. */
        packet->data[0] = '\x04';
        packet->data[1] = '\0';
        packet->size = 1U;
        packet->notification = false;
    }
    /* If port closed and target detached, stay idle */
    if ((packet->data[0] != '\x04') || (cur_target)) {
        SET_IDLE_STATE(false);
    } else {
        /* Clear the run state a detach leaves set: gdb_if_getchar() sleeps between these '\x04' answers, so the
         * timer's run-state toggles would otherwise blink the idle LED while no debugger is connected. */
        SET_RUN_STATE(false);
    }
#if defined(ENABLE_RTT)
    /* A reattach or reset may keep a non-NULL cur_target. Flash mode is handled separately:
     * keep the route detached throughout programming, then flush on return to the application. */
    if ((rtt_enabled) && (cur_target != NULL) &&
        ((packet->data[0] == 'R') || (packet->data[0] == 'r') ||
            ((packet->size >= 4U) && (memcmp(packet->data, "vRun", 4U) == 0)) ||
            ((packet->size >= 8U) && (memcmp(packet->data, "vAttach;", 8U) == 0)) ||
            ((!cur_target->flash_mode) && (packet->size >= 12U) &&
                ((memcmp(packet->data, "vFlashErase:", 12U) == 0) ||
                    (memcmp(packet->data, "vFlashWrite:", 12U) == 0))))) {
        rtt_if_set_target_attached(false);
        if (!target_serial_flush_usb_rx()) {
            rtt_enabled = false;
        }
    }
#endif
    gdb_main(packet);
#if defined(ENABLE_RTT)
    rtt_if_set_target_attached((cur_target != NULL) && (!cur_target->flash_mode));
    rtt_if_publish_rx();
    if (!rtt_enabled) {
        rtt_if_reset();
    }
#endif
    if (disconnect_pending) {
        gdb_if_ack_disconnect(disconnect_seq);
    }
}

_Noreturn static void gdb_thread(void *params)
{
    (void)params;

    platform_init();

    vTaskSuspendAll();

    usb_cdc_register_listener(
        USB_CDC_GDB, xTaskGetCurrentTaskHandle(), USB_CDC_NOTIF_USB_RX_AVAILABLE | USB_CDC_NOTIF_LINE_STATE_UPDATE);

    blackmagic_usb_init();
    target_serial_init();
#if defined(PLATFORM_HAS_TRACESWO)
    traceswo_task_init();
#endif

    xTaskResumeAll();

    /* Ensure tusb_init() has created TinyUSB's internal event queue before GDB or DEBUG output
     * can defer work onto usb_task. */
    usb_wait_ready();

    while (1) {
        TRY (EXCEPTION_ALL) {
            bmp_poll_loop();
        }
        CATCH () {
        default:
            gdb_put_packet_error(0xffU);
            /* GDB reads nothing more for this request. The "detached" text gdb_main.c sends while freeing the
             * current target, like the "Uncaught exception" line upstream prints here, would sit unread, and its
             * 2 s ACK wait would swallow the start of the next command. */
            cur_target = NULL;
            target_list_free();
            gdb_target_running = false;
            SET_RUN_STATE(false);
#if defined(ENABLE_RTT)
            rtt_if_set_target_attached(false);
            rtt_if_publish_rx();
            rtt_if_reset();
#endif
            {
                uint32_t disconnect_seq = 0U;
                if (gdb_if_has_pending_disconnect(&disconnect_seq)) {
                    gdb_set_noackmode(false);
                    gdb_if_ack_disconnect(disconnect_seq);
                }
            }
            DEBUG_ERROR("Uncaught exception: %s\n", exception_frame.msg);
            morse("TARGET LOST.", true);
        }
    }
}

/**********************************************************************************************************************
 * Public Functions
 **********************************************************************************************************************/

/**
 * \brief Firmware entry point. Brings up debug aids, creates the GDB task, and starts the scheduler.
 *
 * \return Never returns in practice; \c 0 only to satisfy the hosted \c main signature.
 */
int main(void)
{
#if defined(ENABLE_SEGGER_RTT)
    SEGGER_RTT_Init();
#endif

#if defined(ENABLE_SEGGER_SYSVIEW)
    traceSTART();
#endif

    multicore_reset_core1();

    /* Must run here, on core 0, and before the scheduler starts: besides creating the bridge
     * mutex this arms the UART and DMA_IRQ_0 lines, and the Pico SDK NVIC API is per-core, so
     * the calling core is the one that will service every uart_bridge interrupt. Core 0 keeps
     * them next to the target-serial and SWO tasks and off core 1, which runs the GDB task and
     * its SWD/JTAG PIO timing. */
    uart_bridge_common_init();

    /* Same per-core NVIC rule as above for the VTref monitor's DMA_IRQ_1. */
    platform_vtref_irq_init();

#if configUSE_CORE_AFFINITY
    const BaseType_t result = xTaskCreateAffinitySet(
        gdb_thread, "target_gdb", GDB_TASK_STACK_SIZE, NULL, GDB_TASK_PRIORITY, GDB_TASK_CORE_AFFINITY, &gdb_task);
#else
    const BaseType_t result =
        xTaskCreate(gdb_thread, "target_gdb", GDB_TASK_STACK_SIZE, NULL, GDB_TASK_PRIORITY, &gdb_task);
#endif

    if (result != pdPASS) {
        panic("main: GDB task create");
    }

    vTaskStartScheduler();

    panic("main: scheduler returned");
    return 0;
}
