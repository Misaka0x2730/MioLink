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

/**********************************************************************************************************************
 * Private Includes
 **********************************************************************************************************************/

#include "general.h"

#include "platform.h"
#include "platform_timing.h"
#include "version.h"

#include "FreeRTOS.h"
#include "semphr.h"
#include "task.h"
#include "tusb.h"
#include "device/usbd_pvt.h"

#include "usb.h"
#include "usb_cdc.h"
#include "gdb_if_ex.h"
#include "target_serial.h"
#include "serialno.h"
#if defined(PLATFORM_HAS_TRACESWO)
#include "swo.h"
#endif

/**********************************************************************************************************************
 * Private Definitions
 **********************************************************************************************************************/

#define USB_VID (0x1d50) /**< OpenMoko / Black Magic shared USB vendor id. */
#define USB_PID (0x6018) /**< Black Magic product id reused by MioLink. */

/**
 * \brief Emit the raw byte sequence for a CDC ACM interface association + notification + data endpoints.
 *
 * \param[in] _itfnum         First interface number of the CDC pair (control interface).
 * \param[in] _stridx         String descriptor index used for both the association and the interfaces.
 * \param[in] _ep_notif       Endpoint address for the control notification (IN) endpoint.
 * \param[in] _ep_notif_size  Maximum packet size of the notification endpoint.
 * \param[in] _epout          Bulk OUT endpoint address for CDC data.
 * \param[in] _epin           Bulk IN endpoint address for CDC data.
 * \param[in] _epsize         Maximum packet size for both bulk endpoints.
 */
#define MAKE_CDC_DESCRIPTOR(_itfnum, _stridx, _ep_notif, _ep_notif_size, _epout, _epin, _epsize)                       \
    /* Interface Associate */                                                                                          \
    8, TUSB_DESC_INTERFACE_ASSOCIATION, _itfnum, 2, TUSB_CLASS_CDC, CDC_COMM_SUBCLASS_ABSTRACT_CONTROL_MODEL,          \
        CDC_COMM_PROTOCOL_NONE, _stridx, /* CDC Control Interface */                                                   \
        9, TUSB_DESC_INTERFACE, _itfnum, 0, 1, TUSB_CLASS_CDC, CDC_COMM_SUBCLASS_ABSTRACT_CONTROL_MODEL,               \
        CDC_COMM_PROTOCOL_NONE, _stridx,                                        /* CDC Header */                       \
        5, TUSB_DESC_CS_INTERFACE, CDC_FUNC_DESC_HEADER, U16_TO_U8S_LE(0x0110), /* CDC Call */                         \
        5, TUSB_DESC_CS_INTERFACE, CDC_FUNC_DESC_CALL_MANAGEMENT, 0,                                                   \
        (uint8_t)((_itfnum) + 1), /* CDC ACM: support line request (0x02) + send break (0x04) */                       \
        4, TUSB_DESC_CS_INTERFACE, CDC_FUNC_DESC_ABSTRACT_CONTROL_MANAGEMENT, 6,           /* CDC Union */             \
        5, TUSB_DESC_CS_INTERFACE, CDC_FUNC_DESC_UNION, _itfnum, (uint8_t)((_itfnum) + 1), /* Endpoint Notification */ \
        7, TUSB_DESC_ENDPOINT, _ep_notif, TUSB_XFER_INTERRUPT, U16_TO_U8S_LE(_ep_notif_size),                          \
        255,                                                                                  /* CDC Data Interface */ \
        9, TUSB_DESC_INTERFACE, (uint8_t)((_itfnum) + 1), 0, 2, TUSB_CLASS_CDC_DATA, 0, 0, 0, /* Endpoint Out */       \
        7, TUSB_DESC_ENDPOINT, _epout, TUSB_XFER_BULK, U16_TO_U8S_LE(_epsize), 0,             /* Endpoint In */        \
        7, TUSB_DESC_ENDPOINT, _epin, TUSB_XFER_BULK, U16_TO_U8S_LE(_epsize), 0

/**
 * \brief Emit the raw byte sequence for the DFU runtime function: IAD + Interface + DFU Functional descriptor.
 *
 * Generates an 8-byte Interface Association Descriptor (the device declares \c MISC/IAD, so every function
 * needs its own IAD for correct host enumeration and WinUSB binding via MS OS 2.0) immediately followed by
 * the standard 18-byte \c TUD_DFU_RT_DESCRIPTOR (9-byte Interface + 9-byte DFU Functional descriptor).
 *
 * \param[in] _itfnum Interface number assigned to the DFU runtime interface.
 * \param[in] _stridx String descriptor index used for both the association and the interface.
 */
#define MAKE_DFU_DESCRIPTOR(_itfnum, _stridx)                                                                  \
    8, TUSB_DESC_INTERFACE_ASSOCIATION, _itfnum, 1, TUSB_CLASS_APPLICATION_SPECIFIC, APP_SUBCLASS_DFU_RUNTIME, \
        DFU_PROTOCOL_RT, _stridx, TUD_DFU_RT_DESCRIPTOR(_itfnum, _stridx, 0x09, 255, 1024)

#define DFU_RT_DESC_SIZE (8 + TUD_DFU_RT_DESC_LEN) /**< Size of the DFU runtime descriptor block in bytes. */

#if defined(PLATFORM_HAS_TRACESWO)
/**
 * \brief Emit the raw byte sequence for the SWO trace vendor interface association + bulk IN endpoint.
 *
 * \param[in] _itfnum Interface number assigned to the trace vendor interface.
 * \param[in] _stridx String descriptor index used for the association and the interface.
 * \param[in] _epin   Bulk IN endpoint address used to stream SWO trace data to the host.
 * \param[in] _epsize Maximum packet size of the trace bulk IN endpoint.
 */
#define MAKE_TRACE_DESCRIPTOR(_itfnum, _stridx, _epin, _epsize)                                                     \
    8, TUSB_DESC_INTERFACE_ASSOCIATION, _itfnum, 1, TUSB_CLASS_VENDOR_SPECIFIC, 0xFF, 0xFF, _stridx, 9,             \
        TUSB_DESC_INTERFACE, _itfnum, 0, 1, TUSB_CLASS_VENDOR_SPECIFIC, 0xFF, 0xFF, _stridx, 7, TUSB_DESC_ENDPOINT, \
        _epin, TUSB_XFER_BULK, U16_TO_U8S_LE(_epsize), 0

#define TRACE_DESC_SIZE (8 + 9 + 7) /**< Size of the trace vendor-interface descriptor block in bytes. */
#else
#define TRACE_DESC_SIZE (0) /**< Trace interface absent: zero descriptor footprint. */
#endif

#define ENDPOINT_IN_BIT (0x80) /**< OR-bit on endpoint address to mark IN direction. */

/**
 * \brief Total config descriptor length.
 */
#define ITF_CONFIG_LEN \
    (TUD_CONFIG_DESC_LEN + ((ITF_NUM_CDC / 2) * TUD_CDC_DESC_LEN) + DFU_RT_DESC_SIZE + TRACE_DESC_SIZE)

#define BOS_TOTAL_LEN (TUD_BOS_DESC_LEN + TUD_BOS_MICROSOFT_OS_DESC_LEN) /**< Total BOS descriptor length. */

/**
 * \brief MS OS 2.0 vendor-specific request code advertised in BOS; host uses it as \c bRequest.
 */
#define MS_OS_20_VENDOR_CODE (1)

/**
 * \brief MS OS 2.0 \c wIndex value for the "get descriptor set" vendor request (per Microsoft spec).
 */
#define MS_OS_20_DESCRIPTOR_INDEX (7)

/**
 * \brief Total MS OS 2.0 descriptor length: set + configuration + per-function subsets.
 *
 * Layout: set header (10) + config subset header (8) + N * (function subset header (8) +
 * compatible ID feature (20) + registry property feature (132, REG_MULTI_SZ DeviceInterfaceGUIDs)).
 * The trace function subset is only present when \ref PLATFORM_HAS_TRACESWO is enabled.
 */
#if defined(PLATFORM_HAS_TRACESWO)
#define MS_OS_20_DESC_LEN (10 + 8 + (8 + 20 + 132) * 2)
#else
#define MS_OS_20_DESC_LEN (10 + 8 + (8 + 20 + 132))
#endif

/**
 * \brief Scratch buffer length in \c uint16_t words for the runtime UTF-16 string descriptor.
 *
 * One word holds the \c bLength / \c bDescriptorType header; the remaining
 * \ref USB_STRING_DESCRIPTOR_MAX_CHARS words hold UTF-16 characters.
 */
#define USB_STRING_DESCRIPTOR_BUF_LEN (USB_STRING_DESCRIPTOR_MAX_CHARS + 1U)

/**********************************************************************************************************************
 * Private Types
 **********************************************************************************************************************/

/**
 * \brief USB interface numbers used by the composite device.
 */
enum {
    ITF_NUM_CDC_0 = 0,         /**< CDC 0 (GDB) control interface number. */
    ITF_NUM_CDC_0_DATA,        /**< CDC 0 (GDB) data interface number. */
    ITF_NUM_CDC_1,             /**< CDC 1 (target UART) control interface number. */
    ITF_NUM_CDC_1_DATA,        /**< CDC 1 (target UART) data interface number. */
    ITF_NUM_CDC,               /**< Count of CDC interfaces; first non-CDC interface starts here. */
    ITF_NUM_DFU = ITF_NUM_CDC, /**< DFU runtime interface number (shares slot with CDC end-marker). */

#if defined(PLATFORM_HAS_TRACESWO)
    ITF_NUM_TRACE, /**< SWO trace vendor interface number (only when \ref PLATFORM_HAS_TRACESWO is enabled). */
#endif

    ITF_NUM_TOTAL /**< Total number of USB interfaces in the composite device. */
};

/**
 * \brief Registry entry binding a CDC interface to a FreeRTOS task notify channel.
 */
typedef struct {
    TaskHandle_t task;    /**< Task to notify; \c NULL means no listener. */
    uint32_t accept_mask; /**< Bitmask of \c USB_CDC_NOTIF_* bits the task accepts. */
} usb_cdc_listener_t;

/**********************************************************************************************************************
 * External Data
 **********************************************************************************************************************/

extern char board_ident[BOARD_IDENT_LENGTH]; /**< Board identification string composed at runtime. */

/**********************************************************************************************************************
 * Private Data
 **********************************************************************************************************************/

/**
 * \brief USB device descriptor advertised by TinyUSB.
 */
static tusb_desc_device_t const desc_device = {.bLength = sizeof(tusb_desc_device_t),
    .bDescriptorType = TUSB_DESC_DEVICE,
    .bcdUSB = 0x0210,

    /* Use Interface Association Descriptor (IAD) for CDC.
     * As required by USB Specs IAD's subclass must be common class (2) and protocol must be IAD (1). */
    .bDeviceClass = TUSB_CLASS_MISC,
    .bDeviceSubClass = MISC_SUBCLASS_COMMON,
    .bDeviceProtocol = MISC_PROTOCOL_IAD,
    .bMaxPacketSize0 = CFG_TUD_ENDPOINT0_SIZE,

    .idVendor = USB_VID,
    .idProduct = USB_PID,
    .bcdDevice = 0x0109,

    .iManufacturer = 0x01,
    .iProduct = 0x02,
    .iSerialNumber = 0x03,

    .bNumConfigurations = 0x01};

/**
 * \brief Full-speed USB configuration descriptor: GDB CDC + Target CDC + DFU runtime + (optional) trace.
 */
static uint8_t const desc_fs_configuration[] = {
    /* Config number, interface count, string index, total length, attribute, power in mA */
    TUD_CONFIG_DESCRIPTOR(1, ITF_NUM_TOTAL, 0, ITF_CONFIG_LEN, 0x00, 500),

    /* 1st CDC: Interface number, string index, EP notification address and size, EP data address (out, in) and size. */
    MAKE_CDC_DESCRIPTOR(
        ITF_NUM_CDC_0, 4, GDB_ENDPOINT_NOTIF | ENDPOINT_IN_BIT, 16, GDB_ENDPOINT, GDB_ENDPOINT | ENDPOINT_IN_BIT, 64),

    /* 2nd CDC: Interface number, string index, EP notification address and size, EP data address (out, in) and size. */
    MAKE_CDC_DESCRIPTOR(ITF_NUM_CDC_1, 5, SERIAL_ENDPOINT_NOTIF | ENDPOINT_IN_BIT, 16, SERIAL_ENDPOINT,
        SERIAL_ENDPOINT | ENDPOINT_IN_BIT, 64),

    MAKE_DFU_DESCRIPTOR(ITF_NUM_DFU, 6),

#if defined(PLATFORM_HAS_TRACESWO)
    /* 3rd interface - TRACESWO */
    MAKE_TRACE_DESCRIPTOR(ITF_NUM_TRACE, 7, SWO_ENDPOINT | ENDPOINT_IN_BIT, 64),
#endif
};

/**
 * \brief Array of USB string descriptors indexed by string id.
 */
static char const *string_desc_arr[] = {
    (const char[]){0x09, 0x04, 0x00}, /* 0: is supported language is English (0x0409) */
    "Black Magic Debug",
    board_ident,
    serial_no,
    "Black Magic GDB Server",
    "Black Magic UART Port",
    "Black Magic DFU",
#if defined(PLATFORM_HAS_TRACESWO)
    "Black Magic Trace Capture",
#endif
};

static uint16_t string_descriptor[USB_STRING_DESCRIPTOR_BUF_LEN] = {0}; /**< Latest UTF-16 string descriptor. */

/* The byte rows below group one UTF-16 name per line, which the formatter would explode into one byte per line. */
/* clang-format off */
/**
 * \brief Microsoft OS 2.0 descriptor blob enabling WinUSB auto-binding for the DFU and trace interfaces.
 */
static const uint8_t desc_ms_os_20[] = {
    /* Set header: length, type, Windows version, total length */
    U16_TO_U8S_LE(0x000A),
    U16_TO_U8S_LE(MS_OS_20_SET_HEADER_DESCRIPTOR),
    U32_TO_U8S_LE(0x06030000),
    U16_TO_U8S_LE(MS_OS_20_DESC_LEN),

    /* Config Subset header: length, type, configuration value, reserved, total length */
    U16_TO_U8S_LE(0x0008),
    U16_TO_U8S_LE(MS_OS_20_SUBSET_HEADER_CONFIGURATION),
    0x00,
    0x00,
    U16_TO_U8S_LE(MS_OS_20_DESC_LEN - 10),

    /* Function Subset header: length, type, first interface, reserved, subset length */
    U16_TO_U8S_LE(0x0008),
    U16_TO_U8S_LE(MS_OS_20_SUBSET_HEADER_FUNCTION),
    ITF_NUM_DFU,
    0,
    U16_TO_U8S_LE(0x00A0),

    /* MS OS 2.0 Compatible ID descriptor: length, type, compatible ID, sub compatible ID */
    U16_TO_U8S_LE(0x0014),
    U16_TO_U8S_LE(MS_OS_20_FEATURE_COMPATBLE_ID),
    'W', 'I', 'N', 'U', 'S', 'B', 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, /* sub-compatible */

    /* MS OS 2.0 Registry property descriptor: length, type, REG_MULTI_SZ (0x0007) */
    U16_TO_U8S_LE(0x0084),
    U16_TO_U8S_LE(MS_OS_20_FEATURE_REG_PROPERTY),
    U16_TO_U8S_LE(0x0007),
    /* wPropertyDataType, wPropertyNameLength and PropertyName "DeviceInterfaceGUIDs" in UTF-16 */
    U16_TO_U8S_LE(0x002A),
    'D', 0x00, 'e', 0x00, 'v', 0x00, 'i', 0x00, 'c', 0x00, 'e', 0x00,
    'I', 0x00, 'n', 0x00, 't', 0x00, 'e', 0x00, 'r', 0x00, 'f', 0x00,
    'a', 0x00, 'c', 0x00, 'e', 0x00, 'G', 0x00, 'U', 0x00, 'I', 0x00,
    'D', 0x00, 's', 0x00, 0x00, 0x00,
    U16_TO_U8S_LE(0x0050), /* wPropertyDataLength (REG_MULTI_SZ double-NUL terminated) */
    /* Vendor-defined Property Data: {76be5ca1-e304-4b32-be5f-d9369d3d201a} */
    '{', 0, '7', 0, '6', 0, 'b', 0, 'e', 0, '5', 0, 'c', 0, 'a', 0,
    '1', 0, '-', 0, 'e', 0, '3', 0, '0', 0, '4', 0, '-', 0, '4', 0,
    'b', 0, '3', 0, '2', 0, '-', 0, 'b', 0, 'e', 0, '5', 0, 'f', 0,
    '-', 0, 'd', 0, '9', 0, '3', 0, '6', 0, '9', 0, 'd', 0, '3', 0,
    'd', 0, '2', 0, '0', 0, '1', 0, 'a', 0, '}', 0, 0, 0, 0, 0,

#if defined(PLATFORM_HAS_TRACESWO)
    /* Function Subset header: length, type, first interface, reserved, subset length */
    U16_TO_U8S_LE(0x0008),
    U16_TO_U8S_LE(MS_OS_20_SUBSET_HEADER_FUNCTION),
    ITF_NUM_TRACE,
    0,
    U16_TO_U8S_LE(0x00A0),

    /* MS OS 2.0 Compatible ID descriptor: length, type, compatible ID, sub compatible ID */
    U16_TO_U8S_LE(0x0014),
    U16_TO_U8S_LE(MS_OS_20_FEATURE_COMPATBLE_ID),
    'W', 'I', 'N', 'U', 'S', 'B', 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, /* sub-compatible */

    /* MS OS 2.0 Registry property descriptor: length, type, REG_MULTI_SZ (0x0007) */
    U16_TO_U8S_LE(0x0084),
    U16_TO_U8S_LE(MS_OS_20_FEATURE_REG_PROPERTY),
    U16_TO_U8S_LE(0x0007),
    /* wPropertyDataType, wPropertyNameLength and PropertyName "DeviceInterfaceGUIDs" in UTF-16 */
    U16_TO_U8S_LE(0x002A),
    'D', 0x00, 'e', 0x00, 'v', 0x00, 'i', 0x00, 'c', 0x00, 'e', 0x00,
    'I', 0x00, 'n', 0x00, 't', 0x00, 'e', 0x00, 'r', 0x00, 'f', 0x00,
    'a', 0x00, 'c', 0x00, 'e', 0x00, 'G', 0x00, 'U', 0x00, 'I', 0x00,
    'D', 0x00, 's', 0x00, 0x00, 0x00,
    U16_TO_U8S_LE(0x0050), /* wPropertyDataLength (REG_MULTI_SZ double-NUL terminated) */
    /* Vendor-defined Property Data: {76be5ca1-e305-4b32-be5f-d9369d3d201a} */
    '{', 0, '7', 0, '6', 0, 'b', 0, 'e', 0, '5', 0, 'c', 0, 'a', 0,
    '1', 0, '-', 0, 'e', 0, '3', 0, '0', 0, '5', 0, '-', 0, '4', 0,
    'b', 0, '3', 0, '2', 0, '-', 0, 'b', 0, 'e', 0, '5', 0, 'f', 0,
    '-', 0, 'd', 0, '9', 0, '3', 0, '6', 0, '9', 0, 'd', 0, '3', 0,
    'd', 0, '2', 0, '0', 0, '1', 0, 'a', 0, '}', 0, 0, 0, 0, 0,
#endif
};
/* clang-format on */

/* The length macros above are maintained by hand; a mismatch would break enumeration silently. */
_Static_assert(sizeof(desc_fs_configuration) == ITF_CONFIG_LEN, "ITF_CONFIG_LEN does not match the descriptor");
_Static_assert(sizeof(desc_ms_os_20) == MS_OS_20_DESC_LEN, "MS_OS_20_DESC_LEN does not match the descriptor");

/**
 * \brief Binary Object Store descriptor advertising the Microsoft OS 2.0 capability.
 */
static uint8_t const desc_bos[] = {
    /* total length, number of device caps */
    TUD_BOS_DESCRIPTOR(BOS_TOTAL_LEN, 1),

    /* Microsoft OS 2.0 descriptor */
    TUD_BOS_MS_OS_20_DESCRIPTOR(MS_OS_20_DESC_LEN, MS_OS_20_VENDOR_CODE)};

/**
 * \brief Per-interface listener registry; populated by \ref usb_cdc_register_listener.
 *
 * Written once during init before TinyUSB host callbacks become active, then read-only
 * from the USB task context. No locking is required as long as the ordering rule is
 * honoured by registrants.
 */
static usb_cdc_listener_t s_cdc_listeners[USB_CDC_NUM] = {0};

/**
 * \brief Latch flipped by TinyUSB mount/unmount callbacks.
 *
 * Starts set, as upstream: with no host on the bus no callback ever fires, and only this lets the timer
 * show "NO USB HOST.".
 */
static volatile bool usb_config_updated = true;

/** Only usb_task accesses this latch, including its mount and unmount callbacks. */
static bool s_cdc_session_open = false;

static volatile bool s_cdc_dtr[USB_CDC_NUM] = {false, false}; /**< Latest DTR state per CDC, written on Core 0. */

/**
 * \brief Latest line-coding descriptor per CDC, snapshotted in \c tud_cdc_line_coding_cb().
 */
static cdc_line_coding_t s_cdc_line_coding[USB_CDC_NUM] = {
    {.bit_rate = 115200U, .stop_bits = 0U, .parity = 0U, .data_bits = 8U},
    {.bit_rate = 115200U, .stop_bits = 0U, .parity = 0U, .data_bits = 8U},
};

static TaskHandle_t s_usb_task_handle = NULL;    /**< Handle of \c usb_task for direct self-call detection. */
static SemaphoreHandle_t s_usb_ready_sem = NULL; /**< Signalled once \c tusb_init() finishes on \c usb_task. */
static volatile bool s_usb_ready = false;        /**< \c true after \c tusb_init() has created TinyUSB's queue. */

/**********************************************************************************************************************
 * Private Functions Prototypes
 **********************************************************************************************************************/

/**
 * \brief TinyUSB deferred trampoline backing \ref usb_exec_sync.
 *
 * \param[in] arg Pointer to the caller-owned \ref usb_sync_ctx_t.
 */
static void usb_sync_trampoline(void *arg);

/**
 * \brief Deliver a notification bit to the registered listener for a CDC interface, if any.
 *
 * \param[in] interface CDC interface index reported by TinyUSB.
 * \param[in] bits      \c USB_CDC_NOTIF_* bit being raised.
 */
static void cdc_notify_listener(uint8_t interface, uint32_t bits);

/**
 * \brief Reset all per-CDC session latches, stall flags, and rings on mount or unmount.
 *
 * On RP2040/RP2350 TinyUSB runs with \c FORCE_VBUS_DETECT=1, so \c DCD_EVENT_UNPLUGGED never fires
 * and a USB bus reset (\c DCD_EVENT_BUS_RESET -> \c SET_CONFIGURATION) clears TinyUSB's internal
 * CDC \c line_state and FIFOs without invoking \c tud_umount_cb or \c tud_cdc_line_state_cb(false).
 * Running the same cleanup on \c tud_mount_cb ensures every fresh enumeration starts cleanly.
 */
static void usb_reset_cdc_session_state(void);

/**
 * \brief USB FreeRTOS task body: initialise TinyUSB once and pump \c tud_task forever.
 *
 * \param[in] param Unused FreeRTOS parameter.
 */
_Noreturn static void usb_task_thread(void *param);

/**********************************************************************************************************************
 * Private Functions
 **********************************************************************************************************************/

static void __not_in_flash_func(usb_sync_trampoline)(void *arg)
{
    usb_sync_ctx_t *const ctx = (usb_sync_ctx_t *)arg;
    if (ctx == NULL) {
        return;
    }

    usb_sync_fn_t fn = NULL;
    void *param = NULL;
    uint32_t seq = 0U;
    bool notify_done = false;

    portENTER_CRITICAL();
    seq = ctx->req_seq;
    if (ctx->state == USB_SYNC_STATE_PENDING) {
        ctx->state = USB_SYNC_STATE_RUNNING;
        fn = ctx->fn;
        param = ctx->param;
    } else if (ctx->state == USB_SYNC_STATE_CANCELLED) {
        ctx->state = USB_SYNC_STATE_IDLE;
        ctx->done_seq = seq;
        notify_done = true;
    } else {
        /* Request already ran or was cancelled cleanly by an earlier trampoline invocation. */
    }
    portEXIT_CRITICAL();

    if (fn != NULL) {
        fn(param);
        portENTER_CRITICAL();
        ctx->state = USB_SYNC_STATE_IDLE;
        ctx->done_seq = seq;
        portEXIT_CRITICAL();
        notify_done = true;
    }

    if ((notify_done) && (ctx->done_sem != NULL)) {
        (void)xSemaphoreGive(ctx->done_sem);
    }
}

static void __not_in_flash_func(cdc_notify_listener)(uint8_t interface, uint32_t bits)
{
    if (interface >= USB_CDC_NUM) {
        return;
    }

    const usb_cdc_listener_t *const listener = &s_cdc_listeners[interface];
    const uint32_t accepted = (listener->accept_mask & bits);
    if ((listener->task != NULL) && (accepted != 0U)) {
        xTaskNotify(listener->task, accepted, eSetBits);
    }
}

static void usb_reset_cdc_session_state(void)
{
    /* TinyUSB preserves line coding across bus resets and reports it via GET_LINE_CODING. */
    cdc_line_coding_t coding[USB_CDC_NUM] = {0};
    for (uint8_t cdc = 0U; cdc < USB_CDC_NUM; cdc++) {
        tud_cdc_n_get_line_coding(cdc, &coding[cdc]);
    }

    portENTER_CRITICAL();
    for (uint8_t cdc = 0U; cdc < USB_CDC_NUM; cdc++) {
        s_cdc_dtr[cdc] = false;
        s_cdc_line_coding[cdc] = coding[cdc];
    }
    portEXIT_CRITICAL();
    gdb_if_usb_line_state_cb(false);
    target_serial_usb_umount_cb();
#if defined(PLATFORM_HAS_TRACESWO)
    traceswo_usb_umount_cb();
#endif
    usb_config_updated = true;

    /* Notify listeners only after DTR, ring resets, and disconnect sequence numbers are published. */
    for (uint8_t cdc = 0U; cdc < USB_CDC_NUM; cdc++) {
        cdc_notify_listener(cdc, USB_CDC_NOTIF_LINE_STATE_UPDATE);
    }
}

_Noreturn static void usb_task_thread(void *param)
{
    (void)param;

    tusb_init();
    s_usb_ready = true;
    __dmb();
    if (s_usb_ready_sem != NULL) {
        (void)xSemaphoreGive(s_usb_ready_sem);
    }

    while (1) {
        tud_task();
        /* BUS_RESET clears cfg_num without calling tud_umount_cb. A host may never
         * configure the device again, so release a held UART break now. */
        if ((s_cdc_session_open) && (!tud_mounted())) {
            s_cdc_session_open = false;
            usb_reset_cdc_session_state();
        }
    }
}

/**********************************************************************************************************************
 * Public Functions
 **********************************************************************************************************************/

/**
 * \brief TinyUSB callback for GET DEVICE DESCRIPTOR.
 *
 * \return Pointer to \c desc_device.
 */
uint8_t const *tud_descriptor_device_cb(void)
{
    return (uint8_t const *)(&desc_device);
}

/**
 * \brief TinyUSB callback for GET CONFIGURATION DESCRIPTOR.
 *
 * \param[in] index Configuration index requested (only one configuration is exposed).
 * \return Pointer to the descriptor blob, or \c NULL to stall an unknown configuration index.
 */
uint8_t const *tud_descriptor_configuration_cb(uint8_t index)
{
    return (index == 0U) ? desc_fs_configuration : NULL;
}

/**
 * \brief TinyUSB callback for GET STRING DESCRIPTOR; encodes ASCII to UTF-16 on demand.
 *
 * \param[in] index  String descriptor index.
 * \param[in] langid Requested language id (ignored, English-only).
 * \return Pointer to \c string_descriptor, or \c NULL when index is out of range.
 */
uint16_t const *tud_descriptor_string_cb(uint8_t index, uint16_t langid)
{
    (void)langid;

    if (index >= (sizeof(string_desc_arr) / sizeof(string_desc_arr[0]))) {
        return NULL;
    }

    size_t chr_count = 0;

    if (index == 0) {
        string_descriptor[1] = string_desc_arr[0][0] + ((uint16_t)(string_desc_arr[0][1]) << 8);
        chr_count = 1;
    } else {
        const char *str = string_desc_arr[index];
        chr_count = strlen(str);
        const size_t max_count = (sizeof(string_descriptor) / sizeof(string_descriptor[0])) - 1;
        /* In Debug builds, fail loudly when a string overflows the descriptor buffer so the
         * truncation does not silently lop off the tail of e.g. a board ident on new hardware. */
        assert(chr_count <= max_count);
        if (chr_count > max_count) {
            chr_count = max_count;
        }

        for (size_t i = 0; i < chr_count; i++) {
            string_descriptor[1 + i] = (uint16_t)(uint8_t)str[i];
        }
    }

    /* first byte is length (including header), second byte is string type */
    string_descriptor[0] = (uint16_t)((TUSB_DESC_STRING << 8) | (2 * chr_count + 2));

    return string_descriptor;
}

/**
 * \brief TinyUSB callback for GET BOS DESCRIPTOR.
 *
 * \return Pointer to \c desc_bos.
 */
uint8_t const *tud_descriptor_bos_cb(void)
{
    return desc_bos;
}

/**
 * \brief TinyUSB callback for vendor-specific control transfers; handles MS OS 2.0 descriptor requests.
 *
 * \param[in] rhport  Root hub port.
 * \param[in] stage   Control-transfer stage.
 * \param[in] request Control request.
 * \return \c true to acknowledge the transfer (or accept it during SETUP); \c false to stall.
 */
bool tud_vendor_control_xfer_cb(uint8_t rhport, uint8_t stage, tusb_control_request_t const *request)
{
    /* nothing to do with DATA & ACK stage */
    if (stage != CONTROL_STAGE_SETUP) {
        return true;
    }

    if ((request->bmRequestType_bit.type == TUSB_REQ_TYPE_VENDOR) &&
        (request->bmRequestType_bit.recipient == TUSB_REQ_RCPT_DEVICE) &&
        (request->bmRequestType_bit.direction == TUSB_DIR_IN) && (request->bRequest == MS_OS_20_VENDOR_CODE) &&
        (request->wValue == 0U) && (request->wIndex == MS_OS_20_DESCRIPTOR_INDEX)) {
        /* Get Microsoft OS 2.0 compatible descriptor */
        return tud_control_xfer(rhport, request, (void *)(uintptr_t)desc_ms_os_20, sizeof(desc_ms_os_20));
    }

    return false;
}

void usb_cdc_register_listener(usb_cdc_t cdc, TaskHandle_t task, uint32_t accept_mask)
{
    if (cdc >= USB_CDC_NUM) {
        return;
    }

    s_cdc_listeners[cdc].task = task;
    s_cdc_listeners[cdc].accept_mask = accept_mask;
}

void __not_in_flash_func(usb_cdc_notify_listener)(const usb_cdc_t cdc, const uint32_t bits)
{
    cdc_notify_listener((uint8_t)cdc, bits);
}

bool __not_in_flash_func(usb_cdc_get_dtr)(const usb_cdc_t cdc)
{
    if ((cdc >= USB_CDC_NUM) || (!usb_is_mounted())) {
        return USB_CDC_DTR_DEASSERTED;
    }

    return s_cdc_dtr[cdc];
}

bool usb_cdc_get_line_coding(const usb_cdc_t cdc, cdc_line_coding_t *const out)
{
    if ((cdc >= USB_CDC_NUM) || (out == NULL)) {
        return false;
    }

    portENTER_CRITICAL();
    *out = s_cdc_line_coding[cdc];
    portEXIT_CRITICAL();

    return true;
}

/**
 * \brief Block the calling task until TinyUSB device stack initialisation in \c usb_task_thread has completed.
 */
void usb_wait_ready(void)
{
    if ((!s_usb_ready) && (s_usb_ready_sem != NULL)) {
        (void)xSemaphoreTake(s_usb_ready_sem, portMAX_DELAY);
        (void)xSemaphoreGive(s_usb_ready_sem);
    }
    __dmb();
}

bool usb_is_usb_task(void)
{
    return ((s_usb_task_handle != NULL) && (xTaskGetCurrentTaskHandle() == s_usb_task_handle));
}

bool __not_in_flash_func(usb_exec_sync)(
    usb_sync_ctx_t *const ctx, const usb_sync_fn_t fn, void *const param, const uint32_t timeout_ms)
{
    if ((ctx == NULL) || (fn == NULL) || (ctx->done_sem == NULL) || (!s_usb_ready) ||
        (xPortIsInsideInterrupt() != pdFALSE)) {
        return false;
    }

    if (xTaskGetCurrentTaskHandle() == s_usb_task_handle) {
        fn(param);
        return true;
    }

    const TickType_t wait_ticks = PLATFORM_MS_TO_TICKS(timeout_ms);

    /* The cancelled event still owns this context until its trampoline has run. */
    portENTER_CRITICAL();
    const uint32_t drain_seq = ctx->req_seq;
    bool drain_done = ((ctx->state == USB_SYNC_STATE_IDLE) && (ctx->done_seq == drain_seq));
    portEXIT_CRITICAL();

    if (!drain_done) {
        TimeOut_t drain_timeout = {0};
        TickType_t drain_remaining = wait_ticks;
        vTaskSetTimeOutState(&drain_timeout);

        while (!drain_done) {
            (void)xSemaphoreTake(ctx->done_sem, drain_remaining);
            portENTER_CRITICAL();
            drain_done = ((ctx->state == USB_SYNC_STATE_IDLE) && (ctx->done_seq == drain_seq));
            portEXIT_CRITICAL();
            if ((!drain_done) && (xTaskCheckForTimeOut(&drain_timeout, &drain_remaining) != pdFALSE)) {
                return false;
            }
        }
    }

    (void)xSemaphoreTake(ctx->done_sem, 0);
    portENTER_CRITICAL();
    const uint32_t my_seq = ++ctx->req_seq;
    ctx->fn = fn;
    ctx->param = param;
    ctx->state = USB_SYNC_STATE_PENDING;
    portEXIT_CRITICAL();

    /* Never requeue a slow event: a duplicate can execute a later request ahead of intervening
     * USB events. TinyUSB 0.20.1 uses blocking task enqueue and has no return value. */
#if TUSB_VERSION_NUMBER < 2100
    usbd_defer_func(usb_sync_trampoline, ctx, false);
#else
    if (!usbd_defer_func(usb_sync_trampoline, ctx, false)) {
        portENTER_CRITICAL();
        ctx->state = USB_SYNC_STATE_IDLE;
        ctx->done_seq = my_seq;
        portEXIT_CRITICAL();
        return false;
    }
#endif

    TimeOut_t wait_timeout = {0};
    TickType_t remaining_ticks = wait_ticks;
    vTaskSetTimeOutState(&wait_timeout);

    while (1) {
        (void)xSemaphoreTake(ctx->done_sem, remaining_ticks);
        portENTER_CRITICAL();
        const bool seq_done = (ctx->done_seq == my_seq);
        portEXIT_CRITICAL();
        if (seq_done) {
            return true;
        }
        if (xTaskCheckForTimeOut(&wait_timeout, &remaining_ticks) != pdFALSE) {
            break;
        }
    }

    portENTER_CRITICAL();
    const bool completed_on_edge = (ctx->done_seq == my_seq);
    const usb_sync_state_e cur_state = ctx->state;
    if ((!completed_on_edge) && (cur_state == USB_SYNC_STATE_PENDING)) {
        ctx->state = USB_SYNC_STATE_CANCELLED;
    }
    portEXIT_CRITICAL();

    if (completed_on_edge) {
        return true;
    }

    if (cur_state == USB_SYNC_STATE_PENDING) {
        return false;
    }

    /* usb_task is executing fn(param) (or just finished before xSemaphoreGive); wait for my_seq completion. */
    while (1) {
        (void)xSemaphoreTake(ctx->done_sem, portMAX_DELAY);
        portENTER_CRITICAL();
        const bool seq_done = (ctx->done_seq == my_seq);
        portEXIT_CRITICAL();
        if (seq_done) {
            return true;
        }
    }
}

void __not_in_flash_func(tud_cdc_rx_cb)(uint8_t interface)
{
    if (interface == USB_CDC_GDB) {
        gdb_if_usb_rx_cb();
    } else if (interface == USB_CDC_TARGET_SERIAL) {
        target_serial_usb_rx_cb();
        cdc_notify_listener(interface, USB_CDC_NOTIF_USB_RX_AVAILABLE);
    } else {
        cdc_notify_listener(interface, USB_CDC_NOTIF_USB_RX_AVAILABLE);
    }
}

/**
 * \brief TinyUSB callback fired when a CDC IN transfer finishes; resumes GDB and target-serial TX paths.
 *
 * \param[in] interface CDC interface whose IN transfer completed.
 */
void __not_in_flash_func(tud_cdc_tx_complete_cb)(uint8_t interface)
{
    if (interface == USB_CDC_GDB) {
        gdb_if_usb_tx_complete_cb();
    } else if (interface == USB_CDC_TARGET_SERIAL) {
        target_serial_usb_tx_complete_cb();
    }
}

/**
 * \brief TinyUSB callback fired when the host updates DTR/RTS on a CDC interface; wakes consumer tasks.
 *
 * \param[in] interface CDC interface index.
 * \param[in] dtr       New DTR state.
 * \param[in] rts       New RTS state (unused).
 */
void tud_cdc_line_state_cb(uint8_t interface, bool dtr, bool rts)
{
    (void)rts;

    if (interface < USB_CDC_NUM) {
        s_cdc_dtr[interface] = dtr;
    }

    if (interface == USB_CDC_GDB) {
        gdb_if_usb_line_state_cb(dtr);
    } else if (interface == USB_CDC_TARGET_SERIAL) {
        target_serial_usb_line_state_cb(dtr);
    }

    cdc_notify_listener(interface, USB_CDC_NOTIF_LINE_STATE_UPDATE);
}

/**
 * \brief TinyUSB callback fired when the host changes line coding on a CDC interface.
 *
 * \param[in] interface     CDC interface index.
 * \param[in] p_line_coding New line-coding descriptor.
 */
void tud_cdc_line_coding_cb(uint8_t interface, cdc_line_coding_t const *p_line_coding)
{
    if ((interface < USB_CDC_NUM) && (p_line_coding != NULL)) {
        portENTER_CRITICAL();
        s_cdc_line_coding[interface] = *p_line_coding;
        portEXIT_CRITICAL();
    }

    cdc_notify_listener(interface, USB_CDC_NOTIF_LINE_CODING_UPDATE);
}

/**
 * \brief TinyUSB callback fired when the host sends a CDC \c SEND_BREAK request.
 *
 * \param[in] interface   CDC interface index.
 * \param[in] duration_ms Break duration in milliseconds (\c 0 clears, \c 0xFFFF holds indefinitely).
 */
void tud_cdc_send_break_cb(uint8_t interface, uint16_t duration_ms)
{
    if (interface == USB_CDC_TARGET_SERIAL) {
        target_serial_usb_send_break_cb(duration_ms);
    }
}

/**
 * \brief TinyUSB callback fired on enumeration completion; resets stale CDC state from prior bus resets.
 */
void tud_mount_cb(void)
{
    s_cdc_session_open = true;
    usb_reset_cdc_session_state();
}

/**
 * \brief TinyUSB callback fired when the device is unmounted; clears DTR and latches a config-update notice.
 */
void tud_umount_cb(void)
{
    s_cdc_session_open = false;
    usb_reset_cdc_session_state();
}

/**
 * \brief TinyUSB callback fired on USB bus suspend; latches config update and wakes CDC listeners.
 *
 * \param[in] remote_wakeup_en Whether the host enabled remote wakeup (unused).
 */
void tud_suspend_cb(bool remote_wakeup_en)
{
    (void)remote_wakeup_en;

    usb_config_updated = true;
    for (uint8_t cdc = 0U; cdc < USB_CDC_NUM; cdc++) {
        cdc_notify_listener(cdc, USB_CDC_NOTIF_LINE_STATE_UPDATE);
    }
}

/**
 * \brief TinyUSB callback fired when USB resumes from suspend; latches a config-update notice.
 */
void tud_resume_cb(void)
{
    usb_config_updated = true;
    gdb_if_usb_rx_cb();
    gdb_if_usb_tx_complete_cb();
    target_serial_usb_tx_complete_cb();
    if (tud_cdc_n_available(USB_CDC_TARGET_SERIAL) > 0U) {
        target_serial_usb_rx_cb();
        cdc_notify_listener(USB_CDC_TARGET_SERIAL, USB_CDC_NOTIF_USB_RX_AVAILABLE);
    }
#if defined(PLATFORM_HAS_TRACESWO)
    traceswo_usb_resume_cb();
#endif
}

uint16_t __not_in_flash_func(usb_get_config)(void)
{
    return tud_ready() ? USB_CONFIG_STATE_CONFIGURED : USB_CONFIG_STATE_UNCONFIGURED;
}

bool __not_in_flash_func(usb_is_mounted)(void)
{
    return tud_mounted();
}

bool usb_config_is_updated(void)
{
    return usb_config_updated;
}

void usb_config_clear_updated(void)
{
    usb_config_updated = false;
}

void blackmagic_usb_init(void)
{
    s_usb_ready = false;
    s_usb_ready_sem = xSemaphoreCreateBinary();
    if (s_usb_ready_sem == NULL) {
        panic("usb: ready sem");
    }

#if configUSE_CORE_AFFINITY
    const BaseType_t result = xTaskCreateAffinitySet(usb_task_thread, "usb_task", USB_TASK_STACK_SIZE, NULL,
        USB_TASK_PRIORITY, USB_TASK_CORE_AFFINITY, &s_usb_task_handle);
#else
    const BaseType_t result =
        xTaskCreate(usb_task_thread, "usb_task", USB_TASK_STACK_SIZE, NULL, USB_TASK_PRIORITY, &s_usb_task_handle);
#endif

    if (result != pdPASS) {
        panic("usb: task create");
    }
}
