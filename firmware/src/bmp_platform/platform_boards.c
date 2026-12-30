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

/**********************************************************************************************************************
 * Private Includes
 **********************************************************************************************************************/

#include "general.h"

#include "hardware/gpio.h"
#include "hardware/sync.h"
#include "pico/time.h"

#if PLATFORM_AUTO_DETECT
#include "hardware/adc.h"
#endif

#if defined(MIOLINK_CYW43_DRIVER) && (MIOLINK_CYW43_DRIVER == 1)
#include "pico/cyw43_arch.h"
#include "pico/async_context_freertos.h"

#include "FreeRTOS.h"
#include "task.h"
#endif

#include "platform.h"
#include "version.h"

#include "platform_ident_extra_info.h"

/**********************************************************************************************************************
 * Private Definitions
 **********************************************************************************************************************/

#define PLATFORM_IDENT_MIOLINK      "MioLink" PLATFORM_IDENT_EXTRA_INFO       /**< USB ident fragment, MioLink. */
#define PLATFORM_IDENT_MIOLINK_PICO "MioLink_Pico" PLATFORM_IDENT_EXTRA_INFO  /**< USB ident fragment, MioLink_Pico. */
#define PLATFORM_IDENT_PICO         "Pico" PLATFORM_IDENT_EXTRA_INFO          /**< USB ident fragment, Pico. */
#define PLATFORM_IDENT_PICO_W       "Pico W" PLATFORM_IDENT_EXTRA_INFO        /**< USB ident fragment, Pico W. */
#define PLATFORM_IDENT_UNKNOWN      "unknown board" PLATFORM_IDENT_EXTRA_INFO /**< USB ident fragment, no pin map. */

#if PLATFORM_IS_NON_MIOLINK_BOARD
#define BOARD_IDENT_NON_MIOLINK PICO_BOARD PLATFORM_IDENT_EXTRA_INFO /**< Fallback ident for generic Pico SDK boards. */
#endif

/**
 * \brief Format used to assemble \c board_ident, the USB iProduct string.
 *
 * Carries the MioLink version only: the descriptor is capped at \c USB_STRING_DESCRIPTOR_MAX_CHARS
 * and the full \c FIRMWARE_VERSION (with Black Magic and FreeRTOS versions) left one character
 * of headroom, so a longer tag or a \c -dirty suffix would have been cut silently. The full
 * string is still printed by \c monitor version through upstream \c BOARD_IDENT.
 */
#define BOARD_IDENT_FORMAT "Black Magic Probe (%s) " GIT_MIOLINK_VERSION

#define PLATFORM_HWVERSION_UNKNOWN (-1) /**< Sentinel meaning hardware version has not yet been latched. */

/**
 * \brief Settle time (microseconds) before reading a strap pin after enabling its internal pull-up.
 */
#define PLATFORM_STRAP_SETTLE_US (1000U)

/**
 * \brief Settle time (microseconds) between the discarded and the effective ADC sample during Pico/Pico W detection.
 */
#define PLATFORM_PICO_W_DETECT_ADC_SETTLE_US (100U)

/**********************************************************************************************************************
 * Private Data
 **********************************************************************************************************************/

/* Build-time board selection (PICO_BOARD): skip autodetect */
#if PLATFORM_AUTO_DETECT
static platform_device_type_t device_type = PLATFORM_DEVICE_TYPE_NOT_SET; /**< Cached board family; set at boot. */
#elif PLATFORM_BOARD_MIOLINK
static const platform_device_type_t device_type = PLATFORM_DEVICE_TYPE_MIOLINK; /**< Hard-coded board family. */
#elif PLATFORM_BOARD_MIOLINK_PICO
static const platform_device_type_t device_type = PLATFORM_DEVICE_TYPE_MIOLINK_PICO; /**< Hard-coded board family. */
#elif PLATFORM_PICO_BOARD
static const platform_device_type_t device_type = PLATFORM_DEVICE_TYPE_PICO; /**< Hard-coded board family. */
#elif PLATFORM_PICO_W_BOARD
static const platform_device_type_t device_type = PLATFORM_DEVICE_TYPE_PICO_W; /**< Hard-coded board family. */
#else
#error "Unable to determine device type"
#endif

#if PLATFORM_BOARD_MIOLINK || PLATFORM_BOARD_MIOLINK_PICO
/**
 * \brief \c true when \c MIOLINK_TYPE_PIN_0 matches the dedicated MioLink family build.
 */
static bool s_board_type_matches = false;
#endif

static const char *platform_ident_ptr = ""; /**< Short product name used by \c platform_ident(). */

#if defined(MIOLINK_CYW43_DRIVER) && (MIOLINK_CYW43_DRIVER == 1)
/**
 * \brief async_context backing the CYW43 driver; created here so its task can be pinned to core 0.
 */
static async_context_freertos_t s_cyw43_async_context = {0};

static bool s_cyw43_ready = false; /**< \c true after \c cyw43_arch_init succeeded; gates every LED access. */
#endif

/**********************************************************************************************************************
 * Private Functions Prototypes
 **********************************************************************************************************************/

#if defined(MIOLINK_CYW43_DRIVER) && (MIOLINK_CYW43_DRIVER == 1)
/**
 * \brief Bring up the CYW43 driver with its worker task pinned to core 0.
 *
 * The driver enables its GPIO IRQ from inside that task (\c async_context_execute_sync), so the
 * task's core is the core that services the CYW43 interrupt; pinning keeps it with the other I/O
 * interrupts and off core 1, which runs the GDB task and its PIO timing.
 *
 * \return \c true when the driver initialised.
 */
static bool platform_cyw43_init(void);
#endif

#if PLATFORM_IS_MIOLINK_BOARD
/**
 * \brief Sample \c MIOLINK_TYPE_PIN_0 with internal pull-up to distinguish MioLink from MioLink_Pico.
 *
 * \return \c true when strapped as MioLink (high); \c false when strapped low as MioLink_Pico.
 */
static bool platform_probe_miolink_type_strap(void);
#endif

/**********************************************************************************************************************
 * Private Functions
 **********************************************************************************************************************/

#if defined(MIOLINK_CYW43_DRIVER) && (MIOLINK_CYW43_DRIVER == 1)
static bool platform_cyw43_init(void)
{
    if (s_cyw43_ready) {
        return true;
    }

    async_context_freertos_config_t config = async_context_freertos_default_config();
    config.task_priority = CYW43_TASK_PRIORITY;
    config.task_stack_size = CYW43_TASK_STACK_SIZE;
#if configUSE_CORE_AFFINITY && (configNUMBER_OF_CORES > 1)
    config.task_core_id = 0;
#endif

    /* Suspend scheduling across init + core_num override so async_context_task cannot run on core 0
     * while core_num still holds core 1's id from async_context_freertos_init(). */
    vTaskSuspendAll();
    const bool inited = async_context_freertos_init(&s_cyw43_async_context, &config);
    if (inited) {
#if configUSE_CORE_AFFINITY && (configNUMBER_OF_CORES > 1)
        /* The SDK records the calling core here, but the driver asserts that its IRQ setup runs on the task's core. */
        s_cyw43_async_context.core.core_num = 0U;
        __dmb();
#endif
    }
    (void)xTaskResumeAll();

    if (!inited) {
        return false;
    }
    cyw43_arch_set_async_context(&s_cyw43_async_context.core);

    if (cyw43_arch_init() != PICO_OK) {
        cyw43_arch_set_async_context(NULL);
        async_context_deinit(&s_cyw43_async_context.core);
        s_cyw43_ready = false;
        return false;
    }

    s_cyw43_ready = true;
    return true;
}
#endif

#if PLATFORM_IS_MIOLINK_BOARD
static bool platform_probe_miolink_type_strap(void)
{
    gpio_init(MIOLINK_TYPE_PIN_0);
    gpio_set_pulls(MIOLINK_TYPE_PIN_0, true, false);
    busy_wait_us_32(PLATFORM_STRAP_SETTLE_US);

    const bool is_miolink = gpio_get(MIOLINK_TYPE_PIN_0);
    gpio_disable_pulls(MIOLINK_TYPE_PIN_0);

    return is_miolink;
}
#endif

/**
 * \brief Pin map used when the board cannot be identified: nothing is connected.
 *
 * Returned instead of \c NULL for strap combinations no pin map covers (see
 * \ref platform_board_is_identified). Every consumer already guards on
 * \ref PIN_NOT_CONNECTED, so an unidentified board drives no GPIO at all - in particular it
 * cannot switch target power on through a pin borrowed from another revision's map.
 */
static const platform_target_pins_t unknown_target_pins = {
    .tck = PIN_NOT_CONNECTED,
    .tms = PIN_NOT_CONNECTED,
    .tms_dir = PIN_NOT_CONNECTED,
    .tdi = PIN_NOT_CONNECTED,
    .tdo = PIN_NOT_CONNECTED,
    .uart_tx = PIN_NOT_CONNECTED,
    .uart_rx = PIN_NOT_CONNECTED,
    .reset = PIN_NOT_CONNECTED,
    .reset_state = false,
    .swd_pio_set_pin_base = PIN_NOT_CONNECTED,
    .swd_pio_set_pin_count = 0,
    .swd_pio_sideset_pin_count = 0,
    .swd_pio_sideset_pin_base = PIN_NOT_CONNECTED,
};

/**
 * \brief LED map used when the board cannot be identified: no LED is driven.
 */
static const platform_led_pins_t unknown_led_pins = {
    .act = PIN_NOT_CONNECTED,
    .ser = PIN_NOT_CONNECTED,
    .err = PIN_NOT_CONNECTED,
};

#if PLATFORM_AUTO_DETECT || PLATFORM_BOARD_MIOLINK

/**
 * \brief GPIO map for MioLink main board - hardware revision A target signals.
 */
static const platform_target_pins_t miolink_rev_a_target_pins = {
    .tck = MIOLINK_REVA_TARGET_TCK_PIN,
    .tms = MIOLINK_REVA_TARGET_TMS_PIN,
    .tms_dir = MIOLINK_REVA_TARGET_TMS_DIR_PIN,
    .tdi = MIOLINK_REVA_TARGET_TDI_PIN,
    .tdo = MIOLINK_REVA_TARGET_TDO_PIN,
    .uart_tx = MIOLINK_REVA_TARGET_UART_TX_PIN,
    .uart_rx = MIOLINK_REVA_TARGET_UART_RX_PIN,
    .reset = MIOLINK_REVA_TARGET_NRST_PIN,
    .reset_state = true,
    .swd_pio_set_pin_base = MIOLINK_REVA_TARGET_TMS_PIN,
    .swd_pio_set_pin_count = MIOLINK_REVA_SWD_PIO_SET_PIN_COUNT,
    .swd_pio_sideset_pin_count = MIOLINK_REVA_SWD_PIO_SIDESET_PIN_COUNT,
    .swd_pio_sideset_pin_base = MIOLINK_REVA_SWD_PIO_SIDESET_PIN_BASE,
};

/**
 * \brief GPIO map for MioLink rev A activity / serial / error LEDs.
 */
static const platform_led_pins_t miolink_rev_a_led_pins = {
    .act = MIOLINK_REVA_LED_ACT_PIN,
    .ser = MIOLINK_REVA_LED_SER_PIN,
    .err = MIOLINK_REVA_LED_ERR_PIN,
};

/**
 * \brief VTref monitoring pins / ADC channel for MioLink rev A.
 */
static const platform_vtref_info_t miolink_rev_a_vtref_info = {
    .enable_pin = MIOLINK_REVA_TARGET_VOLTAGE_ENABLE_PIN,
    .fault_pin = MIOLINK_REVA_TARGET_VOLTAGE_FAULT_PIN,
    .adc_pin = MIOLINK_REVA_TARGET_VOLTAGE_ADC_PIN,
};

/**
 * \brief GPIO map for MioLink main board - hardware revision B target signals.
 */
static const platform_target_pins_t miolink_rev_b_target_pins = {
    .tck = MIOLINK_REVB_TARGET_TCK_PIN,
    .tms = MIOLINK_REVB_TARGET_TMS_PIN,
    .tms_dir = MIOLINK_REVB_TARGET_TMS_DIR_PIN,
    .tdi = MIOLINK_REVB_TARGET_TDI_PIN,
    .tdo = MIOLINK_REVB_TARGET_TDO_PIN,
    .uart_tx = MIOLINK_REVB_TARGET_UART_TX_PIN,
    .uart_rx = MIOLINK_REVB_TARGET_UART_RX_PIN,
    .reset = MIOLINK_REVB_TARGET_NRST_PIN,
    .reset_state = true,
    .swd_pio_set_pin_base = MIOLINK_REVB_TARGET_TMS_PIN,
    .swd_pio_set_pin_count = MIOLINK_REVB_SWD_PIO_SET_PIN_COUNT,
    .swd_pio_sideset_pin_count = MIOLINK_REVB_SWD_PIO_SIDESET_PIN_COUNT,
    .swd_pio_sideset_pin_base = MIOLINK_REVB_SWD_PIO_SIDESET_PIN_BASE,
};

/**
 * \brief GPIO map for MioLink rev B activity / serial / error LEDs.
 */
static const platform_led_pins_t miolink_rev_b_led_pins = {
    .act = MIOLINK_REVB_LED_ACT_PIN,
    .ser = MIOLINK_REVB_LED_SER_PIN,
    .err = MIOLINK_REVB_LED_ERR_PIN,
};

/**
 * \brief VTref monitoring pins / ADC channel for MioLink rev B.
 */
static const platform_vtref_info_t miolink_rev_b_vtref_info = {
    .enable_pin = MIOLINK_REVB_TARGET_VOLTAGE_ENABLE_PIN,
    .fault_pin = MIOLINK_REVB_TARGET_VOLTAGE_FAULT_PIN,
    .adc_pin = MIOLINK_REVB_TARGET_VOLTAGE_ADC_PIN,
};
#endif

#if PLATFORM_AUTO_DETECT || PLATFORM_BOARD_MIOLINK_PICO

/**
 * \brief Target signal GPIO map for the MioLink_Pico carrier.
 */
static const platform_target_pins_t miolink_pico_target_pins = {
    .tck = MIOLINK_PICO_TARGET_TCK_PIN,
    .tms = MIOLINK_PICO_TARGET_TMS_PIN,
    .tms_dir = MIOLINK_PICO_TARGET_TMS_DIR_PIN,
    .tdi = MIOLINK_PICO_TARGET_TDI_PIN,
    .tdo = MIOLINK_PICO_TARGET_TDO_PIN,
    .uart_tx = MIOLINK_PICO_TARGET_UART_TX_PIN,
    .uart_rx = MIOLINK_PICO_TARGET_UART_RX_PIN,
    .reset = MIOLINK_PICO_TARGET_NRST_PIN,
    .reset_state = true,
    .swd_pio_set_pin_base = MIOLINK_PICO_TARGET_TMS_PIN,
    .swd_pio_set_pin_count = MIOLINK_PICO_SWD_PIO_SET_PIN_COUNT,
    .swd_pio_sideset_pin_count = MIOLINK_PICO_SWD_PIO_SIDESET_PIN_COUNT,
    .swd_pio_sideset_pin_base = MIOLINK_PICO_SWD_PIO_SIDESET_PIN_BASE,
};

/**
 * \brief LED GPIO map for the MioLink_Pico carrier.
 */
static const platform_led_pins_t miolink_pico_led_pins = {
    .act = MIOLINK_PICO_LED_ACT_PIN,
    .ser = MIOLINK_PICO_LED_SER_PIN,
    .err = MIOLINK_PICO_LED_ERR_PIN,
};

/**
 * \brief VTref monitoring pins / ADC channel for the MioLink_Pico carrier.
 */
static const platform_vtref_info_t miolink_pico_vtref_info = {
    .enable_pin = MIOLINK_PICO_TARGET_VOLTAGE_ENABLE_PIN,
    .fault_pin = MIOLINK_PICO_TARGET_VOLTAGE_FAULT_PIN,
    .adc_pin = MIOLINK_PICO_TARGET_VOLTAGE_ADC_PIN,
};
#endif

#if PLATFORM_AUTO_DETECT || PLATFORM_PICO_BOARD

/**
 * \brief Target signal GPIO map for the Raspberry Pi Pico used as a debug probe.
 */
static const platform_target_pins_t pico_target_pins = {
    .tck = PICO_TARGET_TCK_PIN,
    .tms = PICO_TARGET_TMS_PIN,
    .tms_dir = PIN_NOT_CONNECTED,
    .tdi = PICO_TARGET_TDI_PIN,
    .tdo = PICO_TARGET_TDO_PIN,
    .uart_tx = PICO_TARGET_UART_TX_PIN,
    .uart_rx = PICO_TARGET_UART_RX_PIN,
    .reset = PICO_TARGET_NRST_PIN,
    .reset_state = false,
    .swd_pio_set_pin_base = PICO_TARGET_TMS_PIN,
    .swd_pio_set_pin_count = PICO_SWD_PIO_SET_PIN_COUNT,
    .swd_pio_sideset_pin_count = PICO_SWD_PIO_SIDESET_PIN_COUNT,
    .swd_pio_sideset_pin_base = PICO_SWD_PIO_SIDESET_PIN_BASE,
};

/**
 * \brief LED GPIO map for the Raspberry Pi Pico used as a debug probe.
 */
static const platform_led_pins_t pico_led_pins = {
/* A named SDK board can use GP25 for a different peripheral. The automatic image detects a plain Pico. */
#if PLATFORM_AUTO_DETECT || (defined(PICO_DEFAULT_LED_PIN) && (PICO_DEFAULT_LED_PIN == PICO_LED_ACT_PIN))
    .act = PICO_LED_ACT_PIN,
#else
    .act = PIN_NOT_CONNECTED,
#endif
    .ser = PIN_NOT_CONNECTED,
    .err = PIN_NOT_CONNECTED,
};

#endif

#if PLATFORM_AUTO_DETECT || PLATFORM_PICO_W_BOARD

/**
 * \brief Target signal GPIO map for the Raspberry Pi Pico W used as a debug probe.
 */
static const platform_target_pins_t pico_w_target_pins = {
    .tck = PICO_W_TARGET_TCK_PIN,
    .tms = PICO_W_TARGET_TMS_PIN,
    .tms_dir = PIN_NOT_CONNECTED,
    .tdi = PICO_W_TARGET_TDI_PIN,
    .tdo = PICO_W_TARGET_TDO_PIN,
    .uart_tx = PICO_W_TARGET_UART_TX_PIN,
    .uart_rx = PICO_W_TARGET_UART_RX_PIN,
    .reset = PICO_W_TARGET_NRST_PIN,
    .reset_state = false,
    .swd_pio_set_pin_base = PICO_W_TARGET_TMS_PIN,
    .swd_pio_set_pin_count = PICO_W_SWD_PIO_SET_PIN_COUNT,
    .swd_pio_sideset_pin_count = PICO_W_SWD_PIO_SIDESET_PIN_COUNT,
    .swd_pio_sideset_pin_base = PICO_W_SWD_PIO_SIDESET_PIN_BASE,
};

/**
 * \brief LED GPIO map for the Raspberry Pi Pico W (no BMP-style status LEDs).
 */
static const platform_led_pins_t pico_w_led_pins = {
    .act = PIN_NOT_CONNECTED,
    .ser = PIN_NOT_CONNECTED,
    .err = PIN_NOT_CONNECTED,
};
#endif

/**********************************************************************************************************************
 * Public Data
 **********************************************************************************************************************/

char board_ident[BOARD_IDENT_LENGTH] = ""; /**< Full board identification string used by USB descriptors and GDB. */

/**********************************************************************************************************************
 * Public Functions
 **********************************************************************************************************************/

platform_device_type_t platform_hwtype(void)
{
    return device_type;
}

void platform_update_hwtype(void)
{
#if PLATFORM_AUTO_DETECT
    if (device_type == PLATFORM_DEVICE_TYPE_NOT_SET) {
        const int hwversion = platform_hwversion();

        if (hwversion == HWVERSION_PICO) {
            gpio_init(PICO_W_DETECT_CYW43_CS_PIN);
            gpio_set_dir(PICO_W_DETECT_CYW43_CS_PIN, GPIO_OUT);
            gpio_put(PICO_W_DETECT_CYW43_CS_PIN, false);

            adc_init();

            /* adc_gpio_init requires an ADC-capable GPIO; channel 4 (internal temp) is excluded. */
            assert(PICO_VSYS_PIN >= ADC_BASE_PIN);
            assert(PICO_VSYS_PIN < (ADC_BASE_PIN + NUM_ADC_CHANNELS - 1));

            adc_gpio_init(PICO_VSYS_PIN);
            gpio_pull_up(PICO_VSYS_PIN);
            adc_select_input(PICO_VSYS_PIN - ADC_BASE_PIN);

            /* Drop the first measurement to flush the ADC pipeline. */
            (void)adc_read();
            busy_wait_us_32(PLATFORM_PICO_W_DETECT_ADC_SETTLE_US);
            const uint16_t adc_result = adc_read();

            gpio_pull_up(PICO_W_DETECT_CYW43_CS_PIN);
            gpio_init(PICO_W_DETECT_CYW43_CS_PIN);

            gpio_disable_pulls(PICO_VSYS_PIN);
            gpio_init(PICO_VSYS_PIN);

            if (adc_result < PICO_W_DETECT_ADC_THRESHOLD) {
                device_type = PLATFORM_DEVICE_TYPE_PICO_W;
#if defined(MIOLINK_CYW43_DRIVER) && (MIOLINK_CYW43_DRIVER == 1)
                /* A failed driver init only costs the LED (s_cyw43_ready stays false); the probe
                 * itself keeps working, so this is not fatal. */
                (void)platform_cyw43_init();
#endif
            } else {
                /* GPIO25 is the activity LED on a plain Pico; clear the CS pull-up left from detection. */
                gpio_disable_pulls(PICO_W_DETECT_CYW43_CS_PIN);
                device_type = PLATFORM_DEVICE_TYPE_PICO;
            }
        } else {
            if (platform_probe_miolink_type_strap()) {
                device_type = PLATFORM_DEVICE_TYPE_MIOLINK;
            } else {
                device_type = PLATFORM_DEVICE_TYPE_MIOLINK_PICO;
            }
        }
    }
#elif PLATFORM_BOARD_MIOLINK
    if (platform_hwversion() != HWVERSION_PICO) {
        s_board_type_matches = platform_probe_miolink_type_strap();
    }
#elif PLATFORM_BOARD_MIOLINK_PICO
    if (platform_hwversion() != HWVERSION_PICO) {
        s_board_type_matches = (platform_probe_miolink_type_strap() == false);
    }
#elif PLATFORM_PICO_W_BOARD
#if defined(MIOLINK_CYW43_DRIVER) && (MIOLINK_CYW43_DRIVER == 1)
    (void)platform_cyw43_init();
#endif
#endif
}

#if defined(MIOLINK_CYW43_DRIVER) && (MIOLINK_CYW43_DRIVER == 1)
bool platform_cyw43_is_ready(void)
{
    return s_cyw43_ready;
}
#endif

/**
 * \brief Latch and return the encoded hardware revision number from \c HWVERSION_PIN_0/1 straps.
 *
 * Upstream declares this \c BMD_CONST_FUNC although the first call probes GPIOs. That holds up because the probe is
 * idempotent and its result cached, so the compiler merging or eliding later calls changes nothing.
 *
 * \return Hardware revision (\c PLATFORM_MIOLINK_REV_A, \c PLATFORM_MIOLINK_REV_B, or \c HWVERSION_PICO).
 */
int platform_hwversion(void)
{
#if PLATFORM_IS_MIOLINK_BOARD
    static int hwversion = PLATFORM_HWVERSION_UNKNOWN;

    if (hwversion == PLATFORM_HWVERSION_UNKNOWN) {
        gpio_init(HWVERSION_PIN_0);
        gpio_init(HWVERSION_PIN_1);

        gpio_set_pulls(HWVERSION_PIN_0, true, false);
        gpio_set_pulls(HWVERSION_PIN_1, true, false);

        busy_wait_us_32(PLATFORM_STRAP_SETTLE_US);

        const bool strap1_high = gpio_get(HWVERSION_PIN_1);
        const bool strap0_high = gpio_get(HWVERSION_PIN_0);

        hwversion = (strap1_high ? (1 << 1) : 0) | (strap0_high ? (1 << 0) : 0);
        hwversion++;

        /* HWVERSION_PIN_1 is tied to GND on every MioLink board, so one that also follows the pull-down
         * floats: a bare Pico with a load on HWVERSION_PIN_0. PIN_0 can't be tested this way (rev B
         * straps it with 100k, which the pull-down drags into the undefined band); a future revision
         * encoding 0b10 must strap PIN_1 high with 10k or less to stay distinguishable. */
        if ((strap1_high) && (!strap0_high)) {
            gpio_set_pulls(HWVERSION_PIN_1, false, true);
            busy_wait_us_32(PLATFORM_STRAP_SETTLE_US);

            if (gpio_get(HWVERSION_PIN_1) == false) {
                hwversion = HWVERSION_PICO;
            }
        }

        gpio_disable_pulls(HWVERSION_PIN_0);
        gpio_disable_pulls(HWVERSION_PIN_1);
    }

    return hwversion;
#else
    return HWVERSION_PICO;
#endif
}

const platform_target_pins_t *platform_get_target_pins(void)
{
    const platform_target_pins_t *p_pins = NULL;

    switch (device_type) {
#if PLATFORM_AUTO_DETECT || PLATFORM_BOARD_MIOLINK
    case PLATFORM_DEVICE_TYPE_MIOLINK: {
#if PLATFORM_BOARD_MIOLINK
        if (!s_board_type_matches) {
            break;
        }
#endif
        const int hw_version = platform_hwversion();
        if (hw_version == PLATFORM_MIOLINK_REV_A) {
            p_pins = &miolink_rev_a_target_pins;
        } else if (hw_version == PLATFORM_MIOLINK_REV_B) {
            p_pins = &miolink_rev_b_target_pins;
        }
        break;
    }
#endif

#if PLATFORM_AUTO_DETECT || PLATFORM_BOARD_MIOLINK_PICO
    case PLATFORM_DEVICE_TYPE_MIOLINK_PICO:
#if PLATFORM_BOARD_MIOLINK_PICO
        if (!s_board_type_matches) {
            break;
        }
#endif
        if (platform_hwversion() == PLATFORM_MIOLINK_REV_A) {
            p_pins = &miolink_pico_target_pins;
        }
        break;
#endif

#if PLATFORM_AUTO_DETECT || PLATFORM_PICO_BOARD
    case PLATFORM_DEVICE_TYPE_PICO:
        p_pins = &pico_target_pins;
        break;
#endif

#if PLATFORM_AUTO_DETECT || PLATFORM_PICO_W_BOARD
    case PLATFORM_DEVICE_TYPE_PICO_W:
        p_pins = &pico_w_target_pins;
        break;
#endif

    default:
        break;
    }

    /* Never hand back NULL: in a Release build the assert that used to guard this was compiled
     * out and platform_init went on to read the map from address 0, initialising GPIOs with
     * whatever it found there. */
    if (p_pins == NULL) {
        p_pins = &unknown_target_pins;
    }

    return p_pins;
}

const platform_led_pins_t *platform_get_led_pins(void)
{
    const platform_led_pins_t *p_pins = NULL;

    switch (device_type) {
#if PLATFORM_AUTO_DETECT || PLATFORM_BOARD_MIOLINK
    case PLATFORM_DEVICE_TYPE_MIOLINK: {
#if PLATFORM_BOARD_MIOLINK
        if (!s_board_type_matches) {
            break;
        }
#endif
        const int hw_version = platform_hwversion();
        if (hw_version == PLATFORM_MIOLINK_REV_A) {
            p_pins = &miolink_rev_a_led_pins;
        } else if (hw_version == PLATFORM_MIOLINK_REV_B) {
            p_pins = &miolink_rev_b_led_pins;
        }
        break;
    }
#endif

#if PLATFORM_AUTO_DETECT || PLATFORM_BOARD_MIOLINK_PICO
    case PLATFORM_DEVICE_TYPE_MIOLINK_PICO:
#if PLATFORM_BOARD_MIOLINK_PICO
        if (!s_board_type_matches) {
            break;
        }
#endif
        if (platform_hwversion() == PLATFORM_MIOLINK_REV_A) {
            p_pins = &miolink_pico_led_pins;
        }
        break;
#endif

#if PLATFORM_AUTO_DETECT || PLATFORM_PICO_BOARD
    case PLATFORM_DEVICE_TYPE_PICO:
        p_pins = &pico_led_pins;
        break;
#endif

#if PLATFORM_AUTO_DETECT || PLATFORM_PICO_W_BOARD
    case PLATFORM_DEVICE_TYPE_PICO_W:
        p_pins = &pico_w_led_pins;
        break;
#endif

    default:
        break;
    }

    if (p_pins == NULL) {
        p_pins = &unknown_led_pins;
    }

    return p_pins;
}

bool platform_board_is_identified(void)
{
    return (platform_get_target_pins() != &unknown_target_pins);
}

const platform_vtref_info_t *platform_get_vtref_info(void)
{
    const platform_vtref_info_t *p_vtref_info = NULL;

    switch (device_type) {
#if PLATFORM_AUTO_DETECT || PLATFORM_BOARD_MIOLINK
    case PLATFORM_DEVICE_TYPE_MIOLINK: {
#if PLATFORM_BOARD_MIOLINK
        if (!s_board_type_matches) {
            break;
        }
#endif
        /* An unknown revision (unidentified board) has no VTref circuit; NULL is the documented
         * "no monitor" answer and must stay reachable in Debug builds too. */
        const int hw_version = platform_hwversion();
        if (hw_version == PLATFORM_MIOLINK_REV_A) {
            p_vtref_info = &miolink_rev_a_vtref_info;
        } else if (hw_version == PLATFORM_MIOLINK_REV_B) {
            p_vtref_info = &miolink_rev_b_vtref_info;
        }
        break;
    }
#endif

#if PLATFORM_AUTO_DETECT || PLATFORM_BOARD_MIOLINK_PICO
    case PLATFORM_DEVICE_TYPE_MIOLINK_PICO:
#if PLATFORM_BOARD_MIOLINK_PICO
        if (!s_board_type_matches) {
            break;
        }
#endif
        if (platform_hwversion() == PLATFORM_MIOLINK_REV_A) {
            p_vtref_info = &miolink_pico_vtref_info;
        }
        break;
#endif

    default:
        break;
    }

    return p_vtref_info;
}

void platform_make_board_ident(void)
{
    /* An unidentified board (strap combination without a pin map) must say so on USB, where a
     * user without LEDs or morse can still see it. */
    if (platform_board_is_identified() == false) {
        platform_ident_ptr = PLATFORM_IDENT_UNKNOWN;
        snprintf(board_ident, sizeof(board_ident), BOARD_IDENT_FORMAT, platform_ident_ptr);
        return;
    }

    switch (platform_hwtype()) {
#if PLATFORM_AUTO_DETECT || PLATFORM_BOARD_MIOLINK
    case PLATFORM_DEVICE_TYPE_MIOLINK:
        platform_ident_ptr = PLATFORM_IDENT_MIOLINK;
        break;
#endif

#if PLATFORM_AUTO_DETECT || PLATFORM_BOARD_MIOLINK_PICO
    case PLATFORM_DEVICE_TYPE_MIOLINK_PICO:
        platform_ident_ptr = PLATFORM_IDENT_MIOLINK_PICO;
        break;
#endif

#if PLATFORM_AUTO_DETECT
    case PLATFORM_DEVICE_TYPE_PICO:
        platform_ident_ptr = PLATFORM_IDENT_PICO;
        break;

    case PLATFORM_DEVICE_TYPE_PICO_W:
        platform_ident_ptr = PLATFORM_IDENT_PICO_W;
        break;
#elif PLATFORM_PICO_BOARD
    case PLATFORM_DEVICE_TYPE_PICO:
        platform_ident_ptr = BOARD_IDENT_NON_MIOLINK;
        break;
#elif PLATFORM_PICO_W_BOARD
    case PLATFORM_DEVICE_TYPE_PICO_W:
        platform_ident_ptr = BOARD_IDENT_NON_MIOLINK;
        break;
#endif

    default:
        platform_ident_ptr = PLATFORM_IDENT_UNKNOWN;
        break;
    }

    snprintf(board_ident, sizeof(board_ident), BOARD_IDENT_FORMAT, platform_ident_ptr);
}

/**
 * \brief Short product-name string ("MioLink", "Pico", ...) without firmware version suffix.
 *
 * \return Internal pointer; valid for the lifetime of the program.
 */
const char *platform_ident(void)
{
    return platform_ident_ptr;
}
