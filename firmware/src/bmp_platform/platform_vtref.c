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
#include "hardware/adc.h"
#include "hardware/clocks.h"
#include "hardware/dma.h"
#include "hardware/irq.h"
#include "hardware/sync.h"
#include "dma_ex.h"

#include "FreeRTOS.h"
#include "task.h"
#include "timers.h"

#include "platform.h"
#include "gdb_packet.h"

/**********************************************************************************************************************
 * Private Definitions
 **********************************************************************************************************************/

#define ADC_TARGET_VOLTAGE_BUF_SIZE    (32U)   /**< Number of VTref ADC samples per DMA cycle (16 ms @ 2 ksps). */
#define ADC_TARGET_VOLTAGE_SAMPLE_RATE (2000U) /**< VTref ADC sample rate in Hz (2 ksps). */
#define ADC_TARGET_VOLTAGE_DENOM       (ADC_TARGET_VOLTAGE_BUF_SIZE * 128U) /**< Integer scaling denominator. */
#define ADC_TARGET_VOLTAGE_SETTLE_MS   (25U) /**< Rail settle + 16 ms ADC DMA window after TPWR toggle. */
#define TPWR_ENABLE_FAULT_RECHECK_MS   (5U)  /**< Confirmation delay (ms) before tripping fault on TPWR enable. */

/* Coarse plausibility limits for the probe's own 3.3 V output. */
#define TPWR_MIN_VOLTAGE     (26U)  /**< Lower bound in 100 mV units, for EN high only. */
#define TPWR_MAX_VOLTAGE     (40U)  /**< Upper bound in 100 mV units, for EN high only. */
#define TPWR_RAIL_TIMEOUT_MS (150U) /**< Allow settling and several 16 ms ADC windows before shutdown. */

/**
 * \brief Maximum VTref value (100 mV units) that fits the "X.X V" display format.
 */
#define PLATFORM_TARGET_VOLTAGE_MAX (99U)

/**
 * \brief Convert a sum of \ref ADC_TARGET_VOLTAGE_BUF_SIZE 8-bit ADC samples to target voltage in 100 mV units.
 *
 * Reference formula: V(100mV) = (((N / 256) * 3.3) * 2) * 10, where N is the average sample value
 * and the factor of 2 compensates for the on-board VTref voltage divider.
 * Substituting N = sum / ADC_TARGET_VOLTAGE_BUF_SIZE and rounding to nearest yields:
 * V(100mV) = ((sum * 33) + (denom / 2)) / (ADC_TARGET_VOLTAGE_BUF_SIZE * 128).
 *
 * \param[in] sum Sum of \ref ADC_TARGET_VOLTAGE_BUF_SIZE consecutive 8-bit ADC samples.
 * \return Target voltage in 100 mV units (e.g. \c 33 == 3.3 V).
 */
#define ADC_TARGET_VOLTAGE_FROM_SUM(sum) ((((sum) * 33U) + (ADC_TARGET_VOLTAGE_DENOM / 2U)) / ADC_TARGET_VOLTAGE_DENOM)

/**********************************************************************************************************************
 * Private Data
 **********************************************************************************************************************/

/**
 * \brief DMA channel for ADC-buffer transfers; written on Core 1 init, read in Core 0 DMA_IRQ_1.
 */
static volatile int adc_target_voltage_dma_chan = DMA_EX_CHANNEL_UNCLAIMED;
static volatile uint8_t adc_target_voltage_buf[ADC_TARGET_VOLTAGE_BUF_SIZE] = {
    0}; /**< Rolling buffer for VTref ADC readings. */

/**
 * \brief Latest target voltage in units of 100 mV; written from DMA_IRQ_1, read from task context.
 */
static volatile uint16_t target_voltage = 0;

/** Number of completed ADC windows. DMA IRQ is the only writer. */
static volatile uint32_t s_adc_windows = 0U;

#if defined(PLATFORM_HAS_POWER_SWITCH)
/**
 * \brief Sticky fault latch armed when \c platform_target_set_power(true) shuts power down after /FAULT confirms.
 *
 * Disabling the switch immediately releases its open-drain /FAULT output, so \ref platform_target_is_power_ok reads
 * \c true again before \c __wrap_command_process checks the result; this latch preserves the event across turnoff.
 */
static volatile bool s_tpwr_enable_fault_latched = false;

/**
 * \brief Monotonic transition counter serializing Core 1 \c tpwr commands against Core 0 fault shutdown.
 */
static volatile uint32_t s_tpwr_seq = 0U;

/** Last DMA window checked by the core 0 timer. */
static uint32_t s_adc_checked_window = 0U;

/** Time of last ADC progress, independently of EN and the voltage on the target. */
static uint32_t s_adc_valid_ms = 0U;

/** Latched by the timer until a new valid conversion replaces stale readings. */
static volatile bool s_adc_stale = false;

/** Millisecond timestamp of the rising EN edge or the last fresh, plausible reading. */
static uint32_t s_tpwr_last_good_ms = 0U;
#endif

/**********************************************************************************************************************
 * Private Functions Prototypes
 **********************************************************************************************************************/

/**
 * \brief DMA IRQ handler for the VTref ADC sampler.
 *
 * Averages \c adc_target_voltage_buf into \c target_voltage and rearms.
 */
static void adc_target_voltage_dma_handler(void);

#if defined(PLATFORM_HAS_POWER_SWITCH)
/**
 * \brief Wait in task context for an entire newly sampled VTref window.
 *
 * \return True on DMA progress, false on timeout.
 */
static bool adc_target_wait_full_window(void);

/**
 * \brief Verify continuous conversion on the expected VTref channel without consuming FIFO data.
 *
 * \param[in] info Active board's VTref pin map.
 * \return True if the ADC is running on the expected channel with no current conversion error.
 */
static bool adc_target_source_valid(const platform_vtref_info_t *info);

/**
 * \brief Check the probe's own 3.3 V output after enabling TPWR.
 *
 * \param[in] voltage Latest averaged reading in 100 mV units.
 * \return True within the coarse plausibility limits.
 */
static bool tpwr_voltage_valid(uint16_t voltage);
#endif

/**********************************************************************************************************************
 * Private Functions
 **********************************************************************************************************************/

#if defined(PLATFORM_HAS_POWER_SWITCH)
static bool adc_target_source_valid(const platform_vtref_info_t *const info)
{
    const uint32_t adc_mask =
        (ADC_CS_EN_BITS | ADC_CS_START_MANY_BITS | ADC_CS_ERR_BITS | ADC_CS_AINSEL_BITS | ADC_CS_RROBIN_BITS);
    const uint32_t channel = (uint32_t)(info->adc_pin - ADC_BASE_PIN);
    const uint32_t expected = (ADC_CS_EN_BITS | ADC_CS_START_MANY_BITS | (channel << ADC_CS_AINSEL_LSB));
    return (adc_hw->cs & adc_mask) == expected;
}

static bool tpwr_voltage_valid(const uint16_t voltage)
{
    return (voltage >= TPWR_MIN_VOLTAGE) && (voltage <= TPWR_MAX_VOLTAGE);
}

static bool adc_target_wait_full_window(void)
{
    /* The window already in progress may include samples taken before the rail settled. */
    const uint32_t start = platform_time_ms();
    const uint32_t windows = s_adc_windows;
    while ((s_adc_windows - windows) < 2U) {
        if ((platform_time_ms() - start) >= (2U * ADC_TARGET_VOLTAGE_SETTLE_MS)) {
            return false;
        }
        platform_delay(1U);
    }
    __dmb();
    return true;
}
#endif

static void __not_in_flash_func(adc_target_voltage_dma_handler)(void)
{
    if ((adc_target_voltage_dma_chan == DMA_EX_CHANNEL_UNCLAIMED) ||
        (dma_channel_get_irq1_status((uint)adc_target_voltage_dma_chan) == false)) {
        return;
    }

    traceISR_ENTER();
    __dmb();

    uint32_t temp = 0;

    for (size_t i = 0; i < sizeof(adc_target_voltage_buf); i++) {
        temp += adc_target_voltage_buf[i];
    }

    temp = ADC_TARGET_VOLTAGE_FROM_SUM(temp);

    target_voltage = (uint16_t)(temp);
    __dmb();
    s_adc_windows++;

    dma_channel_acknowledge_irq1((uint)adc_target_voltage_dma_chan);
    dma_channel_set_read_addr((uint)adc_target_voltage_dma_chan, &adc_hw->fifo, false);
    dma_channel_set_write_addr((uint)adc_target_voltage_dma_chan, (void *)adc_target_voltage_buf, false);
    dma_channel_set_trans_count((uint)adc_target_voltage_dma_chan, sizeof(adc_target_voltage_buf), true);

    traceISR_EXIT();
}

/**********************************************************************************************************************
 * Public Functions
 **********************************************************************************************************************/

void platform_vtref_init(void)
{
    const platform_vtref_info_t *p_vtref_info = platform_get_vtref_info();

    if (p_vtref_info != NULL) {
        gpio_init(p_vtref_info->enable_pin);
        gpio_set_dir(p_vtref_info->enable_pin, GPIO_OUT);
        gpio_put(p_vtref_info->enable_pin, false);

        gpio_init(p_vtref_info->fault_pin);
        gpio_set_pulls(p_vtref_info->fault_pin, true, false);

        /* Init Vref voltage ADC */
        if (adc_target_voltage_dma_chan == DMA_EX_CHANNEL_UNCLAIMED) {
            adc_init();

            /* adc_gpio_init requires an ADC-capable GPIO; channel 4 (internal temp) is excluded. */
            assert(p_vtref_info->adc_pin >= ADC_BASE_PIN);
            assert(p_vtref_info->adc_pin < (ADC_BASE_PIN + NUM_ADC_CHANNELS - 1));

            adc_gpio_init(p_vtref_info->adc_pin);
            adc_select_input(p_vtref_info->adc_pin - ADC_BASE_PIN);

            /* Seed target_voltage immediately so POWER_CONFLICT_THRESHOLD works during the first 16 ms DMA window. */
            (void)adc_read();
            const uint32_t initial_sample_8bit = (uint32_t)(adc_read() >> 4U);
            target_voltage = (uint16_t)ADC_TARGET_VOLTAGE_FROM_SUM(initial_sample_8bit * ADC_TARGET_VOLTAGE_BUF_SIZE);

            adc_fifo_setup(true, true, 1, false, true);
            adc_fifo_drain();

            const uint32_t adc_clock = clock_get_hz(clk_adc);
            adc_set_clkdiv(((float)adc_clock / ADC_TARGET_VOLTAGE_SAMPLE_RATE) - 1);

            const int claimed_chan = dma_claim_unused_channel(true);
            dma_channel_config adc_dma_config = dma_channel_get_default_config((uint)claimed_chan);

            /* Reading from constant address, writing to incrementing byte addresses */
            channel_config_set_transfer_data_size(&adc_dma_config, DMA_SIZE_8);
            channel_config_set_read_increment(&adc_dma_config, false);
            channel_config_set_write_increment(&adc_dma_config, true);

            /* Pace transfers based on availability of ADC samples */
            channel_config_set_dreq(&adc_dma_config, DREQ_ADC);

            dma_channel_configure((uint)claimed_chan, &adc_dma_config, (void *)adc_target_voltage_buf, &adc_hw->fifo,
                sizeof(adc_target_voltage_buf), false);

            dma_channel_acknowledge_irq1((uint)claimed_chan);
            adc_target_voltage_dma_chan = claimed_chan;
            __dmb();

            /* The NVIC line itself was armed on core 0 by platform_vtref_irq_init; enabling the
             * channel here only routes this channel's completion onto it. */
            dma_irqn_set_channel_enabled(1U, (uint)claimed_chan, true);
            dma_channel_start((uint)claimed_chan);

#if defined(PLATFORM_HAS_POWER_SWITCH)
            s_adc_valid_ms = platform_time_ms();
#endif
            adc_run(true);
        }
    }
}

void platform_vtref_irq_init(void)
{
    /* Safe to arm before the channel exists: the handler returns while the channel is unclaimed. */
    irq_add_shared_handler(DMA_IRQ_1, adc_target_voltage_dma_handler, PICO_SHARED_IRQ_HANDLER_DEFAULT_ORDER_PRIORITY);
    irq_set_enabled(DMA_IRQ_1, true);
}

#if defined(PLATFORM_HAS_POWER_SWITCH)
/**
 * \brief Whether the target VTref enable line is currently asserted.
 *
 * \return \c true if the enable pin is driven high (target powered by probe); \c false otherwise.
 */
bool platform_target_get_power(void)
{
    const platform_vtref_info_t *p_vtref_info = platform_get_vtref_info();

    if ((p_vtref_info != NULL) && (p_vtref_info->enable_pin != PIN_NOT_CONNECTED)) {
        return gpio_get_out_level(p_vtref_info->enable_pin);
    }

    return false;
}

bool platform_target_is_power_ok(void)
{
    const platform_vtref_info_t *p_vtref_info = platform_get_vtref_info();

    if ((p_vtref_info != NULL) && (p_vtref_info->fault_pin != PIN_NOT_CONNECTED)) {
        return gpio_get(p_vtref_info->fault_pin);
    }

    return true;
}

bool platform_target_rail_timed_out(void)
{
    const platform_vtref_info_t *const info = platform_get_vtref_info();
    if (info == NULL) {
        return false;
    }

    const uint32_t now = platform_time_ms();
    const uint32_t window = s_adc_windows;
    if (window != s_adc_checked_window) {
        s_adc_checked_window = window;
        if (adc_target_source_valid(info)) {
            s_adc_valid_ms = now;
            s_adc_stale = false;
            if (tpwr_voltage_valid(target_voltage)) {
                s_tpwr_last_good_ms = now;
            }
        }
    }
    if ((now - s_adc_valid_ms) >= TPWR_RAIL_TIMEOUT_MS) {
        s_adc_stale = true;
    }
    return (now - s_tpwr_last_good_ms) >= TPWR_RAIL_TIMEOUT_MS;
}

bool platform_target_can_source_power(void)
{
    /* The original MioLink rev A connects TPS2553 ILIM to GND. The Pico carrier has a separate circuit. */
    return ((platform_get_vtref_info() != NULL) &&
        ((platform_hwtype() != PLATFORM_DEVICE_TYPE_MIOLINK) || (platform_hwversion() != PLATFORM_MIOLINK_REV_A)));
}

bool platform_target_consume_power_fault(void)
{
    const bool faulted = s_tpwr_enable_fault_latched;
    s_tpwr_enable_fault_latched = false;
    return faulted;
}

/**
 * \brief Enable or disable the target VTref output when the board supports it.
 *
 * \param[in] power \c true to drive VTref, \c false to release it.
 * \return \c true on success, \c false for unsupported hardware, VTref conflicts or switch faults.
 */
bool platform_target_set_power(const bool power)
{
    const platform_vtref_info_t *p_vtref_info = platform_get_vtref_info();
    /* Skip GDB output and settle delay from ISR or the FreeRTOS timer daemon (TPWR fault shutdown runs in Tmr Svc,
     * which feeds the watchdog and drives all software timers and must never block). */
    const bool user_task_ctx =
        ((xPortIsInsideInterrupt() == pdFALSE) && (xTaskGetCurrentTaskHandle() != xTimerGetTimerDaemonTaskHandle()));

    if (user_task_ctx) {
        s_tpwr_enable_fault_latched = false;
    }

    if ((p_vtref_info == NULL) || (p_vtref_info->enable_pin == PIN_NOT_CONNECTED)) {
        if (user_task_ctx) {
            /* Not gdb_out: BMDA's startup "!GP0#" calls here too, and an unsolicited 'O' packet stalls 6 s. */
            DEBUG_WARN("Target power control is not supported on this board!\n");
        }
        return false;
    }

    const uint32_t initial_seq = s_tpwr_seq;
    if (power) {
        if ((!user_task_ctx) || (!platform_target_can_source_power())) {
            return false;
        }
        /* START_MANY and RESULT can both remain unchanged if sampling stalls. */
        if ((!platform_target_get_power()) && (!adc_target_wait_full_window())) {
            return false;
        }
    }

    bool prev_power = false;
    uint32_t my_seq = 0U;

    portENTER_CRITICAL();
    if ((power) && ((platform_is_panic_halted()) || (initial_seq != s_tpwr_seq))) {
        portEXIT_CRITICAL();
        return false;
    }
    prev_power = gpio_get_out_level(p_vtref_info->enable_pin);
    if ((power) && (!prev_power)) {
        /* The last 16 ms DMA average can predate a newly connected rail. Read RESULT without
         * touching the FIFO. The 2:1 divider maps full scale to 66 units of 100 mV. */
        if ((!adc_target_source_valid(p_vtref_info)) || (target_voltage > POWER_CONFLICT_THRESHOLD) ||
            ((adc_hw->result * 66U) > ((ADC_RESULT_BITS + 1U) * POWER_CONFLICT_THRESHOLD))) {
            portEXIT_CRITICAL();
            return false;
        }
        /* A fault present before turn-on must not receive even the normal settling pulse. */
        if (!platform_target_is_power_ok()) {
            s_tpwr_enable_fault_latched = true;
            platform_tpwr_error_set();
            portEXIT_CRITICAL();
            return false;
        }
        /* Arm only on a rising edge. Repeated enable commands cannot postpone a shutdown. */
        s_tpwr_last_good_ms = platform_time_ms();
    }
    gpio_put(p_vtref_info->enable_pin, power);
    __dmb();
    if ((power) && (platform_is_panic_halted())) {
        gpio_put(p_vtref_info->enable_pin, false);
        portEXIT_CRITICAL();
        return false;
    }
    my_seq = ++s_tpwr_seq;
    /* Acknowledge the old fault before the timer can publish a newer one. */
    if (power) {
        platform_tpwr_error_clear();
    }
    portEXIT_CRITICAL();

    if ((power != prev_power) && (user_task_ctx)) {
        platform_delay(ADC_TARGET_VOLTAGE_SETTLE_MS);
        if (!power) {
            return adc_target_wait_full_window();
        }
    }

    if (power) {
        if ((s_tpwr_seq == my_seq) && (platform_target_get_power()) && (!platform_target_is_power_ok())) {
            platform_delay(TPWR_ENABLE_FAULT_RECHECK_MS);
        }
        /* Repeated enables also need a fresh rail check. EN and /FAULT do not confirm VTref. */
        const bool ready = (s_tpwr_seq == my_seq) && (platform_target_is_power_ok()) && (adc_target_wait_full_window());

        portENTER_CRITICAL();
        if ((!ready) || (s_tpwr_seq != my_seq) || (!platform_target_get_power()) || (!platform_target_is_power_ok()) ||
            (!adc_target_source_valid(p_vtref_info)) || (!tpwr_voltage_valid(target_voltage))) {
            if (s_tpwr_seq == my_seq) {
                gpio_put(p_vtref_info->enable_pin, false);
                s_tpwr_seq++;
                platform_tpwr_error_set();
            }
            s_tpwr_enable_fault_latched = true;
            portEXIT_CRITICAL();
            return false;
        }
        portEXIT_CRITICAL();
    }

    return true;
}
#endif /* PLATFORM_HAS_POWER_SWITCH */

/**
 * \brief Latest averaged target voltage in units of 100 mV.
 *
 * \return Voltage in 100 mV units (e.g. \c 33 ~ 3.3 V).
 */
uint32_t platform_target_voltage_sense(void)
{
    return target_voltage;
}

/**
 * \brief Format the target voltage as a short ASCII string ("3.3V", "FAULT!", "Not supported").
 *
 * \return Pointer to a statically managed string buffer.
 */
const char *platform_target_voltage(void)
{
    if (platform_get_vtref_info() == NULL) {
        return "Not supported";
    }

#if defined(PLATFORM_HAS_POWER_SWITCH)
    if ((s_adc_stale) || (!platform_target_is_power_ok())) {
        return "FAULT!";
    }
#endif

    static char ret[] = "0.0V";
    uint32_t val = platform_target_voltage_sense();
    if (val > PLATFORM_TARGET_VOLTAGE_MAX) {
        val = PLATFORM_TARGET_VOLTAGE_MAX;
    }
    ret[0] = '0' + val / 10U;
    ret[2] = '0' + val % 10U;

    return ret;
}
