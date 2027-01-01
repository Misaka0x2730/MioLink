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
#include "pico/time.h"

#include "platform.h"
#include "platform_timing.h"

#include "FreeRTOS.h"
#include "task.h"

#include "command.h"
#include "target_internal.h"
#include "gdb_packet.h"
#include "jtagtap.h"
#include "tap_pio.h"
#if defined(PLATFORM_HAS_TRACESWO)
#include "swo.h"
#endif
#if defined(ENABLE_RTT)
#include "rtt.h"
#include "rtt_if_ex.h"
#endif
#include "target_serial.h"
#include "uart_bridge.h"

#include <errno.h>
#include <malloc.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

/**********************************************************************************************************************
 * Private Definitions
 **********************************************************************************************************************/

/** Upper bound on the number of FreeRTOS tasks reportable by \c monitor rtos_tasksinfo. */
#define RTOS_TASKSINFO_MAX_TASKS (16U)

/** Short wait (us) for Core 0 to confirm a UART-on-TDI/TDO rebind before printing status. */
#define UART_REBIND_CONFIRM_TIMEOUT_US (10000U)

/** Hold time (ms) keeping TDI low after releasing nRST so targets sample TDI=0 out of reset. */
#define TDI_LOW_RESET_HOLD_AFTER_MS (2U)

/** Maximum nRST pulse length (ms) accepted by both reset commands. */
#define RESET_MAX_PULSE_MS (60000U)

/**********************************************************************************************************************
 * Private Data
 **********************************************************************************************************************/

/**
 * \brief Linker symbol: upper bound of the newlib heap (\c _sbrk refuses to grow past it).
 */
extern char __StackLimit[];

/**********************************************************************************************************************
 * Private Functions Prototypes
 **********************************************************************************************************************/

/**
 * \brief \c monitor uart_on_tdi_tdo command handler. Toggles routing target serial through TDI/TDO pins.
 *
 * \param[in,out] target Active target (unused).
 * \param[in]     argc   Argument count from the command line.
 * \param[in]     argv   Argument vector.
 * \return \c true on a query or accepted request, \c false on invalid arguments or a pin conflict.
 */
static bool cmd_uart_on_tdi_tdo(target_s *target, int argc, const char **argv);

/**
 * \brief \c monitor rtos_heapinfo command handler. Prints free FreeRTOS heap to the GDB output channel.
 *
 * \param[in,out] target Active target (unused).
 * \param[in]     argc   Argument count (unused).
 * \param[in]     argv   Argument vector (unused).
 * \return Always \c true.
 */
static bool cmd_rtos_heapinfo(target_s *target, int argc, const char **argv);

/**
 * \brief \c monitor rtos_tasksinfo command handler. Prints running FreeRTOS tasks and their stack high-water marks.
 *
 * \param[in,out] target Active target (unused).
 * \param[in]     argc   Argument count (unused).
 * \param[in]     argv   Argument vector (unused).
 * \return Always \c true.
 */
static bool cmd_rtos_tasksinfo(target_s *target, int argc, const char **argv);

/**
 * \brief \c monitor uart_stats command handler. Prints receive errors and USB drops of the target-serial and SWO UARTs.
 *
 * \param[in,out] target Active target (unused).
 * \param[in]     argc   Argument count (unused).
 * \param[in]     argv   Argument vector (unused).
 * \return Always \c true.
 */
static bool cmd_uart_stats(target_s *target, int argc, const char **argv);

/**
 * \brief Upstream \c command_process symbol resolved by \c -Wl,--wrap=command_process.
 *
 * \param[in,out] target     Currently attached target, or \c NULL.
 * \param[in,out] cmd_buffer Mutable monitor command string.
 * \return \c 0 on success, \c -1 when unsupported, positive on failure.
 */
int __real_command_process(target_s *target, char *cmd_buffer);

/**
 * \brief Linker wrapper around upstream \c command_process for runtime board capability guards.
 *
 * Rejects \c monitor tpwr on boards without a power switch in \c auto_rp2040 builds (instead of
 * printing a false success) and drives TDI low via SIO for \c monitor tdi_low_reset when the JTAG
 * PIO transport is not active.
 *
 * \param[in,out] target     Currently attached target, or \c NULL.
 * \param[in,out] cmd_buffer Mutable monitor command string.
 * \return \c 0 on success, \c -1 when unsupported, positive on failure.
 */
int __wrap_command_process(target_s *target, char *cmd_buffer);

/**
 * \brief Check the optional clock argument and normalize upper-case K for the upstream parser.
 *
 * \param[in,out] args Mutable command tail following the frequency token.
 * \return \c true for a query or a single positive frequency that fits in 32 bits after scaling.
 */
static bool validate_frequency_argument(char *args);

/**
 * \brief Parse an optional unsigned argument with the same base as the upstream monitor command.
 *
 * \param[in] args Text following the command token.
 * \param[in] limit Largest accepted value.
 * \param[out] result Value, zero when omitted.
 * \return \c true for one valid number or no argument.
 */
static bool parse_optional_u32(const char *args, uint32_t limit, uint32_t *result);

#if defined(PLATFORM_HAS_TRACESWO)
/**
 * \brief Validate UART baud and optional ITM stream numbers before BMP changes the SWO session.
 *
 * \param[in] args Text following the enable token.
 * \param[out] raw True if the command requests raw vendor EP capture on success.
 * \return True if all tokens follow the UART SWO command grammar.
 */
static bool validate_swo_arguments(const char *args, bool *raw);
#endif

#if defined(ENABLE_RTT)
/**
 * \brief Reject malformed RTT arguments before upstream mutates the channel mask, search limits or polling rate.
 *
 * \param[in] arg Subcommand and trailing arguments, separated by spaces or tabs.
 * \param[in] len Length of the subcommand token.
 * \return True for a valid argument list or a subcommand that needs no numeric validation.
 */
static bool validate_rtt_arguments(const char *arg, size_t len);
#endif

#if defined(PLATFORM_HAS_POWER_SWITCH)
/**
 * \brief Handle TPWR locally so malformed and refused requests fail the monitor command.
 *
 * \param[in,out] args Mutable command tail after the TPWR token.
 * \return Zero on success, positive on failure.
 */
static int cmd_tpwr_local(char *args);
#endif

/**
 * \brief Execute \c monitor tdi_low_reset across both JTAG PIO and SIO paths with optional \c PULSE_LEN_MS.
 *
 * \param[in] arg_rest Pointer to the command tail after the \c tdi_low_reset token.
 * \return \c 0 on success, positive on failure.
 */
static int cmd_tdi_low_reset_local(const char *arg_rest);

/**********************************************************************************************************************
 * Public Data
 **********************************************************************************************************************/

/**
 * \brief Black Magic platform-specific monitor command table; consumed by upstream \c command.c.
 */
const command_s platform_cmd_list[] = {
    {"uart_on_tdi_tdo", cmd_uart_on_tdi_tdo, "Use UART pins on TDI and TDO (only in SWD mode): [enable|disable]"},
    {"rtos_heapinfo", cmd_rtos_heapinfo, "Print FreeRTOS and newlib (Black Magic malloc) heap usage"},
    {"rtos_tasksinfo", cmd_rtos_tasksinfo, "Print info about running tasks"},
    {"uart_stats", cmd_uart_stats, "Print receive error and USB drop counts of the target UART and SWO"},
    {NULL, NULL, NULL},
};

/**********************************************************************************************************************
 * Private Functions
 **********************************************************************************************************************/

static bool cmd_uart_on_tdi_tdo(target_s *target, int argc, const char **argv)
{
    (void)target;

    bool accepted = false;
    bool print_status = false;
    bool uart_on_tdi_tdo = false;

    if (argc == 1) {
        accepted = true;
        print_status = true;
    } else if (argc == 2) {
        if (parse_enable_or_disable(argv[1], &uart_on_tdi_tdo)) {
#if defined(PLATFORM_HAS_TRACESWO)
            const bool swo_active = (uart_on_tdi_tdo) && (swo_current_mode != swo_none);
#else
            const bool swo_active = false;
#endif
            print_status = true;
            if ((uart_on_tdi_tdo) && (platform_board_is_identified() == false)) {
                gdb_out("Board not identified (unknown hardware revision straps): "
                        "uart_on_tdi_tdo is unavailable\n");
            } else if (swo_active) {
                gdb_out("Disable SWO (monitor swo disable) before enabling UART on TDI and TDO!\n");
            } else {
                accepted = true;
                target_serial_use_uart_on_tdi_tdo(uart_on_tdi_tdo);
                if ((platform_board_is_identified()) && ((!uart_on_tdi_tdo) || (!target_serial_tap_holds_tdi_tdo()))) {
                    /* One tick can span 10 ms or arrive immediately. Measure the actual wait across ticks. */
                    const uint32_t started_us = time_us_32();
                    while ((time_us_32() - started_us) < UART_REBIND_CONFIRM_TIMEOUT_US) {
                        if (target_serial_uart_route_is_ready(uart_on_tdi_tdo)) {
                            break;
                        }
                        vTaskDelay(1U);
                    }
                }
            }
        }
    } else {
        gdb_out("Unrecognized command format\n");
    }

    if (print_status) {
        /* The binding follows the request asynchronously and is withheld while JTAG holds TDI/TDO. */
        const bool requested = target_serial_uart_on_tdi_tdo_is_used();
        const bool ready = target_serial_uart_route_is_ready(requested);
        const bool held_by_jtag = target_serial_tap_holds_tdi_tdo();
        const char *suffix = "";

        if ((requested) && (!ready)) {
            suffix = held_by_jtag ? " (not active yet: JTAG holds TDI/TDO)" : " (rebind pending)";
        } else if ((!requested) && (!ready) && (platform_board_is_identified())) {
            suffix = " (rebind pending)";
        }

        gdb_outf("UART pins on TDI and TDO (only in SWD mode): %s%s\n", requested ? "enabled" : "disabled", suffix);
    }

    return accepted;
}

static bool cmd_rtos_heapinfo(target_s *target, int argc, const char **argv)
{
    (void)target;
    (void)argc;
    (void)argv;

    gdb_outf("FreeRTOS heap (bytes): free %zu, minimum ever free %zu\n", xPortGetFreeHeapSize(),
        xPortGetMinimumEverFreeHeapSize());

    /* Black Magic allocates target/DP/AP structures and the flash write buffer from the newlib
     * heap, which grows through _sbrk up to __StackLimit; that is the budget that matters for
     * a 'load' into a target with a 4 KiB flash page buffer. */
    const struct mallinfo info = mallinfo();
    const uintptr_t brk = (uintptr_t)sbrk(0);
    const size_t sbrk_headroom = ((uintptr_t)__StackLimit > brk) ? ((uintptr_t)__StackLimit - brk) : 0U;
    gdb_outf("newlib heap (bytes): arena %zu, in use %zu, free in arena %zu, sbrk headroom %zu\n", (size_t)info.arena,
        (size_t)info.uordblks, (size_t)info.fordblks, sbrk_headroom);

    return true;
}

static bool cmd_uart_stats(target_s *target, int argc, const char **argv)
{
    (void)target;
    (void)argc;
    (void)argv;

    /* Break/parity/framing flags are only visible on the INT path (below the DMA baud threshold). */
    uart_bridge_rx_errors_t errors = {0};

#if defined(ENABLE_RTT)
    gdb_outf("RTT down: skipped on overflow %" PRIu32 "\n", rtt_if_skipped_bytes());
    gdb_outf("RTT down: unconfirmed after descriptor change %" PRIu32 "\n", rtt_if_uncertain_bytes());
    gdb_outf("RTT up: startup or timeout drops %" PRIu32 "\n", rtt_if_up_dropped());
#endif

    gdb_outf("Break/parity/framing counters cover IRQ mode only (below %u baud).\n",
        (unsigned)UART_BRIDGE_DEFAULT_RX_DMA_BAUDRATE_THRESHOLD);
    target_serial_get_rx_errors(&errors);
    gdb_outf("Target UART RX: overruns %" PRIu32 ", break/parity/framing errors %" PRIu32 ", dropped on USB %" PRIu32
             "\n",
        errors.overruns, errors.frame_errors, target_serial_get_usb_dropped());

#if defined(PLATFORM_HAS_TRACESWO)
    traceswo_get_rx_errors(&errors);
    gdb_outf("SWO UART RX: overruns %" PRIu32 ", break/parity/framing errors %" PRIu32 ", dropped on USB %" PRIu32 "\n",
        errors.overruns, errors.frame_errors, traceswo_get_usb_dropped());
#endif

    return true;
}

static bool cmd_rtos_tasksinfo(target_s *target, int argc, const char **argv)
{
    (void)target;
    (void)argc;
    (void)argv;

    TaskStatus_t task_status[RTOS_TASKSINFO_MAX_TASKS] = {0};
    const UBaseType_t populated = uxTaskGetSystemState(task_status, RTOS_TASKSINFO_MAX_TASKS, NULL);

    if (populated == 0U) {
        const UBaseType_t tasks_number = uxTaskGetNumberOfTasks();
        if (tasks_number > RTOS_TASKSINFO_MAX_TASKS) {
            gdb_outf("Too many tasks (%lu); bump RTOS_TASKSINFO_MAX_TASKS (=%u) and rebuild\n",
                (unsigned long)tasks_number, (unsigned)RTOS_TASKSINFO_MAX_TASKS);
        } else {
            gdb_out("Failed to read tasks info\n");
        }
    } else {
        gdb_outf("Total number of tasks: %lu\n", (unsigned long)populated);
        gdb_out("Name:                            Min free stack (bytes):\n");
        for (UBaseType_t i = 0; i < populated; i++) {
            gdb_outf("%-" MACRO_VALUE_STR(configMAX_TASK_NAME_LEN) "s %-5zu\n", task_status[i].pcTaskName,
                (size_t)task_status[i].usStackHighWaterMark * sizeof(StackType_t));
        }
    }

    return true;
}

static bool validate_frequency_argument(char *args)
{
    args += strspn(args, " \t");
    if (*args == '\0') {
        return true;
    }
    if ((*args < '0') || (*args > '9')) {
        return false;
    }

    errno = 0;
    char *end = NULL;
    const unsigned long value = strtoul(args, &end, 10);
    if ((errno == ERANGE) || (value == 0UL)) {
        return false;
    }

    char *const suffix = end;
    unsigned long scale = 1UL;
    if ((*end == 'k') || (*end == 'K')) {
        scale = 1000UL;
        end++;
    } else if (*end == 'M') {
        scale = 1000000UL;
        end++;
    }
    if (strncmp(end, "Hz", 2U) == 0) {
        end += 2;
    }
    if ((value > (UINT32_MAX / scale)) || (end[strspn(end, " \t")] != '\0')) {
        return false;
    }
    if (*suffix == 'K') {
        *suffix = 'k';
    }
    return true;
}

static bool parse_optional_u32(const char *args, const uint32_t limit, uint32_t *const result)
{
    *result = 0U;
    args += strspn(args, " \t");
    if (*args == '\0') {
        return true;
    }
    if ((*args < '0') || (*args > '9')) {
        return false;
    }
    errno = 0;
    char *end = NULL;
    const unsigned long value = strtoul(args, &end, 0);
    if ((errno == ERANGE) || (end == args) || (value > limit)) {
        return false;
    }
    if (end[strspn(end, " \t")] != '\0') {
        return false;
    }
    *result = (uint32_t)value;
    return true;
}

#if defined(PLATFORM_HAS_TRACESWO)
static bool validate_swo_arguments(const char *args, bool *const raw)
{
    bool decode = false;
    bool have_baud = false;
    size_t tokens = 2U; /* The command and its enable argument. */
    while (true) {
        args += strspn(args, " \t");
        if (*args == '\0') {
            *raw = !decode;
            return true;
        }
        /* BMP rejects oversized commands. Check before stopping the current trace session. */
        if (++tokens > MIOLINK_MONITOR_MAX_TOKENS) {
            return false;
        }
        const size_t len = strcspn(args, " \t");
        if ((!decode) && (strncmp(args, "decode", len) == 0)) {
            decode = true;
        } else {
            if (((!decode) && (have_baud)) || (*args < '0') || (*args > '9')) {
                return false;
            }
            errno = 0;
            char *end = NULL;
            const unsigned long value = strtoul(args, &end, 0);
            const uint32_t limit = decode ? 31U : UINT32_MAX;
            if ((errno == ERANGE) || (end != (args + len)) || (value > limit)) {
                return false;
            }
            have_baud = true;
        }
        args += len;
    }
}
#endif

#if defined(ENABLE_RTT)
static bool validate_rtt_arguments(const char *const arg, const size_t len)
{
    if (len == 0U) {
        return true;
    }
    if (strncmp(arg, "ident", len) == 0) {
        const char *const ident = arg + len + strspn(arg + len, " \t");
        return strcspn(ident, " \t") < sizeof(rtt_ident);
    }
    const bool channel = (strncmp(arg, "channel", len) == 0);
    const bool ram = (strncmp(arg, "ram", len) == 0);
    const bool poll = (strncmp(arg, "poll", len) == 0);
    if ((!channel) && (!ram) && (!poll)) {
        return true;
    }
    const char *cursor = arg + len;
    uint32_t values[3] = {0};
    size_t count = 0U;
    while (true) {
        cursor += strspn(cursor, " \t");
        if (*cursor == '\0') {
            break;
        }
        if ((*cursor == '-') || (*cursor == '+') || ((!channel) && (count >= 3U))) {
            return false;
        }
        char *end = NULL;
        errno = 0;
        const unsigned long value = strtoul(cursor, &end, ram ? 16 : 0);
        if ((errno == ERANGE) || (cursor == end) || ((*end != '\0') && (*end != ' ') && (*end != '\t'))) {
            return false;
        }
        if (channel) {
            if (value >= MAX_RTT_CHAN) {
                return false;
            }
        } else {
            values[count] = (uint32_t)value;
        }
        count++;
        cursor = end;
    }
    if ((count == 0U) || (channel)) {
        return true;
    }
    if (ram) {
        /* Both BMP scanners advance a 32-bit address by up to 128 bytes after the last read. */
        return (count == 2U) && (values[0] < values[1]) && (values[1] <= (UINT32_MAX - 127U));
    }
    return (count == 3U) && (values[1] >= 1U) && (values[0] >= values[1]) && (values[0] <= (uint32_t)(INT32_MAX / 2));
}
#endif

#if defined(PLATFORM_HAS_POWER_SWITCH)
static int cmd_tpwr_local(char *const args)
{
    if (platform_get_vtref_info() == NULL) {
        gdb_out("Target power control is not supported on this board\n");
        return 1;
    }

    char *state = NULL;
    const char *const arg = strtok_r(args, " \t", &state);
    if (arg == NULL) {
        gdb_outf("Target Power: %s\n", platform_target_get_power() ? "enabled" : "disabled");
        return 0;
    }
    if (strtok_r(NULL, " \t", &state) != NULL) {
        gdb_out("Usage: tpwr [enable|disable]\n");
        return 1;
    }

    bool enable = false;
    if (!parse_enable_or_disable(arg, &enable)) {
        return 1;
    }
    if ((enable) && (!platform_target_can_source_power())) {
        gdb_out("Target power sourcing is disabled on this board (check ILIM circuit).\n");
        return 1;
    }
    if ((enable) && (!platform_target_get_power()) && (platform_target_voltage_sense() > POWER_CONFLICT_THRESHOLD)) {
        gdb_outf("Target already powered (%s)\n", platform_target_voltage());
        return 1;
    }
    if (!platform_target_set_power(enable)) {
        if (platform_target_consume_power_fault()) {
            gdb_out("Target power fault detected: power disabled!\n");
        } else {
            gdb_out("Target power request refused. Check VTref.\n");
        }
        return 1;
    }
    gdb_outf("%s target power\n", enable ? "Enabling" : "Disabling");
    return 0;
}
#endif

static int cmd_tdi_low_reset_local(const char *const arg_rest)
{
    if (!platform_board_is_identified()) {
        gdb_out("Board not identified (unknown hardware revision straps): tdi_low_reset is unavailable\n");
        return 1;
    }

#if defined(PLATFORM_HAS_TRACESWO)
    if (swo_current_mode != swo_none) {
        gdb_out("Disable SWO (monitor swo disable) before running tdi_low_reset!\n");
        return 1;
    }
#endif

    const platform_target_pins_t *const target_pins = platform_get_target_pins();
    if ((target_pins == NULL) || (target_pins->tdi == PIN_NOT_CONNECTED) || (target_pins->reset == PIN_NOT_CONNECTED)) {
        gdb_out("tdi_low_reset is unavailable on this board (missing TDI or nRST pin)\n");
        return 1;
    }

    uint32_t pulse_len_ms = 0U;
    if (!parse_optional_u32(arg_rest, RESET_MAX_PULSE_MS, &pulse_len_ms)) {
        gdb_out("Usage: tdi_low_reset [PULSE_LEN_MS (0..60000)]\n");
        return 1;
    }

    const bool jtag_active = (tap_pio_get_transport() == TAP_PIO_TRANSPORT_JTAG);
    if ((jtag_active) && ((jtag_proc.jtagtap_next == NULL) || (!jtagtap_is_ready()))) {
        gdb_out("tdi_low_reset failed: JTAG TAP is not ready\n");
        return 1;
    }

    target_list_free();

    if (jtag_active) {
        (void)jtag_proc.jtagtap_next(true, false);
        /* The return value is TDO. Only the TAP fault latch tells us whether the shift completed. */
        if (!jtagtap_is_ready()) {
            gdb_out("tdi_low_reset failed: JTAG shift timed out\n");
            return 1;
        }
        platform_nrst_set_val(true);
        platform_delay(pulse_len_ms);
        platform_nrst_set_val(false);
        platform_delay(TDI_LOW_RESET_HOLD_AFTER_MS);
        return 0;
    }

    target_serial_pause_tdi_tdo();

    gpio_init(target_pins->tdi);
    gpio_put(target_pins->tdi, false);
    gpio_set_dir(target_pins->tdi, GPIO_OUT);

    platform_nrst_set_val(true);
    platform_delay(pulse_len_ms);
    platform_nrst_set_val(false);
    platform_delay(TDI_LOW_RESET_HOLD_AFTER_MS);

    gpio_set_dir(target_pins->tdi, GPIO_IN);
    gpio_set_pulls(target_pins->tdi, true, false);
    target_serial_resume_tdi_tdo();

    return 0;
}

/**********************************************************************************************************************
 * Public Functions
 **********************************************************************************************************************/

int __wrap_command_process(target_s *const target, char *const cmd_buffer)
{
    if (cmd_buffer != NULL) {
        char *tok = cmd_buffer;
        while ((*tok == ' ') || (*tok == '\t')) {
            tok++;
        }
        size_t tok_len = 0U;
        while ((tok[tok_len] != '\0') && (tok[tok_len] != ' ') && (tok[tok_len] != '\t')) {
            tok_len++;
        }

        if ((tok_len > 0U) && (tok_len <= strlen("frequency")) && (strncmp(tok, "frequency", tok_len) == 0)) {
            const size_t args_offset = (size_t)(tok - cmd_buffer) + tok_len;
            if (!validate_frequency_argument(cmd_buffer + args_offset)) {
                gdb_out("Usage: frequency [positive integer, optionally suffixed with k, K or M and Hz]\n");
                return 1;
            }
        }

        /* BMP matches even "s" against swd_scan first. Invalid IDs would fall back to a scan of all targets. */
        if ((tok_len > 0U) && ((strncmp(tok, "swd_scan", tok_len) == 0) || (strncmp(tok, "swdp_scan", tok_len) == 0))) {
            uint32_t id = 0U;
            if (!parse_optional_u32(tok + tok_len, UINT32_MAX, &id)) {
                gdb_out("Usage: swd_scan [TARGET_ID (unsigned 32-bit integer)]\n");
                return 1;
            }
        }

        /* Upstream reports success even when an invalid command leaves connect-under-reset unchanged. */
        if ((tok_len > 0U) && (strncmp(tok, "connect_rst", tok_len) == 0)) {
            const char *const arg = tok + tok_len + strspn(tok + tok_len, " \t");
            const size_t len = strcspn(arg, " \t");
            if (((strncmp(arg, "enable", len) != 0) && (strncmp(arg, "disable", len) != 0)) ||
                (arg[len + strspn(arg + len, " \t")] != '\0')) {
                gdb_out("Usage: connect_rst [enable|disable]\n");
                return 1;
            }
            if ((*arg == 'e') && (platform_get_target_pins()->reset == PIN_NOT_CONNECTED)) {
                gdb_out("Cannot connect under reset: nRST is unavailable on this board\n");
                return 1;
            }
        }

        /* "h" selects help. The timeout predicate is only defined for intervals below half a clock cycle. */
        if ((tok_len >= 2U) && (strncmp(tok, "halt_timeout", tok_len) == 0)) {
            uint32_t ms = 0U;
            if (!parse_optional_u32(tok + tok_len, INT32_MAX, &ms)) {
                gdb_out("Usage: halt_timeout [TIMEOUT_MS (0..2147483647)]\n");
                return 1;
            }
        }

        /* "r" selects reset before rtt in the upstream command table. */
        if ((tok_len > 0U) && (tok_len <= strlen("reset")) && (strncmp(tok, "reset", tok_len) == 0)) {
            uint32_t ms = 0U;
            if (!parse_optional_u32(tok + tok_len, RESET_MAX_PULSE_MS, &ms)) {
                gdb_out("Usage: reset [PULSE_LEN_MS (0..60000)]\n");
                return 1;
            }
            if (platform_get_target_pins()->reset == PIN_NOT_CONNECTED) {
                gdb_out("Cannot reset target: nRST is unavailable on this board\n");
                return 1;
            }
        }

#if defined(ENABLE_RTT)
        if ((tok_len >= 2U) && (tok_len <= 3U) && (strncmp(tok, "rtt", tok_len) == 0)) {
            const char *const rest = tok + tok_len;
            const char *const arg = rest + strspn(rest, " \t");
            const size_t len = strcspn(arg, " \t");
            if (!validate_rtt_arguments(arg, len)) {
                gdb_out("Expected RTT channel 0..15, ident <=15 bytes, RAM start < end <=ffffff80, "
                        "or poll MAXMS MINMS MAXERR (1 <= MINMS <= MAXMS <= 1073741823)\n");
                return 1;
            }
            /* "c" selects channel, "cb" selects cblock. command_process tokenizes in place. */
            const bool channel = ((len != 0U) && (len <= strlen("channel")) && (strncmp(arg, "channel", len) == 0));
            const bool search = ((len != 0U) &&
                (((len <= 5U) && (strncmp(arg, "ident", len) == 0)) ||
                    ((len <= 3U) && (strncmp(arg, "ram", len) == 0))));
            const bool enable = ((len > 0U) && (strncmp(arg, "enable", len) == 0));
#if defined(PLATFORM_HAS_TRACESWO)
            if ((enable) && (traceswo_uses_cdc())) {
                gdb_out("RTT not enabled: disable SWO decoding first (monitor swo disable)\n");
                return 1;
            }
#endif
            const bool poll =
                ((len > 0U) && (strncmp(arg, "poll", len) == 0) && (arg[len + strspn(arg + len, " \t")] != '\0'));
            /* A bare "d" selects disable. A manual detect should not wait for the old adaptive interval. */
            if ((len >= 2U) && (strncmp(arg, "detect", len) == 0) && (arg[len + strspn(arg + len, " \t")] == '\0')) {
                if ((target != NULL) && (target->flash_mode)) {
                    gdb_out("RTT detection unavailable while programming flash\n");
                    return 1;
                }
                rtt_poll_ms = 0U;
            }
            const bool was_auto = rtt_auto_channel;
            const int rc = __real_command_process(target, cmd_buffer);
            if ((rc == 0) && (channel)) {
                rtt_if_save_channels(was_auto);
            }
            if ((rc == 0) && (poll)) {
                rtt_poll_ms = MIN(MAX(rtt_poll_ms, rtt_min_poll_ms), rtt_max_poll_ms);
            }
            if ((rc == 0) && ((search) || (enable) || ((channel) && (rtt_auto_channel)))) {
                /* Only find_rtt builds the automatic channel mask and applies a new search range. */
                rtt_found = false;
                rtt_cbaddr = 0U;
                rtt_flag_skip = false;
                rtt_flag_block = false;
                rtt_poll_ms = 0U;
                if ((search) || (enable)) {
                    rtt_if_restart_input();
                }
            }
            /* Complete CDC ownership changes before the GDB server acknowledges this command. */
            rtt_if_publish_rx();
            return rc;
        }
#endif

#if defined(PLATFORM_HAS_POWER_SWITCH)
        /* Upstream cmd_list matches "targets" on bare "t"; "tp..." uniquely selects "tpwr". */
        if ((tok_len >= 2U) && (tok_len <= 4U) && (strncmp(tok, "tpwr", tok_len) == 0)) {
            return cmd_tpwr_local(tok + tok_len);
        }
#endif

#if defined(PLATFORM_HAS_TRACESWO)
        /* Upstream cmd_swo_enable() calls void swo_init() and unconditionally prints "Trace enabled..."
         * afterwards; reject precondition failures before __real_command_process to avoid false output. */
        const bool is_swo_cmd = (((tok_len == 3U) && (strncmp(tok, "swo", 3U) == 0)) ||
            ((tok_len >= 2U) && (tok_len <= strlen("traceswo")) && (strncmp(tok, "traceswo", tok_len) == 0)));
        if (is_swo_cmd) {
            const char *arg = (tok + tok_len);
            while ((*arg == ' ') || (*arg == '\t')) {
                arg++;
            }
            size_t arg_len = 0U;
            while ((arg[arg_len] != '\0') && (arg[arg_len] != ' ') && (arg[arg_len] != '\t')) {
                arg_len++;
            }
            const bool is_enable =
                ((arg_len > 0U) && (arg_len <= strlen("enable")) && (strncmp(arg, "enable", arg_len) == 0));
            if ((!is_enable) && (arg[arg_len + strspn(arg + arg_len, " \t")] != '\0')) {
                gdb_out("Usage: swo disable\n");
                return 1;
            }
            if (is_enable) {
                bool raw = false;
                if (!validate_swo_arguments(arg + arg_len, &raw)) {
                    gdb_out("Usage: swo enable [BAUDRATE] [decode [STREAM (0..31) ...]]\n");
                    return 1;
                }
#if defined(ENABLE_RTT)
                if ((!raw) && (rtt_enabled)) {
                    gdb_out("SWO decoding not enabled: disable RTT first (monitor rtt disable)\n");
                    return 1;
                }
#endif
                if (!platform_board_is_identified()) {
                    gdb_out("SWO not enabled: board not identified (unknown hardware revision straps)\n");
                    return 1;
                }
                if (target_serial_tap_holds_tdi_tdo()) {
                    gdb_out("SWO not enabled: TDI and TDO are in use by JTAG, switch to SWD first!\n");
                    return 1;
                }
                if (target_serial_uart_on_tdi_tdo_is_used()) {
                    gdb_out("SWO not enabled: disable UART on TDI and TDO first (monitor uart_on_tdi_tdo disable)!\n");
                    return 1;
                }
                /* Discard queued raw packets even when the new capture uses the decoder. */
                const bool vendor_ready = traceswo_prepare_raw_capture();
                if ((raw) && (!vendor_ready)) {
                    gdb_out("SWO stopped. Drain the previous vendor IN transfer and retry.\n");
                    return 1;
                }
            }
            const int rc = __real_command_process(target, cmd_buffer);
            if ((is_enable) && (swo_current_mode == swo_none)) {
                return 1;
            }
            return rc;
        }
#endif

        /* Upstream cmd_list matches "targets" on bare "t"; "td..." uniquely selects "tdi_low_reset". */
        if ((tok_len >= 2U) && (tok_len <= strlen("tdi_low_reset")) && (strncmp(tok, "tdi_low_reset", tok_len) == 0)) {
            return cmd_tdi_low_reset_local(tok + tok_len);
        }
    }

    return __real_command_process(target, cmd_buffer);
}
