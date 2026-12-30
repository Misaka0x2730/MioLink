# Configuration options for MioLink firmware

# ============================================================================
# Platform Options
# ============================================================================

set(PICO_BOARD "auto_rp2040" CACHE STRING
    "Pico SDK target board
    Options: auto_rp2040, miolink, miolink_pico, pico, pico_w, pico2, pico2_w,
             weact_studio_rp2040_2mb and others supported by the Pico SDK
    Default: auto_rp2040 (auto-detect at runtime on RP2040 boards)")

# ============================================================================
# FreeRTOS Options
# ============================================================================

# Default to single-core for Debug builds, dual-core otherwise
if(BUILD_TYPE STREQUAL "DEBUG")
    set(CONFIG_NUMBER_OF_CORES_DEFAULT "1")
else()
    set(CONFIG_NUMBER_OF_CORES_DEFAULT "2")
endif()

# An empty cache value means "follow the build type", resolved on every configure: caching the
# derived default would keep the core count of the first configure after CMAKE_BUILD_TYPE changes.
set(CONFIG_NUMBER_OF_CORES "" CACHE STRING
    "Number of MCU cores to use
    Valid values: 1 (single core), 2 (dual core), empty (follow the build type)
    Default: empty, i.e. 1 for Debug builds, 2 otherwise"
)

if(CONFIG_NUMBER_OF_CORES STREQUAL "")
    set(CONFIG_NUMBER_OF_CORES "${CONFIG_NUMBER_OF_CORES_DEFAULT}")
endif()

# These options become C integer literals. Reject leading zeros so the compiler cannot
# interpret decimal cache values as octal or silently change a validated size or tick rate.
if(NOT CONFIG_NUMBER_OF_CORES MATCHES "^[1-9][0-9]*$"
    OR (NOT CONFIG_NUMBER_OF_CORES EQUAL 1 AND NOT CONFIG_NUMBER_OF_CORES EQUAL 2))
    message(FATAL_ERROR "CONFIG_NUMBER_OF_CORES must be 1 or 2 without leading zeros, got: ${CONFIG_NUMBER_OF_CORES}")
endif()


set(CONFIG_FREERTOS_TICK_RATE_HZ "1000" CACHE STRING
    "FreeRTOS tick rate in Hz
    Default: 1000 (1ms tick)"
)

# Validate CONFIG_FREERTOS_TICK_RATE_HZ. Values above 1000 Hz make FreeRTOS portTICK_PERIOD_MS
# (1000 / configTICK_RATE_HZ) truncate to 0, breaking SEGGER SystemView time scaling and any
# code relying on portTICK_PERIOD_MS.
if(NOT CONFIG_FREERTOS_TICK_RATE_HZ MATCHES "^[1-9][0-9]*$"
    OR CONFIG_FREERTOS_TICK_RATE_HZ LESS 100
    OR CONFIG_FREERTOS_TICK_RATE_HZ GREATER 1000)
    message(FATAL_ERROR
        "CONFIG_FREERTOS_TICK_RATE_HZ must be 100..1000 without leading zeros, got: ${CONFIG_FREERTOS_TICK_RATE_HZ}")
endif()


# ============================================================================
# Debug & Tracing Options
# ============================================================================

option(CONFIG_ENABLE_SEGGER_RTT "Enable Segger RTT trace output in single-core debug builds" ON)
option(CONFIG_ENABLE_SEGGER_SYSVIEW "Enable Segger SystemView trace in single-core debug builds" ON)

# Override the local Segger flags to OFF when their prerequisites are not met, so the configuration
# summary and the consumers in firmware/CMakeLists.txt agree on the actual feature state. Cache
# values are left untouched, so a later reconfigure with valid prerequisites still honours the
# user's original intent.
if(CONFIG_ENABLE_SEGGER_RTT AND NOT BUILD_TYPE STREQUAL "DEBUG")
    message(STATUS "CONFIG_ENABLE_SEGGER_RTT=ON requires Debug build; disabling for this build.")
    set(CONFIG_ENABLE_SEGGER_RTT OFF)
endif()
if(CONFIG_ENABLE_SEGGER_RTT AND NOT CONFIG_NUMBER_OF_CORES EQUAL 1)
    message(STATUS "CONFIG_ENABLE_SEGGER_RTT=ON requires CONFIG_NUMBER_OF_CORES=1; disabling for this build.")
    set(CONFIG_ENABLE_SEGGER_RTT OFF)
endif()
if(CONFIG_ENABLE_SEGGER_SYSVIEW AND NOT BUILD_TYPE STREQUAL "DEBUG")
    message(STATUS "CONFIG_ENABLE_SEGGER_SYSVIEW=ON requires Debug build; disabling for this build.")
    set(CONFIG_ENABLE_SEGGER_SYSVIEW OFF)
endif()
if(CONFIG_ENABLE_SEGGER_SYSVIEW AND NOT CONFIG_NUMBER_OF_CORES EQUAL 1)
    message(STATUS "CONFIG_ENABLE_SEGGER_SYSVIEW=ON requires CONFIG_NUMBER_OF_CORES=1; disabling for this build.")
    set(CONFIG_ENABLE_SEGGER_SYSVIEW OFF)
endif()
if(CONFIG_ENABLE_SEGGER_SYSVIEW AND NOT CONFIG_ENABLE_SEGGER_RTT)
    message(FATAL_ERROR "CONFIG_ENABLE_SEGGER_SYSVIEW=ON requires CONFIG_ENABLE_SEGGER_RTT=ON")
endif()

# ============================================================================
# GDB Interface Options
# ============================================================================

set(CONFIG_GDB_IF_BUFFER_SIZE "1024" CACHE STRING
    "Size in bytes of each GDB CDC staging buffer (inbound and outbound)
    Default: 1024"
)

# Validate CONFIG_GDB_IF_BUFFER_SIZE. Two static buffers of this size live in RAM; the RP2040
# image is already close to its RAM limit, so the range is capped well below the 64 KiB a
# uint16_t could express.
if(NOT CONFIG_GDB_IF_BUFFER_SIZE MATCHES "^[1-9][0-9]*$"
    OR CONFIG_GDB_IF_BUFFER_SIZE LESS 64
    OR CONFIG_GDB_IF_BUFFER_SIZE GREATER 8192)
    message(FATAL_ERROR
        "CONFIG_GDB_IF_BUFFER_SIZE must be 64..8192 without leading zeros, got: ${CONFIG_GDB_IF_BUFFER_SIZE}")
endif()
math(EXPR _gdb_if_pow2_rem "${CONFIG_GDB_IF_BUFFER_SIZE} & (${CONFIG_GDB_IF_BUFFER_SIZE} - 1)")
if(NOT _gdb_if_pow2_rem EQUAL 0)
    message(FATAL_ERROR "CONFIG_GDB_IF_BUFFER_SIZE must be a power of 2, got: ${CONFIG_GDB_IF_BUFFER_SIZE}")
endif()

# ============================================================================
# SWO Trace Options
# ============================================================================

set(CONFIG_SWO_DECODE_BUFFER_SIZE "1024" CACHE STRING
    "Size in bytes of the ITM/SWO decoder staging buffer
    Default: 1024"
)

# Validate CONFIG_SWO_DECODE_BUFFER_SIZE. The decoder forwards only when the whole buffer fits
# into the CDC TX FIFO (CFG_TUD_CDC_TX_BUFSIZE = 2048 in config/tinyusb/tusb_config.h), so a
# larger buffer would never be flushed; traceswodecode.c re-checks this with a _Static_assert.
if(NOT CONFIG_SWO_DECODE_BUFFER_SIZE MATCHES "^[1-9][0-9]*$"
    OR CONFIG_SWO_DECODE_BUFFER_SIZE LESS 256
    OR CONFIG_SWO_DECODE_BUFFER_SIZE GREATER 2048)
    message(FATAL_ERROR
        "CONFIG_SWO_DECODE_BUFFER_SIZE must be 256..2048 without leading zeros, got: ${CONFIG_SWO_DECODE_BUFFER_SIZE}")
endif()

# ============================================================================
# Build Checks
# ============================================================================

option(MIOLINK_ENABLE_CYW43_LED "Link CYW43 driver and firmware blob for Pico W/Pico 2 W on-board LED" ON)
option(MIOLINK_WARNINGS_AS_ERRORS "Treat warnings in MioLink sources as errors (used by CI)" OFF)

# ============================================================================
# Print Configuration Summary
# ============================================================================

message(STATUS "=== MioLink Configuration ===")
message(STATUS "  Board: ${PICO_BOARD}")
message(STATUS "  Cores: ${CONFIG_NUMBER_OF_CORES}")
message(STATUS "  FreeRTOS tick: ${CONFIG_FREERTOS_TICK_RATE_HZ} Hz")
message(STATUS "  CYW43 LED support: ${MIOLINK_ENABLE_CYW43_LED}")
message(STATUS "  Segger RTT enabled: ${CONFIG_ENABLE_SEGGER_RTT}")
message(STATUS "  Segger SystemView enabled: ${CONFIG_ENABLE_SEGGER_SYSVIEW}")
message(STATUS "  GDB IF buffer size: ${CONFIG_GDB_IF_BUFFER_SIZE} bytes")
message(STATUS "  SWO decode buffer size: ${CONFIG_SWO_DECODE_BUFFER_SIZE} bytes")
message(STATUS "  Warnings as errors: ${MIOLINK_WARNINGS_AS_ERRORS}")
message(STATUS "============================")
