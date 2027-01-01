# ============================================================================
# Configure common project parameters that should be set before Pico SDK init
# ============================================================================

cmake_minimum_required(VERSION 3.15)

# The linker script, debug features and default core count are selected at configure time.
get_property(MIOLINK_MULTI_CONFIG GLOBAL PROPERTY GENERATOR_IS_MULTI_CONFIG)
if(MIOLINK_MULTI_CONFIG)
    if(NOT "${CMAKE_BUILD_TYPE}" STREQUAL "" AND "${CMAKE_CONFIGURATION_TYPES}" STREQUAL "")
        set(CMAKE_CONFIGURATION_TYPES "${CMAKE_BUILD_TYPE}" CACHE STRING "Single MioLink configuration" FORCE)
    endif()
    list(LENGTH CMAKE_CONFIGURATION_TYPES MIOLINK_CONFIG_COUNT)
    string(TOUPPER "${CMAKE_BUILD_TYPE}" MIOLINK_REQUESTED_TYPE)
    string(TOUPPER "${CMAKE_CONFIGURATION_TYPES}" MIOLINK_CONFIG_TYPE)
    if((NOT MIOLINK_CONFIG_COUNT EQUAL 1) OR
        (NOT MIOLINK_REQUESTED_TYPE STREQUAL "" AND NOT MIOLINK_REQUESTED_TYPE STREQUAL MIOLINK_CONFIG_TYPE))
        message(FATAL_ERROR
            "MioLink requires one configuration per build directory. Use -DCMAKE_CONFIGURATION_TYPES=Debug "
            "or -DCMAKE_CONFIGURATION_TYPES=Release and keep CMAKE_BUILD_TYPE consistent if set.")
    endif()
    set(CMAKE_BUILD_TYPE "${CMAKE_CONFIGURATION_TYPES}")
endif()

# Default single-config builds to Release when CMAKE_BUILD_TYPE is omitted so unoptimized (-O0) code
# is never linked against the RAM-resident release linker script.
if("${CMAKE_BUILD_TYPE}" STREQUAL "")
    set(CMAKE_BUILD_TYPE "Release" CACHE STRING "Build type (Debug, Release, RelWithDebInfo, MinSizeRel)" FORCE)
    message(STATUS "CMAKE_BUILD_TYPE not specified; defaulting to Release.")
endif()

# Save build type in uppercase for easier comparison
string(TOUPPER "${CMAKE_BUILD_TYPE}" BUILD_TYPE)
if(NOT BUILD_TYPE MATCHES "^(DEBUG|RELEASE|RELWITHDEBINFO|MINSIZEREL)$")
    message(FATAL_ERROR
        "Unsupported MioLink build type '${CMAKE_BUILD_TYPE}'. Use Debug, Release, RelWithDebInfo or MinSizeRel.")
endif()

# Use Pico SDK board selection; our board headers in boards/ are searched first (SDK appends its path).
set(PICO_BOARD_HEADER_DIRS ${CMAKE_CURRENT_LIST_DIR}/boards)

# Load all configuration options
include(${CMAKE_CURRENT_LIST_DIR}/cmake/options.cmake)

# Set deoptimized debug mode for debug builds
if(BUILD_TYPE STREQUAL "DEBUG")
    set(PICO_DEOPTIMIZED_DEBUG 1)
else()
    set(PICO_DEOPTIMIZED_DEBUG 0)
endif()

# Run RP2040 at the fastest officially supported system clock (200 MHz).
# Must be set before pico_sdk_init() so hardware_clocks picks the matching PLL setup
# from src/rp2_common/hardware_clocks/include/hardware/clocks.h.
# Note: this option is RP2040-only; on RP2350 the SDK ignores it and uses the default 150 MHz.
set(PICO_USE_FASTEST_SUPPORTED_CLOCK 1)

# ============================================================================
# Import Pico SDK (must run before project() so the toolchain is picked up)
# and define the project
# ============================================================================

# Import Pico SDK
include(${CMAKE_CURRENT_LIST_DIR}/external/pico_sdk.cmake)

# ============================================================================
# Project definition and Pico SDK initialization
# ============================================================================

# Project definition
project(MioLink C CXX ASM)

# Set C and C++ standards
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

# Include configuration
add_subdirectory(${CMAKE_CURRENT_LIST_DIR}/config)

# Include boards header
add_subdirectory(${CMAKE_CURRENT_LIST_DIR}/boards)

# TinyUSB RP2040 BSP sets CFG_TUSB_DEBUG=1 in Debug unless LOG is defined; TinyUSB's
# tu_printf() calls newlib printf() on core 0 / USB ISR, violating configUSE_NEWLIB_REENTRANT=0.
set(LOG 0)

# Import the remaining vendored libraries (FreeRTOS, TinyUSB, Black Magic, SEGGER).
# Must run before pico_sdk_init(): the SDK creates the tinyusb_common_base target
# during pico_sdk_init() and freezes PICO_TINYUSB_PATH and CFG_TUSB_OS at that
# point. external.cmake sets PICO_TINYUSB_PATH to the vendored TinyUSB copy and
# TINYUSB_OPT_OS to OPT_OS_FREERTOS; if it ran later, the SDK would silently
# fall back to its bundled lib/tinyusb and OPT_OS_PICO (non-blocking OSAL).
include(${CMAKE_CURRENT_LIST_DIR}/external/external.cmake)

# Filter RTT descriptors before BMP can consume an unconnected up channel, and commit down-channel
# batches synchronously when BMP finishes writing WrOff. Limit both adapters to rtt.c.
set_property(SOURCE "${CMAKE_CURRENT_BINARY_DIR}/blackmagic/src/rtt.c"
    APPEND PROPERTY COMPILE_DEFINITIONS target_mem32_read=miolink_rtt_read target_mem32_write=miolink_rtt_write)

# Keep BMP's timeout setter. Select the wrap-safe predicate in platform_timing.c even with LTO.
set_property(SOURCE "${CMAKE_CURRENT_LIST_DIR}/external/blackmagic/src/timing.c"
    APPEND PROPERTY COMPILE_DEFINITIONS platform_timeout_is_expired=bmp_legacy_timeout_is_expired)

# Select the MIT-licensed driver before the SDK defines its CYW43 targets.
if(PICO_CYW43_SUPPORTED AND MIOLINK_ENABLE_CYW43_LED)
    set(PICO_CYW43_DRIVER_PATH "${CMAKE_CURRENT_LIST_DIR}/external/cyw43-driver")
    if(NOT EXISTS "${PICO_CYW43_DRIVER_PATH}/src/cyw43.h")
        message(FATAL_ERROR
            "Missing CYW43 driver. Run 'git submodule update --init firmware/external/cyw43-driver' "
            "from the repository root or configure with -DMIOLINK_ENABLE_CYW43_LED=OFF.")
    endif()
endif()

# Initialize Pico SDK (must be after project)
pico_sdk_init()

if(PICO_PLATFORM STREQUAL "rp2350-riscv")
    message(FATAL_ERROR "MioLink does not support PICO_PLATFORM=rp2350-riscv (ARM Cortex-M only)")
endif()

# ============================================================================
# Create main executable target and configure common executable parameters
# ============================================================================

# Add executable target
add_executable(MioLink)

# Disable Pico SDK's UART output
pico_enable_stdio_uart(MioLink 0)

# Disable Pico SDK's default printf implementation
pico_set_printf_implementation(MioLink "compiler")

target_compile_definitions(MioLink PRIVATE
    PICO_STDIO_SHORT_CIRCUIT_CLIB_FUNCS=0
    # Black Magic checks its allocations and reports a failure to GDB; the Pico SDK wrapper would otherwise
    # panic on the first NULL (pico_malloc/malloc.c) and take the whole probe down.
    PICO_MALLOC_PANIC=0
    # A panic reboots the probe in Release and breaks into the debugger in Debug (bmp_platform/platform.c).
    PICO_PANIC_FUNCTION=miolink_panic
    CONFIG_NUMBER_OF_CORES=${CONFIG_NUMBER_OF_CORES}
    CONFIG_FREERTOS_TICK_RATE_HZ=${CONFIG_FREERTOS_TICK_RATE_HZ}
    CONFIG_GDB_IF_BUFFER_SIZE=${CONFIG_GDB_IF_BUFFER_SIZE}
    CONFIG_SWO_DECODE_BUFFER_SIZE=${CONFIG_SWO_DECODE_BUFFER_SIZE}
)

# ============================================================================
# Generate header files
# ============================================================================

# Generate platform_ident_extra_info.h for compile-time extra info
set(EXTRA_INFO "")
if(PICO_BOARD STREQUAL "auto_rp2040")
    set(EXTRA_INFO "${EXTRA_INFO}, auto-detect")
endif()
if(BUILD_TYPE STREQUAL "DEBUG")
    set(EXTRA_INFO "${EXTRA_INFO}, Debug Build")
endif()

configure_file(
        ${CMAKE_CURRENT_LIST_DIR}/headers_template/platform_ident_extra_info.h.in
        ${CMAKE_CURRENT_BINARY_DIR}/platform_ident_extra_info.h)

# Create version header from git tag (see cmake/git_describe.cmake for the tag selection rule).
include(${CMAKE_CURRENT_LIST_DIR}/cmake/git_describe.cmake)
miolink_git_describe("${GIT_EXECUTABLE}" "${CMAKE_CURRENT_LIST_DIR}" GIT_MIOLINK_REPO_VERSION GIT_DESCRIBE_RESULT)
if(GIT_MIOLINK_REPO_VERSION STREQUAL "")
    # Not a git work tree (copied or exported sources): never ship an empty version string.
    set(GIT_MIOLINK_REPO_VERSION "unknown")
endif()
configure_file(${CMAKE_CURRENT_LIST_DIR}/headers_template/git_version.h.in ${CMAKE_CURRENT_BINARY_DIR}/git_version.h)

# Keep the header current between configures, so the version follows commits and local edits without a CMake re-run.
if(GIT_FOUND)
    add_custom_target(miolink_git_version ALL
        COMMAND ${CMAKE_COMMAND}
            -DGIT_EXECUTABLE=${GIT_EXECUTABLE}
            -DSOURCE_DIR=${CMAKE_CURRENT_LIST_DIR}
            -DGIT_BMP_REPO_VERSION=${GIT_BMP_REPO_VERSION}
            -DGIT_FREERTOS_REPO_VERSION=${GIT_FREERTOS_REPO_VERSION}
            -DTEMPLATE=${CMAKE_CURRENT_LIST_DIR}/headers_template/git_version.h.in
            -DOUTPUT=${CMAKE_CURRENT_BINARY_DIR}/git_version.h
            -P ${CMAKE_CURRENT_LIST_DIR}/cmake/git_version.cmake
        BYPRODUCTS ${CMAKE_CURRENT_BINARY_DIR}/git_version.h
        COMMENT "Refreshing git_version.h"
        VERBATIM)
    add_dependencies(MioLink miolink_git_version)
endif()

message(STATUS "BlackMagic version: ${GIT_BMP_REPO_VERSION}")
message(STATUS "FreeRTOS-Kernel version: ${GIT_FREERTOS_REPO_VERSION}")
message(STATUS "MioLink version: ${GIT_MIOLINK_REPO_VERSION}")

# Add generated headers to target include directories
target_include_directories(MioLink PRIVATE ${CMAKE_CURRENT_BINARY_DIR})

# ============================================================================
# Select linker scripts
# ============================================================================

# FLASH region size comes from pico_flash_region.ld, generated by Pico SDK
# in the build directory based on PICO_FLASH_SIZE_BYTES, and pulled in by
# our linker scripts via INCLUDE "pico_flash_region.ld".
if(PICO_PLATFORM MATCHES "^rp2350")
    set(MIOLINK_MEMMAP_RELEASE ${CMAKE_CURRENT_LIST_DIR}/linker/memmap_rp2350_release.ld)
    set(MIOLINK_MEMMAP_DEBUG   ${CMAKE_CURRENT_LIST_DIR}/linker/memmap_rp2350_debug.ld)
else()
    set(MIOLINK_MEMMAP_RELEASE ${CMAKE_CURRENT_LIST_DIR}/linker/memmap_rp2040_release.ld)
    set(MIOLINK_MEMMAP_DEBUG   ${CMAKE_CURRENT_LIST_DIR}/linker/memmap_rp2040_debug.ld)
endif()

# ============================================================================
# Link other libraries
# ============================================================================

# Add source files
add_subdirectory(${CMAKE_CURRENT_LIST_DIR}/src)

# Warnings for MioLink's own sources only: the vendored code is not warning-free and is not ours to fix.
# The property has to be set here: source properties are scoped to the directory that creates the target.
file(GLOB_RECURSE MIOLINK_LOCAL_SOURCES CONFIGURE_DEPENDS "${CMAKE_CURRENT_LIST_DIR}/src/*.c")
set(MIOLINK_WARNING_OPTIONS -Wall -Wextra)
if(MIOLINK_WARNINGS_AS_ERRORS)
    list(APPEND MIOLINK_WARNING_OPTIONS -Werror)
endif()
set_source_files_properties(${MIOLINK_LOCAL_SOURCES} PROPERTIES COMPILE_OPTIONS "${MIOLINK_WARNING_OPTIONS}")

# Link boards library
target_link_libraries(MioLink PRIVATE
    boards
)

# Link MioLink firmware aggregate
target_link_libraries(MioLink PRIVATE
    miolink_firmware
)

# Link Pico SDK hardware libraries
target_link_libraries(MioLink PRIVATE 
    hardware_pio
    hardware_uart
    hardware_dma
    hardware_timer
    hardware_adc
    hardware_watchdog
)

# Link Pico SDK middleware libraries
target_link_libraries(MioLink PRIVATE
    pico_stdlib
    pico_unique_id
    pico_bootrom
)

# Link tinyusb libraries
target_link_libraries(MioLink PRIVATE
    tinyusb_config
    tinyusb_device
    tinyusb_additions
)

# Link FreeRTOS libraries
target_link_libraries(MioLink PRIVATE
    freertos_config
    FreeRTOS-Kernel
    FreeRTOS-Kernel-Heap4
)

# Link BlackMagic library
target_link_libraries(MioLink PRIVATE
    blackmagic
)

# ============================================================================
# Configure CYW43 support if Wi-Fi is supported by the board
# ============================================================================

if(PICO_CYW43_SUPPORTED)
    target_compile_definitions(MioLink PRIVATE
        PICO_CYW43_SUPPORTED=1
    )

    if(MIOLINK_ENABLE_CYW43_LED)
        target_compile_definitions(MioLink PRIVATE
            MIOLINK_CYW43_DRIVER=1
            CYW43_LWIP=0
            CYW43_USE_STATS=0
            # Silence CYW43 driver stdio logging: async_context_task runs on core 0 while
            # configUSE_NEWLIB_REENTRANT=0 confines newlib stdio to core 1, and cyw43 printf/puts
            # calls otherwise pull ~19 KiB of newlib vfprintf/dtoa into RP2040 .data RAM.
            PICO_CYW43_LOGGING_ENABLED=0
            CYW43_TASK_PRIORITY=1
            CYW43_TASK_STACK_SIZE=384
        )

        target_link_libraries(MioLink PRIVATE
            pico_cyw43_arch_sys_freertos
        )
    else()
        target_compile_definitions(MioLink PRIVATE
            MIOLINK_CYW43_DRIVER=0
        )
    endif()
else()
    target_compile_definitions(MioLink PRIVATE
        MIOLINK_CYW43_DRIVER=0
    )
endif()

# ============================================================================
# Configure debug parameters
# ============================================================================

if(BUILD_TYPE STREQUAL "DEBUG")
    # Enable debug mode
    target_compile_definitions(MioLink PRIVATE
        ENABLE_DEBUG=1
    )

    # Enable Segger RTT trace if debug is enabled and CONFIG_ENABLE_SEGGER_RTT is ON
    if(CONFIG_ENABLE_SEGGER_RTT)
        target_compile_definitions(MioLink PRIVATE
            ENABLE_SEGGER_RTT=1
        )
        target_link_libraries(MioLink PRIVATE
            segger_rtt
        )
    endif()

    if(CONFIG_ENABLE_SEGGER_SYSVIEW)
        target_compile_definitions(MioLink PRIVATE
            ENABLE_SEGGER_SYSVIEW=1
        )

        target_link_libraries(MioLink PRIVATE
            segger_sysview
        )
    endif()

    # Set debug linker script
    pico_set_linker_script(MioLink ${MIOLINK_MEMMAP_DEBUG})
else()
    # Disable debug mode
    target_compile_definitions(MioLink PRIVATE
        ENABLE_DEBUG=0
    )

    # On RP2350 the release script places .text in RAM (LMA in FLASH, see
    # memmap_rp2350_release.ld). pico_set_binary_type(copy_to_ram) sets the
    # PICO_TARGET_BINARY_TYPE property; the SDK's pico_standard_link uses it
    # to emit PICO_COPY_TO_RAM=1, which enables the crt0 entry in
    # data_cpy_table that copies .text from LMA to VMA at boot.
    if(PICO_PLATFORM MATCHES "^rp2350")
        pico_set_binary_type(MioLink copy_to_ram)
    endif()

    # Set release linker script (overrides the default binary-type-to-script
    # mapping that pico_set_binary_type would otherwise use).
    pico_set_linker_script(MioLink ${MIOLINK_MEMMAP_RELEASE})
endif()

# ============================================================================
# Configure link options
# ============================================================================

# Print memory usage after linking and wrap upstream command_process for runtime board command guards
target_link_options(MioLink PRIVATE
    -Xlinker --print-memory-usage
    -Wl,--wrap=command_process
)

# Add MioLink output
pico_add_extra_outputs(MioLink)