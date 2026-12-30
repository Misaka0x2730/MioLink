# Find Git for version detection
find_package(Git QUIET)

function(_miolink_submodule_version SUBMODULE_DIR OUT_VAR)
    set(_ver "")
    if(GIT_FOUND AND EXISTS "${SUBMODULE_DIR}/.git")
        execute_process(
            COMMAND "${GIT_EXECUTABLE}" -C "${SUBMODULE_DIR}" describe --tags --always
            OUTPUT_VARIABLE _ver
            OUTPUT_STRIP_TRAILING_WHITESPACE
            ERROR_QUIET
            RESULT_VARIABLE _res)
        if(NOT _res EQUAL 0)
            set(_ver "")
        endif()
    endif()
    if(_ver STREQUAL "")
        set(_ver "unknown")
    endif()
    set(${OUT_VAR} "${_ver}" PARENT_SCOPE)
endfunction()

# ============================================================================
# FreeRTOS-Kernel setting up
# ============================================================================

# FreeRTOS-Kernel import
set(FREERTOS_KERNEL_PATH ${CMAKE_CURRENT_LIST_DIR}/FreeRTOS-Kernel)
include(${CMAKE_CURRENT_LIST_DIR}/FreeRTOS-Kernel/portable/ThirdParty/GCC/RP2040/FreeRTOS_Kernel_import.cmake)

# Generate version variable for FreeRTOS-Kernel
_miolink_submodule_version("${CMAKE_CURRENT_LIST_DIR}/FreeRTOS-Kernel" GIT_FREERTOS_REPO_VERSION)

# ============================================================================
# TinyUSB setting up
# ============================================================================

# TinyUSB library
set(TINYUSB_OPT_OS OPT_OS_FREERTOS)
set(PICO_TINYUSB_PATH ${CMAKE_CURRENT_LIST_DIR}/tinyusb)

# ============================================================================
# BlackMagic setting up
# ============================================================================

# BlackMagic library
add_library(blackmagic INTERFACE)

include(${CMAKE_CURRENT_LIST_DIR}/../cmake/bmp_targets.cmake)
include(${CMAKE_CURRENT_LIST_DIR}/../cmake/bmp_patches.cmake)
miolink_prepare_bmp("${CMAKE_CURRENT_LIST_DIR}/blackmagic" "${CMAKE_CURRENT_BINARY_DIR}/blackmagic")

# BlackMagic parameters (see blackmagic meson.build)
target_compile_definitions(blackmagic INTERFACE
    GDB_PACKET_BUFFER_SIZE=4096
    PC_HOSTED=0
    NO_LIBOPENCM3=1
    DFU_SERIAL_LENGTH=13
    SYSTICKHZ=1000
    ENABLE_RTT=1
    PLATFORM_IDENT_DYNAMIC=1
    # Probe firmware (not BMDA host app)
    CONFIG_BMDA=0
    # 32-bit pointer size for RP2040
    CONFIG_POINTER_SIZE=4

    # BlackMagic targets
    ${BMP_TARGET_DEFS}
)

# BlackMagic sources 
target_sources(blackmagic INTERFACE
    ${CMAKE_CURRENT_BINARY_DIR}/blackmagic/src/command.c
    ${CMAKE_CURRENT_LIST_DIR}/blackmagic/src/exception.c
    ${CMAKE_CURRENT_BINARY_DIR}/blackmagic/src/gdb_main.c
    ${CMAKE_CURRENT_BINARY_DIR}/blackmagic/src/gdb_packet.c
    ${CMAKE_CURRENT_LIST_DIR}/blackmagic/src/hex_utils.c
    ${CMAKE_CURRENT_LIST_DIR}/blackmagic/src/maths_utils.c
    ${CMAKE_CURRENT_BINARY_DIR}/blackmagic/src/remote.c
    ${CMAKE_CURRENT_BINARY_DIR}/blackmagic/src/rtt.c
    ${CMAKE_CURRENT_LIST_DIR}/blackmagic/src/timing.c
)

# BlackMagic target sources of the families selected in cmake/bmp_targets.cmake. adiv5_swd, adiv5_jtag,
# swdptap_generic and jtagtap_generic are never listed: local PIO implementations live in bmp_general and bmp_tap.
bmp_target_sources("${CMAKE_CURRENT_BINARY_DIR}/blackmagic/src/target" blackmagic_targets)
target_sources(blackmagic INTERFACE ${blackmagic_targets})

# Blackmagic include directories
target_include_directories(blackmagic INTERFACE ${CMAKE_CURRENT_LIST_DIR}/blackmagic/src/include)
target_include_directories(blackmagic INTERFACE ${CMAKE_CURRENT_BINARY_DIR}/blackmagic/src/target)

# Generate version variable for BlackMagic
_miolink_submodule_version("${CMAKE_CURRENT_LIST_DIR}/blackmagic" GIT_BMP_REPO_VERSION)

# ============================================================================
# SEGGER RTT setting up
# ============================================================================

# SEGGER RTT library
add_library(segger_rtt INTERFACE)

# Segger RTT include directories
target_include_directories(segger_rtt INTERFACE
    ${CMAKE_CURRENT_LIST_DIR}/SEGGER/RTT/RTT
)

# Segger RTT sources
target_sources(segger_rtt INTERFACE
    ${CMAKE_CURRENT_LIST_DIR}/SEGGER/RTT/RTT/SEGGER_RTT.c
    ${CMAKE_CURRENT_LIST_DIR}/SEGGER/RTT/RTT/SEGGER_RTT_printf.c
)

if(PICO_PLATFORM STREQUAL "rp2350-arm-s")
    target_sources(segger_rtt INTERFACE
        ${CMAKE_CURRENT_LIST_DIR}/SEGGER/RTT/RTT/SEGGER_RTT_ASM_ARMv7M.S
    )
endif()

# Link Segger RTT configuration library
target_link_libraries(segger_rtt INTERFACE
    segger_rtt_config
)

# ============================================================================
# SEGGER SysView setting up
# ============================================================================

# SEGGER SysView library
add_library(segger_sysview INTERFACE)

# Segger SysView include directories
target_include_directories(segger_sysview INTERFACE
    ${CMAKE_CURRENT_LIST_DIR}/SEGGER/SysView/SEGGER
    ${CMAKE_CURRENT_LIST_DIR}/SEGGER/SysView/SYSVIEW
    ${CMAKE_CURRENT_LIST_DIR}/SEGGER/SysView/Sample/FreeRTOSV11
)

# Segger SysView sources
target_sources(segger_sysview INTERFACE
    ${CMAKE_CURRENT_LIST_DIR}/SEGGER/SysView/SYSVIEW/SEGGER_SYSVIEW.c
    ${CMAKE_CURRENT_LIST_DIR}/SEGGER/SysView/Sample/FreeRTOSV11/SEGGER_SYSVIEW_FreeRTOS.c
)

# Link Segger RTT and SysView configuration libraries
target_link_libraries(segger_sysview INTERFACE
    segger_sysview_config
    segger_rtt
)