# Keep the pinned Black Magic checkout intact. All target sources must see the
# same jtag_scan.h, including quoted includes resolved beside the source file.
function(miolink_prepare_bmp upstream output)
    if(NOT GIT_FOUND)
        message(FATAL_ERROR "Git is required to apply the MioLink Black Magic patches")
    endif()
    set(patches
        "${CMAKE_CURRENT_LIST_DIR}/../patches/blackmagic/blackmagic-gdb.patch"
        "${CMAKE_CURRENT_LIST_DIR}/../patches/blackmagic/blackmagic-attach.patch"
        "${CMAKE_CURRENT_LIST_DIR}/../patches/blackmagic/blackmagic-semihosting.patch"
        "${CMAKE_CURRENT_LIST_DIR}/../patches/blackmagic/blackmagic-rtt.patch"
        "${CMAKE_CURRENT_LIST_DIR}/../patches/blackmagic/blackmagic-memory.patch"
        "${CMAKE_CURRENT_LIST_DIR}/../patches/blackmagic/blackmagic-families.patch"
        "${CMAKE_CURRENT_LIST_DIR}/../patches/blackmagic/blackmagic-remote.patch"
        "${CMAKE_CURRENT_LIST_DIR}/../patches/blackmagic/blackmagic-jtag.patch")
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${patches})

    # Do not silently link a driver or include a header left over from an older checkout.
    file(GLOB files RELATIVE "${upstream}" CONFIGURE_DEPENDS
        "${upstream}/src/target/*.c" "${upstream}/src/target/*.h" "${upstream}/src/target/flashstub/*.stub")
    file(GLOB stale RELATIVE "${output}"
        "${output}/src/target/*.c" "${output}/src/target/*.h" "${output}/src/target/flashstub/*.stub")
    list(REMOVE_ITEM stale ${files})
    if(stale)
        message(FATAL_ERROR "Stale Black Magic files in ${output}: ${stale}. Use a fresh build directory.")
    endif()

    # Apply to fresh inputs on every configure. Publish only changed files so
    # a no-op reconfigure does not recompile every user of jtag_scan.h.
    set(stage "${output}-patch")
    set(inputs src/command.c src/rtt.c src/remote.c src/target/jtag_scan.c src/target/jtag_scan.h)
    list(APPEND inputs src/target/cortexm.c src/target/semihosting.c)
    list(APPEND inputs src/target/adiv5.c src/target/stm32f1.c src/target/stm32f4.c src/target/at32f43x.c)
    list(APPEND inputs src/gdb_main.c src/gdb_packet.c src/target/cortexar.c src/target/cortexa_armv8.c)
    list(APPEND inputs src/target/target_flash.c src/target/target_internal.h src/target/target.c src/target/adiv6.c)
    list(APPEND inputs src/target/lattice_isp_clock.c src/target/lattice_ecp5.c src/target/rp2040.c)
    list(APPEND inputs src/target/spi.c src/target/sfdp.c src/target/rp2350.c src/target/imxrt.c src/target/lpc43xx.c)
    list(APPEND inputs src/target/onboard_flash.c)
    foreach(path IN LISTS inputs)
        configure_file("${upstream}/${path}" "${stage}/${path}" COPYONLY)
    endforeach()
    execute_process(COMMAND "${GIT_EXECUTABLE}" apply --no-index ${patches}
        WORKING_DIRECTORY "${stage}" RESULT_VARIABLE status ERROR_VARIABLE error)
    if(NOT status EQUAL 0)
        message(FATAL_ERROR "Cannot apply Black Magic patches: ${error}")
    endif()
    foreach(path IN LISTS inputs)
        configure_file("${stage}/${path}" "${output}/${path}" COPYONLY)
    endforeach()

    list(REMOVE_ITEM files ${inputs})
    list(APPEND files src/remote.h)
    foreach(path IN LISTS files)
        configure_file("${upstream}/${path}" "${output}/${path}" COPYONLY)
    endforeach()
endfunction()
