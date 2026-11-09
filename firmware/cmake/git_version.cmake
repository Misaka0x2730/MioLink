# Regenerates git_version.h at build time, run through `cmake -P` from firmware/CMakeLists.txt.
# The header is only touched when its text changed, so an unchanged version rebuilds nothing.

execute_process(COMMAND "${GIT_EXECUTABLE}" -C "${SOURCE_DIR}" describe --tags --always --dirty
    OUTPUT_VARIABLE GIT_MIOLINK_REPO_VERSION
    OUTPUT_STRIP_TRAILING_WHITESPACE
    ERROR_QUIET
    RESULT_VARIABLE GIT_DESCRIBE_RESULT)

# No repository (source archive) or a git failure: keep the header generated at configure time.
if(NOT GIT_DESCRIBE_RESULT EQUAL 0)
    return()
endif()

configure_file("${TEMPLATE}" "${OUTPUT}.tmp")
execute_process(COMMAND "${CMAKE_COMMAND}" -E copy_if_different "${OUTPUT}.tmp" "${OUTPUT}")
