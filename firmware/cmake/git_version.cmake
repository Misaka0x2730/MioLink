# Regenerates git_version.h at build time, run through `cmake -P` from firmware/CMakeLists.txt.
# The header is only touched when its text changed, so an unchanged version rebuilds nothing.

include("${CMAKE_CURRENT_LIST_DIR}/git_describe.cmake")
miolink_git_describe("${GIT_EXECUTABLE}" "${SOURCE_DIR}" GIT_MIOLINK_REPO_VERSION GIT_DESCRIBE_RESULT)

# Preserve a known version on transient Git errors. The clean target removes this
# BYPRODUCT even for exported sources, so a missing header must be recreated.
if(NOT GIT_DESCRIBE_RESULT EQUAL 0 OR GIT_MIOLINK_REPO_VERSION STREQUAL "")
    if(EXISTS "${OUTPUT}")
        return()
    endif()
    set(GIT_MIOLINK_REPO_VERSION "unknown")
endif()

configure_file("${TEMPLATE}" "${OUTPUT}")
