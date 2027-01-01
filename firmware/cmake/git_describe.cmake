# Version string of the MioLink work tree, shared by the configure step and cmake/git_version.cmake.
#
# A release tag (v*) on HEAD wins over any other tag on the same commit. CI keeps a lightweight "development" tag
# on the tip of main, and for two lightweight tags on one commit `git describe` answers with the first one by ref
# name, so a release tagged without -a would otherwise report itself as "development".
function(miolink_git_describe GIT_EXE SOURCE_DIR OUT_VERSION OUT_RESULT)
    execute_process(COMMAND "${GIT_EXE}" -C "${SOURCE_DIR}" describe --tags --exact-match --match "v*" --dirty
        OUTPUT_VARIABLE version
        OUTPUT_STRIP_TRAILING_WHITESPACE
        ERROR_QUIET
        RESULT_VARIABLE result)

    if(NOT result EQUAL 0)
        execute_process(COMMAND "${GIT_EXE}" -C "${SOURCE_DIR}" describe --tags --match "v*" --always --dirty
            OUTPUT_VARIABLE version
            OUTPUT_STRIP_TRAILING_WHITESPACE
            ERROR_QUIET
            RESULT_VARIABLE result)
    endif()

    set(${OUT_VERSION} "${version}" PARENT_SCOPE)
    set(${OUT_RESULT} "${result}" PARENT_SCOPE)
endfunction()
