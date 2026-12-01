# Build flags for udl_rta targets.
#
# Code flow:
#   a target's CMakeLists calls udl_rta_strict(t) or udl_rta_test(t)
#     -> warning flags added (both)
#     -> -fno-exceptions -fno-rtti added (strict only)
#     -> GoogleTest linked and registered with ctest (test only)
#     -> _udl_rta_instrument(t) adds sanitizer / coverage flags if enabled
#
#   udl_rta_strict(<target>)  - trusted code (core/, mavlink/, app/):
#                               full warnings as errors (STD-002),
#                               no exceptions, no RTTI (STD-003).
#   udl_rta_test(<target>)    - unit tests: same warnings, but exceptions and
#                               RTTI stay on because GoogleTest uses them.
#
# Sanitizer and coverage options apply to every target that calls either.

set(UDL_RTA_WARNINGS
    -Wall
    -Wextra
    -Werror
    -Wconversion
    -Wsign-conversion
    -Wshadow
    -Wdouble-promotion
    -pedantic)

function(_udl_rta_instrument target)
    if(UDL_RTA_SANITIZE)
        # -fno-sanitize=vptr: UBSan's vptr check needs RTTI, which trusted
        # targets disable (STD-003). All other UB checks stay on.
        target_compile_options(${target} PRIVATE
            -fsanitize=address,undefined -fno-sanitize=vptr
            -fno-sanitize-recover=all -fno-omit-frame-pointer)
        target_link_options(${target} PRIVATE -fsanitize=address,undefined -fno-sanitize=vptr)
    endif()
    if(UDL_RTA_COVERAGE)
        # Branch coverage via gcov. MC/DC (-fcondition-coverage) needs GCC >= 14;
        # this host has GCC 11 - see REQUIREMENTS.md open item 5.
        target_compile_options(${target} PRIVATE --coverage -O0)
        target_link_options(${target} PRIVATE --coverage)
    endif()
endfunction()

function(udl_rta_strict target)
    target_compile_options(${target} PRIVATE
        ${UDL_RTA_WARNINGS}
        -fno-exceptions
        -fno-rtti)
    _udl_rta_instrument(${target})
endfunction()

function(udl_rta_test target)
    target_compile_options(${target} PRIVATE ${UDL_RTA_WARNINGS})
    target_link_libraries(${target} PRIVATE GTest::gtest GTest::gtest_main)
    _udl_rta_instrument(${target})
    add_test(NAME ${target} COMMAND ${target})
endfunction()
