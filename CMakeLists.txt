# udl_rta top-level build.
#
# Code flow:
#   1. set C++17, build type and options (tests, sanitizers, coverage)
#   2. load cmake/UdlRtaFlags.cmake -> udl_rta_strict() / udl_rta_test()
#   3. declare the vendored MAVLink headers as a SYSTEM include target
#   4. find GoogleTest if tests are on
#   5. add core -> mavlink -> app (libraries / executables)
#   6. add tests/ (all tests and test tools) if tests are on

cmake_minimum_required(VERSION 3.22)

project(udl_rta
    VERSION 0.1.0
    DESCRIPTION "Run-time assurance layer between untrusted controllers and ArduPilot"
    LANGUAGES CXX)

# STD-001: C++17, no compiler extensions.
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)  # for clang-tidy / cppcheck (STD-009)

# Default to Debug so tests get assertions and symbols unless asked otherwise.
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Debug CACHE STRING "Build type" FORCE)
endif()

option(UDL_RTA_BUILD_TESTS "Build unit tests (GoogleTest)" ON)
option(UDL_RTA_SANITIZE    "Build with AddressSanitizer + UBSan (STD-010)" OFF)
option(UDL_RTA_COVERAGE    "Build with branch coverage instrumentation (STD-011)" OFF)

list(APPEND CMAKE_MODULE_PATH ${CMAKE_CURRENT_SOURCE_DIR}/cmake)
include(UdlRtaFlags)

# Vendored MAVLink C headers (third_party/mavlink/VERSION.md).
# SYSTEM: their -Waddress-of-packed-member warnings must not break -Werror (STD-002).
add_library(udl_rta_mavlink_headers INTERFACE)
add_library(udl_rta::mavlink_headers ALIAS udl_rta_mavlink_headers)
target_include_directories(udl_rta_mavlink_headers SYSTEM INTERFACE
    ${CMAKE_CURRENT_SOURCE_DIR}/third_party/mavlink/v2.0)

if(UDL_RTA_BUILD_TESTS)
    enable_testing()
    find_package(GTest REQUIRED)
endif()

# Dependency direction: app -> mavlink -> core. core depends on nothing.
add_subdirectory(core)
add_subdirectory(mavlink)
add_subdirectory(app)

if(UDL_RTA_BUILD_TESTS)
    add_subdirectory(tests)
endif()
