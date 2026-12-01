# All udl_rta tests and test tools, one folder per module.
#
# Code flow:
#   1. mavlink/ unit tests: one executable per file, linked to udl_rta::mavlink,
#      registered with ctest (run with `ctest --test-dir build`)
#   2. mavlink live tools, built but NOT registered with ctest (they need a
#      running SITL):
#        telemetry_monitor - display + freshness check of all telemetry
#        square_flight     - takeoff, 5 m square facing travel, land at origin
#   3. core/ tests: added when the core gets its first sources
#
# Each test links only the library it tests, so core tests can never pick up
# a MAVLink dependency by accident (SYS-002).

# ---- mavlink: unit tests ------------------------------------------------------
foreach(t test_tcp_transport test_codec test_tx_buffer test_time_sync)
    add_executable(${t} mavlink/${t}.cpp)
    target_link_libraries(${t} PRIVATE udl_rta::mavlink)
    udl_rta_test(${t})
endforeach()

# ---- mavlink: live tools ------------------------------------------------------
foreach(t telemetry_monitor square_flight)
    add_executable(${t} mavlink/${t}.cpp)
    target_link_libraries(${t} PRIVATE udl_rta::mavlink)
    udl_rta_strict(${t})
endforeach()

# ---- core ----------------------------------------------------------------------
# (no core sources yet)
