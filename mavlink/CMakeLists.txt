# udl_rta_mavlink: transport (TCP / serial), codec (MAVLink <-> ENU telemetry),
# and FcLink (the adapter). Only component allowed to include MAVLink headers.
#
# Code flow:
#   1. build the static library from src/ with strict flags
#   2. expose include/ to users; pass the MAVLink headers on to them
#   Tests live in tests/mavlink/ (see tests/CMakeLists.txt).

add_library(udl_rta_mavlink STATIC
    src/tcp_transport.cpp
    src/copter_mode.cpp
    src/codec.cpp
    src/telemetry.cpp
    src/time_sync.cpp
    src/fc_link.cpp)
add_library(udl_rta::mavlink ALIAS udl_rta_mavlink)

target_include_directories(udl_rta_mavlink PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include)
# PUBLIC: FcLink's headers expose MAVLink types to the app.
target_link_libraries(udl_rta_mavlink PUBLIC udl_rta::mavlink_headers)
udl_rta_strict(udl_rta_mavlink)
