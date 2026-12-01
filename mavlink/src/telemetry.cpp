// blank_telemetry(). See telemetry.hpp.
//
// Code flow:
//   start from a default Telemetry (its member defaults ARE the blank values:
//   NaN numbers, false bools, 0 integers, mode "")
//   -> copy every rx_time_us field from src, so ages stay meaningful
//   -> return it
//
// Keep in step with telemetry.hpp: a new group with an rx time must be added
// to the copy list below.
//
// Requirements: INP-001, INP-002, LNK-004.
#include "udl_rta/mavlink/telemetry.hpp"

namespace udl_rta::mavlink {

Telemetry blank_telemetry(const Telemetry& src) noexcept {
    Telemetry b{};  // all values blank by construction
    b.state.rx_time_us = src.state.rx_time_us;
    b.state.landed_rx_time_us = src.state.landed_rx_time_us;
    b.home.rx_time_us = src.home.rx_time_us;
    b.global_position.rx_time_us = src.global_position.rx_time_us;
    b.local_position.rx_time_us = src.local_position.rx_time_us;
    b.velocity_body.rx_time_us = src.velocity_body.rx_time_us;
    b.velocity_body_odom.rx_time_us = src.velocity_body_odom.rx_time_us;
    b.velocity_gps.rx_time_us = src.velocity_gps.rx_time_us;
    b.imu.attitude_rx_time_us = src.imu.attitude_rx_time_us;
    b.imu.accel_rx_time_us = src.imu.accel_rx_time_us;
    b.battery.rx_time_us = src.battery.rx_time_us;
    b.gps_status.rx_time_us = src.gps_status.rx_time_us;
    b.heading_rx_time_us = src.heading_rx_time_us;
    b.vfr_hud.rx_time_us = src.vfr_hud.rx_time_us;
    b.rc.rx_time_us = src.rc.rx_time_us;
    b.statustext.rx_time_us = src.statustext.rx_time_us;
    b.ekf.rx_time_us = src.ekf.rx_time_us;
    b.command_ack.rx_time_us = src.command_ack.rx_time_us;
    return b;
}

}  // namespace udl_rta::mavlink
