// Unit tests for the MAVLink codec and the copter mode table.
//
// Code flow (decode tests):
//   1. fill a MAVLink struct with known NED / raw values
//   2. pack it with c_library_v2's mavlink_msg_*_encode() - the same code
//      ArduPilot's messages go through on the wire
//   3. decode() into a fresh Telemetry with a fixed rx time
//   4. check the ENU values, units, sentinels -> NaN, and rx_time_us
// Code flow (encode tests):
//   1. call encode_*() with ENU values
//   2. unpack with mavlink_msg_*_decode() and check the NED fields
//
// Frame conversion is the most likely source of bugs, so most cases pin a
// physical situation ("flying north", "facing east") to the expected numbers.
//
// Verifies: SYS-005, LNK-001, LNK-002, INP-001..004, REC-001, REC-002.
#include <cmath>
#include <cstring>

#include <gtest/gtest.h>

#include "udl_rta/mavlink/codec.hpp"
#include "udl_rta/mavlink/copter_mode.hpp"

namespace um = udl_rta::mavlink;

namespace {

constexpr std::uint64_t kRx = 123456U;   // arbitrary receive time
constexpr double kTol = 1e-5;            // float payloads -> double
constexpr double kPi = 3.14159265358979323846;
constexpr std::uint8_t kApSys = 1U;      // autopilot sysid/compid in tests
constexpr std::uint8_t kApComp = 1U;

double deg2rad(double d) { return d * kPi / 180.0; }

// Packs a struct with its c_library encoder, decodes it, returns the result.
template <typename EncodeFn, typename T>
um::Telemetry roundtrip(EncodeFn encode, const T& s, um::Telemetry t = {}) {
    mavlink_message_t msg{};
    encode(kApSys, kApComp, &msg, &s);
    EXPECT_TRUE(um::decode(msg, kRx, t));
    return t;
}

um::Telemetry with_attitude(double roll_deg, double pitch_deg, double yaw_ned_deg) {
    mavlink_attitude_t a{};
    a.roll = static_cast<float>(deg2rad(roll_deg));
    a.pitch = static_cast<float>(deg2rad(pitch_deg));
    a.yaw = static_cast<float>(deg2rad(yaw_ned_deg));
    return roundtrip(mavlink_msg_attitude_encode, a);
}

}  // namespace

// ---- copter modes --------------------------------------------------------------

TEST(CopterMode, NamesMatchArduCopterNumbers) {
    EXPECT_STREQ(um::copter_mode_name(4U), "GUIDED");
    EXPECT_STREQ(um::copter_mode_name(5U), "LOITER");
    EXPECT_STREQ(um::copter_mode_name(6U), "RTL");
    EXPECT_STREQ(um::copter_mode_name(9U), "LAND");
    EXPECT_STREQ(um::copter_mode_name(17U), "BRAKE");
    EXPECT_STREQ(um::copter_mode_name(21U), "SMART_RTL");
    EXPECT_STREQ(um::copter_mode_name(8U), "UNKNOWN");    // gap in ArduCopter's numbering
    EXPECT_STREQ(um::copter_mode_name(999U), "UNKNOWN");
}

// ---- frame helpers ---------------------------------------------------------------

TEST(FrameHelpers, NedYawToEnuYaw) {
    // Facing north/east/south/west in NED -> ENU yaw (CCW from East).
    EXPECT_NEAR(um::ned_yaw_rad_to_enu_deg(deg2rad(0.0)), 90.0, kTol);
    EXPECT_NEAR(um::ned_yaw_rad_to_enu_deg(deg2rad(90.0)), 0.0, kTol);
    EXPECT_NEAR(um::ned_yaw_rad_to_enu_deg(deg2rad(180.0)), -90.0, kTol);
    EXPECT_NEAR(um::ned_yaw_rad_to_enu_deg(deg2rad(-90.0)), 180.0, kTol);  // (-180, 180]
    EXPECT_NEAR(um::ned_yaw_rad_to_enu_deg(deg2rad(270.0)), 180.0, kTol);
    EXPECT_TRUE(std::isnan(um::ned_yaw_rad_to_enu_deg(std::nan(""))));
}

TEST(FrameHelpers, BearingToEnuHeading) {
    EXPECT_NEAR(um::bearing_deg_to_enu_heading_deg(0.0), 90.0, kTol);    // north
    EXPECT_NEAR(um::bearing_deg_to_enu_heading_deg(90.0), 0.0, kTol);    // east
    EXPECT_NEAR(um::bearing_deg_to_enu_heading_deg(180.0), 270.0, kTol); // south
    EXPECT_NEAR(um::bearing_deg_to_enu_heading_deg(270.0), 180.0, kTol); // west
    EXPECT_NEAR(um::bearing_deg_to_enu_heading_deg(359.0), 91.0, kTol);
    EXPECT_TRUE(std::isnan(um::bearing_deg_to_enu_heading_deg(INFINITY)));
}

// ---- decode ------------------------------------------------------------------------

TEST(Decode, UnusedMessageIsIgnoredAndTelemetryUntouched) {
    mavlink_system_time_t s{};
    s.time_unix_usec = 42U;
    mavlink_message_t msg{};
    mavlink_msg_system_time_encode(kApSys, kApComp, &msg, &s);
    um::Telemetry t{};
    EXPECT_FALSE(um::decode(msg, kRx, t));
    EXPECT_EQ(t.state.rx_time_us, 0U);
    EXPECT_STREQ(t.state.mode, "");
}

TEST(Decode, FreshTelemetryIsNeverReceivedAndNaN) {
    // Before any message: ages are "never" and values are not plausible numbers.
    const um::Telemetry t{};
    EXPECT_EQ(t.local_position.rx_time_us, 0U);
    EXPECT_TRUE(std::isnan(t.local_position.up));
    EXPECT_TRUE(std::isnan(t.battery.percentage));
    EXPECT_STREQ(t.state.mode, "");
}

TEST(Decode, HeartbeatArmedGuided) {
    mavlink_heartbeat_t h{};
    h.base_mode = MAV_MODE_FLAG_SAFETY_ARMED | MAV_MODE_FLAG_CUSTOM_MODE_ENABLED;
    h.custom_mode = 4U;
    h.system_status = MAV_STATE_ACTIVE;
    const auto t = roundtrip(mavlink_msg_heartbeat_encode, h);
    EXPECT_TRUE(t.state.armed);
    EXPECT_EQ(t.state.custom_mode, 4U);
    EXPECT_STREQ(t.state.mode, "GUIDED");
    EXPECT_EQ(t.state.system_status, MAV_STATE_ACTIVE);
    EXPECT_EQ(t.state.rx_time_us, kRx);
}

TEST(Decode, HeartbeatDisarmed) {
    mavlink_heartbeat_t h{};
    h.base_mode = MAV_MODE_FLAG_CUSTOM_MODE_ENABLED;
    h.custom_mode = 0U;
    const auto t = roundtrip(mavlink_msg_heartbeat_encode, h);
    EXPECT_FALSE(t.state.armed);
    EXPECT_STREQ(t.state.mode, "STABILIZE");
}

TEST(Decode, LandedStateMapsToInAir) {
    struct Case {
        std::uint8_t landed;
        bool in_air;
    };
    const Case cases[] = {
        {MAV_LANDED_STATE_UNDEFINED, false}, {MAV_LANDED_STATE_ON_GROUND, false},
        {MAV_LANDED_STATE_IN_AIR, true},     {MAV_LANDED_STATE_TAKEOFF, true},
        {MAV_LANDED_STATE_LANDING, true},
    };
    for (const auto& c : cases) {
        mavlink_extended_sys_state_t e{};
        e.landed_state = c.landed;
        const auto t = roundtrip(mavlink_msg_extended_sys_state_encode, e);
        EXPECT_EQ(t.state.in_air, c.in_air) << "landed_state " << int{c.landed};
        EXPECT_EQ(t.state.landed_state, c.landed);
        EXPECT_EQ(t.state.landed_rx_time_us, kRx);
    }
}

TEST(Decode, LocalPositionNedToEnu) {
    // 1 m north, 2 m east, 3 m up (z_ned = -3), climbing at 0.5 m/s, flying north at 4 m/s.
    mavlink_local_position_ned_t p{};
    p.time_boot_ms = 777U;
    p.x = 1.0F;
    p.y = 2.0F;
    p.z = -3.0F;
    p.vx = 4.0F;
    p.vy = 0.0F;
    p.vz = -0.5F;
    const auto t = roundtrip(mavlink_msg_local_position_ned_encode, p);
    EXPECT_NEAR(t.local_position.north, 1.0, kTol);
    EXPECT_NEAR(t.local_position.east, 2.0, kTol);
    EXPECT_NEAR(t.local_position.up, 3.0, kTol);
    EXPECT_NEAR(t.local_position.vel_north, 4.0, kTol);
    EXPECT_NEAR(t.local_position.vel_east, 0.0, kTol);
    EXPECT_NEAR(t.local_position.vel_up, 0.5, kTol);
    EXPECT_EQ(t.local_position.fc_time_boot_ms, 777U);
    EXPECT_EQ(t.local_position.rx_time_us, kRx);
}

TEST(Decode, BodyVelocityNeedsAttitudeFirst) {
    mavlink_local_position_ned_t p{};
    p.vx = 1.0F;
    const auto t = roundtrip(mavlink_msg_local_position_ned_encode, p);
    EXPECT_EQ(t.velocity_body.rx_time_us, 0U);  // no ATTITUDE yet -> not computed
    EXPECT_TRUE(std::isnan(t.velocity_body.forward));
}

TEST(Decode, BodyVelocityFacingEastFlyingEastIsForward) {
    const auto base = with_attitude(0.0, 0.0, 90.0);  // facing east
    mavlink_local_position_ned_t p{};
    p.vy = 2.0F;  // 2 m/s east
    const auto t = roundtrip(mavlink_msg_local_position_ned_encode, p, base);
    EXPECT_NEAR(t.velocity_body.forward, 2.0, kTol);
    EXPECT_NEAR(t.velocity_body.right, 0.0, kTol);
    EXPECT_NEAR(t.velocity_body.up, 0.0, kTol);
    EXPECT_EQ(t.velocity_body.rx_time_us, kRx);
    EXPECT_NEAR(t.velocity_body_odom.forward, 2.0, kTol);  // MAVROS parity copy
}

TEST(Decode, BodyVelocityFacingNorthFlyingEastIsRight) {
    const auto base = with_attitude(0.0, 0.0, 0.0);  // facing north
    mavlink_local_position_ned_t p{};
    p.vy = 1.0F;   // east
    p.vz = -1.0F;  // climbing
    const auto t = roundtrip(mavlink_msg_local_position_ned_encode, p, base);
    EXPECT_NEAR(t.velocity_body.forward, 0.0, kTol);
    EXPECT_NEAR(t.velocity_body.right, 1.0, kTol);
    EXPECT_NEAR(t.velocity_body.up, 1.0, kTol);
}

TEST(Decode, BodyVelocityAccountsForPitch) {
    // Nose up 90 deg, facing north: world "up" is body "forward".
    const auto base = with_attitude(0.0, 90.0, 0.0);
    mavlink_local_position_ned_t p{};
    p.vz = -1.0F;  // climbing 1 m/s
    const auto t = roundtrip(mavlink_msg_local_position_ned_encode, p, base);
    EXPECT_NEAR(t.velocity_body.forward, 1.0, kTol);
    EXPECT_NEAR(t.velocity_body.up, 0.0, kTol);
}

TEST(Decode, AttitudeYawAndRatesToEnuRfu) {
    mavlink_attitude_t a{};
    a.roll = static_cast<float>(deg2rad(10.0));
    a.pitch = static_cast<float>(deg2rad(-5.0));
    a.yaw = static_cast<float>(deg2rad(90.0));  // facing east
    a.rollspeed = 0.1F;
    a.pitchspeed = 0.2F;
    a.yawspeed = 0.3F;  // turning clockwise seen from above
    const auto t = roundtrip(mavlink_msg_attitude_encode, a);
    EXPECT_NEAR(t.imu.yaw_deg, 0.0, kTol);
    EXPECT_NEAR(t.local_position.yaw_deg, 0.0, kTol);
    EXPECT_NEAR(t.imu.roll_deg, 10.0, kTol);
    EXPECT_NEAR(t.imu.pitch_deg, -5.0, kTol);
    EXPECT_NEAR(t.imu.gyro_forward, 0.1, kTol);
    EXPECT_NEAR(t.imu.gyro_right, 0.2, kTol);
    EXPECT_NEAR(t.imu.gyro_up, -0.3, kTol);  // clockwise = negative CCW
    EXPECT_EQ(t.imu.attitude_rx_time_us, kRx);
}

TEST(Decode, ScaledImuAtRestReadsPlusGravityUp) {
    mavlink_scaled_imu_t s{};
    s.xacc = 100;    // mg forward
    s.yacc = -50;    // mg left
    s.zacc = -1000;  // at rest: specific force points up (negative down)
    const auto t = roundtrip(mavlink_msg_scaled_imu_encode, s);
    EXPECT_NEAR(t.imu.accel_up, 9.80665, kTol);
    EXPECT_NEAR(t.imu.accel_forward, 0.980665, kTol);
    EXPECT_NEAR(t.imu.accel_right, -0.4903325, kTol);
    EXPECT_EQ(t.imu.accel_rx_time_us, kRx);
}

TEST(Decode, GlobalPositionUnitsAndHeading) {
    mavlink_global_position_int_t g{};
    g.lat = 512700000;   // 51.27 deg
    g.lon = -10800000;   // -1.08 deg
    g.alt = 80500;       // 80.5 m AMSL
    g.hdg = 9000;        // bearing 90 = east
    const auto t = roundtrip(mavlink_msg_global_position_int_encode, g);
    EXPECT_NEAR(t.global_position.lat, 51.27, 1e-9);
    EXPECT_NEAR(t.global_position.lon, -1.08, 1e-9);
    EXPECT_NEAR(t.global_position.alt, 80.5, kTol);
    EXPECT_NEAR(t.heading_deg, 0.0, kTol);
    EXPECT_EQ(t.global_position.rx_time_us, kRx);
}

TEST(Decode, GlobalPositionUnknownHeadingIsNaN) {
    mavlink_global_position_int_t g{};
    g.hdg = UINT16_MAX;
    const auto t = roundtrip(mavlink_msg_global_position_int_encode, g);
    EXPECT_TRUE(std::isnan(t.heading_deg));
    EXPECT_EQ(t.heading_rx_time_us, kRx);
}

TEST(Decode, HomePosition) {
    mavlink_home_position_t h{};
    h.latitude = 512700000;
    h.longitude = -10800000;
    h.altitude = 80000;
    const auto t = roundtrip(mavlink_msg_home_position_encode, h);
    EXPECT_NEAR(t.home.lat, 51.27, 1e-9);
    EXPECT_NEAR(t.home.lon, -1.08, 1e-9);
    EXPECT_NEAR(t.home.alt, 80.0, kTol);
    EXPECT_EQ(t.home.rx_time_us, kRx);
}

TEST(Decode, GpsRawStatusAndVelocity) {
    mavlink_gps_raw_int_t g{};
    g.fix_type = GPS_FIX_TYPE_3D_FIX;
    g.satellites_visible = 12U;
    g.eph = 80U;
    g.epv = 120U;
    g.vel = 300U;  // 3 m/s
    g.cog = 9000U; // heading east
    const auto t = roundtrip(mavlink_msg_gps_raw_int_encode, g);
    EXPECT_EQ(t.gps_status.fix_type, GPS_FIX_TYPE_3D_FIX);
    EXPECT_EQ(t.gps_status.satellites_visible, 12U);
    EXPECT_EQ(t.gps_status.eph, 80U);
    EXPECT_EQ(t.gps_status.epv, 120U);
    EXPECT_NEAR(t.velocity_gps.east, 3.0, kTol);
    EXPECT_NEAR(t.velocity_gps.north, 0.0, kTol);
    EXPECT_NEAR(t.velocity_gps.up, 0.0, kTol);
    EXPECT_EQ(t.velocity_gps.rx_time_us, kRx);
}

TEST(Decode, GpsRawUnknownCourseLeavesVelocityUntouched) {
    mavlink_gps_raw_int_t g{};
    g.fix_type = GPS_FIX_TYPE_2D_FIX;
    g.vel = 300U;
    g.cog = UINT16_MAX;
    const auto t = roundtrip(mavlink_msg_gps_raw_int_encode, g);
    EXPECT_EQ(t.gps_status.rx_time_us, kRx);   // status still updated
    EXPECT_EQ(t.velocity_gps.rx_time_us, 0U);  // velocity not
    EXPECT_TRUE(std::isnan(t.velocity_gps.east));
}

TEST(Decode, SysStatusBatteryUnits) {
    mavlink_sys_status_t s{};
    s.voltage_battery = 12600U;  // mV
    s.current_battery = 1550;    // cA
    s.battery_remaining = 75;    // %
    const auto t = roundtrip(mavlink_msg_sys_status_encode, s);
    EXPECT_NEAR(t.battery.voltage, 12.6, kTol);
    EXPECT_NEAR(t.battery.current, 15.5, kTol);
    EXPECT_NEAR(t.battery.percentage, 0.75, kTol);
    EXPECT_EQ(t.battery.rx_time_us, kRx);
}

TEST(Decode, SysStatusUnknownBatteryFieldsAreNaN) {
    mavlink_sys_status_t s{};
    s.voltage_battery = UINT16_MAX;
    s.current_battery = -1;
    s.battery_remaining = -1;
    const auto t = roundtrip(mavlink_msg_sys_status_encode, s);
    EXPECT_TRUE(std::isnan(t.battery.voltage));
    EXPECT_TRUE(std::isnan(t.battery.current));
    EXPECT_TRUE(std::isnan(t.battery.percentage));
}

TEST(Decode, VfrHud) {
    mavlink_vfr_hud_t v{};
    v.airspeed = 1.5F;
    v.groundspeed = 2.5F;
    v.heading = 180;  // bearing south
    v.throttle = 42U;
    v.alt = 95.0F;
    v.climb = -0.5F;
    const auto t = roundtrip(mavlink_msg_vfr_hud_encode, v);
    EXPECT_NEAR(t.vfr_hud.airspeed, 1.5, kTol);
    EXPECT_NEAR(t.vfr_hud.groundspeed, 2.5, kTol);
    EXPECT_NEAR(t.vfr_hud.heading_deg, 270.0, kTol);
    EXPECT_NEAR(t.vfr_hud.throttle, 42.0, kTol);
    EXPECT_NEAR(t.vfr_hud.altitude, 95.0, kTol);
    EXPECT_NEAR(t.vfr_hud.climb, -0.5, kTol);
}

TEST(Decode, RcChannelsAndCountClamp) {
    mavlink_rc_channels_t r{};
    r.chan1_raw = 1100U;
    r.chan8_raw = 1900U;
    r.chan18_raw = 1500U;
    r.chancount = 200U;  // corrupt: more than 18
    r.rssi = 99U;
    const auto t = roundtrip(mavlink_msg_rc_channels_encode, r);
    EXPECT_EQ(t.rc.channels[0], 1100U);
    EXPECT_EQ(t.rc.channels[7], 1900U);
    EXPECT_EQ(t.rc.channels[17], 1500U);
    EXPECT_EQ(t.rc.count, 18U);
    EXPECT_EQ(t.rc.rssi, 99U);
}

TEST(Decode, StatusTextFullLengthIsTerminated) {
    mavlink_statustext_t s{};
    s.severity = MAV_SEVERITY_WARNING;
    std::memset(s.text, 'A', sizeof(s.text));  // all 50 chars used, no '\0'
    const auto t = roundtrip(mavlink_msg_statustext_encode, s);
    EXPECT_EQ(std::strlen(t.statustext.text.data()), um::kStatusTextLen);
    EXPECT_EQ(t.statustext.severity, MAV_SEVERITY_WARNING);
}

TEST(Decode, StatusTextShort) {
    mavlink_statustext_t s{};
    std::strncpy(s.text, "PreArm: hello", sizeof(s.text));
    const auto t = roundtrip(mavlink_msg_statustext_encode, s);
    EXPECT_STREQ(t.statustext.text.data(), "PreArm: hello");
}

TEST(Decode, EkfStatusReport) {
    mavlink_ekf_status_report_t e{};
    e.flags = EKF_ATTITUDE | EKF_POS_HORIZ_ABS;
    e.velocity_variance = 0.1F;
    e.pos_horiz_variance = 0.2F;
    e.pos_vert_variance = 0.3F;
    e.compass_variance = 0.4F;
    e.terrain_alt_variance = 0.5F;
    const auto t = roundtrip(mavlink_msg_ekf_status_report_encode, e);
    EXPECT_EQ(t.ekf.flags, EKF_ATTITUDE | EKF_POS_HORIZ_ABS);
    EXPECT_NEAR(t.ekf.velocity_variance, 0.1, kTol);
    EXPECT_NEAR(t.ekf.pos_horiz_variance, 0.2, kTol);
    EXPECT_NEAR(t.ekf.pos_vert_variance, 0.3, kTol);
    EXPECT_NEAR(t.ekf.compass_variance, 0.4, kTol);
    EXPECT_NEAR(t.ekf.terrain_alt_variance, 0.5, kTol);
    EXPECT_EQ(t.ekf.rx_time_us, kRx);
}

TEST(Decode, CommandAck) {
    mavlink_command_ack_t a{};
    a.command = MAV_CMD_DO_SET_MODE;
    a.result = MAV_RESULT_ACCEPTED;
    const auto t = roundtrip(mavlink_msg_command_ack_encode, a);
    EXPECT_EQ(t.command_ack.command, MAV_CMD_DO_SET_MODE);
    EXPECT_EQ(t.command_ack.result, MAV_RESULT_ACCEPTED);
    EXPECT_EQ(t.command_ack.rx_time_us, kRx);
}

// ---- encode ------------------------------------------------------------------------

namespace {
const um::MavIds kIds{1U, 191U};
const um::MavTarget kTarget{1U, 1U};
}  // namespace

TEST(Encode, HeartbeatIdentifiesCompanion) {
    mavlink_message_t msg{};
    um::encode_heartbeat(kIds, msg);
    EXPECT_EQ(msg.msgid, MAVLINK_MSG_ID_HEARTBEAT);
    EXPECT_EQ(msg.sysid, 1U);
    EXPECT_EQ(msg.compid, 191U);
    mavlink_heartbeat_t h{};
    mavlink_msg_heartbeat_decode(&msg, &h);
    EXPECT_EQ(h.type, MAV_TYPE_ONBOARD_CONTROLLER);
    EXPECT_EQ(h.autopilot, MAV_AUTOPILOT_INVALID);
}

TEST(Encode, TimesyncCarriesBothStampsUnchanged) {
    // Request form (tc1 = 0) with a large ns stamp: no scaling, no truncation.
    mavlink_message_t msg{};
    um::encode_timesync(kIds, 0, 1234567890123456789LL, msg);
    EXPECT_EQ(msg.msgid, MAVLINK_MSG_ID_TIMESYNC);
    EXPECT_EQ(msg.compid, 191U);
    mavlink_timesync_t t{};
    mavlink_msg_timesync_decode(&msg, &t);
    EXPECT_EQ(t.tc1, 0);
    EXPECT_EQ(t.ts1, 1234567890123456789LL);
}

TEST(Encode, VelocityEnuToNed) {
    // Fly north 1, east 2, up 3, turning CCW at 0.5 rad/s.
    um::VelocityEnu v{};
    v.north = 1.0;
    v.east = 2.0;
    v.up = 3.0;
    v.yaw_rate = 0.5;
    mavlink_message_t msg{};
    um::encode_velocity(kIds, kTarget, v, 1000U, msg);
    mavlink_set_position_target_local_ned_t s{};
    mavlink_msg_set_position_target_local_ned_decode(&msg, &s);
    EXPECT_EQ(s.coordinate_frame, MAV_FRAME_LOCAL_NED);
    EXPECT_EQ(s.target_system, 1U);
    EXPECT_EQ(s.target_component, 1U);
    EXPECT_EQ(s.time_boot_ms, 1000U);
    EXPECT_NEAR(s.vx, 1.0, kTol);   // north
    EXPECT_NEAR(s.vy, 2.0, kTol);   // east
    EXPECT_NEAR(s.vz, -3.0, kTol);  // down
    EXPECT_NEAR(s.yaw_rate, -0.5, kTol);
    // Velocity and yaw rate used; position, acceleration and yaw ignored.
    EXPECT_EQ(s.type_mask, 0x05C7U);
}

TEST(Encode, SetModeBrake) {
    mavlink_message_t msg{};
    um::encode_set_mode(kIds, kTarget, um::CopterMode::Brake, 2U, msg);
    mavlink_command_long_t c{};
    mavlink_msg_command_long_decode(&msg, &c);
    EXPECT_EQ(c.command, MAV_CMD_DO_SET_MODE);
    EXPECT_EQ(c.confirmation, 2U);
    EXPECT_FLOAT_EQ(c.param1, static_cast<float>(MAV_MODE_FLAG_CUSTOM_MODE_ENABLED));
    EXPECT_FLOAT_EQ(c.param2, 17.0F);
    EXPECT_EQ(c.target_system, 1U);
    EXPECT_EQ(c.target_component, 1U);
}

TEST(Encode, ArmAndDisarm) {
    mavlink_message_t msg{};
    mavlink_command_long_t c{};
    um::encode_arm(kIds, kTarget, true, 0U, msg);
    mavlink_msg_command_long_decode(&msg, &c);
    EXPECT_EQ(c.command, MAV_CMD_COMPONENT_ARM_DISARM);
    EXPECT_FLOAT_EQ(c.param1, 1.0F);
    EXPECT_FLOAT_EQ(c.param2, 0.0F);  // never forced
    um::encode_arm(kIds, kTarget, false, 0U, msg);
    mavlink_msg_command_long_decode(&msg, &c);
    EXPECT_FLOAT_EQ(c.param1, 0.0F);
}

TEST(Encode, Takeoff) {
    mavlink_message_t msg{};
    um::encode_takeoff(kIds, kTarget, 5.0, 0U, msg);
    mavlink_command_long_t c{};
    mavlink_msg_command_long_decode(&msg, &c);
    EXPECT_EQ(c.command, MAV_CMD_NAV_TAKEOFF);
    EXPECT_FLOAT_EQ(c.param7, 5.0F);
}

TEST(Encode, SetMessageInterval) {
    mavlink_message_t msg{};
    um::encode_set_message_interval(kIds, kTarget, MAVLINK_MSG_ID_LOCAL_POSITION_NED, 20000, 0U,
                                    msg);
    mavlink_command_long_t c{};
    mavlink_msg_command_long_decode(&msg, &c);
    EXPECT_EQ(c.command, MAV_CMD_SET_MESSAGE_INTERVAL);
    EXPECT_FLOAT_EQ(c.param1, static_cast<float>(MAVLINK_MSG_ID_LOCAL_POSITION_NED));
    EXPECT_FLOAT_EQ(c.param2, 20000.0F);  // 50 Hz
}

// ---- encode: MavrosAdapter setpoints ----------------------------------------------

namespace {
// Compares two angles in radians, treating +pi and -pi as equal.
void expect_angle_rad(double actual, double expected, const char* what) {
    EXPECT_NEAR(std::remainder(actual - expected, 2.0 * kPi), 0.0, kTol) << what;
}
}  // namespace

TEST(Encode, GotoLocalPositionAndYaw) {
    // goto_local(east=2, north=5, up=3, yaw_deg=90): facing north.
    um::PositionEnu p{};
    p.east = 2.0;
    p.north = 5.0;
    p.up = 3.0;
    p.yaw_deg = 90.0;
    mavlink_message_t msg{};
    um::encode_position(kIds, kTarget, p, 0U, msg);
    mavlink_set_position_target_local_ned_t s{};
    mavlink_msg_set_position_target_local_ned_decode(&msg, &s);
    EXPECT_EQ(s.coordinate_frame, MAV_FRAME_LOCAL_NED);
    EXPECT_NEAR(s.x, 5.0, kTol);   // north
    EXPECT_NEAR(s.y, 2.0, kTol);   // east
    EXPECT_NEAR(s.z, -3.0, kTol);  // down
    expect_angle_rad(s.yaw, 0.0, "facing north");
    EXPECT_EQ(s.type_mask, 0x09F8U);  // position + yaw used
}

TEST(Encode, AbsoluteYawEachDirection) {
    // ENU yaw (CCW from East) -> NED yaw (CW from North) for the four headings.
    expect_angle_rad(um::enu_yaw_deg_to_ned_rad(0.0), kPi / 2.0, "east");
    expect_angle_rad(um::enu_yaw_deg_to_ned_rad(90.0), 0.0, "north");
    expect_angle_rad(um::enu_yaw_deg_to_ned_rad(180.0), -kPi / 2.0, "west");
    expect_angle_rad(um::enu_yaw_deg_to_ned_rad(-90.0), kPi, "south");
    EXPECT_TRUE(std::isnan(um::enu_yaw_deg_to_ned_rad(std::nan(""))));
}

TEST(Encode, GotoBodyOffsetIsFrdWithRelativeYaw) {
    // goto_body(right=1, forward=2, up=0.5, yaw_deg=30): 30 deg turn to the left.
    um::OffsetRfu o{};
    o.right = 1.0;
    o.forward = 2.0;
    o.up = 0.5;
    o.yaw_deg = 30.0;
    mavlink_message_t msg{};
    um::encode_body_offset(kIds, kTarget, o, 0U, msg);
    mavlink_set_position_target_local_ned_t s{};
    mavlink_msg_set_position_target_local_ned_decode(&msg, &s);
    EXPECT_EQ(s.coordinate_frame, MAV_FRAME_BODY_OFFSET_NED);
    EXPECT_NEAR(s.x, 2.0, kTol);   // forward
    EXPECT_NEAR(s.y, 1.0, kTol);   // right
    EXPECT_NEAR(s.z, -0.5, kTol);  // down
    EXPECT_NEAR(s.yaw, -30.0 * kPi / 180.0, kTol);  // CCW change -> negative CW
    EXPECT_EQ(s.type_mask, 0x09F8U);
}

TEST(Encode, GotoGlobalRelativeAltitude) {
    // goto_global(lon, lat, alt above home, yaw): note lon/lat order is the caller's.
    um::PositionGlobal g{};
    g.lat = 51.2712345;
    g.lon = -1.0812345;
    g.alt = 10.0;
    g.yaw_deg = 0.0;  // facing east
    mavlink_message_t msg{};
    um::encode_position_global(kIds, kTarget, g, 0U, msg);
    mavlink_set_position_target_global_int_t s{};
    mavlink_msg_set_position_target_global_int_decode(&msg, &s);
    EXPECT_EQ(s.coordinate_frame, MAV_FRAME_GLOBAL_RELATIVE_ALT_INT);
    EXPECT_EQ(s.lat_int, 512712345);
    EXPECT_EQ(s.lon_int, -10812345);
    EXPECT_NEAR(s.alt, 10.0, kTol);
    expect_angle_rad(s.yaw, kPi / 2.0, "facing east");
    EXPECT_EQ(s.type_mask, 0x09F8U);
}

TEST(Encode, AccelerationEnuToNed) {
    um::AccelEnu a{};
    a.east = 0.5;
    a.north = 1.0;
    a.up = -0.2;
    mavlink_message_t msg{};
    um::encode_acceleration(kIds, kTarget, a, 0U, msg);
    mavlink_set_position_target_local_ned_t s{};
    mavlink_msg_set_position_target_local_ned_decode(&msg, &s);
    EXPECT_EQ(s.coordinate_frame, MAV_FRAME_LOCAL_NED);
    EXPECT_NEAR(s.afx, 1.0, kTol);   // north
    EXPECT_NEAR(s.afy, 0.5, kTol);   // east
    EXPECT_NEAR(s.afz, 0.2, kTol);   // down
    EXPECT_EQ(s.type_mask, 0x0C3FU); // acceleration only
}

TEST(Encode, LandAtCurrentPosition) {
    mavlink_message_t msg{};
    um::encode_land(kIds, kTarget, 1U, msg);
    mavlink_command_long_t c{};
    mavlink_msg_command_long_decode(&msg, &c);
    EXPECT_EQ(c.command, MAV_CMD_NAV_LAND);
    EXPECT_EQ(c.confirmation, 1U);
    EXPECT_FLOAT_EQ(c.param5, 0.0F);  // lat 0 = here
    EXPECT_FLOAT_EQ(c.param6, 0.0F);  // lon 0 = here
}

// ---- mode by name (MavrosAdapter.set_mode) -------------------------------------------

TEST(CopterMode, FromNameMatchesTable) {
    um::CopterMode m{};
    ASSERT_TRUE(um::copter_mode_from_name("GUIDED", m));
    EXPECT_EQ(m, um::CopterMode::Guided);
    ASSERT_TRUE(um::copter_mode_from_name("RTL", m));
    EXPECT_EQ(m, um::CopterMode::Rtl);
    ASSERT_TRUE(um::copter_mode_from_name("SMART_RTL", m));
    EXPECT_EQ(m, um::CopterMode::SmartRtl);
}

TEST(CopterMode, FromNameRejectsUnknownAndNull) {
    um::CopterMode m = um::CopterMode::Land;
    EXPECT_FALSE(um::copter_mode_from_name("guided", m));  // case-sensitive, like MAVROS
    EXPECT_FALSE(um::copter_mode_from_name("UNKNOWN", m));
    EXPECT_FALSE(um::copter_mode_from_name(nullptr, m));
    EXPECT_EQ(m, um::CopterMode::Land);  // untouched on failure
}

// ---- ned_to_gps (MavrosAdapter helper) ------------------------------------------------

TEST(NedToGps, MatchesGeographicLibReference) {
    // Reference values from MavrosAdapter's own method (GeographicLib WGS84
    // Direct: north step, then east step) from home 51.27, -1.08.
    struct Case {
        double north, east, lat, lon;
    };
    const Case cases[] = {
        {1000.0, 0.0, 51.2789884790, -1.0800000000},
        {0.0, 1000.0, 51.2699991232, -1.0656711925},
        {5.0, 5.0, 51.2700449424, -1.0799283559},
        {-250.0, 400.0, 51.2677527378, -1.0742687565},
    };
    for (const auto& c : cases) {
        const um::LatLon r = um::ned_to_gps(51.27, -1.08, c.north, c.east);
        // 1e-9 deg is ~0.1 mm.
        EXPECT_NEAR(r.lat, c.lat, 1e-9) << c.north << "," << c.east;
        EXPECT_NEAR(r.lon, c.lon, 1e-9) << c.north << "," << c.east;
    }
}

TEST(NedToGps, UnknownHomeGivesNaN) {
    const um::LatLon r = um::ned_to_gps(um::kNaN, um::kNaN, 1.0, 1.0);
    EXPECT_TRUE(std::isnan(r.lat));
    EXPECT_TRUE(std::isnan(r.lon));
}

// ---- blank telemetry (link down) -------------------------------------------------------

TEST(BlankTelemetry, ValuesBlankAgesKept) {
    // A populated snapshot, as if the link had been up.
    mavlink_heartbeat_t h{};
    h.base_mode = MAV_MODE_FLAG_SAFETY_ARMED;
    h.custom_mode = 4U;
    um::Telemetry t = roundtrip(mavlink_msg_heartbeat_encode, h);
    mavlink_local_position_ned_t p{};
    p.z = -3.0F;
    t = roundtrip(mavlink_msg_local_position_ned_encode, p, t);
    mavlink_sys_status_t s{};
    s.battery_remaining = 50;
    t = roundtrip(mavlink_msg_sys_status_encode, s, t);

    const um::Telemetry b = um::blank_telemetry(t);
    // MavrosAdapter discriminator: mode "" and false bools.
    EXPECT_STREQ(b.state.mode, "");
    EXPECT_FALSE(b.state.armed);
    EXPECT_FALSE(b.state.in_air);
    // Numbers are NaN, never a plausible 0 (e.g. "flat battery", "on the ground").
    EXPECT_TRUE(std::isnan(b.local_position.up));
    EXPECT_TRUE(std::isnan(b.battery.percentage));
    // Receive times are kept, so ages still show how stale each group is.
    EXPECT_EQ(b.state.rx_time_us, kRx);
    EXPECT_EQ(b.local_position.rx_time_us, kRx);
    EXPECT_EQ(b.battery.rx_time_us, kRx);
}
