// MAVLink codec. See codec.hpp.
//
// Code flow:
//   decode(msg, rx, t)
//     switch (msg.msgid)
//       HEARTBEAT            -> t.state            (armed, mode)
//       EXTENDED_SYS_STATE   -> t.state.in_air     (ArduPilot land detector)
//       LOCAL_POSITION_NED   -> t.local_position   (NED -> ENU)
//                               then t.velocity_body / _odom (needs ATTITUDE)
//       ATTITUDE             -> t.imu yaw/roll/pitch/gyro, local_position.yaw_deg
//       SCALED_IMU           -> t.imu accel        (FRD mg -> RFU m/s^2)
//       GLOBAL_POSITION_INT  -> t.global_position, t.heading_deg
//       HOME_POSITION        -> t.home
//       GPS_RAW_INT          -> t.gps_status, t.velocity_gps
//       SYS_STATUS           -> t.battery
//       VFR_HUD              -> t.vfr_hud
//       RC_CHANNELS          -> t.rc
//       STATUSTEXT           -> t.statustext
//       EKF_STATUS_REPORT    -> t.ekf
//       COMMAND_ACK          -> t.command_ack
//       anything else        -> ignored, returns false
//   encode_*(...)  ENU -> NED, fill the MAVLink struct, mavlink_msg_*_encode()
//     velocity / acceleration / local position / body offset
//                    -> encode_local_target() -> SET_POSITION_TARGET_LOCAL_NED
//     global position -> SET_POSITION_TARGET_GLOBAL_INT
//     arm / set_mode / takeoff / land / message interval
//                    -> encode_command_long() -> COMMAND_LONG
//     timesync        -> TIMESYNC (no conversion; FcLink/TimeSync own the math)
//   ned_to_gps(...)  WGS84 radii of curvature: north step, then east step
//
// Frame rules used throughout (SYS-005):
//   NED -> ENU   east = y_ned,  north = x_ned,  up = -z_ned
//   FRD -> RFU   right = y_frd, forward = x_frd, up = -z_frd
//   yaw          enu_deg = 90 - ned_deg   (CW-from-North -> CCW-from-East)
//   yaw rate     enu = -ned               (rotation about down -> about up)
//   relative yaw (body offset) enu = -ned  (CCW change -> CW change)
//
// Requirements: SYS-005, LNK-001, LNK-002, INP-001..004, REC-001, REC-002, STD-003..007.
#include "udl_rta/mavlink/codec.hpp"

#include <cmath>
#include <cstddef>
#include <limits>

namespace udl_rta::mavlink {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kRadToDeg = 180.0 / kPi;
constexpr double kDegToRad = kPi / 180.0;
constexpr double kGravity = 9.80665;  // m/s^2, MAVLink "mg" uses standard gravity
constexpr std::uint16_t kU16Unknown = std::numeric_limits<std::uint16_t>::max();

// ---- inbound helpers: one per message, each touches one group --------------

void decode_heartbeat(const mavlink_message_t& msg, std::uint64_t rx, Telemetry& t) noexcept {
    mavlink_heartbeat_t m{};
    mavlink_msg_heartbeat_decode(&msg, &m);
    // Armed is a bit in base_mode; the flight mode is ArduPilot's custom_mode.
    t.state.armed = (m.base_mode & static_cast<std::uint8_t>(MAV_MODE_FLAG_SAFETY_ARMED)) != 0U;
    t.state.custom_mode = m.custom_mode;
    t.state.mode = copter_mode_name(m.custom_mode);
    t.state.system_status = m.system_status;
    t.state.rx_time_us = rx;
}

void decode_extended_sys_state(const mavlink_message_t& msg, std::uint64_t rx,
                               Telemetry& t) noexcept {
    mavlink_extended_sys_state_t m{};
    mavlink_msg_extended_sys_state_decode(&msg, &m);
    // ArduPilot's land detector. Anything other than "on the ground" or
    // "undefined" means the vehicle is (or is getting) airborne.
    t.state.landed_state = m.landed_state;
    t.state.in_air = (m.landed_state == MAV_LANDED_STATE_IN_AIR) ||
                     (m.landed_state == MAV_LANDED_STATE_TAKEOFF) ||
                     (m.landed_state == MAV_LANDED_STATE_LANDING);
    t.state.landed_rx_time_us = rx;
}

// World velocity (NED) -> body velocity (FRD) using the full attitude, then
// FRD -> RFU. v_body = R^T * v_ned, R = Rz(yaw) * Ry(pitch) * Rx(roll).
void update_body_velocity(double vn, double ve, double vd, std::uint64_t rx,
                          Telemetry& t) noexcept {
    if (t.imu.attitude_rx_time_us == 0U) {
        return;  // no attitude yet: cannot rotate, leave the group unset
    }
    // Rebuild the NED attitude angles from the stored ENU / ArduPilot values.
    const double roll = t.imu.roll_deg * kDegToRad;
    const double pitch = t.imu.pitch_deg * kDegToRad;
    const double yaw = (90.0 - t.imu.yaw_deg) * kDegToRad;

    const double cr = std::cos(roll);
    const double sr = std::sin(roll);
    const double cp = std::cos(pitch);
    const double sp = std::sin(pitch);
    const double cy = std::cos(yaw);
    const double sy = std::sin(yaw);

    // Rows of R^T (= columns of R).
    const double x_frd = (cp * cy * vn) + (cp * sy * ve) - (sp * vd);
    const double y_frd = (((sr * sp * cy) - (cr * sy)) * vn) +
                         (((sr * sp * sy) + (cr * cy)) * ve) + (sr * cp * vd);
    const double z_frd = (((cr * sp * cy) + (sr * sy)) * vn) +
                         (((cr * sp * sy) - (sr * cy)) * ve) + (cr * cp * vd);

    BodyVelocityGroup b{};
    b.forward = x_frd;
    b.right = y_frd;
    b.up = -z_frd;
    b.yaw_rate = t.imu.gyro_up;  // already CCW-positive (from ATTITUDE)
    b.rx_time_us = rx;
    t.velocity_body = b;
    t.velocity_body_odom = b;  // MAVROS parity: same source, same values
}

void decode_local_position_ned(const mavlink_message_t& msg, std::uint64_t rx,
                               Telemetry& t) noexcept {
    mavlink_local_position_ned_t m{};
    mavlink_msg_local_position_ned_decode(&msg, &m);
    // NED -> ENU: swap x/y, negate z.
    t.local_position.east = static_cast<double>(m.y);
    t.local_position.north = static_cast<double>(m.x);
    t.local_position.up = -static_cast<double>(m.z);
    t.local_position.vel_east = static_cast<double>(m.vy);
    t.local_position.vel_north = static_cast<double>(m.vx);
    t.local_position.vel_up = -static_cast<double>(m.vz);
    t.local_position.fc_time_boot_ms = m.time_boot_ms;
    t.local_position.rx_time_us = rx;
    // Body velocity is derived from this same sample.
    update_body_velocity(static_cast<double>(m.vx), static_cast<double>(m.vy),
                         static_cast<double>(m.vz), rx, t);
}

void decode_attitude(const mavlink_message_t& msg, std::uint64_t rx, Telemetry& t) noexcept {
    mavlink_attitude_t m{};
    mavlink_msg_attitude_decode(&msg, &m);
    const double yaw_enu_deg = ned_yaw_rad_to_enu_deg(static_cast<double>(m.yaw));
    t.imu.yaw_deg = yaw_enu_deg;
    // Roll / pitch kept in ArduPilot's sign convention (see telemetry.hpp).
    t.imu.roll_deg = static_cast<double>(m.roll) * kRadToDeg;
    t.imu.pitch_deg = static_cast<double>(m.pitch) * kRadToDeg;
    // Body rates FRD -> RFU: roll rate is about forward (same sign), pitch
    // rate about right (same sign), yaw rate about down -> negate for up.
    t.imu.gyro_forward = static_cast<double>(m.rollspeed);
    t.imu.gyro_right = static_cast<double>(m.pitchspeed);
    t.imu.gyro_up = -static_cast<double>(m.yawspeed);
    t.imu.attitude_rx_time_us = rx;
    // MAVROS reports yaw with local position too; keep it current there.
    t.local_position.yaw_deg = yaw_enu_deg;
}

void decode_scaled_imu(const mavlink_message_t& msg, std::uint64_t rx, Telemetry& t) noexcept {
    mavlink_scaled_imu_t m{};
    mavlink_msg_scaled_imu_decode(&msg, &m);
    // milli-g, FRD -> m/s^2, RFU. Specific force: at rest z_frd = -1000 mg,
    // so accel_up = +9.81, matching MAVROS imu/data.
    const double mg_to_mps2 = kGravity / 1000.0;
    t.imu.accel_forward = static_cast<double>(m.xacc) * mg_to_mps2;
    t.imu.accel_right = static_cast<double>(m.yacc) * mg_to_mps2;
    t.imu.accel_up = -static_cast<double>(m.zacc) * mg_to_mps2;
    t.imu.accel_rx_time_us = rx;
}

void decode_global_position_int(const mavlink_message_t& msg, std::uint64_t rx,
                                Telemetry& t) noexcept {
    mavlink_global_position_int_t m{};
    mavlink_msg_global_position_int_decode(&msg, &m);
    // degE7 -> deg, mm -> m.
    t.global_position.lat = static_cast<double>(m.lat) * 1.0e-7;
    t.global_position.lon = static_cast<double>(m.lon) * 1.0e-7;
    t.global_position.alt = static_cast<double>(m.alt) * 1.0e-3;
    t.global_position.rx_time_us = rx;
    // hdg: centidegrees CW from North, UINT16_MAX = unknown -> NaN.
    t.heading_deg = (m.hdg == kU16Unknown)
                        ? kNaN
                        : bearing_deg_to_enu_heading_deg(static_cast<double>(m.hdg) * 0.01);
    t.heading_rx_time_us = rx;
}

void decode_home_position(const mavlink_message_t& msg, std::uint64_t rx, Telemetry& t) noexcept {
    mavlink_home_position_t m{};
    mavlink_msg_home_position_decode(&msg, &m);
    t.home.lat = static_cast<double>(m.latitude) * 1.0e-7;
    t.home.lon = static_cast<double>(m.longitude) * 1.0e-7;
    t.home.alt = static_cast<double>(m.altitude) * 1.0e-3;
    t.home.rx_time_us = rx;
}

void decode_gps_raw_int(const mavlink_message_t& msg, std::uint64_t rx, Telemetry& t) noexcept {
    mavlink_gps_raw_int_t m{};
    mavlink_msg_gps_raw_int_decode(&msg, &m);
    t.gps_status.fix_type = m.fix_type;
    t.gps_status.satellites_visible = m.satellites_visible;
    t.gps_status.eph = m.eph;
    t.gps_status.epv = m.epv;
    t.gps_status.rx_time_us = rx;

    // Ground speed (cm/s) + course (cdeg, CW from North) -> east/north.
    // If either is unknown the velocity group is left as it was (its age
    // then shows it is not being refreshed).
    if ((m.vel == kU16Unknown) || (m.cog == kU16Unknown)) {
        return;
    }
    const double speed = static_cast<double>(m.vel) * 0.01;
    const double course = static_cast<double>(m.cog) * 0.01 * kDegToRad;
    t.velocity_gps.east = speed * std::sin(course);
    t.velocity_gps.north = speed * std::cos(course);
    t.velocity_gps.up = 0.0;  // not in GPS_RAW_INT
    t.velocity_gps.rx_time_us = rx;
}

void decode_sys_status(const mavlink_message_t& msg, std::uint64_t rx, Telemetry& t) noexcept {
    mavlink_sys_status_t m{};
    mavlink_msg_sys_status_decode(&msg, &m);
    // Each field has its own "unknown" sentinel; map all of them to NaN.
    t.battery.voltage = (m.voltage_battery == kU16Unknown)
                            ? kNaN
                            : static_cast<double>(m.voltage_battery) * 1.0e-3;  // mV -> V
    t.battery.current = (m.current_battery == -1)
                            ? kNaN
                            : static_cast<double>(m.current_battery) * 0.01;    // cA -> A
    t.battery.percentage = (m.battery_remaining == -1)
                               ? kNaN
                               : static_cast<double>(m.battery_remaining) * 0.01;  // % -> 0..1
    t.battery.rx_time_us = rx;
}

void decode_vfr_hud(const mavlink_message_t& msg, std::uint64_t rx, Telemetry& t) noexcept {
    mavlink_vfr_hud_t m{};
    mavlink_msg_vfr_hud_decode(&msg, &m);
    t.vfr_hud.airspeed = static_cast<double>(m.airspeed);
    t.vfr_hud.groundspeed = static_cast<double>(m.groundspeed);
    t.vfr_hud.heading_deg = bearing_deg_to_enu_heading_deg(static_cast<double>(m.heading));
    t.vfr_hud.throttle = static_cast<double>(m.throttle);
    t.vfr_hud.altitude = static_cast<double>(m.alt);
    t.vfr_hud.climb = static_cast<double>(m.climb);
    t.vfr_hud.rx_time_us = rx;
}

void decode_rc_channels(const mavlink_message_t& msg, std::uint64_t rx, Telemetry& t) noexcept {
    mavlink_rc_channels_t m{};
    mavlink_msg_rc_channels_decode(&msg, &m);
    // The message has 18 named fields, not an array; copy them by name.
    t.rc.channels = {m.chan1_raw,  m.chan2_raw,  m.chan3_raw,  m.chan4_raw,  m.chan5_raw,
                     m.chan6_raw,  m.chan7_raw,  m.chan8_raw,  m.chan9_raw,  m.chan10_raw,
                     m.chan11_raw, m.chan12_raw, m.chan13_raw, m.chan14_raw, m.chan15_raw,
                     m.chan16_raw, m.chan17_raw, m.chan18_raw};
    // Clamp: a corrupt chancount must not claim more channels than exist.
    t.rc.count = (m.chancount > kRcChannels) ? static_cast<std::uint8_t>(kRcChannels)
                                             : m.chancount;
    t.rc.rssi = m.rssi;
    t.rc.rx_time_us = rx;
}

void decode_statustext(const mavlink_message_t& msg, std::uint64_t rx, Telemetry& t) noexcept {
    mavlink_statustext_t m{};
    mavlink_msg_statustext_decode(&msg, &m);
    // MAVLink's text is NOT null-terminated when all 50 chars are used, so
    // copy up to the first '\0' (bounded by 50) and always terminate.
    StatusTextGroup s{};
    std::size_t i = 0U;
    for (; i < kStatusTextLen; ++i) {
        const char c = m.text[i];
        if (c == '\0') {
            break;
        }
        s.text[i] = c;
    }
    s.text[i] = '\0';
    s.severity = m.severity;
    s.rx_time_us = rx;
    t.statustext = s;
}

void decode_ekf_status_report(const mavlink_message_t& msg, std::uint64_t rx,
                              Telemetry& t) noexcept {
    mavlink_ekf_status_report_t m{};
    mavlink_msg_ekf_status_report_decode(&msg, &m);
    t.ekf.flags = m.flags;
    t.ekf.velocity_variance = static_cast<double>(m.velocity_variance);
    t.ekf.pos_horiz_variance = static_cast<double>(m.pos_horiz_variance);
    t.ekf.pos_vert_variance = static_cast<double>(m.pos_vert_variance);
    t.ekf.compass_variance = static_cast<double>(m.compass_variance);
    t.ekf.terrain_alt_variance = static_cast<double>(m.terrain_alt_variance);
    t.ekf.rx_time_us = rx;
}

void decode_command_ack(const mavlink_message_t& msg, std::uint64_t rx, Telemetry& t) noexcept {
    mavlink_command_ack_t m{};
    mavlink_msg_command_ack_decode(&msg, &m);
    t.command_ack.command = m.command;
    t.command_ack.result = m.result;
    t.command_ack.rx_time_us = rx;
}

// Shared body of every COMMAND_LONG encoder.
void encode_command_long(const MavIds& ids, const MavTarget& target, std::uint16_t command,
                         std::uint8_t confirmation, float p1, float p2, float p7,
                         mavlink_message_t& out) noexcept {
    mavlink_command_long_t c{};
    c.target_system = target.sysid;
    c.target_component = target.compid;
    c.command = command;
    c.confirmation = confirmation;
    c.param1 = p1;
    c.param2 = p2;
    c.param7 = p7;  // params 3..6 unused by our commands: left 0
    static_cast<void>(mavlink_msg_command_long_encode(ids.sysid, ids.compid, &out, &c));
}

// Type masks for SET_POSITION_TARGET_*: a set bit means "ignore this field".
constexpr std::uint16_t kIgnorePos = static_cast<std::uint16_t>(
    POSITION_TARGET_TYPEMASK_X_IGNORE | POSITION_TARGET_TYPEMASK_Y_IGNORE |
    POSITION_TARGET_TYPEMASK_Z_IGNORE);
constexpr std::uint16_t kIgnoreVel = static_cast<std::uint16_t>(
    POSITION_TARGET_TYPEMASK_VX_IGNORE | POSITION_TARGET_TYPEMASK_VY_IGNORE |
    POSITION_TARGET_TYPEMASK_VZ_IGNORE);
constexpr std::uint16_t kIgnoreAcc = static_cast<std::uint16_t>(
    POSITION_TARGET_TYPEMASK_AX_IGNORE | POSITION_TARGET_TYPEMASK_AY_IGNORE |
    POSITION_TARGET_TYPEMASK_AZ_IGNORE);
constexpr std::uint16_t kIgnoreYaw =
    static_cast<std::uint16_t>(POSITION_TARGET_TYPEMASK_YAW_IGNORE);
constexpr std::uint16_t kIgnoreYawRate =
    static_cast<std::uint16_t>(POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE);

// The three kinds of local setpoint we send, as MAVROS does.
constexpr std::uint16_t kMaskPositionYaw =
    static_cast<std::uint16_t>(kIgnoreVel | kIgnoreAcc | kIgnoreYawRate);   // 0x09F8
constexpr std::uint16_t kMaskVelocityYawRate =
    static_cast<std::uint16_t>(kIgnorePos | kIgnoreAcc | kIgnoreYaw);       // 0x05C7
constexpr std::uint16_t kMaskAcceleration =
    static_cast<std::uint16_t>(kIgnorePos | kIgnoreVel | kIgnoreYaw | kIgnoreYawRate);  // 0x0C3F

// Shared body of every SET_POSITION_TARGET_LOCAL_NED encoder. Callers fill
// only the NED fields their mask uses; the rest stay 0 and are ignored.
void encode_local_target(const MavIds& ids, const MavTarget& target, std::uint32_t time_boot_ms,
                         std::uint8_t frame, std::uint16_t mask,
                         mavlink_set_position_target_local_ned_t& s,
                         mavlink_message_t& out) noexcept {
    s.time_boot_ms = time_boot_ms;
    s.target_system = target.sysid;
    s.target_component = target.compid;
    s.coordinate_frame = frame;
    s.type_mask = mask;
    static_cast<void>(
        mavlink_msg_set_position_target_local_ned_encode(ids.sysid, ids.compid, &out, &s));
}

// WGS84 ellipsoid constants for ned_to_gps().
constexpr double kWgs84A = 6378137.0;                    // semi-major axis, m
constexpr double kWgs84F = 1.0 / 298.257223563;          // flattening
constexpr double kWgs84E2 = kWgs84F * (2.0 - kWgs84F);   // first eccentricity squared

}  // namespace

// ---- public: inbound ---------------------------------------------------------

bool decode(const mavlink_message_t& msg, std::uint64_t rx_time_us, Telemetry& t) noexcept {
    switch (msg.msgid) {
        case MAVLINK_MSG_ID_HEARTBEAT:
            decode_heartbeat(msg, rx_time_us, t);
            return true;
        case MAVLINK_MSG_ID_EXTENDED_SYS_STATE:
            decode_extended_sys_state(msg, rx_time_us, t);
            return true;
        case MAVLINK_MSG_ID_LOCAL_POSITION_NED:
            decode_local_position_ned(msg, rx_time_us, t);
            return true;
        case MAVLINK_MSG_ID_ATTITUDE:
            decode_attitude(msg, rx_time_us, t);
            return true;
        case MAVLINK_MSG_ID_SCALED_IMU:
            decode_scaled_imu(msg, rx_time_us, t);
            return true;
        case MAVLINK_MSG_ID_GLOBAL_POSITION_INT:
            decode_global_position_int(msg, rx_time_us, t);
            return true;
        case MAVLINK_MSG_ID_HOME_POSITION:
            decode_home_position(msg, rx_time_us, t);
            return true;
        case MAVLINK_MSG_ID_GPS_RAW_INT:
            decode_gps_raw_int(msg, rx_time_us, t);
            return true;
        case MAVLINK_MSG_ID_SYS_STATUS:
            decode_sys_status(msg, rx_time_us, t);
            return true;
        case MAVLINK_MSG_ID_VFR_HUD:
            decode_vfr_hud(msg, rx_time_us, t);
            return true;
        case MAVLINK_MSG_ID_RC_CHANNELS:
            decode_rc_channels(msg, rx_time_us, t);
            return true;
        case MAVLINK_MSG_ID_STATUSTEXT:
            decode_statustext(msg, rx_time_us, t);
            return true;
        case MAVLINK_MSG_ID_EKF_STATUS_REPORT:
            decode_ekf_status_report(msg, rx_time_us, t);
            return true;
        case MAVLINK_MSG_ID_COMMAND_ACK:
            decode_command_ack(msg, rx_time_us, t);
            return true;
        default:
            return false;  // not a message we use
    }
}

// ---- public: outbound --------------------------------------------------------

void encode_heartbeat(const MavIds& ids, mavlink_message_t& out) noexcept {
    // We are a companion computer, not an autopilot.
    mavlink_heartbeat_t h{};
    h.type = MAV_TYPE_ONBOARD_CONTROLLER;
    h.autopilot = MAV_AUTOPILOT_INVALID;
    h.base_mode = 0U;
    h.custom_mode = 0U;
    h.system_status = MAV_STATE_ACTIVE;
    static_cast<void>(mavlink_msg_heartbeat_encode(ids.sysid, ids.compid, &out, &h));
}

void encode_timesync(const MavIds& ids, std::int64_t tc1_ns, std::int64_t ts1_ns,
                     mavlink_message_t& out) noexcept {
    // Request: tc1 = 0, ts1 = our time. Reply: tc1 = our time, ts1 = echoed.
    mavlink_timesync_t t{};
    t.tc1 = tc1_ns;
    t.ts1 = ts1_ns;
    static_cast<void>(mavlink_msg_timesync_encode(ids.sysid, ids.compid, &out, &t));
}

void encode_velocity(const MavIds& ids, const MavTarget& target, const VelocityEnu& v,
                     std::uint32_t time_boot_ms, mavlink_message_t& out) noexcept {
    // ENU -> NED: x = north, y = east, z = -up; yaw rate about down = -CCW.
    mavlink_set_position_target_local_ned_t s{};
    s.vx = static_cast<float>(v.north);
    s.vy = static_cast<float>(v.east);
    s.vz = static_cast<float>(-v.up);
    s.yaw_rate = static_cast<float>(-v.yaw_rate);
    encode_local_target(ids, target, time_boot_ms, MAV_FRAME_LOCAL_NED, kMaskVelocityYawRate, s,
                        out);
}

void encode_acceleration(const MavIds& ids, const MavTarget& target, const AccelEnu& a,
                         std::uint32_t time_boot_ms, mavlink_message_t& out) noexcept {
    // ENU -> NED, acceleration fields only.
    mavlink_set_position_target_local_ned_t s{};
    s.afx = static_cast<float>(a.north);
    s.afy = static_cast<float>(a.east);
    s.afz = static_cast<float>(-a.up);
    encode_local_target(ids, target, time_boot_ms, MAV_FRAME_LOCAL_NED, kMaskAcceleration, s,
                        out);
}

void encode_position(const MavIds& ids, const MavTarget& target, const PositionEnu& p,
                     std::uint32_t time_boot_ms, mavlink_message_t& out) noexcept {
    // ENU -> NED: x = north, y = east, z = -up; absolute yaw ENU -> NED.
    mavlink_set_position_target_local_ned_t s{};
    s.x = static_cast<float>(p.north);
    s.y = static_cast<float>(p.east);
    s.z = static_cast<float>(-p.up);
    s.yaw = static_cast<float>(enu_yaw_deg_to_ned_rad(p.yaw_deg));
    encode_local_target(ids, target, time_boot_ms, MAV_FRAME_LOCAL_NED, kMaskPositionYaw, s, out);
}

void encode_body_offset(const MavIds& ids, const MavTarget& target, const OffsetRfu& o,
                        std::uint32_t time_boot_ms, mavlink_message_t& out) noexcept {
    // RFU -> FRD: x = forward, y = right, z = -up. ArduPilot treats yaw in
    // BODY_OFFSET_NED as a heading change, CW positive: CCW change -> negate.
    mavlink_set_position_target_local_ned_t s{};
    s.x = static_cast<float>(o.forward);
    s.y = static_cast<float>(o.right);
    s.z = static_cast<float>(-o.up);
    s.yaw = static_cast<float>(-o.yaw_deg * kDegToRad);
    encode_local_target(ids, target, time_boot_ms, MAV_FRAME_BODY_OFFSET_NED, kMaskPositionYaw, s,
                        out);
}

void encode_position_global(const MavIds& ids, const MavTarget& target,
                            const PositionGlobal& g, std::uint32_t time_boot_ms,
                            mavlink_message_t& out) noexcept {
    // Altitude relative to home (GLOBAL_RELATIVE_ALT_INT), matching
    // MavrosAdapter.goto_global's "alt relative to home".
    mavlink_set_position_target_global_int_t s{};
    s.time_boot_ms = time_boot_ms;
    s.target_system = target.sysid;
    s.target_component = target.compid;
    s.coordinate_frame = MAV_FRAME_GLOBAL_RELATIVE_ALT_INT;
    s.type_mask = kMaskPositionYaw;
    // deg -> degE7, rounded to the nearest integer.
    s.lat_int = static_cast<std::int32_t>(std::lround(g.lat * 1.0e7));
    s.lon_int = static_cast<std::int32_t>(std::lround(g.lon * 1.0e7));
    s.alt = static_cast<float>(g.alt);
    s.yaw = static_cast<float>(enu_yaw_deg_to_ned_rad(g.yaw_deg));
    static_cast<void>(
        mavlink_msg_set_position_target_global_int_encode(ids.sysid, ids.compid, &out, &s));
}

void encode_arm(const MavIds& ids, const MavTarget& target, bool arm, std::uint8_t confirmation,
                mavlink_message_t& out) noexcept {
    // param1: 1 = arm, 0 = disarm. param2 = 0: no force (pre-arm checks apply).
    encode_command_long(ids, target, MAV_CMD_COMPONENT_ARM_DISARM, confirmation,
                        arm ? 1.0F : 0.0F, 0.0F, 0.0F, out);
}

void encode_set_mode(const MavIds& ids, const MavTarget& target, CopterMode mode,
                     std::uint8_t confirmation, mavlink_message_t& out) noexcept {
    // param1 flags "custom mode", param2 is the ArduCopter mode number.
    encode_command_long(ids, target, MAV_CMD_DO_SET_MODE, confirmation,
                        static_cast<float>(MAV_MODE_FLAG_CUSTOM_MODE_ENABLED),
                        static_cast<float>(static_cast<std::uint32_t>(mode)), 0.0F, out);
}

void encode_takeoff(const MavIds& ids, const MavTarget& target, double altitude_m,
                    std::uint8_t confirmation, mavlink_message_t& out) noexcept {
    // param7 = target altitude (m above home).
    encode_command_long(ids, target, MAV_CMD_NAV_TAKEOFF, confirmation, 0.0F, 0.0F,
                        static_cast<float>(altitude_m), out);
}

void encode_land(const MavIds& ids, const MavTarget& target, std::uint8_t confirmation,
                 mavlink_message_t& out) noexcept {
    // All params 0: land at the current position (lat/lon 0 = "here").
    encode_command_long(ids, target, MAV_CMD_NAV_LAND, confirmation, 0.0F, 0.0F, 0.0F, out);
}

void encode_set_message_interval(const MavIds& ids, const MavTarget& target, std::uint32_t msgid,
                                 std::int32_t interval_us, std::uint8_t confirmation,
                                 mavlink_message_t& out) noexcept {
    // param1 = message id, param2 = interval in microseconds (-1 = stop).
    encode_command_long(ids, target, MAV_CMD_SET_MESSAGE_INTERVAL, confirmation,
                        static_cast<float>(msgid), static_cast<float>(interval_us), 0.0F, out);
}

// ---- public: frame helpers ---------------------------------------------------

double ned_yaw_rad_to_enu_deg(double yaw_ned_rad) noexcept {
    if (!std::isfinite(yaw_ned_rad)) {
        return kNaN;
    }
    // remainder() wraps to [-180, 180]; move the -180 edge to +180 so the
    // range is (-180, 180] like atan2 in the MAVROS adapter.
    double enu = std::remainder(90.0 - (yaw_ned_rad * kRadToDeg), 360.0);
    if (enu <= -180.0) {
        enu += 360.0;
    }
    return enu;
}

double enu_yaw_deg_to_ned_rad(double yaw_enu_deg) noexcept {
    if (!std::isfinite(yaw_enu_deg)) {
        return kNaN;
    }
    // CCW from East -> CW from North, wrapped to [-pi, pi].
    return std::remainder((90.0 - yaw_enu_deg) * kDegToRad, 2.0 * kPi);
}

LatLon ned_to_gps(double home_lat, double home_lon, double north, double east) noexcept {
    LatLon r{};
    if (!std::isfinite(home_lat) || !std::isfinite(home_lon) || !std::isfinite(north) ||
        !std::isfinite(east)) {
        return r;  // NaN, NaN: home unknown or bad input
    }
    // Same order as MavrosAdapter: move north first, then east from the new
    // latitude. Each step uses the ellipsoid's radius of curvature there:
    //   M = meridian radius (north-south), N = prime-vertical radius (east-west).
    const double lat0 = home_lat * kDegToRad;
    // North step: M evaluated at the mid-latitude of the step for accuracy.
    const double s0 = std::sin(lat0);
    const double m0 = kWgs84A * (1.0 - kWgs84E2) / std::pow(1.0 - (kWgs84E2 * s0 * s0), 1.5);
    const double lat_mid = lat0 + (0.5 * north / m0);
    const double sm = std::sin(lat_mid);
    const double m_mid = kWgs84A * (1.0 - kWgs84E2) / std::pow(1.0 - (kWgs84E2 * sm * sm), 1.5);
    const double lat1 = lat0 + (north / m_mid);
    // East step: a geodesic leaving due east (as GeographicLib's Direct with
    // bearing 90 does), not the parallel - it curves slightly toward the
    // equator (~10 cm per km at 51 deg). Locally treated as a great circle on
    // a sphere of radius N, the radius of curvature in the east direction.
    const double s1 = std::sin(lat1);
    const double c1 = std::cos(lat1);
    const double n1 = kWgs84A / std::sqrt(1.0 - (kWgs84E2 * s1 * s1));
    const double m1 = kWgs84A * (1.0 - kWgs84E2) / std::pow(1.0 - (kWgs84E2 * s1 * s1), 1.5);
    const double sigma = east / n1;  // angular distance on that sphere
    const double dlon = std::atan2(std::sin(sigma), c1 * std::cos(sigma));
    const double lat_sphere = std::asin(s1 * std::cos(sigma));
    // Convert the southward drift from sphere-N metres to ellipsoid latitude.
    const double lat2 = lat1 + ((lat_sphere - lat1) * n1 / m1);
    r.lat = lat2 * kRadToDeg;
    r.lon = home_lon + (dlon * kRadToDeg);
    return r;
}

double bearing_deg_to_enu_heading_deg(double bearing_deg) noexcept {
    if (!std::isfinite(bearing_deg)) {
        return kNaN;
    }
    // Same formula as the MAVROS adapter: (90 - bearing) % 360, kept in [0, 360).
    double h = std::fmod(90.0 - bearing_deg, 360.0);
    if (h < 0.0) {
        h += 360.0;
    }
    if (h >= 360.0) {
        h -= 360.0;  // guards the rounding case -1e-15 + 360 == 360
    }
    return h;
}

}  // namespace udl_rta::mavlink
