// Vehicle telemetry snapshot: the same groups, field names and conventions as
// the ardupilot_autonomy MavrosAdapter's get_telemetry(), plus extras.
//
// Code flow:
//   FcLink owns one Telemetry
//     -> each received MAVLink message is passed to decode() (codec.hpp)
//     -> decode() overwrites the matching group and stamps its rx_time_us
//     -> FcLink::get_telemetry() returns it, or blank_telemetry() of it when
//        the link is down
//
// Conventions (SYS-005), identical to MavrosAdapter:
//   world frame  ENU   east / north / up, metres, m/s
//   body frame   RFU   right / forward / up
//   yaw          degrees, CCW positive from East
//                local_position.yaw_deg and imu.yaw_deg in (-180, 180]
//                heading_deg and vfr_hud.heading_deg in [0, 360)
//   rates rad/s (CCW positive about up);  lat/lon degrees;  altitudes metres
//
// MavrosAdapter fields (exact):
//   state{armed, mode, in_air}  home{lat,lon,alt}  global_position{lat,lon,alt}
//   local_position{east,north,up,yaw_deg}  velocity_body{right,forward,up,yaw_rate}
//   velocity_body_odom{...}  velocity_gps{east,north,up}
//   imu{yaw_deg, gyro_right/forward/up, accel_right/forward/up}
//   battery{voltage,current,percentage}  gps_status{fix_type,satellites_visible,eph,epv}
//   heading_deg  vfr_hud{airspeed,groundspeed,heading_deg,throttle,altitude,climb}
//   rc{channels, rssi}  statustext{text, severity}
//
// Extras (not in MavrosAdapter):
//   - rx_time_us on every group: udl_rta monotonic us when last updated,
//     0 = never. Freshness = now - rx_time_us (INP-001).
//   - state.custom_mode, system_status, landed_state; local_position velocity
//     and fc_time_boot_ms; imu roll/pitch; rc.count; ekf; command_ack.
//
// Deliberate differences:
//   - unknown values are NaN, never a plausible number (INP-002).
//   - blank telemetry (link down) uses NaN for numbers, not 0 - see
//     blank_telemetry(). mode = "" and false bools exactly as MavrosAdapter.
//   - in_air comes from ArduPilot's own land detector (EXTENDED_SYS_STATE),
//     not an altitude threshold.
//   - altitudes are AMSL as ArduPilot sends them (MAVROS reports WGS84
//     ellipsoid height for global position).
//
// Field names follow MavrosAdapter (east, north, ...) with units given above
// rather than in each name - a recorded deviation from STD-008.
//
// Requirements: SYS-005, INP-001, INP-002, INP-003, INP-004, REC-002, STD-003.
#pragma once

#include <array>
#include <cstdint>
#include <limits>

namespace udl_rta::mavlink {

inline constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

struct StateGroup {
    bool armed{false};
    const char* mode{""};              // name, "" until first HEARTBEAT / link down
    bool in_air{false};                // land detector: IN_AIR, TAKEOFF or LANDING
    // extras
    std::uint32_t custom_mode{0U};     // raw ArduCopter mode number
    std::uint8_t system_status{0U};    // MAV_STATE
    std::uint8_t landed_state{0U};     // raw MAV_LANDED_STATE (0 = undefined)
    std::uint64_t rx_time_us{0U};      // HEARTBEAT
    std::uint64_t landed_rx_time_us{0U};  // EXTENDED_SYS_STATE
};

struct GlobalGroup {
    double lat{kNaN};                  // deg
    double lon{kNaN};                  // deg
    double alt{kNaN};                  // m AMSL
    std::uint64_t rx_time_us{0U};
};

struct LocalPositionGroup {
    double east{kNaN};                 // m from EKF origin
    double north{kNaN};
    double up{kNaN};
    double yaw_deg{kNaN};              // from latest ATTITUDE
    // extras: world-frame velocity (the RTA needs ENU velocity) and FC time
    double vel_east{kNaN};             // m/s
    double vel_north{kNaN};
    double vel_up{kNaN};
    std::uint32_t fc_time_boot_ms{0U};
    std::uint64_t rx_time_us{0U};
};

struct BodyVelocityGroup {
    double right{kNaN};                // m/s, RFU
    double forward{kNaN};
    double up{kNaN};
    double yaw_rate{kNaN};             // rad/s, CCW positive
    std::uint64_t rx_time_us{0U};
};

struct GpsVelocityGroup {
    double east{kNaN};                 // m/s, horizontal only (GPS course + speed)
    double north{kNaN};
    double up{kNaN};                   // GPS_RAW_INT has no vertical speed: always 0
    std::uint64_t rx_time_us{0U};
};

struct ImuGroup {
    double yaw_deg{kNaN};
    double gyro_right{kNaN};           // rad/s, RFU
    double gyro_forward{kNaN};
    double gyro_up{kNaN};
    double accel_right{kNaN};          // m/s^2, RFU, includes gravity (+9.81 up at rest)
    double accel_forward{kNaN};
    double accel_up{kNaN};
    // extras, in ArduPilot's sign convention:
    // roll positive = right wing down, pitch positive = nose up.
    double roll_deg{kNaN};
    double pitch_deg{kNaN};
    std::uint64_t attitude_rx_time_us{0U};  // ATTITUDE (yaw, roll, pitch, gyro)
    std::uint64_t accel_rx_time_us{0U};     // SCALED_IMU (accel)
};

struct BatteryGroup {
    double voltage{kNaN};              // V
    double current{kNaN};              // A
    double percentage{kNaN};           // 0..1, as MAVROS BatteryState
    std::uint64_t rx_time_us{0U};
};

struct GpsStatusGroup {
    std::uint8_t fix_type{0U};         // GPS_FIX_TYPE (3 = 3D fix)
    std::uint8_t satellites_visible{0U};  // 255 = unknown
    std::uint16_t eph{0U};             // HDOP * 100, UINT16_MAX = unknown
    std::uint16_t epv{0U};             // VDOP * 100, UINT16_MAX = unknown
    std::uint64_t rx_time_us{0U};
};

struct VfrHudGroup {
    double airspeed{kNaN};             // m/s
    double groundspeed{kNaN};          // m/s
    double heading_deg{kNaN};          // [0, 360), CCW from East
    double throttle{kNaN};             // percent 0..100
    double altitude{kNaN};             // m AMSL
    double climb{kNaN};                // m/s
    std::uint64_t rx_time_us{0U};
};

inline constexpr std::size_t kRcChannels = 18U;

struct RcGroup {
    std::array<std::uint16_t, kRcChannels> channels{};  // PWM us, UINT16_MAX = unused
    std::uint8_t rssi{0U};             // 0..254, 255 = unknown
    std::uint8_t count{0U};            // extra: channels actually received
    std::uint64_t rx_time_us{0U};
};

inline constexpr std::size_t kStatusTextLen = 50U;  // MAVLink STATUSTEXT payload

struct StatusTextGroup {
    std::array<char, kStatusTextLen + 1U> text{};  // always null-terminated
    std::uint8_t severity{0U};         // MAV_SEVERITY
    std::uint64_t rx_time_us{0U};
};

// extra
struct EkfGroup {
    std::uint16_t flags{0U};           // EKF_STATUS_FLAGS bitmask
    double velocity_variance{kNaN};    // normalised: < 1 good, >= 1 failing
    double pos_horiz_variance{kNaN};
    double pos_vert_variance{kNaN};
    double compass_variance{kNaN};
    double terrain_alt_variance{kNaN};
    std::uint64_t rx_time_us{0U};
};

// extra
struct CommandAckGroup {
    std::uint16_t command{0U};         // MAV_CMD being acknowledged
    std::uint8_t result{0U};           // MAV_RESULT
    std::uint64_t rx_time_us{0U};      // last ack only; FcLink matches it to its request
};

struct Telemetry {
    StateGroup state;
    GlobalGroup home;
    GlobalGroup global_position;
    LocalPositionGroup local_position;
    BodyVelocityGroup velocity_body;
    BodyVelocityGroup velocity_body_odom;  // same source as velocity_body (MAVROS parity)
    GpsVelocityGroup velocity_gps;
    ImuGroup imu;
    BatteryGroup battery;
    GpsStatusGroup gps_status;
    double heading_deg{kNaN};              // [0, 360), from GLOBAL_POSITION_INT.hdg
    std::uint64_t heading_rx_time_us{0U};  // extra
    VfrHudGroup vfr_hud;
    RcGroup rc;
    StatusTextGroup statustext;
    EkfGroup ekf;                          // extra
    CommandAckGroup command_ack;           // extra
};

// What get_telemetry() reports when the link is down (MavrosAdapter's
// _blank_telemetry, made safer): mode = "", bools false, integers 0, every
// number NaN - so nothing reads as a real value. The rx_time_us fields are
// copied from src, so each group's age still shows how stale it is.
[[nodiscard]] Telemetry blank_telemetry(const Telemetry& src) noexcept;

}  // namespace udl_rta::mavlink
