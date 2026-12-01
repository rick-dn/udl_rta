// MAVLink codec: MAVLink messages <-> ENU telemetry and commands.
//
// Code flow:
//   inbound:   FcLink parses bytes into a mavlink_message_t
//              -> decode(msg, rx_time_us, telemetry)
//              -> switch on msgid -> one decode_* helper per message
//              -> helper converts units / NED->ENU and overwrites one group
//   outbound:  FcLink calls an encode_* function with ENU values
//              -> ENU->NED, units to MAVLink's -> mavlink_msg_*_encode()
//              -> FcLink serialises the mavlink_message_t and writes it
//   geo:       ned_to_gps(home, north, east) for FcLink::ned_to_gps()
//
// Each encoder produces what MAVROS sends for the matching MavrosAdapter call:
//   goto_local      -> SET_POSITION_TARGET_LOCAL_NED  (LOCAL_NED, position + yaw)
//   goto_body       -> SET_POSITION_TARGET_LOCAL_NED  (BODY_OFFSET_NED, position + yaw)
//   goto_global     -> SET_POSITION_TARGET_GLOBAL_INT (GLOBAL_RELATIVE_ALT_INT, position + yaw)
//   set_velocity    -> SET_POSITION_TARGET_LOCAL_NED  (LOCAL_NED, velocity + yaw rate)
//   set_acceleration-> SET_POSITION_TARGET_LOCAL_NED  (LOCAL_NED, acceleration)
//   arm / disarm, set_mode, takeoff, land, message interval -> COMMAND_LONG
//   clock sync (extra, no MavrosAdapter equivalent)          -> TIMESYNC
//
// Pure functions: no I/O, no clock, no global state, no heap. The caller
// supplies the receive time, so tests are fully deterministic.
//
// Source filtering is NOT done here: ArduPilot forwards other systems'
// traffic (e.g. the GCS's HEARTBEAT) onto our link, so FcLink must pass only
// messages from the autopilot (its sysid/compid) to decode().
//
// This is the only place frames are converted (SYS-005). Setpoint values are
// translated, not checked: callers pass finite values (INP-002, ASF-001).
//
// Requirements: SYS-005, LNK-001, LNK-002, INP-001..004, REC-001, REC-002, STD-003, STD-007.
#pragma once

#include <cstdint>

#include "ardupilotmega/mavlink.h"
#include "udl_rta/mavlink/copter_mode.hpp"
#include "udl_rta/mavlink/telemetry.hpp"

namespace udl_rta::mavlink {

// Our own MAVLink identity (sender of every encoded message).
struct MavIds {
    std::uint8_t sysid{1U};    // same as the vehicle: companion convention
    std::uint8_t compid{191U}; // MAV_COMP_ID_ONBOARD_COMPUTER
};

// The autopilot we address (learned from its HEARTBEAT by FcLink).
struct MavTarget {
    std::uint8_t sysid{1U};
    std::uint8_t compid{1U};   // MAV_COMP_ID_AUTOPILOT1
};

// Setpoint payloads, ENU / RFU, yaw CCW positive (SYS-005).
struct VelocityEnu {
    double east{0.0};      // m/s
    double north{0.0};
    double up{0.0};
    double yaw_rate{0.0};  // rad/s, CCW positive
};

struct AccelEnu {
    double east{0.0};      // m/s^2
    double north{0.0};
    double up{0.0};
};

struct PositionEnu {       // local frame, origin = EKF origin
    double east{0.0};      // m
    double north{0.0};
    double up{0.0};
    double yaw_deg{0.0};   // absolute, CCW from East
};

struct OffsetRfu {         // relative to the vehicle's current pose
    double right{0.0};     // m
    double forward{0.0};
    double up{0.0};
    double yaw_deg{0.0};   // heading change, CCW positive (ArduPilot treats
                           // yaw in BODY_OFFSET_NED as relative)
};

struct PositionGlobal {
    double lat{0.0};       // deg
    double lon{0.0};       // deg
    double alt{0.0};       // m above home (MavrosAdapter goto_global convention)
    double yaw_deg{0.0};   // absolute, CCW from East
};

struct LatLon {
    double lat{kNaN};      // deg
    double lon{kNaN};      // deg
};

// ---- inbound ---------------------------------------------------------------

// Updates the matching telemetry group. Returns true if the message type is
// one we use, false if it was ignored (telemetry untouched).
[[nodiscard]] bool decode(const mavlink_message_t& msg, std::uint64_t rx_time_us,
                          Telemetry& telemetry) noexcept;

// ---- outbound --------------------------------------------------------------
// Each writes one complete, finalised message into out. time_boot_ms is ours,
// informational only.

void encode_heartbeat(const MavIds& ids, mavlink_message_t& out) noexcept;

// TIMESYNC (no target fields: it goes to whoever is on the link).
// Request: tc1_ns = 0, ts1_ns = our time. Reply to a request: tc1_ns = our
// time, ts1_ns = the request's ts1 echoed. Both in nanoseconds.
void encode_timesync(const MavIds& ids, std::int64_t tc1_ns, std::int64_t ts1_ns,
                     mavlink_message_t& out) noexcept;

void encode_velocity(const MavIds& ids, const MavTarget& target, const VelocityEnu& v,
                     std::uint32_t time_boot_ms, mavlink_message_t& out) noexcept;

void encode_acceleration(const MavIds& ids, const MavTarget& target, const AccelEnu& a,
                         std::uint32_t time_boot_ms, mavlink_message_t& out) noexcept;

void encode_position(const MavIds& ids, const MavTarget& target, const PositionEnu& p,
                     std::uint32_t time_boot_ms, mavlink_message_t& out) noexcept;

void encode_body_offset(const MavIds& ids, const MavTarget& target, const OffsetRfu& o,
                        std::uint32_t time_boot_ms, mavlink_message_t& out) noexcept;

void encode_position_global(const MavIds& ids, const MavTarget& target,
                            const PositionGlobal& g, std::uint32_t time_boot_ms,
                            mavlink_message_t& out) noexcept;

// COMMAND_LONG wrappers. confirmation = 0 on first send, +1 per retry
// (MAVLink convention, lets the autopilot spot repeats).
void encode_arm(const MavIds& ids, const MavTarget& target, bool arm,
                std::uint8_t confirmation, mavlink_message_t& out) noexcept;

void encode_set_mode(const MavIds& ids, const MavTarget& target, CopterMode mode,
                     std::uint8_t confirmation, mavlink_message_t& out) noexcept;

// Takes off to altitude_m above home (GUIDED, armed).
void encode_takeoff(const MavIds& ids, const MavTarget& target, double altitude_m,
                    std::uint8_t confirmation, mavlink_message_t& out) noexcept;

// MAV_CMD_NAV_LAND at the current position (what MAVROS cmd/land sends with
// an empty request). ArduCopter switches to LAND mode.
void encode_land(const MavIds& ids, const MavTarget& target, std::uint8_t confirmation,
                 mavlink_message_t& out) noexcept;

// Asks the autopilot to stream msgid every interval_us (LNK-002).
// interval_us = -1 disables the stream.
void encode_set_message_interval(const MavIds& ids, const MavTarget& target,
                                 std::uint32_t msgid, std::int32_t interval_us,
                                 std::uint8_t confirmation, mavlink_message_t& out) noexcept;

// ---- frame / geo helpers -------------------------------------------------------

// NED yaw (rad, CW from North) -> ENU yaw (deg, CCW from East), (-180, 180].
[[nodiscard]] double ned_yaw_rad_to_enu_deg(double yaw_ned_rad) noexcept;

// ENU yaw (deg, CCW from East) -> NED yaw (rad, CW from North), [-pi, pi].
[[nodiscard]] double enu_yaw_deg_to_ned_rad(double yaw_enu_deg) noexcept;

// Compass bearing (deg, CW from North) -> heading (deg, CCW from East), [0, 360).
[[nodiscard]] double bearing_deg_to_enu_heading_deg(double bearing_deg) noexcept;

// MavrosAdapter.ned_to_gps(): offset north, then east (metres) from home ->
// lat/lon on the WGS84 ellipsoid. Accurate to millimetres for offsets up to
// a few kilometres. NaN if home is unknown (NaN) or inputs are not finite.
[[nodiscard]] LatLon ned_to_gps(double home_lat, double home_lon, double north,
                                double east) noexcept;

}  // namespace udl_rta::mavlink
