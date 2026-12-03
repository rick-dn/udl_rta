// FcLink: the MAVLink adapter to the flight controller - the C++ equivalent
// of ardupilot_autonomy's MavrosAdapter (udl_aa_dev/mavros_adapter.py).
//
// From outside it looks like MavrosAdapter: the same command functions with
// the same arguments, the same get_telemetry() groups, the same conventions
// (ENU world, RFU body, yaw CCW positive from East, yaw_rate rad/s). Extras are
// added alongside (link_status, stats, command_status, ekf, command_ack, rx times,
// clock sync: link_status().time_synced / fc_offset_us / rtt_us, fc_to_local_us).
//
// MavrosAdapter                          FcLink
//   get_telemetry()                        get_telemetry()
//   arm() / disarm()                       arm() / disarm()
//   set_mode(mode_name)                    set_mode(mode_name)
//   set_mode_guided()                      set_mode_guided()
//   takeoff(altitude)                      takeoff(altitude)
//   goto_global(lon, lat, alt, yaw_deg)    goto_global(lon, lat, alt, yaw_deg)
//   goto_local(east, north, up, yaw_deg)   goto_local(east, north, up, yaw_deg)
//   goto_body(right, forward, up, yaw_deg) goto_body(right, forward, up, yaw_deg)
//   set_velocity(east, north, up, yaw_rate) set_velocity(east, north, up, yaw_rate)
//   stop_velocity()                        stop_velocity()
//   publish_velocity(...)                  publish_velocity(...)
//   set_acceleration(east, north, up)      set_acceleration(east, north, up)
//   stop_acceleration()                    stop_acceleration()
//   publish_accel(east, north, up)         publish_accel(east, north, up)
//   land() / rtl()                         land() / rtl()
//   ned_to_gps(north, east) -> (lat, lon)  ned_to_gps(north, east) -> LatLon
//
// Code flow:
//   caller, every tick:   link.poll(now_us)       (stores now_us for the calls below)
//     1. service_connection()     reopen transport if closed (max 1/reconnect_period)
//     2. read_and_parse()         transport.read -> mavlink_frame_char_buffer
//                                 -> handle_message() per complete frame
//          handle_message():      learn autopilot from first ArduPilot HEARTBEAT,
//                                 drop everything not from it, decode() into
//                                 telemetry, settle command slots on COMMAND_ACK
//     3. service_heartbeat()      our HEARTBEAT at 1 Hz (LNK-001)
//     4. service_rate_requests()  SET_MESSAGE_INTERVAL, one in flight at a time (LNK-002)
//     5. service_command_retries() resend unacked commands, then TimedOut
//     6. service_timesync()       TIMESYNC request every timesync_period (see time_sync.hpp)
//     7. flush_tx()               write queued bytes, keep any remainder
//   TIMESYNC received from the autopilot (inside handle_message):
//     tc1 != 0 -> reply to a request: TimeSync::on_reply() updates the offset
//     tc1 == 0 -> ArduPilot's own request: answered with our time (it logs RTT)
//   caller, any time:     the MavrosAdapter-style calls above (queued; sent on
//                         the next poll's flush) and the extras
//
// Differences from MavrosAdapter (behaviour, not interface):
//   - commands are tracked: COMMAND_ACK is matched, unacked commands are
//     retried, the result is readable via command_status() (extra).
//   - setpoints are queued once per call (MavrosAdapter published goto_* 3x).
//   - get_telemetry() while the link is down: mode = "", bools false, numbers
//     NaN (MavrosAdapter used 0). See blank_telemetry().
//   - return value: true = queued for sending (MavrosAdapter returned True
//     once the ROS call was made). false = no autopilot yet, unknown mode
//     name, or send buffer full.
//
// Single-threaded, no callbacks: all I/O happens inside poll(). FcLink never
// reads a clock: time comes from poll(now_us). Fixed buffers, bounded work.
//
// FcLink reports facts and makes no safety decisions (e.g. Accepted only means
// ArduPilot acknowledged; confirming the mode from HEARTBEAT is the core's job,
// REC-002). It is linked into the udl_rta process only; the primary never
// calls it (SYS-001).
//
// Requirements: SYS-001, SYS-005, LNK-001, LNK-002, LNK-004, INP-001, INP-002,
// REC-001, REC-002, STD-003, STD-004, STD-007.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "udl_rta/mavlink/codec.hpp"
#include "udl_rta/mavlink/telemetry.hpp"
#include "udl_rta/mavlink/time_sync.hpp"
#include "udl_rta/mavlink/transport.hpp"
#include "udl_rta/mavlink/tx_buffer.hpp"

namespace udl_rta::mavlink {

// ---- configuration -------------------------------------------------------------

struct RateRequest {
    std::uint32_t msgid{0U};
    std::uint16_t rate_hz{0U};
};

inline constexpr std::size_t kMaxRateRequests = 16U;

struct FcLinkConfig {
    MavIds ids{};
    std::array<RateRequest, kMaxRateRequests> rates{};
    std::size_t rate_count{0U};                    // entries of rates[] in use
    std::uint64_t heartbeat_period_us{1000000U};   // LNK-001: 1 Hz
    std::uint64_t link_timeout_us{1500000U};       // LNK-004: [1.5 s]
    std::uint64_t reconnect_period_us{1000000U};   // reopen attempts at most 1/s
    std::uint64_t cmd_retry_period_us{300000U};    // [300 ms] between resends
    std::uint8_t cmd_max_retries{3U};              // [3] resends, then TimedOut
    std::uint64_t timesync_period_us{1000000U};    // TIMESYNC request 1/s
    std::uint64_t timesync_max_rtt_us{100000U};    // [100 ms] slower replies dropped
    std::size_t max_rx_bytes_per_poll{4096U};      // bounds work per tick
};

// The message set the RTA needs, at the rates the input manager expects.
[[nodiscard]] FcLinkConfig default_fc_link_config() noexcept;

// ---- status types (extras) -----------------------------------------------------------

enum class CommandKind : std::uint8_t { SetMode = 0U, Arm, Takeoff, Land, MessageInterval };
inline constexpr std::size_t kCommandKinds = 5U;

enum class CommandState : std::uint8_t {
    Idle,      // never sent (or reset by reconnect)
    Pending,   // sent, waiting for COMMAND_ACK
    Accepted,  // MAV_RESULT_ACCEPTED
    Rejected,  // any other MAV_RESULT (see mav_result)
    TimedOut,  // no ack after all retries
};

struct CommandStatus {
    CommandState state{CommandState::Idle};
    std::uint8_t mav_result{0U};  // MAV_RESULT from the ack (Accepted / Rejected)
    std::uint8_t attempts{0U};    // attempts so far, including the first and
                                  // any that could not be queued (TX ring full)
};

struct LinkStatus {
    bool transport_open{false};
    bool autopilot_found{false};    // target learned from its HEARTBEAT
    bool link_ok{false};            // open AND found AND heartbeat age <= link_timeout_us
    bool rates_configured{false};   // every rate request answered
    std::uint8_t rates_rejected{0U};// of those, how many were not accepted
    MavTarget target{};
    std::uint64_t heartbeat_age_us{0U};  // UINT64_MAX if never received
    bool time_synced{false};        // at least one good TIMESYNC sample this session
    std::int64_t fc_offset_us{0};   // FC clock (since FC boot) minus ours; 0 if not synced
    std::uint64_t rtt_us{0U};       // round trip of the sample in use; 0 if not synced
};

struct MsgCount {
    std::uint32_t msgid{0U};
    std::uint32_t count{0U};
};

inline constexpr std::size_t kMaxCountedMsgs = 32U;

struct LinkStats {
    std::uint64_t bytes_rx{0U};
    std::uint64_t bytes_tx{0U};
    std::uint64_t msgs_rx{0U};             // every valid frame, any source
    std::uint64_t msgs_from_autopilot{0U}; // frames that reached decode()
    std::uint64_t parse_errors{0U};        // bad CRC / bad signature
    std::uint64_t seq_gaps{0U};            // autopilot frames lost (sequence jumps)
    std::uint64_t tx_dropped{0U};          // frames not queued: buffer full
    std::uint64_t reconnects{0U};          // successful opens after the first
    std::uint64_t timesync_samples{0U};    // TIMESYNC replies accepted
    std::uint64_t timesync_rejected{0U};   // replies too slow (rtt > timesync_max_rtt_us)
    std::uint64_t timesync_clock_jumps{0U};// FC clock jumped (e.g. reboot): estimate restarted
    std::array<MsgCount, kMaxCountedMsgs> per_msg{};  // autopilot frames by msgid
    std::size_t per_msg_used{0U};

    // Count for one msgid (0 if never seen). Linear, bounded by kMaxCountedMsgs.
    [[nodiscard]] std::uint32_t count_for(std::uint32_t msgid) const noexcept;
};

// ---- the adapter ------------------------------------------------------------------

class FcLink {
public:
    FcLink(Transport& transport, const FcLinkConfig& config) noexcept;

    FcLink(const FcLink&) = delete;
    FcLink& operator=(const FcLink&) = delete;
    FcLink(FcLink&&) = delete;
    FcLink& operator=(FcLink&&) = delete;
    ~FcLink() = default;

    // Does all I/O. Call once per tick with monotonic microseconds.
    void poll(std::uint64_t now_us) noexcept;

    // ---- MavrosAdapter API: telemetry ----------------------------------------------
    // Snapshot; blank_telemetry() of it while the link is not OK.
    [[nodiscard]] Telemetry get_telemetry() const noexcept;

    // ---- MavrosAdapter API: commands (tracked, see command_status) -------------------
    [[nodiscard]] bool arm() noexcept;
    [[nodiscard]] bool disarm() noexcept;
    [[nodiscard]] bool set_mode(const char* mode_name) noexcept;  // e.g. "GUIDED"
    [[nodiscard]] bool set_mode_guided() noexcept;
    [[nodiscard]] bool takeoff(double altitude) noexcept;         // m above home
    [[nodiscard]] bool land() noexcept;                           // MAV_CMD_NAV_LAND
    [[nodiscard]] bool rtl() noexcept;                            // mode RTL

    // ---- MavrosAdapter API: setpoints (GUIDED; untracked - no ack exists) ------------
    // Absolute position: lon, lat in deg; alt m above home; yaw CCW from East.
    [[nodiscard]] bool goto_global(double lon, double lat, double alt, double yaw_deg) noexcept;
    // Absolute position in the local ENU frame (origin = EKF origin).
    [[nodiscard]] bool goto_local(double east, double north, double up, double yaw_deg) noexcept;
    // Offset from the current pose, RFU; yaw_deg = heading change, CCW positive.
    [[nodiscard]] bool goto_body(double right, double forward, double up, double yaw_deg) noexcept;
    // ENU velocity (m/s), yaw_rate rad/s CCW positive.
    [[nodiscard]] bool set_velocity(double east, double north, double up, double yaw_rate) noexcept;
    [[nodiscard]] bool stop_velocity() noexcept;  // one zero setpoint
    [[nodiscard]] bool publish_velocity(double east, double north, double up,
                                        double yaw_rate) noexcept;
    // ENU acceleration (m/s^2).
    [[nodiscard]] bool set_acceleration(double east, double north, double up) noexcept;
    [[nodiscard]] bool stop_acceleration() noexcept;  // one zero setpoint
    [[nodiscard]] bool publish_accel(double east, double north, double up) noexcept;

    // ---- MavrosAdapter API: helper ------------------------------------------------------
    // North/east offset (m) from home -> lat/lon (deg). NaN if home unknown.
    [[nodiscard]] LatLon ned_to_gps(double north, double east) const noexcept;

    // ---- extras ------------------------------------------------------------------------
    [[nodiscard]] LinkStatus link_status() const noexcept;
    [[nodiscard]] const LinkStats& stats() const noexcept { return stats_; }
    [[nodiscard]] CommandStatus command_status(CommandKind kind) const noexcept;
    // FC timestamp (us since FC boot, e.g. local_position.fc_time_boot_ms * 1000)
    // -> our poll() clock. False until time_synced.
    [[nodiscard]] bool fc_to_local_us(std::uint64_t fc_us, std::uint64_t& local_us) const noexcept;

private:
    // What a command slot needs to re-encode itself on retry.
    struct CommandSlot {
        CommandStatus status{};
        std::uint64_t last_send_us{0U};
        CopterMode mode{CopterMode::Stabilize};  // SetMode
        bool arm{false};                         // Arm
        double altitude_m{0.0};                  // Takeoff
        std::uint32_t msgid{0U};                 // MessageInterval
        std::int32_t interval_us{0};             // MessageInterval
    };

    void service_connection(std::uint64_t now) noexcept;
    void read_and_parse(std::uint64_t now) noexcept;
    void handle_message(const mavlink_message_t& msg, std::uint64_t now) noexcept;
    [[nodiscard]] bool from_autopilot(const mavlink_message_t& msg) noexcept;
    void handle_command_ack(const mavlink_message_t& msg, std::uint64_t now) noexcept;
    void service_heartbeat(std::uint64_t now) noexcept;
    void service_rate_requests(std::uint64_t now) noexcept;
    void service_command_retries(std::uint64_t now) noexcept;
    void service_timesync(std::uint64_t now) noexcept;
    void handle_timesync(const mavlink_message_t& msg, std::uint64_t now) noexcept;
    [[nodiscard]] bool start_command(CommandKind kind) noexcept;
    [[nodiscard]] bool send_slot(CommandKind kind, std::uint64_t now) noexcept;
    [[nodiscard]] bool start_mode(CopterMode mode) noexcept;
    [[nodiscard]] bool queue_setpoint(const mavlink_message_t& msg) noexcept;
    [[nodiscard]] bool queue(const mavlink_message_t& msg) noexcept;
    [[nodiscard]] std::uint32_t boot_ms() const noexcept;
    void flush_tx() noexcept;
    void reset_session() noexcept;
    void count_msg(std::uint32_t msgid) noexcept;

    [[nodiscard]] CommandSlot& slot(CommandKind kind) noexcept;
    [[nodiscard]] const CommandSlot& slot(CommandKind kind) const noexcept;

    Transport& transport_;
    FcLinkConfig config_;

    std::uint64_t now_us_{0U};  // time of the latest poll(); used by every call

    // Parser state owned here (no c_library global channel state on receive).
    mavlink_message_t rx_msg_{};
    mavlink_status_t rx_status_{};
    std::array<std::uint8_t, 512> rx_chunk_{};

    TxBuffer<2048> tx_{};
    Telemetry telemetry_{};
    LinkStats stats_{};

    bool ever_opened_{false};
    std::uint64_t last_open_attempt_us_{0U};
    bool open_attempted_{false};

    bool autopilot_found_{false};
    MavTarget target_{};
    bool have_seq_{false};
    std::uint8_t last_seq_{0U};

    bool heartbeat_sent_{false};
    std::uint64_t last_heartbeat_us_{0U};

    std::size_t rate_index_{0U};   // next rates[] entry to request
    bool rate_in_flight_{false};
    std::uint8_t rates_rejected_{0U};

    std::array<CommandSlot, kCommandKinds> slots_{};

    TimeSync time_sync_;
    bool timesync_sent_{false};
    std::uint64_t last_timesync_us_{0U};
};

}  // namespace udl_rta::mavlink
