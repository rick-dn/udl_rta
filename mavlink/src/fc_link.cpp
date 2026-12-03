// FcLink implementation. See fc_link.hpp for the API and full code flow.
//
// Code flow (poll):
//   now_us_ = now -> service_connection -> read_and_parse -> service_heartbeat
//   -> service_rate_requests -> service_command_retries -> service_timesync -> flush_tx
//
// Code flow (a received byte):
//   rx_chunk_[i] -> mavlink_frame_char_buffer()
//     INCOMPLETE  -> keep feeding
//     BAD_CRC/SIG -> stats_.parse_errors++
//     OK          -> handle_message()
//                      HEARTBEAT from an ArduPilot autopilot? learn target
//                      not from target? drop
//                      seq gap count, per-msg count, decode() into telemetry
//                      COMMAND_ACK? settle the matching command slot
//                      TIMESYNC?    reply -> TimeSync sample; request -> answer it
//
// Code flow (a tracked command: arm, disarm, set_mode*, rtl, takeoff, land,
// rate request):
//   fill slot -> start_command(): reset status -> send_slot(): encode with
//   confirmation = attempts, queue, Pending
//   each poll: Pending and retry period elapsed?
//     -> resend (attempts < 1 + max_retries) or TimedOut
//   COMMAND_ACK for that MAV_CMD -> Accepted / Rejected (IN_PROGRESS keeps Pending)
//
// Code flow (a setpoint: goto_*, set/publish/stop_velocity, *_accel*):
//   encode with ENU->NED in the codec -> queue_setpoint() -> sent on next flush
//
// Requirements: SYS-001, SYS-005, LNK-001, LNK-002, LNK-004, INP-001, INP-002,
// REC-001, REC-002, STD-003, STD-004, STD-007.
#include "udl_rta/mavlink/fc_link.hpp"

#include <limits>

namespace udl_rta::mavlink {

namespace {

constexpr std::uint64_t kNever = std::numeric_limits<std::uint64_t>::max();

[[nodiscard]] std::size_t index_of(CommandKind kind) noexcept {
    return static_cast<std::size_t>(kind);
}

// MAV_CMD -> our slot. Returns false for commands we never send.
[[nodiscard]] bool kind_for_command(std::uint16_t command, CommandKind& out) noexcept {
    switch (command) {
        case MAV_CMD_DO_SET_MODE:
            out = CommandKind::SetMode;
            return true;
        case MAV_CMD_COMPONENT_ARM_DISARM:
            out = CommandKind::Arm;
            return true;
        case MAV_CMD_NAV_TAKEOFF:
            out = CommandKind::Takeoff;
            return true;
        case MAV_CMD_NAV_LAND:
            out = CommandKind::Land;
            return true;
        case MAV_CMD_SET_MESSAGE_INTERVAL:
            out = CommandKind::MessageInterval;
            return true;
        default:
            return false;
    }
}

// Hz -> MAVLink interval in microseconds. 0 Hz means "stop the stream" (-1).
[[nodiscard]] std::int32_t interval_from_hz(std::uint16_t hz) noexcept {
    if (hz == 0U) {
        return -1;
    }
    return static_cast<std::int32_t>(1000000U / static_cast<std::uint32_t>(hz));
}

}  // namespace

// ---- configuration ---------------------------------------------------------------

FcLinkConfig default_fc_link_config() noexcept {
    FcLinkConfig c{};
    // Rates chosen for the input manager's freshness limits (INP-001):
    // position/attitude at the 50 Hz tick rate, health and status slower.
    const std::array<RateRequest, 11> wanted{{
        {MAVLINK_MSG_ID_LOCAL_POSITION_NED, 50U},
        {MAVLINK_MSG_ID_ATTITUDE, 50U},
        {MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 10U},
        {MAVLINK_MSG_ID_SCALED_IMU, 10U},
        {MAVLINK_MSG_ID_EKF_STATUS_REPORT, 5U},
        {MAVLINK_MSG_ID_EXTENDED_SYS_STATE, 5U},
        {MAVLINK_MSG_ID_GPS_RAW_INT, 5U},
        {MAVLINK_MSG_ID_VFR_HUD, 5U},
        {MAVLINK_MSG_ID_RC_CHANNELS, 5U},
        {MAVLINK_MSG_ID_SYS_STATUS, 2U},
        {MAVLINK_MSG_ID_HOME_POSITION, 1U},
    }};
    for (std::size_t i = 0U; i < wanted.size(); ++i) {
        c.rates[i] = wanted[i];
    }
    c.rate_count = wanted.size();
    return c;
}

std::uint32_t LinkStats::count_for(std::uint32_t msgid) const noexcept {
    for (std::size_t i = 0U; i < per_msg_used; ++i) {
        if (per_msg[i].msgid == msgid) {
            return per_msg[i].count;
        }
    }
    return 0U;
}

// ---- construction / accessors -------------------------------------------------------

FcLink::FcLink(Transport& transport, const FcLinkConfig& config) noexcept
    : transport_(transport), config_(config), time_sync_(config.timesync_max_rtt_us) {
    // Never trust rate_count beyond the array it indexes.
    if (config_.rate_count > kMaxRateRequests) {
        config_.rate_count = kMaxRateRequests;
    }
}

FcLink::CommandSlot& FcLink::slot(CommandKind kind) noexcept { return slots_[index_of(kind)]; }

const FcLink::CommandSlot& FcLink::slot(CommandKind kind) const noexcept {
    return slots_[index_of(kind)];
}

CommandStatus FcLink::command_status(CommandKind kind) const noexcept { return slot(kind).status; }

LinkStatus FcLink::link_status() const noexcept {
    LinkStatus s{};
    s.transport_open = transport_.is_open();
    s.autopilot_found = autopilot_found_;
    s.target = target_;
    s.rates_configured = autopilot_found_ && (rate_index_ >= config_.rate_count) && !rate_in_flight_;
    s.rates_rejected = rates_rejected_;
    // Heartbeat age from the state group's receive time (0 = never).
    const std::uint64_t rx = telemetry_.state.rx_time_us;
    s.heartbeat_age_us = (rx == 0U) ? kNever : ((now_us_ >= rx) ? (now_us_ - rx) : 0U);
    s.link_ok = s.transport_open && autopilot_found_ && (s.heartbeat_age_us <= config_.link_timeout_us);
    s.time_synced = time_sync_.synced();
    s.fc_offset_us = time_sync_.offset_us();
    s.rtt_us = time_sync_.rtt_us();
    return s;
}

bool FcLink::fc_to_local_us(std::uint64_t fc_us, std::uint64_t& local_us) const noexcept {
    return time_sync_.fc_to_local_us(fc_us, local_us);
}

Telemetry FcLink::get_telemetry() const noexcept {
    // Link down: report blank values (mode "", NaN) instead of stale ones.
    return link_status().link_ok ? telemetry_ : blank_telemetry(telemetry_);
}

LatLon FcLink::ned_to_gps(double north, double east) const noexcept {
    // Uses the raw home position: NaN until HOME_POSITION has been received.
    return ::udl_rta::mavlink::ned_to_gps(telemetry_.home.lat, telemetry_.home.lon, north, east);
}

// ---- poll -------------------------------------------------------------------------------

void FcLink::poll(std::uint64_t now_us) noexcept {
    now_us_ = now_us;  // every API call between polls uses this time
    // Fixed order every tick (see header).
    service_connection(now_us);
    if (!transport_.is_open()) {
        return;  // nothing else can happen without a link
    }
    read_and_parse(now_us);
    service_heartbeat(now_us);
    service_rate_requests(now_us);
    service_command_retries(now_us);
    service_timesync(now_us);
    flush_tx();
}

void FcLink::service_connection(std::uint64_t now) noexcept {
    if (transport_.is_open()) {
        return;
    }
    // Rate-limit reopen attempts: open() may block up to its connect timeout.
    if (open_attempted_ && ((now - last_open_attempt_us_) < config_.reconnect_period_us)) {
        return;
    }
    open_attempted_ = true;
    last_open_attempt_us_ = now;
    const IoResult r = transport_.open();
    if (r.status != IoStatus::Ok) {
        return;  // try again after reconnect_period_us
    }
    // Fresh connection: whatever we knew about the previous session is void.
    if (ever_opened_) {
        ++stats_.reconnects;
    }
    ever_opened_ = true;
    reset_session();
}

void FcLink::reset_session() noexcept {
    // Restart the parser so a half frame from the old connection is discarded.
    rx_msg_ = mavlink_message_t{};
    rx_status_ = mavlink_status_t{};
    tx_.clear();
    autopilot_found_ = false;
    target_ = MavTarget{};
    have_seq_ = false;
    heartbeat_sent_ = false;  // send ours immediately
    rate_index_ = 0U;
    rate_in_flight_ = false;
    rates_rejected_ = 0U;
    slots_ = {};
    // The FC may have rebooted (new clock); re-sync from scratch, request now.
    time_sync_.reset();
    timesync_sent_ = false;
    // Telemetry is kept: its rx times already show it is stale, and
    // get_telemetry() blanks it until the link is OK again.
}

void FcLink::read_and_parse(std::uint64_t now) noexcept {
    std::size_t total = 0U;
    // Bounded: at most max_rx_bytes_per_poll bytes per tick (STD-004).
    while (total < config_.max_rx_bytes_per_poll) {
        const IoResult r = transport_.read(rx_chunk_.data(), rx_chunk_.size());
        if ((r.status != IoStatus::Ok) || (r.bytes == 0U)) {
            return;  // WouldBlock: drained. Closed/Error: next poll reconnects.
        }
        total += r.bytes;
        stats_.bytes_rx += r.bytes;
        for (std::size_t i = 0U; i < r.bytes; ++i) {
            mavlink_message_t msg{};
            mavlink_status_t status{};
            const std::uint8_t res =
                mavlink_frame_char_buffer(&rx_msg_, &rx_status_, rx_chunk_[i], &msg, &status);
            if (res == MAVLINK_FRAMING_OK) {
                handle_message(msg, now);
            } else if ((res == MAVLINK_FRAMING_BAD_CRC) || (res == MAVLINK_FRAMING_BAD_SIGNATURE)) {
                ++stats_.parse_errors;
            } else {
                // MAVLINK_FRAMING_INCOMPLETE: frame not finished yet.
            }
        }
    }
}

bool FcLink::from_autopilot(const mavlink_message_t& msg) noexcept {
    if (!autopilot_found_ && (msg.msgid == MAVLINK_MSG_ID_HEARTBEAT)) {
        // Lock onto the first ArduPilot flight controller we hear. GCS and
        // companion heartbeats forwarded by ArduPilot have other autopilot /
        // component values and are ignored.
        mavlink_heartbeat_t hb{};
        mavlink_msg_heartbeat_decode(&msg, &hb);
        if ((hb.autopilot == MAV_AUTOPILOT_ARDUPILOTMEGA) &&
            (msg.compid == MAV_COMP_ID_AUTOPILOT1)) {
            autopilot_found_ = true;
            target_.sysid = msg.sysid;
            target_.compid = msg.compid;
        }
    }
    return autopilot_found_ && (msg.sysid == target_.sysid) && (msg.compid == target_.compid);
}

void FcLink::count_msg(std::uint32_t msgid) noexcept {
    for (std::size_t i = 0U; i < stats_.per_msg_used; ++i) {
        if (stats_.per_msg[i].msgid == msgid) {
            ++stats_.per_msg[i].count;
            return;
        }
    }
    // New msgid: add if there is room; otherwise it simply isn't counted.
    if (stats_.per_msg_used < kMaxCountedMsgs) {
        stats_.per_msg[stats_.per_msg_used] = MsgCount{msgid, 1U};
        ++stats_.per_msg_used;
    }
}

void FcLink::handle_message(const mavlink_message_t& msg, std::uint64_t now) noexcept {
    ++stats_.msgs_rx;
    if (!from_autopilot(msg)) {
        return;  // forwarded traffic from other systems: not ours to decode
    }
    ++stats_.msgs_from_autopilot;

    // Lost-frame detection: the autopilot increments seq by 1 per frame on
    // this link; any jump is frames we never received (mod 256).
    if (have_seq_) {
        const auto expected = static_cast<std::uint8_t>(last_seq_ + 1U);
        stats_.seq_gaps += static_cast<std::uint8_t>(msg.seq - expected);
    }
    have_seq_ = true;
    last_seq_ = msg.seq;

    count_msg(msg.msgid);
    static_cast<void>(decode(msg, now, telemetry_));  // false = a type we don't use

    if (msg.msgid == MAVLINK_MSG_ID_COMMAND_ACK) {
        handle_command_ack(msg, now);
    } else if (msg.msgid == MAVLINK_MSG_ID_TIMESYNC) {
        handle_timesync(msg, now);
    } else {
        // nothing link-level to do for other messages
    }
}

void FcLink::handle_timesync(const mavlink_message_t& msg, std::uint64_t now) noexcept {
    mavlink_timesync_t t{};
    mavlink_msg_timesync_decode(&msg, &t);
    if (t.tc1 == 0) {
        // ArduPilot's own request (it sends one every few seconds): answer with
        // our time so it can log the round trip. Never treated as a sample.
        mavlink_message_t reply{};
        encode_timesync(config_.ids, static_cast<std::int64_t>(now) * 1000, t.ts1, reply);
        static_cast<void>(queue(reply));
        return;
    }
    // A reply. TimeSync checks it echoes our outstanding request.
    switch (time_sync_.on_reply(t.tc1, t.ts1, now)) {
        case TimeSync::Result::Accepted:
            ++stats_.timesync_samples;
            break;
        case TimeSync::Result::ClockJump:
            ++stats_.timesync_samples;
            ++stats_.timesync_clock_jumps;
            break;
        case TimeSync::Result::RttTooLarge:
            ++stats_.timesync_rejected;
            break;
        case TimeSync::Result::NotOurs:
        default:
            break;  // reply to another requester or a stale one: ignore
    }
}

void FcLink::handle_command_ack(const mavlink_message_t& msg, std::uint64_t now) noexcept {
    mavlink_command_ack_t ack{};
    mavlink_msg_command_ack_decode(&msg, &ack);
    // Acks addressed to another component (e.g. the GCS) are not ours.
    // target_component 0 means "not set" (older senders) and is accepted.
    if ((ack.target_component != 0U) && (ack.target_component != config_.ids.compid)) {
        return;
    }
    CommandKind kind{};
    if (!kind_for_command(ack.command, kind)) {
        return;
    }
    CommandSlot& s = slot(kind);
    if (s.status.state != CommandState::Pending) {
        return;  // late or duplicate ack: the slot has already been settled
    }
    s.status.mav_result = ack.result;
    if (ack.result == MAV_RESULT_ACCEPTED) {
        s.status.state = CommandState::Accepted;
    } else if (ack.result == MAV_RESULT_IN_PROGRESS) {
        s.last_send_us = now;  // still working: restart the retry clock
    } else {
        s.status.state = CommandState::Rejected;
    }
}

// ---- timers --------------------------------------------------------------------------

void FcLink::service_heartbeat(std::uint64_t now) noexcept {
    if (heartbeat_sent_ && ((now - last_heartbeat_us_) < config_.heartbeat_period_us)) {
        return;
    }
    mavlink_message_t msg{};
    encode_heartbeat(config_.ids, msg);
    // Only advance the timer if it was queued; otherwise retry next tick.
    if (queue(msg)) {
        heartbeat_sent_ = true;
        last_heartbeat_us_ = now;
    }
}

void FcLink::service_rate_requests(std::uint64_t now) noexcept {
    if (!autopilot_found_) {
        return;  // need a target to address
    }
    CommandSlot& s = slot(CommandKind::MessageInterval);
    // One request in flight at a time: COMMAND_ACK names only the command,
    // not which message id it was for, so overlapping requests are ambiguous.
    if (rate_in_flight_) {
        if (s.status.state == CommandState::Pending) {
            return;
        }
        if (s.status.state != CommandState::Accepted) {
            ++rates_rejected_;  // Rejected or TimedOut: stream not configured
        }
        rate_in_flight_ = false;
        ++rate_index_;
    }
    if (rate_index_ >= config_.rate_count) {
        return;  // all requested
    }
    const RateRequest& req = config_.rates[rate_index_];
    s.msgid = req.msgid;
    s.interval_us = interval_from_hz(req.rate_hz);
    static_cast<void>(now);  // start_command uses now_us_ (set in poll)
    if (start_command(CommandKind::MessageInterval)) {
        rate_in_flight_ = true;
    }
}

void FcLink::service_command_retries(std::uint64_t now) noexcept {
    const std::uint8_t max_sends = static_cast<std::uint8_t>(config_.cmd_max_retries + 1U);
    for (std::size_t i = 0U; i < kCommandKinds; ++i) {
        CommandSlot& s = slots_[i];
        if (s.status.state != CommandState::Pending) {
            continue;
        }
        if ((now - s.last_send_us) < config_.cmd_retry_period_us) {
            continue;  // still within this attempt's wait
        }
        if (s.status.attempts >= max_sends) {
            s.status.state = CommandState::TimedOut;
            continue;
        }
        static_cast<void>(send_slot(static_cast<CommandKind>(i), now));
    }
}

void FcLink::service_timesync(std::uint64_t now) noexcept {
    if (!autopilot_found_) {
        return;  // nobody to sync with yet
    }
    if (timesync_sent_ && ((now - last_timesync_us_) < config_.timesync_period_us)) {
        return;
    }
    // ts1 is taken at queue time; flush_tx() runs later in this same poll, so
    // the send-time error is negligible next to the receive-side quantisation.
    mavlink_message_t msg{};
    encode_timesync(config_.ids, 0, time_sync_.make_request(now), msg);
    if (queue(msg)) {
        timesync_sent_ = true;
        last_timesync_us_ = now;
    }
}

// ---- tracked commands ---------------------------------------------------------------------

bool FcLink::start_command(CommandKind kind) noexcept {
    if (!autopilot_found_) {
        return false;
    }
    CommandSlot& s = slot(kind);
    s.status = CommandStatus{};  // replaces any pending command of this kind
    return send_slot(kind, now_us_);
}

bool FcLink::send_slot(CommandKind kind, std::uint64_t now) noexcept {
    CommandSlot& s = slot(kind);
    // confirmation = number of previous sends (0 first time), per MAVLink.
    const std::uint8_t confirmation = s.status.attempts;
    mavlink_message_t msg{};
    switch (kind) {
        case CommandKind::SetMode:
            encode_set_mode(config_.ids, target_, s.mode, confirmation, msg);
            break;
        case CommandKind::Arm:
            encode_arm(config_.ids, target_, s.arm, confirmation, msg);
            break;
        case CommandKind::Takeoff:
            encode_takeoff(config_.ids, target_, s.altitude_m, confirmation, msg);
            break;
        case CommandKind::Land:
            encode_land(config_.ids, target_, confirmation, msg);
            break;
        case CommandKind::MessageInterval:
            encode_set_message_interval(config_.ids, target_, s.msgid, s.interval_us,
                                        confirmation, msg);
            break;
        default:
            return false;
    }
    // Pending even if queueing failed: the retry timer will try again.
    s.status.state = CommandState::Pending;
    s.last_send_us = now;
    // The attempt is counted whether or not it reached the wire. Counting only
    // successful queues would let a persistently full TX ring retry forever,
    // so the slot could never reach TimedOut and command_status() would report
    // Pending indefinitely for a command that is never going to be sent.
    ++s.status.attempts;
    return queue(msg);
}

bool FcLink::start_mode(CopterMode mode) noexcept {
    slot(CommandKind::SetMode).mode = mode;
    return start_command(CommandKind::SetMode);
}

bool FcLink::arm() noexcept {
    slot(CommandKind::Arm).arm = true;
    return start_command(CommandKind::Arm);
}

bool FcLink::disarm() noexcept {
    // Same MAV_CMD as arm, so it shares (and replaces) the Arm slot.
    slot(CommandKind::Arm).arm = false;
    return start_command(CommandKind::Arm);
}

bool FcLink::set_mode(const char* mode_name) noexcept {
    CopterMode mode{};
    if (!copter_mode_from_name(mode_name, mode)) {
        return false;  // unknown name: nothing sent
    }
    return start_mode(mode);
}

bool FcLink::set_mode_guided() noexcept { return start_mode(CopterMode::Guided); }

bool FcLink::rtl() noexcept { return start_mode(CopterMode::Rtl); }

bool FcLink::takeoff(double altitude) noexcept {
    slot(CommandKind::Takeoff).altitude_m = altitude;
    return start_command(CommandKind::Takeoff);
}

bool FcLink::land() noexcept { return start_command(CommandKind::Land); }

// ---- setpoints ---------------------------------------------------------------------------

std::uint32_t FcLink::boot_ms() const noexcept {
    // time_boot_ms wraps after ~49 days; it is informational only.
    return static_cast<std::uint32_t>((now_us_ / 1000U) & 0xFFFFFFFFU);
}

bool FcLink::queue_setpoint(const mavlink_message_t& msg) noexcept {
    // A setpoint without a known autopilot would be addressed to nobody.
    if (!autopilot_found_) {
        return false;
    }
    return queue(msg);
}

bool FcLink::goto_global(double lon, double lat, double alt, double yaw_deg) noexcept {
    // Note MavrosAdapter's argument order: lon first, then lat.
    PositionGlobal g{};
    g.lat = lat;
    g.lon = lon;
    g.alt = alt;
    g.yaw_deg = yaw_deg;
    mavlink_message_t msg{};
    encode_position_global(config_.ids, target_, g, boot_ms(), msg);
    return queue_setpoint(msg);
}

bool FcLink::goto_local(double east, double north, double up, double yaw_deg) noexcept {
    PositionEnu p{};
    p.east = east;
    p.north = north;
    p.up = up;
    p.yaw_deg = yaw_deg;
    mavlink_message_t msg{};
    encode_position(config_.ids, target_, p, boot_ms(), msg);
    return queue_setpoint(msg);
}

bool FcLink::goto_body(double right, double forward, double up, double yaw_deg) noexcept {
    OffsetRfu o{};
    o.right = right;
    o.forward = forward;
    o.up = up;
    o.yaw_deg = yaw_deg;
    mavlink_message_t msg{};
    encode_body_offset(config_.ids, target_, o, boot_ms(), msg);
    return queue_setpoint(msg);
}

bool FcLink::publish_velocity(double east, double north, double up, double yaw_rate) noexcept {
    VelocityEnu v{};
    v.east = east;
    v.north = north;
    v.up = up;
    v.yaw_rate = yaw_rate;
    mavlink_message_t msg{};
    encode_velocity(config_.ids, target_, v, boot_ms(), msg);
    return queue_setpoint(msg);
}

bool FcLink::set_velocity(double east, double north, double up, double yaw_rate) noexcept {
    // MavrosAdapter's set_velocity = publish_velocity + a log line.
    return publish_velocity(east, north, up, yaw_rate);
}

bool FcLink::stop_velocity() noexcept {
    // One zero setpoint, never a stream: GUID_TIMEOUT stays effective and
    // GUIDED is not held against commands from elsewhere (as MavrosAdapter).
    return publish_velocity(0.0, 0.0, 0.0, 0.0);
}

bool FcLink::publish_accel(double east, double north, double up) noexcept {
    AccelEnu a{};
    a.east = east;
    a.north = north;
    a.up = up;
    mavlink_message_t msg{};
    encode_acceleration(config_.ids, target_, a, boot_ms(), msg);
    return queue_setpoint(msg);
}

bool FcLink::set_acceleration(double east, double north, double up) noexcept {
    return publish_accel(east, north, up);
}

bool FcLink::stop_acceleration() noexcept { return publish_accel(0.0, 0.0, 0.0); }

// ---- transmit -------------------------------------------------------------------------------

bool FcLink::queue(const mavlink_message_t& msg) noexcept {
    std::array<std::uint8_t, MAVLINK_MAX_PACKET_LEN> frame{};
    const std::uint16_t len = mavlink_msg_to_send_buffer(frame.data(), &msg);
    if (!tx_.push(frame.data(), len)) {
        ++stats_.tx_dropped;  // ring full: the caller sees false
        return false;
    }
    return true;
}

void FcLink::flush_tx() noexcept {
    // At most two writes: the ring's data may wrap once (STD-004).
    for (int pass = 0; pass < 2; ++pass) {
        const std::uint8_t* data = nullptr;
        const std::size_t n = tx_.contiguous(data);
        if (n == 0U) {
            return;
        }
        const IoResult r = transport_.write(data, n);
        if (r.status != IoStatus::Ok) {
            return;  // WouldBlock: retry next tick. Closed/Error: reconnect path.
        }
        tx_.consume(r.bytes);
        stats_.bytes_tx += r.bytes;
        if (r.bytes < n) {
            return;  // kernel buffer full: the rest waits for the next tick
        }
    }
}

}  // namespace udl_rta::mavlink
