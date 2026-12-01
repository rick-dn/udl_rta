// TimeSync: estimates the offset between the flight controller's clock and
// ours from MAVLink TIMESYNC request/reply pairs (NTP-style).
//
// Code flow:
//   FcLink, every timesync_period:  ts1 = make_request(now_us) -> send TIMESYNC{tc1=0, ts1}
//   FcLink, on a TIMESYNC reply:    on_reply(tc1, ts1, now_us)
//     1. ts1 must echo our outstanding request (else: someone else's / stale)
//     2. t0 = ts1 (our send time), t3 = now (our receive time), tfc = tc1 (FC time)
//        rtt    = t3 - t0
//        offset = tfc - (t0 + rtt/2)      = FC clock - our clock, symmetric delay assumed
//     3. rtt > max_rtt -> rejected (too uncertain)
//     4. offset jumps by more than max_rtt from the estimate -> FC clock jumped
//        (reboot): window cleared, start over
//     5. sample stored in a ring of kWindow; the estimate is the sample with
//        the smallest rtt (least queueing and poll-quantisation error)
//   anyone:  fc_to_local_us(fc_time_us) = fc_time_us - offset
//
// Why min-rtt: we timestamp the reply at poll() time, up to one tick after it
// arrived. That extra delay inflates rtt and biases offset by half of it, so
// the sample with the smallest rtt is the most accurate one. Every sample's
// offset error is bounded by rtt/2.
//
// The FC's TIMESYNC time is AP_HAL::micros64() (time since boot), the same
// clock as time_boot_ms in its telemetry, so fc_to_local_us(time_boot_ms*1000)
// gives the local time a sample was taken.
//
// Pure: no I/O, no clock, fixed storage. All times in microseconds except the
// TIMESYNC fields themselves (nanoseconds, as on the wire).
//
// Requirements: INP-001 (freshness from source time), LNK-004, STD-003, STD-004.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace udl_rta::mavlink {

class TimeSync {
public:
    static constexpr std::size_t kWindow = 8U;  // samples kept (~8 s at 1 Hz)

    explicit TimeSync(std::uint64_t max_rtt_us) noexcept : max_rtt_us_(max_rtt_us) {}

    // Records a new outstanding request sent at now_us. Returns ts1 (ns) to
    // put on the wire. Replaces any earlier unanswered request.
    [[nodiscard]] std::int64_t make_request(std::uint64_t now_us) noexcept;

    enum class Result : std::uint8_t {
        Accepted,    // sample stored
        NotOurs,     // ts1 does not echo our outstanding request
        RttTooLarge, // answered, but too slow to be useful
        ClockJump,   // FC clock jumped: window restarted with this sample
    };

    // A TIMESYNC reply (tc1 != 0) received at now_us.
    Result on_reply(std::int64_t tc1_ns, std::int64_t ts1_ns, std::uint64_t now_us) noexcept;

    // Forget everything (new connection: the FC may have rebooted).
    void reset() noexcept;

    [[nodiscard]] bool synced() const noexcept { return count_ > 0U; }
    // FC clock minus our clock (us). 0 when not synced.
    [[nodiscard]] std::int64_t offset_us() const noexcept;
    // rtt (us) of the sample the estimate uses. 0 when not synced.
    [[nodiscard]] std::uint64_t rtt_us() const noexcept;
    // FC time (us since FC boot) -> our clock (us). False when not synced or
    // the result would be negative.
    [[nodiscard]] bool fc_to_local_us(std::uint64_t fc_us, std::uint64_t& local_us) const noexcept;

private:
    struct Sample {
        std::int64_t offset_us{0};
        std::uint64_t rtt_us{0U};
    };

    [[nodiscard]] std::size_t best_index() const noexcept;

    std::uint64_t max_rtt_us_;
    std::array<Sample, kWindow> samples_{};
    std::size_t count_{0U};  // valid samples, <= kWindow
    std::size_t next_{0U};   // ring write position

    bool outstanding_{false};
    std::uint64_t request_us_{0U};  // send time of the outstanding request
};

}  // namespace udl_rta::mavlink
