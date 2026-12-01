// TimeSync implementation. See time_sync.hpp for the math and code flow.
//
// Code flow (on_reply):
//   match ts1 -> rtt, offset -> rtt bound -> jump check -> store in ring
//
// Requirements: INP-001, LNK-004, STD-003, STD-004.
#include "udl_rta/mavlink/time_sync.hpp"

namespace udl_rta::mavlink {

std::int64_t TimeSync::make_request(std::uint64_t now_us) noexcept {
    outstanding_ = true;
    request_us_ = now_us;
    // On the wire in ns. int64 ns covers ~292 years of uptime.
    return static_cast<std::int64_t>(now_us) * 1000;
}

TimeSync::Result TimeSync::on_reply(std::int64_t tc1_ns, std::int64_t ts1_ns,
                                    std::uint64_t now_us) noexcept {
    // 1. Only the echo of our outstanding request counts (one in flight).
    if (!outstanding_ || (ts1_ns != (static_cast<std::int64_t>(request_us_) * 1000)) ||
        (now_us < request_us_) || (tc1_ns <= 0)) {
        return Result::NotOurs;
    }
    outstanding_ = false;  // each request yields at most one sample

    // 2. NTP-style estimate, all in us.
    const std::uint64_t rtt = now_us - request_us_;
    const std::int64_t t0 = static_cast<std::int64_t>(request_us_);
    const std::int64_t tfc = tc1_ns / 1000;
    const std::int64_t offset = tfc - t0 - static_cast<std::int64_t>(rtt / 2U);

    // 3. Slow replies carry a large error bound (rtt/2): drop them.
    if (rtt > max_rtt_us_) {
        return Result::RttTooLarge;
    }

    // 4. Two honest samples differ by at most (rtt_a + rtt_b)/2 <= max_rtt.
    //    More than that means the FC clock itself jumped (e.g. reboot).
    Result result = Result::Accepted;
    if (count_ > 0U) {
        const std::int64_t diff = offset - offset_us();
        const std::uint64_t mag =
            (diff >= 0) ? static_cast<std::uint64_t>(diff) : static_cast<std::uint64_t>(-diff);
        if (mag > max_rtt_us_) {
            reset();
            result = Result::ClockJump;
        }
    }

    // 5. Ring of the last kWindow samples.
    samples_[next_] = Sample{offset, rtt};
    next_ = (next_ + 1U) % kWindow;
    if (count_ < kWindow) {
        ++count_;
    }
    return result;
}

void TimeSync::reset() noexcept {
    samples_ = {};
    count_ = 0U;
    next_ = 0U;
    outstanding_ = false;
    request_us_ = 0U;
}

std::size_t TimeSync::best_index() const noexcept {
    // Smallest rtt among the valid samples (the ring fills from index 0, and
    // once full every slot is valid, so indices [0, count_) are always valid).
    std::size_t best = 0U;
    for (std::size_t i = 1U; i < count_; ++i) {
        if (samples_[i].rtt_us < samples_[best].rtt_us) {
            best = i;
        }
    }
    return best;
}

std::int64_t TimeSync::offset_us() const noexcept {
    return synced() ? samples_[best_index()].offset_us : 0;
}

std::uint64_t TimeSync::rtt_us() const noexcept {
    return synced() ? samples_[best_index()].rtt_us : 0U;
}

bool TimeSync::fc_to_local_us(std::uint64_t fc_us, std::uint64_t& local_us) const noexcept {
    if (!synced()) {
        return false;
    }
    // local = fc - offset; done in int64 (both well below 2^62 in practice).
    const std::int64_t local = static_cast<std::int64_t>(fc_us) - offset_us();
    if (local < 0) {
        return false;  // before our clock's epoch: not representable
    }
    local_us = static_cast<std::uint64_t>(local);
    return true;
}

}  // namespace udl_rta::mavlink
