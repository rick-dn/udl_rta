// Unit tests for TimeSync (TIMESYNC offset estimation).
//
// Code flow (each test):
//   1. pick a true FC-minus-local offset and per-direction delays
//   2. make_request(t0) -> simulate the FC stamping tc1 = (t0 + up) + offset
//      -> on_reply(tc1, ts1, t0 + up + down)
//   3. check the result code, offset/rtt estimate and fc_to_local_us()
//
// The helper `exchange` plays both ends so every number is derived from the
// scenario, not hard-coded.
//
// Verifies: INP-001 (source-time freshness), LNK-004.
#include <cstdint>

#include <gtest/gtest.h>

#include "udl_rta/mavlink/time_sync.hpp"

namespace um = udl_rta::mavlink;

namespace {

constexpr std::uint64_t kMaxRtt = 100000U;  // 100 ms, the FcLink default

// One request/reply. offset = FC clock - local clock (us).
// up/down = one-way delays (us). Returns the TimeSync result.
um::TimeSync::Result exchange(um::TimeSync& ts, std::uint64_t t0, std::int64_t offset,
                              std::uint64_t up, std::uint64_t down) {
    const std::int64_t ts1 = ts.make_request(t0);
    const std::int64_t fc_rx_us = static_cast<std::int64_t>(t0 + up) + offset;  // FC stamps on receipt
    return ts.on_reply(fc_rx_us * 1000, ts1, t0 + up + down);
}

}  // namespace

TEST(TimeSync, NotSyncedInitially) {
    um::TimeSync ts(kMaxRtt);
    EXPECT_FALSE(ts.synced());
    EXPECT_EQ(ts.offset_us(), 0);
    EXPECT_EQ(ts.rtt_us(), 0U);
    std::uint64_t local = 7U;
    EXPECT_FALSE(ts.fc_to_local_us(1000U, local));
    EXPECT_EQ(local, 7U);  // untouched on failure
}

TEST(TimeSync, SymmetricDelayGivesExactOffset) {
    // FC booted 5 s after our clock's epoch -> FC clock is 5 s behind: offset -5 s.
    um::TimeSync ts(kMaxRtt);
    EXPECT_EQ(exchange(ts, 10000000U, -5000000, 2000U, 2000U), um::TimeSync::Result::Accepted);
    EXPECT_TRUE(ts.synced());
    EXPECT_EQ(ts.offset_us(), -5000000);
    EXPECT_EQ(ts.rtt_us(), 4000U);
}

TEST(TimeSync, AsymmetricDelayErrorIsHalfTheDifference) {
    // up 1 ms, down 9 ms (poll quantisation): error = (up - down)/2 = -4 ms.
    um::TimeSync ts(kMaxRtt);
    ASSERT_EQ(exchange(ts, 10000000U, 3000000, 1000U, 9000U), um::TimeSync::Result::Accepted);
    EXPECT_EQ(ts.offset_us(), 3000000 - 4000);
    EXPECT_EQ(ts.rtt_us(), 10000U);
}

TEST(TimeSync, PicksSmallestRttSample) {
    // Three samples; the 2 ms-rtt one (symmetric) must win over noisier ones.
    um::TimeSync ts(kMaxRtt);
    const std::int64_t off = 42000;
    ASSERT_EQ(exchange(ts, 1000000U, off, 1000U, 19000U), um::TimeSync::Result::Accepted);
    ASSERT_EQ(exchange(ts, 2000000U, off, 1000U, 1000U), um::TimeSync::Result::Accepted);
    ASSERT_EQ(exchange(ts, 3000000U, off, 1000U, 9000U), um::TimeSync::Result::Accepted);
    EXPECT_EQ(ts.offset_us(), off);
    EXPECT_EQ(ts.rtt_us(), 2000U);
}

TEST(TimeSync, BestSampleAgesOutOfWindow) {
    // A great sample followed by kWindow worse ones: it must be forgotten.
    um::TimeSync ts(kMaxRtt);
    ASSERT_EQ(exchange(ts, 1000000U, 0, 500U, 500U), um::TimeSync::Result::Accepted);
    for (std::size_t i = 0U; i < um::TimeSync::kWindow; ++i) {
        ASSERT_EQ(exchange(ts, 2000000U + (i * 1000000U), 0, 3000U, 3000U),
                  um::TimeSync::Result::Accepted);
    }
    EXPECT_EQ(ts.rtt_us(), 6000U);
}

TEST(TimeSync, RejectsReplyNotEchoingOurRequest) {
    um::TimeSync ts(kMaxRtt);
    const std::int64_t ts1 = ts.make_request(1000000U);
    // Wrong echo (e.g. a reply to MAVProxy's request).
    EXPECT_EQ(ts.on_reply(5000000000LL, ts1 + 1, 1002000U), um::TimeSync::Result::NotOurs);
    EXPECT_FALSE(ts.synced());
    // The right one is still accepted afterwards.
    EXPECT_EQ(ts.on_reply(5000000000LL, ts1, 1002000U), um::TimeSync::Result::Accepted);
}

TEST(TimeSync, RejectsDuplicateAndUnsolicitedReplies) {
    um::TimeSync ts(kMaxRtt);
    // Nothing outstanding yet.
    EXPECT_EQ(ts.on_reply(5000000000LL, 0, 1000U), um::TimeSync::Result::NotOurs);
    const std::int64_t ts1 = ts.make_request(1000000U);
    EXPECT_EQ(ts.on_reply(5000000000LL, ts1, 1002000U), um::TimeSync::Result::Accepted);
    // Same reply again: one request gives one sample.
    EXPECT_EQ(ts.on_reply(5000000000LL, ts1, 1003000U), um::TimeSync::Result::NotOurs);
}

TEST(TimeSync, RejectsRequestFormAndNonPositiveTc1) {
    // tc1 = 0 is a request, never a sample (FcLink filters it too).
    um::TimeSync ts(kMaxRtt);
    const std::int64_t ts1 = ts.make_request(1000000U);
    EXPECT_EQ(ts.on_reply(0, ts1, 1002000U), um::TimeSync::Result::NotOurs);
    EXPECT_FALSE(ts.synced());
}

TEST(TimeSync, NewRequestReplacesUnansweredOne) {
    um::TimeSync ts(kMaxRtt);
    const std::int64_t old_ts1 = ts.make_request(1000000U);
    const std::int64_t new_ts1 = ts.make_request(2000000U);
    EXPECT_EQ(ts.on_reply(5000000000LL, old_ts1, 2001000U), um::TimeSync::Result::NotOurs);
    EXPECT_EQ(ts.on_reply(5000000000LL, new_ts1, 2002000U), um::TimeSync::Result::Accepted);
}

TEST(TimeSync, RejectsSlowReply) {
    um::TimeSync ts(kMaxRtt);
    EXPECT_EQ(exchange(ts, 1000000U, 0, 60000U, 60000U), um::TimeSync::Result::RttTooLarge);
    EXPECT_FALSE(ts.synced());
    // Exactly at the limit is accepted.
    EXPECT_EQ(exchange(ts, 2000000U, 0, 50000U, 50000U), um::TimeSync::Result::Accepted);
}

TEST(TimeSync, ClockJumpRestartsEstimate) {
    // FC reboots: its clock restarts near 0, offset jumps by ~minutes.
    um::TimeSync ts(kMaxRtt);
    ASSERT_EQ(exchange(ts, 100000000U, -20000000, 1000U, 1000U), um::TimeSync::Result::Accepted);
    ASSERT_EQ(exchange(ts, 101000000U, -20000000, 500U, 500U), um::TimeSync::Result::Accepted);
    EXPECT_EQ(exchange(ts, 102000000U, -101000000, 3000U, 3000U), um::TimeSync::Result::ClockJump);
    // Old (better-rtt) samples are gone: the estimate is the new clock's.
    EXPECT_EQ(ts.offset_us(), -101000000);
    EXPECT_EQ(ts.rtt_us(), 6000U);
}

TEST(TimeSync, NormalJitterIsNotAClockJump) {
    // Offsets differing by less than max_rtt (here 40 ms) stay in one window.
    um::TimeSync ts(kMaxRtt);
    ASSERT_EQ(exchange(ts, 1000000U, 0, 1000U, 1000U), um::TimeSync::Result::Accepted);
    EXPECT_EQ(exchange(ts, 2000000U, 0, 1000U, 81000U), um::TimeSync::Result::Accepted);
}

TEST(TimeSync, FcToLocalMapsTelemetryTime) {
    // FC time 0 = local 5 s. A LOCAL_POSITION_NED stamped 1234 ms FC time
    // was sampled at local 6.234 s.
    um::TimeSync ts(kMaxRtt);
    ASSERT_EQ(exchange(ts, 10000000U, -5000000, 2000U, 2000U), um::TimeSync::Result::Accepted);
    std::uint64_t local = 0U;
    ASSERT_TRUE(ts.fc_to_local_us(1234U * 1000U, local));
    EXPECT_EQ(local, 6234000U);
}

TEST(TimeSync, FcToLocalRefusesNegativeResult) {
    // FC clock ahead of ours (offset +5 s): FC time 1 s maps to local -4 s.
    um::TimeSync ts(kMaxRtt);
    ASSERT_EQ(exchange(ts, 1000000U, 5000000, 1000U, 1000U), um::TimeSync::Result::Accepted);
    std::uint64_t local = 99U;
    EXPECT_FALSE(ts.fc_to_local_us(1000000U, local));
    EXPECT_EQ(local, 99U);
}

TEST(TimeSync, ResetForgetsEverything) {
    um::TimeSync ts(kMaxRtt);
    const std::int64_t ts1 = ts.make_request(1000000U);
    ASSERT_EQ(exchange(ts, 500000U, 0, 1000U, 1000U), um::TimeSync::Result::Accepted);
    ts.reset();
    EXPECT_FALSE(ts.synced());
    // Nothing outstanding after reset either.
    EXPECT_EQ(ts.on_reply(5000000000LL, ts1, 1002000U), um::TimeSync::Result::NotOurs);
}
