// Unit tests for TxBuffer (outgoing byte ring).
//
// Code flow (each test):
//   1. push frames of known bytes into a small ring
//   2. drain with contiguous() + consume(), as flush_tx() does
//   3. check order, sizes, wrap-around and the all-or-nothing rule
//
// Verifies: LNK-001 (frames reach the wire intact), STD-003, STD-007.
#include <array>
#include <cstdint>
#include <vector>

#include <gtest/gtest.h>

#include "udl_rta/mavlink/tx_buffer.hpp"

using udl_rta::mavlink::TxBuffer;

namespace {

// Drains the whole ring the way flush_tx() does (up to two contiguous runs).
template <std::size_t N>
std::vector<std::uint8_t> drain(TxBuffer<N>& tx) {
    std::vector<std::uint8_t> out;
    for (int pass = 0; pass < 2; ++pass) {
        const std::uint8_t* p = nullptr;
        const std::size_t n = tx.contiguous(p);
        for (std::size_t i = 0; i < n; ++i) {
            out.push_back(p[i]);
        }
        tx.consume(n);
    }
    return out;
}

}  // namespace

TEST(TxBuffer, StartsEmpty) {
    TxBuffer<8> tx;
    const std::uint8_t* p = nullptr;
    EXPECT_EQ(tx.size(), 0U);
    EXPECT_EQ(tx.free(), 8U);
    EXPECT_EQ(tx.contiguous(p), 0U);
}

TEST(TxBuffer, PushThenDrainPreservesOrder) {
    TxBuffer<8> tx;
    const std::array<std::uint8_t, 3> a{1, 2, 3};
    const std::array<std::uint8_t, 2> b{4, 5};
    ASSERT_TRUE(tx.push(a.data(), a.size()));
    ASSERT_TRUE(tx.push(b.data(), b.size()));
    EXPECT_EQ(tx.size(), 5U);
    EXPECT_EQ(drain(tx), (std::vector<std::uint8_t>{1, 2, 3, 4, 5}));
    EXPECT_EQ(tx.size(), 0U);
}

TEST(TxBuffer, PushThatDoesNotFitIsRejectedWhole) {
    TxBuffer<4> tx;
    const std::array<std::uint8_t, 3> a{1, 2, 3};
    ASSERT_TRUE(tx.push(a.data(), a.size()));
    // Only 1 byte free: a 2-byte frame must not be half-written.
    const std::array<std::uint8_t, 2> b{9, 9};
    EXPECT_FALSE(tx.push(b.data(), b.size()));
    EXPECT_EQ(tx.size(), 3U);
    EXPECT_EQ(drain(tx), (std::vector<std::uint8_t>{1, 2, 3}));
}

TEST(TxBuffer, WrapAroundNeedsTwoContiguousRuns) {
    TxBuffer<5> tx;
    const std::array<std::uint8_t, 4> a{1, 2, 3, 4};
    ASSERT_TRUE(tx.push(a.data(), a.size()));
    tx.consume(3);  // head now at index 3, holds {4}
    const std::array<std::uint8_t, 3> b{5, 6, 7};
    ASSERT_TRUE(tx.push(b.data(), b.size()));  // wraps: indices 4, 0, 1

    const std::uint8_t* p = nullptr;
    EXPECT_EQ(tx.contiguous(p), 2U);  // {4, 5} up to the end of storage
    EXPECT_EQ(drain(tx), (std::vector<std::uint8_t>{4, 5, 6, 7}));
}

TEST(TxBuffer, PartialConsumeKeepsRemainder) {
    TxBuffer<8> tx;
    const std::array<std::uint8_t, 4> a{1, 2, 3, 4};
    ASSERT_TRUE(tx.push(a.data(), a.size()));
    tx.consume(1);  // as after a partial write of 1 byte
    EXPECT_EQ(drain(tx), (std::vector<std::uint8_t>{2, 3, 4}));
}

TEST(TxBuffer, ConsumeMoreThanHeldIsClamped) {
    TxBuffer<8> tx;
    const std::array<std::uint8_t, 2> a{1, 2};
    ASSERT_TRUE(tx.push(a.data(), a.size()));
    tx.consume(100);
    EXPECT_EQ(tx.size(), 0U);
    EXPECT_EQ(tx.free(), 8U);
}

TEST(TxBuffer, NullPushIsRejectedAndClearEmpties) {
    TxBuffer<8> tx;
    EXPECT_FALSE(tx.push(nullptr, 1U));
    const std::array<std::uint8_t, 2> a{1, 2};
    ASSERT_TRUE(tx.push(a.data(), a.size()));
    tx.clear();
    EXPECT_EQ(tx.size(), 0U);
}
