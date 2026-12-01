// Fixed-size byte ring buffer for outgoing MAVLink frames.
//
// Code flow:
//   FcLink::queue()     -> push(frame)          whole frame or nothing
//   FcLink::flush_tx()  -> contiguous(ptr)      longest run starting at head
//                       -> transport.write(ptr, n) -> consume(bytes written)
//   A partial write leaves the rest in the ring for the next tick.
//
// All-or-nothing push guarantees the wire never carries half a frame from us,
// even when the ring is nearly full. No heap: storage is a std::array (STD-003).
//
// Requirements: LNK-001, STD-003, STD-004, STD-007.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace udl_rta::mavlink {

template <std::size_t N>
class TxBuffer {
    static_assert(N > 0U, "TxBuffer capacity must be non-zero");

public:
    // Appends len bytes, or nothing if they don't all fit. Returns success.
    [[nodiscard]] bool push(const std::uint8_t* data, std::size_t len) noexcept {
        if ((data == nullptr) || (len > free())) {
            return false;
        }
        // Byte-by-byte copy with wrap; bounded by len <= N (STD-004).
        for (std::size_t i = 0U; i < len; ++i) {
            buf_[(head_ + size_ + i) % N] = data[i];
        }
        size_ += len;
        return true;
    }

    // Points out at the oldest byte and returns how many bytes follow it
    // without wrapping. 0 when empty. Two calls drain a wrapped buffer.
    [[nodiscard]] std::size_t contiguous(const std::uint8_t*& out) const noexcept {
        out = &buf_[head_];
        const std::size_t to_end = N - head_;
        return (size_ < to_end) ? size_ : to_end;
    }

    // Drops n bytes from the front (after the transport accepted them).
    void consume(std::size_t n) noexcept {
        const std::size_t k = (n > size_) ? size_ : n;  // never past what we hold
        head_ = (head_ + k) % N;
        size_ -= k;
    }

    [[nodiscard]] std::size_t size() const noexcept { return size_; }
    [[nodiscard]] std::size_t free() const noexcept { return N - size_; }
    [[nodiscard]] static constexpr std::size_t capacity() noexcept { return N; }

    void clear() noexcept {
        head_ = 0U;
        size_ = 0U;
    }

private:
    std::array<std::uint8_t, N> buf_{};
    std::size_t head_{0U};  // index of the oldest byte
    std::size_t size_{0U};  // bytes held
};

}  // namespace udl_rta::mavlink
