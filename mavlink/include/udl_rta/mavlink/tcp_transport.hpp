// TCP client transport, used for ArduPilot SITL (SERIAL1 = tcp 5762).
//
// Code flow:
//   construct with a TcpEndpoint (address, port, connect timeout)
//     -> open():  socket -> TCP_NODELAY -> non-blocking connect bounded by poll
//     -> read() / write() each tick: one recv()/send(), mapped to IoStatus
//     -> on peer loss: the socket is closed internally and Closed is returned
//     -> close() or destructor releases the socket
//
// IPv4 literal address only - no DNS, no strings (STD-003).
//
// Requirements: SYS-001, LNK-004, STD-003, STD-007.
#pragma once

#include <array>
#include <cstdint>

#include "udl_rta/mavlink/transport.hpp"

namespace udl_rta::mavlink {

// Where to connect. Defaults match SITL's SERIAL1 on the same machine.
struct TcpEndpoint {
    std::array<std::uint8_t, 4> ipv4{127U, 0U, 0U, 1U};  // a.b.c.d, a first
    std::uint16_t port{5762U};                           // SITL SERIAL1
    std::int32_t connect_timeout_ms{1000};               // upper bound on open()
};

class TcpTransport final : public Transport {
public:
    explicit TcpTransport(const TcpEndpoint& endpoint) noexcept;
    ~TcpTransport() override;

    TcpTransport(const TcpTransport&) = delete;
    TcpTransport& operator=(const TcpTransport&) = delete;
    TcpTransport(TcpTransport&&) = delete;
    TcpTransport& operator=(TcpTransport&&) = delete;

    [[nodiscard]] IoResult open() override;
    void close() override;
    [[nodiscard]] bool is_open() const override;
    [[nodiscard]] IoResult read(std::uint8_t* buffer, std::size_t max) override;
    [[nodiscard]] IoResult write(const std::uint8_t* buffer, std::size_t len) override;

private:
    [[nodiscard]] IoResult fail(int err);  // closes, returns Error with err
    void close_fd() noexcept;              // non-virtual; safe from the destructor

    TcpEndpoint endpoint_;
    int fd_{-1};  // socket handle; -1 means "not open"
};

}  // namespace udl_rta::mavlink
