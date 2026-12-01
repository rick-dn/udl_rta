// Unit tests for TcpTransport against an in-process loopback server.
// No SITL needed.
//
// Code flow (each test):
//   1. LoopbackServer binds 127.0.0.1 on a free (ephemeral) port and listens
//   2. TcpTransport connects to it with open()
//   3. the server accepts, then sends / receives / closes as the test requires
//   4. the test checks the IoResult the transport returned
//   Servers and transports are stack objects, so every socket is closed when
//   the test ends.
//
// Verifies: SYS-001 (link works both ways), LNK-004 (peer loss reported as
// Closed), STD-007 (every failure returned as a status, no crash/throw).
#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <array>
#include <chrono>
#include <cstdint>
#include <thread>

#include <gtest/gtest.h>

#include "udl_rta/mavlink/tcp_transport.hpp"

using udl_rta::mavlink::IoResult;
using udl_rta::mavlink::IoStatus;
using udl_rta::mavlink::TcpEndpoint;
using udl_rta::mavlink::TcpTransport;

namespace {

// Minimal blocking TCP server on 127.0.0.1, ephemeral port.
class LoopbackServer {
public:
    LoopbackServer() {
        listen_fd_ = ::socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0);
        EXPECT_GE(listen_fd_, 0);
        // REUSEADDR so back-to-back tests don't trip over TIME_WAIT sockets.
        const int one = 1;
        ::setsockopt(listen_fd_, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
        // Port 0 = let the kernel pick a free port; avoids clashing with SITL.
        sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        addr.sin_port = 0;
        EXPECT_EQ(::bind(listen_fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)), 0);
        EXPECT_EQ(::listen(listen_fd_, 1), 0);
        // Ask the kernel which port it chose, so the client knows where to go.
        socklen_t len = sizeof(addr);
        EXPECT_EQ(::getsockname(listen_fd_, reinterpret_cast<sockaddr*>(&addr), &len), 0);
        port_ = ntohs(addr.sin_port);
    }
    ~LoopbackServer() {
        close_client();
        if (listen_fd_ >= 0) {
            ::close(listen_fd_);
        }
    }
    LoopbackServer(const LoopbackServer&) = delete;
    LoopbackServer& operator=(const LoopbackServer&) = delete;

    std::uint16_t port() const { return port_; }

    // Waits (bounded) for the transport's connection, so a broken open()
    // fails the test instead of hanging it.
    bool accept_client(int timeout_ms = 1000) {
        pollfd pfd{listen_fd_, POLLIN, 0};
        if (::poll(&pfd, 1, timeout_ms) != 1) {
            return false;
        }
        client_fd_ = ::accept(listen_fd_, nullptr, nullptr);
        return client_fd_ >= 0;
    }
    void close_client() {
        if (client_fd_ >= 0) {
            ::close(client_fd_);
            client_fd_ = -1;
        }
    }
    ssize_t send_bytes(const std::uint8_t* data, std::size_t len) {
        return ::send(client_fd_, data, len, MSG_NOSIGNAL);
    }
    ssize_t recv_bytes(std::uint8_t* data, std::size_t len, int timeout_ms = 1000) {
        pollfd pfd{client_fd_, POLLIN, 0};
        if (::poll(&pfd, 1, timeout_ms) != 1) {
            return -1;
        }
        return ::recv(client_fd_, data, len, 0);
    }

private:
    int listen_fd_{-1};
    int client_fd_{-1};
    std::uint16_t port_{0};
};

TcpEndpoint loopback(std::uint16_t port) {
    TcpEndpoint ep{};
    ep.ipv4 = {127U, 0U, 0U, 1U};
    ep.port = port;
    ep.connect_timeout_ms = 500;
    return ep;
}

// Polls the transport until data arrives or the deadline passes.
IoResult read_until_data(TcpTransport& t, std::uint8_t* buf, std::size_t max, int timeout_ms = 1000) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    IoResult r{};
    while (std::chrono::steady_clock::now() < deadline) {
        r = t.read(buf, max);
        if (r.status != IoStatus::WouldBlock) {
            return r;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return r;
}

// An ephemeral port with nothing listening on it.
std::uint16_t closed_port() {
    LoopbackServer s;
    return s.port();  // server (and its listening socket) destroyed on return
}

}  // namespace

TEST(TcpTransport, ConnectsToListeningServer) {
    LoopbackServer server;
    TcpTransport t(loopback(server.port()));
    const IoResult r = t.open();
    EXPECT_EQ(r.status, IoStatus::Ok);
    EXPECT_TRUE(t.is_open());
    EXPECT_TRUE(server.accept_client());
}

TEST(TcpTransport, ConnectToClosedPortFailsCleanly) {
    TcpTransport t(loopback(closed_port()));
    const IoResult r = t.open();
    EXPECT_EQ(r.status, IoStatus::Error);
    EXPECT_EQ(r.sys_errno, ECONNREFUSED);
    EXPECT_FALSE(t.is_open());
}

TEST(TcpTransport, OperationsWhenNotOpenReturnClosed) {
    TcpTransport t(loopback(5762U));
    std::array<std::uint8_t, 4> buf{};
    EXPECT_EQ(t.read(buf.data(), buf.size()).status, IoStatus::Closed);
    EXPECT_EQ(t.write(buf.data(), buf.size()).status, IoStatus::Closed);
    t.close();  // idempotent on a never-opened transport
    EXPECT_FALSE(t.is_open());
}

TEST(TcpTransport, ReadWithNoDataReturnsWouldBlockImmediately) {
    LoopbackServer server;
    TcpTransport t(loopback(server.port()));
    ASSERT_EQ(t.open().status, IoStatus::Ok);
    ASSERT_TRUE(server.accept_client());

    // Nothing has been sent, so read() must return at once rather than wait:
    // a blocking read would stall the 50 Hz tick.
    std::array<std::uint8_t, 64> buf{};
    const auto start = std::chrono::steady_clock::now();
    const IoResult r = t.read(buf.data(), buf.size());
    const auto elapsed = std::chrono::steady_clock::now() - start;
    EXPECT_EQ(r.status, IoStatus::WouldBlock);
    EXPECT_LT(elapsed, std::chrono::milliseconds(5));
}

TEST(TcpTransport, ZeroLengthReadAndWriteAreOk) {
    LoopbackServer server;
    TcpTransport t(loopback(server.port()));
    ASSERT_EQ(t.open().status, IoStatus::Ok);
    std::array<std::uint8_t, 1> buf{};
    EXPECT_EQ(t.read(buf.data(), 0U).status, IoStatus::Ok);
    EXPECT_EQ(t.write(buf.data(), 0U).status, IoStatus::Ok);
    EXPECT_EQ(t.read(nullptr, 8U).status, IoStatus::Ok);
}

TEST(TcpTransport, ClientToServerBytesArriveIntact) {
    LoopbackServer server;
    TcpTransport t(loopback(server.port()));
    ASSERT_EQ(t.open().status, IoStatus::Ok);
    ASSERT_TRUE(server.accept_client());

    const std::array<std::uint8_t, 6> out{0xFDU, 0x09U, 0x00U, 0x00U, 0x01U, 0xFFU};
    const IoResult w = t.write(out.data(), out.size());
    ASSERT_EQ(w.status, IoStatus::Ok);
    ASSERT_EQ(w.bytes, out.size());

    std::array<std::uint8_t, 16> in{};
    ASSERT_EQ(server.recv_bytes(in.data(), in.size()), static_cast<ssize_t>(out.size()));
    for (std::size_t i = 0; i < out.size(); ++i) {
        EXPECT_EQ(in[i], out[i]) << "byte " << i;
    }
}

TEST(TcpTransport, ServerToClientBytesArriveIntact) {
    LoopbackServer server;
    TcpTransport t(loopback(server.port()));
    ASSERT_EQ(t.open().status, IoStatus::Ok);
    ASSERT_TRUE(server.accept_client());

    const std::array<std::uint8_t, 5> out{0xFDU, 0x01U, 0x02U, 0x03U, 0x04U};
    ASSERT_EQ(server.send_bytes(out.data(), out.size()), static_cast<ssize_t>(out.size()));

    std::array<std::uint8_t, 16> in{};
    const IoResult r = read_until_data(t, in.data(), in.size());
    ASSERT_EQ(r.status, IoStatus::Ok);
    ASSERT_EQ(r.bytes, out.size());
    for (std::size_t i = 0; i < out.size(); ++i) {
        EXPECT_EQ(in[i], out[i]) << "byte " << i;
    }
}

TEST(TcpTransport, PeerCloseIsReportedAsClosed) {
    LoopbackServer server;
    TcpTransport t(loopback(server.port()));
    ASSERT_EQ(t.open().status, IoStatus::Ok);
    ASSERT_TRUE(server.accept_client());
    server.close_client();

    std::array<std::uint8_t, 16> buf{};
    const IoResult r = read_until_data(t, buf.data(), buf.size());
    EXPECT_EQ(r.status, IoStatus::Closed);
    EXPECT_FALSE(t.is_open());
}

TEST(TcpTransport, WriteAfterPeerCloseDoesNotRaiseSigpipe) {
    LoopbackServer server;
    TcpTransport t(loopback(server.port()));
    ASSERT_EQ(t.open().status, IoStatus::Ok);
    ASSERT_TRUE(server.accept_client());
    server.close_client();

    // Without MSG_NOSIGNAL this test would kill the whole test binary.
    // The first send after the peer closes may still succeed (it triggers the
    // RST); a later one must fail. Reaching the end of this test at all proves
    // no SIGPIPE was raised.
    const std::array<std::uint8_t, 8> out{};
    IoResult r{};
    for (int i = 0; i < 100; ++i) {
        r = t.write(out.data(), out.size());
        if (r.status != IoStatus::Ok) {
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    EXPECT_EQ(r.status, IoStatus::Closed);
    EXPECT_FALSE(t.is_open());
}

TEST(TcpTransport, ReopenAfterCloseWorks) {
    LoopbackServer server;
    TcpTransport t(loopback(server.port()));
    ASSERT_EQ(t.open().status, IoStatus::Ok);
    ASSERT_TRUE(server.accept_client());
    t.close();
    EXPECT_FALSE(t.is_open());
    server.close_client();

    ASSERT_EQ(t.open().status, IoStatus::Ok);
    EXPECT_TRUE(t.is_open());
    EXPECT_TRUE(server.accept_client());
}
