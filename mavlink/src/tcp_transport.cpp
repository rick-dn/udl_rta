// TCP client transport. See tcp_transport.hpp.
//
// Code flow:
//   open()
//     1. close any previous socket
//     2. socket(non-blocking) -> setsockopt(TCP_NODELAY)
//     3. connect(): returns at once with EINPROGRESS
//     4. poll(POLLOUT) up to connect_timeout_ms, then read SO_ERROR for the result
//   read()  -> recv():  >0 Ok | 0 peer closed -> Closed | errno -> WouldBlock/Closed/Error
//   write() -> send():  >=0 Ok (may be partial) | errno -> WouldBlock/Closed/Error
//   Any failure inside open() goes through fail(), which closes the socket so
//   the object is never left half-open.
//
// Pattern follows the POSIX + c_library_v2 approach of MAVLink's official
// c_uart_interface_example, applied to a TCP socket.
//
// Requirements: SYS-001, LNK-004, STD-003, STD-007.
#include "udl_rta/mavlink/tcp_transport.hpp"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>

namespace udl_rta::mavlink {

namespace {

// Builds an IoResult in one expression so every return path reads the same.
[[nodiscard]] IoResult make(IoStatus status, std::size_t bytes = 0U, int err = 0) noexcept {
    IoResult r{};
    r.status = status;
    r.bytes = bytes;
    r.sys_errno = err;
    return r;
}

// "Nothing to do right now" errors. EINTR (a signal interrupted the call) is
// treated as "try again next tick", never as a failure.
[[nodiscard]] bool is_would_block(int err) noexcept {
    return (err == EAGAIN) || (err == EWOULDBLOCK) || (err == EINTR);
}

// Errors meaning the other end has gone: reported as Closed so FcLink treats
// them exactly like an orderly disconnect.
[[nodiscard]] bool is_peer_gone(int err) noexcept {
    return (err == EPIPE) || (err == ECONNRESET);
}

}  // namespace

TcpTransport::TcpTransport(const TcpEndpoint& endpoint) noexcept : endpoint_(endpoint) {}

// Calls the non-virtual helper: virtual calls from a destructor don't dispatch.
TcpTransport::~TcpTransport() { close_fd(); }

// Single exit for open() failures: release the socket, then report why.
IoResult TcpTransport::fail(int err) {
    close_fd();
    return make(IoStatus::Error, 0U, err);
}

IoResult TcpTransport::open() {
    // Reopen semantics: drop any existing connection first.
    close_fd();

    // Non-blocking from the start so connect() can be bounded by poll().
    // CLOEXEC stops the socket leaking into any child process.
    fd_ = ::socket(AF_INET, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    if (fd_ < 0) {
        return fail(errno);
    }

    // Disable Nagle: small MAVLink frames must not wait up to ~40 ms to batch.
    const int one = 1;
    if (::setsockopt(fd_, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one)) != 0) {
        return fail(errno);
    }

    // Build the destination address. The four octets are assembled in host
    // byte order, then converted to network order for the kernel.
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(endpoint_.port);
    const std::uint32_t host_order =
        (static_cast<std::uint32_t>(endpoint_.ipv4[0]) << 24U) |
        (static_cast<std::uint32_t>(endpoint_.ipv4[1]) << 16U) |
        (static_cast<std::uint32_t>(endpoint_.ipv4[2]) << 8U) |
        static_cast<std::uint32_t>(endpoint_.ipv4[3]);
    addr.sin_addr.s_addr = htonl(host_order);

    // DEVIATION (POSIX sockets API): sockaddr_in must be passed as sockaddr*.
    // NOLINTNEXTLINE(cppcoreguidelines-pro-type-reinterpret-cast)
    const int rc = ::connect(fd_, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr));
    if (rc == 0) {
        return make(IoStatus::Ok);  // connected immediately (possible on loopback)
    }
    if (errno != EINPROGRESS) {
        return fail(errno);  // refused / unreachable straight away
    }

    // Connection is in progress: wait until the socket becomes writable, but
    // never longer than the configured timeout.
    pollfd pfd{};
    pfd.fd = fd_;
    pfd.events = POLLOUT;
    const int ready = ::poll(&pfd, 1U, endpoint_.connect_timeout_ms);
    if (ready == 0) {
        return fail(ETIMEDOUT);
    }
    if (ready < 0) {
        return fail(errno);
    }

    // "Writable" only means the attempt finished; SO_ERROR says whether it
    // succeeded (0) or why it failed (e.g. ECONNREFUSED).
    int so_error = 0;
    socklen_t len = sizeof(so_error);
    if (::getsockopt(fd_, SOL_SOCKET, SO_ERROR, &so_error, &len) != 0) {
        return fail(errno);
    }
    if (so_error != 0) {
        return fail(so_error);
    }
    return make(IoStatus::Ok);
}

void TcpTransport::close() { close_fd(); }

void TcpTransport::close_fd() noexcept {
    if (fd_ >= 0) {
        // Return value ignored deliberately: on Linux the fd is released even
        // when close() reports an error, and there is nothing to retry.
        static_cast<void>(::close(fd_));
        fd_ = -1;
    }
}

bool TcpTransport::is_open() const { return fd_ >= 0; }

IoResult TcpTransport::read(std::uint8_t* buffer, std::size_t max) {
    // Guard clauses: not open, or nothing asked for.
    if (fd_ < 0) {
        return make(IoStatus::Closed);
    }
    if ((buffer == nullptr) || (max == 0U)) {
        return make(IoStatus::Ok);
    }

    // One recv per call: returns what is in the kernel buffer now, never waits
    // (socket is non-blocking).
    const ssize_t n = ::recv(fd_, buffer, max, 0);
    if (n > 0) {
        return make(IoStatus::Ok, static_cast<std::size_t>(n));
    }
    if (n == 0) {
        close_fd();  // orderly shutdown by the peer
        return make(IoStatus::Closed);
    }

    // n < 0: classify errno (copied first - later calls may overwrite it).
    const int err = errno;
    if (is_would_block(err)) {
        return make(IoStatus::WouldBlock);
    }
    if (is_peer_gone(err)) {
        close_fd();
        return make(IoStatus::Closed, 0U, err);
    }
    return make(IoStatus::Error, 0U, err);
}

IoResult TcpTransport::write(const std::uint8_t* buffer, std::size_t len) {
    // Guard clauses: not open, or nothing to send.
    if (fd_ < 0) {
        return make(IoStatus::Closed);
    }
    if ((buffer == nullptr) || (len == 0U)) {
        return make(IoStatus::Ok);
    }

    // MSG_NOSIGNAL: a dead peer yields EPIPE instead of killing us with SIGPIPE.
    // The kernel may accept fewer bytes than asked; bytes says how many.
    const ssize_t n = ::send(fd_, buffer, len, MSG_NOSIGNAL);
    if (n >= 0) {
        return make(IoStatus::Ok, static_cast<std::size_t>(n));
    }

    // n < 0: classify errno (copied first - later calls may overwrite it).
    const int err = errno;
    if (is_would_block(err)) {
        return make(IoStatus::WouldBlock);  // send buffer full; retry next tick
    }
    if (is_peer_gone(err)) {
        close_fd();
        return make(IoStatus::Closed, 0U, err);
    }
    return make(IoStatus::Error, 0U, err);
}

}  // namespace udl_rta::mavlink
