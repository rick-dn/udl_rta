// Byte transport between udl_rta and the autopilot.
//
// Code flow:
//   FcLink owns one Transport and, once per tick:
//     1. open()   - only at startup or after a reported Closed (FcLink decides)
//     2. read()   - drain whatever bytes arrived since the last tick
//     3. write()  - send this tick's packed MAVLink frames
//   Every call returns an IoResult immediately; nothing here waits except
//   open(), and only up to its configured timeout.
//
// One interface, two implementations: TcpTransport (SITL) and, later,
// SerialTransport (vehicle). Switching from SITL to hardware swaps the
// transport and nothing above it changes.
//
// Rules for every implementation:
//   - non-blocking read/write
//   - no exceptions, no heap; buffers belong to the caller
//   - report facts, never decide: a dropped link is returned as Closed, and
//     the caller decides whether and when to reopen
//
// Requirements: SYS-001 (sole link to the autopilot), LNK-004 (link loss is
// observable), STD-003, STD-007.
#pragma once

#include <cstddef>
#include <cstdint>

namespace udl_rta::mavlink {

// Outcome of every transport call. The caller switches on this; it never has
// to inspect errno unless it wants to log the cause.
enum class IoStatus : std::uint8_t {
    Ok,          // operation completed; IoResult::bytes may be 0 (e.g. max == 0)
    WouldBlock,  // nothing available / socket buffer full - try again next tick
    Closed,      // not open, or the peer closed the connection
    Error,       // system error; IoResult::sys_errno holds errno
};

// Returned by value (no out-parameters, no exceptions) - STD-007.
struct IoResult {
    IoStatus status{IoStatus::Error};  // default is the safe answer: "failed"
    std::size_t bytes{0U};             // bytes read or written when status == Ok
    int sys_errno{0};                  // errno for logging when Error / Closed-by-error
};

class Transport {
public:
    Transport() = default;
    virtual ~Transport() = default;

    // A transport owns an OS handle (fd); copying or moving it would let two
    // objects close the same handle, so both are forbidden.
    Transport(const Transport&) = delete;
    Transport& operator=(const Transport&) = delete;
    Transport(Transport&&) = delete;
    Transport& operator=(Transport&&) = delete;

    // Opens the link. If already open, it is closed and reopened.
    [[nodiscard]] virtual IoResult open() = 0;

    // Releases the link. Safe to call any number of times.
    virtual void close() = 0;

    [[nodiscard]] virtual bool is_open() const = 0;

    // Reads up to max bytes that are available now. Never waits.
    [[nodiscard]] virtual IoResult read(std::uint8_t* buffer, std::size_t max) = 0;

    // Writes up to len bytes. Never waits. A partial write is Ok with
    // bytes < len; the caller keeps the remainder for its next tick.
    [[nodiscard]] virtual IoResult write(const std::uint8_t* buffer, std::size_t len) = 0;
};

}  // namespace udl_rta::mavlink
