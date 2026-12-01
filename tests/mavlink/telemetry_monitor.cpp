// telemetry_monitor: live display and freshness check of FcLink telemetry.
//
// Usage:
//   telemetry_monitor [--hz N] [--host A.B.C.D] [--port P] [--duration S]
//     --hz        rows printed per second (default 1, range 0.1..50)
//     --host      autopilot address (default 127.0.0.1)
//     --port      autopilot TCP port (default 5762 = SITL SERIAL1)
//     --duration  stop after S seconds (default 0 = run until Ctrl+C)
//
// Code flow:
//   parse_args -> TcpTransport + FcLink (default_fc_link_config)
//   loop every 20 ms (absolute-time sleep, no drift) until Ctrl+C / duration:
//     link.poll(now)                         FcLink does all MAVLink work
//     first time rates_configured -> snapshot message counts (rate baseline)
//     new STATUSTEXT?             -> print it on its own "#" line
//     every 1/hz seconds          -> print_row(): one row = one full telemetry set
//                                    (header re-printed every 25 rows)
//   on exit -> print_summary(): link status, stats, clock sync (offset, rtt,
//              true age of the last LOCAL_POSITION_NED vs its receive age),
//              measured vs requested rate per message, and how often each
//              group was stale
//
// The "check": every row ends with a "stale" column listing each telemetry
// group whose age exceeds its freshness limit (or that was never received);
// "ok" means everything is fresh. Unknown values print as "nan".
//
// Sends only what FcLink sends by itself (heartbeat, message-rate requests,
// TIMESYNC);
// no flight commands.
//
// Verifies (by inspection, against SITL): LNK-001, LNK-002, LNK-004, INP-001,
// INP-002, SYS-005.
#include <arpa/inet.h>
#include <time.h>

#include <array>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "udl_rta/mavlink/fc_link.hpp"
#include "udl_rta/mavlink/tcp_transport.hpp"

namespace um = udl_rta::mavlink;

namespace {

// ---- process control ----------------------------------------------------------

volatile std::sig_atomic_t g_stop = 0;  // set by Ctrl+C, read by the loop

extern "C" void on_sigint(int /*sig*/) { g_stop = 1; }

constexpr long kTickNs = 20000000L;  // 50 Hz poll, same as the RTA tick (SYS-003)

std::uint64_t now_us() {
    timespec ts{};
    static_cast<void>(clock_gettime(CLOCK_MONOTONIC, &ts));
    return (static_cast<std::uint64_t>(ts.tv_sec) * 1000000U) +
           (static_cast<std::uint64_t>(ts.tv_nsec) / 1000U);
}

// ---- arguments ----------------------------------------------------------------

struct Options {
    um::TcpEndpoint endpoint{};
    double hz{1.0};
    double duration_s{0.0};
};

void usage() {
    std::fprintf(stderr,
                 "usage: telemetry_monitor [--hz N] [--host A.B.C.D] [--port P] [--duration S]\n");
}

// Strict number parsing: the whole string must be a number.
bool parse_double(const char* s, double& out) {
    char* end = nullptr;
    out = std::strtod(s, &end);
    return (end != s) && (*end == '\0');
}

bool parse_args(int argc, char** argv, Options& o) {
    for (int i = 1; i < argc; ++i) {
        const char* key = argv[i];
        if (i + 1 >= argc) {
            return false;  // every option takes a value
        }
        const char* val = argv[++i];
        if (std::strcmp(key, "--hz") == 0) {
            if (!parse_double(val, o.hz) || (o.hz < 0.1) || (o.hz > 50.0)) {
                return false;
            }
        } else if (std::strcmp(key, "--duration") == 0) {
            if (!parse_double(val, o.duration_s) || (o.duration_s < 0.0)) {
                return false;
            }
        } else if (std::strcmp(key, "--port") == 0) {
            double p = 0.0;
            if (!parse_double(val, p) || (p < 1.0) || (p > 65535.0)) {
                return false;
            }
            o.endpoint.port = static_cast<std::uint16_t>(p);
        } else if (std::strcmp(key, "--host") == 0) {
            // IPv4 literal -> the four octets TcpEndpoint expects (a first).
            in_addr a{};
            if (inet_pton(AF_INET, val, &a) != 1) {
                return false;
            }
            const std::uint32_t h = ntohl(a.s_addr);
            o.endpoint.ipv4 = {static_cast<std::uint8_t>(h >> 24U),
                               static_cast<std::uint8_t>(h >> 16U),
                               static_cast<std::uint8_t>(h >> 8U),
                               static_cast<std::uint8_t>(h)};
        } else {
            return false;
        }
    }
    return true;
}

// ---- freshness check ------------------------------------------------------------

// One entry per telemetry group: how to read its rx time, and how old it may
// get. Limits: 100 ms for the 50 Hz streams (INP-001), otherwise ~3 periods
// of the rate requested in default_fc_link_config(); heartbeat uses LNK-004.
struct GroupCheck {
    const char* name;
    std::uint64_t (*rx)(const um::Telemetry&);
    std::uint64_t limit_us;
};

const std::array<GroupCheck, 13> kGroups{{
    {"hb", [](const um::Telemetry& t) { return t.state.rx_time_us; }, 1500000U},
    {"landed", [](const um::Telemetry& t) { return t.state.landed_rx_time_us; }, 600000U},
    {"local", [](const um::Telemetry& t) { return t.local_position.rx_time_us; }, 100000U},
    {"att", [](const um::Telemetry& t) { return t.imu.attitude_rx_time_us; }, 100000U},
    {"accel", [](const um::Telemetry& t) { return t.imu.accel_rx_time_us; }, 300000U},
    {"global", [](const um::Telemetry& t) { return t.global_position.rx_time_us; }, 300000U},
    {"home", [](const um::Telemetry& t) { return t.home.rx_time_us; }, 3000000U},
    {"gps", [](const um::Telemetry& t) { return t.gps_status.rx_time_us; }, 600000U},
    {"gpsvel", [](const um::Telemetry& t) { return t.velocity_gps.rx_time_us; }, 600000U},
    {"batt", [](const um::Telemetry& t) { return t.battery.rx_time_us; }, 1500000U},
    {"hud", [](const um::Telemetry& t) { return t.vfr_hud.rx_time_us; }, 600000U},
    {"rc", [](const um::Telemetry& t) { return t.rc.rx_time_us; }, 600000U},
    {"ekf", [](const um::Telemetry& t) { return t.ekf.rx_time_us; }, 600000U},
}};

std::array<std::uint32_t, kGroups.size()> g_stale_rows{};  // per group, for the summary

bool is_stale(const GroupCheck& g, const um::Telemetry& t, std::uint64_t now) {
    const std::uint64_t rx = g.rx(t);
    return (rx == 0U) || ((now - rx) > g.limit_us);
}

// Writes "ok" or a comma list of stale group names into out.
void stale_list(const um::Telemetry& t, std::uint64_t now, char* out, std::size_t cap) {
    out[0] = '\0';
    std::size_t len = 0U;
    for (std::size_t i = 0U; i < kGroups.size(); ++i) {
        if (!is_stale(kGroups[i], t, now)) {
            continue;
        }
        ++g_stale_rows[i];
        const int n = std::snprintf(&out[len], cap - len, "%s%s", (len == 0U) ? "" : ",",
                                    kGroups[i].name);
        if ((n < 0) || (static_cast<std::size_t>(n) >= cap - len)) {
            return;  // truncated: the buffer is still null-terminated
        }
        len += static_cast<std::size_t>(n);
    }
    if (len == 0U) {
        std::snprintf(out, cap, "ok");
    }
}

// ---- output -------------------------------------------------------------------------

// Column order is shared by print_header() and print_row(); keep them in step.
// Groups: time/link | state | ENU position | ENU velocity | body velocity (RFU)
// | GPS velocity | attitude | gyro (RFU) | accel (RFU) | global | home | heading
// | battery | GPS status | VFR HUD | RC | EKF | stale
void print_header() {
    std::printf(
        "%8s %4s %-9s %3s %3s | %7s %7s %7s %6s | %6s %6s %6s | %6s %6s %6s %6s | %6s %6s"
        " | %6s %6s | %6s %6s %6s | %6s %6s %6s | %11s %12s %7s | %11s %12s %7s | %6s"
        " | %5s %5s %4s | %3s %3s %4s %4s | %5s %5s %6s %3s %7s %6s | %2s %4s %4s %4s %4s %3s"
        " | %6s %5s %5s %5s %5s | %s\n",
        "t_s", "link", "mode", "arm", "air",
        "east", "north", "up", "yaw",
        "vE", "vN", "vU",
        "bR", "bF", "bU", "byr",
        "gvE", "gvN",
        "roll", "pitch",
        "gyrR", "gyrF", "gyrU",
        "accR", "accF", "accU",
        "lat", "lon", "alt",
        "home_lat", "home_lon", "h_alt",
        "hdg",
        "V", "A", "pct",
        "fix", "sat", "eph", "epv",
        "as", "gs", "hhdg", "thr", "h_alt", "climb",
        "rc", "ch1", "ch2", "ch3", "ch4", "rss",
        "ekf", "vvar", "phvar", "pvvar", "cvar",
        "stale");
}

void print_row(const um::FcLink& link, std::uint64_t start, std::uint64_t now) {
    // get_telemetry() returns by value (blanked while the link is down), so
    // keep a copy for the whole row rather than a reference to a temporary.
    const um::Telemetry t = link.get_telemetry();
    const um::LinkStatus ls = link.link_status();
    std::array<char, 128> stale{};
    stale_list(t, now, stale.data(), stale.size());

    std::printf(
        "%8.2f %4s %-9.9s %3d %3d | %7.2f %7.2f %7.2f %6.1f | %6.2f %6.2f %6.2f | %6.2f %6.2f"
        " %6.2f %6.2f | %6.2f %6.2f | %6.1f %6.1f | %6.2f %6.2f %6.2f | %6.2f %6.2f %6.2f"
        " | %11.7f %12.7f %7.2f | %11.7f %12.7f %7.2f | %6.1f | %5.2f %5.2f %4.0f"
        " | %3u %3u %4u %4u | %5.2f %5.2f %6.1f %3.0f %7.2f %6.2f"
        " | %2u %4u %4u %4u %4u %3u | 0x%04x %5.2f %5.2f %5.2f %5.2f | %s\n",
        static_cast<double>(now - start) * 1.0e-6, ls.link_ok ? "OK" : "--",
        t.state.mode, t.state.armed ? 1 : 0, t.state.in_air ? 1 : 0,
        t.local_position.east, t.local_position.north, t.local_position.up,
        t.local_position.yaw_deg,
        t.local_position.vel_east, t.local_position.vel_north, t.local_position.vel_up,
        t.velocity_body.right, t.velocity_body.forward, t.velocity_body.up,
        t.velocity_body.yaw_rate,
        t.velocity_gps.east, t.velocity_gps.north,
        t.imu.roll_deg, t.imu.pitch_deg,
        t.imu.gyro_right, t.imu.gyro_forward, t.imu.gyro_up,
        t.imu.accel_right, t.imu.accel_forward, t.imu.accel_up,
        t.global_position.lat, t.global_position.lon, t.global_position.alt,
        t.home.lat, t.home.lon, t.home.alt,
        t.heading_deg,
        t.battery.voltage, t.battery.current, t.battery.percentage * 100.0,
        static_cast<unsigned>(t.gps_status.fix_type),
        static_cast<unsigned>(t.gps_status.satellites_visible),
        static_cast<unsigned>(t.gps_status.eph), static_cast<unsigned>(t.gps_status.epv),
        t.vfr_hud.airspeed, t.vfr_hud.groundspeed, t.vfr_hud.heading_deg, t.vfr_hud.throttle,
        t.vfr_hud.altitude, t.vfr_hud.climb,
        static_cast<unsigned>(t.rc.count), static_cast<unsigned>(t.rc.channels[0]),
        static_cast<unsigned>(t.rc.channels[1]), static_cast<unsigned>(t.rc.channels[2]),
        static_cast<unsigned>(t.rc.channels[3]), static_cast<unsigned>(t.rc.rssi),
        static_cast<unsigned>(t.ekf.flags), t.ekf.velocity_variance, t.ekf.pos_horiz_variance,
        t.ekf.pos_vert_variance, t.ekf.compass_variance,
        stale.data());
}

// Baseline taken when rate configuration finishes, so measured rates are not
// diluted by the seconds spent before the streams were set up.
struct RateBaseline {
    bool taken{false};
    std::uint64_t time_us{0U};
    std::array<std::uint32_t, um::kMaxRateRequests> counts{};
};

void print_summary(const um::FcLink& link, const um::FcLinkConfig& cfg,
                   const RateBaseline& base, std::uint32_t rows, std::uint64_t now) {
    const um::LinkStatus ls = link.link_status();
    const um::LinkStats& st = link.stats();
    std::printf("\n==== summary ====\n");
    std::printf("link_ok=%d autopilot=%u/%u rates_configured=%d rates_rejected=%u\n",
                ls.link_ok ? 1 : 0, static_cast<unsigned>(ls.target.sysid),
                static_cast<unsigned>(ls.target.compid), ls.rates_configured ? 1 : 0,
                static_cast<unsigned>(ls.rates_rejected));
    std::printf("bytes rx=%llu tx=%llu | frames=%llu from_autopilot=%llu | parse_errors=%llu"
                " seq_gaps=%llu tx_dropped=%llu reconnects=%llu\n",
                static_cast<unsigned long long>(st.bytes_rx),
                static_cast<unsigned long long>(st.bytes_tx),
                static_cast<unsigned long long>(st.msgs_rx),
                static_cast<unsigned long long>(st.msgs_from_autopilot),
                static_cast<unsigned long long>(st.parse_errors),
                static_cast<unsigned long long>(st.seq_gaps),
                static_cast<unsigned long long>(st.tx_dropped),
                static_cast<unsigned long long>(st.reconnects));

    // Clock sync. "source age" uses the FC's own sample time (time_boot_ms
    // mapped to our clock), so it includes delay inside ArduPilot and on the
    // wire; "rx age" only counts time since we received the message.
    std::printf("timesync: synced=%d offset=%.3f s rtt=%.2f ms samples=%llu rejected=%llu"
                " clock_jumps=%llu\n",
                ls.time_synced ? 1 : 0, static_cast<double>(ls.fc_offset_us) * 1.0e-6,
                static_cast<double>(ls.rtt_us) * 1.0e-3,
                static_cast<unsigned long long>(st.timesync_samples),
                static_cast<unsigned long long>(st.timesync_rejected),
                static_cast<unsigned long long>(st.timesync_clock_jumps));
    const um::Telemetry t = link.get_telemetry();
    std::uint64_t sampled_us = 0U;
    if ((t.local_position.rx_time_us != 0U) &&
        link.fc_to_local_us(static_cast<std::uint64_t>(t.local_position.fc_time_boot_ms) * 1000U,
                            sampled_us)) {
        const auto age_ms = [now](std::uint64_t at) {
            return static_cast<double>(static_cast<std::int64_t>(now - at)) * 1.0e-3;
        };
        std::printf("LOCAL_POSITION_NED: source age=%.1f ms, rx age=%.1f ms\n",
                    age_ms(sampled_us), age_ms(t.local_position.rx_time_us));
    }

    // Measured rate per requested message, since rates were configured.
    if (base.taken && (now > base.time_us)) {
        const double secs = static_cast<double>(now - base.time_us) * 1.0e-6;
        std::printf("message rates over %.1f s (msgid: requested -> measured Hz):\n", secs);
        for (std::size_t i = 0U; i < cfg.rate_count; ++i) {
            const std::uint32_t n = st.count_for(cfg.rates[i].msgid) - base.counts[i];
            std::printf("  %4u: %3u -> %6.1f\n", static_cast<unsigned>(cfg.rates[i].msgid),
                        static_cast<unsigned>(cfg.rates[i].rate_hz),
                        static_cast<double>(n) / secs);
        }
    } else {
        std::printf("message rates: not measured (rates never configured)\n");
    }

    // How often each group failed the freshness check across printed rows.
    std::printf("stale rows per group (of %u rows):", static_cast<unsigned>(rows));
    for (std::size_t i = 0U; i < kGroups.size(); ++i) {
        std::printf(" %s=%u", kGroups[i].name, static_cast<unsigned>(g_stale_rows[i]));
    }
    std::printf("\n");
}

}  // namespace

int main(int argc, char** argv) {
    Options opt{};
    if (!parse_args(argc, argv, opt)) {
        usage();
        return 2;
    }
    static_cast<void>(std::signal(SIGINT, on_sigint));

    um::TcpTransport transport(opt.endpoint);
    const um::FcLinkConfig cfg = um::default_fc_link_config();
    um::FcLink link(transport, cfg);

    std::printf("# telemetry_monitor: %u.%u.%u.%u:%u, %.1f rows/s (Ctrl+C to stop)\n",
                static_cast<unsigned>(opt.endpoint.ipv4[0]),
                static_cast<unsigned>(opt.endpoint.ipv4[1]),
                static_cast<unsigned>(opt.endpoint.ipv4[2]),
                static_cast<unsigned>(opt.endpoint.ipv4[3]),
                static_cast<unsigned>(opt.endpoint.port), opt.hz);
    std::printf("# units: m, m/s, deg, rad/s (body rates), m/s^2; ENU world, RFU body;"
                " yaw CCW from East\n");

    const std::uint64_t start = now_us();
    const auto row_period_us = static_cast<std::uint64_t>(1.0e6 / opt.hz);
    const auto duration_us = static_cast<std::uint64_t>(opt.duration_s * 1.0e6);
    std::uint64_t next_row = start;
    std::uint32_t rows = 0U;
    std::uint64_t last_statustext = 0U;
    RateBaseline base{};

    // Absolute-time ticks: each wake-up is scheduled from the previous target,
    // not from "now", so the loop rate does not drift.
    timespec next{};
    static_cast<void>(clock_gettime(CLOCK_MONOTONIC, &next));

    while (g_stop == 0) {
        const std::uint64_t now = now_us();
        if ((duration_us > 0U) && ((now - start) >= duration_us)) {
            break;
        }
        link.poll(now);

        // Rate baseline: first tick on which all rate requests are answered.
        if (!base.taken && link.link_status().rates_configured) {
            base.taken = true;
            base.time_us = now;
            for (std::size_t i = 0U; i < cfg.rate_count; ++i) {
                base.counts[i] = link.stats().count_for(cfg.rates[i].msgid);
            }
        }

        // Autopilot messages arrive asynchronously; show each new one once.
        // Copy, not a reference: get_telemetry() returns a temporary.
        const um::StatusTextGroup st = link.get_telemetry().statustext;
        if (st.rx_time_us != last_statustext) {
            last_statustext = st.rx_time_us;
            std::printf("# STATUSTEXT [sev %u] %s\n", static_cast<unsigned>(st.severity),
                        st.text.data());
        }

        if (now >= next_row) {
            if ((rows % 25U) == 0U) {
                print_header();
            }
            print_row(link, start, now);
            std::fflush(stdout);  // rows appear immediately, also when piped
            ++rows;
            next_row += row_period_us;
        }

        next.tv_nsec += kTickNs;
        if (next.tv_nsec >= 1000000000L) {
            next.tv_nsec -= 1000000000L;
            ++next.tv_sec;
        }
        static_cast<void>(clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, nullptr));
    }

    print_summary(link, cfg, base, rows, now_us());
    return 0;
}
