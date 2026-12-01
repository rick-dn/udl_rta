// square_flight: live command test against SITL using the MavrosAdapter-style
// FcLink API. Takes off, flies a square in the local ENU frame facing the
// direction of travel, and lands at the origin.
//
// Usage:
//   square_flight [--size M] [--alt M] [--hz N] [--host A.B.C.D] [--port P]
//     --size  square side in metres            (default 5)
//     --alt   takeoff / flight altitude, m     (default 3)
//     --hz    status rows per second           (default 2, range 0.1..50)
//     --host  autopilot address                (default 127.0.0.1)
//     --port  autopilot TCP port               (default 5762 = SITL SERIAL1)
//
// Code flow:
//   parse_args -> TcpTransport + FcLink
//   step 1  link up: link_ok and every rate request answered
//   step 2  ready to arm: GPS 3D fix, home known, EKF attitude/velocity/position OK
//   step 3  set_mode_guided() -> ack Accepted AND heartbeat shows GUIDED (REC-002)
//   step 4  arm() -> armed in heartbeat (retried while pre-arm checks still fail)
//   step 5  takeoff(alt) -> ack Accepted -> climb to alt
//   step 6  square, origin = local (0, 0). For each leg (N, E, S, W):
//             turn:  goto_local(this corner, leg yaw) -> yaw within tolerance
//             move:  goto_local(next corner, leg yaw) -> within tolerance, slowed down
//           corners (east, north): (0,0) -> (0,S) -> (S,S) -> (S,0) -> (0,0)
//           leg yaw (ENU, CCW from East): north 90, east 0, south -90, west 180
//   step 7  land() -> ack Accepted -> on the ground and disarmed
//   summary: PASS/FAIL per step, arrival error per corner, landing error.
//   Any failure (or Ctrl+C) -> land() and exit 1.
//
// Every wait polls FcLink at 50 Hz on absolute-time ticks and prints a status
// row at --hz. Setpoints are re-sent once a second while waiting (harmless;
// ArduPilot keeps position targets anyway).
//
// Verifies (live, against SITL): the MavrosAdapter command API in FcLink -
// set_mode_guided, arm, takeoff, goto_local, land - plus REC-002 confirmation
// and SYS-005 frame / yaw conventions.
#include <arpa/inet.h>
#include <time.h>

#include <array>
#include <cmath>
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

volatile std::sig_atomic_t g_stop = 0;  // set by Ctrl+C: abort and land

extern "C" void on_sigint(int /*sig*/) { g_stop = 1; }

constexpr long kTickNs = 20000000L;        // 50 Hz poll (SYS-003 tick rate)
constexpr double kPosTolM = 0.3;           // arrival: horizontal and vertical
constexpr double kSpeedTolMps = 0.3;       // arrival: "slowed down"
constexpr double kYawTolDeg = 5.0;         // turn complete
constexpr std::uint64_t kResendUs = 1000000U;  // re-send setpoints every 1 s

std::uint64_t now_us() {
    timespec ts{};
    static_cast<void>(clock_gettime(CLOCK_MONOTONIC, &ts));
    return (static_cast<std::uint64_t>(ts.tv_sec) * 1000000U) +
           (static_cast<std::uint64_t>(ts.tv_nsec) / 1000U);
}

// ---- arguments ----------------------------------------------------------------

struct Options {
    um::TcpEndpoint endpoint{};
    double size_m{5.0};
    double alt_m{3.0};
    double hz{2.0};
};

void usage() {
    std::fprintf(stderr,
                 "usage: square_flight [--size M] [--alt M] [--hz N] [--host A.B.C.D] [--port P]\n");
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
        double d = 0.0;
        if (std::strcmp(key, "--size") == 0) {
            if (!parse_double(val, d) || (d < 1.0) || (d > 50.0)) {
                return false;
            }
            o.size_m = d;
        } else if (std::strcmp(key, "--alt") == 0) {
            if (!parse_double(val, d) || (d < 1.0) || (d > 30.0)) {
                return false;
            }
            o.alt_m = d;
        } else if (std::strcmp(key, "--hz") == 0) {
            if (!parse_double(val, d) || (d < 0.1) || (d > 50.0)) {
                return false;
            }
            o.hz = d;
        } else if (std::strcmp(key, "--port") == 0) {
            if (!parse_double(val, d) || (d < 1.0) || (d > 65535.0)) {
                return false;
            }
            o.endpoint.port = static_cast<std::uint16_t>(d);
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

// ---- geometry helpers -------------------------------------------------------------

// Signed yaw difference a - b in degrees, wrapped to [-180, 180].
double yaw_error_deg(double a, double b) { return std::remainder(a - b, 360.0); }

double horiz_dist(const um::Telemetry& t, double east, double north) {
    return std::hypot(t.local_position.east - east, t.local_position.north - north);
}

double horiz_speed(const um::Telemetry& t) {
    return std::hypot(t.local_position.vel_east, t.local_position.vel_north);
}

// ---- the flight runner ----------------------------------------------------------------

class Runner {
public:
    Runner(um::FcLink& link, const Options& opt) : link_(link) {
        static_cast<void>(clock_gettime(CLOCK_MONOTONIC, &next_tick_));
        start_us_ = now_us();
        row_period_us_ = static_cast<std::uint64_t>(1.0e6 / opt.hz);
    }

    // Current target, shown in status rows (NaN = none yet).
    void set_target(double east, double north, double up, double yaw) {
        tgt_e_ = east;
        tgt_n_ = north;
        tgt_u_ = up;
        tgt_yaw_ = yaw;
    }

    // Polls at 50 Hz until done(telemetry) is true, timeout_s passes, or
    // Ctrl+C. resend() is called once a second (to refresh a setpoint).
    // Template parameters instead of std::function: no heap (STD-003).
    template <typename Done, typename Resend>
    bool wait(const char* what, double timeout_s, Done done, Resend resend) {
        const std::uint64_t deadline = now_us() + static_cast<std::uint64_t>(timeout_s * 1.0e6);
        std::uint64_t next_resend = now_us() + kResendUs;
        while (g_stop == 0) {
            tick();
            const um::Telemetry t = link_.get_telemetry();
            if (done(t)) {
                return true;
            }
            const std::uint64_t now = now_us();
            if (now >= deadline) {
                std::printf("  timeout after %.0f s waiting for: %s\n", timeout_s, what);
                return false;
            }
            if (now >= next_resend) {
                resend();
                next_resend = now + kResendUs;
            }
        }
        std::printf("  interrupted (Ctrl+C) while waiting for: %s\n", what);
        return false;
    }

    template <typename Done>
    bool wait(const char* what, double timeout_s, Done done) {
        return wait(what, timeout_s, done, [] {});
    }

    // Waits until a tracked command is no longer Pending; true if Accepted.
    bool wait_ack(um::CommandKind kind, const char* what) {
        const bool settled = wait(what, 5.0, [&](const um::Telemetry&) {
            return link_.command_status(kind).state != um::CommandState::Pending;
        });
        const um::CommandStatus s = link_.command_status(kind);
        if (!settled || (s.state != um::CommandState::Accepted)) {
            std::printf("  %s: state=%d mav_result=%u attempts=%u\n", what,
                        static_cast<int>(s.state), static_cast<unsigned>(s.mav_result),
                        static_cast<unsigned>(s.attempts));
            return false;
        }
        return true;
    }

    // Lets the link flush for a while (used after an abort land()).
    void idle(double seconds) {
        const std::uint64_t end = now_us() + static_cast<std::uint64_t>(seconds * 1.0e6);
        while (now_us() < end) {
            tick();
        }
    }

private:
    // One 50 Hz tick: poll FcLink, print a status row when due, sleep until
    // the next absolute tick time (no drift).
    void tick() {
        const std::uint64_t now = now_us();
        link_.poll(now);
        if (now >= next_row_us_) {
            print_row(now);
            next_row_us_ = now + row_period_us_;
        }
        next_tick_.tv_nsec += kTickNs;
        if (next_tick_.tv_nsec >= 1000000000L) {
            next_tick_.tv_nsec -= 1000000000L;
            ++next_tick_.tv_sec;
        }
        static_cast<void>(clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next_tick_, nullptr));
    }

    void print_row(std::uint64_t now) const {
        const um::Telemetry t = link_.get_telemetry();
        std::printf("  %7.2f %-9.9s arm=%d air=%d  pos e=%6.2f n=%6.2f u=%5.2f yaw=%7.1f"
                    "  tgt e=%6.2f n=%6.2f u=%5.2f yaw=%7.1f  dist=%5.2f spd=%4.2f\n",
                    static_cast<double>(now - start_us_) * 1.0e-6, t.state.mode,
                    t.state.armed ? 1 : 0, t.state.in_air ? 1 : 0, t.local_position.east,
                    t.local_position.north, t.local_position.up, t.local_position.yaw_deg,
                    tgt_e_, tgt_n_, tgt_u_, tgt_yaw_, horiz_dist(t, tgt_e_, tgt_n_),
                    horiz_speed(t));
        std::fflush(stdout);
    }

    um::FcLink& link_;
    timespec next_tick_{};
    std::uint64_t start_us_{0U};
    std::uint64_t row_period_us_{0U};
    std::uint64_t next_row_us_{0U};
    double tgt_e_{um::kNaN};
    double tgt_n_{um::kNaN};
    double tgt_u_{um::kNaN};
    double tgt_yaw_{um::kNaN};
};

// ---- result reporting ------------------------------------------------------------------

int g_failures = 0;

// Prints one PASS/FAIL line; returns ok so steps can chain on it.
bool report(const char* step, bool ok) {
    std::printf("[%s] %s\n", ok ? "PASS" : "FAIL", step);
    std::fflush(stdout);
    if (!ok) {
        ++g_failures;
    }
    return ok;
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
    um::FcLink link(transport, um::default_fc_link_config());
    Runner run(link, opt);

    std::printf("# square_flight: %.1f m square at %.1f m, ENU local frame, origin (0, 0)\n",
                opt.size_m, opt.alt_m);

    // Abort path: land wherever we are, give the command time to go out.
    auto abort_and_land = [&]() {
        std::printf("# aborting: commanding land()\n");
        static_cast<void>(link.land());
        run.idle(3.0);
        return 1;
    };

    // ---- step 1: link up ------------------------------------------------------
    if (!report("1 link up, rates configured",
                run.wait("link_ok + rates_configured", 15.0, [&](const um::Telemetry&) {
                    const um::LinkStatus s = link.link_status();
                    return s.link_ok && s.rates_configured;
                }))) {
        return 1;  // nothing to land: we never had the vehicle
    }

    // ---- step 2: ready to arm --------------------------------------------------
    // EKF must have attitude, horizontal velocity and absolute horizontal
    // position; GPS 3D fix; home received (needed by RTL / ned_to_gps).
    constexpr std::uint16_t kEkfNeeded = static_cast<std::uint16_t>(
        EKF_ATTITUDE | EKF_VELOCITY_HORIZ | EKF_POS_HORIZ_ABS);
    if (!report("2 GPS fix, home, EKF ready",
                run.wait("GPS 3D fix + home + EKF flags", 90.0, [&](const um::Telemetry& t) {
                    return (t.gps_status.fix_type >= GPS_FIX_TYPE_3D_FIX) &&
                           (t.home.rx_time_us != 0U) &&
                           ((t.ekf.flags & kEkfNeeded) == kEkfNeeded);
                }))) {
        return 1;
    }

    // ---- step 3: GUIDED ----------------------------------------------------------
    // Ack alone is not proof: the heartbeat must report the new mode (REC-002).
    const bool guided_sent = link.set_mode_guided();
    const bool guided = guided_sent && run.wait_ack(um::CommandKind::SetMode, "set_mode_guided ack") &&
                        run.wait("heartbeat mode GUIDED", 3.0, [](const um::Telemetry& t) {
                            return std::strcmp(t.state.mode, "GUIDED") == 0;
                        });
    if (!report("3 set_mode_guided -> GUIDED", guided)) {
        return 1;
    }

    // ---- step 4: arm ------------------------------------------------------------------
    // Pre-arm checks can still fail for a while after the EKF is ready, so a
    // rejected arm() is retried every 3 s (the resend hook) until armed.
    static_cast<void>(link.arm());
    const bool armed = run.wait("armed", 60.0,
                                [](const um::Telemetry& t) { return t.state.armed; },
                                [&] {
                                    if (link.command_status(um::CommandKind::Arm).state !=
                                        um::CommandState::Pending) {
                                        static_cast<void>(link.arm());
                                    }
                                });
    if (!report("4 arm -> armed", armed)) {
        return 1;
    }

    // ---- step 5: takeoff ----------------------------------------------------------------
    run.set_target(um::kNaN, um::kNaN, opt.alt_m, um::kNaN);
    const bool took_off =
        link.takeoff(opt.alt_m) && run.wait_ack(um::CommandKind::Takeoff, "takeoff ack") &&
        run.wait("climb to altitude", 30.0, [&](const um::Telemetry& t) {
            return t.local_position.up >= (opt.alt_m - kPosTolM);
        });
    if (!report("5 takeoff -> at altitude", took_off)) {
        return abort_and_land();
    }

    // ---- step 6: the square -------------------------------------------------------------
    // Corners in (east, north); leg i flies corner[i] -> corner[i+1].
    const double s = opt.size_m;
    const std::array<std::array<double, 2>, 5> corner{{
        {0.0, 0.0}, {0.0, s}, {s, s}, {s, 0.0}, {0.0, 0.0}}};
    const std::array<double, 4> leg_yaw{{90.0, 0.0, -90.0, 180.0}};  // N, E, S, W
    const std::array<const char*, 4> leg_name{{"north", "east", "south", "west"}};
    std::array<double, 4> arrival_err{};

    for (std::size_t i = 0U; i < leg_yaw.size(); ++i) {
        const double e0 = corner[i][0];
        const double n0 = corner[i][1];
        const double e1 = corner[i + 1U][0];
        const double n1 = corner[i + 1U][1];
        const double yaw = leg_yaw[i];
        std::printf("# leg %zu (%s): (%.1f, %.1f) -> (%.1f, %.1f), yaw %.0f\n", i + 1U,
                    leg_name[i], e0, n0, e1, n1, yaw);

        // Turn in place at the current corner to face the direction of travel.
        run.set_target(e0, n0, opt.alt_m, yaw);
        auto send_turn = [&] { static_cast<void>(link.goto_local(e0, n0, opt.alt_m, yaw)); };
        send_turn();
        const bool turned = run.wait("yaw on heading", 15.0,
                                     [&](const um::Telemetry& t) {
                                         return std::fabs(yaw_error_deg(t.local_position.yaw_deg,
                                                                        yaw)) < kYawTolDeg;
                                     },
                                     send_turn);

        // Fly to the next corner, keeping the heading.
        bool arrived = false;
        if (turned) {
            run.set_target(e1, n1, opt.alt_m, yaw);
            auto send_move = [&] { static_cast<void>(link.goto_local(e1, n1, opt.alt_m, yaw)); };
            send_move();
            arrived = run.wait("arrive at corner", 30.0,
                               [&](const um::Telemetry& t) {
                                   return (horiz_dist(t, e1, n1) < kPosTolM) &&
                                          (std::fabs(t.local_position.up - opt.alt_m) < kPosTolM) &&
                                          (horiz_speed(t) < kSpeedTolMps);
                               },
                               send_move);
            arrival_err[i] = horiz_dist(link.get_telemetry(), e1, n1);
        }

        char step[64];
        std::snprintf(step, sizeof(step), "6.%zu leg %s (turn + move)", i + 1U, leg_name[i]);
        if (!report(step, turned && arrived)) {
            return abort_and_land();
        }
    }

    // ---- step 7: land at the origin ----------------------------------------------------
    run.set_target(0.0, 0.0, 0.0, um::kNaN);
    const bool landed =
        link.land() && run.wait_ack(um::CommandKind::Land, "land ack") &&
        run.wait("on the ground and disarmed", 60.0, [](const um::Telemetry& t) {
            return !t.state.in_air && !t.state.armed;
        });
    const um::Telemetry final_t = link.get_telemetry();
    const double land_err = horiz_dist(final_t, 0.0, 0.0);
    report("7 land -> landed and disarmed", landed);

    // ---- summary ----------------------------------------------------------------------
    std::printf("\n==== summary ====\n");
    for (std::size_t i = 0U; i < arrival_err.size(); ++i) {
        std::printf("corner %zu (%s leg end): arrival error %.2f m\n", i + 1U, leg_name[i],
                    arrival_err[i]);
    }
    std::printf("landing point: e=%.2f n=%.2f, %.2f m from origin\n", final_t.local_position.east,
                final_t.local_position.north, land_err);
    std::printf("result: %s (%d failed step%s)\n", (g_failures == 0) ? "PASS" : "FAIL", g_failures,
                (g_failures == 1) ? "" : "s");
    return (g_failures == 0) ? 0 : 1;
}
