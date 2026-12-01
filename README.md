# udl_rta

A **flight-command broker with configurable run-time assurance**, sitting between
untrusted controllers (SLAM, visual servoing, person following, learned policies) and
ArduPilot.

Experiments publish an ENU velocity on a ROS 2 topic; udl_rta is the only MAVLink writer
of flight commands to the autopilot. How much safety filtering is applied to that command
is a configuration knob, not a precondition for the service running — so the platform is
useful on day one and the assurance layers are added incrementally.

The assurance design follows the Simplex / ASIF run-time-assurance literature; see
[docs/design.md](docs/design.md) for the architecture and
[docs/REQUIREMENTS.md](docs/REQUIREMENTS.md) for the requirement set.

> **Status: early. Nothing here has flown.**
> `mavlink/` (FcLink and its codec, transport, time sync) is implemented and unit-tested
> but **has never been run against a live link**. `core/` and `app/` are empty. Both
> design documents are DRAFT and not baselined — see the decisions table at the top of
> [docs/todo.md](docs/todo.md).

## Architecture in one screen

```
  experiments (untrusted)  ──cmd_vel──►  ┌──────────────┐
                           ◄──state────  │   udl_rta    │  ──MAVLink──►  ArduPilot
                                         └──────────────┘                (own failsafes,
                                                                          Lua watchdog)
                                                                              ▲
                                                                         RC pilot
```

Inside the core, four layers with precedence running downward:

| | Layer | Question it answers |
|---|---|---|
| L1 | Validity | May I trust my inputs? |
| L2 | Authority | Am I permitted to act right now? |
| L3 | Invariance | What is the safest command closest to the ask? |
| L4 | Fallback | What if the above fail? |

L1 validates telemetry freshness (against the autopilot's own sample clock, via TIMESYNC),
ranges and estimate quality. L2 holds the interlocks — armed, airborne, mode ownership,
foreign commanders — and is what makes an RC takeover authoritative. L3 clamps the request
to what is realisable and then applies a control-barrier-function geofence that modifies
the command minimally. L4 is the model-error backstop: a tighter monitor, a latch, and a
BRAKE → LAND recovery ladder.

## Assurance levels

One binary, one code path, selected at startup:

| level | L1 | L2 | clamp | ASIF geofence | L4 | mode commands |
|---|---|---|---|---|---|---|
| `broker` | report | gate | — | — | — | none |
| `limits` | report | gate | ✓ | — | — | none |
| `fence`  | gate | gate | ✓ | ✓ | — | none |
| `full`   | gate | gate | ✓ | ✓ | ✓ | BRAKE / LAND |

Below `full`, udl_rta sends no mode commands at all, so it structurally cannot contest a
pilot takeover — the RC pilot is the backup controller.

Contingency management (return-to-home on low battery, land on lost link, GPS-loss
fallbacks) is deliberately **not** in udl_rta. That is ArduPilot's job, and its fence and
failsafes stay enabled and configured wider than udl_rta's.

## Layout

```
core/          pure step function: no I/O, no threads, no MAVLink  (not yet written)
mavlink/       FcLink: transport, codec, acks/retries, TIMESYNC    (implemented)
app/           the udl_rta process                                 (not yet written)
tests/         unit tests + live tools against SITL
cmake/         UdlRtaFlags.cmake — strict warning and test presets
config/        vehicle / SITL parameter files
sim/           simulation scratch
third_party/   vendored MAVLink v2.0 headers (see VERSION.md for provenance)
docs/          design, requirements, todo, ADRs
```

Dependency direction is strictly `app → mavlink → core`, and `core` depends on nothing.
Tests link only the library under test, so a core test can never pick up a MAVLink
dependency by accident.

## Build

Requires CMake ≥ 3.22, a C++17 compiler, and GoogleTest.

```sh
cmake -S . -B build
cmake --build build -j
ctest --test-dir build --output-on-failure
```

Options:

| option | default | purpose |
|---|---|---|
| `UDL_RTA_BUILD_TESTS` | `ON` | build unit tests |
| `UDL_RTA_SANITIZE` | `OFF` | AddressSanitizer + UBSan (STD-010) |
| `UDL_RTA_COVERAGE` | `OFF` | branch / condition coverage (STD-011) |

```sh
cmake -S . -B build-asan -DUDL_RTA_SANITIZE=ON && cmake --build build-asan -j
```

## Live tools

Two tools are built but **not** registered with ctest, because they need a running SITL
(or a real autopilot) on MAVLink TCP port 5762:

```sh
./build/tests/telemetry_monitor --hz 2          # telemetry display + freshness/rate check
./build/tests/square_flight --size 5 --alt 3    # takeoff, 5 m square, land at origin
```

`telemetry_monitor` prints a summary on exit covering link status, clock sync offset and
RTT, the true age of telemetry versus its receive age, and measured versus requested
message rates — which is the evidence needed to close out the FcLink live-verification
work in [docs/todo.md](docs/todo.md).

Both default to `127.0.0.1:5762` and accept `--host` / `--port`.

## Conventions

- **Frames and units.** ENU (world) and RFU (body), SI, yaw CCW-positive from East,
  matching the ardupilot_autonomy MAVROS adapter. NED↔ENU conversion happens only in the
  MAVLink codec — nowhere else.
- **Coding standard.** C++17 under a documented MISRA C++:2023 subset: no heap after
  startup, no exceptions, no RTTI, no recursion, fixed-bound loops, and
  `-Wall -Wextra -Werror -Wconversion -Wsign-conversion -Wshadow -Wdouble-promotion`.
  The claim is "MISRA-guided", not "MISRA-compliant"; deviations are recorded in
  `docs/DEVIATIONS.md`. See STD-001..013 in the requirements.
- **Traceability.** Every function and test cites the requirement IDs it implements or
  verifies (STD-012).
- **Nothing blocks.** No sleeps, in-line retries or convergence loops in the control path;
  every delay is a state machine with an absolute deadline.

## Documentation

| | |
|---|---|
| [docs/design.md](docs/design.md) | architecture, block diagram, the four layers, the CBF geofence, timing rules |
| [docs/REQUIREMENTS.md](docs/REQUIREMENTS.md) | requirement set (DRAFT 0.2, not baselined) |
| [docs/todo.md](docs/todo.md) | build order, and the decisions that must be taken before baselining |
| [docs/adr/](docs/adr/) | architecture decision records |

## Target

ArduCopter V4.7.0-dev — SITL first, then hardware.
