# udl_rta — TODO

Ordered by the build order in [design.md](design.md): get a reliable boot service and a
stable experiment interface first; assurance layers are incremental on top.

Goal of steps 1–4: a rapid-deployment platform for experiments (SLAM, visual servo) with
the RC pilot as the backup controller. Steps 5+ add assurance when wanted.

---

## Decisions to take

Open items that need an owner decision or a measurement before the work they block can be
finished. `DECIDE` = a judgement call; `MEASURE` = answerable from SITL or hardware.
Rationale for each is in [design.md](design.md) §11; the requirement text is in
[REQUIREMENTS.md](REQUIREMENTS.md).

| ID | Question | Options / candidate | Blocks | Type | Req |
|---|---|---|---|---|---|
| **D1** | Invalid state: trigger recovery, or inhibit and release authority? | Candidate: emit `None` + release, leave contingency to ArduPilot (innocuity argument, Auto GCAS precedent) | Step 5, Step 6 | DECIDE | INP-005 |
| **D2** | Battery / invalid-state recovery ends in LAND or RTL? | LAND (simpler, no nav dependency) vs RTL (needs valid state) | Step 6 | DECIDE | REC-004 |
| **D3** | Operator reclaim mechanism — which message, from which source? | RC channel / GCS command / both. Must be unreachable by the primary | Step 3, Step 6 | DECIDE | SWI-002 |
| **D4** | Fence shape for v1 | Proposed: single convex polygon + altitude band | Step 6 | DECIDE | ASF-004, MON-002 |
| **D5** | Timebase of `PrimaryRequest.stamp` relative to the local monotonic clock | Require shared host clock, or carry an offset | Step 4 | DECIDE | REQ-002 |
| **D6** | External-nav estimates: relay through udl_rta, or let the VIO node write MAVLink directly? | Relay preserves SYS-001 and gives one place to sanity-check; direct write adds a second writer | Degraded nav | DECIDE | LNK-005, SYS-001 |
| **D7** | Which `EK3_SRC*` configuration does v1 target on 4.7.0-dev? | Confirm parameter names and values against the target version, do not assume | Degraded nav | MEASURE | — |
| **D8** | What does ArduPilot do in GUIDED when velocity setpoints stop arriving? | Determines whether `None` is safe airborne, or must become an explicit hold | Step 3, Step 4 | MEASURE | REQ-003 |
| **D9** | Does the off-board fuser share an IMU with EKF3? | Double-fusing correlated IMU error yields an over-confident covariance, and margins are scaled by it | Degraded nav | DECIDE | ASF-006 |
| **D10** | Brake model `a_brake`, latency `L`, and every other `[bracketed]` value | Derive from SITL with the source recorded | Step 6 | MEASURE | MON-005 |
| **D11** | Does the target toolchain support `-fcondition-coverage` (GCC 14+)? | If not, MC/DC coverage needs another route | Tooling | MEASURE | STD-011 |

D8 and D10 are worth doing early — both are cheap SITL measurements that several
requirements are currently written around in brackets.

---

## Step 1 — Service skeleton (the "always up" part)

1. **systemd unit + watchdog.** `Restart=always`, `WatchdogSec`, `sd_notify(WATCHDOG=1)`
   once per tick. No hard dependency on the FC being present. (OPS-001, OPS-003)
2. **Monotonic clock everywhere.** All deadlines on the monotonic clock; wall clock only
   for log timestamps. The companion has no RTC, so the wall clock jumps when NTP or GPS
   sets the time and every pre-jump deadline breaks. (SYS-007)
3. **Start without the FC.** Non-blocking `connect()` with `EINPROGRESS` driven by a
   connection FSM; retry forever; never exit. On a companion this is the normal boot
   ordering, not an edge case. (OPS-002)
4. **Singleton lock.** Exclusive `flock` at startup, refuse to run if held — otherwise an
   interactive debug run and the boot service contend for the link. (OPS-005)
5. **Bounded logging.** Fixed-size POD records into a preallocated lock-free ring, drained
   off the control path; rotation and a size cap. Decide and record the `fsync` policy,
   since vehicles get hard-powered-off. (LOG-001, OPS-006)
6. **Never exit on error**, and start with no configuration present (fall back to `broker`
   and log it). (OPS-004, LVL-005)

## Step 2 — FcLink live verification

7. **Live verification against SITL.** FcLink has not yet been run on a real link:
   autopilot discovery, rate-request acks, measured rates, command acks. This now gates
   everything downstream, so it moves to the front.
8. **Untested paths:** lost ack → retry → TimedOut, corrupted bytes (parse_errors),
   reconnect after a dropped connection. Cannot be forced on demand in SITL — consider a
   fault-injection shim.
9. **TIMESYNC (LNK-003)** done in FcLink (`link_status().time_synced/fc_offset_us/rtt_us`,
   `fc_to_local_us()`); unit-tested, not yet checked live. The core must still gate state
   validity on `time_synced` and compute all freshness from FC sample time (INP-001).
10. **Non-blocking I/O audit.** Bounded per-tick drain, bounded latest-wins TX queue,
    `EWOULDBLOCK` counted not retried. (LNK-006)

## Step 3 — L2 authority, and the test that matters

11. **Interlock FSM.** armed / airborne / mode owned / landing in progress / foreign
    commander / reclaim held. Active at every level. (OWN-001..004, LVL-003)
12. **No mode commands below `full`.** (OWN-003)
13. **RC-takeover bench test.** Stream velocity, flip the RC mode switch mid-command,
    confirm udl_rta stops within one tick and logs the external mode change. Under the
    current plan this is the single most important test in the project — the whole safety
    story is "the pilot takes over", and this is what verifies it.
14. **[D8 — MEASURE] GUIDED setpoint timeout.** Measure what ArduPilot does when setpoints
    stop arriving. `None` is only safe if it degrades safely. Record as an assumption;
    REQ-003 depends on the answer.
15. **[D3 — DECIDE] Operator reclaim mechanism** — L2 holds the reclaim state, so the
    message and source must be settled before the interlock FSM is finished.

## Step 4 — ROS 2 / DDS primary interface

16. **Three topics:** `/udl_rta/cmd_vel` (in), `/udl_rta/state`, `/udl_rta/status` (out).
17. **Single-slot latest-wins mailbox**, `try_lock`-or-reuse-last. The core must never block
    on the DDS executor. (REQ-004)
18. **Client churn is normal** — no session state in udl_rta. (OPS-007)
19. **[D5 — DECIDE] Request timebase** — define `PrimaryRequest.stamp` relative to the local
    monotonic clock, or REQ-002's future-dated test is untestable.

## Step 5 — L1 as report-only

20. **Input manager**: freshness from FC sample time, finiteness, ranges, EKF flags,
    σ_pos / σ_vel, jump detection, altitude datum. (INP-001..009)
21. Publish everything; gate nothing until `fence`. (INP-009)
22. **[D1 — DECIDE] Invalid state behaviour** — recover vs inhibit. Determines whether L1's
    invalid path reaches L4 at all.

## Step 6 — L3, then L4

23. **Admissibility clamp** (`limits` level). (ASF-001)
24. **[D10 — MEASURE] Brake model and latency** from SITL, source recorded. (MON-005)
25. **[D4 — DECIDE] v1 fence shape** before the ASIF is written. (ASF-004, MON-002)
26. **ASIF / CBF geofence** (`fence` level): half-space velocity projection, α choice,
    uncertainty-inflated margins. (ASF-004..006)
27. **[D2 — DECIDE] LAND vs RTL** for the end of the recovery ladder. (REC-004)
28. **Monitor, latch, recovery FSM** (`full` level). (MON-*, SWI-*, REC-*)

---

## Single writer / no bypass (SYS-001)

ArduPilot accepts commands from every MAVLink link, so owning tcp 5762 is not enough on its
own. Done so far: `start_all.sh --start --mavlink` no longer starts MAVROS. Item 4 above
(`flock`) is part of this; the rest:

29. **Remove MAVProxy's UDP output in `--mavlink` mode.** sim_vehicle's MAVProxy forwards to
    udp 127.0.0.1:14550, and that link is two-way: any client sending to it (MAVROS, QGC, a
    script) can command the vehicle. Add `--no-extra-ports` to the sim_vehicle line in
    `--mavlink` mode. The MAVProxy console stays as the human GCS (authority above the RTA).
    If QGC is wanted for viewing, record it as a deliberate exception.
30. **Close unused SITL serial ports via a udl_rta param file.** SERIAL2 (tcp 5763) is open
    to anyone. Set `SERIAL2_PROTOCOL = -1` (and any other unused SERIALn) in a param file
    under `config/`, loaded by SITL.
31. **Detect other commanders (FcLink).** ArduPilot forwards other links' HEARTBEATs onto
    ours. Flag any foreign HEARTBEAT that is not the GCS (e.g. MAVROS sysid 200) in
    LinkStatus / stats, and feed it to the L2 interlocks. (OWN-004)
32. **SITL accept-backlog takeover.** SITL serves one TCP client per port, but its listen
    backlog is 5: a second client's connect() succeeds silently, and is accepted when the
    first client drops, quietly taking over the port. Covered in practice by items 4, 29 and
    30; FcLink already treats a silent link as not OK (no HEARTBEAT).
33. **Hardware: exclusive serial access.** Linux lets several processes open the same tty.
    SerialTransport must take exclusive access (`ioctl(TIOCEXCL)` or `flock`). On the
    vehicle the companion UART goes only to TELEM2, so wiring is the final guarantee.

## Degraded navigation (when indoor / GPS-denied work starts)

34. **[D6 — DECIDE] External-nav relay** through FcLink (`send_vision_estimate()`) vs a
    direct write by the VIO node. `ODOMETRY` preferred over `VISION_POSITION_ESTIMATE` for
    its covariance and `reset_counter`. (LNK-005)
35. **[D7 — MEASURE] `EK3_SRC*` configuration** for external nav on 4.7.0-dev — confirm
    parameter names and values against the target version rather than assuming.
36. **[D9 — DECIDE] Avoid double-fusing the IMU** between an off-board fuser and EKF3;
    over-confident covariance is the worst failure mode, since margins are scaled by it.
37. **Divergence check** between the off-board estimate and the autopilot's, as a cheap L2
    interlock input.

## Docs / standards

38. `docs/DEVIATIONS.md` (required by STD-001, does not yet exist):
    - `reinterpret_cast<sockaddr*>` in TcpTransport (POSIX sockets API)
    - MAVLink headers: packed structs / type punning (STD-006)
    - c_library `_encode()` uses its global channel-0 status for TX sequence numbers
      (single FcLink instance)
    - telemetry field names follow the MAVROS adapter (`east`, `north`), not unit-suffixed
      names (STD-008)
39. Tooling: install clang-tidy (STD-009); **[D11 — MEASURE]** GCC 14+ for MC/DC (STD-011).
40. Baseline REQUIREMENTS.md once the **Decisions to take** table above is cleared —
    every `[bracketed]` value resolved and every `[DECISION]` tag removed.

## FcLink — TBD (deferred, not needed now)

Writable today without a live link, but deliberately left until the phase that needs
them. Listed here so they are not mistaken for oversights. Only item 41 is needed
before the core (it feeds the L2 interlocks in Step 3); 42–44 belong to later phases.

41. **TBD — OWN-004 foreign HEARTBEAT detection.** `from_autopilot()` in
    [fc_link.cpp](../mavlink/src/fc_link.cpp) drops other systems' traffic silently,
    with no counter and nothing in `LinkStatus`. Needs a flag and a count, fed to the
    L2 interlocks. Same ground as item 31. (OWN-004)
42. **TBD — LNK-005 `send_vision_estimate()`.** Does not exist; blocks the GPS-denied
    path. `ODOMETRY` preferred over `VISION_POSITION_ESTIMATE` for its covariance and
    `reset_counter`. Gated on D6. See item 34. (LNK-005)
43. **TBD — SerialTransport.** Only `TcpTransport` exists, so there is no path to real
    hardware, and no `TIOCEXCL` / `flock` exclusive open. See item 33. (SYS-001)
44. **TBD — `tests/mavlink/test_fc_link.cpp`.** FcLink is the only module with no unit
    test: ack matching, the retry FSM and `reset_session()` are covered by nothing.
    A fake `Transport` is the only way to reach the paths SITL cannot force on demand
    (retry exhaustion → `TimedOut`, bad CRC → `parse_errors`, sequence gaps). The fake
    has been declined twice in favour of live testing; recorded, not re-argued.
    Related: item 8.

**Closed, for the record:** STATUSTEXT stays latest-only — no queue. The `TimedOut`
defect (a full TX ring could retry forever because `attempts` only counted successful
queues) is fixed in `send_slot()`.
