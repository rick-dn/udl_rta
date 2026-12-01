# udl_rta — Requirements

> **STATUS: DRAFT — FOR REVIEW. Not baselined.**
> Nothing here is approved. Values in `[brackets]` are placeholder parameters to be
> tuned in SITL; items tagged **[DECISION]** need an owner decision before baselining.

- Version: 0.2 (draft)
- Date: 2026-12-01
- Scope: `core/` (udl_rta_core), `mavlink/` (udl_rta_mavlink), `app/` (udl_rta process)
- Target: ArduCopter V4.7.0-dev (SITL first, then hardware)

Changes in 0.2: assurance levels (LVL) and operational requirements (OPS) added;
non-blocking requirement SYS-006 added; INP-004 rewritten in terms of estimate quality
rather than sensor identity; ASF split between admissibility clamping and the ASIF;
REQ-003, MON-002/003 and LOG-001 revised. See [design.md](design.md) for rationale.

## Conventions

- "shall" = mandatory requirement.
- Each requirement has a unique ID. Code and tests cite the IDs they implement or verify (STD-012).
- Review state per requirement: all are `DRAFT` until this document is baselined.
- Requirements apply at all assurance levels unless the LVL table says otherwise.

---

## SYS — System and architecture

| ID | Requirement |
|---|---|
| SYS-001 | udl_rta shall be the only MAVLink writer of flight commands to the autopilot. |
| SYS-002 | The core shall be a pure step function (state + request in, command + status out) with no I/O, threads, or MAVLink dependency. |
| SYS-003 | The core shall execute at a fixed rate [50 Hz] and detect tick overruns. Scheduling shall use absolute deadlines; on overrun the loop shall skip to the next period rather than catch up. Persistent overrun [k ticks in a window] shall be treated as a monitor input. |
| SYS-004 | The core shall use no heap allocation after startup, no exceptions, no recursion, and fixed-bound loops only. |
| SYS-005 | All positions and velocities shall be expressed in ENU (world) and RFU (body), SI units, yaw CCW-positive from East — matching the ardupilot_autonomy MAVROS adapter. NED↔ENU conversion shall occur only in the MAVLink codec. No implicit frame conversion elsewhere. |
| SYS-006 | *(new)* No core block shall block, sleep, retry in-line, or iterate to convergence. All multi-tick behaviour shall be expressed as an explicit state machine advanced once per `step()` call, with timeouts as absolute deadlines computed from `now`. All state machines shall be total (every state has a timeout transition) and escalation shall be monotone. |
| SYS-007 | *(new)* All timing shall use a monotonic clock. Wall-clock time shall be used only for log timestamps. |

## LVL — Assurance levels

| ID | Requirement |
|---|---|
| LVL-001 | udl_rta shall support assurance levels `broker`, `limits`, `fence`, `full`, selectable at startup, implemented as one binary and one code path. |
| LVL-002 | Level behaviour shall be: `broker` — L1 reports, L2 gates, no clamp, no ASIF, no L4; `limits` — adds the admissibility clamp; `fence` — L1 gates and the ASIF is active; `full` — adds the monitor, latch and recovery. |
| LVL-003 | L2 (authority / interlocks) shall be active at every level and shall not be disabled by configuration. |
| LVL-004 | The active level shall be published in the status interface and written at the head of every log file. |
| LVL-005 | Absence or corruption of configuration shall not prevent startup; udl_rta shall fall back to `broker` and log the fallback. |

## OPS — Operational (boot service)

| ID | Requirement |
|---|---|
| OPS-001 | udl_rta shall run as a system service started at boot, with automatic restart on exit. |
| OPS-002 | udl_rta shall start successfully and remain running when the autopilot is absent or unreachable, and shall connect when it becomes available. Reconnection shall be non-blocking and driven by a connection state machine. |
| OPS-003 | udl_rta shall notify a service watchdog once per tick, so that a hung loop (not only a crashed process) causes a restart. |
| OPS-004 | udl_rta shall not exit on any recoverable error; it shall degrade and log. Only an explicit termination signal shall end the process. |
| OPS-005 | udl_rta shall take an exclusive lock at startup and refuse to run if it is held, so two instances can never run at once. |
| OPS-006 | Logging shall be size-bounded with rotation and shall not be able to exhaust storage. |
| OPS-007 | udl_rta shall hold no state tied to a primary-client session. A primary that crashes, restarts, or is absent shall be a normal condition, not an error. |
| OPS-008 | Status publication shall occur outside the control-critical path; a slow or absent subscriber shall not delay a tick. |
| OPS-009 | The state source in use shall be reported in status and in the log header. |

## LNK — MAVLink link

| ID | Requirement |
|---|---|
| LNK-001 | udl_rta shall send HEARTBEAT at [1 Hz] with sysid = vehicle sysid, compid = 191 (MAV_COMP_ID_ONBOARD_COMPUTER). |
| LNK-002 | On connect, udl_rta shall request the required message rates (MAV_CMD_SET_MESSAGE_INTERVAL) and verify the received rates. |
| LNK-003 | udl_rta shall synchronise its clock with the autopilot (TIMESYNC) before declaring state valid. |
| LNK-004 | udl_rta shall declare the link lost if no autopilot HEARTBEAT is received within [1.5 s]. |
| LNK-005 | *(new)* **[DECISION]** External navigation estimates shall be relayed to the autopilot by udl_rta (preserving SYS-001) after finiteness, rate and jump checks. The relay shall perform no sensor fusion and shall hold no estimator state. |
| LNK-006 | *(new)* All socket operations shall be non-blocking. At most [N] messages shall be drained per tick; the transmit queue shall be bounded with latest-wins replacement for setpoints; a blocked write shall be counted, not retried in-line. |

## INP — State validity (input manager, L1)

| ID | Requirement |
|---|---|
| INP-001 | State shall be invalid if any required message is older than its freshness limit [position 100 ms, EKF 500 ms, battery 1 s]. Age shall be computed from the autopilot's sample time via the TIMESYNC offset, not from message arrival time. |
| INP-002 | State shall be invalid if any value is non-finite or outside its physical range. |
| INP-003 | State shall be invalid if EKF status flags fail or EKF variances exceed [limits]. |
| INP-004 | *(revised)* State shall be invalid if the reported position or velocity uncertainty exceeds [limits], or if no position source is being fused, or if no valid home position is held. The requirement is on estimate **quality**, not on sensor identity. |
| INP-005 | **[DECISION]** Invalid state shall trigger recovery, and no primary request shall be forwarded. *Conflict: the innocuity argument (and Auto GCAS precedent) says a recovery computed from untrustworthy state is itself untrustworthy, and that udl_rta should instead emit `None` and release authority. To be resolved before baselining — see design.md §11.1.* |
| INP-006 | *(new)* The input manager shall detect position-estimate discontinuities — a change between consecutive samples larger than the reported velocity can explain [tolerance], or an incremented estimator reset counter where available — and shall treat the state as invalid for [n] ticks following one. |
| INP-007 | *(new)* The altitude datum shall be identified and checked for continuity; MON-003 shall state which datum it is written against. |
| INP-008 | *(new)* The input manager shall publish position and velocity uncertainty (σ_pos, σ_vel) alongside the state. Assurance levels `fence` and above shall require a state source inside the trust boundary. |
| INP-009 | *(new)* At levels `broker` and `limits` the input manager shall compute and publish all validity results but shall not gate output on them. |

## REQ — Primary requests

| ID | Requirement |
|---|---|
| REQ-001 | A request shall contain ENU velocity, yaw rate, timestamp, and TTL [≤ 200 ms]. |
| REQ-002 | Expired, future-dated, or non-finite requests shall be rejected. **[DECISION]** the timebase of the request timestamp relative to the local monotonic clock must be defined before this is testable. |
| REQ-003 | *(revised)* If no valid request is received within [500 ms], udl_rta shall emit `None` (assert no authority) when not airborne, and [hover / `None`] when airborne pending the GUIDED setpoint-timeout verification. Emitting zero velocity is a command and shall not be used as a substitute for `None`. |
| REQ-004 | *(new)* Requests shall be received through a single-slot, latest-wins mailbox. The control loop shall never block on the primary interface; if the slot cannot be acquired without waiting, the previous value shall be reused. |

## ASF — Command filtering (L3)

| ID | Requirement |
|---|---|
| ASF-001 | *(revised — admissibility, not assurance)* The admissibility clamp shall saturate the request to the configured limits: horizontal speed [5 m/s], climb [2 m/s], descent [1 m/s], yaw rate [45 deg/s]. This guarantees the command is realisable; it does not establish set invariance. |
| ASF-002 | The filter shall report its result (PASS, MODIFIED, INFEASIBLE) and the magnitude of modification. |
| ASF-003 | An INFEASIBLE result shall trigger recovery. Any future iterative solver shall have a hard iteration cap, and non-convergence within that cap shall be reported as INFEASIBLE. There shall be no unbounded convergence loop in the tick. |
| ASF-004 | *(new)* At levels `fence` and above, the filter shall enforce a control barrier condition for each geofence face and for the altitude band: the component of commanded velocity along the outward normal shall not exceed α(h), where h is the remaining margin and α is an extended class-κ∞ function. |
| ASF-005 | *(new)* The filter shall be minimally invasive: when a barrier constraint is violated, only the excess component along the constrained direction shall be removed; the tangential command shall be preserved. |
| ASF-006 | *(new)* h shall be evaluated on the worst case over the reported state uncertainty: the margin shall be reduced by [k_σ]·σ_pos and the constraint tightened by [k_σ]·σ_vel. |

## MON — Safety monitor (L4)

| ID | Requirement |
|---|---|
| MON-001 | The monitor shall evaluate the filtered command, not the raw request. |
| MON-002 | *(revised)* Predictive geofence: the stopping point after applying the command for one tick plus latency [L] and braking at [a_brake] shall remain inside the fence minus margin [m], with the margin inflated by the reported position uncertainty per ASF-006. |
| MON-003 | *(revised)* Altitude: the predicted stopping altitude shall remain within [floor, ceiling] minus margin, against the datum identified under INP-007, with the margin inflated by the reported uncertainty. |
| MON-004 | Battery: remaining capacity below [reserve %], or voltage below [V] for longer than [t s], shall trigger recovery. *May be implemented as a stub for SITL; see design.md §5 on contingency vs recovery.* |
| MON-005 | Brake-model parameters shall be derived from SITL measurements, with their source recorded. |
| MON-006 | Filter margins shall be larger than monitor margins. |
| MON-007 | *(new)* All monitor checks shall be evaluated unconditionally each tick, with no early exit, and the results combined into a bitmask so that every reason for a violation is logged. |

## SWI — Switch / latch (L4)

| ID | Requirement |
|---|---|
| SWI-001 | Any monitor violation shall latch recovery within one tick. |
| SWI-002 | The latch shall clear only after all checks pass for [5 s] AND an explicit operator reclaim is received. **[DECISION]** reclaim mechanism (message, source). |
| SWI-003 | The primary shall not be able to issue a reclaim. |
| SWI-004 | *(new)* The latch decision shall not depend on recovery progress. The switch shall latch on the monitor result alone. |

## REC — Recovery (L4)

| ID | Requirement |
|---|---|
| REC-001 | Recovery shall use autopilot modes: BRAKE, escalating to LAND. |
| REC-002 | A mode change shall be considered complete only when COMMAND_ACK reports ACCEPTED and HEARTBEAT reports the new mode. |
| REC-003 | Recovery shall escalate if a mode is not confirmed within [1 s] or no progress (stopped / descending) is observed within [t]. |
| REC-004 | Battery or invalid-state recovery shall go directly to LAND (or RTL if state is valid). **[DECISION]** LAND vs RTL. |
| REC-005 | *(new)* Recovery shall emit an output on every tick in every phase; no phase shall produce no output. Phase commands shall be idempotent and re-sent on a bounded retry schedule. |

## OWN — Mode ownership (L2)

| ID | Requirement |
|---|---|
| OWN-001 | udl_rta shall command only while the autopilot is in a mode udl_rta itself set. |
| OWN-002 | On an external mode change (RC or GCS), udl_rta shall stop commanding, log the event, and wait for operator reclaim. |
| OWN-003 | *(new)* Below assurance level `full`, udl_rta shall not send mode commands of any kind. At those levels the RC pilot is the backup controller and shall be able to take control without contest. |
| OWN-004 | *(new)* A foreign HEARTBEAT that is not the recognised GCS shall be reported as "another commander present" to the interlock logic and the logs. |

## IND — Independence

| ID | Requirement |
|---|---|
| IND-001 | If udl_rta's heartbeat is lost for [2 s] while in GUIDED, an autopilot Lua script shall command BRAKE then LAND. |
| IND-002 | ArduPilot's own fence and failsafes shall remain enabled, configured outside udl_rta's fence. Contingency management — return-to-home or land on low battery, lost link, or loss of navigation — is ArduPilot's responsibility and shall not be implemented in udl_rta. |

## LOG — Logging

| ID | Requirement |
|---|---|
| LOG-001 | *(revised)* Every tick shall log state, request, filtered command, monitor result, switch state, and command sent, as a fixed-size record written into a preallocated lock-free buffer. No allocation, formatting, locking or file I/O shall occur on the control path. A full buffer shall drop records and increment a counter rather than block. |

## STD — Coding standard (applies to `core/` and `mavlink/`)

| ID | Requirement |
|---|---|
| STD-001 | C++17, following a documented MISRA C++:2023 subset. Every deviation is recorded in `docs/DEVIATIONS.md` with rationale. Claim is "MISRA-guided", not "MISRA-compliant". |
| STD-002 | Compile with `-Wall -Wextra -Werror -Wconversion -Wsign-conversion -Wshadow -Wdouble-promotion -pedantic`. Third-party headers included as system headers only. |
| STD-003 | No heap after startup, no exceptions (`-fno-exceptions`), no RTTI (`-fno-rtti`), no recursion. No `std::vector` / `std::string` / `std::map` in the loop; use fixed-size `std::array`. |
| STD-004 | Every loop shall have a fixed maximum iteration count. |
| STD-005 | No undefined behaviour, no implicit narrowing. All floating-point inputs checked for finiteness before use. |
| STD-006 | No raw pointer arithmetic, no `goto`, no type-punning unions (MAVLink headers excepted, as a recorded deviation). |
| STD-007 | Errors reported by return value or status enum. No silent failures; all return values checked. |
| STD-008 | Units in names or types (e.g. `vel_n_mps`, `alt_m`); frames explicit (e.g. `_enu`, `_rfu`). |
| STD-009 | clang-tidy (bugprone, cert, cppcoreguidelines, hicpp, misc, performance) and cppcheck (MISRA addon where applicable) pass with no warnings. |
| STD-010 | Test builds pass under AddressSanitizer and UndefinedBehaviorSanitizer. |
| STD-011 | 100% branch coverage of `core/`; MC/DC for switch, latch and monitor decisions (GCC 14+ `-fcondition-coverage`). |
| STD-012 | Every function and test cites the requirement IDs it implements or verifies. |
| STD-013 | No new dependency in `core/` or `mavlink/` without an ADR in `docs/adr/`. |

---

## Open items for review

1. **[DECISION] INP-005** — invalid state: trigger recovery, or inhibit and release authority? See design.md §11.1.
2. **[DECISION] REC-004** — LAND vs RTL for battery / invalid-state recovery.
3. **[DECISION] SWI-002** — reclaim mechanism: which message, from which source.
4. **[DECISION]** Fence shape for v1 (proposed: single convex polygon + altitude band).
5. **[DECISION] REQ-002** — timebase of the primary request timestamp relative to the local monotonic clock.
6. **[DECISION] LNK-005** — external-nav relay through udl_rta vs direct write, against SYS-001; and the target `EK3_SRC*` configuration on 4.7.0-dev.
7. **[DECISION]** IMU sharing between an off-board fuser and EKF3 (double-fusion / over-confident covariance).
8. **[VERIFY]** GUIDED setpoint timeout and behaviour — REQ-003 depends on it.
9. All `[bracketed]` values: placeholders pending SITL measurement (MON-005).
10. STD-011: confirm GCC version on the target supports `-fcondition-coverage`.
