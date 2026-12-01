# udl_rta — Design

Status: DRAFT, for review. Requirement IDs refer to [REQUIREMENTS.md](REQUIREMENTS.md).
Version 0.2 — 2026-12-01.

## 1. What udl_rta is

udl_rta is a **flight-command broker that runs at boot on the companion computer and
is always available**, with Run-Time Assurance (Simplex / ASIF) as a *configurable
policy layer* on top — not a precondition for it running.

Two things are deliberately separated:

- **The service.** Always up, sole MAVLink writer of flight commands, stable ROS 2
  interface, predictable degradation. Experiments (SLAM, visual servo, person
  follower, ArUco lander) publish an ENU velocity and read a state; none of them
  touch MAVLink. This is what makes experiments cheap to deploy.
- **The policy.** How much assurance is applied to that command, from none to a
  latched Simplex RTA with a predictive geofence and an automatic recovery ladder.

This split is not a compromise on the assurance design. Selectable protection levels
and an explicit off switch are documented RTA practice: Auto GCAS ships pilot-selectable
"norm" and "min" modes, and the ability to turn the system off is cited as a key factor
in operator trust (Hobbs et al., §"Variable Risk Tolerance and an 'Off Switch'").

Below the `full` level the **RC pilot is the backup controller**. udl_rta does not send
mode commands, so it structurally cannot contest a pilot takeover.

## 2. Assurance levels

Same binary, same code path, one configuration knob (LVL-001..005).

| level | L1 validity | L2 authority | clamp | ASIF | L4 | mode cmds | trusted state required |
|---|---|---|---|---|---|---|---|
| `broker` | report only | gate | — | — | — | none | no |
| `limits` | report only | gate | ✓ | — | — | none | no |
| `fence`  | gate | gate | ✓ | ✓ | — | none | **yes** |
| `full`   | gate | gate | ✓ | ✓ | ✓ | BRAKE / LAND | **yes** |

The active level is published in `/udl_rta/status` and written at the head of every log
file (LVL-004). Six months from now, "was the fence on for that flight?" must be
answerable from the log, not from memory.

## 3. Block diagram

```
                              UNTRUSTED — experiments
        ┌──────────────────────────────────────────────────────────────┐
        │ PRIMARY   SLAM · visual servo · person follower · ArUco       │
        │ may crash, restart or be absent — all normal                  │
        └──────────┬────────────────────────────────────▲──────────────┘
                   │ /udl_rta/cmd_vel                   │ /udl_rta/state
                   │ ENU vel, yaw rate, stamp, TTL      │ /udl_rta/status
 ══════════════════╪════════════════════════════════════╪═══ trust boundary ═══
                   ▼                                    │
        ┌──────────────────────────────────────────────────────────────┐
        │ PRIMARY INTERFACE — ROS 2 / DDS                               │
        │ own executor thread; may block or die. The core never waits.  │
        │ single-slot mailbox, latest-wins, try_lock-or-reuse-last      │
        └──────────┬────────────────────────────────────▲──────────────┘
                   │ PrimaryRequest (raw copy)          │ status
┌─ CORE  core.step(now, telemetry, request, reclaim) ────┼─────────────────────┐
│                  │                                     │               ▲     │
│  ┌───────────────┼─────────────────────────────────────┼───────────┐   │     │
│  │ L1 VALIDITY — input manager                      [all levels]   │◄──┼─ Telemetry
│  │   recency from FC sample time via TIMESYNC (not local clock)    │   │     │
│  │   finiteness · ranges · EKF flags · σ_pos, σ_vel                │   │     │
│  │   jump detection · altitude datum · ≥1 position source fused    │   │     │
│  │   gates at `fence`+ · REPORTS ONLY at `broker` / `limits`       │   │     │
│  └───────────────┬─────────────────────────────────────┬───────────┘   │     │
│                  │ VehicleState + (σ_p, σ_v)   invalid │               │     │
│                  ▼                                     ▼               │     │
│  ┌──────────────────────────────────────────────┐  ┌─────────┐         │     │
│  │ L2 AUTHORITY — interlock FSM     [ALL LEVELS]│  │ INHIBIT │         │     │
│  │   armed? airborne? mode owned by udl_rta?    │─►│  RAIL   │         │     │
│  │   landing? foreign commander? reclaim held?  │no│         │         │     │
│  │   ** this is what makes RC takeover work **  │  │         │         │     │
│  └───────────────┬──────────────────────────────┘  │         │         │     │
│                  │ may_command                     │         │         │     │
│                  ▼                                 │         │         │     │
│  ┌──────────────────────────────────────────────┐  │         │         │     │
│  │ L3 INVARIANCE                                │  │         │         │     │
│  │  3a request check  TTL / future / NaN  [all] │  │         │         │     │
│  │  3b admissibility clamp  v, climb, yaw       │  │         │         │     │
│  │                             [limits and up]  │◄─┼─────────┼── VehicleState
│  │  3c ASIF (CBF)                 [fence, full] │  │         │         │     │
│  │      n̂·v ≤ α(h − k_σ σ_p) − k_σ σ_v          │  │         │         │     │
│  │      v_act = v_des − max(0, excess)·n̂        │  │         │         │     │
│  │      slides along fence, tangential untouched│  │         │         │     │
│  └───────────────┬──────────────────┬───────────┘  │         │         │     │
│                  │ filtered cmd     │ INFEASIBLE   │         │         │     │
│                  ▼                  ▼              │         │         │     │
│  ┌──────────────────────────────────────────────┐  │         │         │     │
│  │ L4 FALLBACK — model-error backstop   [full]  │  │         │         │     │
│  │  4a monitor   checks FILTERED cmd, tighter m │◄─┼─────────┼── VehicleState
│  │  4b switch/latch   1 tick to latch           │◄─┼─────────┼── reclaim
│  │  4c recovery FSM   BRAKE→LAND, deadlines     │  │         │         │     │
│  │      total · monotone · idempotent resend    │  │         │         │     │
│  └───────────────┬──────────────────────────────┘  └────┬────┘         │     │
│                  ▼                                      ▼              │     │
│  ┌──────────────────────────────────────────────────────────────┐      │     │
│  │ OUTPUT MUX → CoreOutput                                      │──────┘     │
│  │   None │ Velocity │ ModeCommand (only at `full`)             │  status up │
│  │ + log record every tick → fixed-size POD, lock-free ring     │            │
│  └───────────────────────────┬──────────────────────────────────┘            │
└──────────────────────────────┼───────────────────────────┬──────────────────┘
                               │ command (down)            │ Telemetry +
                               ▼                           │ link_status + reclaim
┌─────────────────────── FcLink ─────────────────────────────┴─────────────────┐
│  set_velocity() / set_mode()          get_telemetry() / link_status()        │
│  send_vision_estimate() (relay)       command_status() / fc_to_local_us()    │
│  non-blocking fds · bounded drain/tick · latest-wins TX · FSM reconnect      │
│  singleton flock · starts and survives with no FC present                    │
└──────────────────────────────┬───────────────────────────────────────────────┘
                               │ MAVLink TCP 5762 — udl_rta is the only writer
                               ▼
        ArduPilot — own fence, EKF & battery failsafes (set wider), Lua watchdog
        contingency management lives HERE: RTL/LAND on battery, lost link, GPS loss
                               ▲
                               │ mode switch — authoritative at every level
                      ┌────────┴────────┐
                      │   RC PILOT      │  the backup controller below `full`
                      └─────────────────┘
```

## 4. The blocks

### L1 — Validity

The input manager turns raw autopilot telemetry into a `VehicleState` that the rest of
the core is entitled to believe, together with an honest statement of how well it is
believed. Freshness is measured against the flight controller's own sample time, mapped
through the TIMESYNC offset — not against the time a message arrived, because a packet
received five milliseconds ago can carry a three-hundred-millisecond-old sample.
Alongside freshness it checks finiteness and physical range on every field, EKF status
flags, that at least one position source is being fused, that the altitude datum is
still the one MON-003 is written against, and that the position estimate has not jumped
further than the reported velocity can explain. Its output is not a boolean but a state
plus an uncertainty pair (σ_pos, σ_vel), because every margin downstream is scaled by it.
L1 comes first because every constraint in L3 and L4 is evaluated on this state: if it is
wrong, everything below it is confidently, silently wrong. At `fence` and `full` an
invalid state inhibits all output; at `broker` and `limits` L1 still computes and
publishes everything, but does not gate.

### L2 — Authority

The interlock FSM decides whether udl_rta is *permitted* to act, which is a separate
question from whether it could compute something safe. It is the condition the literature
calls an interlock: states where it is safe to compute a control solution but unsafe to
engage one. It holds the obvious preconditions — armed, airborne, not mid-landing —
together with mode ownership, whether a foreign commander has been seen on the link, and
whether the operator currently holds a reclaim. L2 sits above L3 rather than beside it
because the precedence runs downward: you reach the safety function only once you are
both entitled to trust your state and permitted to act, mirroring Auto GCAS's ordering of
*do no harm* above *prevent collisions*. **L2 is enabled at every assurance level,
including `broker`.** It is what makes the RC mode switch authoritative, so it is not a
safety feature that can be traded away — it is the mechanism the pilot's takeover
depends on.

### L3 — Invariance

L3 produces the command, in three steps. The request check rejects anything expired,
future-dated or non-finite, so that nothing downstream reasons about a stale or malformed
ask. The admissibility clamp saturates the request to what the airframe and configuration
permit — horizontal speed, climb and descent rate, yaw rate — which guarantees the
command is *realisable*, not that it is safe. The ASIF then enforces safety proper: for
each geofence face and the altitude band it applies the control-barrier condition
n̂·v ≤ α(h), permitting the vehicle to lose margin only at a rate that falls to zero as
the margin does, and when the request violates that condition it subtracts only the
excess outward component. The result is minimally invasive — tangential motion is
untouched, so the vehicle slides along the fence rather than stopping dead. L3 is the only
layer that carries a safety guarantee, and that guarantee holds only under its model of
the vehicle; `h` is computed from the worst case over the state uncertainty, so the usable
volume contracts automatically as the estimate degrades.

### L4 — Fallback

L4 exists for the case L3 cannot cover: the model being wrong. The monitor re-evaluates
the *filtered* command — never the raw request — against margins deliberately tighter
than the ASIF's, as a bitmask with no early exit, so that one tick's log records every
reason for a breach rather than the first one tripped. A violation latches the switch to
RECOVERY within a single tick, and the latch clears only after a sustained clean period
*and* an explicit operator reclaim, which the primary can never issue. Recovery is an
escalation ladder, BRAKE then LAND, expressed as a phase with an absolute deadline and an
idempotent resend rather than a script that waits: every phase has a timeout transition,
escalation never reverses, and no phase can be occupied indefinitely. The important
expectation to set is that **L4 should almost never fire** — frequent activation means the
brake model or the state estimate is wrong, not that the system is working well. It is
also the only layer that sends mode commands, which is why it is disabled below the `full`
assurance level: below `full` the pilot is the backup controller, and a recovery you have
not yet verified is simply one more thing that can take the aircraft.

### Primary interface — ROS 2 / DDS

The interface runs the DDS executor on its own thread and is assumed to be able to block,
stall, flood or die, because it sits on the untrusted side of the boundary alongside the
experiment. The core never waits on it: incoming requests land in a single-slot,
latest-wins mailbox that the tick reads with a try-lock and falls back to the last value,
so an untrusted primary cannot stall the assurance layer by holding a lock. Latest-wins
also means no backlog can accumulate — a queued request would fail its TTL check anyway,
so keeping it would be pure harm. Experiments crashing, restarting or being absent is the
normal case rather than an error: udl_rta holds no state tied to a client session, and no
publisher simply means no requests and therefore no commands. Status is published after
the command is sent, outside the critical path, so a slow subscriber cannot back-pressure
the loop.

### Output mux

The mux emits exactly one of three things each tick and never nothing-by-omission:
`None`, a velocity setpoint, or a mode command. `None` is a first-class outcome meaning
*udl_rta asserts no authority this tick* — it is distinct from commanding zero velocity,
which is still commanding and is wrong on the ground. Mode commands are only reachable at
the `full` assurance level. Every tick also emits a fixed-size POD log record covering
state, request, filtered command, monitor bitmask, switch state and what was sent, written
into a preallocated lock-free ring rather than to a file, so that LOG-001 cannot introduce
a blocking disk write into the control loop.

### FcLink

FcLink owns all MAVLink I/O and is the single writer of flight commands to the autopilot.
Every socket operation is non-blocking and bounded: at most N messages drained per tick, a
bounded TX queue with latest-wins for setpoints, `EWOULDBLOCK` counted rather than
retried, and reconnection driven by a connection FSM rather than a blocking `connect()`.
It must start and stay up when the autopilot is absent, because on a companion computer
that is the normal boot ordering, and it takes an exclusive `flock` at startup so an
interactive run and the boot service can never contend for the link. It also supplies the
TIMESYNC offset that L1's freshness checks depend on, the link status and operator reclaim
that feed L2 and L4, and the external-nav relay described in §7.

### Block / requirement map

| # | Block | Layer | Requirements |
|---|---|---|---|
| 1 | Input manager | L1 validity | INP-001..009, LNK-003 |
| 2 | Interlock FSM | L2 authority | OWN-001..004 |
| 3a | Request check | L3 | REQ-001..004 |
| 3b | Admissibility clamp | L3 | ASF-001 |
| 3c | ASIF (CBF) | L3 | ASF-002..006 |
| 4a | Monitor | L4 | MON-001..007 |
| 4b | Switch / latch | L4 | SWI-001..004 |
| 4c | Recovery FSM | L4 | REC-001..005 |
| — | Output mux | — | LOG-001 |
| — | FcLink | — | LNK-001..006, SYS-001 |

## 5. Where udl_rta sits in the RTA taxonomy

Following Hobbs, Mote, Abate, Coogan & Feron (see §12), RTA approaches are classified on
two independent axes: **Simplex vs ASIF** (how the filter intervenes) and **explicit vs
implicit** (how the safe set is identified).

- **Simplex** switches to a backup controller; zeroth-order, derivative-free, subject to
  chatter. **ASIF** solves a QP that minimally modifies the command; first-order, smooth.
- **Explicit** uses a safe set known offline as `h(x) ≥ 0`. **Implicit** simulates a
  backup-controller trajectory online.

udl_rta today is an **explicit, latched, zeroth-order Simplex** RTA with a
boundary-violation monitor plus buffer. At `fence` and above it becomes an **explicit
ASIF** for the fence and altitude constraints, with the Simplex monitor and latch retained
beneath it as the model-error backstop.

Two consequences worth recording:

- The current ASF-001 velocity limits are **not** an ASIF. They are the hard clamping
  saturation function σ that enforces admissibility (u ∈ U). Clamping guarantees the
  command is realisable; it says nothing about set invariance. Hence the 3b / 3c split.
- **Contingency management is not RTA.** The paper distinguishes *recovery controllers*
  (intervene in an emergency, return authority as soon as possible, do only recovery
  manoeuvres) from *reversionary controllers* (revert to a simpler verified controller to
  complete the mission), and scopes itself to the former. Return-to-home on low battery,
  land on lost link, and GPS-loss fallbacks are reversionary behaviour. They live in
  ArduPilot's own failsafes (IND-002), not in udl_rta.

## 6. The ASIF — control barrier function geofence

### Barrier condition

Define the safe set as the zero-superlevel set of a scalar margin function,
`C_S = {x : h(x) ≥ 0}`. Enforcing invariance only at the boundary (`ḣ ≥ 0` where `h = 0`)
is useless in practice — a surface has no volume, and by the time you reach it you need
infinite deceleration. The control barrier condition relaxes this to something active
everywhere inside:

```
ḣ(x) + α(h(x)) ≥ 0        α extended class-κ∞ : strictly increasing, α(0) = 0
```

In words: **margin may be lost, but the permitted rate of loss falls to zero as the margin
falls to zero.** Since α(0) = 0, the condition collapses to `ḣ ≥ 0` at the boundary, so it
implies the Nagumo condition and the set is forward invariant.

The value of this form is that for control-affine dynamics the condition is
**linear in the control input**, which turns "stay safe for all future time" — a property
of infinite trajectories — into a single inequality evaluated now. No horizon, no
simulation loop.

### Specialisation to a velocity-commanded multirotor

For a fence face `n̂·p ≤ d` (n̂ outward unit normal, ENU) with margin `m`, and treating the
commanded velocity as the control (`ṗ = v`):

```
h(x) = d − n̂·p − m          ⇒   ḣ = −n̂·v     ⇒   barrier condition:   n̂·v ≤ α(h)
```

The outward velocity component may be at most α(remaining margin). Nothing else is
constrained. For a single active face the minimising solution of the QP is closed form:

```
excess = n̂·v_des − α(h)
v_act  = (excess ≤ 0) ? v_des : v_des − excess·n̂     // subtract only the excess
```

This is an orthogonal projection onto the half-space in velocity space: **tangential
velocity is untouched**, so the vehicle slides along the fence at whatever lateral speed
the primary asked for. For a convex polygon fence plus an altitude band, at most two or
three faces are ever active simultaneously, giving a fixed-size active-set solve with a
bounded iteration count — compatible with STD-004 and SYS-006, unlike a general QP solver.

### Choice of α

- `α(h) = k·h` — approach speed proportional to remaining margin. One constant, smooth,
  conservative. **Default for v1.**
- `α(h) = √(2·a_brake·h)` — reproduces the double-integrator viability kernel, which is the
  same curve MON-002's stopping-point test encodes. Maximally permissive, but it sits
  exactly on the kernel boundary with no slack and is not Lipschitz at `h = 0`; use a
  conservative `a_brake` if adopted.

### Margins under state uncertainty

Real estimates are uncertain, so `h` is evaluated on the **worst case over the uncertainty
set**, not the mean. With `ε_p = k_σ·σ_p` from the EKF-reported variances (k_σ ≈ 3):

```
h_safe(x̂) = d − n̂·p̂ − m − k_σ·σ_p
constraint:   n̂·v_cmd ≤ α(h_safe) − k_σ·σ_v
```

This is a robust control barrier function: C_S is invariant under any realisation of the
estimation error within the bound. The behaviour it produces is the point of the whole
construction — as σ grows under degraded navigation, the permitted outward speed shrinks
and the usable volume contracts around the vehicle; when σ consumes the margin, L4 latches.
**"How long can I fly on vision?" is answered by the geometry, not by a timer.**

### Relationship to L4

L3 intervenes gradually and early; L4's monitor uses tighter margins and fires only when
L3's model was wrong. This makes MON-006 (filter margins larger than monitor margins)
structural rather than a numeric convention, and it gives a diagnostic: if the monitor
fires often in SITL, the brake model or the uncertainty bound is wrong.

Infeasibility is a defined safety outcome, not an error: if no admissible `v` satisfies the
constraints, the ASIF reports INFEASIBLE and L4 latches (ASF-003). Should a future
iterative solver ever be introduced, it gets a hard iteration cap and non-convergence is
reported as INFEASIBLE — there must never be a `while (!converged)` in the tick.

## 7. Degraded navigation and state sources

GPS loss is not an RTA event, in the same way a flat battery is not: it is a degradation of
a precondition. What *is* an RTA event is the uncertainty growing until the safe set is
empty, which §6 handles automatically.

The architectural rule is that **the estimator whose output L1 validates must be at least as
trusted as udl_rta itself**. If the state is computed on the untrusted side, the assurance
argument is circular: a bug in the experiment's stack produces a state in which the fence
appears satisfied, and the monitor agrees.

Hence INP-004 is written in terms of estimate *quality*, not sensor identity, and the trust
requirement is tied to the assurance level:

| level | state used for | source inside trust boundary? |
|---|---|---|
| `broker` | reporting only | no |
| `limits` | nothing — clamps are pure input saturation | no |
| `fence` | ASIF evaluates h(x) | **yes** |
| `full` | + monitor, recovery | **yes** |

### Where `robot_localization` fits

```
                   ┌──────────────────────────────────────────┐
                   │ PRIMARY (experiment)                     │
     ┌────────────►│  SLAM / visual servo                     │
     │  (B) own    └──────────┬───────────────────────────────┘
     │   state                │ cmd_vel
┌────┴──────────────┐         ▼
│ robot_localization│   ┌──────────────┐  (C) divergence ──► L2 interlock
│  VIO + IMU + ...  │   │   udl_rta    │◄─────────────┐
└────┬──────────────┘   └──────┬───────┘              │
     │ (A) pre-fuser           │ cmd + relay          │ VehicleState
     └──── ODOMETRY ──────────►│                      │ (trusted)
                               ▼                      │
                        ┌─────────────────────────────┴──┐
                        │ ArduPilot EKF3  ← the authority │
                        └─────────────────────────────────┘
```

**(A) Pre-fuser upstream of EKF3 — the primary future role.** `robot_localization` fuses
VIO and other odometry and emits a pose/twist that reaches ArduPilot as a MAVLink
`ODOMETRY` message; EKF3 treats it as an external-nav source and remains the authority.
udl_rta's input is unchanged. For indoor work this is **not optional**: GUIDED velocity
control requires EKF3 to hold a position and velocity solution, and without GPS the only
way it gets one is from vision. `ODOMETRY` is preferred over `VISION_POSITION_ESTIMATE`
because it carries a covariance (which becomes the σ in §6) and a `reset_counter` (which
feeds INP-006 directly instead of inferring jumps kinematically). The message is relayed
through FcLink so SYS-001 holds (LNK-005); the relay sanity-checks and performs no fusion.

*Trap to design around:* do not let `robot_localization` consume the same IMU that EKF3
consumes and then feed EKF3 the result. Double-fusing correlated IMU error yields an
estimate that is both wrong and over-confident — and over-confidence is our worst failure
mode, because the margins in §6 are scaled by the reported covariance. Feed EKF3 the
least-processed pose available.

**(B) The primary's own state — free today.** The experiment may use `robot_localization`
directly at whatever rate and frame suits it. RTA is agnostic to the primary's internals,
so this carries no trust implication and no architectural cost. A visual servo loop has no
business taking state through MAVLink telemetry.

**(C) Second opinion — a cheap integrity monitor.** Comparing `robot_localization`'s
estimate against the autopilot's yields nothing when they agree, but sustained divergence
proves something is broken, and that is an L2 interlock input. This extracts safety value
from an untrusted component without extending the trust boundary, because the comparison is
only ever used to say "stop", never "go".

**(D) As udl_rta's trusted state source — not for `fence`/`full`.** It would violate
STD-003/004 wholesale (heap, exceptions, dynamic allocation, unbounded iteration), require
verification of an EKF to the same standard as `core/`, and — decisively — leave ArduPilot's
own failsafes reasoning about a *different* state than udl_rta's fence, collapsing IND-002
into two layers that confidently disagree about where the vehicle is. Routing vision
*into* EKF3 instead keeps every layer on one estimate.

## 8. Inputs and outputs of `core.step()`

| Input | From | Trusted? |
|---|---|---|
| `Telemetry` + `link_status` | FcLink | Yes, but still checked by L1 |
| `PrimaryRequest` | Primary interface (mailbox) | **No.** Checked, clamped, filtered, monitored |
| `reclaim` | Operator (RC / GCS via FcLink) | Yes. Never from the primary (SWI-003) |
| `now` | Main loop, monotonic clock | Yes |

| Output | To |
|---|---|
| `CoreOutput` — `None` \| `Velocity` \| `ModeCommand` | FcLink → ArduPilot |
| `VehicleState` + σ + RTA status | Primary interface → primary |
| Log record (every tick) | Lock-free ring → logger thread |

```cpp
// Code flow: a tick never returns "nothing by omission" — None is an explicit
// outcome meaning udl_rta asserts no authority this tick, which is distinct
// from commanding zero velocity (still a command, and wrong on the ground).
enum class OutputKind : uint8_t { None, Velocity, ModeCommand };
```

The primary never talks to ArduPilot or FcLink directly; it sees only what the core
publishes.

## 9. Threading, timing and non-blocking

One thread, one fixed-rate loop at 50 Hz (SYS-003):

```
every 20 ms:
  fc.poll(now)                                   FcLink: all MAVLink I/O, bounded
  out = core.step(now, fc.get_telemetry(), mailbox.take_or_reuse(), reclaim)
  fc.send(out); status.publish(); log.push()
  sd_notify(WATCHDOG=1)
```

The governing rule (SYS-006) is that **nothing waits**. The core has no clock, no socket and
no file — it is handed `now` and returns — so it cannot block by construction. Everything
multi-tick is a state machine advanced once per `step()`:

- **No sleeps, no in-line retries, no iterate-to-convergence.** "Wait for the BRAKE ack" is
  not an action, it is a state re-evaluated next tick.
- **Deadlines are absolute, not countdowns.** `deadline = entry + 1 s`, never
  `remaining -= dt`, so a missed or long tick cannot silently extend a timeout.
- **FSMs are total and monotone.** Every phase has a timeout transition; escalation never
  reverses; `Landing`/`Failed` is absorbing. The only upward exit is operator reclaim,
  handled by the switch, not by recovery.
- **The monitor evaluates every check unconditionally** and ORs the results into a bitmask.
  Cost becomes data-independent (one measured WCET rather than a distribution) and the log
  records all reasons for a breach.
- **Fixed trip counts.** The fence loop iterates over `std::array<Vertex, MAX_FENCE_VERTS>`
  with inactive vertices masked, not `n` times. Squared comparisons; no `sqrt` in the tick.

The real blocking hazards are outside the core, and all are FcLink or logger concerns:
non-blocking sockets with a bounded per-tick drain, a bounded latest-wins TX queue,
`EWOULDBLOCK` counted not retried, FSM-driven reconnect, and a lock-free log ring in place
of any `ostream`/`printf`/allocation on the hot path.

**Overrun policy.** Schedule on absolute deadlines (`next_tick += 20 ms`) and on overrun skip
forward to the next multiple rather than burst-catching-up, because catch-up bursts corrupt
the one-tick-latency assumption in MON-002. Persistent overrun is a monitor input: a core
that cannot meet its deadline cannot assure anything and should hand the vehicle back.
Protection against a wholly hung udl_rta comes from two independent watchdogs — systemd's
on the companion (OPS-003) and the ArduPilot Lua watchdog on the flight controller
(IND-001) — neither trusting the other.

## 10. Operational: the boot service

udl_rta runs as a systemd service at boot and must be present whether or not anything else
is (OPS-001..009). The failure modes that matter on a companion computer, roughly in order
of how often they bite:

- **Start and survive without the FC.** The companion boots faster than the autopilot, and
  the autopilot gets power-cycled independently. Reconnect is the normal startup path, not
  an edge case.
- **Monotonic clock for every deadline.** A companion typically has no RTC, so the
  wall clock jumps by years when NTP or GPS sets the time, and every absolute deadline
  computed before the jump either fires instantly or never. Wall clock is for log
  timestamps only.
- **Watchdog, not just restart.** `Restart=always` catches crashes and does nothing for a
  hung tick; `WatchdogSec` plus `sd_notify` per tick catches the hang.
- **Never exit on error.** Any failure degrades and logs; only an explicit signal
  terminates. A service that exits cleanly on a bad config is a service that is not there
  when needed.
- **No required configuration.** A missing parameter file must not prevent startup; fall
  back to `broker` and log the fallback.
- **Singleton `flock`**, so an interactive debug run and the boot service cannot contend for
  the link.
- **Bounded logging.** Months of 50 Hz records will fill the storage and take the vehicle
  down in a way that looks like a mystery.

```ini
[Unit]
Description=udl_rta flight command broker
After=network.target
# deliberately no hard dependency on the FC being present

[Service]
ExecStart=/usr/local/bin/udl_rta --level=broker
Restart=always
RestartSec=2
WatchdogSec=1s

[Install]
WantedBy=multi-user.target
```

## 11. Open decisions

1. **[DECISION] INP-005 conflict.** Invalid state currently triggers recovery. The innocuity
   argument says the opposite: if the state is untrustworthy, a recovery computed from it is
   equally untrustworthy, and Auto GCAS explicitly inhibits recovery on supporting-subsystem
   failure. Candidate resolution: invalid state ⇒ `None` + release authority, leaving the
   contingency to ArduPilot. Needs an owner decision.
2. **[DECISION] REC-004** — LAND vs RTL for battery / invalid-state recovery.
3. **[DECISION] SWI-002** — operator reclaim mechanism (which message, from which source).
4. **[DECISION]** Fence shape for v1 (proposed: single convex polygon + altitude band).
5. **[VERIFY] GUIDED setpoint timeout.** `None` is only safe if ArduPilot degrades safely
   when setpoints stop arriving. Measure the timeout and behaviour in SITL and record it as
   an assumption; if the vehicle coasts on the last setpoint, `None` may need to become an
   explicit hold while airborne.
6. **[DECISION] Primary request timebase.** `PrimaryRequest.stamp` is a third clock beside
   local and FC. Either require the primary to share the host monotonic clock or carry an
   offset — REQ-002's "future-dated" test is undefined until this is settled.
7. **[DECISION]** External-nav relay through udl_rta (LNK-005) vs direct write, against
   SYS-001; and which `EK3_SRC*` configuration v1 targets on 4.7.0-dev.
8. **[DECISION]** IMU sharing between `robot_localization` and EKF3 (§7 double-fusion trap).
9. All `[bracketed]` values: placeholders pending SITL measurement (MON-005).

## 12. References

- K. L. Hobbs, M. L. Mote, M. C. L. Abate, S. D. Coogan, E. M. Feron,
  *Run Time Assurance for Safety-Critical Systems: An Introduction to Safety Filtering
  Approaches for Complex Control Systems*, arXiv:2110.03506v2 (2022);
  IEEE Control Systems Magazine, DOI 10.1109/MCS.2023.3234380.
  Source for the Simplex/ASIF and explicit/implicit taxonomy, latched vs unlatched
  behaviour, innocuity / viability / nuisance-freedom, integrity and interlock monitors,
  the recovery vs reversionary controller distinction, and robust CBFs under uncertainty.
- ASTM F3269, *Standard Practice for Methods to Safely Bound Flight Behavior of Unmanned
  Aircraft Systems Containing Complex Functions* (and its 2021 revision) — multi-recovery
  RTA architecture.
