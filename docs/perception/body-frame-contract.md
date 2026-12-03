# BODY-frame perception contract (M1)

Status: implemented in M1 and proven hermetically (scripted `PythonPerceptionAdapter::offer()` calls through the real `ControlCore`:
no network, no Python, no Docker). BODY frames are OPT-IN and disabled by default: with the defaults the robot behaves exactly as it did
before M1. Every number in this document that is a setting is an UNCALIBRATED placeholder.

Code: `cpp-agent/src/core/` - `placement.h` (pure math and ledger), `robot_context.h`, `python_perception_adapter.{h,cpp}`,
`perception_message.h`, `source_coverage.h` (`checkBodyFramePrerequisites`). Tests: `cpp-agent/tests/placement_test.cpp`
(`placement-tests`), `cpp-agent/tests/data/body_to_world_vectors.txt` (language-neutral conformance vectors), and the ROBOT-frame golden trace
`cpp-agent/tests/robot_frame_golden_test.cpp` + `cpp-agent/tests/data/robot_frame_golden.txt` (pins the unchanged ROBOT path).
This directory (`docs/perception/`) was created for this document: the repository had no docs directory.

## 1. Why a second frame

The existing frame `"ROBOT"` is relative to the REFERENCE heading: the bearing from the robot to Java's active waypoint. A separate process
(the future Python publisher) cannot know that heading, and it changes between the capture and the consumption of a message. `"BODY"` is stated
at the CAPTURE instant in the robot's body frame; the robot associates the pose it had at that instant and expresses the obstacle in the CURRENT
navigation reference frame itself. The existing navigation and safety are unchanged: the adapter hands `LocalPerception` ordinary sector hazards.

## 2. Frames and sign conventions

- World frame W: metres, x east, y north (Java's graph frame). Yaw: radians, counter-clockwise from +x, in (-pi, pi].
- BODY frame at the capture time T: origin at the robot position (the reference point of `Pose::position`) at T; +x along the body yaw at T;
  +y to the LEFT. Bearing theta: counter-clockwise from body +x, positive to the left. Range r: planar (2D) distance from the origin, metres.
- "Body yaw" is where the body physically points (`IMotionBackend::bodyYaw()`), never the commanded heading (`Pose::heading_rad`) and never the
  bearing to the waypoint.
- World point of an obstacle: `W = P_T + r * (cos(psi + theta), sin(psi + theta))`.
- The observation the adapter hands to `LocalPerception` stays `Frame::ROBOT` (sector-relative to the current reference heading).
  There is no BODY value in `enum Frame`: "BODY" exists only as the message's frame string.

Conformance vectors (`body_to_world_vectors.txt`, one case per line `name px py psi r theta wx wy`, tolerance 1e-9) are language-neutral on
purpose: Java (phase G) and the Python sender reuse them. The six worked vectors of the task and eight seeded random rows were computed
independently of the C++; the file header carries the command that regenerates the seeded rows.

## 3. Sender checklist (the future Python publisher)

1. Publish `frame = "BODY"`. Do the camera-to-body calibration YOURSELF (a fixed planar 2D extrinsic is enough at first): the robot knows nothing
   about the camera. Project to the ground plane; bearing and range are planar, measured from the robot reference point.
2. Stamp the CAPTURE instant (the exposure or driver timestamp of the frame, not the end of processing and not the send time):
   `capture_time_ns` in the clock domain `linux-clock-monotonic` in SHARED_CLOCK mode (`time.monotonic_ns()`, or a driver timestamp converted to
   it), or `sender_age_at_send_ms` in RELATIVE_AGE mode. State a `capture_uncertainty_ms` that covers the camera and driver pipeline.
3. Send ONE message per capture, INCLUDING captures with zero obstacles ("nothing seen" must be said, silence is not "no hazards"), at >= 5 Hz.
4. `frame_id` strictly increasing within a session (a re-sent copy keeps its frame_id and is rejected as DUPLICATE_FRAME); `sequence` increasing.
5. No `sector_summary` (rejected: BODY_WITH_SECTOR_SUMMARY). BODY carries hazards only.
6. `width_m` is accepted and ignored.
7. At most `max_obstacles_per_message` obstacles (default 64; more is rejected: TOO_MANY_OBSTACLES).
8. Every range, bearing, confidence and uncertainty finite; ranges and uncertainties non-negative; confidence in 0..1.

## 4. Message rules (validation)

`frame "BODY"` is accepted in addition to `"ROBOT"` ONLY when `PythonAdapterConfig::body_frame_enabled` is true; while it is false (the default)
"BODY" is `UNSUPPORTED_FRAME`, exactly as before M1. Any other value: `UNSUPPORTED_FRAME`. For BODY only, right after the frame check and before
any per-obstacle work (an oversized message costs O(1)): `sector_summary` present -> `BODY_WITH_SECTOR_SUMMARY`; more than
`max_obstacles_per_message` obstacles -> `TOO_MANY_OBSTACLES`. Every other existing check (schema, robot id, finite, non-negative, confidence 0..1,
order, duplicate frame, time mapping) applies to BODY exactly as to ROBOT. A rejected message changes nothing (not the slot, not the session,
sequence or frame tracking).

Cadence contract: silence is not "no hazards". The last message becomes STALE after `stale_after_s` (0.5 s: it may still veto, it verifies
nothing) and UNAVAILABLE after `unavailable_after_s` (2.0 s: ignored). A single detection that flickers for one frame is visible to navigation
(latest wins, one slot).

## 5. Time and association

The sender's time is mapped ONCE in `offer()` by the existing clock mapper to an acquisition centre `T` (robot clock) and a half-width `delta`.
`age_s = (now - T) + delta` is the conservative age that `LocalPerception` also reports; it can be slightly negative if `offer()` raced the tick,
so every term uses `max(0, age_s)`. VALID / STALE / UNAVAILABLE are decided exactly as before (age <= 0.5 s, <= 2.0 s, beyond).

Placement is computed in `snapshot()`, on the control thread, at every tick, from the stored message and the context the control loop pushed this
tick (`RobotContext`: the tick time, the pose navigation uses before the step, the body yaw, the reference heading, the assumed speed bound, the pose
history). Nothing is looked up on the ingress thread and no new lock exists.

Per obstacle: `W = P_T + r * (cos(psi + theta), sin(psi + theta))` with `P_T`, `psi` from `PoseHistory::poseAt(T)` (once per snapshot, no adapter
lock held); `d = W - P_now`; `range = |d|`; `bearing = normalizeAngle(atan2(d) - H)` (0 when `range < 1e-9`); `H` is the reference heading (the
bearing to the active waypoint, the same formula navigation uses) or, with no target, the current body yaw. The pose history is never
extrapolated and the capture-time pose is never silently replaced by the latest pose.

Sector choice and the behind test use one conservative spatial bound `rho` (section 6): a nominally behind obstacle (|bearing| > pi/2) is skipped
only when `forward + rho < 0` (and always when `rho == 0`, the legacy rule); otherwise it is RETAINED and classified by `rho`. The sector is AHEAD
when `|lateral| - rho <= corridor_half_width` (0.45 m), else LEFT for a positive bearing and RIGHT otherwise. With `rho == 0` this is exactly the
ROBOT rule, bit for bit (the code is shared: one helper marks hazards for both frames). Increasing any uncertainty never moves a hazard out of
AHEAD and never turns a retained obstacle into a skipped one.

## 6. The uncertainty ledger

The time elapsed since the capture is not one quantity. Five different effects are accounted for, each by its own mechanism and each exactly once:

1. Known ego-motion of the robot between T and now: applied EXACTLY by the transform (pose at T from the history, pose now from the control loop).
   It carries NO uncertainty term, in neither number below.
2. Measurement uncertainty `u_s`: the sender's `range_uncertainty_m`.
3. Residual spatial uncertainty (what the pose history, the body-yaw model and the sender's calibration do not capture):
   `u_pos` (`placement_position_uncertainty_m`, 0.05 m) and `r_meas * u_yaw` (`placement_yaw_uncertainty_rad`, 0.03 rad about 1.7 deg), where
   `r_meas` is the sender's ORIGINAL measured range: a yaw error rotates the capture-time sight line about `P_T`; it does not scale with the
   current range.
4. Acquisition-time uncertainty `delta` (the half-width of T): the robot may have been up to `v_r * delta` away from the pose that was looked up
   (`v_r` = the ASSUMED robot speed bound, section 6.3).
5. Potential obstacle motion: the obstacle itself may have moved since the capture, `v_o * max(0, age_s)` (`obstacle_speed_bound_mps`, 1.0 m/s
   as a default placeholder; the tests use 0.5 so that `v_r != v_o`).

```
range_reduction = spatial_bound = u_s + u_pos + r_meas*u_yaw + delta*v_r + v_o*max(0, age_s)
fused hazard_m  = max(0, range_now - range_reduction)          (LocalPerception, no generic age term)
```

DECISION (the person's explicit override of the open question D17 of the task): for a PLACED observation the capture-time yaw term
`r_meas * u_yaw` is part of `range_reduction` as well as of the spatial bound, and `range_reduction = spatial_bound`, the conservative spatial
error bound of the placed point. It is residual measurement uncertainty, not a second count of the known ego-motion (item 1 appears in neither
number). With every uncertainty term 0 both are exactly 0 and the classification is the legacy rule.

A PLACED observation sets `SensorObservation::time_terms_included`, so `LocalPerception::update()` does not add its generic `age * speed` term
(`compensateAge`): for a placed hazard that term would count the robot's motion a second time and blur items 4 and 5 into one number. Every
ROBOT-frame observation and every BODY fallback observation keeps the flag false and the generic term, unchanged.

### 6.1 Worked values (python oracle, math module only; the override applied)

Common inputs: `u_pos 0.05`, `u_yaw 0.03`, `v_r 1.0`, `v_o 0.5`, corridor half width 0.45.

| row | inputs | result |
|-----|--------|--------|
| U1 | W = (5, 0) from P_T = (0, 0), psi 0, r 5, theta 0; robot now (0.4, 0), H 0; u_s 0.1, delta 0.1, now - T 0.3 s (age_s 0.4) | range_now 4.6, AHEAD; reduction = bound = 0.1 + 0.05 + 5.0*0.03 + 0.1*1.0 + 0.5*0.4 = 0.60; hazard_m 4.0 |
| U2 | the same message, robot unmoved / at (0.4, 0) / at (2.0, 0) | range_now 5.0 / 4.6 / 3.0, hazard_m 4.4 / 4.0 / 2.4; the reduction is 0.60 each time |
| U3 | P_T = P_now = (0, 0), r 2.0, theta 0.33 (lateral 0.648086056790), u_s 0, now == T; delta 0 / 0.07 / 0.2 | bound 0.11 (LEFT) / 0.215 (AHEAD) / 0.41 (AHEAD) |
| U4 | range_now 3.0, r 3.0, u_s 0.1, delta 0; now - T = 0 / 0.4 / 1.2 s | reduction = bound 0.24 / 0.44 / 0.84; hazard_m 2.76 / 2.56 / 2.16 |
| F1 / F2 | BODY fallback, range 3.0, u_s 0.1, delta 0 / 0.1, now - T 0.4 | hazard_m 2.3 / 2.15 (a ROBOT-frame control keeps 2.5 / 2.4) |

Row U1 uses `now - T = 0.3 s`: with the task's original 0.4 s the correct reduction (0.65) would coincide exactly with the wrong variant "generic
term only" (0.1 + 0.05 + 0.5*1.0), so a defective implementation would have passed. Row U3 at delta 0.07 is the value that DISCRIMINATES the
terms: the full ledger gives AHEAD, while omitting any single one of `delta*v_r` (0.145), the obstacle motion (0.18), the yaw (0.155) or `u_pos`
(0.165) leaves the obstacle LEFT (at delta 0.2 every variant would still say AHEAD).

### 6.2 What the tests pin about the ledger

(a) `range_now - hazard_m` and the spatial bound do not depend on how far the robot moved between T and now (ego-motion is geometry, not margin);
(b) `delta` enters both through `v_r`; (c) the obstacle-motion term grows with `age_s` in BOTH numbers (exactly `v_o` per second of age);
(d) the yaw term uses `r_meas` and does not change when the robot moves; (e) in a BODY fallback robot motion (`v_r`) and obstacle motion (`v_o`)
each appear once; (f) no term is counted twice or merged with another. A table of single-defect variants (ego age counted twice, generic term
only, `v_r` used for the obstacle term, a missing `delta`, `u_pos`, `u_s`, yaw or obstacle-motion term, a yaw term taken from the current range, an
age without `delta`) is checked not to match.

### 6.3 Assumption A1: the robot speed bound `v_r` is ASSUMED, not enforced

`v_r` is `perception.age_compensation_speed_mps`, a compensation setting. `checkRobotConfig` only requires it to be >= `cruise_speed_mps`. It is
not an enforced maximum robot speed. Ego-motion between T and now does NOT depend on it (it is geometry); `delta * v_r` and the fallback
robot-motion term DO. If the robot can move faster than `v_r`, those two terms are not guaranteed bounds. M1 neither enforces `v_r`, nor caps any
command, nor makes it a startup error.

F18 verification (read-only, at the start of M1; outcome: NOT CAPPED - `A1` stays an open assumption). Where a commanded or measured speed is
capped, and whether a command above 1.0 m/s can reach the backend:

| where | what it does | caps a command above v_r? |
|-------|--------------|---------------------------|
| `java-backend/.../RobotChannelService.java:30,33,247-252,430,440,442` | Java sends only the constants SLOW_SPEED = CRUISE_SPEED = 1.0 (STOP 0.0): there is no clamp function, Java simply never sends more | no cap exists; the wire field `target_speed` (`proto/robot_channel.proto:58`) is any double |
| `cpp-agent/src/core/command_mailbox.cpp:22,31,44` | ignores a non-positive `target_speed` only | no upper bound |
| `cpp-agent/src/core/control_core.cpp:21-22,25-34,45-46` | `requested_speed_` takes any positive value; `effectiveRequestedSpeed()` caps only an active SLOW_DOWN (0.5 m/s or Java's slow speed) | not outside SLOW_DOWN |
| `cpp-agent/src/core/local_navigation.cpp:118,167-190` | a lower bound (`max(0, ...)`), slowing near hazards, and a speed limit from the VERIFIED FREE DISTANCE (`maxSpeedForDistance`) | a state-dependent limit, not a maximum speed |
| `cpp-agent/src/core/local_safety.cpp:133,165-172` | `v <= vMax(min(coverage, hazard))` (stopping-distance model); an acceleration limit only when `motion.max_accel_mps2 > 0` | the same state-dependent limit (3.72 m/s for an 8 m sensor) |
| `cpp-agent/src/core/motion_backend.cpp:9,13-37`, `robot_config.h:97-98` | `command_speed_ = max(0, speed)`; acceleration and deceleration unlimited by default (0 = unlimited) | no |
| `cpp-agent/src/core/source_coverage.h:115-119` | `age_compensation_speed_mps < cruise_speed_mps` is a startup ERROR | compares against the cruise speed only |

Measured with the unmodified core (a ControlCore, a SimulatedMotionBackend and a source that is clear to 8 m): a command of 1.0 m/s moves the
backend at 1.0; 1.5 -> 1.5; 3.0 -> 3.0 (three times the assumed bound, nothing capped it); 5.0 -> 3.7166 with an 8 m sensor (the stopping-distance
limit of the verified free range, not a speed cap) and 5.0 with a 20 m sensor.

## 7. Fallback: a hazard that cannot be placed still vetoes

When any precondition of the placement fails, the WHOLE message is handled by the fallback: every obstacle is marked in ALL THREE sectors at its
stated range (no behind skip: the geometry is unknown) with the uncertainty `u_s + v_o * max(0, age_s)`; `time_terms_included` stays false, so
`LocalPerception` adds the generic robot-motion term `max(0, age_s) * v_r` (a bound only under A1, and the only one available because the robot
cannot be placed):

```
fused hazard_m = max(0, range - u_s - (v_r + v_o) * max(0, age_s))        each speed bound once
```

The ROBOT frame keeps its legacy lumped term and no `v_o`. Reasons (`enum PlacementFallback`); when several apply the FIRST wins, in this order:

| reason | meaning |
|--------|---------|
| NO_CONTEXT | no context was pushed, or its `now` differs from the snapshot's (a stale context is never used) |
| NO_HISTORY | the context carries no pose history |
| EMPTY / TOO_OLD / TOO_NEW / GAP_TOO_LARGE | the `poseAt(T)` status |
| NO_YAW | the lookup is ok but has no yaw at T (also a bracket whose yaw step is too large) |
| NO_REFERENCE | neither a reference heading nor a body yaw in the context |

The fallback is STATELESS: it is recomputed from the stored message at every snapshot, so a cause that clears is retried automatically and a newer
message is evaluated from scratch. The veto lives exactly as long as the existing freshness lifecycle lets the message live (VALID <= 0.5 s, then
STALE veto-only <= 2.0 s, then UNAVAILABLE: ignored). M1 adds no latch, no timer that extends a veto and no release rule; the existing
`LocalSafety` latch releases by its own rule once the hazard source no longer reports a hazard.

| cause | can clear without a new message? | what clears it |
|-------|----------------------------------|----------------|
| NO_CONTEXT | yes | the next tick pushes the context |
| EMPTY | yes | the first pose sample is recorded |
| TOO_NEW | yes | a later pose sample is recorded |
| NO_REFERENCE | possible | a target is set or the body yaw becomes known |
| NO_HISTORY | no | a wiring defect |
| TOO_OLD | no | history only moves forward |
| GAP_TOO_LARGE | no | the gap around T is never filled in |
| NO_YAW | no | the stored poses lack yaw |

A PERSISTENT fallback (fresh frames keep arriving and every one falls back, for example NO_YAW because a backend stopped reporting its yaw) keeps
vetoing by design. It is visible in the counters, in the edge-triggered log (one escalation line) and, through the existing safety latch and
telemetry (`emergency_stop` with `local_stop_cause PATH_BLOCKED`), to Java, whose own 5 s confirmation turns a continuous local block into a
graph-level decision (Appendix B.3).

Through `ControlCore` (test m20b): a loop that stalls for 0.7 s (longer than `max_gap_s`) with a frame captured inside the gap gives TOO_NEW on the
first tick after the stall (the newest history sample is one control period AHEAD of the last tick, not of the stall) and GAP_TOO_LARGE afterwards;
the veto never lapses at the transition, shrinks exactly as the ledger says, the message is UNAVAILABLE at 2.0 s, the latch it caused is released
by the existing rule 3 observations later.

## 8. Diagnostics (no silent behaviour)

- `AdapterStats`, counted per snapshot of a usable observation (VALID, or STALE, with at least one obstacle; UNAVAILABLE, empty and ROBOT-frame
  snapshots increment none of them): `placed_snapshots`, `placed_obstacles` (marked as a hazard, retained ones included), `behind_skipped`,
  `behind_retained` (nominally behind but kept), `fallback_snapshots[PlacementFallback]`, `fallback_obstacles`. The existing fields are unchanged.
- `lastPlacement()`: a copy of the latest snapshot's diagnostics under the adapter mutex: the mode (`NONE` | `PLACED` | `FALLBACK` + reason) and, per
  obstacle, the world point, range, bearing, sector, `skipped_behind`, `retained_behind`, `range_reduction_m` and `spatial_bound_m`. `NONE` covers
  no message, UNAVAILABLE, zero obstacles and ROBOT-frame messages.
- Optional `LogSink` as a trailing constructor parameter (default empty). Edge-triggered lines only, written after the adapter mutex is released:
  `[python] placement fallback: <reason>` (entering a fallback, or changing reason); `[python] placement fallback persists: <reason> for <s> s -
  all sectors vetoed while frames keep arriving` (ONCE per episode, when an episode first reaches `python.unavailable_after_s`; an episode is a run of
  consecutive FALLBACK snapshots, any other snapshot ends it); `[python] placement restored` (a PLACED snapshot right after a FALLBACK one). Never
  one line per tick. The log state only decides which line is written; it never changes what `snapshot()` returns.

## 9. Opt-in switch, startup check, logging

- `PythonAdapterConfig::body_frame_enabled` (default false). While false the adapter treats "BODY" exactly as before (`UNSUPPORTED_FRAME`).
- `checkBodyFramePrerequisites(backend_knows_body_yaw, config)` (`source_coverage.h`) is called by `main()` next to `checkRobotConfig` with
  `motion.bodyYaw().has_value()`. It reports ERRORs ONLY when BODY is enabled: a missing body yaw; `pose_history.capacity * control_period_s <
  python.unavailable_after_s + 2 * control_period_s`; a non-finite or negative `placement_position_uncertainty_m`, `placement_yaw_uncertainty_rad` or
  `obstacle_speed_bound_mps`; `max_obstacles_per_message < 1`. While BODY is disabled (the default) it returns no finding at all: a backend without a
  body yaw does not prevent startup while the Python source is SUPPLEMENTARY and BODY is off, as `main()` builds it. `checkRobotConfig` is unchanged.
- The adapter's `LogSink` is NOT connected in `main()` in M1: nothing in `src/` calls `offer()` and BODY is disabled, so the adapter cannot emit a
  line in a live process. Connecting it to the process log belongs to the M2 receiver, the first live `offer()` caller; the sink it connects must not
  block the control thread.

## 10. Hazard-only (the invariant is about the BODY path)

A BODY observation never makes a sector FREE_VERIFIED and never sets a free range (the adapter clears the free range wherever it marks a hazard,
and a BODY message carries no summary). A hazard-only source never supplies new evidence to the safety release rule. This invariant is stated for
the new BODY path. The existing ROBOT-frame path is unchanged, including its sector summaries: a ROBOT message may still carry a `sector_summary`
with FREE_VERIFIED entries and is honoured exactly as before M1 (the golden trace pins it).

## 11. Limitations (all by design in M1 unless stated)

- Planar 2D. The simulated base never rotates: its body yaw is the constant `motion.body_yaw_rad`, so a real rotating base needs
  `omega_max * delta` added to the yaw allowance later; the robot-rotation error during `delta` is covered only by the fixed `u_yaw` placeholder.
- The simulation stamps its pose history one control period AHEAD of the tick clock (F4): `poseAt(now - k*period)` is an exact sample, TOO_NEW does
  not occur with periodic ticks and a late tick produces it.
- Hazard-only, no field-of-view or coverage model: the coverage declaration in `main.cpp` still claims all sectors for the supplementary source -
  harmless while it is SUPPLEMENTARY, and it must become field-of-view based before any promotion to REQUIRED_FOR_SAFETY.
- `width_m` is ignored. Every number is an uncalibrated placeholder.
- The spatial bound is a simple isotropic radius (conservative, not tight). `range_reduction` equals it (the override of section 6); the task's
  revision 3 had left `r_meas * u_yaw` out of the range reduction.
- The robot speed bound `v_r` is an assumption (A1, section 6.3), not an enforced maximum.
- Pose-history interpolation is linear within `max_gap_s`; the "current" pose is the one the loop uses, whose history stamp may differ from `now` by
  tick jitter.
- Latest wins (one slot): a one-frame detection flicker is visible to navigation.
- The obstacle-motion allowance is isotropic and grows with the age of the frame. For an obstacle 2.0 m away and 1.0 m beside the path
  (`v_o = 0.5`) the bound is `0.11 + 0.5 * age`; it reaches 0.55 at an age of 0.88 s, from which the obstacle counts as AHEAD
  (`|lateral| - bound <= 0.45`), and once its compensated range is within the stopping distance it latches a local stop (measured in test m20: AHEAD
  from tick 6, i.e. an age of 1.0 s). The stop ends with the message's lifecycle (the existing release rule, 3 observations after the message
  is UNAVAILABLE: tick 14 in that test). A fresh frame every 0.2 s keeps the bound small; this only matters when a sender stops talking after
  reporting something near the path. With the default placeholder `v_o = 1.0 m/s` it happens twice as fast.
- Zero range: a hazard at range 0 BEHIND the robot is skipped on the ROBOT frame (its bearing is beyond pi/2) but kept AHEAD at range 0 on BODY
  (a point on the robot has no direction): the only case where BODY and ROBOT differ at zero uncertainty, and the BODY side is the conservative one.
- Not done in M1 (section 12): transport, the Python process, Java.

## 11a. Where each claim is proven

| claim | test (`placement-tests` unless stated) |
|-------|-----------------------------------------|
| the ROBOT-frame path is unchanged | `robot-frame-golden-tests` (r01: a 126-line trace at 9 decimals, compared exactly; never regenerated), `local-nav-tests` (unedited), m11 |
| the math: body to world, world to reference, boundaries, invariance, monotonic conservatism | m01-m05 |
| the ledger values and their wrong variants | m12a (pure), m12b-m12d (through the adapter and `LocalPerception`), m12e (the flag), m12g (reference heading) |
| the context is pushed once per tick with this tick's values | m06 |
| validation, opt-in, bounded size | m07 |
| both time modes place identically | m08 |
| every unplaceable case vetoes, with the right numbers and counters | m09 |
| retry, expiry, no residue | m10 |
| BODY reduces to ROBOT at zero uncertainty and is otherwise only more conservative | m11 |
| nominally-behind obstacles: skipped or retained | m12f, m16 |
| hazard-only | m13 |
| diagnostics and edge-triggered logging | m14 |
| thread safety (also built under ThreadSanitizer as `placement-tests-tsan`) | m15 |
| translation and rotation through the real control loop | m16, m17 |
| avoidance, latch, release, telemetry | m18, m19 |
| timing, silence, the stalled loop | m20, m20b |
| the startup check | m21 |

## 12. Deferred (explicitly NOT in M1)

M2: `perception.proto` and codec (BODY only on the wire), a gRPC client-streaming receiver in `src/` (not core), bounded message size and clean
shutdown, a Python synthetic publisher + container + compose service, the camera-to-body function, shared-clock activation with a boot_id based
domain name and a real-process bracket check, an assumed transport latency > 0 if RELATIVE_AGE is used, connecting the adapter's `LogSink` to the
process log, enabling `body_frame_enabled` only together with a body-yaw-aware backend. M3: end-to-end scenarios in compose. G1: telemetry
clock-domain id, Java ingestion boundary with a bounded pending buffer and pose association at capture time, observation-time versus receipt-time
semantics, unknown-width representation (Appendix B.1, B.2); the preferred timing approach is recorded in B.1 and is future work only. G2: live
wiring. G3: identity model, lifecycle interplay with inferred local blocks, Kafka only if replay or fan-out is justified (Appendix B.4). Later:
field-of-view coverage, free-space verification, tracking, a lateral (anisotropic) obstacle-motion allowance, Unity.

## Appendix B - risks and notes (Java side, for G1/G3)

The Java facts below were re-read from the code while writing this document (the Java sources are untouched by M1; no difference from the task's
wording was found). M1 changes none of this; it records it so that G1/G3 start from it.

### B.1 Receipt time versus observation time (work in G1)

What the code does today: `WorldObstructionReport.observedAt` is optional; null means "receipt time". In `MissionManager.reportWorldObstruction`
the stamp is `observedAt` unless it is null or in the future, in which case it is the Java clock's now. The stamp decides (a) ordering per eventId:
an older stamp than the recorded one is IGNORED_OLDER, a stamp not after a clear is IGNORED_AFTER_CLEAR; and (b) the lifecycle:
`ExpiryPolicy.stateOf(kind, now - stamp)` is FRESH up to the soft TTL, STALE up to the hard TTL, GONE after (defaults: TRANSIENT 5 s / 30 s,
SEMI_PERMANENT 5 min / 30 min, UNKNOWN 2 min / 10 min, PERMANENT never).

Risks of treating RECEIPT time as OBSERVATION time:

1. An obstruction looks younger than it is: its FRESH/STALE/GONE clock starts late by every second of transport, queueing and reconnect delay.
   For TRANSIENT (5 s soft TTL) that delay is of the same order as the lifetime itself.
2. Ordering follows arrival, not observation. After a reconnect, a batch or a replay, an older sighting can arrive after a newer one and be applied
   as the latest; a clear that was observed before a re-sighting can win or lose wrongly.
3. The capture-to-pose association becomes impossible in Java: its pose history is advisory (nothing in the dispatch path reads it; there is no
   non-demo caller of `poseAt`) and a report carries no capture time in the robot's clock domain, so where the robot was at the capture cannot be
   recovered.
4. Clock domains differ: the robot's monotonic time is not Java's wall-clock Instant. Without an explicit, bounded mapping a clock skew becomes a
   silent freshness error.

Required in G1, not M1: a capture time in the robot's clock domain on the wire, a domain identifier in telemetry, a bounded pending buffer that
associates the observation with the robot's pose at capture time, and ordering by observation time.

Preferred G1 timing approach. FUTURE work only: nothing in M1 and nothing in Java changes now.

1. Prefer one verified shared Linux monotonic clock (CLOCK_MONOTONIC) across Python, C++ and Java. "Verified" means checked per deployment with a
   bracket check across the real processes, not assumed (for example, the JVM's nano-time source is documented as having an arbitrary origin;
   whether it is the Linux monotonic clock in the deployed JVM and container setup must be checked).
2. Compute the observation age from MONOTONIC stamps only: age = receipt_monotonic - capture_monotonic, both on the shared clock, carrying the
   capture uncertainty along (not dropping it).
3. Derive observedAt with the existing Instant clock: observedAt = (the Instant clock's now at receipt) - age. The existing expiry lifecycle
   (ExpiryPolicy) then runs on observation time instead of receipt time. The derived observedAt is a lifecycle input; it is not used to order
   reports across clock domains.
4. Preserve the ORIGINAL capture timestamp and its clock-domain identifier with the report, and use them for ordering. Do not replace them by the
   derived Instant.
5. Reuse MissionManager's existing event-ordering and tombstone mechanisms (the IGNORED_OLDER and IGNORED_AFTER_CLEAR outcomes and the clear
   handling behind them) instead of adding a second ordering mechanism. G1 verifies their exact behaviour and decides how the preserved capture stamp
   feeds them.
6. If the shared monotonic clock cannot be verified for a deployment, the fallback (an explicitly bounded mapping, or an age treated as unknown and
   therefore conservative) is a G1 decision and is not specified here.

### B.2 Conservative blockage versus a measured free width (work in G1)

What the code does today: the report requires a numeric `obstacleWidthMeters` (>= 0) and optionally `measuredFreeWidthMeters`. The remaining width
is: `measuredFreeWidthMeters` if given; else `freeWidthBesideObstacle(structural width, obstacle width, offset)` when the edge width is known; else the
same formula with an ASSUMED corridor width. `freeWidthBesideObstacle = clamp((corridor - obstacle)/2 + |offset|, 0, corridor)`: even an obstacle of
width 0 leaves half of the corridor free. A corridor takes the narrowest remaining width over its events. Java's own local-block inference
(`observeLocalBlock`) records a block as remaining width 0.0.

Risks of treating a conservative blockage as a MEASURED free width:

1. A hazard whose width is unknown (BODY hazards carry none in M1; `width_m` is ignored) cannot be expressed honestly. Passing
   `measuredFreeWidthMeters = 0.0` stores a guess as if it were a measurement; capacity, stale penalties, history and refresh comparisons then
   treat it as ground truth, with no marker that it was assumed.
2. Passing `obstacleWidthMeters = 0` for "unknown" leaves half the corridor free: unknown becomes optimistic, the opposite of unknown-is-strictest.
3. Without a distinct "width unknown" state a later real measurement cannot be told apart from a placeholder, so the refresh logic
   (`materiallyDifferent`) compares a guess with a measurement.

Required in G1, not M1: an explicit representation of unknown width (a conservative full block, flagged as assumed) that never travels in the
measured-width field.

### B.3 A persistent fallback and Java

A persistent fallback keeps vetoing while fresh frames arrive (section 7). The robot stops locally when the governing hazard is within d_stop, or
avoids or slows otherwise; telemetry reports `emergency_stop` with `local_stop_cause PATH_BLOCKED` for the active command. Java
(`RobotChannelService` -> `MissionManager.observeLocalBlock`) turns a CONTINUOUS local block into an inferred obstruction after `blockConfirm`
(5 s by default) and the ordinary replan decision runs. So the robot-side veto becomes a graph-level decision instead of a silent stall, and the
stateless fallback never extends it. (Read at review time; G3 must re-verify.)

### B.4 Kafka: a possible medium-term extension (not in M1 or M2)

A log-based broker such as Kafka could later add durable replay of perception streams (debugging, regression, audit) and fan-out to more than one
consumer (for example Java ingestion and a recorder). It does not change the robot-side contract: the BODY message is a plain struct handed to
`offer()`, and only the receiver (M2) knows the transport. Rules that would still hold: the control loop never waits for I/O; delivery is never
authorization to move; a late or replayed message is judged by its capture time in the robot's clock domain - never by arrival order or by the
time a broker stored it (replay makes this rule more important, not less). Revisit at G3, and only if replay or fan-out is actually justified.
