---
type: decision
id: "0002"
title: "Live diagnostics live inside the part's component: pure specs per robot_msgs type, observe every read, diagnose on a 1 Hz tick"
package: robot-diagnostics
status: accepted
date: 2026-12-10
decided_by: Zach
supersedes:
superseded_by: "[[0004-metrics-then-gates]]"
related: ["[[Daily Note - Dec 10 2026]]", "[[Decisions/robot_components/0002-robot-components|robot_components 0002]]"]
tags: [decision]
---

# 0002 · Live diagnostics live inside the part's component

**Pure specs per robot_msgs reading type, `observe` on every read, `diagnose` on a 1 Hz tick; `dx_state` in the component's State.**

## Context

On 2026-12-10 an agent landed a separate like_keras component beside each part (`robot_diagnostics.component.PartDiagnostics`
over `robot_diagnostics.part.diagnose_part`, main `e90b984` / `fbdc2a6`): it took the part's `read` stream, looked up the part
type's catalog entries and ran the offline stock checks on a window of buffered readings.

Zach, Daily Note 2026-12-10, "# robot Diagonistics", on that shape: "no this isn't really right." And what he wants instead:

- "ok so 100% lets have these live inside of the component"
- "Robot diaginstics basically I think just depends on robot_msgs." "robot_diaginstics it self is basically like a pure function
  it self."
- "it should emit it dx_state that you save in the state of the component. then you can always basically compute it live each time."
- "the standard way I would say is in a component callback on like 1 hz or something you almost trigger it to like compute."
- "So you split like the logging of the data and then the computation you only need to compute when you are gonna publish.."
- "for each kinda like standard type it should have its own like CameraDiaginstics which btw is basically just like pure data
  actuall ... then all each thing needs to do is kinda define the variables for the diagnistics. and then if you want to extend it
  you can always do that etc. for your partiuclar part."
- "I was quite happy with how the design for this was he had back in the day." That design (like_keras archive,
  `lk/common/diagnostics/v2/`): a per-component `DiagnosticsConfig` dataclass whose fields are named tasks (`BoxChartTask`,
  `ValueTask`, `CounterTask`, `PercentTask`, `EventPeriodTask`, each with thresholds); aggregation at high rate
  (`self.dx.temp.append(v)`), computation only on a `dx_tick` (default 1 Hz, `dx_tick_hz`) with no side effects; an auto
  heartbeat; `dx_state` in the component's State for get/set state.

## Options

- **A separate diagnostics component beside the part** (what landed that afternoon). Lost: Zach rejected it. It also had to
  buffer whole readings (a window of rows, copied per evaluation), and ran the offline batch checks on them, which drag numpy,
  robot-metrics and sim2real into every live part.
- **His old mixin, as it was** (`DiagnosticsMixin` + `DiagnosticTaskManager`: task objects holding their own queues and locks,
  `self.dx.temp.append`). Lost on one point only: the tasks were stateful objects, so the state lived outside the component's
  State, behind a lock, and a deque of samples grew with the read rate.
- **Chosen: his design, made pure-functional.** The spec is data, the state is data, the functions are pure.

## Decision

`robot_diagnostics.live` (`src/robot_diagnostics/live/`):

- **Task kinds are frozen dataclasses** (`tasks.py`): `Value`, `BoxChart`, `Counter`, `Percent`, `Rate`, `Staleness`,
  `Heartbeat`, `Flags`, each naming its `source` (a path into the reading, or a getter), its thresholds as `core.Limits`
  (judged by `core.judge`, the offline checks' rule), its window, and where its thresholds came from (`limits_from`). Any frozen
  dataclass with `start` / `step` / `judge` is a task kind (`TaskKind`): yours plug in the same way.
- **One spec per robot_msgs reading type, pure data** (`specs.py`): `ServoDiagnostics` (ServoState), `CameraDiagnostics`
  (Image), `RgbdCameraDiagnostics` (RgbdFrame, extends Camera), `ImuDiagnostics` (Imu), `CanBusDiagnostics` (CanBusStatus),
  `ComputerDiagnostics` (Metrics). Fields are named tasks with default thresholds taken from the catalog (`defaults.DEFAULTS`),
  provenance kept. Extend by subclassing; change a threshold with `dataclasses.replace`; turn a task off with None.
- **Three pure functions** (`engine.py`): `initial_state(spec)`, `observe(spec, dx_state, reading, now) -> dx_state` (cheap: no
  statistics; never mutates its input; about 6 µs per ServoState read on the workstation) and
  `diagnose(spec, dx_state, now, path=) -> list[DiagnosticRecord]` (the rollup first, then one per task; not_run is `unknown`,
  never `ok`, and warns the rollup). `dx_state` is plain data: it round-trips through JSON and through like_keras get/set state.
- **Windows are time buckets**, not sample queues: each bucket holds a few running sums (Welford for the box chart), so the
  state is bounded at any read rate and a judgement merges at most `buckets` of them.
- **The standard wiring** is the part's like_keras component: `dx_state` in its `State`, `observe` on every read, `diagnose`
  on a `dx_hz` (1 Hz) tick, the rollup on its `diagnostics` port, its `health` from the rollup. like_keras is never imported by
  this package (examples and robot_components carry it).
- **Runtime dependency: robot_msgs only.** numpy, Pillow, robot-metrics and sim2real move behind the `analysis` extra (the
  offline batch checks; `stock` stays as its alias). Our own modules still import with the standard library alone.

Removed: `robot_diagnostics.component` (PartDiagnostics), `robot_diagnostics.part` (diagnose_part), their tests, example and
README section.

## Consequences

- A part's diagnostics are its type's spec plus its own fields; a moteus is `class MoteusServoDiagnostics(ServoDiagnostics)`.
- Offline and live agree by construction: `replay(spec, recording)` runs the same calls and gives the published verdicts word
  for word (`examples/plot_09_offline_replay.py`, `tests/test_live.py::test_replay_gives_the_verdicts_the_live_component_gave`).
- A fault between two publishes is never missed: `Flags` keeps the worst code per bucket; a cleared code warns for the window.
- Windows are judged on the caller's clock (`now`); only `Rate` reads the readings' own stamps. In like_keras' eager
  `update()` the clock is 0.0, so a component uses wall time there and publishes every step (robot_components does).
- The catalog's rule that an agent's or a proposed threshold never fails holds live too: such a fail is a warning whose code
  says `Proposed`.
- Not yet: the offline stock checks are not re-expressed as live tasks (tracking and stop error need the commanded target beside
  the reading); a `DiagnosticRecord` stays flat, so the numbers travel as `metrics(results)` for a `Metrics` port.
- Evidence: `tests/test_live.py` (31 tests), the gallery's 8 examples (run on every docs build), the report
  `reports/dx-state-2026-12-10.html`.

## Amendments

- **2026-12-10** (robot_components' swap onto 0.2.0, which a healthy part failed on its first read): a task warming up
  (`Judged.warming_up`, `Rate` with one stamp) and a task on a field the part has never reported (`NotApplicable`, kept in
  `dx_state["seen"]`) keep their `unknown` record and stay out of the rollup; `Heartbeat` / `Staleness` always count. Messages
  show angles in degrees (`tasks.display`). Tests: `tests/test_live.py`, section "what the rollup judges".
- **2026-12-11** (Zach: "we're going to need much more customization"): `record()` from anywhere, tick groups (`Task.tick`,
  `diagnose(..., tick=)`) and any function as a `Check`, all additive; the docs now lead with them and show the like_keras
  component last, as one way to wire it. Recorded in [[0003-more-control-record-ticks-check]].
