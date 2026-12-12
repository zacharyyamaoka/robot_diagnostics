---
type: decision
id: "0005"
title: "Diagnostics is a robot_metrics Metrics holder plus gates: a spec holds its own state (dx.update / get_state / set_state), computes a recorded run in one call, and runs the unchanged pure engine underneath"
package: robot_diagnostics
status: accepted
date: 2026-12-12
decided_by: Zach
supersedes:
superseded_by:
related: ["[[0002-live-diagnostics-inside-the-component]]", "[[0004-metrics-then-gates]]", "[[Decisions/robot_metrics/0005-two-layers-named-metrics-hold-their-state|robot_metrics 0005]]"]
tags: [decision]
---

# 0005 · Diagnostics is a Metrics holder plus gates

- **Status:** accepted, 2026-12-12 (Zach's calls on robot_metrics' domain-model report). Shipped in 0.5.0 with robot-metrics
  0.5.0. Undo: `git revert` the 0.5.0 commit; the pure engine and every old name still work.

## Context

Until 0.4 a spec was pure data and its state a separate `dx_state` dict threaded through `update(spec, dx_state, reading, now)`;
`LiveDiagnostics` was an optional stateful wrapper. robot_metrics 0.5.0 splits into two layers (stats, named metrics) and gives
every metric its own `.state` and a holder, `Metrics`, that batch gets and sets them. Zach's calls (2026-12-12), verbatim:

> "Diagnostics basically uses the stats and metrics to make its own diagnostics metrics" (+ gates).

> "each metric has a metric.state so then you can easily batch set and get the state from all the metrics and then each metric
> can change its state as it goes. Yes I prefer this... if you do get_state in that moment then you get_state from all the
> metrics ... basically how like neural networks work"

Rejected in the same call: passing one big dx_state into every call. The API he wrote down:

```python
dx.update(reading)            # each metric updates only its own state
dx.temperature.update(71.2)
snapshot = dx.get_state()     # every metric, plain JSON-safe data
dx.set_state(snapshot)
dx.compute()
```

And for offline: "maybe the metric itself is just callable where you pass in all the data at once"; holders too
(`ServoDiagnostics()(readings)`). Field-read metrics keep the short form, `BoxChart(source="temperature", unit="Cel")`.

## Options

- **`Diagnostics` subclasses robot_metrics' `Metrics`; the methods run the pure engine (chosen).** One holder type across both
  packages; the records are the pure functions' by construction (the examples print the same text, byte for byte).
- **A separate stateful wrapper** (`LiveDiagnostics`, 0.3). Lost: a second object to carry; the spec is the holder.
- **Drop the pure engine.** Lost: robot_components, sim2real and the replay tools call it; it is the tested core and costs
  nothing to keep.

## Decision

- `Diagnostics(Metrics)`: fields are metrics, plus `gates`, `rollup`, `member`. Methods: `update(reading, now=None)` (now
  defaults to the reading's `header.stamp`), `update_metric`, `compute`, `judge`, `diagnose`, `get_state` (the dx-state/2
  dict), `set_state`, `merge`, `reset`, `fresh`, and `spec(readings)` offline in one call.
- Each spec copies its metric fields when made, so two parts built from one spec class (a Config default) never share state.
- A field's stat holds its own state too (robot_metrics stats' stateful face): `dx.temperature.update(71.2, now)`.
- A stock part overrides only its gates (`gates = ServoDiagnostics.gates | {...}`).
- The pure engine is unchanged; `LiveDiagnostics` is deprecated with a warning; dx-state stays `dx-state/2`.

## Consequences

- A like_keras component keeps its own copy (`self.config.dx.fresh()`), calls `dx.update` per read and stores
  `dx.get_state()` in its State (gallery 15).
- `BoxChart` states carry a sum of squares since robot-metrics 0.5.0 (a slightly larger dx_state); a 0.4 state still reads.
- `with_gates` / `dataclasses.replace` return a spec with empty states (config, not state).
