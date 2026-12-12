# Changelog

Every release of robot-diagnostics, newest first. Each entry was a change fragment in
[changes/](https://github.com/zacharyyamaoka/robot_diagnostics/blob/main/changes/README.md) until `tools/release.py` collected it.

<!-- towncrier release notes start -->

## 0.5.0 — 2026-12-12

- **A spec is a robot_metrics `Metrics` holder plus gates, and holds its own state** (PEP 0005; Zach, 2026-12-12: "each
  metric has a metric.state so then you can easily batch set and get the state from all the metrics"; "Diagnostics basically
  uses the stats and metrics to make its own diagnostics metrics"). `dx = ServoDiagnostics(); dx.update(reading)` (each
  metric reads its source and updates its own state; `now` defaults to the reading's stamp), `dx.temperature.update(71.2, now)`
  from anywhere, `dx.compute()`, `dx.diagnose(path=)`, `dx.get_state()` / `dx.set_state()` (the dx-state/2 dict: a component's
  State holds it), `dx.merge(other)`, and `ServoDiagnostics()(readings)` offline in one call. Each spec copies its metrics, so
  two parts never share a state. A stock part overrides only its gates.
- **Unchanged:** the pure engine (`update(spec, dx_state, reading, now)`, `compute`, `judge`, `diagnose`, `merge_states`,
  `replay`) and every record it makes; the methods run it (the gallery's printed outputs are byte for byte the same).
- **Deprecated:** `LiveDiagnostics` (warns; the spec is the holder).
- Needs robot-metrics >= 0.5.0. Docs: domain model and system diagram on the two layers, gallery 02-06 and 15 on the stateful
  face.

## 0.4.1 — 2026-12-12

- **robot-metrics 0.4.0's names** (its PEP 0004; Zach, 2026-12-12): the stock checks compute through `TrackingError`
  (p95 is `TrackingError(statistic="p95")`, was `ErrorPercentile`), `StopError` and `ErrorCodePercent`; the pendulum gates read
  `servo/limiter percent` (was `servo/limiter share`). Values and verdicts unchanged. Needs robot-metrics >= 0.4.0.

## 0.4.0 — 2026-12-12

- **Offline scorecards: `robot_diagnostics.scorecard`** (Zach, 2026-12-12: "OK your seam is reasonable"; PEP 0004
  amendment). robot_metrics' `Objective`, `Gate`, `GateVerdict`, `Verdict`, `worst`, `highest_passing` and `pendulum_gates`
  moved here. An Objective's bound is a `Thresholds` judged by `core.judge` (one judge for live and offline; a warn bound now
  works offline). robot_metrics' old names still import, with a DeprecationWarning.
- **numpy is no longer kept out** (Zach, 2026-12-12: "revert the numpy decisions for robot metrics I am fine making an
  exception here"): `tests/test_without_numpy.py` and the in-process no-numpy test are gone; numpy comes through
  robot-metrics (now `>= 0.3.0`).
