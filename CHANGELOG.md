# Changelog

Every release of robot-diagnostics, newest first. Each entry was a change fragment in
[changes/](https://github.com/zacharyyamaoka/robot_diagnostics/blob/main/changes/README.md) until `tools/release.py` collected it.

<!-- towncrier release notes start -->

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
