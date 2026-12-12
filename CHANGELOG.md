# Changelog

## 0.4.0 — 2026-12-12

- **Offline scorecards: `robot_diagnostics.scorecard`** (Zach, 2026-12-12: "OK your seam is reasonable"; PEP 0004
  amendment). robot_metrics' `Objective`, `Gate`, `GateVerdict`, `Verdict`, `worst`, `highest_passing` and `pendulum_gates`
  moved here. An Objective's bound is a `Thresholds` judged by `core.judge` (one judge for live and offline; a warn bound now
  works offline). robot_metrics' old names still import, with a DeprecationWarning.
- **numpy is no longer kept out** (Zach, 2026-12-12: "revert the numpy decisions for robot metrics I am fine making an
  exception here"): `tests/test_without_numpy.py` and the in-process no-numpy test are gone; numpy comes through
  robot-metrics (now `>= 0.3.0`).
