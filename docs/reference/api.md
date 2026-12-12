# API

<!-- WHY a docs page (Zach, 2026-12-11: "really slim it down... most of the stuff should be in the documentation"): moved
here from the README's `## API` and `## What is in it`. This page is the package's release gate: each promise below is held
by a test in tests/test_api.py, named after it ([release gate](../explanation/release-gate.md)). -->

What the package promises as of v0.1. Each line is held by a test in `tests/test_api.py`, named after it
([the release gate](../explanation/release-gate.md)). Angles in a Result that a person reads are in degrees; arrays stay SI.

**Verdicts and results** (`from robot_diagnostics import ...`)
- `PASS`, `WARN`, `FAIL`, `NOT_RUN`: the four verdicts, as the strings `pass` / `warn` / `fail` / `not_run`.
- `Thresholds(warn_low, warn_high, error_low, error_high)` (`Limits` is its old name, kept), `Thresholds.at_most(error=None, warn=None)`,
  `Thresholds.at_least(error=None, warn=None)`;
  `judge(value, limits) -> (verdict, code)`: a value equal to a bound is inside it, no value is `not_run`, no limits is a pass.
- `worst(verdicts)`: fail over not_run over warn over pass; nothing judged is `not_run`.
- `Result`: one check, judged once (`verdict`, `value`, `unit`, `limits`, `code`, `message`, `subject`, `measurements`, `payload`,
  `evidence`, `config`, `stamp`); anything but a pass must carry a `code`; a NaN value becomes `None`. `Measure`, `Evidence` ride in it.

**The registry**
- `evaluate(name, config, data, *, subject, stamp=None) -> Result`: runs one check and stamps its name and subject on the Result.
- `evaluate(..., data=None)`: `not_run` with code `NoData` for every check, never a guessed pass.
- A config of the wrong type raises `TypeError`; an unknown name raises `KeyError`.
- `names()`, `get(name) -> Spec`: the 35 `stock.*` and 5 `jtc.*` checks listed below, each with a frozen config that has defaults.
- `register(Spec(...))`: adds your own check; a taken name or an unknown family / role / hint raises `ValueError`.
- `config_from_dict(ConfigType, values)`: a config from plain data (TOML, JSON, a form); an unknown field raises `ValueError`.
- `load_toml(path, registry=None)`: registers each `[[diagnostic]]` table that names a `function`.
- `load_entry_points(registry=None)`: registers the Specs an installed package ships in entry point group `robotdx.diagnostics`.

**Records, rows, streams**
- `record.to_record(result, hardware_id="", expected_period_s=None)` / `record.from_record(record)`: a `diagnostics-record/0`
  status and back with no loss; levels `ok` / `warn` / `error` / `unknown`.
- `rows.result_row(result, parent="", vocabulary="verdict" | "level")`: one plain table row.
- `stream.windows(run, window_s, step_s)`, `stream.monitor(name, config, run, subject=, window_s=, step_s=, wall_start=None)`:
  a (Result, record) pair per window, stamped with the window's end.
- `Trajectory(t, q_rad, ...)`: one run's columns, each name ending in its unit; `.channel(name)`, `.has(name)`; your own columns in `extra`.
- A stock check whose extra is missing (Pillow, sim2real) raises `ModuleNotFoundError` naming it (install the `analysis` extra);
  numpy is always present (through robot-metrics, since 0.4.0).

**Stock checks** (`from robot_diagnostics.stock import <Name>Config`; all 35 run through `evaluate`, these have a promise of their own)
- `stock.box` (`BoxConfig`): min / max / mean / std of a channel against four `Limits`.
- `stock.sample_rate` (`RateConfig`, data `health.Stamps`): warns outside the tolerance, fails under half the expected rate, flags a dropped stretch.
- `stock.fault_codes` (`FaultCodesConfig`): a hard fault or a watchdog timeout fails; a limiter engaged warns.
- `stock.agreement` (`AgreementConfig`, data `truthfulness.Pair(reported, reference, key)`): percent / ratio / difference, or
  `mode="mismatches"`: the count and names of the keys that differ (stored config against the config of record).
- `stock.staleness` (`StalenessConfig`, data `events.EvidenceStamps`): each gate's newest evidence against its validity window; a gate
  without evidence, or with evidence older than a reset, is never green.
- `stock.tracking_error`, `stock.stop_error`: statistic of actual minus target, in mrad.
- `stock.rollup` (`RollupConfig`): a composite's verdict from its members, `caused_by` naming them; an unrun member is never a pass.
- `stock.gate_matrix` (`GateMatrixConfig`): subjects by gates; a missing cell is `not_run`.

**Did the board keep power** (`robot_diagnostics.stock.boot`)
- `BootStamp` (`boot-stamp/1`), `classify_boot(last, now, config=BootToleranceConfig()) -> BootDecision`: `SAME_BOOT`, `REBOOTED`,
  `DIFFERENT_BOARD` or `UNKNOWN`; `.kept_power` is true only on `SAME_BOOT` (unknown fails safe).
- `stock.boot_continuity` (`BootContinuityConfig`, data `(last, now)`): pass only on the same boot.

**Did the homing repeat** (`robot_diagnostics.stock.homing`)
- `HomingStamp` (`homing-stamp/1`), `compare_homing(history, now, config) -> HomingDrift`: pass on a repeat, warn past 0.05°,
  fail past 0.1° from the median of the last 5; a first homing is `not_run`; `HomingStamp.reset` accepts a change.
- `stock.homing_repeatability` (`HomingRepeatabilityConfig`, data `(history, now)`): the worst joint's deviation in degrees.
- `HomingLog(path)`, `check_and_log(stamp, log)`: compare with the robot's append-only log, then append.

**The joint trajectory controller's monitor** (`robot_diagnostics.stock.jtc`)
- `JtcMonitor(JtcConfig(), joint_names).step(JtcTick(...))`: 25 channels per tick (`CHANNELS`), plus `.events` and `.outcome`.
- `scan(config, JtcRun(ticks, joint_names))`: the same numbers over a recording; a tick's numbers never depend on a later tick.
- `jtc.collision`, `jtc.path_margin`, `jtc.tick_period`, `jtc.command_sent`, `jtc.servo_mode` (`JtcCheckConfig`).
- `coded_event(event)`, `emit_new_events(monitor, seen, emit)`: each event once as `(code, level, text, args)`, a tick's flags before its outcome.

**The catalog** (`robot_diagnostics.catalog`)
- `ENTRIES`, `entry(id)`, `config(id)`, `evaluate(id, data, subject=)`, `problems() == []`: one ready-to-run entry per part type and check.
- `gating(id, config_value=None)`: a proposed limit shows as a warning that says so and never fails, until a person sets a limit of their own.

**Live diagnostics** (`from robot_diagnostics import ...`, 0.3.0, [PEP 0004](../peps/0004-metrics-then-gates.md); the full contract: [contract](../explanation/contract.md), held by `tests/test_live*.py` and `tests/test_metrics_then_gates.py`)
- `ServoDiagnostics`, `CameraDiagnostics`, `RgbdCameraDiagnostics`, `ImuDiagnostics`, `CanBusDiagnostics`, `ComputerDiagnostics`:
  one frozen spec per robot_msgs reading type; fields are metrics (`live.Value`, `BoxChart`, `Counter`, `Percent`, `Rate`,
  `Staleness`, `Heartbeat`, `Flags`, `Trend`, `Check`: robot_metrics stats plus `source` / `title` / `tick`), `gates` is a `Gates`
  block keyed `"<metric>"` / `"<metric>.<reading>"`; None turns a metric off; a metric without a gate is tracked, never rolled up;
  `spec.with_gates({...})` tunes the gates.
- `initial_state(spec)`, `update(spec, dx_state, reading, now) -> dx_state` and `live.update_metric(spec, dx_state, name, value, now)`
  (pure, plain data, JSON-safe; `observe` / `record` are their old names), `compute(spec, dx_state, now) -> {name: StatResult}`,
  `diagnose(spec, dx_state, now, path=) -> list[DiagnosticRecord]` (rollup first; a gate that could not run is `unknown`, never `ok`;
  one warming up or on a field never reported stays out of the rollup), `replay(spec, readings)`: the verdicts a component with the
  same spec would have published.

**The package**
- Version `0.4.0`; runtime dependencies robot-msgs and robot-metrics (which brings numpy). The numpy-free guarantee of 0.2.0-0.3.0
  is dropped (Zach, 2026-12-12: "revert the numpy decisions for robot metrics I am fine making an exception here").
- `scorecard` (0.4.0): offline gates over robot_metrics' strata, `Objective` / `Gate` / `GateVerdict` / `Verdict` /
  `highest_passing` / `pendulum_gates`, moved from robot_metrics and judged with the same `Thresholds` as the live gates.

**Not promised** (present, may change without a version bump): the default threshold numbers in `defaults.py` and the catalog's
entry list; the arithmetic of the checks without a line above (camera, spectral, ISO 9283, Allan, hysteresis, fidelity, coverage: held
by the full suite against their oracles, not by this gate); the helpers in `data.py`; `rows.sample_rows` / `diff_rows`; and the
two rig-specific adapters, `adapters.rack_npz` and `adapters.bam_homed`.

## What is in it

| Module | What it holds |
|---|---|
| `robot_diagnostics` (`core`, `registry`) | `Thresholds` (`Limits`), `Result`, `Evidence`, `judge`, `worst`; the registry (`evaluate`, `register`, `names`, `load_toml`, entry points in group `robotdx.diagnostics`) |
| `robot_diagnostics.stock` | 35 stock checks: tracking and stop error, repeatability floor, model error and fidelity, coverage, sample rate, fault codes, temperature box, step response, hysteresis, ISO 9283 pose / path accuracy, Allan variance, camera (reprojection, depth plane, sharpness, marker drift), spectral, event interval, staleness, boot continuity, homing repeatability, roll-ups and gate matrices |
| `robot_diagnostics.stock.jtc` | JTC diagnostics: `JtcMonitor.step(JtcTick)` turns the target, the command sent and the state read back into 25 channels per tick (ros2 JTC error and tolerances, command sent, tick period and missed ticks, torque residual and its low-pass, lead, blocked / contact / collision, overspeed, servo timeout and fault) plus events; `scan` runs the same step over a recording; registered as `jtc.collision`, `jtc.path_margin`, `jtc.tick_period`, `jtc.command_sent`, `jtc.servo_mode` |
| `robot_diagnostics.catalog`, `defaults` | One catalog entry per part type and check, with default thresholds and where each threshold came from; a proposed limit shows but never gates |
| `robot_diagnostics.data` | `Trajectory`: a run's columns, each name ending in its unit (`q_rad`, `qd_rad_s`, `temp_c`) |
| `robot_diagnostics.live` | Live diagnostics ([PEP 0004](../peps/0004-metrics-then-gates.md)): `kinds` (robot_metrics stats bound to a source), `gates` (`Thresholds` judges, `Levels`, custom functions, `Gates`), `engine` (`update`, `update_metric`, `compute`, `judge`, `diagnose`, `merge_states`, `LiveDiagnostics`), `specs` (one per robot_msgs reading type) |
| `robot_diagnostics.stream` | Slice a live stream into windows and evaluate each (`monitor`, `windows`) |
| `robot_diagnostics.record`, `rows` | A Result as a `diagnostics-record/0` status (`to_record` / `from_record`, lossless) and as a table row |
| `robot_diagnostics.adapters.rack_npz` | Loads a recorded servo run (`.npz`) as a `Trajectory` |
| `robot_diagnostics.stock.homing` | Homing repeatability: `HomingStamp` (`homing-stamp/1`, each joint's reading at its homing reference), `HomingLog` (one append-only JSONL per robot, `~/.local/share/robot_homing/<robot>.jsonl`), `check_and_log(stamp)` (compare with the last 5, then append), frames wrapped by each encoder's power-cycle period, a stop-span change told apart from an encoder slip, `reset` to accept a change |
| `robot_diagnostics.adapters.bam_homed` | The BAM FB arm's dated `bam-homed/1` maps (`/archive/datasets/bam_rig/full_arm/homed/`) read as that homing history, read-only |
