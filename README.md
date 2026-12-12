# robot-diagnostics (RobotDx)

<!-- WHY this README is light (Zach, 2026-12-10, package_template): it is the repo's map of content — what it is, how to start,
where everything else lives. The docs home includes the marked sections below verbatim (pymdownx.snippets), so they are
written once. Headings are the package standard: keep them. The API section is this package's release gate (tests/test_api.py). -->

<!-- --8<-- [start:overview] -->
**A part's robot_msgs readings in -> live diagnostics out; offline checks over recorded runs.**

Robot diagnostics as pure functions. **Live**, inside a part's component: a spec per robot_msgs reading type (pure data:
named tasks with thresholds), `observe` on every read into a plain-data `dx_state` the component keeps in its State, and
`diagnose` only when publishing (a 1 Hz tick), giving robot_msgs `DiagnosticRecord`s; `record` logs one value from anywhere,
tasks can be judged on several ticks, and any function can be a check (`Check`). **Offline**: stock checks
`diagnose(config, data) -> Result` (tracking and stop error, ISO 9283, fidelity, coverage, camera, homing, JTC ...) over runs.

📖 **[Docs](https://zacharyyamaoka.github.io/robot_diagnostics/)** · [Gallery](https://zacharyyamaoka.github.io/robot_diagnostics/gallery/) · [Contract](https://zacharyyamaoka.github.io/robot_diagnostics/explanation/contract/) · [Decisions](https://zacharyyamaoka.github.io/robot_diagnostics/peps/)
<!-- --8<-- [end:overview] -->

## Install

<!-- --8<-- [start:install] -->
```bash
pip install "robot-diagnostics @ git+https://github.com/zacharyyamaoka/robot_diagnostics"
pip install "robot-diagnostics[analysis] @ git+https://github.com/zacharyyamaoka/robot_diagnostics"
```
The first is live diagnostics (it brings robot-msgs); `[analysis]` adds the offline checks' numpy, Pillow, robot-metrics and
sim2real.
<!-- --8<-- [end:install] -->

## Quick start

<!-- --8<-- [start:quickstart] -->
```python
import numpy as np
from robot_msgs.control import ServoState
from robot_msgs.std import Header

from robot_diagnostics import ServoDiagnostics, diagnose, initial_state, observe

spec = ServoDiagnostics()          # pure data: named tasks
dx_state = initial_state(spec)     # plain data: keep it in State
for i in range(500):               # every read: aggregate
    now = i * 0.02
    reading = ServoState(name=("j1",), position=np.zeros(1), temperature=np.array([40.0 + 0.05 * i]),
                         voltage=np.array([24.0]), fault=np.array([0]), header=Header(stamp=now))
    dx_state = observe(spec, dx_state, reading, now)
# when publishing (a 1 Hz tick): the rollup, then one record per task
for record in diagnose(spec, dx_state, now, path="bench.j1"):
    print(record.level, record.path, record.code)
```

```text
warn bench.j1 Temperature.MaxAboveWarnLimit
ok bench.j1.heartbeat 
ok bench.j1.stamp 
ok bench.j1.rate 
warn bench.j1.temperature Temperature.MaxAboveWarnLimit
ok bench.j1.voltage 
ok bench.j1.fault 
```
<!-- --8<-- [end:quickstart] -->

## Scope

<!-- --8<-- [start:scope] -->
**In scope:**

- A part's live health from its own readings: a standard spec per robot_msgs reading type (servo, camera, RGBD camera, IMU,
  CAN bus, computer), extended per part, aggregated on every read and judged when published.
- Offline checks over recorded runs: a diagnostic = a metric + a threshold, with a registry, a catalog of part types and their
  default limits, records (RobotDx's `diagnostics-record/0`) and roll-ups.

**Out of scope, and where to look instead:**

- The component that holds `dx_state` and publishes on a tick: yours, or [robot_components](https://github.com/zacharyyamaoka/robot_components)' `PartComponent` (like_keras).
- Reading a driver, the message types: [robot_msgs](https://github.com/zacharyyamaoka/robot_msgs), the drivers.
- A dashboard of the records: io-diagnostics (RobotDx).
- The metric formulas the offline checks share: robot_metrics, sim2real.
<!-- --8<-- [end:scope] -->

## Docs

<!-- --8<-- [start:docs-map] -->
| | |
|---|---|
| [Tutorial](https://zacharyyamaoka.github.io/robot_diagnostics/tutorial/) | log, then compute on a tick: the two calls in a plain loop |
| [Gallery](https://zacharyyamaoka.github.io/robot_diagnostics/gallery/) | 11 runnable examples: servo, record from anywhere, several ticks, a function check, camera, thresholds, moteus, custom task, replay, this computer, and last a like_keras component |
| [How-to](https://zacharyyamaoka.github.io/robot_diagnostics/how-to/) | change thresholds, extend a spec, write a task kind, replay offline, wire a like_keras component |
| [Reference](https://zacharyyamaoka.github.io/robot_diagnostics/reference/) | the API, and every standard spec's tasks and default thresholds, generated from the code |
| [Explanation](https://zacharyyamaoka.github.io/robot_diagnostics/explanation/) | why: [aggregate fast, compute on publish](https://zacharyyamaoka.github.io/robot_diagnostics/explanation/aggregate-then-compute/), the [contract](https://zacharyyamaoka.github.io/robot_diagnostics/explanation/contract/), the [decisions](https://zacharyyamaoka.github.io/robot_diagnostics/peps/) |
<!-- --8<-- [end:docs-map] -->

## What is in it

| Module | What it holds |
|---|---|
| `robot_diagnostics` (`core`, `registry`) | `Limits`, `Result`, `Evidence`, `judge`, `worst`; the registry (`evaluate`, `register`, `names`, `load_toml`, entry points in group `robotdx.diagnostics`) |
| `robot_diagnostics.stock` | 35 stock checks: tracking and stop error, repeatability floor, model error and fidelity, coverage, sample rate, fault codes, temperature box, step response, hysteresis, ISO 9283 pose / path accuracy, Allan variance, camera (reprojection, depth plane, sharpness, marker drift), spectral, event interval, staleness, boot continuity, homing repeatability, roll-ups and gate matrices |
| `robot_diagnostics.stock.jtc` | JTC diagnostics: `JtcMonitor.step(JtcTick)` turns the target, the command sent and the state read back into 25 channels per tick (ros2 JTC error and tolerances, command sent, tick period and missed ticks, torque residual and its low-pass, lead, blocked / contact / collision, overspeed, servo timeout and fault) plus events; `scan` runs the same step over a recording; registered as `jtc.collision`, `jtc.path_margin`, `jtc.tick_period`, `jtc.command_sent`, `jtc.servo_mode` |
| `robot_diagnostics.catalog`, `defaults` | One catalog entry per part type and check, with default thresholds and where each threshold came from; a proposed limit shows but never gates |
| `robot_diagnostics.data` | `Trajectory`: a run's columns, each name ending in its unit (`q_rad`, `qd_rad_s`, `temp_c`) |
| `robot_diagnostics.live` | Live diagnostics: a spec per robot_msgs reading type (`ServoDiagnostics`, `CameraDiagnostics`, ...), `observe` on every read into a plain-data `dx_state`, `diagnose` when publishing ([PEP 0002](docs/peps/0002-live-diagnostics-inside-the-component.md)) |
| `robot_diagnostics.stream` | Slice a live stream into windows and evaluate each (`monitor`, `windows`) |
| `robot_diagnostics.record`, `rows` | A Result as a `diagnostics-record/0` status (`to_record` / `from_record`, lossless) and as a table row |
| `robot_diagnostics.adapters.rack_npz` | Loads a recorded servo run (`.npz`) as a `Trajectory` |
| `robot_diagnostics.stock.homing` | Homing repeatability: `HomingStamp` (`homing-stamp/1`, each joint's reading at its homing reference), `HomingLog` (one append-only JSONL per robot, `~/.local/share/robot_homing/<robot>.jsonl`), `check_and_log(stamp)` (compare with the last 5, then append), frames wrapped by each encoder's power-cycle period, a stop-span change told apart from an encoder slip, `reset` to accept a change |
| `robot_diagnostics.adapters.bam_homed` | The BAM FB arm's dated `bam-homed/1` maps (`/archive/datasets/bam_rig/full_arm/homed/`) read as that homing history, read-only |

## API

What the package promises as of v0.1. Each line is held by a test in `tests/test_api.py`, named after it
([the release gate](docs/explanation/release-gate.md)). Angles in a Result that a person reads are in degrees; arrays stay SI.

**Verdicts and results** (`from robot_diagnostics import ...`)
- `PASS`, `WARN`, `FAIL`, `NOT_RUN`: the four verdicts, as the strings `pass` / `warn` / `fail` / `not_run`.
- `Limits(warn_low, warn_high, error_low, error_high)`, `Limits.at_most(error, warn=None)`, `Limits.at_least(error, warn=None)`;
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
- Our code needs no numpy: the package imports, lists, configures, judges and writes records with the standard library alone;
  only running a stock check's arithmetic raises `ModuleNotFoundError` naming the missing package (install the `analysis` extra).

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

**Live diagnostics** (`from robot_diagnostics import ...`, 0.2.0; the full contract: [docs/explanation/contract.md](docs/explanation/contract.md), held by `tests/test_live.py`)
- `ServoDiagnostics`, `CameraDiagnostics`, `RgbdCameraDiagnostics`, `ImuDiagnostics`, `CanBusDiagnostics`, `ComputerDiagnostics`:
  one frozen spec per robot_msgs reading type; fields are named tasks (`live.Value`, `BoxChart`, `Counter`, `Percent`, `Rate`,
  `Staleness`, `Heartbeat`, `Flags`, or any `TaskKind`); None turns a task off.
- `initial_state(spec)`, `observe(spec, dx_state, reading, now) -> dx_state` (pure, plain data, JSON-safe),
  `diagnose(spec, dx_state, now, path=) -> list[DiagnosticRecord]` (rollup first; a task that could not run is `unknown`, never `ok`;
  one warming up or on a field never reported stays out of the rollup),
  `replay(spec, readings)`: the verdicts a component with the same spec would have published.

**The package**
- Version `0.2.0`; one runtime dependency, robot-msgs. Our own modules import with the standard library alone.

**Not promised** (present, may change without a version bump): the default threshold numbers in `defaults.py` and the catalog's
entry list; the arithmetic of the checks without a line above (camera, spectral, ISO 9283, Allan, hysteresis, fidelity, coverage: held
by the full suite against their oracles, not by this gate); the helpers in `data.py`; `rows.sample_rows` / `diff_rows`; and the
two rig-specific adapters, `adapters.rack_npz` and `adapters.bam_homed`.

## Dependencies

One runtime dependency, robot-msgs: the readings live diagnostics read and the `DiagnosticRecord` they return. Our own modules
import with the standard library alone (`tests/test_without_numpy.py` proves it in an environment holding this package only).
The `analysis` extra (`stock` is its old name, kept) adds what the offline checks compute with, imported on first use: without
it every module still imports and every check still registers, and running one raises `ModuleNotFoundError` naming the
missing package, which a host reports as `not_run`. like_keras is never a dependency: the examples and robot_components carry it.

robot-metrics and sim2real are not on PyPI yet; until they are, install them from their repos to use the checks that call them
(tracking / stop error and the limiter shares go through robot-metrics; the floor, model error, fidelity, the move / hold split and
coverage go through sim2real).

## Tests

```bash
env -u VIRTUAL_ENV uv run --directory /home/bam/robot_diagnostics --group dev --extra test --extra analysis python -m pytest -q
```

The examples (the docs gallery) and the docs site, built strictly:

```bash
env -u VIRTUAL_ENV uv run --directory /home/bam/robot_diagnostics --group dev --group docs mkdocs build --strict
```

Tests that need the rack's recorded runs, OpenCV or SciPy skip, naming what is missing.

## Decisions

One record per real decision, in [`docs/peps/`](docs/peps/) (newest first; all of them on the
[docs site](https://zacharyyamaoka.github.io/robot_diagnostics/peps/)).

<!-- package-graph:decisions — generated from docs/peps frontmatter by tools/package_graph.py -->
- [0002 · Live diagnostics live inside the part's component: pure specs per robot_msgs type, observe every read, diagnose on a 1 Hz tick](docs/peps/0002-live-diagnostics-inside-the-component.md) — accepted, 2026-12-10
- [0001 · robot-diagnostics follows the package standard (package_template)](docs/peps/0001-adopt-the-package-standard.md) — accepted, 2026-12-10
<!-- /package-graph:decisions -->

## Built on

<!-- --8<-- [start:built-on] -->
<!-- package-graph:built-on — generated from package.toml by tools/package_graph.py; edit package.toml -->
| Part | Kind | Used for |
|---|---|---|
| [robot-msgs](https://github.com/zacharyyamaoka/robot_msgs) | ours | the readings it reads (ServoState, Image, RgbdFrame, Imu, CanBusStatus, Metrics) and the DiagnosticRecord it returns |
| [like_keras](https://github.com/zacharyyamaoka/like_keras) | ours | the component the examples keep dx_state in (dev and docs only; the library never imports it) |
| [robot-metrics](https://github.com/zacharyyamaoka/robot_metrics) | ours | the formulas the offline servo checks share (the analysis extra) |
| [sim2real](https://github.com/zacharyyamaoka/sim2real) | ours | the fidelity, floor and coverage arithmetic of the offline checks (the analysis extra) |
| [numpy](https://numpy.org/) | stock | the offline checks' arithmetic (the analysis extra); never the live path |
<!-- /package-graph:built-on -->
<!-- --8<-- [end:built-on] -->

## Used by

<!-- --8<-- [start:used-by] -->
<!-- package-graph:used-by — generated from the other packages' built_on by tools/package_graph.py; never hand-edit -->
_No package under the scanned roots lists this one in its `built_on` yet._
<!-- /package-graph:used-by -->
<!-- --8<-- [end:used-by] -->

## Release gate

v0.1 is released when every promise in [API](#api) passes its test and the full suite is green twice from a clean environment.
The promise by promise table, the evidence that the gate can fail and what it does not cover:
[docs/explanation/release-gate.md](docs/explanation/release-gate.md). Rerun the gate:

```bash
env -u VIRTUAL_ENV uv run --directory /home/bam/robot_diagnostics --extra test --extra analysis python -m pytest -q tests/test_api.py
```

## Provenance

Split out of io-diagnostics (the RobotDx app, where it was the `robotdx.diagnostics` package) at io-diagnostics commit `b64d85a`, with
its history kept (`git filter-repo`). The app now depends on this package. `robotdx.diagnostics` stays the record `source` and the entry
point group, so records written before the split read the same.

MIT licence.
