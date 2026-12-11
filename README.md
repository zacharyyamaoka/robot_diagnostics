# Robot Diagnostics (RobotDx)

Robot diagnostics as pure functions. A diagnostic is `diagnose(config, data) -> Result`: the config is a frozen dataclass (thresholds,
windows, which channel), the data is a window of arrays or rows, and the Result carries the number, the verdict
(`pass` / `warn` / `fail` / `not_run`), the limits it was judged against and its evidence. Computing the number and checking it against a
threshold are two separate steps, so one metric serves any limit.

```bash
pip install robot-diagnostics            # the core: stdlib only
pip install 'robot-diagnostics[stock]'   # + numpy, Pillow, robot-metrics, sim2real: what the stock checks compute with
```

```python
import numpy as np
from robot_diagnostics import Limits, evaluate
from robot_diagnostics.data import Trajectory
from robot_diagnostics.stock import BoxConfig

t = np.arange(0.0, 10.0, 0.01)
run = Trajectory(t=t, q_rad=np.zeros(t.size), temp_c=55.0 + t, run="r1")
result = evaluate("stock.box", BoxConfig(max=Limits.at_most(70.0, warn=60.0)), [run], subject="arm/joint3")
print(result.verdict, result.code, round(result.value, 2), result.unit)
```

```
warn MaxAboveWarnLimit 64.99 Cel
```

## What is in it

| Module | What it holds |
|---|---|
| `robot_diagnostics` (`core`, `registry`) | `Limits`, `Result`, `Evidence`, `judge`, `worst`; the registry (`evaluate`, `register`, `names`, `load_toml`, entry points in group `robotdx.diagnostics`) |
| `robot_diagnostics.stock` | 35 stock checks: tracking and stop error, repeatability floor, model error and fidelity, coverage, sample rate, fault codes, temperature box, step response, hysteresis, ISO 9283 pose / path accuracy, Allan variance, camera (reprojection, depth plane, sharpness, marker drift), spectral, event interval, staleness, boot continuity, homing repeatability, roll-ups and gate matrices |
| `robot_diagnostics.stock.jtc` | JTC diagnostics: `JtcMonitor.step(JtcTick)` turns the target, the command sent and the state read back into 25 channels per tick (ros2 JTC error and tolerances, command sent, tick period and missed ticks, torque residual and its low-pass, lead, blocked / contact / collision, overspeed, servo timeout and fault) plus events; `scan` runs the same step over a recording; registered as `jtc.collision`, `jtc.path_margin`, `jtc.tick_period`, `jtc.command_sent`, `jtc.servo_mode` |
| `robot_diagnostics.catalog`, `defaults` | One catalog entry per part type and check, with default thresholds and where each threshold came from; a proposed limit shows but never gates |
| `robot_diagnostics.data` | `Trajectory`: a run's columns, each name ending in its unit (`q_rad`, `qd_rad_s`, `temp_c`) |
| `robot_diagnostics.part`, `component` | A part's readings -> its catalog diagnostics: the pure `diagnose_part` and the like_keras component `PartDiagnostics` over it ([below](#part-diagnostics-like_keras)) |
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
- The core needs no numpy: the package imports, lists, configures, judges and writes records with the standard library alone;
  only running a stock check's arithmetic raises `ModuleNotFoundError` naming the missing package.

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

**The package**
- Version `0.1.0`, no runtime dependencies.

**Not promised** (present, may change without a version bump): the default threshold numbers in `defaults.py` and the catalog's
entry list; the arithmetic of the checks without a line above (camera, spectral, ISO 9283, Allan, hysteresis, fidelity, coverage: held
by the full suite against their oracles, not by this gate); the helpers in `data.py`; `rows.sample_rows` / `diff_rows`; and the
two rig-specific adapters, `adapters.rack_npz` and `adapters.bam_homed`.

## Part diagnostics (like_keras)

`robot_diagnostics.component.PartDiagnostics` turns a robot part's state stream into that part type's catalog diagnostics. It is a
like_keras component: `read` in (the part's `read` port), `diagnostics` out (robot_msgs `DiagnosticRecord`: the rollup, then one per
check), `health` from the rollup, and each changed verdict once as the coded event `diagnostics.verdict` on its log. It only buffers
and wires; the work is the pure `robot_diagnostics.part.diagnose_part(part_type, rows, subject=)`, which runs the part type's catalog
entries (their stock check and default limits) on a window of readings. No new check arithmetic.

```bash
pip install 'robot-diagnostics[stock,like-keras]'
```

```python
import like_keras as lk
from like_keras.part import part_component
from robot_diagnostics.component import PartDiagnostics

with lk.System("bench") as bench:
    joint = part_component(servo)                      # any robot_models servo part
    dx = PartDiagnostics(part_type=("servo", "bldc_driver"), subject="bench.j1", window_s=2.0, step_s=1.0)
    dx(read=joint.read)
```

- A check whose reading fields are missing is `not_run` with code `MissingChannels` naming them, never a pass. A robot_msgs
  `ServoState` has no commanded target, so tracking and stop error stay `not_run` on a servo's readings alone.
- Checks a reading stream cannot feed (repeats, a twin, a known load, events) are listed in `PartDiagnosis.skipped`, not judged.
- Which reading fields each part type's checks need: [docs/explanation/part-diagnostics.md](docs/explanation/part-diagnostics.md).

`examples/part_diagnostics.py`: driver_moteus' firmware twin (no device) held still at 50 Hz while its board heats 4 Cel/s from 40 Cel:

```bash
env -u VIRTUAL_ENV uv run --directory /home/bam/robot_diagnostics --extra stock --extra like-keras --extra part-sim python examples/part_diagnostics.py
```

```
verdict changes (the coded events on dx's log port):
  bench.j1 tracking error RMS: none -> not_run (MissingChannels)
  bench.j1 tracking error p95 / max: none -> not_run (MissingChannels)
  bench.j1 stop error p90: none -> not_run (MissingChannels)
  bench.j1 feedback share: none -> not_run (MissingChannels)
  bench.j1 coverage q x qd (x qdd): none -> warn 0.003906 1 (ProposedBelowErrorLimit)
  bench.j1 fault and limiter codes: none -> pass 0 1
  bench.j1 board temperature: none -> pass 44 Cel
  bench.j1 bus voltage: none -> warn 24 V (ProposedMinBelowErrorLimit)
  bench.j1 command / telemetry rate: none -> pass 50 Hz
  bench.j1 share of rows on the torque cap: none -> pass 0 1
  bench.j1 torque ripple (cogging): none -> pass 0 N.m
  bench.j1 servo+bldc_driver diagnostics: none -> warn 5 1 (MembersDegraded)
  bench.j1 board temperature: pass -> warn 60 Cel (MeanAboveWarnLimit)
  bench.j1 board temperature: warn -> fail 72 Cel (MaxAboveErrorLimit)
  bench.j1 servo+bldc_driver diagnostics: warn -> fail 4 1 (MembersFailing)

last evaluation, 101 readings carrying t, q_rad, qd_rad_s, tau_nm, temp_c, v_bus_v, fault:
  servo.tracking_rms     not_run                 MissingChannels
  servo.tracking_peak    not_run                 MissingChannels
  servo.stop_error       not_run                 MissingChannels
  servo.feedback_share   not_run                 MissingChannels
  servo.coverage         warn     0.003906 1     ProposedBelowErrorLimit
  driver.faults          pass     0 1            
  driver.board_temp      fail     76 Cel         MaxAboveErrorLimit
  driver.bus_voltage     warn     24 V           ProposedMinBelowErrorLimit
  driver.loop_rate       pass     50 Hz          
  driver.saturation      pass     0 1            
  driver.ripple          pass     0 N.m          
  stock.rollup           fail     4 1            MembersFailing
skipped (need inputs a reading stream does not carry): servo.hold_effort, servo.floor, servo.twin_fidelity, servo.torque_fidelity, servo.floor_split, servo.twin_split, servo.rest_offset, servo.twin_fidelity_split, servo.torque_truth_load, servo.torque_truth_kt, servo.envelope, servo.thermal, servo.warm_cold, servo.live_reid, servo.mttf, driver.link_loss, driver.config
dx health: error Diagnostics.MembersFailing
```

The bus voltage warns because the catalog's proposed 30 to 45 V band is a 36 V supply's and the twin runs at 24 V; a proposed limit
warns and never fails. Coverage warns because a joint held still visits one cell of its envelope.

## Dependencies

The core (`core`, `registry`, `record`, `rows`, `catalog`, `defaults`) imports nothing outside the standard library, so a host can list,
configure and record every diagnostic without numpy. The `stock` extra adds what the checks compute with, imported on first use:
without it every module still imports and every check still registers, and running one raises `ModuleNotFoundError` naming the missing
package, which a host reports as `not_run`. The `like-keras` extra adds like_keras and robot_msgs for
`robot_diagnostics.component`, which `import robot_diagnostics` never imports.

robot-metrics and sim2real are not on PyPI yet; until they are, install them from their repos to use the checks that call them
(tracking / stop error and the limiter shares go through robot-metrics; the floor, model error, fidelity, the move / hold split and
coverage go through sim2real).

## Tests

```bash
env -u VIRTUAL_ENV uv run --directory /home/bam/robot_diagnostics --extra test --extra stock --extra like-keras --extra part-sim python -m pytest -q
```

Without `like-keras` the component tests skip; without `part-sim` (or the driver_moteus checkout, `DRIVER_MOTEUS_SRC`) the firmware-twin
test skips.

Tests that need the rack's recorded runs, OpenCV or SciPy skip, naming what is missing.

## Release gate

v0.1 is released when every promise in [API](#api) passes its test and the full suite is green twice from a clean environment.
The promise by promise table, the evidence that the gate can fail and what it does not cover:
[docs/explanation/release-gate.md](docs/explanation/release-gate.md). Rerun the gate:

```bash
env -u VIRTUAL_ENV uv run --directory /home/bam/robot_diagnostics --extra test --extra stock python -m pytest -q tests/test_api.py
```

## Provenance

Split out of io-diagnostics (the RobotDx app, where it was the `robotdx.diagnostics` package) at io-diagnostics commit `b64d85a`, with
its history kept (`git filter-repo`). The app now depends on this package. `robotdx.diagnostics` stays the record `source` and the entry
point group, so records written before the split read the same.

MIT licence.
