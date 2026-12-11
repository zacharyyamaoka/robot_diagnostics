# Contract

What goes in, what comes out, and what it refuses. Anything a caller may rely on is written here; anything not written here
may change. The live half is new in 0.2.0 ([PEP 0002](../peps/0002-live-diagnostics-inside-the-component.md)); the offline
half's promises are the README's [API](https://github.com/zacharyyamaoka/robot_diagnostics#api), each held by a test in
`tests/test_api.py` ([release gate](release-gate.md)).

## Live: in

- **A spec**: an instance of `Diagnostics` or a subclass (`ServoDiagnostics`, `CameraDiagnostics`, `RgbdCameraDiagnostics`,
  `ImuDiagnostics`, `CanBusDiagnostics`, `ComputerDiagnostics`, or yours). Its task fields run in declaration order; a field
  set to None is off. `member` picks one entry of an array-valued source (a ServoState of several servos).
- **A reading per call**: any object; a task reads its `source` from it (a dotted path, `[index]` / `[key]`, or a getter). A
  source the reading does not carry (an exception reading it, or None) is no sample for that task. `None` as the reading is a
  read that returned nothing.
- **`now`**: the caller's clock in seconds, non-decreasing. Windows and ages are measured on it; `Rate` alone reads the
  readings' own stamps.
- **`dx_state`**: what `initial_state` or the last `observe` returned (or the same data after a JSON round trip).

## Live: out

- `observe(spec, dx_state, reading, now)` returns a new `dx_state` and never changes the one it was given. A task the state
  lacks (a field added to the spec later) starts on its first read.
- `dx_state` is plain data that `json.loads(json.dumps(dx_state)) == dx_state` holds for, and its size does not grow with the
  read rate.
- `results(spec, dx_state, now, path)`: the rollup's `Result` first (subject `path`), then one per task (subject
  `<path>.<task>`), each with its value, unit, limits, measurements and the task as config. Pure.
- `diagnose(...)`: the same as robot_msgs `DiagnosticRecord`s: level `ok` / `warn` / `error`, and `unknown` for a task that
  could not run (never `ok`); a code on everything that is not ok, `<Task>.<Reason>` (`Temperature.MaxAboveWarnLimit`,
  `ServoFault.33`). The rollup's code is its worst task's code.
- The rollup: any check failing fails it; any check warning or unable to run warns it; else ok (`stock.rollup`'s rule). A
  check is a task with thresholds; a reading (`limits_from="none"`) has its own record and stays out of the rollup. So do a
  check still warming up (`Judged.warming_up`: one stamp is no rate yet) and a check on a field the part has never reported
  (`<Task>.NotApplicable`); both keep an `unknown` record and are listed in the rollup's message as "not judged". A field
  that was reported and went missing counts (`NoSamples` warns). `Heartbeat` and `Staleness` always count
  (`liveness`), so a part that never answers still warns.
- Messages show angles and angular rates in degrees (`rad` -> `deg`, `rad/s` -> `deg/s`, `mrad` -> `deg`; `tasks.display`);
  values, limits and state stay SI.
- A threshold whose `limits_from` is `agent` or `proposed` never fails: its fail is a warning whose code says `Proposed`.
- `health_of(rollup)`: a like_keras `health(level, code)` pair; `unknown` becomes `warn`.
- `replay(spec, readings, dx_hz=1.0, now=)`: the results a component with the same spec and tick would have published.
- Runtime needs: the standard library, and robot_msgs to build a `DiagnosticRecord`. Never like_keras, never numpy in our code.

## Live: refuses (and says why)

- A task whose `limits_from` is not one of `his`, `his code`, `agent`, `proposed`, `none`, `contract`: `ValueError`.
- A window that is not a positive number of seconds, or fewer than one bucket: `ValueError`.
- A source that is not a path, a getter or None, or a malformed path: `TypeError` / `ValueError` when the task is built.
- `Limits` out of order (`error_low <= warn_low <= warn_high <= error_high`): `ValueError` (core).
- A `BoxChart` headline other than min, max, mean, std; a `Flags` `unlisted` other than ok, warn, error: `ValueError`.

## Offline

`diagnose(config, data) -> Result` over recorded runs, the registry, the catalog, records and roll-ups: see the README's
[API](https://github.com/zacharyyamaoka/robot_diagnostics#api). The arithmetic needs the `analysis` extra (numpy, Pillow,
robot-metrics, sim2real); without it every module still imports and every check registers, and running one raises
`ModuleNotFoundError` naming the missing package.
