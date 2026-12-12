# Contract

What goes in, what comes out, and what it refuses. Anything a caller may rely on is written here; anything not written here
may change. The live half is new in 0.2.0 ([PEP 0002](../peps/0002-live-diagnostics-inside-the-component.md)) and is metrics
then gates since 0.3.0 ([PEP 0004](../peps/0004-metrics-then-gates.md)); the offline
half's promises are the [API](../reference/api.md) page, each held by a test in
`tests/test_api.py` ([release gate](release-gate.md)).

```mermaid
flowchart LR
  spec([a spec + readings + now]) --> live[update / judge / diagnose]
  live --> records([dx_state, Results, DiagnosticRecords, health])
  runs([recorded runs + a config]) --> offline[stock checks: diagnose]
  offline --> result([Result per check])
  live -.-> refused{{unknown, never ok: a check that could not run}}
```

## Live: in

- **A spec**: an instance of `Diagnostics` or a subclass (`ServoDiagnostics`, `CameraDiagnostics`, `RgbdCameraDiagnostics`,
  `ImuDiagnostics`, `CanBusDiagnostics`, `ComputerDiagnostics`, or yours). Its metric fields run in declaration order; a field
  set to None is off; its `gates` block judges them. `member` picks one entry of an array-valued source (a ServoState of
  several servos).
- **A reading per `update`**: any object; a metric reads its `source` from it (a dotted path, `[index]` / `[key]`, or a getter). A
  source the reading does not carry (an exception reading it, or None) is no sample for that metric. `update_metric(spec, dx_state, name, value, now)` adds one value to one metric instead. `None` as the reading is a
  read that returned nothing.
- **`now`**: the caller's clock in seconds, non-decreasing. Windows and ages are measured on it; `Rate` alone reads the
  readings' own stamps.
- **`dx_state`**: what `initial_state` or the last `update` / `update_metric` returned (or the same data after a JSON round
  trip, or `merge_states` of several). A `dx-state/1` from before 0.3.0 is read as empty.

## Live: out

- `update(spec, dx_state, reading, now)` (and `update_metric`) returns a new `dx_state` and never changes the one it was given
  (`observe` / `record` are their old names). A metric the state lacks (a field added to the spec later) starts on its first
  value.
- `compute(spec, dx_state, now)`: `{metric: robot_metrics.stats.StatResult}`, the numbers with no verdict.
- `dx_state` is plain data that `json.loads(json.dumps(dx_state)) == dx_state` holds for, and its size does not grow with the
  read rate.
- `judge(spec, dx_state, now, path)` (`results` is its old name): the rollup's `Result` first (subject `path`), then one per
  metric (subject `<path>.<metric>`), each with its value, unit, limits, measurements and the metric as config. Pure. A
  metric's verdict is its worst gate's; the first gate with that verdict names the code.
- `diagnose(...)`: the same as robot_msgs `DiagnosticRecord`s: level `ok` / `warn` / `error`, and `unknown` for a task that
  could not run (never `ok`); a code on everything that is not ok, `<Metric>.<Reason>` (`Temperature.MaxAboveWarnLimit`,
  `ServoFault.33`). The rollup's code is its worst metric's code.
- The rollup: any check failing fails it; any check warning or unable to run warns it; else ok (`stock.rollup`'s rule). A
  check is a metric with a gate; a metric with no gate (or only `shown` gates) has its own record and stays out of the rollup. So do a
  check still warming up (`Judged.warming_up`: one stamp is no rate yet) and a check on a field the part has never reported
  (`<Metric>.NotApplicable`); both keep an `unknown` record and are listed in the rollup's message as "not judged". A field
  that was reported and went missing counts (`NoSamples` warns). `Heartbeat` and `Staleness` always count
  (`liveness`), so a part that never answers still warns.
- Messages show angles and angular rates in degrees (`rad` -> `deg`, `rad/s` -> `deg/s`, `mrad` -> `deg`; `robot_metrics.stats.display`);
  values, limits and state stay SI.
- A gate whose owner is `agent` or `proposed` never fails: its fail is a warning whose code says `Proposed`.
- `health_of(rollup)`: a like_keras `health(level, code)` pair; `unknown` becomes `warn`.
- `replay(spec, readings, dx_hz=1.0, now=)`: the results a component with the same spec and tick would have published.
- Runtime needs: robot_metrics' `stats` (which use numpy), and robot_msgs to build a `DiagnosticRecord`. Never like_keras.

## Live: refuses (and says why)

- A gate whose owner (or a metric whose `limits_from`) is not one of `his`, `his code`, `agent`, `proposed`, `none`, `contract`: `ValueError`.
- A window that is not a positive number of seconds, or fewer than one bucket: `ValueError`.
- A source that is not a path, a getter or None, or a malformed path: `TypeError` / `ValueError` when the metric is built.
- A gate key that is not `"<metric>"` or `"<metric>.<reading>"`; a judge that is not `Thresholds`, `Levels` or a module-level
  function (a lambda never compares equal): `ValueError` / `TypeError`.
- `Thresholds` out of order (`error_low <= warn_low <= warn_high <= error_high`): `ValueError` (core).
- A `BoxChart` headline it does not compute (min, max, mean, std, rms, its percentiles); a `Flags` `unlisted` other than ok, warn, error: `ValueError`.

## Offline

`diagnose(config, data) -> Result` over recorded runs, the registry, the catalog, records and roll-ups: see the
[API](../reference/api.md) page. The arithmetic needs the `analysis` extra (numpy, Pillow,
robot-metrics, sim2real); without it every module still imports and every check registers, and running one raises
`ModuleNotFoundError` naming the missing package.
