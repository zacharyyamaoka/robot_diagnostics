# Aggregate fast, compute on publish

```mermaid
flowchart LR
  read([every read, 50 to 1000 Hz]) --> update[update: fold into running sums]
  update --> state[(dx_state: plain data in the component's State)]
  state --> diag[diagnose, ~1 Hz: merge, compute, gates judge]
  diag --> records([DiagnosticRecords])
```

A servo is read 50 to 1000 times a second; nobody reads its diagnostics more than once a second. So the work splits in two:

Since 0.3.0 ([PEP 0004](../peps/0004-metrics-then-gates.md)) the two halves have Zach's names: **update** the metrics anywhere
(`update` a whole reading, `update_metric` one value), then **compute** and let the **gates judge** when you publish. A
"task" below, in the history, is a metric plus its gates; `observe` / `record` are `update` / `update_metric`.

| | `update` (every read) | `diagnose` (every publish, ~1 Hz) |
|---|---|---|
| does | folds the reading into each metric's running sums | merges the sums, computes the statistics, the gates judge them, builds records |
| costs | ~6 µs for a ServoState with the standard servo spec (`tests/test_live.py` holds it under 100 µs) | ~0.3 ms for the same spec |
| reads | one field per task (`temperature`, `header.stamp`) | `dx_state` only |
| writes | a new `dx_state` | nothing: it returns records |

Zach, Daily Note 2026-12-10: "you split like the logging of the data and then the computation you only need to compute when
you are gonna publish". It is his own old rule (like_keras archive, `how-to-make-functional.md` §"Diagnostics Integration"):
"Aggregation - Collect information at high frequency as operations occur. Computation - Calculate statistics only when needed
(e.g., on tick or when requested)."

## Why pure

"robot_diaginstics it self is basically like a pure function it self. it should emit it dx_state that you save in the state of
the component. then you can always basically compute it live each time." (same note)

- **The state is the component's.** `dx_state` is plain data (dicts, lists, numbers, strings), so it sits in a like_keras
  component's `State` beside everything else the part carries, and `get_state` / `set_state` move it with no special case: a
  twin's diagnostics continue on the real part, a live replace keeps its windows (example 15).
- **The same code runs live and offline.** `replay(spec, recording)` is `observe` and `diagnose` in a loop; it gives the
  verdicts the component published, word for word (example 13). A changed spec re-judges an old recording.
- **Nothing hides.** No task object holds a lock or a queue; a test builds a state, calls a function and reads the answer.
- **It costs nothing to be pure here.** `observe` returns a new top-level dict and a new list per touched task, sharing
  everything else; the per-read cost above includes that copy.

## Windows are time buckets, not sample queues

His old tasks kept a `deque` of the last N samples (`make_queue(queue_val, queue_type)`). A queue grows with the read rate and
is copied by every pure update. A task here splits its window (`window_s`, default 10 s) into `buckets` (default 10) and keeps a
few running numbers per bucket: n, mean and M2 (Welford) with min and max for a box chart; counts for a counter or a percent;
intervals, their sum and the longest for a rate. A read updates the newest bucket; a judgement merges the buckets still inside
the window (Chan's rule for the box chart). The state is bounded at any rate, and the statistics are exact for the samples the
window holds, which is the current bucket plus the 9 before it (between 9 and 10 s of data with the defaults).

## Not run is never ok

A task with no sample in its window says `not_run` (record level `unknown`), with a code that says why (`NoSamples`,
`NoIntervals`), and the rollup warns, with two exceptions that keep their `unknown` record but stay out of the rollup
(2026-12-10): a task **warming up** (one stamp is not yet a rate) and a task whose field the part has **never reported**
(`NotApplicable`: robot_models' GenericServo has no temperature). Once a field has been reported, its going missing warns
again. `Heartbeat` and `Staleness` always count, so a part that never answers warns. Before the first reading every task is
unknown. A task with no thresholds (a reading,
`limits_from="none"`, like the servo's `voltage`) shows its own record but stays out of the rollup: it can never warn on its
value, so a part that does not report the field is not held off ok forever. WHY: record v0's lesson, "can't tell is never
green", the rule every check in this package follows.

## Faults between two publishes are not missed

`Flags` keeps the worst code seen in each bucket. A code present now sets the level (a moteus fault 33 is an error); a code
that has cleared since is a warning for the rest of the window, with how many reads carried it. A 1 Hz publish of the latest
value alone would have missed a 60 ms fault.

## Relation to the old lk design

| his v2 design (2025) | here |
|---|---|
| `DiagnosticsConfig` dataclass, fields = task configs | a spec (`ServoDiagnostics`), fields = tasks |
| `BoxChartTask`, `ValueTask`, `CounterTask`, `PercentTask`, `EventPeriodTask` | `BoxChart`, `Value`, `Counter`, `Percent`, `Rate` (+ `Staleness`, `Heartbeat`, `Flags`) |
| `BoxChartThresholds(mean_max=DiagnosticValue(warn, error))` | `BoxChart(mean=Limits.at_most(error, warn=...))`, judged by `core.judge` |
| `self.dx.temp.append(v)` on each operation | `observe(spec, dx_state, reading, now)` on each read; the source names the field |
| `dx_tick_cb` at `dx_tick_hz` (1 Hz), no side effects | `diagnose` on the component's dx tick (`dx_hz`, 1 Hz) |
| auto `component_heartbeat` | `Diagnostics.heartbeat` (a `Heartbeat` task on every spec) |
| `dx_state` in State for get/set state | the same, now the whole truth: tasks hold no state of their own |
| tasks are objects with a lock and a queue | tasks are frozen data; the state is plain data passed in and out |

## Relation to ROS diagnostic_updater

ROS 2's `diagnostic_updater` is the same split in an object style: a node registers `DiagnosticTask`s and `FrequencyStatus` /
`TimeStampStatus` helpers, calls `tick()` on each event, and an `Updater` runs every task on a timer (1 Hz by default) and
publishes a `DiagnosticArray`. His old `common_tasks.py` names it as its inspiration. What differs here: the tasks are data, so a
spec is a value you can diff, replace and ship; the state is plain data in the component instead of inside the helper objects;
and the record is robot_msgs' `DiagnosticRecord` (the io-diagnostics record v0's levels: `unknown`, `ok`, `warn`, `error`; STALE
is derived by the observer, never sent). `Rate` is `FrequencyStatus` with the stamps' own clock and a gap bound; the window is
seconds, not a count of publishes.

### What came over from ROS (PEP 0003, 2026-12-11)

Three of diagnostic_updater's controls, kept pure:

| ROS 2 diagnostic_updater (and Zach's fork's several updaters) | here |
|---|---|
| `FrequencyStatus.tick()`, `TimeStampStatus.tick(stamp)` from any callback | `record(spec, dx_state, task, value, now)` into a task with `source=recorded` (or any task: it shares `observe`'s state) |
| several `Updater`s, each on its own period | one spec, `Task.tick` names each task's group; `diagnose(..., tick="fast")` judges one group, its rollup over that group |
| `FunctionDiagnosticTask(name, fn)` | `Check(fn=module_level_function)`, `fn(window)` -> a number against `limits`, a level tuple, a bool or a `Judged` |

Examples: [02 record from anywhere](../gallery/plot_06_record_from_anywhere.md), [03 several ticks](../gallery/plot_07_several_ticks.md),
[04 a function check](../gallery/plot_08_function_check.md).
