# Tutorial: log, then compute on a tick

Live diagnostics are two calls in any Python loop:

1. **Log** as things happen: `observe(spec, dx_state, reading, now)` folds a whole reading into every task, and
   `record(spec, dx_state, task, value, now)` logs one value into one task from anywhere else. Both are cheap (a few running
   sums per task, no statistics) and return a new plain-data `dx_state`.
2. **Compute** on a tick: `diagnose(spec, dx_state, now, path=)` merges the sums, judges the thresholds and returns robot_msgs
   `DiagnosticRecord`s, the part's rollup first. Call it when you publish (1 Hz, or one rate per tick group).

Nothing here needs a component, a node or a thread. Each step below is one example in the [gallery](../gallery/index.md); the
outputs are what that code printed, captured by `tools/capture_example_outputs.py`. Wiring it into a like_keras component comes
last, as one way to run the same two calls.

## 1. Install

```bash
pip install "robot-diagnostics @ git+https://github.com/zacharyyamaoka/robot_diagnostics"
```

It brings robot_msgs (the readings and the records) and nothing else.

## 2. A spec is pure data

```python
from robot_diagnostics import ServoDiagnostics

spec = ServoDiagnostics()
print([name for name, _ in spec.tasks()])
print(spec.temperature.max, spec.temperature.limits_from)
```

```text
['heartbeat', 'stamp', 'rate', 'temperature', 'voltage', 'fault']
Limits(warn_low=None, warn_high=60.0, error_low=None, error_high=70.0) his code
```

Each field is a named task: what it reads (`temperature`, `header.stamp`, `fault`), its thresholds and where they came from.
The [standard specs](../reference/specs.md) page lists every one.

## 3. Log every read, compute once a second

```python
--8<-- "examples/plot_01_servo_in_5_minutes.py:12:42"
```

What it printed: the last tick in full, then the rollup every 5 s as the servo warms from 45 to 75 Cel.

```text
--8<-- "docs/outputs/plot_01_servo_in_5_minutes.txt"
```

- The first tick is **ok**: one reading is not yet a read rate, so the `rate` record is `unknown` (`Rate.NoIntervals`, never
  ok) and the rollup lists it under "not judged: rate (warming up)" instead of warning.
- The temperature task judges the last 10 s: the window's **mean** passes 55 Cel (warn) before its **max** passes 60.
- The rollup's code is its worst task's, so a health dashboard shows `Temperature.MaxAboveErrorLimit`, not "1 member failing".

![the temperature with one verdict per tick](../gallery/images/mkd_glr_plot_01_servo_in_5_minutes_001.png)

## 4. Log from anywhere: `record`

Not everything worth watching arrives as a reading: a planner callback, a publisher, a loop that never calls `read`. Give the
task `source=recorded` and log into it by name; `observe` leaves it alone, and the same `diagnose` judges it beside the
reading's tasks. It is ROS diagnostic_updater's `FrequencyStatus.tick()`, as a pure function.

```python
--8<-- "examples/plot_02_record_from_anywhere.py:25:56"
```

```text
--8<-- "docs/outputs/plot_02_record_from_anywhere.txt"
```

![a planner callback's time and rate, judged with the servo](../gallery/images/mkd_glr_plot_02_record_from_anywhere_001.png)

## 5. Several ticks

Each task names its tick group (`tick="fast"`, default `"dx"`). `diagnose(..., tick="fast")` judges that group alone and rolls
up over it; leaving `tick` out judges every task. `replay` runs one rate per group over a recording.

```python
--8<-- "examples/plot_03_several_ticks.py:25:44"
```

```text
--8<-- "docs/outputs/plot_03_several_ticks.txt"
```

![a fast and a slow tick over one spec](../gallery/images/mkd_glr_plot_03_several_ticks_001.png)

## 6. Any function as a check

`Check(fn=...)` wraps a module-level function of the window's samples. Return a number (judged against `limits`), a
`(level, message)` or `(level, code, message)`, a bool, a `Judged`, or None for "could not tell". A function that raises is
reported as not run, never a crash.

```python
--8<-- "examples/plot_04_function_check.py:28:48"
```

```text
--8<-- "docs/outputs/plot_04_function_check.txt"
```

![two function checks on one servo](../gallery/images/mkd_glr_plot_04_function_check_001.png)

## 7. Where next

- [Change thresholds](../how-to/change-thresholds.md): `dataclasses.replace(spec.temperature, max=Limits.at_most(90.0))`.
- [Extend a spec for your part](../how-to/extend-a-spec.md): `class MoteusServoDiagnostics(ServoDiagnostics)`.
- [Write your own task kind](../how-to/custom-task-kind.md), when a `Check` function is not enough (a kHz source).
- [Replay a recording offline](../how-to/replay-offline.md): the same verdicts, from a recording.
- Why it is built this way: [aggregate fast, compute on publish](../explanation/aggregate-then-compute.md).
- **One way to wire it:** [a like_keras component](../how-to/like-keras-component.md) keeps `dx_state` in its State, calls
  `observe` in its read and `diagnose` on a 1 Hz dx tick.
