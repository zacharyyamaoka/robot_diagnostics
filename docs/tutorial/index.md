# Tutorial: metrics, then gates

Live diagnostics are metrics you **update** whenever you have data, **compute** when you want the numbers, and **gates** that
judge those numbers as ok, warn or error (PEP 0004; Zach, 2026-12-11: "we like add the data whenveer we want. and then we can
compute/calculate the metrics whenever we want. and then we can like apply the gates whenever we want as well"):

A spec is a robot_metrics `Metrics` holder plus gates, and it holds its own state (0.5.0, PEP 0005; Zach, 2026-12-12: "each
metric has a metric.state so then you can easily batch set and get the state from all the metrics"):

1. **Update** as things happen: `dx.update(reading, now)` gives a whole reading to every metric (each reads its source and
   updates only its own state), and `dx.temperature.update(value, now)` adds one value to one metric from anywhere else (a
   callback, a thread, an asyncio task). Both are cheap: a few running sums per metric, no statistics.
2. **Compute** when you publish: `dx.compute(now)` gives every metric's numbers (max, p95, rate ...).
3. **Judge**: the spec's gates read those numbers; `dx.diagnose(now, path=)` returns robot_msgs `DiagnosticRecord`s, the
   part's rollup first. A metric with no gate is still tracked and shown.
4. **Move the state**: `dx.get_state()` is every metric's state at once, as plain data (a like_keras component's State holds
   it); `dx.set_state(snapshot)` puts it back. **Offline**, `ServoDiagnostics()(readings)` computes a recorded run in one call.

The pure functions underneath (`update(spec, dx_state, reading, now)`, `compute`, `diagnose`, `merge_states`) are unchanged
and give exactly the same records.

Nothing here needs a component, a node or a thread. Each step below is one example in the [gallery](../gallery/index.md); the
outputs are what that code printed, captured by `tools/capture_example_outputs.py`. Wiring it into a like_keras component comes
last, as one way to run the same calls.

## 1. Install

```bash
pip install "robot-diagnostics @ git+https://github.com/zacharyyamaoka/robot_diagnostics"
```

It brings robot_msgs (the readings and the records) and robot_metrics (the stats).

## 2. Metrics alone

The metrics are robot_metrics' plain stats (`robot_metrics.stats`): `Value`, `BoxChart`, `Counter`, `Percent`, `Rate`,
`Staleness`, `Heartbeat`, `Flags`, `Trend`. Each is a frozen config with pure `update` / `compute` / `merge`; a `Tracker`
holds the state for you. No thresholds anywhere.

```python
--8<-- "examples/plot_01_metrics_alone.py:14:37"
```

```text
--8<-- "docs/outputs/plot_01_metrics_alone.txt"
```

![the numbers over time, no verdicts](../gallery/images/mkd_glr_plot_01_metrics_alone_001.png)

## 3. Gates judge the metrics

A spec bundles the metrics (its fields, each bound to the `source` it reads) and one `gates` block keyed
`"<metric>.<reading>"`. Stock judges take `Thresholds` (`at_most`, `at_least`, `band`); `levels` / `only` judge a code;
your own function can judge anything. `spec.with_gates({...})` is how a part changes them.

```python
--8<-- "examples/plot_02_metrics_and_gates.py:spec"
```

```text
--8<-- "docs/outputs/plot_02_metrics_and_gates.txt"
```

![gates judging the computed readings](../gallery/images/mkd_glr_plot_02_metrics_and_gates_001.png)

## 4. A standard spec is pure data

```python
from robot_diagnostics import ServoDiagnostics

spec = ServoDiagnostics()
print([name for name, _ in spec.metrics()])
print(spec.gates.keys())
```

```text
['heartbeat', 'stamp', 'rate', 'temperature', 'voltage', 'fault']
['heartbeat', 'stamp', 'rate', 'rate.max_gap', 'temperature.max', 'temperature.mean', 'fault', 'saturation', 'overspeed']
```

Each field is a metric: what it reads (`temperature`, `header.stamp`, `fault`) and its window. The gates say what is ok and
who set each number. The [standard specs](../reference/specs.md) page lists every one.

## 5. Update every read, compute once a second

```python
--8<-- "examples/plot_05_servo_in_5_minutes.py:loop"
```

What it printed: the last tick in full, then the rollup every 5 s as the servo warms from 45 to 75 Cel.

```text
--8<-- "docs/outputs/plot_05_servo_in_5_minutes.txt"
```

- The first tick is **ok**: one reading is not yet a read rate, so the `rate` record is `unknown` (`Rate.NoIntervals`, never
  ok) and the rollup lists it under "not judged: rate (warming up)" instead of warning.
- The temperature gates judge the last 10 s: the window's **mean** passes 55 Cel (warn) before its **max** passes 60.
- The rollup's code is its worst metric's, so a health dashboard shows `Temperature.MaxAboveErrorLimit`, not "1 member failing".

![the temperature with one verdict per tick](../gallery/images/mkd_glr_plot_05_servo_in_5_minutes_001.png)

## 6. Update from anywhere

Not everything worth watching arrives as a reading: a planner callback, a publisher, a loop that never calls `read`. Give the
metric `source=recorded` and add values to that metric directly (`dx.plan_time.update(took, now)`, or
`dx.update_metric("plan_time", took, now)`); `dx.update` leaves it alone, and the same `diagnose` judges it beside the reading's
metrics. It is ROS diagnostic_updater's `FrequencyStatus.tick()`.

```python
--8<-- "examples/plot_06_record_from_anywhere.py:loop"
```

```text
--8<-- "docs/outputs/plot_06_record_from_anywhere.txt"
```

![a planner callback's time and rate, judged with the servo](../gallery/images/mkd_glr_plot_06_record_from_anywhere_001.png)

From several threads or asyncio tasks, give each producer its own holder (`CellDiagnostics()` each: a spec copies its metrics,
so two never share a state) and merge them when you publish (`merged.merge(side)`): every metric's state has a `merge`, so
there is no lock on the hot path.

```python
--8<-- "examples/plot_03_async_producers.py:producers"
```

```text
--8<-- "docs/outputs/plot_03_async_producers.txt"
```

![each producer fills its own state; merged at compute](../gallery/images/mkd_glr_plot_03_async_producers_001.png)

## 7. Several ticks

Each metric names its tick group (`tick="fast"`, default `"dx"`). `diagnose(..., tick="fast")` judges that group alone and rolls
up over it; leaving `tick` out judges every metric. `replay` runs one rate per group over a recording.

```python
--8<-- "examples/plot_07_several_ticks.py:25:44"
```

```text
--8<-- "docs/outputs/plot_07_several_ticks.txt"
```

![a fast and a slow tick over one spec](../gallery/images/mkd_glr_plot_07_several_ticks_001.png)

## 8. Any function as a check

`Check(fn=...)` wraps a module-level function of the window's samples. Return a number (judged against `limits`), a
`(level, message)` or `(level, code, message)`, a bool, a `Judged`, or None for "could not tell". A function that raises is
reported as not run, never a crash.

```python
--8<-- "examples/plot_08_function_check.py:28:48"
```

```text
--8<-- "docs/outputs/plot_08_function_check.txt"
```

![two function checks on one servo](../gallery/images/mkd_glr_plot_08_function_check_001.png)

## 9. Metrics and gates in a test

The same metrics and gates make a test of a simulated run read like the part's health: `RUN_SPEC(readings)` computes the whole
run in one call (metrics with `window_s=None`: percentiles exact), the part's own gates judge it, and the test asserts on the
verdict. A failure says which gate and why.

```python
--8<-- "examples/plot_04_testing_a_simulated_run.py:14:60"
```

```text
--8<-- "docs/outputs/plot_04_testing_a_simulated_run.txt"
```

![a test that asserts with the part's own gates](../gallery/images/mkd_glr_plot_04_testing_a_simulated_run_001.png)

## 10. Where next

- [Change thresholds](../how-to/change-thresholds.md): `spec.with_gates({"temperature.max": at_most(90.0)})`.
- [Extend a spec for your part](../how-to/extend-a-spec.md): `class MoteusServoDiagnostics(ServoDiagnostics)`.
- [Your own judge, your own metric](../how-to/custom-task-kind.md), when a stock gate or stat is not enough.
- [Replay a recording offline](../how-to/replay-offline.md): the same verdicts, from a recording.
- Why it is built this way: [aggregate fast, compute on publish](../explanation/aggregate-then-compute.md).
- **One way to wire it:** [a like_keras component](../how-to/like-keras-component.md) keeps `dx_state` in its State, calls
  `update` in its read and `diagnose` on a 1 Hz dx tick.
