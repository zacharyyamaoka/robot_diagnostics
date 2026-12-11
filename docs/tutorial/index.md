# Tutorial: servo diagnostics in 5 minutes

You will judge a servo's health live: fold every reading into `dx_state`, compute the diagnostics once a second, read the
verdict. Then change a threshold, extend the spec for your part, and put it inside a like_keras component. Each step is one
example in the [gallery](../gallery/index.md); the outputs below are what that code printed, captured by
`tools/capture_example_outputs.py`.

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

Each field is a named task: what it reads from a robot_msgs `ServoState` (`temperature`, `header.stamp`, `fault`), its
thresholds and where they came from. The [standard specs](../reference/specs.md) page lists every one.

## 3. Observe every read, diagnose once a second

`observe(spec, dx_state, reading, now)` is cheap (no statistics: a few running sums per task) and returns a new `dx_state`.
`diagnose(spec, dx_state, now, path=)` computes the statistics, judges the thresholds and returns robot_msgs
`DiagnosticRecord`s: the part's rollup first, then one per task.

```python
--8<-- "examples/plot_01_servo_in_5_minutes.py:12:42"
```

## 4. Read the verdict

What it printed: the last tick in full, then the rollup every 5 s as the servo warms from 45 to 75 Cel.

```text
--8<-- "docs/outputs/plot_01_servo_in_5_minutes.txt"
```

- The first tick is **ok**: one reading is not yet a read rate, so the `rate` record is `unknown` (`Rate.NoIntervals`, never
  ok) and the rollup lists it under "not judged: rate (warming up)" instead of warning.
- The temperature task judges the last 10 s: the window's **mean** passes 55 Cel (warn) before its **max** passes 60.
- The rollup's code is its worst task's, so a health dashboard shows `Temperature.MaxAboveErrorLimit`, not "1 member failing".

![the temperature with one verdict per tick](../gallery/images/mkd_glr_plot_01_servo_in_5_minutes_001.png)

## 5. Where next

- [Change thresholds](../how-to/change-thresholds.md): `dataclasses.replace(spec.temperature, max=Limits.at_most(90.0))`.
- [Extend a spec for your part](../how-to/extend-a-spec.md): `class MoteusServoDiagnostics(ServoDiagnostics)`.
- [Wire it into a like_keras component](../how-to/like-keras-component.md): `dx_state` in State, a 1 Hz dx tick.
- [Replay a recording offline](../how-to/replay-offline.md): the same verdicts, from a recording.
- [Write your own task kind](../how-to/custom-task-kind.md).
- Why it is built this way: [aggregate fast, compute on publish](../explanation/aggregate-then-compute.md).
