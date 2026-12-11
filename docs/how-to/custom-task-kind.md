# Write a custom task kind

A task kind is any object with a `source` and three pure methods (the `TaskKind` protocol); a frozen dataclass is the usual
shape, because then a spec that holds it stays pure data:

| method | called | returns |
|---|---|---|
| `start()` | once per task, for `initial_state` | its empty state: plain data (lists, numbers, strings, None) |
| `step(state, value, now)` | every read, with the source's value (None when the reading lacks it) | a **new** state; never mutate `state` |
| `judge(state, now)` | only when publishing | a `Judged(verdict, value, unit, metric, limits, code, message, measurements)` |

Keep `step` cheap (no statistics) and the state bounded (time buckets, not a list of samples). Judge thresholds with
`robot_diagnostics.judge(value, limits)` so a bound means what it means everywhere. The engine adds the task's name to the
code (`Heating.AboveWarnLimit`), builds the `Result` and the record, and caps an `agent` / `proposed` fail at warn when your
kind has a `limits_from`.

This one fits a line through the window (least squares from five running sums per bucket) and judges the slope:

```python
--8<-- "examples/plot_07_custom_task_kind.py:27:64"
```

What it printed (a servo held at 50 Cel that starts heating at 4 Cel/min after 60 s):

```text
--8<-- "docs/outputs/plot_07_custom_task_kind.txt"
```

![the custom trend task warns on the rise](../gallery/images/mkd_glr_plot_07_custom_task_kind_001.png)

Full example: [gallery 07](../gallery/plot_07_custom_task_kind.md).
