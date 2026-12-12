# Your own judge, your own metric

```mermaid
flowchart LR
  fn[a module-level judge function] --> gates[spec.with_gates]
  gates --> diag[diagnose]
  stat[or a Stat: empty, update, merge, compute] --> field[a spec field]
  field --> diag
  diag --> records([level, code, message])
```

Most custom logic is a **judge**, not a new metric: any module-level function of a metric's computed result, put in the
spec's gates block. It returns `(level, code, message)` or `(level, message)` (level ok / warn / error / unknown), a number
(judged against the gate's `thresholds`), a bool, a `Judged`, or None (could not tell). A judge that raises is `unknown`
(`Raised`), never a crash of the publish.

```python
from robot_diagnostics.live import Gate, at_most

def too_hot_for_long(result):                       # result: robot_metrics.stats.StatResult
    if not result.ok:
        return None
    return ("warn", "HotTail", f"p90 {result['p90']:.1f} Cel") if result["p90"] > 58.0 else ("ok", "")

spec = spec.with_gates({"temperature": too_hot_for_long})            # or Gate(too_hot_for_long, owner="proposed")
```

A function of the raw samples of a window is a `Check(fn=...)` (a `Samples` metric and its function in one field; the tutorial's
[step 8](../tutorial/index.md#8-any-function-as-a-check)).

## A metric of your own

When no stat computes the number you need, write one in robot_metrics' shape (`robot_metrics.stats.Stat`): a frozen dataclass
with four pure methods, and put it in a spec field (a plain stat with no `source` is fed by `update_metric`; subclass it with
`live.Bound` to give it a `source` and a `tick`).

| method | called | returns |
|---|---|---|
| `empty()` | once, for `initial_state` | its empty state: plain data (lists, numbers, strings, None) |
| `update(state, value, now)` | every value (None = no sample) | a **new** state; never mutate `state` |
| `merge(a, b)` | when two producers' states are joined | one state |
| `compute(state, now)` | when publishing | a `StatResult` (named readings, a `reason` when there is no value) |

Keep `update` cheap (no statistics) and the state bounded (time buckets, not a list of samples).

**The pre-0.3.0 task kind still plugs in** (the `TaskKind` protocol: `source`, `start()`, `step(state, value, now)`,
`judge(state, now) -> Judged`): it judges itself, its own thresholds, and the engine adds its name to the code. This one fits a
line through the window (least squares from five running sums per bucket) and judges the slope; `robot_metrics.stats.Trend`
is now the stock version of the same number:

```python
--8<-- "examples/plot_12_custom_task_kind.py:27:64"
```

What it printed (a servo held at 50 Cel that starts heating at 4 Cel/min after 60 s):

```text
--8<-- "docs/outputs/plot_12_custom_task_kind.txt"
```

![the custom trend task warns on the rise](../gallery/images/mkd_glr_plot_12_custom_task_kind_001.png)

Full example: [gallery 12](../gallery/plot_12_custom_task_kind.md).
