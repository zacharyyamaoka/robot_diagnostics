# Domain model

The types this package speaks, with their fields and functions: first as Python stubs (what you'd type
to use them; bodies are `...`), then as blocks. Both are drawn
from the code on every docs build (`tools/mkdocs_hooks/domain_model.py`), so they can't drift. Arrows: `<|--` the
other type is a kind of this one, `-->` a field holds the other type, `..>` a function or method returns it.

What the live types mean, in the order they work: first what calculates a verdict, then the calls that run it, and only then
the per-type specs that bundle it.

1. **The calculators: task kinds** (`live.tasks`: `Value`, `BoxChart`, `Counter`, `Percent`, `Rate`, `Staleness`, `Heartbeat`,
   `Flags`, `Check`, or your own `TaskKind`). Each names the `source` it reads, its window and its thresholds (`Limits`), and
   splits its work in two:
    - **log**: `step(state, value, now)` folds one value into a small plain-data state (running sums per time bucket). No
      statistics, no thresholds: it runs on every read.
    - **judge**: `judge(state, now)` turns the window into a verdict: it computes the statistic and compares it with the
      `Limits` through `core.judge` (the one rule every check shares), returning a `Judged` (verdict, value, code, message).
      `Check` hands the window to your function instead.
2. **The engine: log, then compute on a tick** (`live.engine`). `observe` (a whole reading) and `record` (one value, from
   anywhere) call each task's `step` into `dx_state`; `results` / `diagnose` call each task's `judge` when you publish, add the
   rollup, and give `Result`s or robot_msgs `DiagnosticRecord`s. A task's `tick` names its group; `diagnose(..., tick=)` judges
   one group. `replay` runs the same calls over a recording.
3. **The specs, last** (`live.specs`: `Diagnostics` and one subclass per robot_msgs reading type, `ServoDiagnostics`,
   `CameraDiagnostics`, `ComputerDiagnostics` ...). Pure data: each field is a named task with its default thresholds. They
   add nothing to the calculation; they are the standard bundles.

<!-- domain-model modules="robot_diagnostics.live.tasks robot_diagnostics.live.engine robot_diagnostics.live.specs" -->
