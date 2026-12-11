# Domain model

The types this package speaks, with their fields and functions: first as Python stubs (what you'd type
to use them; bodies are `...`), then as blocks. Both are drawn
from the code on every docs build (`tools/mkdocs_hooks/domain_model.py`), so they can't drift. Arrows: `<|--` the
other type is a kind of this one, `-->` a field holds the other type, `..>` a function or method returns it.

What the live types mean:

- A **spec** (`Diagnostics` and its subclasses, one per robot_msgs reading type) is pure data: each field is a named **task**.
- A **task** (`Value`, `BoxChart`, `Counter`, `Percent`, `Rate`, `Staleness`, `Heartbeat`, `Flags`, or your own `TaskKind`)
  names the `source` it reads from each reading, its thresholds (`Limits`) and its window.
- `observe` folds a reading into `dx_state` (plain data: each task's `step`); `results` / `diagnose` judge it (each task's
  `judge` -> `Judged`, then a `Result` per task and the rollup's, then robot_msgs `DiagnosticRecord`s).

<!-- domain-model modules="robot_diagnostics.live.specs robot_diagnostics.live.tasks robot_diagnostics.live.engine" -->
