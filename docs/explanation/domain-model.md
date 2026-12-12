# Domain model

The types this package speaks, with their fields and functions: first as Python stubs (what you'd type
to use them; bodies are `...`), then as blocks. Both are drawn
from the code on every docs build (`tools/mkdocs_hooks/domain_model.py`), so they can't drift. Arrows: `<|--` the
other type is a kind of this one, `-->` a field holds the other type, `..>` a function or method returns it.

What the live types mean, in the order they work (PEP 0004): first the metrics, then the gates that judge them, then the calls
that run both, and only then the per-type specs that bundle them.

```mermaid
flowchart LR
  anywhere(["anywhere: a read loop · a callback ·<br/>a thread · an asyncio task · a test"]) -->|"update / update_metric<br/>(any time, cheap)"| metrics["metrics<br/>robot_metrics stats + source"]
  metrics -->|"compute(now)<br/>(when you publish)"| numbers(["StatResult<br/>max · p95 · rate · code …"])
  numbers -->|"gates judge"| verdicts(["ok · warn · error · unknown<br/>+ code + message"])
  verdicts -->|"diagnose"| records[["DiagnosticRecords<br/>rollup first"]]
  numbers -.->|"no gate: tracked, shown"| records
```

1. **Metrics** (`live.kinds`: `Value`, `BoxChart`, `Counter`, `Percent`, `Rate`, `Staleness`, `Heartbeat`, `Flags`, `Trend`,
   `Check`). Each is a robot_metrics stat (`robot_metrics.stats`: the math, pure: `empty` / `update(state, value, now)` / `merge`
   / `compute(state, now) -> StatResult`) plus the wiring the stat does not carry: the `source` it reads from a reading, its
   `title` and its dx `tick`. Updating is cheap (running sums per time bucket); computing gives named readings (`max`, `p95`,
   `rate`, `max_gap`, `code` ...) and a `reason` when there is no value yet. No thresholds.
2. **Gates** (`live.gates`). A `Gate` reads one reading of one metric and judges it: a `Thresholds` (`at_most`, `at_least`,
   `band`, the one rule every check shares), a `Levels` code table (`levels`, `only`) for `Flags`, or your own module-level
   function of the `StatResult`. It also says who set it (`owner`): a proposed or agent gate warns where it would fail. A spec
   holds its gates in one `Gates` block keyed `"temperature.max"`; a metric with no gate is only tracked.
3. **The engine** (`live.engine`). `update` (a whole reading) and `update_metric` (one value, from anywhere) fold values into
   `dx_state`; `compute` gives every metric's numbers; `judge` runs the gates and the rollup (`Result`s), `diagnose` publishes
   them as robot_msgs `DiagnosticRecord`s. `merge_states` joins producers; `replay` runs the same calls over a recording;
   `LiveDiagnostics` holds the state for you.
4. **The specs, last** (`live.specs`: `Diagnostics` and one subclass per robot_msgs reading type, `ServoDiagnostics`,
   `CameraDiagnostics`, `ComputerDiagnostics` ...). Pure data: the metrics are the fields, the gates one block. A part following
   a stock driver changes only its gates (`spec.with_gates({...})`).

<!-- domain-model modules="robot_diagnostics.live.kinds robot_diagnostics.live.gates robot_diagnostics.live.engine robot_diagnostics.live.specs" -->
