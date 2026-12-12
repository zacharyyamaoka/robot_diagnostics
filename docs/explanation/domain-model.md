# Domain model

The types this package speaks, with their fields and functions: first as Python stubs (what you'd type
to use them; bodies are `...`), then as blocks. Both are drawn
from the code on every docs build (`tools/mkdocs_hooks/domain_model.py`), so they can't drift. Arrows: `<|--` the
other type is a kind of this one, `-->` a field holds the other type, `..>` a function or method returns it.

Two layers come from robot_metrics (its PEP 0005): **stats** (the math) and **metrics** (named, each holding its own state).
robot_diagnostics adds the gates, the rollup and the records: "Diagnostics basically uses the stats and metrics to make its own
diagnostics metrics" (Zach, 2026-12-12). Read it from `update` outward.

```mermaid
flowchart LR
  anywhere(["anywhere: a read loop · a callback ·<br/>a thread · an asyncio task · a test"]) -->|"dx.update(reading)<br/>dx.temperature.update(v, now)"| metrics["metrics: the spec's fields<br/>robot_metrics stats + source,<br/>each with its own .state"]
  metrics -->|"dx.compute(now)<br/>(when you publish)"| numbers(["StatResult<br/>max · p95 · rate · code …"])
  numbers -->|"gates judge"| verdicts(["ok · warn · error · unknown<br/>+ code + message"])
  verdicts -->|"dx.diagnose()"| records[["DiagnosticRecords<br/>rollup first"]]
  numbers -.->|"no gate: tracked, shown"| records
  metrics <-->|"dx.get_state() / set_state()"| state[("plain data:<br/>a component's State")]
```

1. **Update: what goes in.** A field metric (`live.kinds`: `Value`, `BoxChart`, `Counter`, `Percent`, `Rate`, `Staleness`,
   `Heartbeat`, `Flags`, `Trend`, `Check`) is a robot_metrics stat plus its `source`: `BoxChart(source="temperature",
   unit="Cel")` reads `reading.temperature`. `dx.update(reading)` hands the reading to every metric, which updates only its own
   state; `dx.temperature.update(71.2, now)` feeds one metric from anywhere. Updating is cheap (running sums per time
   bucket); no thresholds.
2. **Online and offline.** Online: update as readings arrive, `dx.compute(now)` / `dx.diagnose(now, path=)` at the dx tick
   over a 10 s window. Offline: `ServoDiagnostics()(readings)` computes a recorded run in one call (the spec's own state is not
   touched); `replay(spec, readings, dx_hz=1)` re-derives every tick.
3. **State.** Each metric holds its own `.state`; `dx.get_state()` returns them all at once as the dx-state/2 dict (plain
   JSON-safe data) and `dx.set_state(snapshot)` puts them back, like a torch state dict. A like_keras component's State holds
   `dx.get_state()`. Two producers each keep a holder and `merge` at compute. Each spec copies its metrics when made, so two
   parts never share a state.
4. **Gates.** A `Gate` reads one reading of one metric (`"temperature.max"`): a `Thresholds` (`at_most`, `at_least`, `band`),
   a `Levels` code table (`levels`, `only`), or your own function, and says who set it (a proposed or agent gate warns where it
   would fail). A metric with no gate is only tracked.
5. **Specs.** `Diagnostics` is a robot_metrics `Metrics` holder plus `gates`, `rollup` and `member`; one subclass per robot_msgs
   reading type (`ServoDiagnostics`, `CameraDiagnostics`, `ComputerDiagnostics` ...). **A stock part overrides only its gates**:

```python
import dataclasses

from robot_diagnostics import ServoDiagnostics
from robot_diagnostics.live import Gates, at_most


@dataclasses.dataclass(frozen=True)
class HotServoDiagnostics(ServoDiagnostics):        # same metrics, its own numbers
    gates: Gates = ServoDiagnostics.gates | {"temperature.max": at_most(90.0, warn=80.0)}
```

6. **Underneath, pure functions.** `update(spec, dx_state, reading, now)`, `update_metric`, `compute`, `judge` / `diagnose`,
   `merge_states`, `replay` take and return a plain `dx_state`; the spec's methods run them, so both give the same records.

<!-- domain-model modules="robot_diagnostics.live.kinds robot_diagnostics.live.gates robot_diagnostics.live.engine robot_diagnostics.live.specs" -->
