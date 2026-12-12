# System

Metrics first, then gates (PEP 0004), on robot_metrics' two layers (PEP 0005): a spec is a robot_metrics `Metrics` holder whose
fields are metrics (robot_metrics stats bound to the field they read), plus one `gates` block and a rollup. It holds its own
state: data goes in from anywhere (`dx.update(reading)`: each metric reads its source and updates only its own state;
`dx.temperature.update(value, now)` from a callback, a thread or an asyncio task). When it publishes, once a second on the dx
tick, it **computes** the metrics' numbers, the **gates** judge them, and the records go out, rollup first. `dx.get_state()`
is every metric's state at once as plain data (the dx-state/2 dict), so a component's State holds it and it survives
get/set state, JSON and a live replace; producers merge at compute; a recording runs through in one call (`dx(readings)`).
The pure functions (`update(spec, dx_state, reading, now)`, `diagnose` ...) run underneath and give the same records.

<!-- --8<-- [start:diagram] -->
```mermaid
flowchart TB
  subgraph data["1 · data arrives: ONLINE a live part (any thread, any rate) · OFFLINE a recorded run"]
    direction LR
    driver[(driver or twin)] -->|"read()"| reading(["robot_msgs reading<br/>ServoState · Image · Metrics"])
    callback(["a callback · a thread · an asyncio task"])
    recording[(a recording)]
  end
  reading -->|"dx.update(reading)"| holder
  callback -->|"dx.temperature.update(value, now)"| holder
  recording -->|"ServoDiagnostics()(readings)"| holder
  subgraph holder["2 · the spec = robot_metrics Metrics holder: each metric holds its own state"]
    direction LR
    m1["temperature<br/>BoxChart(source='temperature')"]
    m2["rate<br/>Rate(source='header.stamp')"]
    m3["fault<br/>Flags(source='fault')"]
  end
  holder <-->|"get_state() / set_state()<br/>dx-state/2 · plain JSON"| state[("a like_keras component's State")]
  holder -->|"3 · compute(now): the numbers<br/>max · p95 · rate · code"| gates["4 · gates judge (the part overrides only these)<br/>Thresholds · Levels · your function"]
  gates --> rollup["rollup: the part's worst verdict"]
  rollup --> records(["DiagnosticRecords → diagnostics port<br/>like_keras health ok · warn · error"])
  other[("another producer's holder")] -.->|"dx.merge(other)"| holder
```
<!-- --8<-- [end:diagram] -->

## The parts

| Part | Job | Code |
|---|---|---|
| Stats (the math) | `Value`, `BoxChart`, `Counter`, `Percent`, `Rate`, `Staleness`, `Heartbeat`, `Flags`, `Trend`, `Samples`: pure `empty` / `update` / `merge` / `compute`, no thresholds | robot_metrics `src/robot_metrics/stats.py` |
| Metrics | Each stat bound to the field it reads (`source`), its title and dx tick | `src/robot_diagnostics/live/kinds.py` |
| Gates | `Thresholds` judges (`at_most`, `at_least`, `band`), `Levels` (`levels`, `only`), your function; `Gate` (who set it), `Gates` (a spec's block) | `src/robot_diagnostics/live/gates.py` |
| Engine (pure) | `initial_state`, `update`, `update_metric`, `compute`, `judge` / `diagnose`, `merge_states`, `replay`; the spec's methods run them (`LiveDiagnostics`, deprecated) | `src/robot_diagnostics/live/engine.py` |
| Specs | `Diagnostics`, a robot_metrics `Metrics` holder + gates + rollup, holding its own state; one subclass per robot_msgs reading type | `src/robot_diagnostics/live/specs.py` |
| Thresholds | `Thresholds` (was `Limits`) and `judge`, the same rule the offline checks use | `src/robot_diagnostics/core.py` |
| Rollup | A part's one verdict from its gated metrics (a fail fails it; a warn or a gate that could not run warns it) | `src/robot_diagnostics/rollup.py` |
| Offline checks | `diagnose(config, data) -> Result` over recorded runs; the `analysis` extra | `src/robot_diagnostics/stock/`, `catalog.py` |
| The component | Yours (like_keras): `dx_state` in State, `update` every read, `diagnose` on the tick | `examples/plot_15_like_keras_component.py`, robot_components |
