# System

Metrics first, then gates (PEP 0004). Data goes into the metrics from anywhere: the part's component folds every reading in
(`update`: each metric reads its source, cheap, no statistics), and any callback, thread or asyncio task can add one value to one
metric (`update_metric`). When it publishes, once a second on the dx tick, it **computes** the metrics' numbers from `dx_state`,
the spec's **gates** judge them, and the records go out, rollup first. The spec is pure data, one per robot_msgs reading type:
its fields are metrics (robot_metrics stats bound to a source), its `gates` one block. `dx_state` is plain data in the
component's State, so it survives get/set state, JSON and a live replace; producers that keep their own state merge at compute;
a recording replays through the same calls.

<!-- --8<-- [start:diagram] -->
```mermaid
flowchart TB
  spec[/"spec: ServoDiagnostics() · CameraDiagnostics() · …<br/>pure data: metrics (fields) + gates (one block)"/]
  subgraph anywhere["update from anywhere · any time · µs"]
    direction LR
    driver[(driver or twin)] -->|"read()"| reading(["robot_msgs reading"])
    reading --> update["update(spec, dx_state, reading, now)<br/>every metric reads its source"]
    callback(["a callback · a thread · an asyncio task"]) --> one["update_metric(spec, dx_state, name, value, now)"]
  end
  update --> dx[("dx_state<br/>each metric's state · plain data · JSON")]
  one --> dx
  subgraph tick["when you publish · the dx tick, 1 Hz"]
    direction LR
    compute["compute(spec, dx_state, now)<br/>the numbers: max, p95, rate …"] --> judge["gates judge<br/>Thresholds · Levels · your function"]
    judge --> records(["DiagnosticRecords<br/>rollup first, then one per metric"])
    records --> port[["diagnostics port"]]
  end
  dx --> compute
  other[("another producer's dx_state")] -.->|"merge_states"| compute
  spec -.-> update
  spec -.-> judge
  recording[(a recording)] -.->|"replay(spec, readings)"| update
```
<!-- --8<-- [end:diagram] -->

## The parts

| Part | Job | Code |
|---|---|---|
| Stats (the math) | `Value`, `BoxChart`, `Counter`, `Percent`, `Rate`, `Staleness`, `Heartbeat`, `Flags`, `Trend`, `Samples`: pure `empty` / `update` / `merge` / `compute`, no thresholds | robot_metrics `src/robot_metrics/stats.py` |
| Metrics | Each stat bound to the field it reads (`source`), its title and dx tick | `src/robot_diagnostics/live/kinds.py` |
| Gates | `Thresholds` judges (`at_most`, `at_least`, `band`), `Levels` (`levels`, `only`), your function; `Gate` (who set it), `Gates` (a spec's block) | `src/robot_diagnostics/live/gates.py` |
| Engine | `initial_state`, `update`, `update_metric`, `compute`, `judge` / `diagnose`, `merge_states`, `replay`, `LiveDiagnostics` | `src/robot_diagnostics/live/engine.py` |
| Specs | One frozen dataclass per robot_msgs reading type: metrics as fields, one gates block | `src/robot_diagnostics/live/specs.py` |
| Thresholds | `Thresholds` (was `Limits`) and `judge`, the same rule the offline checks use | `src/robot_diagnostics/core.py` |
| Rollup | A part's one verdict from its gated metrics (a fail fails it; a warn or a gate that could not run warns it) | `src/robot_diagnostics/rollup.py` |
| Offline checks | `diagnose(config, data) -> Result` over recorded runs; the `analysis` extra | `src/robot_diagnostics/stock/`, `catalog.py` |
| The component | Yours (like_keras): `dx_state` in State, `update` every read, `diagnose` on the tick | `examples/plot_15_like_keras_component.py`, robot_components |
