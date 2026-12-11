# System

A part's component reads its driver every step and folds each reading into `dx_state` (`observe`: cheap, no statistics).
Once a second, the dx tick, it computes the diagnostics from `dx_state` (`diagnose`) and publishes them. The spec says what
to compute; it is pure data, one per robot_msgs reading type. `dx_state` is plain data in the component's State, so it
survives get/set state, JSON and a live replace; a recording replays through the same two calls.

<!-- --8<-- [start:diagram] -->
```mermaid
flowchart TB
  spec[/"spec: ServoDiagnostics() · CameraDiagnostics() · …<br/>pure data: named tasks + Limits"/]
  subgraph read["every read · 50 Hz to 1 kHz · ~6 µs"]
    direction LR
    driver[(driver or twin)] -->|"read()"| reading(["robot_msgs reading<br/>ServoState · Image · RgbdFrame · …"])
    reading --> observe["observe(spec, dx_state, reading, now)<br/>aggregate only"]
    observe --> dx[("dx_state<br/>in the component's State<br/>plain data · JSON")]
  end
  subgraph tick["every dx tick · 1 Hz"]
    direction LR
    diagnose["diagnose(spec, dx_state, now, path)<br/>compute + judge"] --> records(["DiagnosticRecords<br/>rollup first, then one per task"])
    records --> port[["diagnostics port"]]
    records --> health[["health ← rollup"]]
  end
  dx --> diagnose
  spec -.-> observe
  spec -.-> diagnose
  recording[(a recording)] -.->|"replay(spec, readings)"| observe
```
<!-- --8<-- [end:diagram] -->

## The parts

| Part | Job | Code |
|---|---|---|
| Task kinds | Pure data with `start` / `step` / `judge`: Value, BoxChart, Counter, Percent, Rate, Staleness, Heartbeat, Flags | `src/robot_diagnostics/live/tasks.py` |
| Specs | One frozen dataclass per robot_msgs reading type; its fields are named tasks with default thresholds | `src/robot_diagnostics/live/specs.py` |
| Engine | `initial_state`, `observe`, `results` / `diagnose`, `replay`, `metrics`, `health_of` | `src/robot_diagnostics/live/engine.py` |
| Thresholds | `Limits` and `judge`, the same rule the offline checks use | `src/robot_diagnostics/core.py` |
| Rollup | A part's one verdict from its tasks (a fail fails it; a warn or a task that could not run warns it) | `src/robot_diagnostics/rollup.py` |
| Offline checks | `diagnose(config, data) -> Result` over recorded runs; the `analysis` extra | `src/robot_diagnostics/stock/`, `catalog.py` |
| The component | Yours (like_keras): `dx_state` in State, `observe` every read, `diagnose` on the tick | `examples/plot_05_like_keras_component.py`, robot_components |
