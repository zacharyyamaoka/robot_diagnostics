# Dependencies

```mermaid
flowchart LR
  msgs[robot-msgs: readings in, DiagnosticRecord out] --> pkg[robot-diagnostics]
  metrics[robot-metrics: stats, numpy] --> pkg
  analysis[analysis extra: numpy, Pillow, sim2real] -.-> offline[offline checks]
  pkg --> offline
```

Moved here from the README's `## Install` and `## Dependencies` (Zach, 2026-12-11: README is a card).

## Install

```bash
pip install "robot-diagnostics @ git+https://github.com/zacharyyamaoka/robot_diagnostics"
pip install "robot-diagnostics[analysis] @ git+https://github.com/zacharyyamaoka/robot_diagnostics"
```
The first is live diagnostics (it brings robot-msgs and robot-metrics); `[analysis]` adds the offline checks' numpy, Pillow
and sim2real.

## What it depends on, and why

Two runtime dependencies: robot-msgs (the readings live diagnostics read and the `DiagnosticRecord` they return) and robot-metrics
(its `stats` module is the live metrics, [PEP 0004](../peps/0004-metrics-then-gates.md); Zach, 2026-12-11: "Numpy dependency is
fine"). numpy comes through robot-metrics: since 0.4.0 its stats use numpy, and the old guarantee that our modules import with the
standard library alone is dropped (Zach, 2026-12-12: "revert the numpy decisions for robot metrics I am fine making an exception
here").
The `analysis` extra (`stock` is its old name, kept) adds what the offline checks compute with, imported on first use: without
it every module still imports and every check still registers, and running one raises `ModuleNotFoundError` naming the
missing package, which a host reports as `not_run`. like_keras is never a dependency: the examples and robot_components carry it.

robot-metrics and sim2real are not on PyPI yet; until they are, install them from their repos to use the checks that call them
(tracking / stop error and the limiter shares go through robot-metrics; the floor, model error, fidelity, the move / hold split and
coverage go through sim2real).
