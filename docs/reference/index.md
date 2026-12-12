# Reference

Generated from the code on every build: the docstrings (mkdocstrings) and, for the live specs, their metrics and default
gates ([standard specs](specs.md)). The offline checks are on [their own page](offline.md). The stats themselves (the math)
are robot_metrics' `robot_metrics.stats`.

## Live diagnostics: the engine

::: robot_diagnostics.live.engine
    options:
      members: [initial_state, update, update_metric, compute, judge, diagnose, merge_states, replay, LiveDiagnostics, metrics, health_of, to_diagnostic_record]

## Metrics

::: robot_diagnostics.live.kinds
    options:
      members: [Bound, Value, BoxChart, Counter, Percent, Rate, Staleness, Heartbeat, Flags, Trend, Check, Window, TaskKind, compile_source]

## Gates

::: robot_diagnostics.live.gates
    options:
      members: [Gate, Gates, Levels, Judged, at_most, at_least, band, levels, only, proposed, agent, contract, shown]

## Specs

::: robot_diagnostics.live.specs
    options:
      members: [Diagnostics, ServoDiagnostics, CameraDiagnostics, RgbdCameraDiagnostics, ImuDiagnostics, CanBusDiagnostics, ComputerDiagnostics, blank_frame, valid_depth_percent]

## Thresholds

::: robot_diagnostics.core
    options:
      members: [Thresholds, judge, worst, Result]
