# Reference

Generated from the code on every build: the docstrings (mkdocstrings) and, for the live specs, their tasks and default
thresholds ([standard specs](specs.md)). The offline checks are on [their own page](offline.md).

## Live diagnostics

::: robot_diagnostics.live.engine
    options:
      members: [initial_state, observe, results, diagnose, replay, metrics, health_of, to_diagnostic_record]

## Task kinds

::: robot_diagnostics.live.tasks
    options:
      members: [Value, BoxChart, Counter, Percent, Rate, Staleness, Heartbeat, Flags, Judged, TaskKind, compile_source]

## Specs

::: robot_diagnostics.live.specs
    options:
      members: [Diagnostics, ServoDiagnostics, CameraDiagnostics, RgbdCameraDiagnostics, ImuDiagnostics, CanBusDiagnostics, ComputerDiagnostics, blank_frame, valid_depth_percent]

## Thresholds

::: robot_diagnostics.core
    options:
      members: [Limits, judge, worst, Result]
