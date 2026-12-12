# Offline checks

`diagnose(config, data) -> Result` over recorded runs: the registry, the stock checks, the catalog of part types and their
default limits, records and roll-ups. Their arithmetic needs the `analysis` extra
(`pip install "robot-diagnostics[analysis]"`). The promises they keep are on the
[API](api.md) page.

::: robot_diagnostics.registry
    options:
      members: [evaluate, register, names, get, Spec, config_from_dict, load_toml, load_entry_points]

::: robot_diagnostics.rollup
    options:
      members: [RollupConfig, rollup, GateMatrixConfig, gate_matrix]

::: robot_diagnostics.record
    options:
      members: [to_record, from_record]

## Scorecards

Gates over robot_metrics' strata (runs grouped by labels), judged with the same `Thresholds` as the live gates; moved from
robot_metrics in 0.4.0 (where the old names still import, with a DeprecationWarning).

::: robot_diagnostics.scorecard
    options:
      members: [Objective, Gate, Verdict, GateVerdict, highest_passing, pendulum_gates, thresholds_of]
