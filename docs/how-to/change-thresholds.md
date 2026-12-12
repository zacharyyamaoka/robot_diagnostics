# Change thresholds

Thresholds live in the spec's **gates** block, so a part following a stock driver changes only its gates:
`spec.with_gates({...})` replaces a gate (None removes one) and returns a new spec; the metrics are untouched, and the old spec
too (two parts can run two specs).

```python
--8<-- "examples/plot_10_change_thresholds.py:20:25"
```

- **The key:** `"<metric>.<reading>"` (`"temperature.max"`, `"rate.max_gap"`, `"latency.p95"`) or `"<metric>"` alone for its
  headline reading. A gate on a reading the metric does not compute is `unknown` (`Temperature.NoP99`), never a pass.
- **One bound:** `at_most(error, warn=)` (lower is better), `at_least(error, warn=)` (higher is better), `band(low, high)`, or
  `Thresholds(warn_low=, warn_high=, error_low=, error_high=)` (`Limits` is its old name). Either bound may be left out. A
  value equal to a bound is inside it.
- **A fault code table:** `levels(warn=..., error=..., unlisted=...)`, or `only(0)` (every other code is an error).
- **Your own rule:** any module-level function of the metric's computed result, `fn(result) -> (level, code, message)` (or a
  number, a bool, None); see [your own judge](custom-task-kind.md).
- **Stop judging a reading:** `spec.with_gates({"temperature.mean": None})`. The metric is still computed and shown.
- **Turn a metric off:** set its field to None, `dataclasses.replace(spec, voltage=None)`.
- **A window:** `dataclasses.replace(spec, temperature=dataclasses.replace(spec.temperature, window_s=60.0, buckets=12))`.
- **Who set it:** wrap a judge as `proposed(...)` or `agent(...)` for a number nobody has confirmed (it warns and never fails),
  `contract(...)` for one the reading type defines, `shown(...)` to judge it on its record only, never in the rollup. A plain
  judge is yours (`his`).
- **The pre-0.3.0 way still works:** `dataclasses.replace(spec.temperature, max=Limits.at_most(90.0))` is an inline threshold
  that overrides the block's `temperature.max` and keeps its owner (or `limits_from=` says another).

What it printed (the same 20 s at 62 to 68 Cel, two specs):

```text
--8<-- "docs/outputs/plot_10_change_thresholds.txt"
```

![one window, two judgements](../gallery/images/mkd_glr_plot_10_change_thresholds_001.png)

Full example: [gallery 10](../gallery/plot_10_change_thresholds.md). Every default gate and who set it:
[standard specs](../reference/specs.md).
