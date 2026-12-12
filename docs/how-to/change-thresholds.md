# Change thresholds

A spec and its tasks are frozen dataclasses, so a threshold changes with `dataclasses.replace`, and the result is a new spec
(the old one is untouched, so two parts can run two specs).

```python
--8<-- "examples/plot_06_change_thresholds.py:18:23"
```

- **One bound:** `Limits.at_most(error, warn=...)` (lower is better), `Limits.at_least(error, warn=...)` (higher is better),
  or `Limits(warn_low=, warn_high=, error_low=, error_high=)`. A value equal to a bound is inside it.
- **Turn a statistic off:** `mean=Limits()` (no bounds: it is still computed and shown, never judged).
- **Turn a task off:** set the field to None, `dataclasses.replace(spec, voltage=None)`.
- **A window:** `dataclasses.replace(spec.temperature, window_s=60.0, buckets=12)`.
- **Who set it:** a task's `limits_from` is `agent` or `proposed` for a number nobody has confirmed; such a limit warns and
  never fails. Set `limits_from="his"` (or leave the default of your own subclass) once the number is yours.

What it printed (the same 20 s at 62 to 68 Cel, two specs):

```text
--8<-- "docs/outputs/plot_06_change_thresholds.txt"
```

![one window, two judgements](../gallery/images/mkd_glr_plot_06_change_thresholds_001.png)

Full example: [gallery 06](../gallery/plot_06_change_thresholds.md). Every default and where it came from:
[standard specs](../reference/specs.md).
