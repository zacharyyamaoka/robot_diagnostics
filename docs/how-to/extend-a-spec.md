# Extend a spec for your part

Subclass the type's standard spec. Add fields for the metrics your part has and the type does not, and gates for them
(`gates = ServoDiagnostics.gates | {...}`); or, when only numbers change, keep the type's spec and `with_gates`. Field order is the
record order; the inherited heartbeat stays first. The example below uses the pre-0.3.0 inline form (`Flags(..., error=...)`,
a field's own `Limits`), which still works: each inline threshold becomes a gate on that reading.

```python
--8<-- "examples/plot_11_extend_for_moteus.py:31:47"
```

- A fault code is judged by a table (`levels(warn=, error=, unlisted=)` in the gates block, or inline on the `Flags` field):
  `ok` codes, `warn` / `error` codes or inclusive `(low, high)` ranges, and `unlisted` for the rest. A code present now sets the level; a code that cleared warns for the window. The record code is
  `<code>.<value>`: `MoteusFault.33`.
- A source can be a function of the reading (`limiter_engaged`) when the number is derived.
- `ServoDiagnostics.with_settings(ServoConfig)` adds `saturation` and `overspeed` from the part's own caps; a subclass
  inherits it.

What it printed (driver_moteus' firmware twin, supply sagging 36 to 27 V):

```text
--8<-- "docs/outputs/plot_11_extend_for_moteus.txt"
```

![the bus voltage with the moteus spec's verdicts](../gallery/images/mkd_glr_plot_11_extend_for_moteus_001.png)

The voltage band is the catalog's *proposed* 30 to 45 V, so below 30 V it warns with a `Proposed` code and never fails.
Full example: [gallery 11](../gallery/plot_11_extend_for_moteus.md).
