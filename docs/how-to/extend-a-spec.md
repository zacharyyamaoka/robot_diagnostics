# Extend a spec for your part

Subclass the type's standard spec. Override a field to change its task (a fault-code table, a supply band), add fields for
tasks your part has and the type does not. Field order is the record order; the inherited heartbeat stays first.

```python
--8<-- "examples/plot_07_extend_for_moteus.py:31:47"
```

- `Flags` classifies a fault code by a table: `ok` codes, `warn` / `error` codes or inclusive `(low, high)` ranges, and
  `unlisted` for the rest. A code present now sets the level; a code that cleared warns for the window. The record code is
  `<code>.<value>`: `MoteusFault.33`.
- A source can be a function of the reading (`limiter_engaged`) when the number is derived.
- `ServoDiagnostics.with_settings(ServoSettings)` adds `saturation` and `overspeed` from the part's own caps; a subclass
  inherits it.

What it printed (driver_moteus' firmware twin, supply sagging 36 to 27 V):

```text
--8<-- "docs/outputs/plot_07_extend_for_moteus.txt"
```

![the bus voltage with the moteus spec's verdicts](../gallery/images/mkd_glr_plot_07_extend_for_moteus_001.png)

The voltage band is the catalog's *proposed* 30 to 45 V, so below 30 V it warns with a `Proposed` code and never fails.
Full example: [gallery 07](../gallery/plot_07_extend_for_moteus.md).
