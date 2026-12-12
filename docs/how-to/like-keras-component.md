# Wire it into a like_keras component

The standard wiring: the part's own component keeps `dx_state` in its `State`, calls `update` on every read, and on a dx
tick (`dx_hz`, 1 Hz) calls `diagnose`, sends the rollup on its `diagnostics` port and sets its `health` from it. robot_diagnostics
never imports like_keras; this is your component (robot_components' `PartComponent` does the same for every part).

```python
--8<-- "examples/plot_15_like_keras_component.py:component"
```

- **Where `now` comes from:** `self.now()`, the step's scheduled time (logical under lockstep, epoch in real time). In
  like_keras' eager `update()` it is always 0.0, so use the wall clock there and publish every step (robot_components does).
- **The tick:** like_keras has no per-component timer, so the tick is a time check in `forward`: a step either computes and
  sends, or sends nothing on `diagnostics` (None is not sent). His old `DiagnosticsMixin` called the same thing `dx_tick_hz`.
- **One record per step on the port:** the rollup. Keep the per-task records in the component (or send them over the next
  steps from an outbox) when a consumer wants them; `metrics(results(...))` gives the numbers for a `Metrics` port.
- **get/set state:** `dx_state` is plain data, so `like_keras.system.get_state` / `set_state` move it, and so does JSON.

What it printed (the moteus twin warming 3 Cel/s, 10 s at 50 Hz in lockstep, then a get/set-state round trip):

```text
--8<-- "docs/outputs/plot_15_like_keras_component.txt"
```

![observe at 50 Hz, diagnose at 1 Hz](../gallery/images/mkd_glr_plot_15_like_keras_component_001.png)

Full example: [gallery 11](../gallery/plot_15_like_keras_component.md).
