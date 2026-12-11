# Replay a recording offline with the same spec

`replay(spec, readings, path=, dx_hz=1.0, now=)` runs `observe` on every recorded reading and `results` on the same tick a
component would have used, so the same spec gives the verdicts the part published, and another spec says what it would have
said. `now(reading)` is the clock: the recorder's time for each reading (default: the reading's `header.stamp`).

```python
--8<-- "examples/plot_06_offline_replay.py:127:143"
```

- Use the recorder's time as `now` when the live component used `self.now()`: that is the clock its windows ran on.
- A reading the recorder kept is the reading the component observed (like_keras records `current_state` as sent).
- The Results carry every number (`result.value`, `result.measurements`); `to_diagnostic_record` turns one into the record the
  component sent.

What it printed (12 s of the moteus twin warming, recorded by like_keras' data recorder, replayed twice):

```text
--8<-- "docs/outputs/plot_06_offline_replay.txt"
```

![live, replay, and replay with a hotter spec](../gallery/images/mkd_glr_plot_06_offline_replay_001.png)

Full example: [gallery 06](../gallery/plot_06_offline_replay.md).
