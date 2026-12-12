---
type: decision
id: "0003"
title: "More control over live diagnostics: record() from anywhere, tick groups on the task, any function as a Check; docs lead with what you can do"
package: robot-diagnostics
status: accepted
date: 2026-12-11
decided_by: Zach
supersedes:
superseded_by: "[[0004-metrics-then-gates]]"
related: ["[[0002-live-diagnostics-inside-the-component]]"]
tags: [decision]
---

# 0003 · More control over live diagnostics

**`record()` logs one value from anywhere; `Task.tick` puts a task in a tick group that `diagnose(..., tick=)` judges alone;
`Check(fn=...)` makes any module-level function a check; the docs lead with these, the like_keras wiring comes last.**
Additive to [[0002-live-diagnostics-inside-the-component]]: every call there keeps its behaviour when the new arguments are left out.

## Context

A comparison with ROS 2 `diagnostic_updater` and Zach's fork of it (github.com/zacharyyamaoka/diagnostics, branch `edits`;
report `reports/ros-vs-robot-diagnostics-2026-12-11.html`, §"What the gaps point to") found three controls ROS has and 0002 did
not: `FrequencyStatus.tick()` from any callback, several updaters on their own periods, and `FunctionDiagnosticTask`.

Zach, 2026-12-11: "we're going to need much more customization... I don't necessarily want to show it automatically
integrated into the robot component quite yet, but I just want to show like all the things that you can potentially do. ...
split it into two things. One's kind of like the logging, which you can do on a clock at a set cycle, or ... during the
process, but maybe you're not calling the read function... It could be something else. And then we have the every DX tick...
potentially we can support multiple DX ticks."

## Options

**Logging from anywhere**

- *Build a partial reading and call `observe`.* Lost: a fake reading to carry one number costs more than the fold, and every
  other task would step on it (a heartbeat would count it as the part answering).
- **Chosen: `record(spec, dx_state, task, value, now) -> dx_state`** (`live/engine.py`). One task's `step`, a new top-level
  dict, the same per-task state `observe` steps, so both can feed one spec. A task meant for `record` alone says
  `source=recorded` (`live/tasks.py`), a sentinel getter: None already means "the reading itself" and any string is a path,
  either of which would let `observe` count the same event twice. A recorded task nothing was recorded into is a problem (it
  warns), never "not applicable": it has no reading field a part may lack.

**Several ticks**

- *A mapping on the spec* (`ticks=(("fast", ("rate", "fault")), ...)`). Lost: a second list of task names to keep in step with
  the fields, and a subclass would have to restate it.
- *Several specs, one per tick.* Lost: one part's tasks split across objects, and a dx_state per spec.
- **Chosen: a field on the task, `Task.tick` (default `"dx"`, `DEFAULT_TICK`).** A task says where it is judged beside what
  it judges; moving it is the same `dataclasses.replace` as changing a threshold. `results` / `diagnose(..., tick=)` judge
  that group only and roll up over it alone (same rule, subject `path`, title names the tick); `tick=None` is every task, as
  before. A tick no task belongs to raises (a typo would otherwise publish an empty, healthy-looking rollup). `ticks(spec)`
  lists the groups. A custom `TaskKind` without the field is in the default group (`tick_of`). `replay` takes
  `dx_hz={"fast": 10, "slow": 0.2}` and returns `{tick: [(now, results)]}` in one pass (a recording may be a stream read once).

**Any function as a check**

- *Only `TaskKind`* (write a dataclass with start / step / judge). Kept for the cases that need it (a kHz source,
  bucketed state), but too much ceremony for "is the queue too deep".
- **Chosen: `Check(fn=..., window_s=..., limits=...)`**, a stock kind whose `fn(window: Window)` gets the window's samples and
  returns a number (judged against `limits`, so thresholds stay data), `(level, message)` / `(level, code, message)`, a bool,
  a `Judged` or None. A raise is not_run (`Raised`), never a crash of the publish. `fn` must be module-level (a lambda or a
  nested function is refused) so two specs compare equal and the function's name is the provenance in every Result.
  Defaults: `source=recorded`, `limits_from="his code"` (the verdict is from the caller's code, so it gates).
  Trade-off accepted: a function needs the samples, so `Check` keeps them (not time buckets), bounded by `window_s` and
  `max_samples` (1000), each value plain data (numpy converted with `tolist`).

**Docs order**

- **Chosen:** the tutorial is the two calls (log, then compute on a tick) in a plain loop, then `record`, several ticks and
  `Check`; the gallery is renumbered so these come first (02-04), the existing kinds next, and the like_keras component last
  (`plot_11_like_keras_component.py`, was 05) as "one way to wire it". Lost: keeping the old numbers, which kept the component
  in the middle of the gallery (mkdocs-gallery sorts by file name only).

## Decision

`robot_diagnostics.live` gains `record`, `recorded`, `Task.tick` / `DEFAULT_TICK` / `tick_of` / `ticks`, `results(..., tick=)`,
`diagnose(..., tick=)`, `replay(..., tick=, dx_hz=mapping)`, and `Check` / `Window`. `record` is not re-exported from the
package top level: `robot_diagnostics.record` is the record module.

## Consequences

- One spec can mix readings and callbacks, publish fault checks at 10 Hz and statistics at 0.2 Hz, and carry custom logic as a
  plain function, with no component and no new dataclass.
- Every Result's `config` now carries `tick` for the stock kinds (provenance; consumers that read only known keys are unaffected).
- `record` costs a few microseconds (`tests/test_live_record.py` holds it under 50 µs).
- Not done: `diagnose` does not schedule ticks itself; the caller's loop (or component) decides when each group runs, as it
  decides the 1 Hz tick today.
- Evidence: `tests/test_live_record.py`, `tests/test_live_ticks.py`, `tests/test_live_check.py`; gallery 02, 03, 04.
