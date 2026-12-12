---
type: decision
id: "0004"
title: "Metrics first, then gates: the live kinds are robot_metrics stats bound to a source, a spec judges them with one gates block; update / update_metric / compute / judge"
package: robot-diagnostics
status: accepted
date: 2026-12-11
decided_by: Zach
supersedes: ["[[0002-live-diagnostics-inside-the-component]]", "[[0003-more-control-record-ticks-check]]"]
superseded_by:
related: ["[[Daily Note - Dec 11 2026]]", "[[Decisions/robot_metrics/0003-plain-stats-live-and-whole-run|robot_metrics 0003]]"]
tags: [decision]
---

# 0004 · Metrics first, then gates

**A spec's fields are metrics: robot_metrics' plain stats (`robot_metrics.stats`) bound to the field of a reading they read.
Its thresholds are one `gates` block keyed `"<metric>.<reading>"`. Data goes in with `update` (a whole reading) or
`update_metric` (one value, from anywhere); `compute` gives the numbers when you publish; the gates `judge` them; `diagnose`
publishes. A metric with no gate is tracked and shown, never rolled up.** Supersedes, in part, [[0002-live-diagnostics-inside-the-component]]
(the task kinds and `observe`) and [[0003-more-control-record-ticks-check]] (`record`, `Check` as a task kind); everything else in
them stands (diagnostics live in the component, `dx_state` is plain data, the rollup rules, tick groups, replay).

## Context

Zach, Daily Note 2026-12-11 "# Robot Dx feedback":

> "Ok we had this thing called Tasks I really don't like that. For me diaginstis is basically all about metrics basically. We
> have like metrics and then gates... I don't like this idea of task. so for me its like we have a bunch of metrics, we have the
> standard metric types that make it really easy to add to them etc. You can track metrics without adding any gates on them."

> "So I feel we like add the data whenveer we want. and then we can compute/calculate the metrics whenever we want. and then we
> can like apply the gates whenever we want as well."

> "1. Split Logging and Computation ... Generally logging can happen anywhere at any time. Computation should happen usually
> just before publishing the dx ... 3. Then we have this idea of the `judge` ... looks at the metric at then outputs its state,
> ok, warn, error. You can make your own custom judge, but we also have stock functions. Thoose stock funtions generally will take
> in a `Thresholds` that define kinda when somethign is ok, warn, error."

> "if you have a robot part following a stock driver, than really all you will need to change is like the Gates"

> "Ok good this is exactly kinda like the goal here you can just define the diaginstics super compactly here at the top"

After review, the same day: "Numpy dependency is fine. please implement this new strategy. So yes its basically actually
completely pure functions at the end of the day ... and then we can show some examples of how you could use it in like async use
cases, etc. We can also use it in like testing though... we can use it in many places." On the verb: "> observe(reading) — maybe
we should just call it like batch_update. or just .update( on the parent holder... instead of using observe".

The seam review (coordinator, same day): the stats live in `robot_metrics.stats` (base `Stat`, `window_s: float | None`, None =
the whole run); `source=` is wiring and stays on the diagnostics binding; robot_diagnostics keeps its own `Thresholds` and judge
and does not touch robot_metrics' `Objective` / `Gate`.

## Decision

1. **Metrics are robot_metrics' stats.** `live.kinds` subclasses each `robot_metrics.stats` kind (`Value`, `BoxChart`, `Counter`,
   `Percent`, `Rate`, `Staleness`, `Heartbeat`, `Flags`, `Trend`; `Check` = `Samples` + a function) and adds only the wiring:
   `source`, `title`, `tick`. The math (windows, Welford, warm-up, idle) moved to robot_metrics; it is pure and stdlib-only.
2. **Gates.** `Thresholds` (the new name of `Limits`) with the stock judges `at_most`, `at_least`, `band`; `Levels` (`levels`,
   `only`) for a `Flags` code table; or any module-level function `fn(result)` returning a `Judged`, `(level, code, message)`,
   a number, a bool or None. A `Gate` is one judge plus who set it (`owner`: his / his code / contract gate; `proposed`, `agent`
   warn instead of failing; `shown` / `none` stays out of the rollup). `Gates({...})` is a spec's block, in order (the first worst
   gate names the code), keyed `"temperature.max"` or `"rate"` (the headline reading); `gates | {...}` and `spec.with_gates({...})`
   tune it, None removes a gate.
3. **Verbs:** `update(spec, dx_state, reading, now)` (the batch update: every metric reads its source), `update_metric(spec,
   dx_state, name, value, now)` (log one value from anywhere), `compute(spec, dx_state, now, tick=)` -> `{name: StatResult}`,
   `judge(spec, dx_state, now, path=, tick=, computed=)` -> `list[Result]` (rollup first), `diagnose(...)` -> robot_msgs records.
   `merge_states(spec, *dx_states)` joins producers; `LiveDiagnostics(spec)` is the stateful holder (`dx.update(reading, now)`,
   `dx.update_metric(...)`, `dx.compute(now)`, `dx.diagnose(now)`, `dx.state` out and in, `lock=True` for one shared holder).
4. **The compact spec stays compact:** metrics are the fields, the gates one block under them, e.g. `ServoDiagnostics`:
   `temperature: BoxChart = BoxChart(source="temperature", unit="Cel")` and `"temperature.max": at_most(70.0, warn=60.0)`.
5. **dx-state/2:** per-metric states under `"metrics"` (was `"tasks"`); a dx-state/1 is read as empty (its states were the old
   kinds' and do not fit the stats'), so a component restarts its windows once after the upgrade.
6. **robot-metrics >= 0.2.0 is a runtime dependency** (Zach: "Numpy dependency is fine"). The live exports of
   `robot_diagnostics` load on first use, so the offline core still imports where robot_metrics is absent.

## Names, and why

- `update` / `update_metric`, not `observe` / `record` / `log` / `tick`: Zach's word, and the one torchmetrics, Keras
  (`update_state`) and robot_metrics already use. `update` is the batch helper over a whole reading; `update_metric` names its
  target, which reads better at a call site in a callback than a second overload of `update`.
- `compute`: robot_metrics' and torchmetrics' word for "the numbers from the state".
- `judge` for the gates' step (`results` is its old name, kept). It lives in `robot_diagnostics.live`; the top-level
  `robot_diagnostics.judge` stays the one-value `core.judge(value, thresholds)` the offline checks use.
- `Gates` / `Gate`, `Thresholds`, `levels` / `only`: Zach's words ("gates", "Thresholds", "judge"), plus the flag table he
  described ("ok, warn, error").
- "reading": a named statistic of a metric (`max`, `p95`, `max_gap`), so a gate key reads `metric.reading` (seam review).
- `LiveDiagnostics` for the holder: the stateful face over the live functions, as robot_metrics' `Tracker` is over a stat.

## Options that lost

- **Keep tasks, add a `gates=` beside the inline thresholds.** Still three jobs in one object; Zach: "I don't like this idea of
  task".
- **A second metrics library inside robot_diagnostics.** robot_metrics already had the value-state contract (empty / update /
  merge / compute) and is where the math belongs.
- **Gates as keyword arguments (`Gates(temperature_max=...)`).** A field name may hold an underscore (`disk_free_min`), so the
  split would be ambiguous; a `"metric.reading"` key is not.
- **A dict field for the gates.** A dataclass default cannot be a mutable dict, and the spec must stay hashable (robot_components
  compiles a spec once per object and compares them); `Gates` is a frozen, ordered, hashable block.
- **Drop the old shapes.** robot_components and the drivers build specs with inline `Limits` and `limits_from`, call `observe`,
  and replace a field's `max`; all of that still works (an inline threshold becomes a gate on that reading, overriding the block's
  gate of the same name and inheriting its owner unless `limits_from` says otherwise).

## Consequences

- Old names kept as aliases: `observe`, `record`, `results`, `Limits`, `is_task`, `TaskKind`, `Task` (= `Bound`), `spec.tasks()`,
  `live.tasks` (a shim module), each kind's `start` / `step` / `judge` / `stats` / `classify` / `window`.
- Test edits forced by the design (behaviour kept): the version / dependency line of `test_api`, `"gates"` as a spec setting in
  `test_live`, `dx_state["metrics"]` for `["tasks"]` in `test_live_record`, and `test_without_numpy` installing robot_metrics'
  source beside ours.
- A BoxChart's record now also carries rms and p50 / p90 / p95 among its measurements; a threshold failing on a non-headline
  reading names it in the message.
- robot_components (and anything else resolving robot-diagnostics from a path) needs robot-metrics >= 0.2.0 resolvable: a
  `[tool.uv.sources]` path to robot_metrics until it is on PyPI.
- Not decided here: the seam between robot_metrics' `Objective` / `Gate` and these gates, and moving robot_metrics' run metrics
  onto the stats.

## Amendment, 2026-12-12: numpy allowed, robot_metrics' gates moved here (0.4.0)

Zach, 2026-12-12, on the seam review (robot_metrics `reports/metrics-math-vs-semantics-2026-12-11.html`, option B):

> "OK your seam is reasonable. I imagine in just testing code than I can always just compute the metric and then with like a
> single line of code just go like metric > x: Pass! ... but then for diagnostics now we are adding in much more around here,
> like being able to set standard thresholds ... so yes reasonable"

> "revert the numpy decisions for robot metrics I am fine making an exception here"

1. **The numpy-free guarantee is dropped.** `tests/test_without_numpy.py` and test_api's in-process
   `test_the_core_lists_configures_and_records_without_numpy` are deleted; robot_metrics' stats use numpy (its PEP 0003
   amendment), so numpy always arrives through robot-metrics and is not declared here. The CI workflows needed no change
   (the probe venv workaround lived inside the deleted test). The lazy `_numpy` / `_robot_metrics` shims and the lazy live
   names stay only because removing them would rewrite every stock module for nothing.
2. **One judge, live and offline.** robot_metrics' `Objective`, `Gate`, `GateVerdict`, `Verdict`, `worst`,
   `highest_passing` and `pendulum_gates` moved to `robot_diagnostics.scorecard`. An Objective's bound IS a `Thresholds`
   (`op` + `value` is shorthand: `<=` → `at_most`, `>=` → `at_least`, a strict op one float inward), judged by `core.judge`
   like a live gate, so a warn bound now works offline. Kept from Objective because Thresholds lacks it: the occurrence
   share (`on="items"`, `share`, with passed / total), the unit check, `owner` as free-text provenance (it does not demote a
   fail as a live `proposed` gate does), and inf beyond every finite bound (a stop that never settled still fails).
   Redundant and replaced: `worst` (= `core.worst`), the direction (= at_most / at_least).
3. **Layer names:** stats (math) → measurements (robotics) → named metrics (measurement + stat + unit) → gates (thresholds)
   → diagnostics / scorecards. robot_diagnostics is the last two.

Undo: `git revert` the 0.4.0 commit (robot_metrics' shims then raise ImportError naming `robot_diagnostics.scorecard`).
