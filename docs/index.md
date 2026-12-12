# robot-diagnostics

<!-- WHY a hero (Zach, 2026-12-10: "a hero video/image/diagram on each home page that really at a glance tells you what
you want to see"). Default: the system diagram. Replace with a short video or image of the real thing when there is
one: <figure class="hero" markdown>![what it shows](assets/hero.png)<figcaption>…</figcaption></figure>
(assets/hero.png is the README's hero: the first gallery example's first figure, refreshed on every docs build). -->
<div class="hero" markdown>

--8<-- "docs/explanation/system.md:diagram"

</div>

--8<-- "README.md:overview"

Robot diagnostics as pure functions: **metrics first, then gates**. **Live**: a spec per robot_msgs reading type whose fields
are metrics (robot_metrics' plain stats, `BoxChart`, `Rate`, `Flags`, ..., each bound to the field it reads) and whose `gates`
judge them (`"temperature.max": at_most(70, warn=60)`, or your own function). **Update** from anywhere (`update` a whole reading,
`update_metric` one value from a callback) into a plain-data `dx_state`; **compute** when you publish; the **gates** judge and
`diagnose` returns robot_msgs `DiagnosticRecord`s, rollup first. A metric with no gate is simply tracked. **Offline**: stock checks
`diagnose(config, data) -> Result` (tracking and stop error, ISO 9283, fidelity, coverage, camera, homing, JTC ...) over runs.

Install: one line for live diagnostics; `[analysis]` adds the offline checks ([dependencies](explanation/dependencies.md)).

## Quick start

--8<-- "README.md:quickstart"

## Scope

--8<-- "docs/explanation/scope.md:scope"

[More on scope](explanation/scope.md) · [the contract](explanation/contract.md)

## Built on

--8<-- "README.md:built-on"

## Used by

--8<-- "README.md:used-by"

## Where to go next

<!-- WHY here, not in the README (Zach, 2026-12-11: "really slim it down... most of the stuff should be in the
documentation"): the docs map is for someone already on the docs site. -->
| | |
|---|---|
| [Tutorial](tutorial/index.md) | update, then compute and judge on a tick: the calls in a plain loop |
| [Gallery](gallery/index.md) | 15 runnable examples: metrics alone, the same metrics with gates, async producers merged, metrics and gates as test assertions, then servo, update from anywhere, several ticks, a function check, camera, thresholds, moteus, custom kind, replay, this computer, and last a like_keras component |
| [How-to](how-to/index.md) | change thresholds (gates), extend a spec, write your own judge or kind, replay offline, wire a like_keras component |
| [Reference](reference/index.md) | the [API](reference/api.md), and every standard spec's metrics and default gates, generated from the code |
| [Explanation](explanation/index.md) | why: the [scope](explanation/scope.md), [aggregate fast, compute on publish](explanation/aggregate-then-compute.md), the [contract](explanation/contract.md), the [decisions](peps/index.md) |
| [Changelog](changelog.md) | what changed in each version; how versions are numbered: [versioning](explanation/versioning.md) |
