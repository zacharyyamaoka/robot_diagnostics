# robot-diagnostics

<!-- WHY a hero (Zach, 2026-12-10: "a hero video/image/diagram on each home page that really at a glance tells you what
you want to see"). Default: the system diagram. Replace with a short video or image of the real thing when there is
one: <figure class="hero" markdown>![what it shows](assets/hero.png)<figcaption>…</figcaption></figure>
(assets/hero.png is the README's hero: the first gallery example's first figure, refreshed on every docs build). -->
<div class="hero" markdown>

--8<-- "docs/explanation/system.md:diagram"

</div>

--8<-- "README.md:overview"

Robot diagnostics as pure functions. **Live**, inside a part's component: a spec per robot_msgs reading type (pure data:
named tasks with thresholds), `observe` on every read into a plain-data `dx_state` the component keeps in its State, and
`diagnose` only when publishing (a 1 Hz tick), giving robot_msgs `DiagnosticRecord`s; `record` logs one value from anywhere,
tasks can be judged on several ticks, and any function can be a check (`Check`). **Offline**: stock checks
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
| [Tutorial](tutorial/index.md) | log, then compute on a tick: the two calls in a plain loop |
| [Gallery](gallery/index.md) | 11 runnable examples: servo, record from anywhere, several ticks, a function check, camera, thresholds, moteus, custom task, replay, this computer, and last a like_keras component |
| [How-to](how-to/index.md) | change thresholds, extend a spec, write a task kind, replay offline, wire a like_keras component |
| [Reference](reference/index.md) | the [API](reference/api.md), and every standard spec's tasks and default thresholds, generated from the code |
| [Explanation](explanation/index.md) | why: the [scope](explanation/scope.md), [aggregate fast, compute on publish](explanation/aggregate-then-compute.md), the [contract](explanation/contract.md), the [decisions](peps/index.md) |
