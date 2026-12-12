# robot-diagnostics (RobotDx)

<!-- WHY a card (Zach, 2026-12-11: "really slim it down... most of the stuff should be in the documentation"; picked
proposal "A · Card"): the README is the cover page — hero, what it is, quick start, built on, used by. Everything else
(API, scope, dependencies, tests and release gate, provenance, decisions) lives in docs/. The hero is the first gallery
example's first figure, copied to docs/assets/hero.png on every docs build (tools/mkdocs_hooks/hero.py). The docs home
includes the marked sections verbatim (pymdownx.snippets), so they are written once. Headings are the package standard:
keep them. tests/test_readme.py runs the quick start and checks the output shown under it. -->

![robot-diagnostics: the first gallery example's result](docs/assets/hero.png)

<!-- --8<-- [start:overview] -->
**A part's robot_msgs readings in -> live diagnostics (dx_state, DiagnosticRecords) out; offline checks over runs**

📖 **[Docs](https://zacharyyamaoka.github.io/robot_diagnostics/)** · [Gallery](https://zacharyyamaoka.github.io/robot_diagnostics/gallery/) · [API](https://zacharyyamaoka.github.io/robot_diagnostics/reference/api/) · [Decisions](https://zacharyyamaoka.github.io/robot_diagnostics/peps/)
<!-- --8<-- [end:overview] -->

## Quick start

<!-- --8<-- [start:quickstart] -->
```bash
pip install "robot-diagnostics @ git+https://github.com/zacharyyamaoka/robot_diagnostics"
```

```python
import numpy as np
from robot_msgs.control import ServoState
from robot_msgs.std import Header

from robot_diagnostics import ServoDiagnostics

dx = ServoDiagnostics()            # a robot_metrics Metrics holder (its fields are metrics) + one gates block
for i in range(500):               # every read: each metric reads its source and updates its own state
    now = i * 0.02
    dx.update(ServoState(name=("j1",), position=np.zeros(1), temperature=np.array([40.0 + 0.05 * i]),
                         voltage=np.array([24.0]), fault=np.array([0]), header=Header(stamp=now)))
snapshot = dx.get_state()          # every metric's state, plain data: a component's State holds it
# when publishing (a 1 Hz tick): compute, the gates judge; the rollup, then one record per metric
for record in dx.diagnose(path="bench.j1"):
    print(record.level, record.path, record.code)
```

```text
warn bench.j1 Temperature.MaxAboveWarnLimit
ok bench.j1.heartbeat 
ok bench.j1.stamp 
ok bench.j1.rate 
warn bench.j1.temperature Temperature.MaxAboveWarnLimit
ok bench.j1.voltage 
ok bench.j1.fault 
```
<!-- --8<-- [end:quickstart] -->

## Built on

<!-- --8<-- [start:built-on] -->
<!-- package-graph:built-on — generated from package.toml by tools/package_graph.py; edit package.toml -->
| Part | Kind | Used for |
|---|---|---|
| [robot-msgs](https://github.com/zacharyyamaoka/robot_msgs) | ours | the readings it reads (ServoState, Image, RgbdFrame, Imu, CanBusStatus, Metrics) and the DiagnosticRecord it returns |
| [like_keras](https://github.com/zacharyyamaoka/like_keras) | ours | the component the examples keep dx_state in (dev and docs only; the library never imports it) |
| [robot-metrics](https://github.com/zacharyyamaoka/robot_metrics) | ours | the live metrics (robot_metrics.stats, a runtime dependency since 0.3.0) and the formulas the offline servo checks share |
| [sim2real](https://github.com/zacharyyamaoka/sim2real) | ours | the fidelity, floor and coverage arithmetic of the offline checks (the analysis extra) |
| [numpy](https://numpy.org/) | stock | the offline checks' arithmetic (the analysis extra); never the live path |
<!-- /package-graph:built-on -->
<!-- --8<-- [end:built-on] -->

## Used by

<!-- --8<-- [start:used-by] -->
<!-- package-graph:used-by — generated from the other packages' built_on and pyproject dependencies by tools/package_graph.py; never hand-edit -->
| Part | Kind | Used for |
|---|---|---|
| [collision-detection-agent](https://github.com/zacharyyamaoka/collision_detection_agent) | ours | dependency |
| [io-diagnostics](https://github.com/zacharyyamaoka/io-monitor) | ours | dependency |
| [jtc-diagnostics-agent](https://github.com/zacharyyamaoka/jtc_diagnostics_agent) | ours | dependency |
| [robot-components](https://zacharyyamaoka.github.io/robot_components/) | ours | each part type's diagnostics spec and observe / diagnose, run inside the component |
| [robot-sdk](https://github.com/zacharyyamaoka/robot_sdk) | ours | dependency |
<!-- /package-graph:used-by -->
<!-- --8<-- [end:used-by] -->

MIT
