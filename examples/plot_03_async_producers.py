"""
03 · Update from anywhere: threads and asyncio, merged at compute
=================================================================

Updates can come from anywhere: a read loop thread, a planner callback thread, an asyncio task. Each producer keeps its
**own** holder (no lock on the hot path); the publisher **merges** them at compute time with ``merged.merge(side)``. That is safe
because every metric's state is a value with a ``merge`` (the same contract as ``robot_metrics``' run metrics).

Here a reader thread updates the servo's metrics at 50 Hz, a callback thread logs a planner's latency, and an asyncio task
logs a camera's frame stamps. The clocks are simulated so the example is repeatable; the threads are real.
"""

import asyncio
import dataclasses
import threading

import matplotlib.pyplot as plt
import numpy as np
from robot_msgs.control import ServoState
from robot_msgs.std import Header

from robot_diagnostics.live import BoxChart, Gates, Rate, ServoDiagnostics, at_least, at_most, recorded


# --8<-- [start:producers]
@dataclasses.dataclass(frozen=True)
class CellDiagnostics(ServoDiagnostics):
    plan_latency: BoxChart | None = BoxChart(source=recorded, unit="s", title="plan latency")   # fed by update_metric only
    camera_rate: Rate | None = Rate(source=recorded, title="camera frames")
    gates: Gates = ServoDiagnostics.gates | {"plan_latency.p95": at_most(0.05, warn=0.02), "camera_rate": at_least(15.0, warn=27.0)}


SECONDS = 10.0


def reader(holder: CellDiagnostics) -> None:
    rng = np.random.default_rng(1)
    for i in range(int(SECONDS * 50)):
        t = i / 50
        holder.update(ServoState(name=("j1",), position=np.zeros(1), temperature=np.array([45.0 + rng.normal(0, 0.2)]),
                                 voltage=np.array([24.0]), fault=np.array([0]), header=Header(stamp=t)), t)


def planner(holder: CellDiagnostics) -> None:
    rng = np.random.default_rng(2)
    for i in range(int(SECONDS * 10)):
        holder.plan_latency.update(float(rng.gamma(4.0, 0.003)), i / 10)   # one metric, from anywhere


async def camera(holder: CellDiagnostics) -> None:
    for i in range(int(SECONDS * 30)):
        holder.camera_rate.update(i / 30, i / 30)
        await asyncio.sleep(0)  # yield to the event loop, as a frame callback would


servo_side, planner_side, camera_side = CellDiagnostics(), CellDiagnostics(), CellDiagnostics()   # one holder per producer
threads = [threading.Thread(target=reader, args=(servo_side,)), threading.Thread(target=planner, args=(planner_side,))]
for thread in threads:
    thread.start()
asyncio.run(camera(camera_side))
for thread in threads:
    thread.join()

now = SECONDS - 0.02
merged = CellDiagnostics()
for side in (servo_side, planner_side, camera_side):
    merged.merge(side)                      # each producer's state, merged at compute time
numbers = merged.compute(now)
# --8<-- [end:producers]
for name in ("temperature", "plan_latency", "camera_rate"):
    counts = [side.compute(now)[name].n for side in (servo_side, planner_side, camera_side)]
    print(f"{name:13s} n per producer {counts}  merged n {numbers[name].n:4d}  value {numbers[name].value:.4g} "
          f"{numbers[name].unit}")
rollup = merged.diagnose(now, path="cell.j1")[0]
print(f"rollup: {rollup.level} {rollup.message}")

figure, axes = plt.subplots(figsize=(8, 4.5))
producers = ["reader thread", "planner thread", "asyncio camera", "merged"]
names = ["temperature", "plan_latency", "camera_rate"]
width = 0.25
for k, name in enumerate(names):
    counts = [side.compute(now)[name].n for side in (servo_side, planner_side, camera_side, merged)]
    axes.bar(np.arange(len(producers)) + (k - 1) * width, counts, width, label=name)
axes.set_xticks(range(len(producers)), producers)
axes.set(ylabel="values in the 10 s window", title="Each producer fills its own state; merge at compute")
axes.legend(fontsize=10)
plt.show()
