"""
03 · Update from anywhere: threads and asyncio, merged at compute
=================================================================

Updates can come from anywhere: a read loop thread, a planner callback thread, an asyncio task. Each producer keeps its
**own** state (no lock on the hot path); the publisher **merges** them at compute time with ``merge_states``. That is safe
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

from robot_diagnostics.live import (BoxChart, Gates, LiveDiagnostics, Rate, ServoDiagnostics, at_least, at_most, compute, diagnose,
                                    initial_state, merge_states, recorded, update_metric)


@dataclasses.dataclass(frozen=True)
class CellDiagnostics(ServoDiagnostics):
    plan_latency: BoxChart | None = BoxChart(source=recorded, unit="s", title="plan latency")   # fed by update_metric only
    camera_rate: Rate | None = Rate(source=recorded, title="camera frames")
    gates: Gates = ServoDiagnostics.gates | {"plan_latency.p95": at_most(0.05, warn=0.02), "camera_rate": at_least(15.0, warn=27.0)}


spec = CellDiagnostics()
SECONDS = 10.0


def reader(holder: LiveDiagnostics) -> None:
    rng = np.random.default_rng(1)
    for i in range(int(SECONDS * 50)):
        t = i / 50
        holder.update(ServoState(name=("j1",), position=np.zeros(1), temperature=np.array([45.0 + rng.normal(0, 0.2)]),
                                 voltage=np.array([24.0]), fault=np.array([0]), header=Header(stamp=t)), t)


def planner(holder: LiveDiagnostics) -> None:
    rng = np.random.default_rng(2)
    for i in range(int(SECONDS * 10)):
        holder.update_metric("plan_latency", float(rng.gamma(4.0, 0.003)), i / 10)


async def camera() -> dict:
    state = initial_state(spec)
    for i in range(int(SECONDS * 30)):
        state = update_metric(spec, state, "camera_rate", i / 30, i / 30)
        await asyncio.sleep(0)  # yield to the event loop, as a frame callback would
    return state


servo_side, planner_side = LiveDiagnostics(spec), LiveDiagnostics(spec)
threads = [threading.Thread(target=reader, args=(servo_side,)), threading.Thread(target=planner, args=(planner_side,))]
for thread in threads:
    thread.start()
camera_state = asyncio.run(camera())
for thread in threads:
    thread.join()

now = SECONDS - 0.02
merged = merge_states(spec, servo_side.state, planner_side.state, camera_state)
numbers = compute(spec, merged, now)
for name in ("temperature", "plan_latency", "camera_rate"):
    counts = [compute(spec, state, now)[name].n for state in (servo_side.state, planner_side.state, camera_state)]
    print(f"{name:13s} n per producer {counts}  merged n {numbers[name].n:4d}  value {numbers[name].value:.4g} "
          f"{numbers[name].unit}")
rollup = diagnose(spec, merged, now, path="cell.j1", computed=numbers)[0]
print(f"rollup: {rollup.level} {rollup.message}")

figure, axes = plt.subplots(figsize=(8, 4.5))
producers = ["reader thread", "planner thread", "asyncio camera", "merged"]
names = ["temperature", "plan_latency", "camera_rate"]
width = 0.25
for k, name in enumerate(names):
    counts = [compute(spec, state, now)[name].n for state in (servo_side.state, planner_side.state, camera_state, merged)]
    axes.bar(np.arange(len(producers)) + (k - 1) * width, counts, width, label=name)
axes.set_xticks(range(len(producers)), producers)
axes.set(ylabel="values in the 10 s window", title="Each producer fills its own state; merge at compute")
axes.legend(fontsize=10)
plt.show()
