"""
06 · Record from anywhere: a callback's rate and latency
========================================================

Not everything worth watching is a reading. A planner callback, a publisher, a loop that never calls ``read``: each can
log one value into one named task with ``update_metric(spec, dx_state, task, value, now)`` (the pure version of ROS
diagnostic_updater's ``FrequencyStatus.tick()``). A task with ``source=recorded`` is fed by ``update_metric`` only, so ``update``
never counts it twice; a spec may mix both, and the 1 Hz ``diagnose`` judges them together.

Here a planner is meant to run at 10 Hz within 20 ms. From t = 10 s to 16 s it struggles: each plan takes 45 ms and it
runs at 6 Hz. The servo it drives is read at 50 Hz through ``update`` as usual.
"""

import dataclasses

import matplotlib.pyplot as plt
import numpy as np
from robot_msgs.control import ServoState
from robot_msgs.std import Header

from robot_diagnostics import Limits
from robot_diagnostics.live import BoxChart, Rate, ServoDiagnostics, diagnose, initial_state, update, update_metric, recorded


@dataclasses.dataclass(frozen=True)
class PlannedServoDiagnostics(ServoDiagnostics):
    # fed by update_metric() from the planner callback, never by update()
    plan_rate: Rate | None = Rate(source=recorded, limits=Limits.at_least(5.0, warn=9.0), limits_from="his",
                                  window_s=2.0, title="plan rate")
    plan_time: BoxChart | None = BoxChart(source=recorded, unit="s", max=Limits.at_most(0.1, warn=0.02), limits_from="his",
                                          window_s=2.0, title="plan time")


def servo_reading(t: float) -> ServoState:
    return ServoState(name=("j1",), position=np.zeros(1), temperature=np.array([40.0]), voltage=np.array([24.0]),
                      fault=np.array([0]), header=Header(stamp=t))


spec = PlannedServoDiagnostics()
dx_state = initial_state(spec)
plans, ticks = [], []  # (t, plan time) per plan; (t, rollup, plan_rate, plan_time) per 1 Hz tick
next_plan, next_tick = 0.0, 0.0
for i in range(int(25 * 50)):
    now = i / 50
    dx_state = update(spec, dx_state, servo_reading(now), now)  # the servo: every read
    if now >= next_plan - 1e-9:  # the planner callback, somewhere else in the program
        struggling = 10.0 <= now < 16.0
        took = 0.045 if struggling else 0.008
        dx_state = update_metric(spec, dx_state, "plan_rate", now, now)  # its stamp: the rate
        dx_state = update_metric(spec, dx_state, "plan_time", took, now)  # how long it took
        plans.append((now, took))
        next_plan = now + (1 / 6 if struggling else 0.1)
    if now >= next_tick - 1e-9:  # the 1 Hz dx tick
        records = {record.path.rsplit(".", 1)[-1]: record for record in diagnose(spec, dx_state, now, path="cell.j1")}
        ticks.append((now, records["j1"], records["plan_rate"], records["plan_time"]))
        next_tick = now + 1.0

for now, rollup, rate, took in ticks[8:20:2]:
    print(f"t = {now:4.0f} s  {rollup.level:5s} {rollup.code:28s} | {rate.message}")

colors = {"ok": "#2e7d32", "warn": "#f9a825", "error": "#c62828", "unknown": "#757575"}
figure, axes = plt.subplots(figsize=(8, 5))
axes.plot([t for t, _ in plans], [1000 * plan_time for _, plan_time in plans], color="#333", lw=1.5, label="plan time (recorded)")
axes.axhline(20, color=colors["warn"], ls="--", label="warn above 20 ms")
for now, rollup, _, _ in ticks:
    axes.scatter(now, 62, s=70, color=colors[rollup.level], zorder=3)
axes.text(0.0, 66, "the part's verdict, one per 1 Hz tick", fontsize=11)
axes.set(xlabel="time (s)", ylabel="plan time (ms)", title="update_metric() from a callback, judged with the servo's reads",
         ylim=(0, 72))
axes.legend(loc="center right", fontsize=11)
plt.show()
