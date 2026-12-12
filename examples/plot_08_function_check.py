"""
08 · Any function as a check
============================

Custom logic needs no new task kind: ``Check(fn=...)`` wraps a plain module-level function. When the task is judged,
``fn(window)`` gets the window's samples (``window.values``, ``window.stamps``, ``window.now``) and returns a number (judged
against ``limits``, so thresholds stay data), ``(level, message)`` / ``(level, code, message)``, a bool, a ``Judged``, or
None (could not tell: never ok). A function that raises is reported, not propagated. This is ROS diagnostic_updater's
``FunctionDiagnosticTask``, as frozen data.

Two checks on one servo: how much its position jitters while it should hold still (fed by ``update`` from
``position``), and a queue depth that a producer elsewhere ``update_metric``\\ s, classified by its own rule.
"""

import dataclasses

import matplotlib.pyplot as plt
import numpy as np
from robot_msgs.control import ServoState
from robot_msgs.std import Header

from robot_diagnostics import Limits
from robot_diagnostics.live import Check, ServoDiagnostics, Window, diagnose, initial_state, update, update_metric

DEG = np.pi / 180


def peak_to_peak(window: Window) -> float:
    """How far the value wandered over the window."""
    numbers = window.numbers()
    return max(numbers) - min(numbers)


def queue_level(window: Window):
    """A queue is fine below 50, a warning up to 100, an error above, with its own code."""
    worst = max(window.values)
    if worst > 100:
        return "error", "Overflow", f"queue reached {worst}"
    if worst > 50:
        return "warn", f"queue reached {worst}"
    return "ok", f"queue at most {worst}"


@dataclasses.dataclass(frozen=True)
class HoldingServoDiagnostics(ServoDiagnostics):
    jitter: Check | None = Check(fn=peak_to_peak, source="position", unit="rad", window_s=2.0,
                                 limits=Limits(warn_high=0.5 * DEG, error_high=2 * DEG), title="hold jitter")
    queue: Check | None = Check(fn=queue_level, window_s=2.0, title="command queue")


rng = np.random.default_rng(0)
spec = HoldingServoDiagnostics()
dx_state = initial_state(spec)
positions, depths, ticks = [], [], []
next_tick = 0.0
for i in range(int(30 * 50)):
    now = i / 50
    noise = (0.05 if now < 10 else 0.4 if now < 20 else 0.05) * DEG  # the hold loosens between 10 and 20 s
    position = float(rng.normal(0.0, noise))
    reading = ServoState(name=("j1",), position=np.array([position]), temperature=np.array([40.0]),
                         voltage=np.array([24.0]), fault=np.array([0]), header=Header(stamp=now))
    dx_state = update(spec, dx_state, reading, now)
    depth = int(20 + max(0.0, now - 18.0) * 12) if now < 27 else 10  # a consumer stalls at 18 s, recovers at 27 s
    if i % 5 == 0:  # the producer, at 10 Hz, somewhere else
        dx_state = update_metric(spec, dx_state, "queue", depth, now)
    positions.append((now, position / DEG))
    depths.append((now, depth))
    if now >= next_tick - 1e-9:
        records = {record.path.rsplit(".", 1)[-1]: record for record in diagnose(spec, dx_state, now, path="j1")}
        ticks.append((now, records["jitter"], records["queue"]))
        next_tick = now + 1.0

for now, jitter, queue in ticks[5::4]:
    print(f"t = {now:4.0f} s  jitter {jitter.level:5s} {jitter.code:26s} queue {queue.level:5s} {queue.code:16s} "
          f"{queue.message.split('; ')[-1]}")

colors = {"ok": "#2e7d32", "warn": "#f9a825", "error": "#c62828", "unknown": "#757575"}
figure, (top, bottom) = plt.subplots(2, 1, figsize=(8, 5), sharex=True)
top.plot([t for t, _ in positions], [position for _, position in positions], color="#333", lw=0.8)
top.scatter([t for t, _, _ in ticks], [1.4] * len(ticks), c=[colors[j.level] for _, j, _ in ticks], s=40, zorder=3)
top.text(0.0, 1.55, "hold jitter verdict (peak_to_peak)", fontsize=10)
top.set(ylabel="position (deg)", title="Check(fn): your function, judged on the dx tick", ylim=(-1.6, 1.9))
bottom.plot([t for t, _ in depths], [depth for _, depth in depths], color="#333", lw=1.5)
bottom.scatter([t for t, _, _ in ticks], [125] * len(ticks), c=[colors[q.level] for _, _, q in ticks], s=40, zorder=3)
bottom.text(0.0, 132, "command queue verdict (queue_level)", fontsize=10)
bottom.set(xlabel="time (s)", ylabel="queue depth", ylim=(0, 145))
for axes in (top, bottom):
    axes.tick_params(labelsize=11)
plt.show()
