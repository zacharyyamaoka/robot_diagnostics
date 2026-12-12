"""
05 · Servo diagnostics in 5 minutes
===================================

A servo heats up from 45 to 75 Cel over 30 s while it is read at 50 Hz. The spec holds its own state: every read goes in with
``dx.update(reading)`` (cheap, no statistics); once a second ``dx.diagnose()`` computes, judges and returns the records, and
the part's verdict is read off the rollup. The temperature task judges the last 10 s: it warns once their mean passes 55 Cel or their max
60 Cel, and fails at a mean of 65 or a max of 70 (the catalog's board-temperature limits, Zach's own numbers). The first
tick warns: one reading is not yet a read rate, and a check that could not run is never ok.
"""

import matplotlib.pyplot as plt
import numpy as np
from robot_msgs.control import ServoState
from robot_msgs.std import Header

from robot_diagnostics import ServoDiagnostics

READ_HZ, SECONDS = 50.0, 30.0


def servo_reading(t: float) -> ServoState:
    """One read of a servo whose board warms 1 Cel/s from 45 Cel, on a 24 V supply, no fault."""
    return ServoState(name=("j1",), position=np.zeros(1), velocity=np.zeros(1), effort=np.zeros(1),
                      temperature=np.array([45.0 + t]), voltage=np.array([24.0]), fault=np.array([0]),
                      header=Header(stamp=t))


# --8<-- [start:loop]
dx = ServoDiagnostics()  # its fields are metrics, each holding its own state
ticks = []  # (time, rollup record) once a second
last_tick = None
for i in range(int(SECONDS * READ_HZ) + 1):
    now = i / READ_HZ
    dx.update(servo_reading(now), now)  # every read: each metric reads its source
    if last_tick is None or now - last_tick >= 1.0:  # the 1 Hz dx tick
        records = dx.diagnose(now, path="bench.j1")
        ticks.append((now, records[0]))
        last_tick = now
# --8<-- [end:loop]

for record in records:  # the last tick, in full: the rollup first, then one record per task
    print(f"{record.level:7s} {record.path:24s} {record.code:30s} {record.message}")

# %%
# The part's verdict over time, every 5th tick: the window's mean crosses 55 Cel before its max crosses 60.

for now, rollup in ticks[::5]:
    print(f"t = {now:4.0f} s  {rollup.level:5s} {rollup.code}")

colors = {"ok": "#2e7d32", "warn": "#f9a825", "error": "#c62828", "unknown": "#757575"}
figure, axes = plt.subplots(figsize=(8, 5))
t = np.arange(0.0, SECONDS, 0.1)
axes.plot(t, 45.0 + t, color="#333", lw=2, label="board temperature")
axes.axhspan(60, 70, color=colors["warn"], alpha=0.15, label="warn (> 60 Cel)")
axes.axhspan(70, 80, color=colors["error"], alpha=0.15, label="error (> 70 Cel)")
for now, rollup in ticks:
    axes.scatter(now, 45.0 + now, s=60, color=colors[rollup.level], zorder=3)
axes.set(xlabel="time (s)", ylabel="temperature (Cel)", title="ServoDiagnostics: one verdict per 1 Hz tick", ylim=(40, 80))
axes.legend(loc="upper left", fontsize=11)
plt.show()
