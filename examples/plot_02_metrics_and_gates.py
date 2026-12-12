"""
02 · The same metrics, plus gates: ok, warn, error
==================================================

A spec puts the metrics of example 01 in one frozen dataclass (its fields, each bound to the ``source`` it reads from a
reading) and adds **gates**: one block keyed ``"<metric>.<reading>"``. A gate judges one reading with stock
``Thresholds`` (``at_most``, ``at_least``) or your own function; a metric without a gate is still tracked and shown, it
just never rolls up into the part's verdict (``voltage`` below).

The spec holds its own state: ``dx.update(reading)`` takes the whole reading (every metric reads its source),
``dx.compute()`` gives the numbers, ``dx.diagnose()`` lets the gates judge them and returns the records, rollup first. A part tunes only its gates: ``dx.with_gates({...})``.
"""

import dataclasses

import matplotlib.pyplot as plt
import numpy as np
from robot_msgs.control import ServoState
from robot_msgs.std import Header

from robot_diagnostics.live import BoxChart, Diagnostics, Gates, Rate, at_least, at_most


# --8<-- [start:spec]
@dataclasses.dataclass(frozen=True)
class BenchServo(Diagnostics):
    temperature: BoxChart | None = BoxChart(source="temperature", unit="Cel")
    rate: Rate | None = Rate(source="header.stamp", title="read rate")
    voltage: BoxChart | None = BoxChart(source="voltage", unit="V", headline="min")   # tracked, no gate
    gates: Gates = Gates({
        "heartbeat": at_most(5.0, warn=0.06),
        "temperature.max": at_most(70.0, warn=60.0),
        "temperature.p95": at_most(65.0, warn=58.0),
        "rate": at_least(25.0, warn=45.0),
        "rate.max_gap": at_most(warn=0.06),
    })


def servo(t: float, board: float) -> ServoState:
    return ServoState(name=("j1",), position=np.zeros(1), temperature=np.array([board]), voltage=np.array([24.0]),
                      fault=np.array([0]), header=Header(stamp=t))


dx = BenchServo()
tuned = dx.with_gates({"temperature.max": at_most(80.0, warn=72.0), "temperature.p95": None})   # a hotter-rated board
rng = np.random.default_rng(1)
ticks = []
for i in range(60 * 50):
    t = i / 50
    reading = servo(t, 38.0 + 30.0 * (1.0 - np.exp(-t / 25.0)) + rng.normal(0.0, 0.3))
    dx.update(reading, t)
    tuned.update(reading, t)
    if i % 50 == 0:
        ticks.append((t, dx.compute(t)["temperature"].max, dx.diagnose(t, path="bench.j1")[0],
                      tuned.diagnose(t, path="bench.j1")[0]))
# --8<-- [end:spec]

for t, hottest, rollup, rolled in ticks[10::10]:
    print(f"t = {t:4.0f} s  max {hottest:5.1f} Cel  stock: {rollup.level:5s} {rollup.code:32s} tuned: {rolled.level}")
print()
for record in dx.diagnose(ticks[-1][0], path="bench.j1"):
    print(f"{record.level:7s} {record.path:22s} {record.code:30s}")

colors = {"ok": "#2e7d32", "warn": "#f9a825", "error": "#c62828", "unknown": "#757575"}
figure, axes = plt.subplots(figsize=(8, 5))
axes.plot([t for t, *_ in ticks], [max_temperature for _, max_temperature, _, _ in ticks], color="#333", label="temperature.max (10 s window)")
axes.axhline(60.0, color=colors["warn"], ls="--", label="gate: warn above 60")
axes.axhline(70.0, color=colors["error"], ls="--", label="gate: error above 70")
axes.scatter([t for t, *_ in ticks], [74.0] * len(ticks), c=[colors[record.level] for _, _, record, _ in ticks], s=30,
             label="stock gates' verdict")
axes.scatter([t for t, *_ in ticks], [76.5] * len(ticks), c=[colors[record.level] for *_, record in ticks], s=30, marker="s",
             label="with_gates(max 80 / warn 72)")
axes.set(xlabel="time (s)", ylabel="Cel", title="Gates judge the computed readings", ylim=(35, 79))
axes.legend(loc="lower right", fontsize=9)
plt.show()
