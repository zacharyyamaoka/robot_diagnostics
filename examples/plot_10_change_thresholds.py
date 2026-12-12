"""
10 · Change a threshold for your part
=====================================

A part following a stock driver changes only its gates: ``spec.with_gates({...})`` replaces a gate (None removes one) and
leaves every metric as it is. The same 20 s of a servo running at 62 to 68 Cel are judged twice: by the stock
``ServoDiagnostics`` (board gates: max warn 60, error 70 Cel) and by a spec for a motor rated hotter (max warn 80, error 90;
the mean gate off). Nothing else changes. (The pre-0.3.0 way, ``dataclasses.replace(spec.temperature, max=...)``, still
works: an inline threshold overrides the gate on the same reading.)
"""

import matplotlib.pyplot as plt
import numpy as np
from robot_msgs.control import ServoState
from robot_msgs.std import Header

from robot_diagnostics import ServoDiagnostics, at_most, diagnose, initial_state, update

stock = ServoDiagnostics()
hotter = stock.with_gates({"temperature.max": at_most(90.0, warn=80.0), "temperature.mean": None})
for name, spec in (("stock", stock), ("hotter", hotter)):
    print(f"{name:6s}:", {key: spec.gates.get(key).judge for key in spec.gates.keys() if key.startswith("temperature")})
assert hotter.temperature == stock.temperature  # the metric is untouched

readings = [ServoState(name=("j1",), position=np.zeros(1), temperature=np.array([65.0 + 3.0 * np.sin(t)]),
                       voltage=np.array([24.0]), fault=np.array([0]), header=Header(stamp=t))
            for t in np.arange(0.0, 20.0, 0.02)]

verdicts = {}
for name, spec in (("stock", stock), ("hotter", hotter)):
    dx_state = initial_state(spec)
    for reading in readings:
        dx_state = update(spec, dx_state, reading, reading.header.stamp)
    records = diagnose(spec, dx_state, readings[-1].header.stamp, path="bench.j1")
    temperature = next(record for record in records if record.path.endswith(".temperature"))
    verdicts[name] = temperature
    print(f"{name:6s} rollup {records[0].level:5s} | temperature {temperature.level:5s} {temperature.code}")

# %%
# One window of data, two judgements.

colors = {"ok": "#2e7d32", "warn": "#f9a825", "error": "#c62828"}
figure, axes = plt.subplots(figsize=(8, 5))
t = np.array([reading.header.stamp for reading in readings])
axes.plot(t, [float(reading.temperature[0]) for reading in readings], color="#333", lw=2, label="temperature")
for name, warn, error, x in (("stock", 60, 70, 2.0), ("hotter", 80, 90, 12.0)):
    axes.hlines([warn], x, x + 6, color=colors["warn"], lw=3)
    axes.hlines([error], x, x + 6, color=colors["error"], lw=3)
    level = verdicts[name].level
    axes.text(x + 3, 93, f"{name}: {level}", ha="center", fontsize=14, weight="bold", color=colors[level])
axes.set(xlabel="time (s)", ylabel="temperature (Cel)", ylim=(55, 97),
         title="spec.with_gates({...}): same data, another verdict")
plt.show()
