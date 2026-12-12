"""
06 · Change a threshold for your part
=====================================

A spec is pure data, so a threshold is changed the way any frozen dataclass is: ``dataclasses.replace``. The same 20 s
of a servo running at 62 to 68 Cel are judged twice: by the stock ``ServoDiagnostics`` (board limits: max warn 60,
error 70 Cel) and by a spec for a motor rated hotter (max warn 80, error 90; mean limits off). Nothing else changes.
"""

import dataclasses

import matplotlib.pyplot as plt
import numpy as np
from robot_msgs.control import ServoState
from robot_msgs.std import Header

from robot_diagnostics import Limits, ServoDiagnostics, diagnose, initial_state, observe

stock = ServoDiagnostics()
hotter = dataclasses.replace(stock, temperature=dataclasses.replace(stock.temperature, max=Limits.at_most(90.0, warn=80.0),
                                                                    mean=Limits()))
print("stock :", stock.temperature.max, stock.temperature.mean)
print("hotter:", hotter.temperature.max, hotter.temperature.mean)

readings = [ServoState(name=("j1",), position=np.zeros(1), temperature=np.array([65.0 + 3.0 * np.sin(t)]),
                       voltage=np.array([24.0]), fault=np.array([0]), header=Header(stamp=t))
            for t in np.arange(0.0, 20.0, 0.02)]

verdicts = {}
for name, spec in (("stock", stock), ("hotter", hotter)):
    dx_state = initial_state(spec)
    for reading in readings:
        dx_state = observe(spec, dx_state, reading, reading.header.stamp)
    records = diagnose(spec, dx_state, readings[-1].header.stamp, path="bench.j1")
    temperature = next(r for r in records if r.path.endswith(".temperature"))
    verdicts[name] = temperature
    print(f"{name:6s} rollup {records[0].level:5s} | temperature {temperature.level:5s} {temperature.code}")

# %%
# One window of data, two judgements.

colors = {"ok": "#2e7d32", "warn": "#f9a825", "error": "#c62828"}
figure, axes = plt.subplots(figsize=(8, 5))
t = np.array([r.header.stamp for r in readings])
axes.plot(t, [float(r.temperature[0]) for r in readings], color="#333", lw=2, label="temperature")
for name, warn, error, x in (("stock", 60, 70, 2.0), ("hotter", 80, 90, 12.0)):
    axes.hlines([warn], x, x + 6, color=colors["warn"], lw=3)
    axes.hlines([error], x, x + 6, color=colors["error"], lw=3)
    level = verdicts[name].level
    axes.text(x + 3, 93, f"{name}: {level}", ha="center", fontsize=14, weight="bold", color=colors[level])
axes.set(xlabel="time (s)", ylabel="temperature (Cel)", ylim=(55, 97),
         title="dataclasses.replace(spec.temperature, max=...): same data, another verdict")
plt.show()
