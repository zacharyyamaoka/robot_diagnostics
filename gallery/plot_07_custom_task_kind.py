"""
07 · Write your own task kind: a heating trend
==============================================

A task kind is any frozen dataclass with a ``source`` and three pure methods: ``start() -> state``,
``step(state, value, now) -> new state`` (every read: cheap, never mutates ``state``) and ``judge(state, now) -> Judged``
(only when publishing). This one is a trend: how fast a value is rising, in units per minute, fitted by least squares
over the window. Its step keeps five running sums per time bucket, so a read costs the same at any rate and the state
never grows; its judge merges the buckets and solves the line.

A servo held at 50 Cel starts heating at 4 Cel/min after 60 s; the trend task warns above 2 Cel/min (a number made up
for this example) long before the 60 Cel temperature limit is near.
"""

import dataclasses
import math

import matplotlib.pyplot as plt
import numpy as np
from robot_msgs.control import ServoState
from robot_msgs.std import Header

from robot_diagnostics import Limits, ServoDiagnostics, diagnose, initial_state, judge, observe
from robot_diagnostics.live import Judged


@dataclasses.dataclass(frozen=True)
class Trend:
    """The slope of ``source`` over the last ``window_s`` (least squares), in units per minute, against ``limits``."""

    source: str = "temperature"
    limits: Limits = Limits()
    unit: str = "Cel/min"
    window_s: float = 30.0
    buckets: int = 10
    title: str = "heating trend"

    def start(self):
        return []  # per bucket: [index, n, sum t, sum x, sum t*t, sum t*x]

    def step(self, state, value, now):
        if value is None:
            return state
        x, index = float(value), math.floor(now / (self.window_s / self.buckets))
        if state and state[-1][0] == index:
            _, n, st, sx, stt, stx = state[-1]
            return state[:-1] + [[index, n + 1, st + now, sx + x, stt + now * now, stx + now * x]]
        return [b for b in state if b[0] > index - self.buckets] + [[index, 1, now, x, now * now, now * x]]

    def judge(self, state, now):
        first = math.floor(now / (self.window_s / self.buckets)) - self.buckets + 1
        n, st, sx, stt, stx = (sum(b[k] for b in state if b[0] >= first) for k in range(1, 6))
        spread = n * stt - st * st
        if n < 3 or spread <= 0:
            return Judged("not_run", None, self.unit, "slope", self.limits, "TooFewReadings", f"{n} readings in the window")
        slope = round((n * stx - st * sx) / spread * 60.0, 6)  # WHY rounded: a flat line fits to 1e-13, not 0
        verdict, code = judge(slope, self.limits)
        return Judged(verdict, slope, self.unit, "slope", self.limits, code, f"rising {slope:+.2f} {self.unit} over {n} reads")


@dataclasses.dataclass(frozen=True)
class WatchedServoDiagnostics(ServoDiagnostics):
    heating: Trend | None = Trend(limits=Limits(warn_high=2.0))


spec = WatchedServoDiagnostics()
dx_state, ticks, last_tick = initial_state(spec), [], None
for i in range(int(180 * 50)):
    now = i / 50
    temperature = 50.0 + max(0.0, now - 60.0) * 4.0 / 60.0
    reading = ServoState(name=("j1",), position=np.zeros(1), temperature=np.array([temperature]), voltage=np.array([24.0]),
                         fault=np.array([0]), header=Header(stamp=now))
    dx_state = observe(spec, dx_state, reading, now)
    if last_tick is None or now - last_tick >= 5.0:  # every 5 s here, to keep the print short
        records = {r.path.rsplit(".", 1)[-1]: r for r in diagnose(spec, dx_state, now, path="bench.j1")}
        ticks.append((now, temperature, records))
        last_tick = now

for now, temperature, records in ticks[10::4]:
    heating = records["heating"]
    print(f"t = {now:5.1f} s  {temperature:5.1f} Cel  heating {heating.level:5s} {heating.code:24s} {heating.message}")

colors = {"ok": "#2e7d32", "warn": "#f9a825", "error": "#c62828", "unknown": "#757575"}
figure, axes = plt.subplots(figsize=(8, 5))
axes.plot([t for t, _, _ in ticks], [c for _, c, _ in ticks], color="#333", lw=2, label="temperature")
axes.scatter([t for t, _, _ in ticks], [c for _, c, _ in ticks], s=60, zorder=3,
             c=[colors[records["heating"].level] for _, _, records in ticks], label="heating-trend verdict")
axes.axhline(60, color=colors["warn"], ls="--", label="temperature warn (60 Cel)")
axes.set(xlabel="time (s)", ylabel="temperature (Cel)", title="a custom Trend task warns on the rise, not the level")
axes.legend(loc="upper left", fontsize=11)
plt.show()
