"""
07 · Several dx ticks: fast checks at 10 Hz, slow ones every 5 s
================================================================

One spec, two publish rates. Each task names its tick group (``tick="fast"``); ``diagnose(..., tick="fast")`` judges
only that group and rolls up over it alone, so a fault reaches the fast rollup within 0.1 s while the temperature's
statistics are computed every 5 s. Leaving ``tick`` out still judges every task, as before. ``replay`` takes one rate per
group (``dx_hz={"fast": 10, "slow": 0.2}``) and runs them in one pass.

The servo is read at 50 Hz, warms slowly, and raises fault 33 for 120 ms at t = 12 s.
"""

import dataclasses

import matplotlib.pyplot as plt
import numpy as np
from robot_msgs.control import ServoState
from robot_msgs.std import Header

from robot_diagnostics.live import BoxChart, Flags, Heartbeat, Rate, ServoDiagnostics, Staleness, replay, ticks

base = ServoDiagnostics()


@dataclasses.dataclass(frozen=True)
class TwoTickServoDiagnostics(ServoDiagnostics):
    heartbeat: Heartbeat | None = dataclasses.replace(base.heartbeat, tick="fast")
    stamp: Staleness | None = dataclasses.replace(base.stamp, tick="fast")
    rate: Rate | None = dataclasses.replace(base.rate, tick="fast")
    fault: Flags | None = dataclasses.replace(base.fault, tick="fast", window_s=1.0)
    temperature: BoxChart | None = dataclasses.replace(base.temperature, tick="slow")
    voltage: BoxChart | None = dataclasses.replace(base.voltage, tick="slow")


def servo_reading(t: float) -> ServoState:
    fault = 33 if 12.0 <= t < 12.12 else 0
    return ServoState(name=("j1",), position=np.zeros(1), temperature=np.array([45.0 + t / 2]), voltage=np.array([24.0]),
                      fault=np.array([fault]), header=Header(stamp=t))


spec = TwoTickServoDiagnostics()
print("tick groups:", ticks(spec))
readings = [servo_reading(i / 50) for i in range(int(30 * 50))]
published = replay(spec, readings, path="j1", dx_hz={"fast": 10.0, "slow": 0.2})

fault_seen = next(t for t, results in published["fast"] if results[0].verdict != "pass" and t >= 12.0)
print(f"fast: {len(published['fast'])} publishes, fault 33 at 12.00 s reached the fast rollup at {fault_seen:.2f} s")
for t, results in published["slow"]:
    print(f"slow t = {t:4.0f} s  {results[0].verdict:5s} {results[1].message}")

colors = {"pass": "#2e7d32", "warn": "#f9a825", "fail": "#c62828", "not_run": "#757575"}
figure, axes = plt.subplots(figsize=(8, 5))
for row, group in ((1, "fast"), (0, "slow")):
    axes.scatter([t for t, _ in published[group]], [row] * len(published[group]), s=30 if group == "fast" else 90,
                 c=[colors[results[0].verdict] for _, results in published[group]], zorder=3)
axes.annotate(f"fault 33 in the fast rollup at {fault_seen:.2f} s", (fault_seen, 1.08), (14.0, 1.35), fontsize=11,
              arrowprops={"arrowstyle": "->"})
axes.text(0.0, -0.4, "no fault task in the slow group: its rollup judges the temperature only", fontsize=11)
axes.axvspan(12.0, 12.12, color=colors["fail"], alpha=0.25, label="fault 33 (120 ms)")
axes.set(yticks=[0, 1], yticklabels=["slow tick\n0.2 Hz", "fast tick\n10 Hz"], xlabel="time (s)", ylim=(-0.6, 1.6),
         title="one spec, two ticks: each rollup over its own group")
axes.tick_params(labelsize=12)
axes.legend(loc="center right", fontsize=11)
plt.show()
