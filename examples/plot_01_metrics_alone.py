"""
01 · Metrics alone: update anywhere, compute when you need the numbers
======================================================================

Diagnostics start with metrics, and a metric needs no gate. Here two of ``robot_metrics.stats`` track a simulated servo:
its board temperature (``BoxChart``: min, max, mean, rms, p50 / p90 / p95 over the last 10 s) and its read rate (``Rate``,
from each reading's own stamp, with the longest gap).

**Update** is cheap and can happen anywhere (every read here, at 50 Hz). **Compute** is when you want the numbers (once a
second here, as a publisher would). Nothing is judged: these are numbers, not verdicts. Each ``Tracker`` holds its own state;
``tracker.state`` is plain data you can store and put back.
"""

import matplotlib.pyplot as plt
import numpy as np
from robot_metrics.stats import BoxChart, Rate

temperature = BoxChart(unit="Cel", window_s=10.0).tracker()   # a metric that holds its own state
rate = Rate(window_s=10.0).tracker()

rng = np.random.default_rng(1)
t = 0.0
computed = []  # (now, temperature result, rate result) once a second
while t < 60.0:
    board = 38.0 + 22.0 * (1.0 - np.exp(-t / 25.0)) + rng.normal(0.0, 0.3)  # the board warms up
    temperature.update(board, t)   # update: every read
    rate.update(t, t)              # a Rate reads the reading's own stamp
    if abs(t - round(t)) < 1e-9:   # compute: once a second
        computed.append((t, temperature.compute(t), rate.compute(t)))
    # a stall from t = 30 s to 30.4 s: the read loop misses 20 periods
    t = round(t + (0.42 if abs(t - 30.0) < 1e-9 else 0.02), 6)

print(f"t = {computed[0][0]:4.0f} s  rate: {computed[0][2].reason} (warming up: {computed[0][2].warming_up})")
for now, temp, hz in computed[5::10]:
    print(f"t = {now:4.0f} s  max {temp['max']:5.2f}  p95 {temp['p95']:5.2f}  mean {temp['mean']:5.2f} Cel  "
          f"| {hz.value:5.1f} Hz, longest gap {hz['max_gap'] * 1000:4.0f} ms")

times = [now for now, _, _ in computed]
figure, (top, bottom) = plt.subplots(2, 1, figsize=(8, 6), sharex=True)
top.fill_between(times, [stats["min"] for _, stats, _ in computed], [stats["max"] for _, stats, _ in computed], color="#90caf9",
                 label="min to max over the last 10 s")
top.plot(times, [stats["p95"] for _, stats, _ in computed], color="#1565c0", label="p95")
top.plot(times, [stats["mean"] for _, stats, _ in computed], color="#333", ls="--", label="mean")
top.set(ylabel="board temperature (Cel)", title="Metrics only: the numbers, no verdicts")
top.legend(loc="lower right", fontsize=10)
gaps = [(now, rate["max_gap"] * 1000) for now, _, rate in computed if rate.ok]  # the first compute has one stamp: no rate yet (rate.reason)
bottom.plot([now for now, _ in gaps], [gap for _, gap in gaps], color="#6a1b9a", label="longest gap (ms)")
bottom.set(xlabel="time (s)", ylabel="longest gap (ms)")
bottom.legend(loc="upper left", fontsize=10)
plt.show()
