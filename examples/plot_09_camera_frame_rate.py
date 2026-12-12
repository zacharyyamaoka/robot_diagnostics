"""
09 · A camera's frame rate and a frozen stream
==============================================

A colour camera streams at 30 fps for 10 s, then its driver keeps handing back the same frame (the stamp stops moving)
for 2 s, then it recovers at 12 fps. ``CameraDiagnostics`` reads each robot_msgs ``Image``: the frame-rate task (from
the frames' own stamps) warns below 27 fps and fails below 15; the stamp task warns once the stamp has not moved for 3
frame periods. Thresholds marked *proposed* warn and never fail until you set your own (the catalog's rule).
"""

import matplotlib.pyplot as plt
import numpy as np
from robot_msgs.sensor import Image
from robot_msgs.std import Header

from robot_diagnostics import CameraDiagnostics, diagnose, initial_state, update
from robot_diagnostics.live import results

rng = np.random.default_rng(7)
picture = rng.integers(0, 255, (120, 160, 3), dtype=np.uint8)


def frames():
    """(arrival time, frame): 30 fps, then the same frame re-sent for 2 s, then 12 fps."""
    t = 0.0
    while t < 10.0:
        yield t, Image(data=picture, encoding="rgb8", header=Header(stamp=t))
        t += 1 / 30
    frozen = Image(data=picture, encoding="rgb8", header=Header(stamp=t))
    while t < 12.0:
        yield t, frozen  # the driver returns its last frame again: arrivals continue, the stamp does not move
        t += 1 / 30
    while t < 24.0:
        yield t, Image(data=picture, encoding="rgb8", header=Header(stamp=t))
        t += 1 / 12


spec = CameraDiagnostics()
dx_state = initial_state(spec)
ticks, last_tick = [], None
for now, frame in frames():
    dx_state = update(spec, dx_state, frame, now)
    if last_tick is None or now - last_tick >= 1.0 - 1e-9:  # the 1 Hz dx tick
        records = diagnose(spec, dx_state, now, path="cell.overhead")
        ticks.append((now, {record.path.rsplit(".", 1)[-1]: record for record in records[1:]}, results(spec, dx_state, now)))
        last_tick = now

for now, rows, _ in ticks:
    if round(now) in (5, 11, 13, 23):
        print(f"t = {now:5.2f} s")
        for name in ("frame_rate", "stamp"):
            print(f"  {rows[name].level:5s} {rows[name].code:34s} {rows[name].message}")

# %%
# The numbers behind the records come from ``results`` (the same judgement, as Results with their values).

colors = {"ok": "#2e7d32", "warn": "#f9a825", "error": "#c62828", "unknown": "#757575"}
times = [now for now, _, _ in ticks]
figure, (rate_axes, stamp_axes) = plt.subplots(2, 1, figsize=(8, 5), sharex=True)
for axes, name, label in ((rate_axes, "frame_rate", "frame rate (Hz)"), (stamp_axes, "stamp", "stamp age (s)")):
    values = [next(record.value for record in judged if record.subject == name) for _, _, judged in ticks]
    values = [np.nan if value is None else value for value in values]
    axes.plot(times, values, color="#333", lw=1.5)
    axes.scatter(times, values, c=[colors[rows[name].level] for _, rows, _ in ticks], s=40, zorder=3)
    axes.set_ylabel(label)
rate_axes.axhline(27, color=colors["warn"], ls="--", label="warn < 27 fps")
rate_axes.axhline(15, color=colors["error"], ls="--", label="error < 15 fps (proposed: shows as warn)")
rate_axes.legend(fontsize=9, loc="lower left")
stamp_axes.axhline(0.1, color=colors["warn"], ls="--", label="warn > 0.1 s")
stamp_axes.legend(fontsize=9)
stamp_axes.set_xlabel("time (s)")
rate_axes.set_title("CameraDiagnostics: 30 fps, a frozen stream, then 12 fps")
plt.show()
