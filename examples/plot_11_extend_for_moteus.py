"""
11 · Extend the servo spec for a moteus
=======================================

A part extends its type's standard spec by subclassing it: override a field's default, add fields. Here a moteus gets
its own fault-code table (32-50 a fault, 96-105 a limiter engaged: Zach's moteus ErrorDef table, catalog
``driver.faults``), the 36 V rack supply's bus-voltage band, and a new task: the share of reads on a limiter.

The servo is driver_moteus' firmware twin (``MoteusServoPart``: the board's own position loop on a rigid joint, no device
is opened), held at 0 rad at 50 Hz while its supply sags from 36 V to 27 V over 20 s.
"""

import dataclasses
import os
import sys

os.environ.setdefault("BAM_LANE_NO_DEVICES", "1")  # WHY: a simulated part only; refuse any real device
sys.path.insert(0, os.environ.get("DRIVER_MOTEUS_SRC", "/home/bam/driver_moteus/src"))

import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from robot_models.joint_model import RigidJointModel  # noqa: E402
from robot_msgs.control import ServoCommand  # noqa: E402

from driver_moteus.part import MoteusServoPart  # noqa: E402

from robot_diagnostics import Limits, ServoDiagnostics, diagnose, initial_state, update  # noqa: E402
from robot_diagnostics.live import BoxChart, Flags, Percent  # noqa: E402


def limiter_engaged(state) -> bool:
    """A moteus fault code in 96-105 means a limiter is holding the output back (not a fault)."""
    return 96 <= int(state.fault[0]) <= 105


@dataclasses.dataclass(frozen=True)
class MoteusServoDiagnostics(ServoDiagnostics):
    # his moteus ErrorDef table (catalog driver.faults, "his code"): 32-50 is a hard fault, 96-105 a limiter
    fault: Flags | None = Flags(source="fault", code="MoteusFault", ok=(0,), error=((32, 50),), warn=((96, 105),),
                                unlisted="warn", limits_from="his code",
                                names=((33, "motor driver fault"), (39, "over temperature"), (101, "current limit")))
    # catalog driver.bus_voltage (proposed): the 36 V rack supply's band, 30 to 45 V
    voltage: BoxChart | None = BoxChart(source="voltage", unit="V", headline="min", min=Limits.at_least(30.0),
                                        max=Limits.at_most(45.0), limits_from="proposed")
    # catalog driver.saturation (agent, SATURATION_GATE): more than 2 % of reads on a limiter warns
    limiter_share: Percent | None = Percent(source=limiter_engaged, limits=Limits(warn_high=2.0), limits_from="agent",
                                            title="reads on a limiter")


spec = MoteusServoDiagnostics()
print("tasks:", ", ".join(name for name, _ in spec.tasks()))
for code in (0, 33, 101, 7):
    rank, _ = spec.fault.classify(code)
    print(f"fault {code:3d} -> {({0: 'ok', 1: 'warn', 4: 'error'})[rank]}")

servo = MoteusServoPart("j1", model=RigidJointModel(inertia_kg_m2=0.01, damping_nm_s_rad=0.05), period_s=0.02)
hold = ServoCommand(name=("j1",), position=np.zeros(1), velocity=np.zeros(1))
dx_state, ticks, last_tick, start = initial_state(spec), [], None, None
try:
    for i in range(1000):  # 20 s at 50 Hz on the twin's virtual clock
        servo.twin.set_environment(bus_voltage_v=36.0 - 9.0 * i / 1000, temperature_c=40.0)
        servo.command(hold)
        reading = servo.read()
        now = reading.header.stamp
        start = now if start is None else start
        dx_state = update(spec, dx_state, reading, now)
        if last_tick is None or now - last_tick >= 1.0 - 1e-9:
            records = diagnose(spec, dx_state, now, path="rack.j1")
            ticks.append((now - start, float(reading.voltage[0]), records))
            last_tick = now
finally:
    servo.close()

for t, volts, records in ticks[::4]:
    voltage = next(record for record in records if record.path.endswith(".voltage"))
    print(f"t = {t:4.1f} s  bus {volts:4.1f} V  rollup {records[0].level:5s}  voltage {voltage.level:5s} {voltage.code}")

# %%
# The band's lower bound is *proposed*, so the sag below 30 V shows as a warning that says so, never an error.

colors = {"ok": "#2e7d32", "warn": "#f9a825", "error": "#c62828", "unknown": "#757575"}
figure, axes = plt.subplots(figsize=(8, 5))
axes.plot([t for t, _, _ in ticks], [volts for _, volts, _ in ticks], color="#333", lw=2, label="bus voltage (twin)")
axes.scatter([t for t, _, _ in ticks], [volts for _, volts, _ in ticks], s=70, zorder=3,
             c=[colors[next(record for record in records if record.path.endswith(".voltage")).level] for _, _, records in ticks])
axes.axhspan(30, 45, color="#2e7d32", alpha=0.1, label="rack band 30-45 V (proposed)")
axes.set(xlabel="time (s)", ylabel="bus voltage (V)", ylim=(25, 40), title="MoteusServoDiagnostics on driver_moteus' twin")
axes.legend(loc="lower left", fontsize=11)
plt.show()
