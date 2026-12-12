"""
15 · Diagnostics inside a like_keras component, on a 1 Hz dx tick
=================================================================

The standard wiring (PEP 0002, 0005): the part's component holds its own copy of the spec, calls ``dx.update`` on every read and
keeps ``dx.get_state()`` in its ``State``,
and once a second (``dx_hz``) calls ``diagnose`` and publishes the rollup on its ``diagnostics`` port, which is the
part's health (like_keras A75: a component has no health port but its own). like_keras is not a dependency of robot_diagnostics: the component is yours (here, 30
lines), the library is three pure functions.

The servo is driver_moteus' firmware twin, held at 0 rad at 50 Hz while its board warms 3 Cel/s from 40 Cel, run 10 s in
lockstep. Then ``get_state`` -> JSON -> ``set_state`` into a fresh component: the diagnostics it computes from the restored
``dx_state`` are the ones the running component would have published.
"""

import dataclasses
import json
import os
import sys
from typing import Any

os.environ.setdefault("BAM_LANE_NO_DEVICES", "1")  # WHY: a simulated part only; refuse any real device
sys.path.insert(0, os.environ.get("DRIVER_MOTEUS_SRC", "/home/bam/driver_moteus/src"))

import like_keras as lk  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from like_keras.component import path  # noqa: E402
from like_keras.data_recorder import DataRecorder  # noqa: E402
from like_keras.system import get_state, set_state  # noqa: E402
from robot_models.joint_model import RigidJointModel  # noqa: E402
from robot_msgs.control import ServoCommand, ServoState  # noqa: E402
from robot_msgs.std import DiagnosticRecord  # noqa: E402

from driver_moteus.part import MoteusServoPart  # noqa: E402

from robot_diagnostics import ServoDiagnostics, diagnose  # noqa: E402


# --8<-- [start:component]
class ServoPart(lk.Component):
    """One servo on ports, its driver inside, its diagnostics inside: update every read, diagnose on the dx tick."""

    @dataclasses.dataclass(frozen=True)
    class Config:
        dx: ServoDiagnostics = ServoDiagnostics()
        dx_hz: float = 1.0  # his old DiagnosticsMixin's dx_tick_hz default

    @dataclasses.dataclass
    class State:
        dx_state: dict = dataclasses.field(default_factory=dict)  # plain data: survives get/set state and JSON
        dx_tick_at: float | None = None

    set_state = lk.In(ServoCommand, optional=True)
    current_state = lk.Out(ServoState)
    diagnostics = lk.Out(DiagnosticRecord)

    def __init__(self, driver: Any = None, config: Any = None, **params: Any) -> None:
        super().__init__(config, **params)
        self.__dict__["driver"] = driver
        self.__dict__["dx"] = self.config.dx.fresh()  # this part's own diagnostics: a copy of the spec, holding its state

    def forward(self, set_state):
        if set_state is not None:
            self.driver.command(set_state)
        reading, now, dx = self.driver.read(), self.now(), self.dx
        if self.state.dx_state and self.state.dx_state is not self.__dict__.get("dx_out"):
            dx.set_state(self.state.dx_state)  # the State was set from outside (a restore): load it
        dx.update(reading, now)  # every read: each metric updates its own state
        self.state.dx_state = self.__dict__["dx_out"] = dx.get_state()  # the State holds dx.get_state()
        if self.state.dx_tick_at is not None and now - self.state.dx_tick_at < 1.0 / self.config.dx_hz:
            return reading, None  # no dx tick this step: nothing computed, nothing sent
        self.state.dx_tick_at = now
        records = dx.diagnose(now, path=path(self), expected_period_s=1.0 / self.config.dx_hz)
        return reading, records[0]
# --8<-- [end:component]


class HeatingServo(MoteusServoPart):
    """The twin, with its board temperature rising over (virtual) time: the one thing this example makes up."""

    def read(self):
        self._t0 = getattr(self, "_t0", self.clock.monotonic())
        self.twin.set_environment(temperature_c=40.0 + 3.0 * (self.clock.monotonic() - self._t0))
        return super().read()


class Hold(lk.Component):
    command = lk.Out(ServoCommand)

    def forward(self):
        return ServoCommand(name=("j1",), position=np.zeros(1), velocity=np.zeros(1))


class Rows:
    """A data-recorder backend that keeps every message in memory."""

    def __init__(self):
        self.rows = []

    def open(self, *args, **kwargs):
        pass

    def write(self, topic, value, time_s, *args, **kwargs):
        self.rows.append((topic, value, time_s))

    def frame(self, *args, **kwargs):
        pass

    def close(self):
        pass


driver = HeatingServo("j1", model=RigidJointModel(inertia_kg_m2=0.01, damping_nm_s_rad=0.05), period_s=0.02)
rows = Rows()
with lk.System("bench") as bench:
    hold, servo = Hold(), ServoPart(driver=driver)
    servo(set_state=hold.command)
deployment = lk.Deployment(bench, realtime=False, recorder=DataRecorder(rows))
deployment.place(hold, servo, hz=50.0)
try:
    deployment.start(until=10.0)
finally:
    deployment.stop()
    driver.close()

published = [(t, record) for topic, record, t in rows.rows if topic == "bench.servo.diagnostics"]
reads = [record for topic, record, _ in rows.rows if topic == "bench.servo.current_state"]
print(f"{len(reads)} reads observed, {len(published)} diagnostics published (one per dx tick)")
for t, record in published:
    print(f"t = {t:5.2f} s  {record.level:5s} {record.code:34s} {record.message}")
print(f"health (the diagnostics rollup: like_keras gives a component no health port of its own, A75): "
      f"{published[-1][1].level} {published[-1][1].code}")

# %%
# ``get_state`` -> JSON -> ``set_state``: the dx_state is plain data, so it travels as JSON and a fresh component carries on
# from it.

saved = get_state(servo)
text = json.dumps(dataclasses.asdict(saved))
fresh = ServoPart(driver=None)
set_state(fresh, ServoPart.State(**json.loads(text)))
now = saved.dx_state["t"]
before = [(record.path, record.level, record.code, record.message) for record in diagnose(servo.config.dx, saved.dx_state, now, path="bench.servo")]
after = [(record.path, record.level, record.code, record.message) for record in diagnose(fresh.config.dx, fresh.state.dx_state, now, path="bench.servo")]
print(f"dx_state: {len(text)} bytes of JSON, {saved.dx_state['readings']} readings folded in")
print("same diagnostics after the round trip:", before == after)

colors = {"ok": "#2e7d32", "warn": "#f9a825", "error": "#c62828", "unknown": "#757575"}
figure, axes = plt.subplots(figsize=(8, 5))
start = reads[0].header.stamp
axes.plot([reading.header.stamp - start for reading in reads], [float(reading.temperature[0]) for reading in reads], color="#333", lw=1.5,
          label="board temperature (every read)")
for t, record in published:
    axes.axvline(t, color=colors[record.level], lw=4, alpha=0.6)
    axes.text(t + 0.08, 41, record.level, rotation=90, fontsize=11, color=colors[record.level])
axes.axhspan(60, 70, color=colors["warn"], alpha=0.12)
axes.set(xlabel="time (s)", ylabel="temperature (Cel)", title="update at 50 Hz, diagnose at 1 Hz (the dx tick)")
axes.legend(loc="upper left", fontsize=11)
plt.show()
