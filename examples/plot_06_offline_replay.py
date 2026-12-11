"""
06 · Replay a recording offline: the same verdicts as live
==========================================================

What a part said live can be re-derived from its recorded reads: ``replay`` runs the same ``observe`` on every reading and
the same ``diagnose`` on the same 1 Hz tick, so an offline run of the same spec gives the verdicts the component published,
word for word. Change the spec (a threshold, a new task) and the replay says what the part *would* have said.

The run: the component of example 05 on driver_moteus' twin, its board warming 3 Cel/s, recorded by like_keras' data
recorder (an in-memory backend here; MCAP on a robot). Then the recorded ``current_state`` reads are replayed twice: with
the same spec, and with a spec rated 10 Cel hotter.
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
from robot_models.joint_model import RigidJointModel  # noqa: E402
from robot_msgs.control import ServoCommand, ServoState  # noqa: E402
from robot_msgs.std import DiagnosticRecord  # noqa: E402

from driver_moteus.part import MoteusServoPart  # noqa: E402

from robot_diagnostics import Limits, ServoDiagnostics, diagnose, initial_state, observe, replay  # noqa: E402
from robot_diagnostics.live import health_of, to_diagnostic_record  # noqa: E402


class ServoPart(lk.Component):
    """One servo on ports, its driver inside, its diagnostics inside: observe every read, diagnose on the dx tick."""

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

    def forward(self, set_state):
        if set_state is not None:
            self.driver.command(set_state)
        reading, now, spec = self.driver.read(), self.now(), self.config.dx
        self.state.dx_state = observe(spec, self.state.dx_state or initial_state(spec), reading, now)  # every read
        if self.state.dx_tick_at is not None and now - self.state.dx_tick_at < 1.0 / self.config.dx_hz:
            return reading, None  # no dx tick this step: nothing computed, nothing sent
        self.state.dx_tick_at = now
        records = diagnose(spec, self.state.dx_state, now, path=path(self), expected_period_s=1.0 / self.config.dx_hz)
        self.health(*health_of(records[0]))
        return reading, records[0]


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
    deployment.start(until=12.0)
finally:
    deployment.stop()
    driver.close()

live = [(t, record) for topic, record, t in rows.rows if topic == "bench.servo.diagnostics"]
recording = [(t, reading) for topic, reading, t in rows.rows if topic == "bench.servo.current_state"]
print(f"recorded {len(recording)} reads and {len(live)} live diagnostics")

# %%
# Offline: the recorded reads, the recorder's clock as ``now``, the same spec.

clock = {id(reading): t for t, reading in recording}
LEVEL = {"pass": "ok", "warn": "warn", "fail": "error", "not_run": "unknown"}
spec = ServoPart.Config().dx
offline = replay(spec, [reading for _, reading in recording], path="bench.servo", now=lambda reading: clock[id(reading)])
live_said = [(t, r.level, r.code, r.message) for t, r in live]
replay_said = [(t, LEVEL[rs[0].verdict], rs[0].code, to_diagnostic_record(rs[0], stamp=t).message) for t, rs in offline]
print("offline == live (tick, level, code and message):", replay_said == live_said)
for (t, record), (_, results_) in list(zip(live, offline))[::3]:
    print(f"t = {t:5.2f} s  live {record.level:5s} {record.code:32s} replay {LEVEL[results_[0].verdict]:5s} {results_[0].code}")

# %%
# The same recording, judged by a spec rated 10 Cel hotter: what the part would have said.

hotter = dataclasses.replace(spec, temperature=dataclasses.replace(spec.temperature, max=Limits.at_most(80.0, warn=70.0),
                                                                   mean=Limits.at_most(75.0, warn=65.0)))
what_if = replay(hotter, [reading for _, reading in recording], path="bench.servo", now=lambda reading: clock[id(reading)])
print("hotter spec, last tick:", LEVEL[what_if[-1][1][0].verdict], what_if[-1][1][0].code or "(no code)")

colors = {"ok": "#2e7d32", "warn": "#f9a825", "error": "#c62828", "unknown": "#757575"}
figure, axes = plt.subplots(figsize=(8, 5))
rows_y = {"live (component)": 2, "replay, same spec": 1, "replay, hotter spec": 0}
for label, ticks in (("live (component)", [(t, r.level) for t, r in live]),
                     ("replay, same spec", [(t, LEVEL[rs[0].verdict]) for t, rs in offline]),
                     ("replay, hotter spec", [(t, LEVEL[rs[0].verdict]) for t, rs in what_if])):
    axes.scatter([t for t, _ in ticks], [rows_y[label]] * len(ticks), s=260, marker="s", c=[colors[level] for _, level in ticks])
axes.set_yticks(list(rows_y.values()), list(rows_y))
axes.set(xlabel="dx tick (s)", ylim=(-0.7, 2.7), title="replay(spec, recording) == what the component published")
for level, color in colors.items():
    axes.scatter([], [], s=120, marker="s", c=color, label=level)
axes.legend(loc="lower right", ncol=4, fontsize=10)
figure.tight_layout()
plt.show()
