"""A simulated moteus servo heats up; ``PartDiagnostics`` reads its state stream and says, check by check, what is wrong.

The servo is driver_moteus' firmware twin (``MoteusServoPart``: the board's own position loop on a rigid joint, no device opened),
held at 0 rad at 50 Hz, as a like_keras part component. Its board temperature climbs 4 Cel/s from 40 Cel. ``PartDiagnostics`` takes
its ``read`` port, keeps the last 2 s and every 1 s runs the catalog's servo + BLDC-driver entries on them: the board temperature box
warns past 60 Cel and fails past 70 Cel; the checks that need a commanded target (tracking, stop error) are not run, because a
``ServoState`` does not carry the target.

    env -u VIRTUAL_ENV uv run --directory /home/bam/robot_diagnostics --extra stock --extra like-keras --extra part-sim python examples/part_diagnostics.py

driver_moteus is read from its checkout (DRIVER_MOTEUS_SRC, default /home/bam/driver_moteus/src), as the tests do.
"""

from __future__ import annotations

import os
import pathlib
import sys

os.environ.setdefault("BAM_LANE_NO_DEVICES", "1")  # WHY: a simulated part only; refuse any real device
sys.path.insert(0, str(pathlib.Path(os.environ.get("DRIVER_MOTEUS_SRC", "/home/bam/driver_moteus/src"))))

import numpy as np  # noqa: E402
import like_keras as lk  # noqa: E402
from like_keras.data_recorder import DataRecorder  # noqa: E402
from like_keras.part import part_component  # noqa: E402
from robot_models.joint_model import RigidJointModel  # noqa: E402
from robot_msgs.control import ServoCommand  # noqa: E402

from driver_moteus.part import MoteusServoPart  # noqa: E402

from robot_diagnostics.component import PartDiagnostics  # noqa: E402

START_C, RISE_C_PER_S = 40.0, 4.0


class HeatingServo(MoteusServoPart):
    """The twin, with its board temperature rising over (virtual) time: the one thing this example makes up."""

    def _read(self):
        if not hasattr(self, "_t0"):
            self._t0 = self.clock.monotonic()
        self.twin.set_environment(temperature_c=START_C + RISE_C_PER_S * (self.clock.monotonic() - self._t0))
        return super()._read()


class Hold(lk.Component):
    command = lk.Out(ServoCommand)

    def forward(self):
        return ServoCommand(name=("j1",), position=np.zeros(1), velocity=np.zeros(1))


class Rows:
    """A data-recorder backend that keeps every message in memory."""

    def __init__(self):
        self.rows = []

    def open(self, *arguments, **keywords):
        pass

    def write(self, topic, value, time_s, *arguments, **keywords):
        self.rows.append((topic, value, time_s))

    def frame(self, *arguments, **keywords):
        pass

    def close(self):
        pass


def run(seconds: float = 9.5):
    """(the diagnostics component, every message the recorder saw) after ``seconds`` of virtual time."""

    servo = HeatingServo("j1", model=RigidJointModel(inertia_kg_m2=0.01, damping_nm_s_rad=0.05), period_s=0.02)
    rows = Rows()
    with lk.System("bench") as bench:
        hold = Hold()
        joint = part_component(servo)
        joint(command=hold.command)
        dx = PartDiagnostics(part_type=("servo", "bldc_driver"), subject="bench.j1", window_s=2.0, step_s=1.0)
        dx(read=joint.read)
    deployment = lk.Deployment(bench, realtime=False, recorder=DataRecorder(rows))
    deployment.place(hold, joint, hz=50.0)
    deployment.place(dx)
    try:
        deployment.start(until=seconds)
    finally:
        deployment.stop()
        servo.close()
    return dx, rows.rows


def main() -> None:
    dx, rows = run()
    print("verdict changes (the coded events on dx's log port):")
    for topic, record, _ in rows:
        if topic.endswith(".log") and getattr(record, "code", "") == "diagnostics.verdict":
            print("  " + record.message)
    print()
    latest = dx.latest
    print(f"last evaluation, {latest.rows} readings carrying {', '.join(latest.columns)}:")
    for result in (*latest.results, latest.rollup):
        value = "" if result.value is None else f"{float(result.value):.4g} {result.unit}"
        print(f"  {result.diagnostic:22s} {result.verdict:8s} {value:14s} {result.code}")
    print(f"skipped (need inputs a reading stream does not carry): {', '.join(entry for entry, _ in latest.skipped)}")
    health = [record for topic, record, _ in rows if topic == "bench.dx.health"]
    print(f"dx health: {health[-1].level} {health[-1].code}")


if __name__ == "__main__":
    main()
