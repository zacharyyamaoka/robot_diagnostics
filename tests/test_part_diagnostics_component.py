"""``robot_diagnostics.component.PartDiagnostics``: a part's readings in, its catalog diagnostics out, inside a like_keras System.

    env -u VIRTUAL_ENV uv run --directory /home/bam/robot_diagnostics --extra test --extra stock --extra like-keras --extra part-sim python -m pytest -q tests/test_part_diagnostics_component.py

What is pinned: per-check DiagnosticRecords (the rollup first), health from the rollup and each changed verdict once as the coded event
``diagnostics.verdict`` on the log port; eager, with a tiny fake part in a System (no driver needed), and over driver_moteus' firmware
twin heating up (examples/part_diagnostics.py; no device is ever opened). Skipped without the like-keras extra.
"""

from __future__ import annotations

import importlib.util
import os
import pathlib

import pytest

from robot_diagnostics import FAIL, NOT_RUN, PASS, WARN
from robot_diagnostics.part import MISSING_CHANNELS

os.environ.setdefault("BAM_LANE_NO_DEVICES", "1")
ROOT = pathlib.Path(__file__).resolve().parents[1]
DRIVER_MOTEUS_SRC = pathlib.Path(os.environ.get("DRIVER_MOTEUS_SRC", "/home/bam/driver_moteus/src"))


def by_id(diagnosis):
    return {result.diagnostic: result for result in diagnosis.results}


lk = pytest.importorskip("like_keras")
robot_msgs_control = pytest.importorskip("robot_msgs.control")


def servo_state(t: float, temp: float):
    from robot_msgs.std import Header as MsgHeader

    return robot_msgs_control.ServoState(name=("j1",), position=[0.0], velocity=[0.0], effort=[0.0], temperature=[temp],
                                         voltage=[36.0], fault=[0], header=MsgHeader(stamp=t))


def test_the_component_eager_evaluates_every_step_s_and_sends_one_record_per_step():
    from robot_diagnostics.component import PartDiagnostics

    dx = PartDiagnostics(part_type="bldc_driver", subject="j1", window_s=1.0, step_s=0.5, entries=("driver.board_temp", "driver.faults"))
    sent = [dx.update(read=servo_state(i / 50, 40.0 + 2.0 * i)).diagnostics for i in range(40)]
    records = [record for record in sent if record is not None]
    # evaluations at t = 0.5 s (step 25): the rollup first, then each check in catalog order, one per step
    assert [record.path for record in records[:3]] == ["j1", "j1.driver.faults", "j1.driver.board_temp"]
    temp = records[2]
    assert temp.level == "error" and temp.code == "MaxAboveErrorLimit" and "Cel" in temp.message
    assert records[0].level == "error" and records[0].expected_period_s == 0.5
    assert dx._lk.own == ("error", "Diagnostics.MembersFailing")
    assert dx.latest.rows <= 51, "the buffer holds window_s of readings, not the whole stream"


class FakeServo(lk.Component):
    """A part's read port and nothing else: temperature rises 10 Cel/s from 40."""

    read = lk.Out(robot_msgs_control.ServoState)

    def forward(self):
        return servo_state(self.now(), 40.0 + 10.0 * self.now())


class Memory:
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


def test_the_component_in_a_system_fed_by_a_fake_part():
    from like_keras.data_recorder import DataRecorder

    from robot_diagnostics.component import PartDiagnostics

    memory = Memory()
    with lk.System("cell") as cell:
        servo = FakeServo()
        dx = PartDiagnostics(part_type="bldc_driver", subject="cell.j1", window_s=1.0, step_s=0.5,
                             entries=("driver.board_temp", "driver.faults", "driver.loop_rate"))
        dx(read=servo.read)
    deployment = lk.Deployment(cell, realtime=False, recorder=DataRecorder(memory))
    deployment.place(servo, hz=50.0)
    deployment.place(dx)
    try:
        deployment.start(until=5.0)
    finally:
        deployment.stop()
    records = [value for topic, value, _ in memory.rows if topic == "cell.dx.diagnostics"]
    temps = [record for record in records if record.path == "cell.j1.driver.board_temp"]
    assert [record.level for record in temps][0] == "ok" and temps[-1].level == "error"
    assert {record.path for record in records} == {"cell.j1", "cell.j1.driver.board_temp", "cell.j1.driver.faults", "cell.j1.driver.loop_rate"}
    rate = [record for record in records if record.path == "cell.j1.driver.loop_rate"][-1]
    assert rate.level == "ok", rate.message
    events = [value for topic, value, _ in memory.rows if topic == "cell.dx.log" and value.code == "diagnostics.verdict"]
    board = [(event.args["was"], event.args["verdict"]) for event in events if event.args["entry"] == "driver.board_temp"]
    assert board == [("none", PASS), (PASS, WARN), (WARN, FAIL)], "each change once, in order"
    health = [value for topic, value, _ in memory.rows if topic == "cell.dx.health"]
    assert health[-1].level == "error" and health[-1].code == "Diagnostics.MembersFailing"


@pytest.mark.skipif(not (DRIVER_MOTEUS_SRC / "driver_moteus").is_dir() or importlib.util.find_spec("moteus") is None
                    or importlib.util.find_spec("robot_models") is None,
                    reason="needs the driver_moteus checkout and the part-sim extra (moteus, robot_models)")
def test_the_component_over_the_moteus_firmware_twin_heating_up():
    """examples/part_diagnostics.py, run: the twin held at 0 rad at 50 Hz, its board temperature climbing 4 Cel/s from 40."""

    spec = importlib.util.spec_from_file_location("part_diagnostics_example", ROOT / "examples" / "part_diagnostics.py")
    example = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(example)
    dx, rows = example.run(9.5)
    latest = by_id(dx.latest)
    assert latest["driver.board_temp"].verdict == FAIL and latest["driver.board_temp"].value > 70.0
    assert latest["driver.faults"].verdict == PASS and latest["driver.loop_rate"].verdict == PASS
    assert latest["driver.loop_rate"].value == pytest.approx(50.0, rel=1e-6)
    # a ServoState carries no commanded target: the checks that need one say so
    assert latest["servo.stop_error"].verdict == NOT_RUN and latest["servo.stop_error"].code == MISSING_CHANNELS
    events = [value for topic, value, _ in rows if topic == "bench.dx.log" and value.code == "diagnostics.verdict"]
    board = [(event.args["was"], event.args["verdict"]) for event in events if event.args["entry"] == "driver.board_temp"]
    assert board == [("none", PASS), (PASS, WARN), (WARN, FAIL)]
    health = [value for topic, value, _ in rows if topic == "bench.dx.health"]
    assert health[-1].level == "error"
