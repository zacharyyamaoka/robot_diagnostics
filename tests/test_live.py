"""Live diagnostics (PEP 0002): a spec per robot_msgs reading type, ``observe`` on every read, ``diagnose`` when publishing.

One test per promise of docs/explanation/contract.md's "Live" section, plus the behaviours each task kind owes.
"""

from __future__ import annotations

import copy
import dataclasses
import json
import math
import time

import numpy as np
import pytest

pytest.importorskip("robot_msgs")

from robot_msgs.control import CanBusStatus, ServoConfig, ServoState  # noqa: E402
from robot_msgs.sensor import Image, RgbdFrame  # noqa: E402
from robot_msgs.std import DiagnosticRecord, Header, Metrics  # noqa: E402

from robot_diagnostics import Limits  # noqa: E402
from robot_diagnostics.live import (BoxChart, CameraDiagnostics, CanBusDiagnostics, ComputerDiagnostics, Counter,  # noqa: E402
                                    Diagnostics, Flags, Heartbeat, Judged, Percent, Rate, RgbdCameraDiagnostics,
                                    ServoDiagnostics, Staleness, Value, diagnose, health_of, initial_state, is_task, metrics,
                                    observe, replay, results)


def servo(t: float, *, temperature: float = 40.0, fault: int = 0, effort: float = 0.0, velocity: float = 0.0,
          voltage: float | None = 24.0, names=("j1",)) -> ServoState:
    n = len(names)
    return ServoState(name=names, position=np.zeros(n), velocity=np.full(n, velocity), effort=np.full(n, effort),
                      temperature=np.full(n, temperature), voltage=None if voltage is None else np.full(n, voltage),
                      fault=np.full(n, fault), header=Header(stamp=t))


def run(spec, readings, *, period: float = 0.02, start: float = 0.0, state=None):
    state = initial_state(spec) if state is None else state
    t = start
    for i, reading in enumerate(readings):
        t = start + i * period
        state = observe(spec, state, reading(t) if callable(reading) else reading, t)
    return state, t


def by_task(records):
    return {record.path.rsplit(".", 1)[-1]: record for record in records[1:]}


# ---------------------------------------------------------------------------------------------------- the three functions


def test_observe_never_mutates_the_state_it_is_given():
    spec = ServoDiagnostics()
    state, t = run(spec, [servo] * 20)
    frozen = copy.deepcopy(state)
    observe(spec, state, servo(t + 0.02, temperature=99.0, fault=3), t + 0.02)
    assert state == frozen


def test_dx_state_is_plain_data_that_survives_json():
    spec = ServoDiagnostics()
    state, t = run(spec, [lambda t: servo(t, fault=33 if t > 0.5 else 0)] * 60)
    again = json.loads(json.dumps(state))
    assert again == state
    assert [r.level for r in diagnose(spec, again, t)] == [r.level for r in diagnose(spec, state, t)]


def test_diagnose_returns_the_rollup_first_then_one_record_per_task_in_field_order():
    spec = ServoDiagnostics()
    state, t = run(spec, [servo] * 100)
    records = diagnose(spec, state, t, path="cell.j1", expected_period_s=1.0)
    assert all(isinstance(r, DiagnosticRecord) for r in records)
    assert records[0].path == "cell.j1"
    assert [r.path for r in records[1:]] == [f"cell.j1.{name}" for name, _ in spec.tasks()]
    assert [r.level for r in records] == ["ok"] * len(records), [(r.path, r.code, r.message) for r in records]


def test_before_any_reading_nothing_reads_as_ok():
    spec = ServoDiagnostics()
    records = diagnose(spec, initial_state(spec), 0.0, path="j1")
    assert {r.level for r in records[1:]} == {"unknown"}
    assert records[0].level == "warn" and records[0].level != "ok"
    assert health_of(records[0])[0] == "warn"


def test_a_task_the_reading_does_not_carry_stays_unknown_never_ok():
    spec = ServoDiagnostics()
    state, t = run(spec, [lambda t: servo(t, voltage=None)] * 50)
    rows = by_task(diagnose(spec, state, t, path="j1"))
    assert rows["voltage"].level == "unknown" and rows["voltage"].code == "Voltage.NotApplicable"  # never reported (2026-12-10)
    assert rows["temperature"].level == "ok"


def test_a_reading_without_thresholds_never_holds_the_rollup_off_ok_but_a_check_does():
    spec = ServoDiagnostics()  # voltage: a reading (limits_from "none"); temperature: a check
    state, t = run(spec, [lambda t: servo(t, voltage=None)] * 50)
    assert diagnose(spec, state, t, path="j1")[0].level == "ok"
    # a check that could not run warns the rollup: here temperature, reported and then gone for longer than its window (a field
    # never reported at all is not applicable instead: test_a_field_the_part_never_reports_is_not_applicable, 2026-12-10)
    no_temperature = ServoState(name=("j1",), position=np.zeros(1), fault=np.zeros(1, dtype=int), header=Header(stamp=0.0))
    state, t = run(spec, [servo] + [lambda t: dataclasses.replace(no_temperature, header=Header(stamp=t))] * 600)
    rollup = diagnose(spec, state, t, path="j1")[0]
    assert (rollup.level, rollup.code) == ("warn", "Temperature.NoSamples")


def test_turning_a_task_off_is_setting_its_field_to_none():
    spec = dataclasses.replace(ServoDiagnostics(), voltage=None)
    state, t = run(spec, [lambda t: servo(t, voltage=None)] * 50)
    records = diagnose(spec, state, t, path="j1")
    assert "voltage" not in by_task(records) and records[0].level == "ok"


def test_a_none_reading_is_no_sample_and_the_heartbeat_ages():
    spec = ServoDiagnostics()
    state, t = run(spec, [servo] * 10)
    for k in range(1, 300):
        state = observe(spec, state, None, t + k * 0.02)
    rows = by_task(diagnose(spec, state, t + 6.0, path="j1"))
    assert rows["heartbeat"].level == "warn" and rows["heartbeat"].code.startswith("Heartbeat.Proposed")


# ---------------------------------------------------------------------------------------------------- task kinds


def test_boxchart_matches_numpy_over_its_window():
    task = BoxChart(source="x", window_s=1.0, buckets=10, max=Limits.at_most(5.0))
    state = task.start()
    rng = np.random.default_rng(0)
    values = rng.normal(3.0, 1.0, 400)
    for i, v in enumerate(values):
        state = task.step(state, v, i * 0.005)  # 2 s of data; the window keeps the last ~1 s
    now = 399 * 0.005
    stats = task.stats(state, now)
    first_bucket = math.floor(now / 0.1) - 9
    kept = np.array([v for i, v in enumerate(values) if math.floor(i * 0.005 / 0.1) >= first_bucket])
    assert stats["n"] == kept.size
    assert stats["mean"] == pytest.approx(kept.mean()) and stats["std"] == pytest.approx(kept.std())
    assert (stats["min"], stats["max"]) == (kept.min(), kept.max())


def test_value_judges_the_latest_reading():
    task = Value(source="x", limits=Limits.at_most(10.0, warn=5.0))
    state = task.step(task.step(task.start(), 12.0, 0.0), 6.0, 1.0)
    judged = task.judge(state, 1.5)
    assert (judged.verdict, judged.value, judged.code) == ("warn", 6.0, "AboveWarnLimit")


def test_counter_counts_hits_and_a_cumulative_counters_rise():
    hits = Counter(source="x", above=1.0, limits=Limits.at_most(10.0, warn=2.0))
    state = hits.start()
    for i, v in enumerate([0.5, 2.0, 3.0, 0.0, 4.0]):
        state = hits.step(state, v, i * 0.1)
    assert hits.judge(state, 0.5).value == 3 and hits.judge(state, 0.5).verdict == "warn"
    rise = Counter(source="x", delta=True, limits=Limits.at_most(10.0, warn=3.0))
    state = rise.start()
    for i, v in enumerate([100, 100, 102, 105, 2, 3]):  # 2 then 3: the counter restarted, +1 after it
        state = rise.step(state, v, i * 0.1)
    assert rise.judge(state, 0.6).value == 6


def test_percent_is_the_share_of_readings_that_hit():
    task = Percent(source="x", absolute=True, above=1.0, limits=Limits(warn_high=10.0))
    state = task.start()
    for i, v in enumerate([0.0, -2.0, 0.5, 0.0]):
        state = task.step(state, v, i * 0.1)
    judged = task.judge(state, 0.4)
    assert judged.value == pytest.approx(25.0) and judged.verdict == "warn"


def test_rate_reads_the_stamps_and_counts_repeats_and_gaps():
    task = Rate(limits=Limits.at_least(25.0, warn=45.0), max_gap=Limits(warn_high=0.06))
    state = task.start()
    stamps = [i * 0.01 for i in range(100)] + [0.99, 1.09]  # 100 Hz, one repeat, then a 0.1 s gap
    for s in stamps:
        state = task.step(state, s, s)
    judged = task.judge(state, 1.09)
    assert judged.value == pytest.approx(100 / 1.09)
    assert judged.verdict == "warn" and judged.code == "GapAboveWarnLimit"
    assert dict((m.key, m.value) for m in judged.measurements)["repeats"] == 1
    assert task.judge(task.step(task.start(), 1.0, 1.0), 1.0).verdict == "not_run"


def test_staleness_measures_how_long_the_stamp_has_not_moved():
    task = Staleness(limits=Limits.at_most(5.0, warn=0.1))
    state = task.start()
    for now in (0.0, 0.05, 0.1, 0.3):
        state = task.step(state, 1.0, now)  # the same stamp every read
    assert task.judge(state, 0.3).value == pytest.approx(0.3) and task.judge(state, 0.3).verdict == "warn"


def test_flags_error_now_warn_once_cleared_ok_after_the_window():
    task = Flags(source="fault", code="ServoFault", error=((32, 50),), warn=((96, 105),), unlisted="warn", window_s=1.0)
    state = task.start()
    state = task.step(state, 33, 0.0)
    assert (task.judge(state, 0.0).verdict, task.judge(state, 0.0).code) == ("fail", "33")
    state = task.step(state, 0, 0.1)
    assert (task.judge(state, 0.2).verdict, task.judge(state, 0.2).code) == ("warn", "33")
    assert task.judge(state, 2.0).verdict == "pass"
    assert task.classify(100) == (1, 100) and task.classify(7) == (1, 7)


def test_flags_reads_a_bitmask_bit_by_bit():
    task = Flags(source="x", bits=True, ok=(), warn=(0, 1), error=(4,))
    assert task.classify(0b00011) == (1, 0)
    assert task.classify(0b10010) == (4, 4)


def test_flags_never_misses_a_fault_between_two_publishes():
    spec = ServoDiagnostics()
    readings = [lambda t: servo(t, fault=33 if 0.40 <= t < 0.46 else 0)] * 50  # 3 faulted reads, cleared before the tick
    state, t = run(spec, readings)
    rows = by_task(diagnose(spec, state, t, path="j1"))
    assert rows["fault"].level == "warn" and rows["fault"].code == "ServoFault.33"


# ---------------------------------------------------------------------------------------------------- rollup and gating


def test_the_rollup_takes_the_worst_task_and_names_it_in_its_code():
    spec = ServoDiagnostics()
    state, t = run(spec, [lambda t: servo(t, fault=33, temperature=65.0)] * 50)
    records = diagnose(spec, state, t, path="j1")
    assert (records[0].level, records[0].code) == ("error", "ServoFault.33")
    assert "temperature warn" in records[0].message
    assert health_of(records[0]) == ("error", "ServoFault.33")


def test_a_proposed_or_agent_limit_warns_and_never_fails():
    spec = ComputerDiagnostics()
    readings = [Metrics.from_mapping({"cpu_percent": 10.0, "memory_percent": 20.0, "disk_free_percent": 0.5, "cpu_temp_c": 99.0},
                                     header=Header(stamp=float(i)), path="host") for i in range(5)]
    state, t = run(spec, readings, period=1.0)
    rows = by_task(diagnose(spec, state, t, path="host"))
    assert rows["disk_free"].level == "warn" and rows["disk_free"].code == "DiskFree.ProposedMinBelowErrorLimit"
    assert rows["cpu_temp"].code == "CpuTemp.ProposedMaxAboveErrorLimit" and "never fails" in rows["cpu_temp"].message
    his = by_task(diagnose(ServoDiagnostics(), run(ServoDiagnostics(), [lambda t: servo(t, temperature=75.0)] * 20)[0], 0.4))
    assert his["temperature"].level == "error", "his own limit gates"


# ---------------------------------------------------------------------------------------------------- specs


def test_every_standard_spec_builds_and_every_field_is_a_task_or_a_setting():
    for kind in (ServoDiagnostics, CameraDiagnostics, RgbdCameraDiagnostics, CanBusDiagnostics, ComputerDiagnostics):
        spec = kind()
        names = [name for name, _ in spec.tasks()]
        assert names and names[0] == "heartbeat", kind
        for spec_field in dataclasses.fields(spec):
            value = getattr(spec, spec_field.name)
            # PEP 0004: `gates` is a setting too (the spec's gates block)
            assert value is None or is_task(value) or spec_field.name in ("member", "rollup", "gates"), (kind, spec_field.name)


def test_change_a_threshold_with_replace():
    spec = ServoDiagnostics()
    hotter = dataclasses.replace(spec, temperature=dataclasses.replace(spec.temperature, max=Limits.at_most(90.0, warn=80.0)))
    state, t = run(hotter, [lambda t: servo(t, temperature=65.0)] * 20)
    assert by_task(diagnose(hotter, state, t))["temperature"].level == "warn"  # mean 65 still over mean warn 55
    hotter = dataclasses.replace(hotter, temperature=dataclasses.replace(hotter.temperature, mean=Limits()))
    assert by_task(diagnose(hotter, state, t))["temperature"].level == "ok"


def test_extend_a_spec_for_a_part_by_subclassing():
    @dataclasses.dataclass(frozen=True)
    class MoteusServoDiagnostics(ServoDiagnostics):
        fault: Flags | None = Flags(source="fault", code="MoteusFault", error=((32, 50),), warn=((96, 105),), unlisted="warn",
                                    limits_from="his code")
        effort_peak: BoxChart | None = BoxChart(source="effort", unit="N.m", headline="max")

    spec = MoteusServoDiagnostics()
    assert [name for name, _ in spec.tasks()][-1] == "effort_peak"
    state, t = run(spec, [lambda t: servo(t, fault=100, effort=1.2)] * 20)
    rows = by_task(diagnose(spec, state, t, path="j1"))
    assert (rows["fault"].level, rows["fault"].code) == ("warn", "MoteusFault.100")
    assert "max 1.2 N.m" in rows["effort_peak"].message


def test_with_settings_adds_saturation_and_overspeed_from_the_caps():
    spec = ServoDiagnostics().with_settings(ServoConfig(max_effort=2.0, max_velocity=3.0))
    state, t = run(spec, [lambda t: servo(t, effort=1.99 if t < 0.1 else 0.0, velocity=4.0 if t > 0.3 else 0.0)] * 20)
    rows = by_task(diagnose(spec, state, t, path="j1"))
    assert rows["saturation"].level == "warn" and rows["overspeed"].level == "warn"
    assert ServoDiagnostics().with_settings(ServoConfig()) == ServoDiagnostics()


def test_a_task_added_after_the_state_was_made_starts_on_its_first_read():
    spec = ServoDiagnostics()
    state, t = run(spec, [servo] * 5)
    wider = spec.with_settings(ServoConfig(max_effort=2.0))
    state = observe(wider, state, servo(t + 0.02, effort=1.99), t + 0.02)
    assert by_task(diagnose(wider, state, t + 0.02))["saturation"].level == "warn"


def test_member_picks_one_servo_of_a_multi_servo_state():
    spec = dataclasses.replace(ServoDiagnostics(), member=1)
    reading = ServoState(name=("a", "b"), position=np.zeros(2), temperature=np.array([30.0, 75.0]), fault=np.array([0, 0]),
                         header=Header(stamp=0.0))
    state = observe(spec, initial_state(spec), reading, 0.0)
    assert by_task(diagnose(spec, state, 0.0))["temperature"].level == "error"


def test_camera_frame_rate_staleness_and_blank_frames():
    spec = CameraDiagnostics()
    rng = np.random.default_rng(1)
    picture = rng.integers(0, 255, (48, 64, 3), dtype=np.uint8)
    frames = [lambda t: Image(data=picture if t < 0.5 else np.zeros_like(picture), encoding="rgb8", header=Header(stamp=t))] * 30
    state, t = run(spec, frames, period=1 / 30)
    rows = by_task(diagnose(spec, state, t, path="cam"))
    assert rows["frame_rate"].level == "ok" and "30 Hz" in rows["frame_rate"].message
    assert rows["blank"].level == "warn"


def _idle(t):
    """What a read-only plug-in camera reads (driver_obsbot / driver_realsense): no pixels, ``meta["stream"] = "idle"``."""
    return Image(data=np.zeros((0, 0, 3), dtype=np.uint8), encoding="bgr8", header=Header(stamp=t, meta={"stream": "idle"}))


def test_an_idle_camera_is_ok_and_its_frame_rate_says_idle():
    spec = CameraDiagnostics()
    state, t = run(spec, [_idle] * 20, period=0.5)  # 2 Hz: far below 30 fps, but no frames are expected
    records = diagnose(spec, state, t, path="cam")
    rows = by_task(records)
    assert records[0].level == "ok", records[0].message
    assert "frame_rate (idle)" in records[0].message
    assert rows["frame_rate"].code.endswith("Idle") and "idle" in rows["frame_rate"].message
    assert rows["heartbeat"].level == "ok"


def test_a_streaming_camera_below_its_rate_still_warns():
    spec = CameraDiagnostics()
    picture = np.random.default_rng(2).integers(0, 255, (16, 16, 3), dtype=np.uint8)
    state, t = run(spec, [lambda t: Image(data=picture, encoding="rgb8", header=Header(stamp=t))] * 20, period=1 / 20)
    records = diagnose(spec, state, t, path="cam")
    assert by_task(records)["frame_rate"].level == "warn" and records[0].level == "warn"


def test_frame_rate_follows_the_stream_going_idle_and_back():
    spec = CameraDiagnostics()
    picture = np.random.default_rng(3).integers(0, 255, (16, 16, 3), dtype=np.uint8)
    frame = lambda t: Image(data=picture, encoding="rgb8", header=Header(stamp=t))  # noqa: E731
    state, t = run(spec, [frame] * 30, period=1 / 30)
    state, t = run(spec, [_idle] * 5, period=1 / 30, state=state, start=t + 1 / 30)
    assert by_task(diagnose(spec, state, t, path="cam"))["frame_rate"].code.endswith("Idle")
    state, t = run(spec, [frame] * 30, period=1 / 30, state=state, start=t + 1 / 30)
    rows = by_task(diagnose(spec, state, t, path="cam"))
    assert rows["frame_rate"].level == "ok" and "30 Hz" in rows["frame_rate"].message


def test_an_idle_rgbd_camera_is_ok():
    spec = RgbdCameraDiagnostics()
    frames = [lambda t: RgbdFrame(color=_idle(t), depth=Image(data=np.zeros((0, 0), dtype=np.float32), encoding="32FC1",
                                                              header=Header(stamp=t, meta={"stream": "idle"})))] * 10
    state, t = run(spec, frames, period=0.5)
    records = diagnose(spec, state, t, path="cam")
    assert records[0].level == "ok", records[0].message
    assert by_task(records)["frame_rate"].code.endswith("Idle")


def test_rgbd_reads_the_color_image_and_the_depth_fill():
    spec = RgbdCameraDiagnostics()
    color = np.full((32, 32, 3), 9, dtype=np.uint8)
    color[0, 0] = 200
    depth = np.zeros((32, 32), dtype=np.float32)
    depth[:8] = 1.0  # a quarter valid
    frames = [lambda t: RgbdFrame(color=Image(data=color, encoding="rgb8", header=Header(stamp=t)),
                                  depth=Image(data=depth, encoding="32FC1", header=Header(stamp=t)))] * 30
    state, t = run(spec, frames, period=1 / 30)
    rows = by_task(diagnose(spec, state, t, path="cam"))
    assert rows["frame_rate"].level == "ok" and rows["blank"].level == "ok"
    assert rows["depth_valid"].level == "warn" and "mean 25" in rows["depth_valid"].message


def test_can_bus_state_flags():
    spec = CanBusDiagnostics()
    readings = [lambda t: CanBusStatus(state="bus_off" if t > 0.1 else "active", tx_error_count=int(t * 100),
                                       header=Header(stamp=t))] * 10
    state, t = run(spec, readings, period=0.05)
    rows = by_task(diagnose(spec, state, t, path="can0"))
    assert (rows["state"].level, rows["state"].code) == ("error", "CanBus.bus_off")
    assert rows["tx_errors"].level == "ok" and "rose by 45" in rows["tx_errors"].message


# ---------------------------------------------------------------------------------------------------- custom kind, replay, cost


@dataclasses.dataclass(frozen=True)
class Spread:
    """A user-defined kind: the latest spread (max - min) across all servos of the reading, against a limit."""

    source: str = "position"
    limit: float = 0.1

    def start(self):
        return None

    def step(self, state, value, now):
        return state if value is None else float(value)

    def judge(self, state, now):
        if state is None:
            return Judged("not_run", None, "rad", "spread", Limits(), "NoSamples", "no reading yet")
        verdict = "warn" if state > self.limit else "pass"
        return Judged(verdict, state, "rad", "spread", Limits(warn_high=self.limit), "" if verdict == "pass" else "TooWide",
                      f"spread {state:.3f} rad")


def test_a_user_defined_task_kind_plugs_in_through_the_protocol():
    @dataclasses.dataclass(frozen=True)
    class ArmDiagnostics(Diagnostics):
        spread: Spread | None = Spread(source=lambda s: float(np.ptp(s.position)))

    spec = ArmDiagnostics()
    reading = ServoState(name=("a", "b"), position=np.array([0.0, 0.3]), header=Header(stamp=0.0))
    rows = by_task(diagnose(spec, observe(spec, initial_state(spec), reading, 0.0), 0.0, path="arm"))
    assert (rows["spread"].level, rows["spread"].code) == ("warn", "Spread.TooWide")


def test_replay_gives_the_verdicts_the_live_component_gave():
    spec = ServoDiagnostics()
    readings = [servo(i * 0.02, temperature=40.0 + i * 0.1, fault=33 if 150 <= i < 152 else 0) for i in range(400)]
    live, state, last = [], initial_state(spec), None
    for reading in readings:  # what a component does: observe every read, diagnose on a 1 Hz tick
        now = reading.header.stamp
        state = observe(spec, state, reading, now)
        if last is None or now - last >= 1.0 - 1e-9:
            live.append([(r.path, r.level, r.code) for r in diagnose(spec, state, now, path="j1")])
            last = now
    offline = [[(r.subject, {"pass": "ok", "warn": "warn", "fail": "error", "not_run": "unknown"}[r.verdict], r.code)
                for r in rs] for _, rs in replay(spec, readings, path="j1")]
    assert offline == live and len(live) == 8


def test_metrics_carry_the_numbers_the_flat_record_leaves_out():
    spec = ServoDiagnostics()
    state, t = run(spec, [servo] * 50)
    numbers = metrics(results(spec, state, t, "j1"))
    assert numbers["rate.rate"] == pytest.approx(50.0) and numbers["temperature.max"] == 40.0


def test_observe_costs_tens_of_microseconds_for_a_servo():
    spec = ServoDiagnostics().with_settings(ServoConfig(max_effort=2.0, max_velocity=3.0))
    state, t = run(spec, [servo] * 50)
    reading = servo(0.0)
    count = 5000
    start = time.perf_counter()
    for i in range(count):
        state = observe(spec, state, reading, t + i * 0.001)
    per_read = (time.perf_counter() - start) / count
    # WHY 100 us: the PEP's promise is tens of microseconds (measured ~6 us here); a busy CI runner gets 10x headroom
    assert per_read < 100e-6, f"{per_read * 1e6:.1f} us per read"


# ---------------------------------------------------------------------------------------------------- what the rollup judges
# WHY (2026-12-10, robot_components' swap onto 0.2.0): a healthy part must read ok after its first read, a reference driver
# that never reports a field must not warn forever, and angles shown to a person are degrees (Zach's rule).


def test_warming_up_is_not_a_problem_but_stays_unknown_on_its_own_record():
    spec = ServoDiagnostics()
    state = observe(spec, initial_state(spec), servo(0.0), 0.0)  # one stamp: no read rate yet
    records = diagnose(spec, state, 0.0, path="j1")
    rows = by_task(records)
    assert (rows["rate"].level, rows["rate"].code) == ("unknown", "Rate.NoIntervals"), "missing evidence is never ok"
    assert records[0].level == "ok", (records[0].code, records[0].message)
    assert "rate" in records[0].message, "the rollup says what it has not judged yet"


def test_a_part_that_never_answers_still_warns_through_its_heartbeat():
    spec = ServoDiagnostics()
    records = diagnose(spec, observe(spec, initial_state(spec), None, 0.0), 0.0, path="j1")
    assert (records[0].level, records[0].code) == ("warn", "Heartbeat.NoReading")


def test_a_repeated_stamp_is_not_warming_up():
    spec = ServoDiagnostics()
    state, t = run(spec, [servo(1.0)] * 3)  # the same stamp three times: the stream is stuck, not starting
    assert diagnose(spec, state, t, path="j1")[0].code == "Rate.NoIntervals"


def test_a_field_the_part_never_reports_is_not_applicable():
    spec = ServoDiagnostics()
    bare = ServoState(name=("j1",), position=np.zeros(1), header=Header(stamp=0.0))  # GenericServo: no temperature, no fault
    state, t = run(spec, [lambda t: dataclasses.replace(bare, header=Header(stamp=t))] * 50)
    records = diagnose(spec, state, t, path="j1")
    rows = by_task(records)
    assert (rows["temperature"].level, rows["temperature"].code) == ("unknown", "Temperature.NotApplicable")
    assert (rows["fault"].level, rows["fault"].code) == ("unknown", "ServoFault.NotApplicable")
    assert records[0].level == "ok", (records[0].code, records[0].message)


def test_a_field_that_was_reported_and_went_missing_is_a_problem():
    spec = ServoDiagnostics()
    state, t = run(spec, [servo] * 10)
    bare = ServoState(name=("j1",), position=np.zeros(1), fault=np.zeros(1, dtype=int), header=Header(stamp=0.0))
    for k in range(1, 600):  # 12 s without temperature: the readings that had it leave the 10 s window
        state = observe(spec, state, dataclasses.replace(bare, header=Header(stamp=t + k * 0.02)), t + k * 0.02)
    rollup = diagnose(spec, state, t + 599 * 0.02, path="j1")[0]
    assert (rollup.level, rollup.code) == ("warn", "Temperature.NoSamples")


def test_the_seen_fields_survive_json():
    spec = ServoDiagnostics()
    bare = ServoState(name=("j1",), position=np.zeros(1), header=Header(stamp=0.0))
    state, t = run(spec, [lambda t: dataclasses.replace(bare, header=Header(stamp=t))] * 5)
    again = json.loads(json.dumps(state))
    assert [(r.level, r.code) for r in diagnose(spec, again, t)] == [(r.level, r.code) for r in diagnose(spec, state, t)]


def _no_radians(text: str) -> bool:
    import re

    return re.search(r"\b(m?rad)\b", text) is None


def test_overspeed_shows_degrees_per_second():
    spec = ServoDiagnostics().with_settings(ServoConfig(max_effort=2.0, max_velocity=3.0))
    state, t = run(spec, [lambda t: servo(t, velocity=4.0)] * 3)
    message = by_task(diagnose(spec, state, t, path="j1"))["overspeed"].message
    assert _no_radians(message) and "deg/s" in message and "189.1" in message, message  # 3.3 rad/s = 189.1 deg/s


@pytest.mark.parametrize("unit, shown, number", [("rad", "deg", "57.3"), ("rad/s", "deg/s", "57.3"), ("mrad", "deg", "0.0573")])
def test_every_task_kind_shows_angles_in_degrees(unit, shown, number):
    @dataclasses.dataclass(frozen=True)
    class Angles(Diagnostics):
        latest: Value | None = Value(source="[x]", unit=unit, limits=Limits(warn_high=0.5), limits_from="his")
        box: BoxChart | None = BoxChart(source="[x]", unit=unit, max=Limits(warn_high=0.5), limits_from="his")
        share: Percent | None = Percent(source="[x]", above=0.5, source_unit=unit, limits=Limits(warn_high=0.0),
                                        limits_from="his")
        count: Counter | None = Counter(source="[x]", above=0.5, source_unit=unit, limits=Limits(warn_high=0.0),
                                        limits_from="his")

    spec = Angles()
    state = initial_state(spec)
    for i in range(3):
        state = observe(spec, state, {"x": 1.0}, i * 0.1)
    records = diagnose(spec, state, 0.2, path="arm")
    for record in records:
        assert _no_radians(record.message), (record.path, record.message)
    rows = by_task(records)
    assert shown in rows["latest"].message and number in rows["latest"].message, rows["latest"].message
    assert shown in rows["box"].message and number in rows["box"].message, rows["box"].message
    assert shown in rows["share"].message and shown in rows["count"].message, (rows["share"].message, rows["count"].message)


def test_no_standard_spec_shows_radians():
    """Every record of every standard spec, driven past its limits: no message shows rad or mrad."""
    settings = ServoConfig(max_effort=2.0, max_velocity=3.0)
    servo_spec = ServoDiagnostics().with_settings(settings)
    state, t = run(servo_spec, [lambda t: servo(t, velocity=4.0, effort=2.0, temperature=80.0, fault=3)] * 5)
    messages = [r.message for r in diagnose(servo_spec, state, t, path="j1")]
    for spec in [CameraDiagnostics(), RgbdCameraDiagnostics(), CanBusDiagnostics(), ComputerDiagnostics()]:
        messages += [r.message for r in diagnose(spec, initial_state(spec), 0.0, path="part")]
    assert all(_no_radians(message) for message in messages), [m for m in messages if not _no_radians(m)]
