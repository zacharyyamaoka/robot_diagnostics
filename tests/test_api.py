"""The API gate: one test per promise on docs/reference/api.md (the README's old `## API`, moved 2026-12-11), named
after the promise, each calling the package the way a user does (public imports only). No network, no device, no rig
data: every input is built here from numbers whose answer is known. The promise -> test table is
docs/explanation/release-gate.md.

WHY its own file beside the rest of the suite: those hold each check's arithmetic against its oracle;
this one holds the surface a caller builds on, so a renamed function or a changed verdict rule goes red by name.
"""

from __future__ import annotations

import dataclasses
import importlib.metadata
import json
import math
import os
import subprocess
import sys
import tomllib
from pathlib import Path

import numpy as np
import pytest

import robot_diagnostics
from robot_diagnostics import (FAIL, NOT_RUN, PASS, WARN, Evidence, Limits, Measure, Result, Spec, Trajectory, catalog,
                               config_from_dict, evaluate, get, judge, load_entry_points, load_toml, names, register, worst)
from robot_diagnostics.record import SCHEMA, from_record, to_record
from robot_diagnostics.registry import REGISTRY
from robot_diagnostics.rows import result_row
from robot_diagnostics.stock import (AgreementConfig, BootContinuityConfig, BoxConfig, FaultCodesConfig, GateMatrixConfig,
                                     HomingRepeatabilityConfig, RateConfig, RollupConfig, StalenessConfig, StopErrorConfig,
                                     TrackingErrorConfig)
from robot_diagnostics.stock.boot import BootStamp, BootVerdict, classify_boot
from robot_diagnostics.stock.events import EvidenceStamps
from robot_diagnostics.stock.health import Stamps
from robot_diagnostics.stock.homing import HomingLog, HomingStamp, check_and_log, compare_homing
from robot_diagnostics.stock.jtc import (CHANNELS, COLLISION, ERROR, JtcCheckConfig, JtcConfig, JtcMonitor, JtcRun, JtcTick,
                                         coded_event, emit_new_events, scan)
from robot_diagnostics.stock.truthfulness import Pair
from robot_diagnostics.stream import monitor, windows

ROOT = Path(__file__).resolve().parents[1]

STOCK_NAMES = [
    "stock.agreement", "stock.allan_variance", "stock.boot_continuity", "stock.box", "stock.coverage", "stock.depth_plane",
    "stock.event_interval", "stock.fault_codes", "stock.feedback_share", "stock.fidelity_ratio", "stock.gate_matrix",
    "stock.homing_repeatability", "stock.hysteresis_loop", "stock.image_sharpness", "stock.known_load_gain",
    "stock.kt_consistency", "stock.marker_drift", "stock.model_error", "stock.move_hold_split", "stock.path_accuracy",
    "stock.pose_accuracy", "stock.repeatability_floor", "stock.reprojection_error", "stock.rest_offset", "stock.rollup",
    "stock.sample_rate", "stock.share", "stock.spectral_angle", "stock.spectral_quality", "stock.split_fidelity",
    "stock.staleness", "stock.stamp_delay", "stock.step_response", "stock.stop_error", "stock.tracking_error",
]
JTC_NAMES = ["jtc.collision", "jtc.command_sent", "jtc.path_margin", "jtc.servo_mode", "jtc.tick_period"]


def warming_run(start_c: float = 55.0, run: str = "r1") -> Trajectory:
    """10 s at 100 Hz, the temperature rising 1 degree C per second from ``start_c``."""

    t = np.arange(0.0, 10.0, 0.01)
    return Trajectory(t=t, q_rad=np.zeros(t.size), temp_c=start_c + t, run=run)


def offset_run(offset_rad: float, run: str = "tape") -> Trajectory:
    """Three moves of 0.5 rad, each followed by a 0.5 s stop; the joint sits ``offset_rad`` off its target throughout."""

    n, dt = 600, 0.01
    q_target, qd_target = np.zeros(n), np.zeros(n)
    for start in range(0, n, 150):
        step = start // 150
        q_target[start:start + 100] = np.linspace(0.0, 0.5, 100) + step * 0.5
        qd_target[start:start + 100] = 0.5
        q_target[start + 100:start + 150] = 0.5 + step * 0.5
    return Trajectory(t=np.arange(n) * dt, q_rad=q_target + offset_rad, q_target_rad=q_target, qd_rad_s=qd_target.copy(),
                      qd_target_rad_s=qd_target, mode=np.full(n, 10.0), fault=np.zeros(n), run=run)


def boot_stamp(uptime_ms, host_s: float, *, board: str = "e68d08fb") -> BootStamp:
    return BootStamp(board_id=board, uptime_ms=uptime_ms, host_wall_s=1_800_000_000.0 + host_s, host_boottime_s=host_s,
                     host_boot_id="host-boot-1", round_trip_s=0.004)


def homing(t: float, deg: float) -> HomingStamp:
    return HomingStamp(robot="pendulum", stamp_s=float(t), zero_rad={"swing": math.radians(deg)})


def jtc_run(*, torque_jump_at: float | None = None, duration: float = 1.5) -> JtcRun:
    """Two joints follow a 0.5 rad/s ramp for 1 s and hold; optionally the elbow's reported torque jumps 3 N·m."""

    ticks, t, end = [], 0.0, 1.0
    while t <= duration + 1e-9:
        clock = min(t, end)
        q_target = np.array([0.5 * clock, -0.5 * clock])
        qd_target = np.array([0.5, -0.5]) if t < end else np.zeros(2)
        effort = np.array([0.2, 0.1])
        if torque_jump_at is not None and t >= torque_jump_at:
            effort[1] += 3.0
        ticks.append(JtcTick(t=t, q_target=q_target, qd_target=qd_target, effort_target=[0.2, 0.1], q_command=q_target,
                             qd_command=qd_target, effort_command=[0.2, 0.1], max_effort=[12.0, 8.0], q=q_target.copy(),
                             qd=qd_target.copy(), effort=effort, mode=[10, 10], state_t=t - 0.001, target_clock_s=t,
                             end_s=end))
        t = round(t + 0.01, 9)
    return JtcRun(ticks=ticks, joint_names=("shoulder", "elbow"), run="synthetic")


# ----- the core: limits, verdicts, a Result ---------------------------------------------------------------------------
def test_judge_gives_pass_warn_fail_or_not_run_against_limits():
    limits = Limits.at_most(70.0, warn=60.0)
    assert judge(59.0, limits) == (PASS, "")
    assert judge(60.0, limits) == (PASS, "")  # a value equal to a bound is inside it
    assert judge(61.0, limits) == (WARN, "AboveWarnLimit")
    assert judge(71.0, limits) == (FAIL, "AboveErrorLimit")
    assert judge(None, limits) == (NOT_RUN, "NoValue") and judge(math.nan, limits) == (NOT_RUN, "NoValue")
    floor = Limits.at_least(30.0, warn=35.0)
    assert judge(32.0, floor) == (WARN, "BelowWarnLimit") and judge(20.0, floor) == (FAIL, "BelowErrorLimit")
    assert judge(123.0, Limits()) == (PASS, "")  # no limits: a reading, not a gate
    with pytest.raises(ValueError):
        Limits(warn_high=80.0, error_high=70.0)  # the warn bound must lie inside the error bound


def test_worst_ranks_fail_over_not_run_over_warn_over_pass():
    assert worst([PASS, WARN]) == WARN
    assert worst([PASS, WARN, NOT_RUN]) == NOT_RUN
    assert worst([NOT_RUN, FAIL, PASS]) == FAIL
    assert worst([PASS, PASS]) == PASS
    assert worst([]) == NOT_RUN  # nothing judged is never a pass


def test_a_result_that_is_not_a_pass_must_carry_a_code():
    fields = dict(diagnostic="mine.check", title="my check", value=1.0, unit="1")
    assert Result(verdict=PASS, **fields).code == ""
    assert Result(verdict=FAIL, code="TooHigh", **fields).verdict == FAIL
    for verdict in (WARN, FAIL, NOT_RUN):
        with pytest.raises(ValueError):
            Result(verdict=verdict, **fields)
    with pytest.raises(ValueError):
        Result(verdict="green", **fields)
    assert Result(verdict=NOT_RUN, code="NoValue", **{**fields, "value": math.nan}).value is None  # never a NaN headline


# ----- the registry ---------------------------------------------------------------------------------------------------
def test_evaluate_runs_a_check_and_stamps_its_name_and_subject():
    out = evaluate("stock.box", BoxConfig(max=Limits.at_most(70.0, warn=60.0)), [warming_run()], subject="arm/joint3",
                   stamp=1234.5)
    # the API page's first example, number for number
    assert (out.verdict, out.code, round(out.value, 2), out.unit) == (WARN, "MaxAboveWarnLimit", 64.99, "Cel")
    assert (out.diagnostic, out.subject, out.stamp) == ("stock.box", "arm/joint3", 1234.5)
    assert out.config["max"]["error_high"] == 70.0  # the config that produced it rides along as plain data
    assert out.evidence and out.evidence[0].path == "r1"  # and so does the run behind the number
    hot = evaluate("stock.box", BoxConfig(max=Limits.at_most(70.0, warn=60.0)), [warming_run(65.0)], subject="arm/joint3")
    cool = evaluate("stock.box", BoxConfig(max=Limits.at_most(70.0, warn=60.0)), [warming_run(20.0)], subject="arm/joint3")
    assert (hot.verdict, cool.verdict) == (FAIL, PASS)


def test_evaluate_with_no_data_is_not_run_never_a_pass():
    for name in names():
        out = evaluate(name, get(name).config_type(), None, subject="x")
        assert (out.verdict, out.code, out.value) == (NOT_RUN, "NoData", None), name


def test_evaluate_refuses_another_checks_config():
    with pytest.raises(TypeError):
        evaluate("stock.box", RateConfig(), [warming_run()], subject="x")
    with pytest.raises(KeyError):
        evaluate("stock.no_such_check", BoxConfig(), [warming_run()], subject="x")


def test_the_35_stock_and_5_jtc_checks_are_registered_by_name():
    assert [name for name in names() if name.startswith("stock.")] == STOCK_NAMES
    assert [name for name in names() if name.startswith("jtc.")] == JTC_NAMES
    for name in STOCK_NAMES + JTC_NAMES:
        spec = get(name)
        assert spec.name == name and callable(spec.function) and spec.title and spec.unit is not None
        assert dataclasses.is_dataclass(spec.config_type) and spec.config_type.__dataclass_params__.frozen
        spec.config_type()  # every config has a default: a page can show it before anyone sets a number


@dataclasses.dataclass(frozen=True)
class DoubleConfig:
    limits: Limits = Limits.at_most(10.0)


def double(config: DoubleConfig, data) -> Result:
    value = 2.0 * data
    verdict, code = judge(value, config.limits)
    return Result(diagnostic="", title="double", verdict=verdict, code=code, value=value, unit="1", limits=config.limits)


def double_spec(name: str) -> Spec:
    return Spec(name, double, DoubleConfig, "double", "health", "health", "kpi_trend", "scalar", "1")


def test_register_adds_a_custom_check_and_refuses_a_taken_name():
    spec = double_spec("mine.double")
    try:
        assert register(spec) is spec and "mine.double" in names() and get("mine.double") is spec
        assert evaluate("mine.double", DoubleConfig(), 4.0, subject="bench").value == 8.0
        assert evaluate("mine.double", DoubleConfig(), 6.0, subject="bench").verdict == FAIL
        with pytest.raises(ValueError):
            register(double_spec("mine.double"))  # another Spec under a taken name
        with pytest.raises(ValueError):
            Spec("mine.bad", double, DoubleConfig, "bad", "no_such_family", "health", "kpi_trend", "scalar", "1")
    finally:
        REGISTRY.pop("mine.double", None)


def test_config_from_dict_builds_a_config_from_plain_data_and_refuses_unknown_fields():
    config = config_from_dict(BoxConfig, {"channel": "v_bus_v", "unit": "V", "max": {"warn_high": 40.0, "error_high": 45.0}})
    assert config == BoxConfig(channel="v_bus_v", unit="V", max=Limits.at_most(45.0, warn=40.0))
    stale = config_from_dict(StalenessConfig, {"valid_for": [["comms*", 60.0]], "expected": ["comms.reply"]})
    assert stale.valid_for == (("comms*", 60.0),) and stale.expected == ("comms.reply",)  # lists come back as tuples
    with pytest.raises(ValueError):
        config_from_dict(BoxConfig, {"chanel": "temp_c"})


def test_load_toml_registers_the_diagnostic_tables_of_a_file(tmp_path):
    path = tmp_path / "diagnostics.toml"
    path.write_text('[[diagnostic]]\nname = "bench.board_temp"\nfunction = "robot_diagnostics.stock:box"\n'
                    'config = "robot_diagnostics.stock:BoxConfig"\ntitle = "board temperature"\nfamily = "health"\n'
                    'role = "health"\nhint = "threshold_band"\nemits = "series"\nunit = "Cel"\nconsumers = ["robotdx"]\n\n'
                    '[[diagnostic]]\nname = "bench.binding"\nentities = ["can11"]\n')  # no function: left to its own reader
    mine: dict = {}
    specs = load_toml(path, registry=mine)
    assert [spec.name for spec in specs] == ["bench.board_temp"] and list(mine) == ["bench.board_temp"]
    assert mine["bench.board_temp"].config_type is BoxConfig and mine["bench.board_temp"].consumers == ("robotdx",)
    assert "bench.board_temp" not in names()  # a registry of its own stays its own


def test_load_entry_points_registers_what_an_installed_package_ships(tmp_path, monkeypatch):
    (tmp_path / "shipped_checks.py").write_text(
        "from robot_diagnostics import Spec\nfrom robot_diagnostics.stock import BoxConfig, box\n"
        'SPECS = [Spec("shipped.temp", box, BoxConfig, "temp", "health", "health", "threshold_band", "series", "Cel")]\n')
    info = tmp_path / "shipped_checks-1.0.dist-info"
    info.mkdir()
    (info / "METADATA").write_text("Metadata-Version: 2.1\nName: shipped-checks\nVersion: 1.0\n")
    (info / "entry_points.txt").write_text("[robotdx.diagnostics]\nshipped = shipped_checks:SPECS\n")
    monkeypatch.syspath_prepend(str(tmp_path))
    mine: dict = {}
    specs = load_entry_points(registry=mine)
    assert "shipped.temp" in [spec.name for spec in specs] and mine["shipped.temp"].config_type is BoxConfig


# ----- a Result as a record, a table row, a stream of windows ---------------------------------------------------------
def test_a_result_round_trips_through_its_record_without_loss():
    out = evaluate("stock.box", BoxConfig(max=Limits.at_most(70.0, warn=60.0)), [warming_run()], subject="arm/joint3",
                   stamp=1234.5)
    record = to_record(out, hardware_id="e68d08fb", expected_period_s=2.0)
    assert record["schema"] == SCHEMA == "diagnostics-record/0" and record["record"] == "status"
    assert (record["level"], record["path"], record["code"], record["stamp"]) == ("warn", "arm/joint3", "MaxAboveWarnLimit", 1234.5)
    assert (record["hardware_id"], record["expected_period_s"], record["source"]) == ("e68d08fb", 2.0, "robotdx.diagnostics")
    assert record["measurements"][0]["error_high"] == 70.0 and record["measurements"][0]["unit"] == "Cel"
    assert from_record(json.loads(json.dumps(record))) == out  # through JSON and back: the same Result
    levels = {verdict: to_record(Result("d", "t", verdict, None, "1", code="" if verdict == PASS else "Why"))["level"]
              for verdict in (PASS, WARN, FAIL, NOT_RUN)}
    assert levels == {PASS: "ok", WARN: "warn", FAIL: "error", NOT_RUN: "unknown"}
    with pytest.raises(ValueError):
        from_record({"schema": "something-else/1"})


def test_result_row_gives_one_table_row_in_either_vocabulary():
    out = evaluate("stock.box", BoxConfig(max=Limits.at_most(70.0, warn=60.0)), [warming_run()], subject="arm/joint3")
    row = result_row(out, parent="arm")
    assert (row["subject"], row["diagnostic"], row["verdict"], row["unit"], row["parent"]) == ("arm/joint3", "stock.box", "warn", "Cel", "arm")
    assert (row["warn_hi"], row["error_hi"], row["better"]) == (60.0, 70.0, "lower") and round(row["value"], 2) == 64.99
    assert "level" not in row and result_row(out, vocabulary="level")["level"] == "warn"
    json.dumps(row)  # a row is plain data


def test_monitor_evaluates_every_window_of_a_stream():
    run = warming_run()  # 55 -> 65 C over 10 s
    slices = list(windows(run, window_s=2.0, step_s=2.0))
    assert len(slices) == 4 and all(isinstance(s, Trajectory) and 1.9 < s.t[-1] - s.t[0] < 2.0 for s in slices)
    pairs = monitor("stock.box", BoxConfig(max=Limits.at_most(70.0, warn=60.0)), run, subject="arm/joint3", window_s=2.0,
                    step_s=2.0, wall_start=1000.0)
    assert [result.verdict for result, _ in pairs] == [PASS, PASS, WARN, WARN]  # it crosses 60 C at 5 s
    assert [result.stamp for result, _ in pairs] == [1002.0, 1004.0, 1006.0, 1008.0]  # stamped with the window's end
    assert all(record["expected_period_s"] == 2.0 and record["schema"] == SCHEMA for _, record in pairs)


def test_a_trajectory_names_each_channel_with_its_unit():
    run = Trajectory(t=[0.0, 1.0], q_rad=[0.1, 0.2], temp_c=[40.0, 41.0], extra={"gyro_rad_s": [0.5, 0.6]}, run="r")
    assert run.channel("temp_c").tolist() == [40.0, 41.0] and run.channel("gyro_rad_s").tolist() == [0.5, 0.6]
    assert run.has("q_rad") and not run.has("v_bus_v") and not run.has("no_such_column")
    with pytest.raises(KeyError):
        run.channel("v_bus_v")


def test_the_core_lists_configures_and_records_without_numpy():
    """In a python where numpy and the other `stock` packages cannot be imported: the package imports, every check is
    listed, a config is built, a verdict is judged, a record is written; running a check's arithmetic raises
    ModuleNotFoundError naming numpy."""

    probe = r"""
import importlib.abc, json, sys
BLOCKED = ("numpy", "PIL", "robot_metrics", "sim2real", "robot_msgs", "scipy", "cv2")
class Block(importlib.abc.MetaPathFinder):
    def find_spec(self, name, path=None, target=None):
        if name.split(".")[0] in BLOCKED:
            raise ModuleNotFoundError(f"No module named {name!r}", name=name.split(".")[0])
sys.meta_path.insert(0, Block())
import robot_diagnostics
from robot_diagnostics import Limits, catalog, config_from_dict, evaluate, judge, names
from robot_diagnostics.record import to_record
from robot_diagnostics.stock import BoxConfig
from robot_diagnostics.data import Trajectory
out = {"names": len(names()), "judge": judge(61.0, Limits.at_most(70.0, warn=60.0)), "problems": catalog.problems(),
       "config": config_from_dict(BoxConfig, {"max": {"error_high": 70.0}}).max.error_high,
       "level": to_record(evaluate("stock.box", BoxConfig(), None, subject="x"))["level"],
       "loaded": sorted(name for name in BLOCKED if name in sys.modules)}
try:
    evaluate("stock.box", BoxConfig(), [Trajectory(t=[0.0, 1.0], q_rad=[0.0, 0.0], temp_c=[40.0, 41.0])], subject="x")
    out["raised"] = None
except ModuleNotFoundError as error:
    out["raised"] = error.name
print(json.dumps(out))
"""
    env = {**os.environ, "PYTHONPATH": str(Path(robot_diagnostics.__file__).resolve().parents[1])}
    done = subprocess.run([sys.executable, "-c", probe], capture_output=True, text=True, timeout=120, env=env)
    assert done.returncode == 0, done.stderr[-2000:]
    out = json.loads(done.stdout.strip().splitlines()[-1])
    assert out == {"names": len(STOCK_NAMES) + len(JTC_NAMES), "judge": ["warn", "AboveWarnLimit"], "problems": [],
                   "config": 70.0, "level": "unknown", "loaded": [], "raised": "numpy"}


# ----- the stock checks a bring-up leans on ---------------------------------------------------------------------------
def test_sample_rate_warns_off_rate_fails_under_half_and_flags_a_dropped_stretch():
    config = RateConfig(expected_hz=100.0, tolerance=0.1)

    def rate(t) -> Result:
        return evaluate("stock.sample_rate", config, [Stamps(np.asarray(t), "can11")], subject="can11")

    steady, off, slow = rate(np.arange(0.0, 5.0, 0.01)), rate(np.arange(0.0, 5.0, 0.0125)), rate(np.arange(0.0, 5.0, 0.025))
    assert (steady.verdict, steady.unit) == (PASS, "Hz") and steady.value == pytest.approx(100.0, rel=1e-6)
    assert (off.verdict, off.code) == (WARN, "BelowWarnLimit") and off.value == pytest.approx(80.0, rel=1e-6)  # outside +-10 %
    assert (slow.verdict, slow.code) == (FAIL, "BelowErrorLimit") and slow.value == pytest.approx(40.0, rel=1e-6)  # under half
    t = np.arange(0.0, 50.0, 0.01)
    gap = rate(np.concatenate([t[:2000], t[2006:]]))  # 60 ms missing: the rate barely moves, the stretch is still named
    assert (gap.verdict, gap.code) == (WARN, "DroppedSamples") and {m.key: m.value for m in gap.measurements}["gaps"] == 1
    assert rate([0.0, 0.01]).verdict == NOT_RUN  # fewer than 3 stamps is no measurement


def test_fault_codes_fails_a_hard_fault_and_a_watchdog_timeout():
    def run(mode: float, fault: float) -> Trajectory:
        n = 200
        modes, faults = np.full(n, 10.0), np.zeros(n)
        modes[150:], faults[150:] = mode, fault
        return Trajectory(t=np.arange(n) * 0.01, q_rad=np.zeros(n), mode=modes, fault=faults, run="r")

    clean = evaluate("stock.fault_codes", FaultCodesConfig(), [run(10.0, 0.0)], subject="can11")
    faulted = evaluate("stock.fault_codes", FaultCodesConfig(), [run(1.0, 33.0)], subject="can11")  # 33: motor driver fault
    timed_out = evaluate("stock.fault_codes", FaultCodesConfig(), [run(11.0, 0.0)], subject="can11")  # mode 11: watchdog
    limited = evaluate("stock.fault_codes", FaultCodesConfig(), [run(10.0, 99.0)], subject="can11")  # 99: max current
    assert clean.verdict == PASS
    assert (faulted.verdict, faulted.code, faulted.value) == (FAIL, "HardFault", 1)
    assert (timed_out.verdict, timed_out.code, timed_out.value) == (FAIL, "WatchdogTimeout", 1)
    assert (limited.verdict, limited.code) == (WARN, "LimiterEngaged") and "max current" in limited.message  # not a fault


def test_agreement_counts_the_keys_that_differ_from_the_reference():
    """The building block of 'does the board's stored config equal the config of record': one Pair per key."""

    config = AgreementConfig(mode="mismatches", limits=Limits.at_most(0.0))
    stored = {"servo.pid_position.kp": 4.0, "motor_position.rotor_to_output_ratio": 0.1, "firmware": "r4.11"}
    same = [Pair(value, stored[key], key) for key, value in stored.items()]
    drifted = [Pair({**stored, "servo.pid_position.kp": 8.0, "firmware": "r4.9"}[key], stored[key], key) for key in stored]
    ok = evaluate("stock.agreement", config, same, subject="can11")
    bad = evaluate("stock.agreement", config, drifted, subject="can11")
    assert (ok.verdict, ok.value) == (PASS, 0)
    assert (bad.verdict, bad.value, bad.unit) == (FAIL, 2, "count")
    assert bad.payload["mismatched"] == ["servo.pid_position.kp", "firmware"]  # numbers and strings alike, named
    nothing = evaluate("stock.agreement", config, [Pair(None, 4.0, "kp")], subject="can11")
    assert (nothing.verdict, nothing.code) == (NOT_RUN, "NoReference")  # nothing read back is never a pass
    percent = evaluate("stock.agreement", AgreementConfig(limits=Limits(error_low=-5.0, error_high=5.0)),
                       [Pair(10.3, 10.0, "ratio")], subject="can11")
    assert percent.verdict == PASS and percent.value == pytest.approx(3.0)


def test_staleness_never_passes_a_gate_without_evidence():
    config = StalenessConfig(valid_for=(("comms*", 100.0),), default_valid_s=1000.0, expected=("comms.reply", "homed"))
    fresh = evaluate("stock.staleness", config, EvidenceStamps(now=1000.0, stamps=[("comms.reply", 990.0), ("homed", 900.0)]), subject="arm")
    stale = evaluate("stock.staleness", config, EvidenceStamps(now=1000.0, stamps=[("comms.reply", 850.0), ("homed", 900.0)]), subject="arm")
    missing = evaluate("stock.staleness", config, EvidenceStamps(now=1000.0, stamps=[("comms.reply", 990.0)]), subject="arm")
    reset = evaluate("stock.staleness", config, EvidenceStamps(now=1000.0, stamps=[("comms.reply", 990.0), ("homed", 900.0)],
                                                                 reset_at=950.0), subject="arm")
    assert fresh.verdict == PASS
    assert (stale.verdict, stale.code) == (FAIL, "Stale") and "comms.reply" in stale.message
    assert (missing.verdict, missing.code) == (NOT_RUN, "NoEvidence")
    assert reset.verdict == NOT_RUN  # a restart or replug wipes the evidence stamped before it


def test_tracking_error_and_stop_error_measure_actual_minus_target():
    tracking = evaluate("stock.tracking_error", TrackingErrorConfig(limits=Limits.at_most(2.0)), [offset_run(0.003)], subject="can11")
    assert tracking.value == pytest.approx(3.0) and tracking.unit == "mrad" and (tracking.verdict, tracking.code) == (FAIL, "AboveErrorLimit")
    stop = evaluate("stock.stop_error", StopErrorConfig(limits=Limits.at_most(3.6), side="output"), [offset_run(0.001)], subject="can11")
    assert stop.value == pytest.approx(1.0) and stop.verdict == PASS
    assert {m.key: m.value for m in stop.measurements}["n"] == 3  # a stop counts once motion follows it


def test_rollup_takes_its_verdict_from_its_members_and_names_them():
    box = BoxConfig(max=Limits.at_most(70.0, warn=60.0))
    cool = evaluate("stock.box", box, [warming_run(20.0)], subject="arm/j1")
    hot = evaluate("stock.box", box, [warming_run(65.0)], subject="arm/j2")
    unrun = evaluate("stock.box", box, None, subject="arm/j3")
    assert evaluate("stock.rollup", RollupConfig(), [cool, cool], subject="arm").verdict == PASS
    failed = evaluate("stock.rollup", RollupConfig(), [cool, hot], subject="arm")
    assert (failed.verdict, failed.code, failed.caused_by, failed.value) == (FAIL, "MembersFailing", ("arm/j2",), 1)
    assert evaluate("stock.rollup", RollupConfig(tolerate_fail=1), [cool, hot], subject="arm").verdict == WARN
    assert evaluate("stock.rollup", RollupConfig(), [cool, unrun], subject="arm").verdict == WARN  # an unrun member is never a pass
    assert evaluate("stock.rollup", RollupConfig(not_run_is=FAIL), [cool, unrun], subject="arm").verdict == FAIL
    assert evaluate("stock.rollup", RollupConfig(), [], subject="arm").verdict == NOT_RUN


def test_gate_matrix_counts_passing_cells_and_a_missing_cell_is_not_a_pass():
    box = BoxConfig(max=Limits.at_most(70.0, warn=60.0))
    cool = evaluate("stock.box", box, [warming_run(20.0)], subject="arm/j1")
    hot = evaluate("stock.box", box, [warming_run(65.0)], subject="arm/j2")
    config = GateMatrixConfig(gates=("comms", "homed"))
    full = evaluate("stock.gate_matrix", config, [("j1", "comms", cool), ("j1", "homed", cool)], subject="arm")
    assert (full.verdict, full.value) == (PASS, 2)
    holes = evaluate("stock.gate_matrix", config, [("j1", "comms", cool), ("j2", "comms", hot)], subject="arm")
    assert holes.payload["cells"] == [["pass", "not_run"], ["fail", "not_run"]] and holes.value == 1
    assert holes.verdict == FAIL and holes.caused_by == ("arm/j2",)
    assert evaluate("stock.gate_matrix", config, [("j1", "comms", cool)], subject="arm").verdict == NOT_RUN


# ----- did the board keep power, did the homing repeat ----------------------------------------------------------------
def test_classify_boot_tells_same_boot_rebooted_different_board_and_unknown():
    last = boot_stamp(60_000, 0.0)
    same = classify_boot(last, boot_stamp(90_010, 30.0))  # 30 s later the counter is 30.01 s on
    assert same.verdict is BootVerdict.SAME_BOOT and same.kept_power and same.code == "SameBoot"
    rebooted = classify_boot(last, boot_stamp(5_000, 30.0))
    assert rebooted.verdict is BootVerdict.REBOOTED and not rebooted.kept_power and rebooted.code == "CounterDropped"
    behind = classify_boot(last, boot_stamp(70_000, 30.0))  # ahead of last, but 20 s short of last + elapsed
    assert behind.verdict is BootVerdict.REBOOTED and behind.code == "CounterBehind"
    other = classify_boot(last, boot_stamp(90_010, 30.0, board="0badcafe"))
    assert other.verdict is BootVerdict.DIFFERENT_BOARD and not other.kept_power
    for unknown, code in ((classify_boot(None, last), "NoRecord"), (classify_boot(last, boot_stamp(None, 30.0)), "NoCounter"),
                          (classify_boot(last, boot_stamp(90_010, 30.0, board="")), "NoBoardId"),
                          (classify_boot(last, boot_stamp(150_000, 30.0)), "CounterAhead")):
        assert unknown.verdict is BootVerdict.UNKNOWN and not unknown.kept_power and unknown.code == code  # fails safe
    assert BootStamp.from_dict(json.loads(json.dumps(last.to_dict()))) == last and last.to_dict()["schema"] == "boot-stamp/1"


def test_boot_continuity_passes_only_on_the_same_boot():
    last = boot_stamp(60_000, 0.0)
    cases = {PASS: boot_stamp(90_010, 30.0), FAIL: boot_stamp(5_000, 30.0), NOT_RUN: boot_stamp(None, 30.0)}
    for verdict, now in cases.items():
        out = evaluate("stock.boot_continuity", BootContinuityConfig(), (last.to_dict(), now.to_dict()), subject="can11")
        assert out.verdict == verdict and out.unit == "ms", (verdict, out.message)
    different = evaluate("stock.boot_continuity", BootContinuityConfig(), (last, boot_stamp(90_010, 30.0, board="0badcafe")), subject="can11")
    assert (different.verdict, different.code) == (FAIL, "DifferentBoard")
    first = evaluate("stock.boot_continuity", BootContinuityConfig(), (None, last), subject="can11")
    assert (first.verdict, first.code) == (NOT_RUN, "NoRecord")


def test_compare_homing_passes_a_repeat_and_fails_a_moved_zero():
    history = [homing(i, 12.00 + 0.01 * (i % 2)) for i in range(5)]
    repeat = compare_homing(history, homing(10, 12.02))
    assert repeat.verdict == PASS and abs(repeat.joints[0].deviation_deg - 0.02) < 1e-9  # against the median, 12.00
    assert compare_homing(history, homing(10, 12.07)).verdict == WARN  # past 0.05 deg
    moved = compare_homing(history, homing(10, 12.50))
    assert moved.verdict == FAIL and moved.worst_joint == "swing" and moved.worst_deviation_deg == pytest.approx(0.5)
    assert compare_homing([], homing(10, 12.0)).verdict == NOT_RUN  # a first homing has nothing to repeat
    accepted = dataclasses.replace(homing(10, 12.50), reset=("swing",))  # someone accepted the change
    assert compare_homing(history + [accepted], homing(11, 12.51)).verdict == PASS


def test_homing_repeatability_judges_the_worst_joint_in_degrees():
    history = [homing(i, 12.0).to_dict() for i in range(5)]
    out = evaluate("stock.homing_repeatability", HomingRepeatabilityConfig(), (history, homing(10, 12.5).to_dict()), subject="pendulum")
    assert (out.verdict, out.unit) == (FAIL, "deg") and out.value == pytest.approx(0.5)
    assert out.payload["x"] == ["swing"] and out.payload["y"][0] == pytest.approx(0.5)
    first = evaluate("stock.homing_repeatability", HomingRepeatabilityConfig(), ([], homing(10, 12.5)), subject="pendulum")
    assert first.verdict == NOT_RUN
    wide = HomingRepeatabilityConfig(joint_limits={"swing": Limits.at_most(1.0)})
    assert evaluate("stock.homing_repeatability", wide, (history, homing(10, 12.5)), subject="pendulum").verdict == PASS


def test_check_and_log_compares_with_the_log_then_appends(tmp_path):
    log = HomingLog(tmp_path / "pendulum.jsonl")
    assert check_and_log(homing(1, 12.0), log).verdict == NOT_RUN  # the first homing: logged, nothing to compare
    assert check_and_log(homing(2, 12.01), log).verdict == PASS
    assert check_and_log(homing(3, 12.6), log).verdict == FAIL  # never compared with itself
    assert [round(math.degrees(s.zero_rad["swing"]), 2) for s in log.read("pendulum")] == [12.0, 12.01, 12.6]
    with log.path.open("a") as f:
        f.write("{torn line\n")
    assert len(HomingLog(log.path).read()) == 3  # one torn line does not hide the history
    assert json.loads(log.path.read_text().splitlines()[0])["schema"] == "homing-stamp/1"


# ----- the joint trajectory controller's per-tick monitor -------------------------------------------------------------
def test_jtc_monitor_gives_25_channels_per_tick():
    run = jtc_run()
    live = JtcMonitor(JtcConfig(), run.joint_names)
    row = live.step(run.ticks[0])
    assert set(row) >= set(CHANNELS) and len(CHANNELS) == 25
    assert len(row["position_error_rad"]) == 2 and isinstance(row["tick_period_s"], float)  # per joint, and scalar


def test_scan_gives_a_recording_the_numbers_the_live_monitor_gave():
    run = jtc_run(torque_jump_at=0.6)
    live = JtcMonitor(JtcConfig(), run.joint_names)
    rows = [live.step(tick) for tick in run.ticks]
    series = scan(JtcConfig(), run)
    assert len(series.t) == len(run.ticks) and series.joint_names == run.joint_names
    for name in CHANNELS:
        np.testing.assert_array_equal(series.channels[name], np.asarray([row[name] for row in rows], dtype=float), err_msg=name)
    assert list(series.events) == live.events and series.outcome == live.outcome
    # causal: a tick's numbers never depend on a later tick
    prefix = scan(JtcConfig(), JtcRun(run.ticks[:70], run.joint_names))
    for name in CHANNELS:
        np.testing.assert_array_equal(prefix.channels[name], series.channels[name][:70], err_msg=name)


def test_jtc_collision_fails_a_run_whose_torque_jumps():
    clean = evaluate("jtc.collision", JtcCheckConfig(limits=Limits.at_most(0.0)), jtc_run(), subject="arm")
    hit = evaluate("jtc.collision", JtcCheckConfig(limits=Limits.at_most(0.0)), jtc_run(torque_jump_at=0.6), subject="arm")
    assert (clean.verdict, clean.message) == (PASS, "no collision")
    assert hit.verdict == FAIL and "collision on elbow" in hit.message
    assert scan(JtcConfig(), jtc_run(torque_jump_at=0.6)).outcome == COLLISION
    for name in JTC_NAMES:  # the other four questions answer on the same run
        assert evaluate(name, JtcCheckConfig(), jtc_run(), subject="arm").verdict in (PASS, WARN, FAIL), name


def test_jtc_events_are_coded_for_a_log():
    run = jtc_run(torque_jump_at=0.6)
    live = JtcMonitor(JtcConfig(), run.joint_names)
    seen, emitted = 0, []
    for tick in run.ticks:
        live.step(tick)
        seen = emit_new_events(live, seen, lambda code, level, text, args: emitted.append((code, level, text, args)))
    codes = [code for code, _, _, _ in emitted]
    assert "jtc.collision" in codes and len(emitted) == len(live.events) == seen  # each event once
    code, level, text, args = next(item for item in emitted if item[0] == "jtc.collision")
    assert level == ERROR == 40 and args["joint"] == "elbow" and 0.6 <= args["t_s"] < 0.7 and "elbow" in text
    assert codes.index("jtc.collision") < codes.index("jtc.outcome")  # a tick's flags go before its verdict
    assert coded_event({"kind": "contact", "t": math.nan, "joint": "elbow"}) == ("jtc.contact", 30, "contact on elbow", {"joint": "elbow"})


# ----- the catalog: a part type's checks, ready to run ----------------------------------------------------------------
def test_the_catalog_is_consistent_and_every_entry_has_a_ready_config():
    assert catalog.problems() == []
    assert catalog.ENTRIES and set(catalog.by_part()) == set(catalog.PARTS)
    for item in catalog.ENTRIES:
        assert catalog.entry(item.id) is item
        assert isinstance(catalog.config(item.id), get(item.primitive).config_type), item.id
        out = catalog.evaluate(item.id, None, subject="x")  # nothing to read: not run, titled as the entry
        assert (out.verdict, out.diagnostic, out.title) == (NOT_RUN, item.id, item.title), item.id
    with pytest.raises(KeyError):
        catalog.entry("no.such_entry")


def test_a_proposed_limit_shows_but_never_gates():
    def bus(volts: float) -> Trajectory:
        t = np.arange(0.0, 2.0, 0.01)
        return Trajectory(t=t, q_rad=np.zeros(t.size), v_bus_v=np.full(t.size, volts), temp_c=np.full(t.size, 80.0), run="r")

    # the board temperature's limits are Zach's own (his code): 80 C fails
    assert catalog.gating("driver.board_temp") and catalog.evaluate("driver.board_temp", [bus(36.0)], subject="can11").verdict == FAIL
    # the bus voltage band is proposed: far outside it is shown as a warning that says so, never a fail
    assert not catalog.gating("driver.bus_voltage")
    low = catalog.evaluate("driver.bus_voltage", [bus(12.0)], subject="can11")
    assert low.verdict == WARN and low.code.startswith("Proposed") and "not a gate" in low.message
    assert catalog.evaluate("driver.bus_voltage", [bus(36.0)], subject="can11").verdict == PASS
    # once a person sets a limit of their own it gates
    mine = dataclasses.replace(catalog.config("driver.bus_voltage"), min=Limits.at_least(20.0))
    assert catalog.gating("driver.bus_voltage", mine)
    assert catalog.evaluate("driver.bus_voltage", [bus(12.0)], subject="can11", config_value=mine).verdict == FAIL


# ----- the package itself ---------------------------------------------------------------------------------------------
def test_the_installed_version_is_the_released_one():
    declared = tomllib.loads((ROOT / "pyproject.toml").read_text())["project"]
    assert importlib.metadata.version("robot-diagnostics") == declared["version"] == "0.3.0"
    # 0.2.0 (PEP 0002): robot_msgs is the one runtime dependency (the live records); our own modules stay standard-library only
    # (tests/test_without_numpy.py), and the offline arithmetic is the `analysis` extra
    # 0.3.0 (PEP 0004): + robot-metrics, whose stats ARE the live metrics (its stats module is standard library only too)
    assert declared["dependencies"] == ["robot-msgs>=0.34.0", "robot-metrics>=0.2.0"]
    for name in robot_diagnostics.__all__:
        assert hasattr(robot_diagnostics, name), name
