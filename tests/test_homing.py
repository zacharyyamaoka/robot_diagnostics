"""Homing repeatability: repeat, slip, stop moved, frames across power cycles, reset, the log (Zach 2026-12-01)."""

from __future__ import annotations

import math
import shutil

import pytest

from robot_diagnostics import evaluate
from robot_diagnostics.adapters import bam_homed
from robot_diagnostics.stock.homing import (HomingLog, HomingRepeatabilityConfig, HomingStamp, check_and_log, compare_homing,
                                            series, stamp_from_result)

D = math.radians


def stamp(t, **zeros_deg):
    return HomingStamp(robot="arm", stamp_s=float(t), zero_rad={j: D(v) for j, v in zeros_deg.items()})


def history(*readings_deg, joint="j1", **extra):
    return [HomingStamp(robot="arm", stamp_s=float(i), zero_rad={joint: D(v)}, **extra) for i, v in enumerate(readings_deg)]


def test_first_homing_is_not_run_and_becomes_the_baseline():
    drift = compare_homing([], stamp(0, j1=10.0))
    assert drift.verdict == "not_run" and drift.code == "NoHistory"


def test_a_repeating_homing_passes():
    past = history(10.00, 10.01, 9.99, 10.02)
    drift = compare_homing(past, stamp(9, j1=10.01))
    assert drift.verdict == "pass"
    j = drift.joints[0]
    assert abs(j.deviation_deg) < 0.02 and j.n_history == 4 and j.spread_deg < 0.02


@pytest.mark.parametrize("now_deg, verdict", [(10.07, "warn"), (10.3, "fail"), (9.7, "fail")])
def test_a_moved_zero_warns_then_fails(now_deg, verdict):
    drift = compare_homing(history(10.0, 10.0, 10.0), stamp(9, j1=now_deg))
    assert drift.verdict == verdict
    assert drift.worst_joint == "j1" and math.isclose(drift.worst_deviation_deg, now_deg - 10.0, abs_tol=1e-9)
    assert "slipped" in drift.joints[0].cause or drift.verdict == "warn"


def test_one_bad_homing_in_the_history_does_not_move_the_baseline():
    drift = compare_homing(history(10.0, 10.0, 13.0, 10.0, 10.0), stamp(9, j1=10.0))
    assert drift.verdict == "pass"
    assert drift.joints[0].shift_deg == pytest.approx(0.0)


def test_a_power_cycle_jump_of_whole_rotor_turns_is_not_a_slip():
    period = {"w2": D(36.0)}
    past = [HomingStamp("arm", float(i), {"w2": D(v)}, period_rad=period) for i, v in enumerate((-145.0, -73.0, -109.0))]
    assert compare_homing(past, HomingStamp("arm", 9.0, {"w2": D(-145.02)}, period_rad=period)).verdict == "pass"
    # ...but a real 0.3 deg move on top of a whole turn still fails
    assert compare_homing(past, HomingStamp("arm", 9.0, {"w2": D(-108.7)}, period_rad=period)).verdict == "fail"


def test_an_incremental_encoder_compares_only_within_one_board_boot():
    inc = {"j": 0.0}
    past = [HomingStamp("arm", 0.0, {"j": D(5.0)}, period_rad=inc, boot={"j": "a"}),
            HomingStamp("arm", 1.0, {"j": D(80.0)}, period_rad=inc, boot={"j": "b"})]
    drift = compare_homing(past, HomingStamp("arm", 2.0, {"j": D(80.01)}, period_rad=inc, boot={"j": "b"}))
    assert drift.verdict == "pass" and drift.joints[0].n_history == 1
    other_boot = compare_homing(past, HomingStamp("arm", 3.0, {"j": D(-40.0)}, period_rad=inc, boot={"j": "c"}))
    assert other_boot.verdict == "not_run"


def test_the_stop_span_splits_a_slip_from_a_moved_stop():
    def h(t, lower, upper):
        return HomingStamp("arm", float(t), {"j": D((lower + upper) / 2)}, stops_rad={"j": (D(lower), D(upper))})

    past = [h(i, -90.0, 90.0) for i in range(3)]
    slip = compare_homing(past, h(9, -89.5, 90.5)).joints[0]  # both stops moved together: encoder slipped
    assert slip.verdict == "fail" and abs(slip.span_change_deg) < 1e-9 and "encoder slipped" in slip.cause
    stop = compare_homing(past, h(9, -90.0, 90.6)).joints[0]  # one stop moved: span grew
    assert stop.verdict == "fail" and stop.span_change_deg == pytest.approx(0.6) and "stop" in stop.cause
    worn = compare_homing(past, h(9, -90.04, 90.04)).joints[0]  # centre held, span grew 0.08: a stop wore, a warning
    assert worn.code == "SpanChanged" and worn.verdict == "warn"


def test_a_reset_accepts_a_change_and_later_homings_judge_from_it():
    past = history(10.0, 10.0, 10.0)
    rebuilt = HomingStamp("arm", 5.0, {"j1": D(23.7)}, reset=("j1",))
    assert compare_homing(past, rebuilt).joints[0].code == "Rebaselined"
    after = compare_homing([*past, rebuilt], stamp(6, j1=23.71))
    assert after.verdict == "pass" and after.joints[0].n_history == 1
    without_reset = compare_homing([*past, HomingStamp("arm", 5.0, {"j1": D(23.7)})], stamp(6, j1=23.71))
    assert without_reset.verdict == "fail"


def test_a_homing_that_did_not_home_is_not_judged_and_not_a_baseline():
    refused = HomingStamp("arm", 1.0, {"j1": D(50.0)}, homed=False)
    assert compare_homing([], refused).code == "NotHomed"
    assert compare_homing([*history(10.0), refused], stamp(2, j1=10.0)).verdict == "pass"


def test_registered_diagnostic_and_dict_round_trip():
    past = [s.to_dict() for s in history(10.0, 10.0)]
    r = evaluate("stock.homing_repeatability", HomingRepeatabilityConfig(), (past, stamp(9, j1=10.2).to_dict()),
                 subject="arm")
    assert r.verdict == "fail" and r.unit == "deg" and r.value == pytest.approx(0.2) and r.why
    s = HomingStamp("arm", 1.0, {"a": 0.1}, stops_rad={"a": (None, 0.2)}, period_rad={"a": 0.5}, reset=("a",))
    assert HomingStamp.from_dict(s.to_dict()) == s


def test_check_and_log_compares_before_appending(tmp_path):
    log = HomingLog(tmp_path / "arm.jsonl")
    assert check_and_log(stamp(0, j1=10.0), log).verdict == "not_run"
    assert check_and_log(stamp(1, j1=10.0), log).verdict == "pass"
    assert check_and_log(stamp(2, j1=10.5), log).verdict == "fail"
    with log.path.open("a") as f:
        f.write("{torn line\n")
    assert len(log.read()) == 3 and log.skipped == 1
    assert [round(v, 6) for _, v in series(log.read(), "j1")] == [10.0, 10.0, 10.5]


def test_stamp_from_a_robot_skills_homing_result():
    class Side:
        def __init__(self, joint, side, q):
            self.joint, self.side, self.q_rad = joint, side, q

    class Stops:
        sides = (Side("j2", -1, -1.0), Side("j2", 1, 1.2), Side("j3", 1, None))

    class Result:
        homed, detail, zero, stops = True, "homed: ...", {"j1": 0.25}, Stops()

    s = stamp_from_result(Result(), "arm", stamp_s=5.0)
    assert s.zero_rad == {"j1": 0.25, "j2": pytest.approx(0.1)} and s.stops_rad == {"j2": (-1.0, 1.2)}
    assert s.span_rad("j2") == pytest.approx(2.2)


@pytest.mark.skipif(not bam_homed.HOMED_DIR.is_dir(), reason="the rack's homed maps (/archive) are not on this machine")
def test_the_real_bam_fb_archive_flags_the_events_its_notes_record():
    stamps, cans = bam_homed.load()
    cfg = bam_homed.config(cans)
    verdicts = {}
    for i in range(1, len(stamps)):
        for j in compare_homing(stamps[:i], stamps[i], cfg).joints:
            verdicts.setdefault(j.joint.split()[0], []).append((j.verdict, j.shift_deg))
    # the 2026-11-21 J1 slip the overhead hand-eye diagnosed (-0.46 deg on the joint = +0.46 on the board reading)
    assert any(v == "fail" and s is not None and abs(abs(s) - 0.460) < 0.01 for v, s in verdicts["J1"])
    # the wrists' whole-turn jumps across power cycles are wrapped away: W1 and W2 never fail
    assert all(v != "fail" for v, _ in verdicts["W1"] + verdicts["W2"])


@pytest.mark.skipif(not bam_homed.HOMED_DIR.is_dir(), reason="the rack's homed maps (/archive) are not on this machine")
def test_the_accepted_rebuild_is_the_new_baseline_and_the_claw_does_not_decide(tmp_path):
    # WHY a copy cut at 2026-11-28: the archive is the live arm's record and keeps growing; this test reads the history the
    # 11-28 note describes. Read live it went red on 2026-12-10, because the arm was remounted on 12-03 (J1 -36.0 deg,
    # C1 +36.0 deg) and the newest J2 homing was no longer the one the note is about.
    for path in sorted(bam_homed.HOMED_DIR.glob("homed_*.json")):
        if path.name <= "homed_2026-11-28T235959Z.json":
            shutil.copy(path, tmp_path / path.name)
    stamps, cans = bam_homed.load(tmp_path)
    cfg = bam_homed.config(cans)
    last_j2 = [compare_homing(stamps[:i], stamps[i], cfg) for i in range(1, len(stamps)) if any(
        j.startswith("J2") for j in stamps[i].zero_rad)][-1]
    j2 = next(j for j in last_j2.joints if j.joint.startswith("J2"))
    assert j2.verdict == "warn" and abs(j2.deviation_deg + 0.165) < 0.01  # the 11-28 note: "within 0.165 deg of 11-22's"
    out = bam_homed.verdict(tmp_path)
    assert any(k.startswith("claw") and v == "fail" for k, v in out["joints"].items())
    assert out["verdict"] != "fail"
