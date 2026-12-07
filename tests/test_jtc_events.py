"""JTC coded events: each JtcMonitor event as (code, level, text, args) for the log stream; a collision is an ERROR
`jtc.collision`, the rule data_recorder.triggers dumps the flight recorder on."""

from __future__ import annotations

from robot_diagnostics.stock.jtc import ERROR, INFO, WARNING, JtcConfig, JtcMonitor, coded_event, emit_new_events

from test_jtc import ramp_run


def test_a_collision_is_an_error_event_and_each_event_is_emitted_once():
    run = ramp_run(residual_jump_at=0.3)
    monitor = JtcMonitor(JtcConfig(), run.joint_names)
    emitted, seen = [], 0
    for tick in run.ticks:
        monitor.step(tick)
        seen = emit_new_events(monitor, seen, lambda *event: emitted.append(event))
    codes = [(code, level) for code, level, _, _ in emitted]
    assert ("jtc.collision", ERROR) in codes and ("jtc.contact", WARNING) in codes
    assert len(emitted) == len(monitor.events)  # once each, however often the host asks
    collision = next(event for event in emitted if event[0] == "jtc.collision")
    assert collision[2] == "collision on elbow" and collision[3]["joint"] == "elbow"


def test_the_outcome_is_error_when_it_failed_and_info_when_the_goal_was_met():
    assert coded_event({"t": 1.0, "kind": "outcome", "joint": "", "code": -6, "name": "collision"})[:2] == ("jtc.outcome", ERROR)
    assert coded_event({"t": 1.0, "kind": "outcome", "joint": "", "code": 1, "name": "goal met"})[:2] == ("jtc.outcome", INFO)


def test_servo_fault_and_timeout_are_errors_and_carry_the_joint_and_time():
    for kind in ("servo_fault", "servo_timeout"):
        code, level, text, args = coded_event({"t": 2.5, "kind": kind, "joint": "wrist"})
        assert (code, level, text, args) == (f"jtc.{kind}", ERROR, f"{kind.replace('_', ' ')} on wrist",
                                             {"joint": "wrist", "t_s": 2.5})
    assert coded_event({"t": 1.0, "kind": "blocked", "joint": "j"})[1] == WARNING
    assert coded_event({"t": 1.0, "kind": "contact", "joint": "j"})[1] == WARNING


def test_an_outcome_carries_its_name_code_and_time():
    code, level, text, args = coded_event({"t": 4.0, "kind": "outcome", "joint": "", "code": -7, "name": "servo fault"})
    assert (code, level, text) == ("jtc.outcome", ERROR, "JTC servo fault")
    assert args == {"result": "servo fault", "result_code": -7, "t_s": 4.0}


def test_a_non_finite_tick_time_is_left_out_so_the_hosts_emit_cannot_raise():
    for bad in (float("nan"), float("inf")):
        assert "t_s" not in coded_event({"t": bad, "kind": "collision", "joint": "j"})[3]
        assert "t_s" not in coded_event({"t": bad, "kind": "outcome", "joint": "", "code": 1, "name": "goal met"})[3]


def test_the_collision_is_emitted_before_its_outcome_so_the_dump_reason_names_it():
    run = ramp_run(residual_jump_at=0.3)
    monitor = JtcMonitor(JtcConfig(), run.joint_names)
    emitted, seen = [], 0
    for tick in run.ticks:
        monitor.step(tick)
        seen = emit_new_events(monitor, seen, lambda *event: emitted.append(event))
    codes = [code for code, *_ in emitted]
    assert "jtc.outcome" in codes and codes.index("jtc.collision") < codes.index("jtc.outcome")
    # and when a host calls late with both pending, the same order holds
    late, again = [], JtcMonitor(JtcConfig(), run.joint_names)
    for tick in run.ticks:
        again.step(tick)
    emit_new_events(again, 0, lambda *event: late.append(event))
    late_codes = [code for code, *_ in late]
    assert late_codes.index("jtc.collision") < late_codes.index("jtc.outcome")
