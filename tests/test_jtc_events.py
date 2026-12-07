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
