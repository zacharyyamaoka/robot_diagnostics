"""``record`` (PEP 0003): log one value into one named task from any code path, sharing the state ``observe`` steps."""

from __future__ import annotations

import dataclasses
import json
import time

import numpy as np
import pytest

pytest.importorskip("robot_msgs")

from robot_msgs.control import ServoState  # noqa: E402
from robot_msgs.std import Header  # noqa: E402

from robot_diagnostics import Limits  # noqa: E402
from robot_diagnostics.live import (BoxChart, Diagnostics, Rate, ServoDiagnostics, diagnose, initial_state, observe,  # noqa: E402
                                    record, recorded, results, source_name)


def servo(t: float, temperature: float = 40.0) -> ServoState:
    return ServoState(name=("j1",), position=np.zeros(1), velocity=np.zeros(1), effort=np.zeros(1),
                      temperature=np.array([temperature]), voltage=np.array([24.0]), fault=np.array([0]), header=Header(stamp=t))


@dataclasses.dataclass(frozen=True)
class CallbackDiagnostics(Diagnostics):
    heartbeat: None = None
    callback_rate: Rate | None = Rate(source=recorded, limits=Limits.at_least(5.0, warn=9.0), limits_from="his",
                                      title="callback rate")
    latency: BoxChart | None = BoxChart(source=recorded, unit="s", max=Limits.at_most(0.05, warn=0.02), limits_from="his")


def by_task(items):
    return {item.subject.rsplit(".", 1)[-1]: item for item in items[1:]}


def test_record_is_the_pure_tick_of_a_frequency_status():
    spec = CallbackDiagnostics()
    state = initial_state(spec)
    for i in range(50):  # a callback at 10 Hz that logs its stamp and how long it took
        t = i * 0.1
        state = record(spec, state, "callback_rate", t, t)
        state = record(spec, state, "latency", 0.01, t)
    out = by_task(results(spec, state, 4.9))
    assert out["callback_rate"].verdict == "pass" and out["callback_rate"].value == pytest.approx(10.0)
    assert out["latency"].verdict == "pass" and out["latency"].value == pytest.approx(0.01)
    assert results(spec, state, 4.9)[0].verdict == "pass"


def test_record_never_mutates_the_state_it_is_given_and_stays_plain_data():
    spec = CallbackDiagnostics()
    state = initial_state(spec)
    before = json.dumps(state)
    after = record(spec, state, "latency", 0.03, 1.0)
    assert json.dumps(state) == before and after is not state
    assert json.loads(json.dumps(after)) == after


def test_record_and_observe_share_one_task_state():
    spec = ServoDiagnostics()
    mixed = initial_state(spec)
    observed = initial_state(spec)
    for i in range(10):
        t = i * 0.02
        mixed = observe(spec, mixed, servo(t), t)
        observed = observe(spec, observed, servo(t), t)
    mixed = record(spec, mixed, "temperature", 80.0, 0.2)  # a hot sample from another code path
    observed = observe(spec, observed, servo(0.2, temperature=80.0), 0.2)
    assert mixed["metrics"]["temperature"] == observed["metrics"]["temperature"]
    assert by_task(results(spec, mixed, 0.2))["temperature"].verdict == "fail"


def test_observe_leaves_a_recorded_task_alone():
    spec = dataclasses.replace(ServoDiagnostics(), rate=Rate(source=recorded, limits=Limits.at_least(5.0), limits_from="his"))
    state = initial_state(spec)
    for i in range(20):
        state = observe(spec, state, servo(i * 0.02), i * 0.02)
    assert state["metrics"]["rate"] == spec.rate.start()
    assert source_name(recorded) == "recorded"


def test_a_recorded_task_nothing_was_recorded_into_warns_never_not_applicable():
    spec = CallbackDiagnostics()
    state = record(spec, initial_state(spec), "latency", 0.01, 0.0)
    rollup, *members = results(spec, state, 0.0)
    assert by_task([rollup, *members])["callback_rate"].verdict == "not_run"
    assert "NotApplicable" not in by_task([rollup, *members])["callback_rate"].code
    assert rollup.verdict == "warn"


def test_record_names_the_tasks_when_the_name_is_wrong():
    spec = CallbackDiagnostics()
    with pytest.raises(KeyError, match="callback_rate"):
        record(spec, initial_state(spec), "callbak_rate", 1.0, 1.0)


def test_a_none_value_is_no_sample():
    spec = CallbackDiagnostics()
    state = initial_state(spec)
    assert record(spec, state, "latency", None, 1.0)["metrics"] == state["metrics"]


def test_record_feeds_diagnose_records():
    spec = CallbackDiagnostics()
    state = initial_state(spec)
    for i in range(30):
        state = record(spec, state, "callback_rate", i * 0.5, i * 0.5)  # 2 Hz: below the 5 Hz error bound
    records = diagnose(spec, state, 14.5, path="node")
    assert records[0].level == "error" and records[0].code == "CallbackRate.BelowErrorLimit"


def test_record_costs_microseconds():
    spec = ServoDiagnostics()
    state = initial_state(spec)
    count = 5000
    start = time.perf_counter()
    for i in range(count):
        state = record(spec, state, "temperature", 40.0, i * 0.001)
    per_call = (time.perf_counter() - start) / count
    # WHY 50 us: one task's step plus a dict copy (~2 us here); 10x+ headroom for a busy runner
    assert per_call < 50e-6, f"{per_call * 1e6:.1f} us per record"
