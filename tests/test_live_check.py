"""``Check`` (PEP 0003): any module-level function of a window as a check (ROS FunctionDiagnosticTask)."""

from __future__ import annotations

import dataclasses
import json

import numpy as np
import pytest

pytest.importorskip("robot_msgs")

from robot_msgs.control import ServoState  # noqa: E402
from robot_msgs.std import Header  # noqa: E402

from robot_diagnostics import Limits  # noqa: E402
from robot_diagnostics.live import (Check, Diagnostics, Judged, ServoDiagnostics, Window, diagnose, initial_state,  # noqa: E402
                                    observe, record, results)


def spread(window: Window) -> float:
    numbers = window.numbers()
    return max(numbers) - min(numbers)


def level_of_queue(window: Window):
    worst = max(window.values)
    if worst > 100:
        return "error", "QueueFull", f"queue at {worst}"
    if worst > 50:
        return ("warn", f"queue at {worst}")
    return "ok", f"queue at {worst}"


def boom(window: Window):
    raise RuntimeError("sensor table missing")


def all_positive(window: Window) -> bool:
    return all(v > 0 for v in window.numbers())


def nothing(window: Window):
    return None


def wrong(window: Window):
    return object()


def full(window: Window) -> Judged:
    return Judged("warn", 3.0, "count", "custom", Limits(), "Mine", "my own judgement")


def always_ok(window: Window):
    return "ok", "no data needed"


def vector_norm(window: Window) -> float:
    return max(float(np.linalg.norm(v)) for v in window.values)


@dataclasses.dataclass(frozen=True)
class NodeDiagnostics(Diagnostics):
    heartbeat: None = None
    jitter: Check | None = Check(fn=spread, unit="s", limits=Limits(warn_high=0.005, error_high=0.02), title="jitter")
    queue: Check | None = Check(fn=level_of_queue)


def by_task(items):
    return {item.subject.rsplit(".", 1)[-1]: item for item in items[1:]}


def feed(spec, task, values, period=0.1, state=None):
    state = initial_state(spec) if state is None else state
    for i, value in enumerate(values):
        state = record(spec, state, task, value, i * period)
    return state, (len(values) - 1) * period


def test_a_number_from_the_function_is_judged_against_limits():
    spec = NodeDiagnostics()
    state, t = feed(spec, "jitter", [0.010, 0.012, 0.011, 0.025])
    out = by_task(results(spec, state, t))["jitter"]
    assert out.verdict == "warn" and out.value == pytest.approx(0.015) and out.code == "Jitter.AboveWarnLimit"
    assert "tests.test_live_check.spread" in out.message or "test_live_check.spread" in out.message


def test_a_level_tuple_sets_the_verdict_code_and_message():
    spec = NodeDiagnostics()
    state, t = feed(spec, "queue", [10, 60])
    assert by_task(results(spec, state, t))["queue"].verdict == "warn"
    state, t = feed(spec, "queue", [10, 120])
    out = by_task(results(spec, state, t))["queue"]
    assert out.verdict == "fail" and out.code == "Queue.QueueFull" and out.message == "queue at 120"
    state, t = feed(spec, "queue", [10])
    assert by_task(results(spec, state, t))["queue"].verdict == "pass"


def test_bool_none_judged_and_bad_returns():
    cases = {all_positive: ("fail", "False"), nothing: ("not_run", "NoVerdict"), wrong: ("not_run", "BadReturn"),
             boom: ("not_run", "Raised"), full: ("warn", "Mine")}
    for fn, (verdict, code) in cases.items():
        spec = dataclasses.replace(NodeDiagnostics(), queue=Check(fn=fn))
        state, t = feed(spec, "queue", [1.0, -1.0])
        out = by_task(results(spec, state, t))["queue"]
        assert (out.verdict, out.code) == (verdict, f"Queue.{code}"), fn.__name__


def test_a_raising_function_never_takes_the_publish_down():
    spec = dataclasses.replace(NodeDiagnostics(), queue=Check(fn=boom))
    state, t = feed(spec, "queue", [1.0])
    records = diagnose(spec, state, t, path="node")
    assert records[0].level == "warn" and "sensor table missing" in records[-1].message


def test_the_window_drops_old_samples_and_is_bounded():
    check = Check(fn=spread, window_s=1.0, max_samples=5)
    state = check.start()
    for i in range(30):
        state = check.step(state, float(i), i * 0.1)
    window = check.window(state, 2.9)
    assert len(state) <= 5 and window.values == (25.0, 26.0, 27.0, 28.0, 29.0)
    assert window.latest == 29.0 and window.age == pytest.approx(0.0)
    assert check.window(state, 10.0).values == ()


def test_an_empty_window_is_not_run_unless_the_check_needs_no_samples():
    spec = NodeDiagnostics()
    assert by_task(results(spec, initial_state(spec), 0.0))["jitter"].code == "Jitter.NoSamples"
    spec = dataclasses.replace(spec, queue=Check(fn=always_ok, needs_samples=False))
    assert by_task(results(spec, initial_state(spec), 0.0))["queue"].verdict == "pass"


def test_a_check_stays_plain_data_and_converts_numpy():
    spec = dataclasses.replace(NodeDiagnostics(), queue=Check(fn=vector_norm, limits=Limits(warn_high=2.0)))
    state, t = feed(spec, "queue", [np.array([1.0, 2.0]), np.float64(0.5)])
    assert json.loads(json.dumps(state)) == state
    assert by_task(results(spec, state, t))["queue"].verdict == "warn"


def test_a_check_with_a_source_is_fed_by_observe():
    spec = dataclasses.replace(ServoDiagnostics(), voltage=Check(source="voltage", fn=spread, unit="V",
                                                                limits=Limits(warn_high=1.0)))
    state = initial_state(spec)
    for i, volts in enumerate([24.0, 24.2, 22.5]):
        reading = ServoState(name=("j1",), position=np.zeros(1), voltage=np.array([volts]), header=Header(stamp=i * 0.1))
        state = observe(spec, state, reading, i * 0.1)
    assert by_task(results(spec, state, 0.2))["voltage"].verdict == "warn"


def test_only_module_level_functions_so_specs_compare_equal():
    with pytest.raises(ValueError):
        Check(fn=lambda window: True)

    def local(window):
        return True

    with pytest.raises(ValueError):
        Check(fn=local)
    with pytest.raises(TypeError):
        Check()
    assert NodeDiagnostics() == NodeDiagnostics() and hash(NodeDiagnostics()) == hash(NodeDiagnostics())


def test_a_check_gates_the_rollup_by_default():
    spec = NodeDiagnostics()
    state, t = feed(spec, "queue", [200])
    state, _ = feed(spec, "jitter", [0.01, 0.011], state=state)
    rollup = results(spec, state, t)[0]
    assert rollup.verdict == "fail" and rollup.code == "Queue.QueueFull"
