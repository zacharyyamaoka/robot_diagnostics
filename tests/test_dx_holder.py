"""robot-diagnostics 0.5.0 (PEP 0005): a spec is a robot_metrics ``Metrics`` holder plus gates. It holds its own state
(``dx.update(reading)``, ``dx.temperature.update(v, now)``, ``dx.get_state()`` / ``set_state``), computes a recorded run in one
call (``ServoDiagnostics()(readings)``), and gives exactly what the pure functions give."""

from __future__ import annotations

import dataclasses
import json

import numpy as np
import pytest
from robot_metrics import Metrics
from robot_msgs.control import ServoState
from robot_msgs.std import Header

from robot_diagnostics import ServoDiagnostics, diagnose, initial_state, update
from robot_diagnostics.live import Gates, LiveDiagnostics, at_most, compute, merge_states


def readings(n: int = 300, start: float = 0.0, hot: float = 0.05):
    return [ServoState(header=Header(stamp=start + 0.02 * i), name=("j1",), position=np.zeros(1),
                       temperature=np.array([45.0 + hot * i]), voltage=np.array([36.0]), fault=np.array([0])) for i in range(n)]


def test_a_spec_is_a_metrics_holder_and_never_shares_state():
    one, two = ServoDiagnostics(), ServoDiagnostics()
    assert isinstance(one, Metrics) and one == two and one.temperature is not two.temperature
    for reading in readings(50):
        one.update(reading)
    assert one.compute()["temperature"].n == 50 and two.compute(1.0)["temperature"].n == 0


def test_the_methods_give_exactly_what_the_pure_functions_give():
    spec, dx = ServoDiagnostics(), ServoDiagnostics()
    state = initial_state(spec)
    for reading in readings():
        state = update(spec, state, reading, reading.header.stamp)
        dx.update(reading)
    now = readings()[-1].header.stamp
    assert dx.get_state() == json.loads(json.dumps(state))
    assert [(r.level, r.code, r.message) for r in dx.diagnose(path="cell.j1")] == \
        [(r.level, r.code, r.message) for r in diagnose(spec, state, now, path="cell.j1")]
    assert dx.compute()["temperature"].max == compute(spec, state, now)["temperature"].max


def test_state_moves_as_plain_data_and_one_metric_updates_from_anywhere():
    dx = ServoDiagnostics()
    for reading in readings(100):
        dx.update(reading)
    snapshot = json.loads(json.dumps(dx.get_state()))          # a like_keras component's State
    restored = ServoDiagnostics()
    restored.set_state(snapshot)
    assert restored.compute()["rate"].value == pytest.approx(50.0)
    restored.temperature.update(71.2, 2.0)
    assert restored.compute()["temperature"].max == 71.2
    assert restored.diagnose(path="cell.j1")[0].level == "error"   # his 70 Cel gate


def test_offline_in_one_call_leaves_the_spec_untouched():
    dx = ServoDiagnostics()
    recorded = readings()
    offline = dx(recorded)
    assert dx.compute(0.0)["temperature"].n == 0
    for reading in recorded:
        dx.update(reading)
    online = dx.compute()
    assert {name: result.value for name, result in offline.items()} == {name: r.value for name, r in online.items()}


def test_two_producers_merge():
    a, b = ServoDiagnostics(), ServoDiagnostics()
    for reading in readings(50):
        a.update(reading)
    for reading in readings(50, start=1.0):
        b.update(reading)
    expected = merge_states(a, a.get_state(), b.get_state())
    a.merge(b)
    assert a.get_state()["metrics"] == expected["metrics"] and a.compute()["temperature"].n == 100


def test_a_stock_part_overrides_only_its_gates():
    @dataclasses.dataclass(frozen=True)
    class HotServoDiagnostics(ServoDiagnostics):
        gates: Gates = ServoDiagnostics.gates | {"temperature.max": at_most(90.0, warn=80.0),
                                                 "temperature.mean": at_most(85.0, warn=75.0)}

    dx = HotServoDiagnostics()
    for reading in readings(300, hot=0.1):          # up to 74.9 Cel: over his 70, under the part's 90
        dx.update(reading)
    stock = ServoDiagnostics()
    for reading in readings(300, hot=0.1):
        stock.update(reading)
    by_path = lambda records: {r.path: r.level for r in records}  # noqa: E731
    assert by_path(stock.diagnose(path="j1"))["j1.temperature"] == "error"
    assert by_path(dx.diagnose(path="j1"))["j1.temperature"] == "ok"


def test_live_diagnostics_still_works_warned():
    with pytest.warns(DeprecationWarning):
        holder = LiveDiagnostics(ServoDiagnostics())
    holder.update(readings(1)[0], 0.0)
    assert holder.compute(0.0)["temperature"].n == 1
