"""Several dx ticks (PEP 0003): a task's ``tick`` names its group; ``diagnose(..., tick=)`` judges that group only."""

from __future__ import annotations

import dataclasses

import numpy as np
import pytest

pytest.importorskip("robot_msgs")

from robot_msgs.control import ServoState  # noqa: E402
from robot_msgs.std import Header  # noqa: E402

from robot_diagnostics import Limits  # noqa: E402
from robot_diagnostics.live import (DEFAULT_TICK, BoxChart, Rate, ServoDiagnostics, diagnose, initial_state, observe,  # noqa: E402
                                    replay, results, tick_of, ticks)


def servo(t: float, temperature: float = 40.0) -> ServoState:
    return ServoState(name=("j1",), position=np.zeros(1), velocity=np.zeros(1), effort=np.zeros(1),
                      temperature=np.array([temperature]), voltage=np.array([24.0]), fault=np.array([0]), header=Header(stamp=t))


@dataclasses.dataclass(frozen=True)
class TwoTickServo(ServoDiagnostics):
    rate: Rate | None = dataclasses.replace(ServoDiagnostics().rate, tick="fast")
    temperature: BoxChart | None = dataclasses.replace(ServoDiagnostics().temperature, tick="slow")


def run(spec, seconds=5.0, hz=50.0, temperature=40.0):
    state = initial_state(spec)
    t = 0.0
    for i in range(int(seconds * hz)):
        t = i / hz
        state = observe(spec, state, servo(t, temperature), t)
    return state, t


def test_every_task_is_in_the_default_tick_unless_it_says_otherwise():
    spec = ServoDiagnostics()
    assert ticks(spec) == (DEFAULT_TICK,) == ("dx",)
    assert ticks(TwoTickServo()) == ("dx", "fast", "slow")


def test_a_tick_judges_its_own_tasks_and_rolls_up_over_them_alone():
    spec = TwoTickServo()
    state, t = run(spec, temperature=75.0)  # hot: the slow group fails, the fast one is fine
    fast = results(spec, state, t, "j1", tick="fast")
    slow = results(spec, state, t, "j1", tick="slow")
    assert [r.subject for r in fast] == ["j1", "j1.rate"] and fast[0].verdict == "pass"
    assert [r.subject for r in slow] == ["j1", "j1.temperature"] and slow[0].verdict == "fail"
    assert "(fast tick)" in fast[0].title and "(slow tick)" in slow[0].title


def test_no_tick_keeps_todays_behaviour_every_task():
    spec = TwoTickServo()
    state, t = run(spec)
    every = results(spec, state, t, "j1")
    assert [r.subject.rsplit(".", 1)[-1] for r in every[1:]] == [name for name, _ in spec.tasks()]
    plain = ServoDiagnostics()
    plain_state, _ = run(plain)
    assert results(plain, plain_state, t, "j1") == results(plain, plain_state, t, "j1", tick=None)
    # the default group of a standard spec is every task: the same records, only the rollup's title names the tick
    with_tick = diagnose(plain, plain_state, t, "j1", tick="dx")
    without = diagnose(plain, plain_state, t, "j1")
    assert [(r.level, r.code) for r in with_tick] == [(r.level, r.code) for r in without]


def test_a_tick_the_spec_does_not_have_is_refused():
    spec = TwoTickServo()
    state, t = run(spec, seconds=0.1)
    with pytest.raises(ValueError, match="fats"):
        results(spec, state, t, tick="fats")


def test_a_custom_kind_without_a_tick_field_is_in_the_default_tick():
    class Bare:
        source = "temperature"
    assert tick_of(Bare()) == DEFAULT_TICK


def test_an_empty_tick_name_is_refused():
    with pytest.raises(ValueError):
        BoxChart(source="temperature", tick="")


def test_replay_runs_each_tick_on_its_own_rate_in_one_pass():
    spec = TwoTickServo()
    readings = (servo(i / 50.0) for i in range(500))  # a generator: it can be read only once
    out = replay(spec, readings, path="j1", dx_hz={"fast": 10.0, "slow": 0.5})
    assert set(out) == {"fast", "slow"}
    assert len(out["fast"]) == 100 and len(out["slow"]) == 5
    assert all([r.subject for r in rs] == ["j1", "j1.rate"] for _, rs in out["fast"])


def test_replay_with_one_tick_matches_live_diagnose_on_that_tick():
    spec = TwoTickServo()
    readings = [servo(i / 50.0, 40.0 + i / 10.0) for i in range(300)]
    ticked = replay(spec, readings, path="j1", dx_hz=1.0, tick="slow")
    last_t, last = ticked[-1]
    state = initial_state(spec)
    for reading in readings:
        if reading.header.stamp > last_t:
            break
        state = observe(spec, state, reading, reading.header.stamp)
    assert len(ticked) == 6 and last_t == pytest.approx(5.0)
    assert last == results(spec, state, last_t, "j1", tick="slow")
    assert all(len(rs) == 2 for _, rs in ticked)


def test_replay_refuses_a_rate_map_and_a_tick_together():
    with pytest.raises(ValueError):
        replay(TwoTickServo(), [servo(0.0)], dx_hz={"fast": 1.0}, tick="fast")
    with pytest.raises(ValueError, match="nope"):
        replay(TwoTickServo(), [servo(0.0)], dx_hz={"nope": 1.0})


def test_changing_a_tasks_tick_is_a_replace():
    spec = dataclasses.replace(ServoDiagnostics(), heartbeat=dataclasses.replace(ServoDiagnostics().heartbeat, tick="fast"))
    assert ticks(spec) == ("fast", "dx") and spec.heartbeat.limits == ServoDiagnostics().heartbeat.limits
    assert Limits  # noqa: the limits are untouched by a tick change
