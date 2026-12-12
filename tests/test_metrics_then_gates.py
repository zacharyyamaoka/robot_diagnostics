"""PEP 0004: metrics (robot_metrics stats bound to a source) updated from anywhere, computed when you publish, judged by gates.

One test per promise of the PEP's decision list; the pre-0.3.0 shapes keep their own tests (test_live*.py).
"""

from __future__ import annotations

import asyncio
import dataclasses
import json
import threading

import numpy as np
import pytest

pytest.importorskip("robot_msgs")

from robot_metrics import stats  # noqa: E402
from robot_msgs.control import ServoState  # noqa: E402
from robot_msgs.std import Header  # noqa: E402

from robot_diagnostics import Limits, Thresholds  # noqa: E402
from robot_diagnostics.live import (SCHEMA, BoxChart, Counter, Diagnostics, Flags, Gate, Gates, LiveDiagnostics, Rate,  # noqa: E402
                                    ServoDiagnostics, Trend, Value, agent, at_least, at_most, band, compute, diagnose,
                                    initial_state, judge, levels, merge_states, observe, only, proposed, record, recorded,
                                    results, shown, update, update_metric)


def servo(t: float, temperature: float = 40.0, fault: int = 0) -> ServoState:
    return ServoState(name=("j1",), position=np.zeros(1), velocity=np.zeros(1), effort=np.zeros(1),
                      temperature=np.array([temperature]), voltage=np.array([24.0]), fault=np.array([fault]),
                      header=Header(stamp=t))


def by_name(items):
    return {item.subject.rsplit(".", 1)[-1]: item for item in items[1:]}


def hot_check(result):
    """A custom judge: any function of the metric's computed result, module-level."""
    if not result.ok:
        return None
    return ("error", "TooHot", f"p95 {result['p95']:.1f}") if result["p95"] > 50.0 else ("ok", "fine")


@dataclasses.dataclass(frozen=True)
class Bench(Diagnostics):
    """A spec in the new shape: metrics are the fields, the gates one block."""

    heartbeat: None = None
    temperature: BoxChart | None = BoxChart(source="temperature", unit="Cel")
    drift: Trend | None = Trend(source="temperature", unit="Cel")
    latency: BoxChart | None = BoxChart(source=recorded, unit="s")
    gates: Gates = Gates({
        "temperature.max": at_most(70.0, warn=60.0),
        "latency.p95": at_most(0.05, warn=0.02),
    })


# ---------------------------------------------------------------------------------------------------- thresholds and judges


def test_thresholds_is_the_new_name_and_limits_still_works():
    assert Limits is Thresholds and Limits.at_most(70.0, warn=60.0) == at_most(70.0, warn=60.0)
    assert at_most(warn=0.06) == Thresholds(warn_high=0.06) and at_least(warn=50.0) == Thresholds(warn_low=50.0)
    assert band(30.0, 45.0, warn_low=32.0) == Thresholds(error_low=30.0, warn_low=32.0, error_high=45.0)


def test_gates_block_is_frozen_ordered_and_tuned_with_or():
    gates = Gates({"temperature.max": at_most(70.0), "rate": proposed(at_least(25.0))}, owner="his code")
    assert gates.keys() == ["temperature.max", "rate"] and gates.get("rate").owner == "proposed"
    assert gates.get("temperature.max").owner == "his code"
    tuned = gates | {"temperature.max": at_most(80.0), "rate": None, "fault": only(0)}
    assert tuned.keys() == ["temperature.max", "fault"] and tuned.get("temperature.max").judge == at_most(80.0)
    assert gates == Gates({"temperature.max": at_most(70.0), "rate": proposed(at_least(25.0))}, owner="his code")
    assert hash(gates) == hash(Gates(gates.items)) and not callable(gates)
    with pytest.raises(AttributeError):
        gates.items = ()
    import copy
    import pickle

    assert copy.deepcopy(gates) == gates == pickle.loads(pickle.dumps(gates)) and copy.copy(ServoDiagnostics()) == ServoDiagnostics()
    with pytest.raises(ValueError):
        Gates({"a.b.c": at_most(1.0)})
    with pytest.raises(ValueError):
        Gate(at_most(1.0), owner="somebody")


def test_a_custom_judge_must_be_a_module_level_function():
    assert Gate(hot_check).judge is hot_check
    with pytest.raises(ValueError):
        Gate(lambda result: True)
    with pytest.raises(TypeError):
        Gate(42)


# ---------------------------------------------------------------------------------------------------- metrics, then gates


def run(spec, temperatures, period=0.02):
    state, t = initial_state(spec), 0.0
    for i, temperature in enumerate(temperatures):
        t = i * period
        state = update(spec, state, servo(t, temperature), t)
    return state, t


def test_a_metric_without_a_gate_is_tracked_shown_and_never_rolled_up():
    spec = Bench()
    state, t = run(spec, [40.0 + i * 0.1 for i in range(100)])
    state = update_metric(spec, state, "latency", 0.01, t)
    records = by_name(judge(spec, state, t, "bench"))
    assert records["drift"].verdict == "pass" and records["drift"].value == pytest.approx(5.0)  # 0.1 Cel per 0.02 s
    assert records["drift"].unit == "Cel/s"
    assert "drift" not in judge(spec, state, t, "bench")[0].message  # not one of the checks the rollup counts
    hot = dataclasses.replace(spec, drift=Trend(source="temperature", unit="Cel"))
    assert judge(hot, state, t)[0].verdict == "pass"


def test_compute_gives_the_numbers_and_judge_reuses_them():
    spec = Bench()
    state, t = run(spec, [40.0, 50.0, 65.0])
    computed = compute(spec, state, t)
    assert isinstance(computed["temperature"], stats.StatResult) and computed["temperature"]["max"] == 65.0
    assert computed["latency"].reason == "NoSamples"
    assert judge(spec, state, t, computed=computed) == judge(spec, state, t) == results(spec, state, t)
    temperature = by_name(judge(spec, state, t))["temperature"]
    assert (temperature.verdict, temperature.code) == ("warn", "Temperature.MaxAboveWarnLimit")


def test_a_gate_reads_any_reading_of_a_metric():
    spec = Bench()
    state = initial_state(spec)
    for i in range(100):  # 10 Hz callback: mostly 10 ms, 2 % at 30 ms (under the 5 % a p95 ignores)
        state = update_metric(spec, state, "latency", 0.03 if i % 50 == 0 else 0.01, i * 0.1)
    latency = by_name(judge(spec, state, 9.9))["latency"]
    assert latency.verdict == "pass" and latency.value == 0.03, latency.message  # the max is slow, the gate reads p95
    for i in range(10):  # now 12 % are slow: the tail reaches p95
        state = update_metric(spec, state, "latency", 0.03, 9.9 + i * 0.001)
    out = by_name(judge(spec, state, 9.91))["latency"]
    assert out.verdict == "warn" and out.code == "Latency.P95AboveWarnLimit" and "p95 0.03 s out of" in out.message


def test_a_gate_on_a_reading_the_metric_does_not_compute_is_not_run():
    spec = Bench().with_gates({"temperature.p99": at_most(1.0)})
    state, t = run(spec, [40.0] * 5)
    out = by_name(judge(spec, state, t))["temperature"]
    assert out.verdict == "not_run" and out.code == "Temperature.NoP99"


def test_a_stock_part_changes_only_its_gates():
    spec = ServoDiagnostics()
    state, t = run(spec, [65.0] * 50)
    assert judge(spec, state, t, "j1")[0].verdict == "warn"
    cooler = spec.with_gates({"temperature.max": at_most(90.0, warn=80.0), "temperature.mean": None})
    assert cooler.temperature == spec.temperature  # the metric is untouched
    assert judge(cooler, state, t, "j1")[0].verdict == "pass"


def test_flags_judged_by_a_code_table_gate():
    spec = ServoDiagnostics().with_gates({"fault": levels(error=((32, 50),), warn=((96, 105),), unlisted="warn")})
    state = update(spec, initial_state(spec), servo(0.0, fault=100), 0.0)
    out = by_name(judge(spec, state, 0.0, "j1"))["fault"]
    assert (out.verdict, out.code) == ("warn", "ServoFault.100")
    state = update(spec, state, servo(0.02, fault=33), 0.02)
    assert judge(spec, state, 0.02, "j1")[0].code == "ServoFault.33"


def test_a_custom_judge_function_sees_the_computed_result():
    spec = Bench().with_gates({"temperature": hot_check})
    state, t = run(spec, [40.0] * 50)
    assert by_name(judge(spec, state, t))["temperature"].verdict == "pass"
    state, t = run(spec, [55.0] * 50)
    out = by_name(judge(spec, state, t))["temperature"]
    assert (out.verdict, out.code, out.message) == ("fail", "Temperature.TooHot", "p95 55.0")


def test_who_set_a_gate_decides_whether_it_fails_warns_or_stays_out_of_the_rollup():
    spec = Bench()
    state, t = run(spec, [80.0] * 5)
    assert judge(spec, state, t)[0].verdict == "fail"
    as_agent = spec.with_gates({"temperature.max": agent(at_most(70.0))})
    out = by_name(judge(as_agent, state, t))["temperature"]
    assert (out.verdict, out.code) == ("warn", "Temperature.ProposedMaxAboveErrorLimit") and "never fails" in out.message
    only_shown = spec.with_gates({"temperature.max": shown(at_most(70.0))})
    assert by_name(judge(only_shown, state, t))["temperature"].verdict == "fail"
    assert "temperature" not in judge(only_shown, state, t)[0].message


def test_an_inline_threshold_overrides_the_block_and_inherits_its_owner():
    spec = ServoDiagnostics()
    inline = dataclasses.replace(spec, temperature=dataclasses.replace(spec.temperature, max=Limits.at_most(25.0)))
    state, t = run(inline, [30.0] * 5)
    rollup = judge(inline, state, t, "j1")[0]
    assert (rollup.verdict, rollup.code) == ("fail", "Temperature.MaxAboveErrorLimit"), "his code, as the block gate it replaced"
    mine = dataclasses.replace(spec, temperature=dataclasses.replace(spec.temperature, max=Limits.at_most(25.0),
                                                                     limits_from="proposed"))
    assert judge(mine, run(mine, [30.0] * 5)[0], t, "j1")[0].verdict == "warn"


# ---------------------------------------------------------------------------------------------------- the verbs and the state


def test_update_and_update_metric_are_observe_and_record():
    spec = ServoDiagnostics()
    assert observe is update and record is update_metric
    a = update_metric(spec, update(spec, initial_state(spec), servo(0.0), 0.0), "temperature", 80.0, 0.01)
    assert a["schema"] == SCHEMA == "dx-state/2" and json.loads(json.dumps(a)) == a
    assert compute(spec, a, 0.01)["temperature"]["max"] == 80.0


def test_an_old_dx_state_starts_every_metric_again():
    spec = ServoDiagnostics()
    old = {"schema": "dx-state/1", "readings": 3, "t": 0.1, "tasks": {"temperature": [[0, 1, 40.0, 0.0, 40.0, 40.0]]}, "seen": []}
    state = update(spec, old, servo(0.2), 0.2)
    assert state["schema"] == SCHEMA and compute(spec, state, 0.2)["temperature"].n == 1


def test_two_producers_merge_at_compute():
    spec = Bench()
    reader = run(spec, [40.0] * 50)[0]
    callbacks = initial_state(spec)
    for i in range(50):
        callbacks = update_metric(spec, callbacks, "latency", 0.01, i * 0.02)
    merged = merge_states(spec, reader, callbacks)
    computed = compute(spec, merged, 0.98)
    assert computed["temperature"].n == 50 and computed["latency"].n == 50
    assert judge(spec, merged, 0.98)[0].verdict == "pass"


def test_live_diagnostics_holds_the_state_and_takes_updates_from_threads():
    spec = Bench()
    holders = [LiveDiagnostics(spec) for _ in range(2)]

    def callback(holder, offset):
        for i in range(500):
            holder.update_metric("latency", 0.001 * (1 + offset), i * 0.01)

    threads = [threading.Thread(target=callback, args=(holder, k)) for k, holder in enumerate(holders)]
    [thread.start() for thread in threads]
    [thread.join() for thread in threads]
    together = holders[0].merged(holders[1])
    assert together.compute(4.99)["latency"].n == 1000
    shared = LiveDiagnostics(spec, lock=True)
    threads = [threading.Thread(target=lambda: [shared.update(servo(i * 0.01), i * 0.01) for i in range(300)]) for _ in range(3)]
    [thread.start() for thread in threads]
    [thread.join() for thread in threads]
    assert shared.state["readings"] == 900 and shared.diagnose(2.99, "bench")[0].path == "bench"


def test_asyncio_producers_each_update_their_own_state():
    spec = Bench()

    async def produce(name, value, n):
        state = initial_state(spec)
        for i in range(n):
            state = update_metric(spec, state, name, value, i * 0.01)
            await asyncio.sleep(0)
        return state

    async def main():
        return await asyncio.gather(produce("latency", 0.01, 100), produce("temperature", 41.0, 100))

    merged = merge_states(spec, *asyncio.run(main()))
    out = compute(spec, merged, 0.99)
    assert out["latency"].n == 100 and out["temperature"]["max"] == 41.0


def test_diagnose_publishes_the_same_records():
    spec = ServoDiagnostics()
    state, t = run(spec, [40.0] * 50)
    records = diagnose(spec, state, t, path="j1")
    assert [r.path for r in records[1:]] == [f"j1.{name}" for name, _ in spec.metrics()]
    assert [name for name, _ in spec.metrics()] == [name for name, _ in spec.tasks()]


# ---------------------------------------------------------------------------------------------------- testing with them


def judge_run(spec, values, stamps, field):
    """What a test does: fold a whole simulated run into one metric (window_s=None) and judge it by the spec's gates."""
    metric = dataclasses.replace(getattr(spec, field), window_s=None)
    spec = dataclasses.replace(spec, **{field: metric})
    state = initial_state(spec)
    for value, stamp in zip(values, stamps):
        state = update_metric(spec, state, field, value, stamp)
    return by_name(judge(spec, state, stamps[-1]))[field]


def test_metrics_and_gates_as_assertions_over_a_simulated_run():
    t = np.arange(0.0, 60.0, 0.02)                     # a minute of a simulated servo at 50 Hz: longer than any live window
    warm = 35.0 + 20.0 * (1.0 - np.exp(-t / 30.0))     # first-order heating towards 55 Cel
    out = judge_run(ServoDiagnostics(), warm, t, "temperature")
    assert out.verdict == "pass" and out.value < 60.0, out.message
    hotter = judge_run(ServoDiagnostics(), warm + 10.0, t, "temperature")
    assert hotter.verdict == "warn" and hotter.code == "Temperature.MaxAboveWarnLimit"


def test_value_counter_rate_and_flags_keep_their_old_inline_shapes():
    assert Value(source="x", limits=Limits.at_most(1.0)).inline_gates() == [(None, Limits.at_most(1.0))]
    assert Rate(max_gap=Limits(warn_high=0.1)).inline_gates() == [("max_gap", Limits(warn_high=0.1))]
    assert Counter(source="x").inline_gates() == [] and Flags(source="x").inline_gates() == []
    assert Flags(source="x", error=(3,)).inline_gates()[0][1].error == (3,)
