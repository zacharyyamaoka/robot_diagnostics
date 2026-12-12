"""Offline scorecards (``robot_diagnostics.scorecard``, 0.4.0): robot_metrics' gates, moved here and judged with ``Thresholds``.

Zach, 2026-12-12: "OK your seam is reasonable ... for diagnostics now we are adding in much more around here, like being able to
set standard thresholds". The behaviour is robot_metrics 0.2.0's ``Objective`` / ``Gate`` / ``highest_passing`` /
``pendulum_gates``, kept (the round-8 gate counts below were robot_metrics' ``tests/test_gates.py`` and its highest-rung parity
test, moved with the code); what is new is that every number goes through ``core.judge`` and a ``Thresholds``, so a warn bound
works offline as it does live.
"""

from __future__ import annotations

import json
import math
import pathlib
import warnings

import pytest

robot_metrics = pytest.importorskip("robot_metrics")
from robot_metrics.summary import Stratum, Tail  # noqa: E402

from robot_diagnostics import Thresholds, scorecard  # noqa: E402
from robot_diagnostics.live import at_least, at_most  # noqa: E402
from robot_diagnostics.scorecard import Gate, Objective, highest_passing, pendulum_gates, thresholds_of, worst  # noqa: E402


def stratum(values: dict, units: dict | None = None, occurrences: dict | None = None, key: tuple = ("sim", 0.5)) -> Stratum:
    occurrences = occurrences or {}
    return Stratum(key, ("station", "rung"), ("r1", "r2"), 0, {}, (), values, units or {}, occurrences,
                   {name: Tail.of(items) for name, items in occurrences.items()}, {})


STOPS = stratum({"stop error": 0.4, "tracking RMS": 0.3}, {"stop error": "mm", "tracking RMS": "deg"},
                {"stop error": (0.2, 0.4, 0.9, 1.2)})


# ----- the one judge: an Objective's bound is a Thresholds ---------------------------------------------------------------
def test_op_and_value_are_shorthand_for_a_thresholds():
    assert Objective("x", "<=", 1.0).limits == at_most(1.0) == Thresholds(error_high=1.0)
    assert Objective("x", ">=", 2.0).limits == at_least(2.0)
    assert Objective("x", "lte", 1.0).limits == Objective("x", "<=", 1.0).limits
    assert Objective("x", thresholds=at_most(1.0, warn=0.5)).limits == Thresholds(warn_high=0.5, error_high=1.0)
    with pytest.raises(ValueError, match="op is one of"):
        Objective("x", "==", 1.0)
    with pytest.raises(ValueError, match="not both"):
        Objective("x", "<=", 1.0, thresholds=at_most(1.0))
    with pytest.raises(ValueError, match="op and value, or thresholds"):
        Objective("x")


@pytest.mark.parametrize("op, value, observed, verdict", [
    ("<=", 0.4, 0.4, "pass"), ("<", 0.4, 0.4, "fail"), ("<", 0.4, 0.39999, "pass"),
    (">=", 0.4, 0.4, "pass"), (">", 0.4, 0.4, "fail"), (">", 0.4, 0.40001, "pass"),
])
def test_a_strict_op_keeps_its_meaning_at_the_bound(op, value, observed, verdict):
    # WHY: a Thresholds bound is inclusive, so "<" moves it one float inward; the verdict equals Python's own comparison
    assert scorecard._judge(observed, thresholds_of(op, value)) == verdict


def test_on_value_judges_the_stratum_value_and_names_the_rule():
    judged = Objective("stop error", "<=", 0.5, unit="mm", on="value", owner="Zach").judge(STOPS)
    assert (judged.verdict, judged.observed, judged.passed, judged.total) == ("pass", 0.4, 1, 1)
    assert judged.objective == "stop error <= 0.5 mm" and judged.hint == "threshold_band" and judged.limits == at_most(0.5)
    assert Objective("stop error", "<=", 0.3, unit="mm", on="value").judge(STOPS).verdict == "fail"


def test_a_warn_bound_works_offline_as_it_does_live():
    warned = Objective("stop error", thresholds=at_most(0.5, warn=0.3), unit="mm", on="value").judge(STOPS)
    assert warned.verdict == "warn"
    every = Objective("stop error", thresholds=at_most(1.5, warn=1.0), unit="mm", share=1.0, on="items").judge(STOPS)
    assert (every.verdict, every.passed, every.total) == ("warn", 4, 4)   # all inside the error bound, one past the warn bound


def test_an_occurrence_objective_counts_items_against_its_share():
    every = Objective("stop error", "<=", 1.0, unit="mm", share=1.0, on="items").judge(STOPS)
    most = Objective("stop error", "<=", 1.0, unit="mm", share=0.75, on="items").judge(STOPS)
    assert (every.verdict, every.passed, every.total, every.observed) == ("fail", 3, 4, 0.75)
    assert most.verdict == "pass" and every.message.startswith("3 of 4 pass, worst 1.2 mm")
    assert every.objective == "100% of stop error <= 1 mm" and every.hint == "distribution"


def test_a_stop_that_never_settled_fails_and_no_value_is_never_a_pass():
    never = stratum({"settle": math.inf}, {"settle": "s"}, {"settle": (0.1, math.inf)})
    assert Objective("settle", "<=", 0.3, unit="s", on="value").judge(never).verdict == "fail"
    assert Objective("settle", "<=", 0.3, unit="s", on="items").judge(never).passed == 1
    empty = stratum({"settle": None}, {"settle": "s"}, {"settle": ()})
    assert Objective("settle", "<=", 0.3, on="value").judge(empty).verdict == "not_run"
    assert Objective("settle", "<=", 0.3, on="items").judge(empty).verdict == "not_run"


def test_an_objective_in_the_wrong_unit_is_refused():
    with pytest.raises(ValueError, match="unit"):
        Objective("stop error", "<=", 1.0, unit="deg").judge(STOPS)
    with pytest.raises(KeyError):
        Objective("no such alias", "<=", 1.0).judge(STOPS)


def test_a_gate_is_the_worst_of_its_objectives():
    passing = Objective("tracking RMS", "<=", 0.5, unit="deg", on="value")
    failing = Objective("stop error", "<=", 1.0, unit="mm", on="items")
    assert Gate("ok", (passing,)).judge(STOPS).verdict == "pass"
    judged = Gate("both", (passing, failing)).judge(STOPS)
    assert judged.verdict == "fail" and [v.verdict for v in judged.verdicts] == ["pass", "fail"]
    assert Gate("none", ()).judge(STOPS).verdict == "not_run"
    assert worst(["pass", "not_run"]) == "not_run" and worst(["warn", "pass"]) == "warn" and worst([]) == "not_run"


def test_highest_passing_reads_a_ladder_up_to_its_first_failing_rung():
    passed = {("a", 0.5): True, ("a", 0.9): True, ("a", 0.7): False, ("b", 0.5): False, ("b", 0.9): True}
    assert highest_passing(passed) == {"a": 0.5, "b": 0.0}


def test_the_pendulum_gates_name_their_owners():
    gates = pendulum_gates()
    assert set(gates) == {"tracks", "tip stop (median)", "tip stop (every stop)"}
    assert all(objective.owner for gate in gates.values() for objective in gate.objectives)


def test_robot_metrics_old_names_are_these_with_a_deprecation_warning():
    for module, name in (("robot_metrics", "Objective"), ("robot_metrics", "Gate"), ("robot_metrics", "highest_passing"),
                         ("robot_metrics.objective", "Verdict"), ("robot_metrics.catalog", "pendulum_gates"),
                         ("robot_metrics.summary", "highest_passing")):
        old = __import__(module, fromlist=[name])
        with warnings.catch_warnings(record=True) as caught:
            warnings.simplefilter("always")
            assert getattr(old, name) is getattr(scorecard, name)
        assert any(issubclass(w.category, DeprecationWarning) for w in caught), (module, name)


# ----- round 8 (local recordings; skipped without them) --------------------------------------------------------------
SCORECARD = pathlib.Path("/archive/datasets/bam_rig/onedof_2026-11-15/scorecards/round8.json")
# the contract (robot_models docs/proposals/metrics-api-2026-11-17/README.md, "Result"): tracking 31, median tip stop 36,
# every stop 33 of 36 rung cells
CONTRACT = {"tracks": [31, 36], "tip stop (median)": [36, 36], "tip stop (every stop)": [33, 36]}


@pytest.fixture(scope="module")
def round8():
    from robot_metrics import catalog, summarize
    from robot_metrics.datasets import onedof_round8

    if not (onedof_round8.ROUND / "plans" / "index.json").exists() or not SCORECARD.exists():
        pytest.skip("round 8's recordings are absent (/archive; not public)")
    runs = onedof_round8.real_runs()
    strata = {}
    for station, facts in onedof_round8.stations().items():
        collection = catalog.pendulum_arm(facts["tip_length_m"]).collection()
        strata.update(summarize(collection, [run for run in runs if run.labels["station"] == station], by=("station", "rung")))
    gates = pendulum_gates()
    judged = {key: {name: gate.judge(cell).verdict for name, gate in gates.items()} for key, cell in strata.items()}
    return strata, judged


def test_round8_gate_counts_equal_the_contract(round8):
    _, judged = round8
    counts = {name: [sum(cell[name] == "pass" for cell in judged.values()), len(judged)] for name in CONTRACT}
    assert counts == CONTRACT


def test_round8_every_stop_gate_reads_the_tail_the_median_hides(round8):
    strata, judged = round8
    hidden = [key for key, cell in judged.items()
              if cell["tip stop (median)"] == "pass" and cell["tip stop (every stop)"] == "fail"]
    assert len(hidden) == 3
    for key in hidden:
        tail = strata[key].tails["tip stop error"]
        assert tail.worst > 1.0 >= tail.median and tail.n == len(strata[key].occurrences["tip stop error"])


def test_round8_highest_rung_each_station_tracks_equals_the_scorecard(round8):
    _, judged = round8
    card = json.loads(SCORECARD.read_text(encoding="utf-8"))
    want = {station: float(card["goal"][f"max_trackable_fraction_{station}"]) for station in card["stations"]}
    got = highest_passing({key: cell["tracks"] == "pass" and cell["tip stop (median)"] == "pass" for key, cell in judged.items()})
    assert {station: float(rung) for station, rung in got.items()} == want
