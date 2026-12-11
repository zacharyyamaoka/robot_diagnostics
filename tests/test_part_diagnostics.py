"""A part's readings -> its catalog diagnostics: the pure core (``robot_diagnostics.part``). The like_keras component over it is
tests/test_part_diagnostics_component.py.

    env -u VIRTUAL_ENV uv run --directory /home/bam/robot_diagnostics --extra test --extra stock python -m pytest -q tests/test_part_diagnostics.py

What is pinned:
- the core judges a window of readings with the catalog's own entries and defaults: pass, warn and fail on a board temperature; an
  entry whose columns the readings lack is not_run with code MissingChannels naming them, never a guessed pass; entries a reading stream
  cannot feed (repeats, models, references) are listed as skipped, not judged;
- the field -> column mapping is one table, readable backwards as the field names a driver contract must carry;
- each changed verdict is one event, an unchanged one none;
- ``import robot_diagnostics`` and ``robot_diagnostics.part``'s planning need only the standard library and never import like_keras.
"""

from __future__ import annotations

import dataclasses
import json
import logging
import os
import pathlib
import shutil
import subprocess

import pytest

from robot_diagnostics import FAIL, NOT_RUN, PASS, WARN
from robot_diagnostics.part import (MISSING_CHANNELS, column_of, diagnose_part, expected_fields, plan, reading_row,
                                    verdict_events)

ROOT = pathlib.Path(__file__).resolve().parents[1]
UV = shutil.which("uv")


# ---------------------------------------------------------------------------------------------------- synthetic readings


@dataclasses.dataclass(frozen=True)
class Header:
    stamp: float


@dataclasses.dataclass(frozen=True)
class Reading:
    """robot_msgs ServoState's field names and shape (one value per member), without robot_msgs."""

    name: tuple
    position: tuple
    velocity: tuple | None = None
    effort: tuple | None = None
    temperature: tuple | None = None
    voltage: tuple | None = None
    fault: tuple | None = None
    seq: int = 0
    header: Header = Header(0.0)


def readings(seconds: float = 2.0, hz: float = 50.0, *, temp=lambda t: 40.0, voltage: float = 36.0, fault=lambda t: 0):
    n = int(seconds * hz)
    return [Reading(name=("j1",), position=(0.0,), velocity=(0.0,), effort=(0.0,), temperature=(temp(i / hz),),
                    voltage=(voltage,), fault=(fault(i / hz),), seq=i, header=Header(100.0 + i / hz)) for i in range(n)]


def rows_of(items, **options):
    return [reading_row(item, **options) for item in items]


def by_id(diagnosis):
    return {result.diagnostic: result for result in diagnosis.results}


# ---------------------------------------------------------------------------------------------------- the mapping


def test_a_servo_state_reading_maps_onto_trajectory_columns_by_one_table():
    row = reading_row(Reading(name=("j1",), position=(0.1,), velocity=(0.2,), effort=(0.3,), temperature=(41.0,),
                              voltage=(24.0,), fault=(0,), seq=7, header=Header(12.5)))
    assert row == {"t": 12.5, "q_rad": 0.1, "qd_rad_s": 0.2, "tau_nm": 0.3, "temp_c": 41.0, "v_bus_v": 24.0, "fault": 0.0}
    assert column_of("q_target_rad") == "q_target_rad", "a field already named as a column passes through"
    # unmeasured fields are absent, never zero
    assert "temp_c" not in reading_row(Reading(name=("j1",), position=(0.0,), header=Header(1.0)))
    assert reading_row({"stamp": 3.0, "position": 0.5}) == {"t": 3.0, "q_rad": 0.5}


def test_a_multi_member_reading_needs_its_member_named():
    two = Reading(name=("j1", "j2"), position=(0.1, 0.2), header=Header(1.0))
    with pytest.raises(ValueError, match="member="):
        reading_row(two)
    assert reading_row(two, member="j2")["q_rad"] == 0.2


def test_expected_fields_names_what_a_driver_contract_must_carry():
    fields = expected_fields(("servo", "bldc_driver"))
    assert fields["driver.board_temp"] == ("stamp", "temperature")
    assert fields["driver.faults"] == ("stamp", "fault")
    assert fields["servo.stop_error"] == ("stamp", "position", "q_target_rad", "qd_target_rad_s")
    assert "servo.floor" not in fields, "repeats of a tape are not a reading stream's"


# ---------------------------------------------------------------------------------------------------- the pure core


def test_a_cool_board_passes():
    out = diagnose_part("bldc_driver", rows_of(readings()), subject="rack.j1", entries=("driver.board_temp",))
    temp = by_id(out)["driver.board_temp"]
    assert (temp.verdict, temp.value, temp.unit, temp.subject) == (PASS, 40.0, "Cel", "rack.j1")
    assert out.rollup.verdict == PASS and out.rollup.subject == "rack.j1"


def test_a_warm_board_warns_and_a_hot_one_fails():
    warm = diagnose_part("bldc_driver", rows_of(readings(temp=lambda t: 55.0 + 5.0 * t)), subject="j1", entries=("driver.board_temp",))
    hot = diagnose_part("bldc_driver", rows_of(readings(temp=lambda t: 66.0 + 5.0 * t)), subject="j1", entries=("driver.board_temp",))
    assert by_id(warm)["driver.board_temp"].verdict == WARN and by_id(warm)["driver.board_temp"].code == "MaxAboveWarnLimit"
    assert by_id(hot)["driver.board_temp"].verdict == FAIL and by_id(hot)["driver.board_temp"].code == "MaxAboveErrorLimit"
    assert hot.rollup.verdict == FAIL and hot.rollup.caused_by == ("j1",)


def test_a_hard_fault_in_the_window_fails_the_fault_check():
    out = diagnose_part("bldc_driver", rows_of(readings(fault=lambda t: 38 if t > 1.0 else 0)), subject="j1", entries=("driver.faults",))
    assert by_id(out)["driver.faults"].verdict == FAIL and by_id(out)["driver.faults"].code == "HardFault"


def test_a_missing_channel_is_not_run_naming_it_never_a_pass():
    out = diagnose_part("servo", rows_of(readings()), subject="j1")
    stop = by_id(out)["servo.stop_error"]
    assert stop.verdict == NOT_RUN and stop.code == MISSING_CHANNELS
    assert "q_target_rad" in stop.message and "qd_target_rad_s" in stop.message
    tracking = by_id(out)["servo.tracking_rms"]
    assert tracking.verdict == NOT_RUN and tracking.code == MISSING_CHANNELS and "q_target_rad" in tracking.message
    # an unrun member never lets the part pass
    assert out.rollup.verdict != PASS


def test_a_reading_without_temperature_leaves_the_board_temp_not_run():
    bare = [Reading(name=("j1",), position=(0.0,), header=Header(i / 50)) for i in range(100)]
    temp = by_id(diagnose_part("bldc_driver", rows_of(bare), subject="j1"))["driver.board_temp"]
    assert temp.verdict == NOT_RUN and temp.code == MISSING_CHANNELS and "temp_c" in temp.message


def test_entries_a_stream_cannot_feed_are_skipped_not_judged():
    out = diagnose_part("servo", rows_of(readings()), subject="j1")
    skipped = dict(out.skipped)
    assert "servo.floor" in skipped and "servo.twin_fidelity" in skipped and "servo.mttf" in skipped
    assert not set(skipped) & {result.diagnostic for result in out.results}
    assert "repeatability_floor" in skipped["servo.floor"]


def test_a_proposed_limit_warns_and_never_fails():
    out = diagnose_part("bldc_driver", rows_of(readings(voltage=20.0)), subject="j1", entries=("driver.bus_voltage",))
    volts = by_id(out)["driver.bus_voltage"]
    assert volts.verdict == WARN and volts.code.startswith("Proposed")


def test_too_few_readings_is_not_run():
    out = diagnose_part("bldc_driver", rows_of(readings()[:1]), subject="j1", entries=("driver.board_temp",))
    assert by_id(out)["driver.board_temp"].verdict == NOT_RUN and by_id(out)["driver.board_temp"].code == "TooFewReadings"


def test_an_unknown_part_type_or_entry_is_refused():
    with pytest.raises(ValueError, match="unknown part type"):
        plan("toaster")
    with pytest.raises(ValueError, match="not servo entries"):
        plan("servo", entries=("driver.board_temp",))


def test_each_changed_verdict_is_one_event_and_an_unchanged_one_none():
    cool = diagnose_part("bldc_driver", rows_of(readings()), subject="j1", entries=("driver.board_temp",))
    hot = diagnose_part("bldc_driver", rows_of(readings(temp=lambda t: 80.0)), subject="j1", entries=("driver.board_temp",))
    first, seen = verdict_events({}, cool)
    assert [(args["entry"], args["was"], args["verdict"]) for _, _, _, args in first] == [
        ("driver.board_temp", "none", PASS), ("rollup", "none", PASS)]
    again, seen = verdict_events(seen, cool)
    assert again == []
    changed, _ = verdict_events(seen, hot)
    assert [(code, level, args["entry"], args["verdict"], args.get("reason")) for code, level, _, args in changed] == [
        ("diagnostics.verdict", logging.ERROR, "driver.board_temp", FAIL, "MaxAboveErrorLimit"),
        ("diagnostics.verdict", logging.ERROR, "rollup", FAIL, "MembersFailing")]


# ---------------------------------------------------------------------------------------------------- stdlib only

PROBE = r"""
import importlib.util, json, sys
import robot_diagnostics
from robot_diagnostics import part
out = {"numpy": importlib.util.find_spec("numpy") is not None, "like_keras": "like_keras" in sys.modules}
chosen = part.plan(("servo", "bldc_driver"), ["t", "q_rad", "temp_c"])
out["runnable"] = [item.entry for item in chosen.entries]
out["missing"] = {item.entry: list(item.missing) for item in chosen.entries}
out["row"] = part.reading_row({"stamp": 1.0, "temperature": 40.0})
print(json.dumps(out))
"""


@pytest.mark.skipif(UV is None, reason="needs uv on PATH (it builds an environment of the package alone)")
def test_the_core_plans_with_the_standard_library_alone_and_never_imports_like_keras():
    env = {key: value for key, value in os.environ.items() if key != "VIRTUAL_ENV"}
    done = subprocess.run([UV, "run", "--isolated", "--no-project", "--with", str(ROOT), "python", "-c", PROBE],
                          capture_output=True, text=True, timeout=300, env=env, cwd=ROOT)
    assert done.returncode == 0, done.stderr[-2000:]
    out = json.loads(done.stdout.strip().splitlines()[-1])
    assert out["numpy"] is False and out["like_keras"] is False
    assert "driver.board_temp" in out["runnable"] and out["missing"]["driver.board_temp"] == []
    assert out["missing"]["servo.stop_error"] == ["q_target_rad", "qd_target_rad_s"]
    assert out["row"] == {"t": 1.0, "temp_c": 40.0}



def test_the_explanation_page_lists_exactly_the_fields_the_catalog_expects():
    """docs/explanation/part-diagnostics.md is the driver contracts' input: its table must be expected_fields, entry for entry."""

    from robot_diagnostics import catalog

    page = (pathlib.Path(__file__).resolve().parents[1] / "docs" / "explanation" / "part-diagnostics.md").read_text()
    documented = {}
    for line in page.splitlines():
        cells = [cell.strip() for cell in line.strip().strip("|").split("|")]
        if len(cells) != 3 or cells[0] not in catalog.PARTS or "`" not in cells[1]:
            continue
        for entry_id in cells[1].replace("`", "").split(","):
            documented[entry_id.strip()] = tuple(field.strip().strip("*") for field in cells[2].split(","))
    expected = {entry_id: fields for part_type in catalog.PARTS for entry_id, fields in expected_fields(part_type).items()}
    assert documented == expected
