"""A robot part's own readings -> its catalog diagnostics: the pure core under ``robot_diagnostics.component.PartDiagnostics``.

A part (a servo, a driver board, a camera) emits its state as a stream of readings (``read()``: a robot_msgs ``ServoState``, a
dataclass of named fields). This module turns a window of those readings into the part type's catalog diagnostics, and nothing
else: it picks the catalog entries of the part type that can be computed from the part's own readings, builds one ``Trajectory`` (or
the ``Stamps`` a sample-rate check takes) from the window, and runs each entry through ``catalog.evaluate`` (its stock primitive, its
default config, the proposed-limit rule). No new check arithmetic lives here. WHY (Zach, 2026-12-10): "the pure functional thing inside
kind of emits its state, and then you compute the diagnostic based on the state".

- ``column_of(field)``: the one name mapping from a reading's field to a ``Trajectory`` column (``READING_COLUMNS``). A driver's read
  contract that wants a catalog check to run names its fields so they map onto the columns that check needs
  (docs/explanation/part-diagnostics.md lists them per part type).
- ``reading_row(reading)``: one reading as a row of named floats (``t`` from ``header.stamp``).
- ``plan(part_type, columns)``: which entries run, which lack a column (``not_run``, code ``MissingChannels``: never a guessed pass),
  and which need inputs a reading stream never carries (repeats, a model, a reference): those are ``skipped`` with the reason, not
  judged, so a part's health is not held at "not run" by checks it is not the place to run.
- ``diagnose_part(part_type, rows, subject=...)``: the Results, one per runnable entry, plus their rollup (``stock.rollup``).
- ``verdict_events(before, diagnosis)``: each verdict that changed since ``before``, once, as (code, level, text, args) for a host's
  ``log.event`` (the ``jtc.coded_event`` shape).

Standard library only at import; building the window's arrays and running the checks use numpy and the ``stock`` extra, lazily.
"""

from __future__ import annotations

import dataclasses
import logging
import math
from dataclasses import dataclass, replace
from typing import Any, Callable, Mapping, Sequence

from . import catalog
from .core import FAIL, NOT_RUN, PASS, WARN, Result
from .data import COLUMNS, target_of

# ----- reading fields -> Trajectory columns ---------------------------------------------------------------------------------------
# WHY a table and not a convention: robot_msgs' ServoState names its fields for a person (position, effort, temperature, all SI by
# its own docstring) and data.Trajectory names its columns with their unit (q_rad, tau_nm, temp_c, PEP 0010 §4). One table says
# which is which; any other field name passes through unchanged, so a reading already written in column names (q_target_rad,
# tau_ff_nm, width_mm) needs no entry here.
READING_COLUMNS = {
    "stamp": "t",  # header.stamp, s
    "position": "q_rad",  # rad (a linear servo's m reads as the same column)
    "velocity": "qd_rad_s",
    "effort": "tau_nm",  # N.m, as reported (current x the board's Kt)
    "temperature": "temp_c",  # Cel
    "voltage": "v_bus_v",  # V, the bus
    "fault": "fault",  # the board's integer fault code, 0 = none
    "mode": "mode",  # the board's control mode (moteus 10 = position)
}
# Fields of a reading that are not samples: who, which sample, and the simulator's ground truth (never a measurement).
NOT_SAMPLES = ("name", "seq", "header", "truth")


def column_of(field: str) -> str:
    """The ``Trajectory`` column a reading field feeds: ``READING_COLUMNS``' name, else the field's own name unchanged."""

    return READING_COLUMNS.get(field, field)


def _number(value: Any) -> float | None:
    if isinstance(value, bool) or value is None:
        return None
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    return number


def reading_row(reading: Any, *, member: str = "") -> dict[str, float]:
    """One reading (a dataclass such as robot_msgs ``ServoState``, or a mapping) as ``{column: value}``.

    A per-member array (``position[i]`` belongs to ``name[i]``) gives the value of ``member`` (default: the only member; a reading of
    several members needs ``member``). ``header.stamp`` becomes ``t``. Unmeasured (None) and non-numeric fields are left out, so a
    column is absent rather than guessed."""

    if isinstance(reading, Mapping):
        fields = dict(reading)
    elif dataclasses.is_dataclass(reading):
        fields = {f.name: getattr(reading, f.name) for f in dataclasses.fields(reading)}
    else:
        raise TypeError(f"a reading is a dataclass or a mapping, got {type(reading).__name__}")
    names = tuple(fields.get("name") or ())
    if isinstance(names, str):
        names = (names,)
    index = 0
    if member:
        if member not in names:
            raise ValueError(f"reading has no member {member!r}; its members: {', '.join(names) or 'none'}")
        index = names.index(member)
    elif len(names) > 1:
        raise ValueError(f"reading holds {len(names)} members ({', '.join(names)}): name one with member=")
    row: dict[str, float] = {}
    header = fields.get("header")
    stamp = _number(getattr(header, "stamp", None) if header is not None else fields.get("stamp"))
    if stamp is not None:
        row["t"] = stamp
    for field, value in fields.items():
        if field in NOT_SAMPLES or field == "stamp" or value is None:
            continue
        if not isinstance(value, (str, bytes)) and hasattr(value, "__len__"):
            if len(value) <= index:
                continue
            value = value[index]
        number = _number(value)
        if number is not None:
            row[column_of(field)] = number
    return row


# ----- which entries a part's readings can run ----------------------------------------------------------------------------------
def _box(config) -> tuple[str, ...]:
    return ("t", config.channel)


def _tracked(config) -> tuple[str, ...]:
    return ("t", config.channel, target_of(config.channel))


# The primitives a window of one part's own readings can feed, and the columns each needs for a config. Every other primitive takes
# inputs a reading stream does not carry (repeats of one tape, a model's prediction, a reference, events, frames, a calibration).
STREAM_COLUMNS: dict[str, Callable[[Any], tuple[str, ...]]] = {
    "stock.box": _box,
    "stock.fault_codes": lambda config: ("t", "fault"),
    "stock.sample_rate": lambda config: ("t",),
    "stock.tracking_error": _tracked,
    "stock.step_response": _tracked,
    "stock.stop_error": lambda config: ("t", "q_rad", "q_target_rad", "qd_target_rad_s"),
    "stock.feedback_share": lambda config: ("t", "tau_nm", "tau_ff_nm"),
    "stock.coverage": lambda config: ("t", config.x, config.y),
}
# Sample-rate entries whose stamps are events, not a part's readings (a pick, a ton processed): a reading stream's own rate says nothing
# about them, so they are skipped like any entry that needs other inputs.
EVENT_STAMPED = {"pick.rate": "pick stamps (one per pick)", "rack.throughput": "throughput stamps (one per ton processed)"}
MISSING_CHANNELS = "MissingChannels"


def part_types(part_type: str | Sequence[str]) -> tuple[str, ...]:
    """One catalog part key or several (an integrated moteus servo is ``("servo", "bldc_driver", "encoder")``), checked."""

    types = (part_type,) if isinstance(part_type, str) else tuple(part_type)
    unknown = [name for name in types if name not in catalog.PARTS]
    if not types or unknown:
        raise ValueError(f"unknown part type(s) {unknown or types}; the catalog's: {', '.join(catalog.PARTS)}")
    return types


@dataclass(frozen=True)
class Planned:
    entry: str  # catalog entry id
    needs: tuple[str, ...]  # the columns its default config reads
    missing: tuple[str, ...]  # of those, the ones the readings do not carry


@dataclass(frozen=True)
class Plan:
    part_types: tuple[str, ...]
    entries: tuple[Planned, ...]  # computable from a part's readings (each runs, or is not_run for a missing column)
    skipped: tuple[tuple[str, str], ...]  # (entry id, what it needs instead): not a reading stream's to judge


def plan(part_type: str | Sequence[str], columns: Sequence[str] | None = None, *, entries: Sequence[str] = ()) -> Plan:
    """The part type's catalog entries split into runnable (with any missing columns) and skipped. ``columns``: what the readings
    carry (None = assume nothing is missing). ``entries``: run only these ids (each must belong to the part type)."""

    types = part_types(part_type)
    mine = [item for name in types for item in catalog.by_part()[name]]
    if entries:
        known = {item.id for item in mine}
        unknown = [name for name in entries if name not in known]
        if unknown:
            raise ValueError(f"entries {unknown} are not {'/'.join(types)} entries; theirs: {', '.join(sorted(known))}")
        mine = [item for item in mine if item.id in entries]
    have = None if columns is None else set(columns)
    planned, skipped = [], []
    for item in mine:
        needs_of = STREAM_COLUMNS.get(item.primitive)
        if item.id in EVENT_STAMPED:
            skipped.append((item.id, f"{item.primitive} takes {EVENT_STAMPED[item.id]}, not the part's reading stamps"))
            continue
        if needs_of is None:
            skipped.append((item.id, f"{item.primitive} takes {item.p.inputs}, which a part's readings do not carry"))
            continue
        needs = tuple(dict.fromkeys(needs_of(catalog.config(item.id))))
        missing = () if have is None else tuple(name for name in needs if name not in have)
        planned.append(Planned(item.id, needs, missing))
    return Plan(types, tuple(planned), tuple(skipped))


def expected_fields(part_type: str | Sequence[str]) -> dict[str, tuple[str, ...]]:
    """Per runnable entry, the reading field names its columns come from (``READING_COLUMNS`` read backwards): what a driver's
    read contract has to carry for that entry to run."""

    field_of = {column: field for field, column in READING_COLUMNS.items()}
    return {item.entry: tuple(field_of.get(column, column) for column in item.needs) for item in plan(part_type).entries}


# ----- a window of readings -> Results ------------------------------------------------------------------------------------------
@dataclass(frozen=True)
class PartDiagnosis:
    subject: str
    results: tuple[Result, ...]  # one per runnable entry, in catalog order
    rollup: Result  # stock.rollup over them: the part's own verdict
    skipped: tuple[tuple[str, str], ...]  # entries a reading stream cannot judge, with why
    columns: tuple[str, ...]  # what the window's readings carried
    rows: int


def present_columns(rows: Sequence[Mapping[str, float]]) -> tuple[str, ...]:
    """Columns every row of the window carries. WHY every row: a column that comes and goes would leave holes a check would read as
    data; it is reported missing instead."""

    if not rows:
        return ()
    common = set(rows[0])
    for row in rows[1:]:
        common &= set(row)
    return tuple(name for name in rows[0] if name in common)


def _window_data(primitive: str, rows: Sequence[Mapping[str, float]], columns: Sequence[str], subject: str, window_end_s: float):
    from ._numpy import np
    from .data import Trajectory

    t = np.asarray([row["t"] for row in rows], float)
    if primitive == "stock.sample_rate":
        from .stock.health import Stamps

        return [Stamps(t=t, source_id=subject)]
    arrays = {name: np.asarray([row[name] for row in rows], float) for name in columns if name != "t"}
    known = {name: arrays.pop(name) for name in COLUMNS if name in arrays}
    known.setdefault("q_rad", None)
    # WHY labels["window_end_s"]: stream.windows' mark of a live window, so the stop error counts the dwell a window ends in
    return [Trajectory(t=t, run=subject, device=subject, labels={"window_end_s": window_end_s}, extra=arrays, **known)]


def diagnose_part(part_type: str | Sequence[str], rows: Sequence[Mapping[str, float]], *, subject: str, entries: Sequence[str] = (),
                  stamp: float | None = None) -> PartDiagnosis:
    """Every runnable catalog entry of the part type on this window of rows (``reading_row`` of each reading, oldest first), plus
    their rollup. An entry whose columns are absent is ``not_run`` with code ``MissingChannels`` naming them."""

    columns = present_columns(rows)
    chosen = plan(part_type, columns, entries=entries)
    window_end_s = float(rows[-1]["t"] - rows[0]["t"]) if rows and "t" in columns else 0.0
    results = []
    for item in chosen.entries:
        primitive = catalog.entry(item.entry).primitive
        if item.missing or len(rows) < 2:
            out = catalog.evaluate(item.entry, None, subject=subject, stamp=stamp)
            if item.missing:
                carried = ", ".join(columns) or "nothing"
                out = replace(out, code=MISSING_CHANNELS,
                              message=f"needs {', '.join(item.missing)}; the readings carry {carried}")
            else:
                out = replace(out, code="TooFewReadings", message=f"{len(rows)} reading(s) in the window; a check needs 2 or more")
        else:
            out = catalog.evaluate(item.entry, _window_data(primitive, rows, item.needs, subject, window_end_s),
                                   subject=subject, stamp=stamp)
        results.append(out)
    from .registry import evaluate
    from .rollup import RollupConfig

    rolled = evaluate("stock.rollup", RollupConfig(title=f"{'+'.join(chosen.part_types)} diagnostics"), results, subject=subject,
                      stamp=stamp)
    return PartDiagnosis(subject, tuple(results), rolled, chosen.skipped, columns, len(rows))


# ----- verdict changes as coded events ------------------------------------------------------------------------------------------
EVENT_CODE = "diagnostics.verdict"
EVENT_LEVELS = {PASS: logging.INFO, NOT_RUN: logging.INFO, WARN: logging.WARNING, FAIL: logging.ERROR}
ROLLUP_KEY = "rollup"


def verdict_events(before: Mapping[str, str], diagnosis: PartDiagnosis) -> tuple[list[tuple[str, int, str, dict[str, Any]]], dict[str, str]]:
    """(events, after): one ``(code, level, text, args)`` per check (and the rollup) whose verdict differs from ``before`` (a first
    verdict counts), and the verdicts to remember. A verdict that stays the same emits nothing."""

    events, after = [], {}
    for key, result in [*((r.diagnostic, r) for r in diagnosis.results), (ROLLUP_KEY, diagnosis.rollup)]:
        after[key] = result.verdict
        if before.get(key) == result.verdict:
            continue
        args: dict[str, Any] = {"entry": key, "verdict": result.verdict, "was": before.get(key, "none")}
        if result.code:
            args["reason"] = result.code
        if result.value is not None and math.isfinite(float(result.value)):
            args["value"] = float(result.value)
            args["unit"] = result.unit
        value = "" if result.value is None else f" {float(result.value):.4g} {result.unit}"
        text = f"{diagnosis.subject} {result.title}: {before.get(key, 'none')} -> {result.verdict}{value}" + (f" ({result.code})" if result.code else "")
        events.append((EVENT_CODE, EVENT_LEVELS[result.verdict], text, args))
    return events, after


__all__ = ["READING_COLUMNS", "column_of", "reading_row", "STREAM_COLUMNS", "EVENT_STAMPED", "MISSING_CHANNELS", "part_types", "Plan", "Planned", "plan",
           "expected_fields", "PartDiagnosis", "present_columns", "diagnose_part", "EVENT_CODE", "verdict_events"]
