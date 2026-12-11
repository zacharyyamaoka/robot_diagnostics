"""Live diagnostics as three pure functions over a spec and a plain-data ``dx_state``.

    from robot_diagnostics import ServoDiagnostics, initial_state, observe, diagnose

    spec = ServoDiagnostics()
    dx_state = initial_state(spec)
    for reading in readings:                                   # every read: cheap aggregation, no statistics
        dx_state = observe(spec, dx_state, reading, now=reading.header.stamp)
    records = diagnose(spec, dx_state, now, path="cell.j1")   # only when publishing (a 1 Hz callback): rollup first

Zach, Daily Note 2026-12-10: "robot_diaginstics it self is basically like a pure function it self. it should emit it dx_state that
you save in the state of the component. then you can always basically compute it live each time." So:

- ``initial_state(spec) -> dx_state`` and ``observe(spec, dx_state, reading, now) -> dx_state``: the aggregation. ``observe`` never
  mutates the ``dx_state`` it is given; it returns a new one sharing every part it did not touch. ``dx_state`` is plain data (dicts,
  lists, numbers, strings, None) and survives ``json.dumps`` / ``json.loads`` unchanged, so it lives in a component's State and
  round-trips through like_keras' get/set state.
- ``results(spec, dx_state, now, path=)`` -> ``list[Result]`` and ``diagnose(...)`` -> ``list[robot_msgs DiagnosticRecord]``: the
  computation, run only when publishing. The rollup comes first, then one per task in the spec's field order. A task that could not
  run is ``not_run`` (record level ``unknown``), never ``ok``, and makes the rollup warn.
- ``replay(spec, readings, ...)``: the same calls over a recording, so an offline run gives the verdicts the live part gave.

``now`` is the caller's clock (a like_keras component's ``self.now()``, a replay's reading stamps): windows and ages are measured on
it. Only ``Rate`` reads the readings' own stamps.
"""

from __future__ import annotations

import dataclasses
import re
from collections import OrderedDict
from typing import Any, Callable, Iterable, Sequence

from ..core import FAIL, NOT_RUN, PASS, WARN, Result
from ..record import LEVEL_OF
from ..rollup import rollup
from .specs import Diagnostics
from .tasks import NON_GATING, Judged, compile_source, display, source_name

SCHEMA = "dx-state/1"
HEALTH_OF = {PASS: "ok", WARN: "warn", FAIL: "error", NOT_RUN: "warn"}
"""A verdict as a like_keras ``health`` level (ok / warn / error): a not_run part is never ok, and is not an error either."""

_MISSING = object()
_PLANS: OrderedDict[int, tuple[Diagnostics, tuple]] = OrderedDict()
_PLAN_CACHE = 256


def _plan(spec: Diagnostics) -> tuple:
    """(name, task, getter) per task of ``spec``, compiled once per spec object. WHY by identity, not by hash: a frozen dataclass
    re-hashes every field on each call, which would cost more than the read it serves."""

    entry = _PLANS.get(id(spec))
    if entry is not None and entry[0] is spec:
        return entry[1]
    plan = tuple((name, task, compile_source(task.source)) for name, task in spec.tasks())
    _PLANS[id(spec)] = (spec, plan)
    if len(_PLANS) > _PLAN_CACHE:
        _PLANS.popitem(last=False)
    return plan


def initial_state(spec: Diagnostics) -> dict[str, Any]:
    """The dx_state before any reading: every task's ``start()``."""

    return {"schema": SCHEMA, "readings": 0, "t": None, "tasks": {name: task.start() for name, task, _ in _plan(spec)},
            "seen": []}


def _value(getter: Callable[[Any], Any] | None, reading: Any, member: int) -> Any:
    if reading is None:
        return None
    if getter is None:
        return reading
    try:
        value = getter(reading)
    except (AttributeError, KeyError, IndexError, TypeError, ValueError):
        return None  # a reading that does not carry the source: no sample, so the task stays not_run rather than guessing
    if value is None or isinstance(value, (str, bytes, int, float, bool)):
        return value
    shape = getattr(value, "shape", None)
    if shape is not None and len(shape) == 0:  # a numpy scalar
        return value
    try:
        count = len(value)
    except TypeError:
        return value
    return value[member] if 0 <= member < count else None


def observe(spec: Diagnostics, dx_state: dict[str, Any], reading: Any, now: float) -> dict[str, Any]:
    """Fold one reading into ``dx_state`` (a new dict; the given one is never changed). ``reading`` None = the read returned
    nothing: no task gets a sample, so the heartbeat ages. Cheap by design: no statistics, no thresholds."""

    tasks = dx_state["tasks"]
    updated = dict(tasks)
    member = spec.member
    seen = dx_state.get("seen")
    for name, task, getter in _plan(spec):
        state = tasks.get(name, _MISSING)
        if state is _MISSING:  # a task added to the spec after the state was made (a subclass, with_settings)
            state = task.start()
        value = _value(getter, reading, member)
        if value is not None and seen is not None and name not in seen:
            seen = [*seen, name]  # a new list: the given dx_state is never changed
        updated[name] = task.step(state, value, now)
    out = {"schema": SCHEMA, "readings": dx_state["readings"] + (reading is not None), "t": now, "tasks": updated}
    if seen is not None:
        out["seen"] = seen
    return out


def _camel(name: str) -> str:
    return "".join(part[:1].upper() + part[1:] for part in re.split(r"[^A-Za-z0-9]+", name) if part) or "Task"


def _config(task: Any) -> dict[str, Any]:
    """A task as plain data for a Result's provenance: its kind and fields, a getter source by its qualified name."""

    if not dataclasses.is_dataclass(task):
        return {"kind": type(task).__name__, "source": source_name(getattr(task, "source", None))}
    config: dict[str, Any] = {"kind": type(task).__name__}
    for task_field in dataclasses.fields(task):
        value = getattr(task, task_field.name)
        if task_field.name == "source":
            value = source_name(value)
        elif dataclasses.is_dataclass(value):
            value = {k: v for k, v in dataclasses.asdict(value).items() if v is not None}
        elif callable(value):
            value = source_name(value)
        config[task_field.name] = value
    return config


def _result(name: str, task: Any, judged: Judged, *, subject: str, now: float) -> Result:
    verdict, code = judged.verdict, judged.code
    limits_from = getattr(task, "limits_from", "none")
    message = judged.message
    if verdict == FAIL and limits_from in NON_GATING:
        # defaults.py's rule (Zach's for the catalog): an agent's or a proposed threshold shows but never gates
        verdict, code = WARN, f"Proposed{code}"
        message += f" (the limit is {limits_from}: it warns, never fails, until you set your own)"
    prefix = getattr(task, "code", "") or _camel(name)
    return Result(diagnostic=f"live.{_camel(type(task).__name__)}", title=getattr(task, "title", "") or name.replace("_", " "),
                  verdict=verdict, value=judged.value, unit=judged.unit, metric=judged.metric, limits=judged.limits,
                  code=f"{prefix}.{code or 'NotRun'}" if verdict != PASS else "", message=message, subject=subject,
                  measurements=judged.measurements, family="health", role="health", hint="threshold_band",
                  config=_config(task), stamp=now)


def results(spec: Diagnostics, dx_state: dict[str, Any], now: float, path: str = "") -> list[Result]:
    """The judgement: the rollup's Result first (subject ``path``), then one per task (subject ``<path>.<task>``). Pure.

    The rollup follows ``spec.rollup`` (stock.rollup: a fail fails it, a warn or a task that could not run warns it) over the
    tasks that have thresholds (``limits_from`` other than ``none``: a reading is shown, never rolled up); its code is the worst
    task's (``ServoFault.33``), so a health code names the cause; its message lists every check that is not ok."""

    tasks = dx_state["tasks"]
    seen = dx_state.get("seen")  # None: a dx_state from before 2026-12-10, which counted every field as reported
    members, gating, waiting = [], [], []
    for name, task, _ in _plan(spec):
        state = tasks.get(name, _MISSING)
        judged = task.judge(task.start() if state is _MISSING else state, now)
        reason = ""
        if judged.verdict == NOT_RUN and not getattr(task, "liveness", False):
            if judged.idle:
                reason = "idle"
            elif seen is not None and name not in seen:
                # WHY not applicable (2026-12-10): a field this part has never carried (robot_models' GenericServo reports no
                # temperature and no fault) is not a fault of the part, so a spec written for the type must not keep it off ok
                # forever. Its own record stays unknown (missing evidence is never ok). Once the field has carried a value,
                # its going missing again is real (the readings that had it leave the window: NoSamples, which warns).
                judged = dataclasses.replace(judged, code="NotApplicable",
                                             message=f"this part has never reported {source_name(task.source)}: not applicable")
                reason = "not reported"
            elif judged.warming_up:
                reason = "warming up"
        member = _result(name, task, judged, subject=f"{path}.{name}" if path else name, now=now)
        members.append(member)
        # WHY a reading's task (limits_from "none": no thresholds) stays out of the rollup: it can never warn or fail on its value,
        # so its not_run (a field this part does not report, a ServoState without voltage) would only keep the part off ok
        # forever. Its own record still says unknown; a task with thresholds that could not run still warns the rollup.
        if getattr(task, "limits_from", "") == "none":
            continue
        if reason:
            waiting.append(f"{name} ({reason})")
        else:
            gating.append(member)
    summary = rollup(spec.rollup, gating)
    worst_member = next((m for m in gating if m.verdict == summary.verdict), None) if summary.verdict != PASS else None
    if worst_member is None and summary.verdict != PASS:  # e.g. a warn rollup from tasks that could not run
        worst_member = next((m for m in gating if m.verdict != PASS), None)
    culprits = [f"{m.subject.rsplit('.', 1)[-1]} {m.verdict} ({m.code})" for m in gating if m.verdict != PASS]
    passing = sum(m.verdict == PASS for m in gating)
    message = f"{passing} of {len(gating)} checks pass" + (f"; {', '.join(culprits)}" if culprits else "")
    if waiting:
        message += f"; not judged: {', '.join(waiting)}"
    summary = dataclasses.replace(summary, diagnostic="live.Rollup", subject=path, stamp=now, message=message,
                                  title=f"{path} diagnostics" if path else spec.rollup.title,
                                  code=worst_member.code if worst_member is not None else summary.code)
    return [summary, *members]


def to_diagnostic_record(result: Result, *, stamp: float, mode: str = "operational", expected_period_s: float = 1.0,
                         uptime_s: float = 0.0) -> Any:
    """One Result as a robot_msgs ``DiagnosticRecord`` (the flat record a like_keras port carries): level from the verdict
    (not_run -> unknown, never ok), the code, and one sentence with the number in it. The full Result keeps every number
    (``record.to_record`` writes it for RobotDx)."""

    from robot_msgs.std import DiagnosticRecord, Header

    if result.diagnostic == "live.Rollup" or result.value is None:
        message = f"{result.title}: {result.message}"
    else:
        factor, shown = display(result.unit)  # SI in the Result; degrees where a person reads it
        unit = "" if shown in ("1", "") else f" {shown}"
        message = f"{result.title}: {result.metric} {result.value * factor:.4g}{unit}; {result.message}"
    return DiagnosticRecord(header=Header(stamp=float(stamp), frame_id=result.subject), path=result.subject,
                            level=LEVEL_OF[result.verdict], code=result.code, message=message, mode=mode,
                            expected_period_s=float(expected_period_s), uptime_s=max(0.0, float(uptime_s)))


def diagnose(spec: Diagnostics, dx_state: dict[str, Any], now: float, path: str = "", *, mode: str = "operational",
             expected_period_s: float = 1.0, uptime_s: float = 0.0) -> list[Any]:
    """``results`` as robot_msgs ``DiagnosticRecord``s: the rollup's first (path ``path``), then one per task
    (``<path>.<task>``). Pure: call it when you publish (a ~1 Hz callback), never on every read."""

    return [to_diagnostic_record(result, stamp=now, mode=mode, expected_period_s=expected_period_s, uptime_s=uptime_s)
            for result in results(spec, dx_state, now, path)]


def health_of(record: Any) -> tuple[str, str]:
    """A rollup record (or Result) as like_keras ``health(level, code)``: unknown -> warn (never ok), its code kept."""

    level = getattr(record, "level", None)
    if level is None:  # a Result
        return HEALTH_OF[record.verdict], record.code
    return ("warn" if level == "unknown" else level), getattr(record, "code", "") or ("" if level == "ok" else "NotRun")


def metrics(results_: Sequence[Result]) -> dict[str, float]:
    """The numbers behind the records, ``{"<task>.<metric>": value}`` (a task's headline and its measurements), for a like_keras
    ``metrics`` port or robot_msgs ``Metrics.from_mapping``. A DiagnosticRecord is flat by design; the numbers travel here."""

    out: dict[str, float] = {}
    for result in results_[1:] if results_ and results_[0].diagnostic == "live.Rollup" else results_:
        name = result.subject.rsplit(".", 1)[-1]
        if result.value is not None:
            out[f"{name}.{result.metric}"] = float(result.value)
        for measure in result.measurements:
            if measure.value is not None:
                out[f"{name}.{measure.key}"] = float(measure.value)
    return out


def replay(spec: Diagnostics, readings: Iterable[Any], *, path: str = "", dx_hz: float = 1.0,
           now: Callable[[Any], float] | None = None, dx_state: dict[str, Any] | None = None) -> list[tuple[float, list[Result]]]:
    """Run a recording through the live calls: ``observe`` on every reading, ``results`` whenever ``1 / dx_hz`` s of the clock has
    passed since the last one (the first at the first reading), as a component's dx tick does. ``now(reading)`` is the clock
    (default: the reading's ``header.stamp``). Returns ``[(now, results), ...]``: one entry per tick."""

    clock = now or (lambda reading: float(reading.header.stamp))
    period = 1.0 / dx_hz
    state = dx_state if dx_state is not None else initial_state(spec)
    ticks: list[tuple[float, list[Result]]] = []
    last: float | None = None
    for reading in readings:
        t = clock(reading)
        state = observe(spec, state, reading, t)
        if last is None or t - last >= period - 1e-9:
            ticks.append((t, results(spec, state, t, path)))
            last = t
    return ticks


__all__ = ["HEALTH_OF", "SCHEMA", "diagnose", "health_of", "initial_state", "metrics", "observe", "replay", "results",
           "to_diagnostic_record"]
