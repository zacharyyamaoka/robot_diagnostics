"""Live diagnostics as pure functions over a spec and a plain-data ``dx_state``: update anywhere, compute when you publish,
then gates judge.

    from robot_diagnostics.live import ServoDiagnostics, initial_state, update, update_metric, compute, diagnose

    spec = ServoDiagnostics()
    dx_state = initial_state(spec)
    dx_state = update(spec, dx_state, servo_state, now)           # a whole reading: every metric reads its source (cheap)
    dx_state = update_metric(spec, dx_state, "rate", stamp, now)  # one value into one metric, from any code path
    computed = compute(spec, dx_state, now)                       # {metric: StatResult}: the numbers, no verdicts
    records = diagnose(spec, dx_state, now, path="cell.j1")       # gates judge, the rollup first (computes if not given)

The verbs (Zach, Daily Note 2026-12-11: "So I feel we like add the data whenveer we want. and then we can compute/calculate the
metrics whenever we want. and then we can like apply the gates whenever we want as well"; on the name: "maybe we should just
call it like batch_update. or just .update( on the parent holder... instead of using observe"):

| step       | call                                              | when                                     |
|------------|---------------------------------------------------|------------------------------------------|
| add data   | ``update(spec, dx_state, reading, now)``          | every read (a batch update of every metric) |
|            | ``update_metric(spec, dx_state, name, value, now)`` | from anywhere: a callback, a publisher |
| compute    | ``compute(spec, dx_state, now, tick=)``           | just before publishing                   |
| judge      | ``judge(spec, dx_state, now, path=, tick=)``      | after compute: ``list[Result]``, rollup first |
| publish    | ``diagnose(...)``                                 | ``judge`` as robot_msgs DiagnosticRecords |

``observe`` and ``record`` (PEP 0002 / 0003) are the same functions under their old names; ``results`` is ``judge``.

``dx_state`` is plain data (dicts, lists, numbers, strings, None) and survives ``json.dumps`` / ``json.loads``, so it lives in a
component's State. ``update`` never mutates the ``dx_state`` it is given. ``now`` is the caller's clock (a like_keras component's
``self.now()``, a replay's reading stamps); only ``Rate`` reads the readings' own stamps. ``LiveDiagnostics`` is the stateful
holder over the same functions, and ``merge_states`` joins two producers' states.
"""

from __future__ import annotations

import dataclasses
import threading
from collections import OrderedDict
from typing import Any, Callable, Iterable, Mapping, Sequence

from ..core import FAIL, NOT_RUN, PASS, WARN, Result
from ..record import LEVEL_OF
from ..rollup import rollup
from .gates import NOT_ROLLED_UP, Judged, camel
from .kinds import compile_source, display, judge_metric, merged_gates, recorded, source_name, source_of, tick_of
from .specs import Diagnostics

SCHEMA = "dx-state/2"
"""dx-state/2 (0.3.0, PEP 0004): per-metric states under ``"metrics"``. A dx-state/1 (``"tasks"``) is read as empty: its states
were the old task kinds' and do not fit the stats'."""
HEALTH_OF = {PASS: "ok", WARN: "warn", FAIL: "error", NOT_RUN: "warn"}
"""A verdict as a like_keras ``health`` level (ok / warn / error): a not_run part is never ok, and is not an error either."""

_MISSING = object()
_PLANS: OrderedDict[int, Any] = OrderedDict()
_PLAN_CACHE = 256


@dataclasses.dataclass(frozen=True)
class _Plan:
    spec: Any
    items: tuple            # (name, metric, getter, empty, fold) per metric, in field order
    by_name: dict
    gates: dict             # name -> [(reading, Gate)]: the spec's block merged with the metric's inline thresholds


def _entry(spec: Diagnostics) -> _Plan:
    """The spec compiled once per spec object. WHY by identity, not by hash: a frozen dataclass re-hashes every field on each
    call, which would cost more than the read it serves."""

    plan = _PLANS.get(id(spec))
    if plan is not None and plan.spec is spec:
        return plan
    items = []
    block = getattr(spec, "gates", None)
    gates = {}
    for name, metric in spec.metrics():
        stat = callable(getattr(metric, "compute", None))
        empty = metric.empty if stat else metric.start
        fold = metric.update if stat else metric.step
        items.append((name, metric, compile_source(source_of(metric)), empty, fold))
        gates[name] = merged_gates(metric, block.for_metric(name) if block is not None else []) if stat else None
    plan = _Plan(spec, tuple(items), {item[0]: item for item in items}, gates)
    _PLANS[id(spec)] = plan
    if len(_PLANS) > _PLAN_CACHE:
        _PLANS.popitem(last=False)
    return plan


def _plan(spec: Diagnostics) -> tuple:
    return _entry(spec).items


def ticks(spec: Diagnostics) -> tuple[str, ...]:
    """The tick groups of ``spec``'s metrics, in field order of their first metric: ``("dx",)`` for every standard spec."""

    return tuple(dict.fromkeys(tick_of(item[1]) for item in _plan(spec)))


def initial_state(spec: Diagnostics) -> dict[str, Any]:
    """The dx_state before any reading: every metric's ``empty()``."""

    return {"schema": SCHEMA, "readings": 0, "t": None, "metrics": {item[0]: item[3]() for item in _plan(spec)}, "seen": []}


def _states(dx_state: Mapping[str, Any]) -> dict[str, Any]:
    if dx_state.get("schema") != SCHEMA:
        return {}  # a dx-state/1 (or anything older): its states belong to the old task kinds, so every metric starts again
    return dx_state["metrics"]


def _value(getter: Callable[[Any], Any] | None, reading: Any, member: int) -> Any:
    if reading is None:
        return None
    if getter is None:
        return reading
    try:
        value = getter(reading)
    except (AttributeError, KeyError, IndexError, TypeError, ValueError):
        return None  # a reading that does not carry the source: no sample, so the metric stays not_run rather than guessing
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


def update(spec: Diagnostics, dx_state: dict[str, Any], reading: Any, now: float) -> dict[str, Any]:
    """Add one whole reading: every metric reads its ``source`` from it (the batch update). A new dict; the given one is never
    changed. ``reading`` None = the read returned nothing: no metric gets a sample, so the heartbeat ages. Cheap by design: no
    statistics, no thresholds (those are ``compute`` and ``judge``)."""

    states = _states(dx_state)
    updated = dict(states)
    member = spec.member
    seen = dx_state.get("seen")
    for name, metric, getter, empty, fold in _plan(spec):
        if getter is recorded:  # fed by update_metric only (PEP 0003); update must not count its events a second time
            continue
        state = states.get(name, _MISSING)
        if state is _MISSING:  # a metric added to the spec after the state was made (a subclass, with_settings)
            state = empty()
        value = _value(getter, reading, member)
        if value is not None and seen is not None and name not in seen:
            seen = [*seen, name]  # a new list: the given dx_state is never changed
        updated[name] = fold(state, value, now)
    out = {"schema": SCHEMA, "readings": dx_state.get("readings", 0) + (reading is not None), "t": now, "metrics": updated}
    if seen is not None:
        out["seen"] = seen
    return out


def update_metric(spec: Diagnostics, dx_state: dict[str, Any], name: str, value: Any, now: float) -> dict[str, Any]:
    """Add one ``value`` to the metric named ``name`` from any code path (a new dx_state; the given one is never changed).

    The pure analogue of ROS diagnostic_updater's ``FrequencyStatus.tick()`` / ``TimeStampStatus.tick(stamp)``: call it from a
    callback, a publisher or a loop, with whatever that metric reads (a stamp for a ``Rate``, a number for a ``BoxChart``, any
    plain value for a ``Check``). It folds into the same state ``update`` folds into, so a spec may mix both. ``value`` None is
    no sample. WHY its own call (Zach, 2026-12-11: "Generally logging can happen anywhere at any time"): the value has no
    reading to come from."""

    plan = _entry(spec)
    item = plan.by_name.get(name)
    if item is None:
        raise KeyError(f"{type(spec).__name__} has no metric {name!r} (metrics: {', '.join(plan.by_name) or 'none'})")
    states = _states(dx_state)
    state = states.get(name, _MISSING)
    updated = dict(states)
    updated[name] = item[4](item[3]() if state is _MISSING else state, value, now)
    out = {"schema": SCHEMA, "readings": dx_state.get("readings", 0), "t": now, "metrics": updated}
    seen = dx_state.get("seen")
    if seen is not None:
        out["seen"] = seen if value is None or name in seen else [*seen, name]
    return out


observe = update
"""Deprecated name of ``update`` (PEP 0002's verb; Zach, 2026-12-11: "just .update( ... instead of using observe")."""
record = update_metric
"""Deprecated name of ``update_metric`` (PEP 0003)."""


def merge_states(spec: Diagnostics, *dx_states: Mapping[str, Any]) -> dict[str, Any]:
    """Several producers' dx_states as one (each metric's states merged): two threads, two processes or a replay each fill
    their own, with no lock on the hot path, and you merge at compute time. Old-style task kinds (no ``merge``) keep the
    first producer's state that has one."""

    merged: dict[str, Any] = {}
    seen: list = []
    for name, metric, _, empty, _ in _plan(spec):
        state = _MISSING
        for one in dx_states:
            mine = _states(one).get(name, _MISSING)
            if mine is _MISSING:
                continue
            if state is _MISSING:
                state = mine
            elif callable(getattr(metric, "merge", None)):
                state = metric.merge(state, mine)
        merged[name] = empty() if state is _MISSING else state
    for one in dx_states:
        seen += [name for name in one.get("seen") or [] if name not in seen]
    times = [one.get("t") for one in dx_states if one.get("t") is not None]
    return {"schema": SCHEMA, "readings": sum(one.get("readings", 0) for one in dx_states), "t": max(times) if times else None,
            "metrics": merged, "seen": seen}


def _group(spec: Diagnostics, tick: str | None) -> tuple:
    plan = _plan(spec)
    if tick is None:
        return plan
    group = tuple(item for item in plan if tick_of(item[1]) == tick)
    if not group:  # WHY refuse: a misspelt tick would publish an empty rollup that reads as a healthy part
        raise ValueError(f"{type(spec).__name__} has no metric in tick {tick!r} (ticks: {', '.join(ticks(spec)) or 'none'})")
    return group


def compute(spec: Diagnostics, dx_state: Mapping[str, Any], now: float, *, tick: str | None = None) -> dict[str, Any]:
    """Every metric's ``compute`` at ``now`` (one tick group with ``tick``): ``{name: robot_metrics.stats.StatResult}``, the
    numbers without verdicts. An old-style task kind has no compute and is left out (``judge`` judges it directly)."""

    states = _states(dx_state)
    out = {}
    for name, metric, _, empty, _ in _group(spec, tick):
        if callable(getattr(metric, "compute", None)):
            state = states.get(name, _MISSING)
            out[name] = metric.compute(empty() if state is _MISSING else state, now)
    return out


def _config(metric: Any) -> dict[str, Any]:
    """A metric as plain data for a Result's provenance: its kind and fields, a getter source by its qualified name."""

    if not dataclasses.is_dataclass(metric):
        return {"kind": type(metric).__name__, "source": source_name(getattr(metric, "source", None))}
    config: dict[str, Any] = {"kind": type(metric).__name__}
    for metric_field in dataclasses.fields(metric):
        value = getattr(metric, metric_field.name)
        if metric_field.name == "source":
            value = source_name(value)
        elif dataclasses.is_dataclass(value):
            value = {k: v for k, v in dataclasses.asdict(value).items() if v is not None}
        elif callable(value):
            value = source_name(value)
        config[metric_field.name] = value
    return config


def _result(name: str, metric: Any, judged: Judged, *, subject: str, now: float, demote_legacy: bool) -> Result:
    verdict, code = judged.verdict, judged.code
    message = judged.message
    owner = getattr(metric, "limits_from", None) or "none"
    if demote_legacy and verdict == FAIL and owner in ("agent", "proposed"):
        verdict, code = WARN, f"Proposed{code}"
        message += f" (the limit is {owner}: it warns, never fails, until you set your own)"
    prefix = getattr(metric, "code", "") or camel(name) or "Metric"
    return Result(diagnostic=f"live.{camel(type(metric).__name__)}", title=getattr(metric, "title", "") or name.replace("_", " "),
                  verdict=verdict, value=judged.value, unit=judged.unit, metric=judged.metric, limits=judged.limits,
                  code=f"{prefix}.{code or 'NotRun'}" if verdict != PASS else "", message=message, subject=subject,
                  measurements=judged.measurements, family="health", role="health", hint="threshold_band",
                  config=_config(metric), stamp=now)


def judge(spec: Diagnostics, dx_state: Mapping[str, Any], now: float, path: str = "", *, tick: str | None = None,
          computed: Mapping[str, Any] | None = None) -> list[Result]:
    """The gates' judgement: the rollup's Result first (subject ``path``), then one per metric in field order (subject
    ``<path>.<metric>``). Pure. ``computed`` reuses a ``compute`` you already ran at this ``now``.

    A metric's record: the worst of its gates (the spec's ``gates`` block, with the metric's inline thresholds over it), the
    first gate with that verdict naming the code. A metric with no gate is shown and never rolled up. The rollup follows
    ``spec.rollup`` over the metrics that have a gate (a fail fails it, a warn or a gate that could not run warns it); its code
    is the first worst metric's (``ServoFault.33``), its message lists every check that is not ok. Not judged in the rollup:
    a metric warming up (one stamp is no rate), an idle one, and one whose field this part has never reported (not applicable)
    — except liveness metrics (heartbeat, staleness), which always count.

    ``tick`` judges only that tick group (``Bound.tick``) and rolls up over it alone; None judges every metric."""

    plan = _entry(spec)
    states = _states(dx_state)
    seen = dx_state.get("seen")  # None: a dx_state from before 2026-12-10, which counted every field as reported
    computed = dict(computed) if computed is not None else compute(spec, dx_state, now, tick=tick)
    members, gating, waiting = [], [], []
    for name, metric, getter, empty, _ in _group(spec, tick):
        gates = plan.gates[name]
        if gates is None:  # an old-style task kind (PEP 0002): it judges itself
            state = states.get(name, _MISSING)
            judged = metric.judge(empty() if state is _MISSING else state, now)
            rolls_up = getattr(metric, "limits_from", "") != "none"
        else:
            result = computed[name] if name in computed else metric.compute(states.get(name, empty()), now)
            judged = judge_metric(metric, result, gates, now=now)
            rolls_up = any(gate.owner != NOT_ROLLED_UP for _, gate in gates)
        reason = ""
        if judged.verdict == NOT_RUN and not getattr(metric, "liveness", False):
            if judged.idle:
                reason = "idle"
            # WHY not for a recorded metric (PEP 0003): nothing recorded into a metric someone declared for their own code path
            # means that path has not run, which is a problem, not n/a.
            elif seen is not None and name not in seen and getter is not recorded:
                # WHY not applicable (2026-12-10): a field this part has never carried (robot_models' GenericServo reports no
                # temperature and no fault) is not a fault of the part. Its own record stays unknown (missing evidence is never
                # ok). Once the field has carried a value, its going missing again is real (NoSamples, which warns).
                judged = dataclasses.replace(judged, code="NotApplicable",
                                             message=f"this part has never reported {source_name(source_of(metric))}: "
                                                     "not applicable")
                reason = "not reported"
            elif judged.warming_up:
                reason = "warming up"
        member = _result(name, metric, judged, subject=f"{path}.{name}" if path else name, now=now, demote_legacy=gates is None)
        members.append(member)
        # WHY a metric with no gate stays out of the rollup (Zach: "You can track metrics without adding any gates on them"): it
        # can never warn or fail on its value, so its not_run (a field this part does not report) would only keep the part off
        # ok forever. Its own record still says unknown.
        if not rolls_up:
            continue
        if reason:
            waiting.append(f"{name} ({reason})")
        else:
            gating.append(member)
    summary = rollup(spec.rollup, gating)
    worst_member = next((m for m in gating if m.verdict == summary.verdict), None) if summary.verdict != PASS else None
    if worst_member is None and summary.verdict != PASS:  # e.g. a warn rollup from metrics that could not run
        worst_member = next((m for m in gating if m.verdict != PASS), None)
    culprits = [f"{m.subject.rsplit('.', 1)[-1]} {m.verdict} ({m.code})" for m in gating if m.verdict != PASS]
    passing = sum(m.verdict == PASS for m in gating)
    message = f"{passing} of {len(gating)} checks pass" + (f"; {', '.join(culprits)}" if culprits else "")
    if waiting:
        message += f"; not judged: {', '.join(waiting)}"
    summary = dataclasses.replace(summary, diagnostic="live.Rollup", subject=path, stamp=now, message=message,
                                  title=(f"{path} diagnostics" if path else spec.rollup.title)
                                  + (f" ({tick} tick)" if tick is not None else ""),
                                  code=worst_member.code if worst_member is not None else summary.code)
    return [summary, *members]


results = judge
"""The name of ``judge`` before 0.3.0."""


def to_diagnostic_record(result: Result, *, stamp: float, mode: str = "operational", expected_period_s: float = 1.0,
                         uptime_s: float = 0.0) -> Any:
    """One Result as a robot_msgs ``DiagnosticRecord`` (the flat record a like_keras port carries): level from the verdict
    (not_run -> unknown, never ok), the code, and one sentence with the number in it."""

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


def diagnose(spec: Diagnostics, dx_state: Mapping[str, Any], now: float, path: str = "", *, mode: str = "operational",
             expected_period_s: float = 1.0, uptime_s: float = 0.0, tick: str | None = None,
             computed: Mapping[str, Any] | None = None) -> list[Any]:
    """``judge`` as robot_msgs ``DiagnosticRecord``s: the rollup's first (path ``path``), then one per metric
    (``<path>.<metric>``). Pure: call it when you publish (a ~1 Hz callback), never on every read. ``tick`` judges one tick
    group only; set ``expected_period_s`` to that tick's period."""

    return [to_diagnostic_record(result, stamp=now, mode=mode, expected_period_s=expected_period_s, uptime_s=uptime_s)
            for result in judge(spec, dx_state, now, path, tick=tick, computed=computed)]


def health_of(record: Any) -> tuple[str, str]:
    """A rollup record (or Result) as like_keras ``health(level, code)``: unknown -> warn (never ok), its code kept."""

    level = getattr(record, "level", None)
    if level is None:  # a Result
        return HEALTH_OF[record.verdict], record.code
    return ("warn" if level == "unknown" else level), getattr(record, "code", "") or ("" if level == "ok" else "NotRun")


def metrics(results_: Sequence[Result]) -> dict[str, float]:
    """The numbers behind the records, ``{"<metric>.<reading>": value}`` (a metric's headline and its other readings), for a
    like_keras ``metrics`` port or robot_msgs ``Metrics.from_mapping``. A DiagnosticRecord is flat by design."""

    out: dict[str, float] = {}
    for result in results_[1:] if results_ and results_[0].diagnostic == "live.Rollup" else results_:
        name = result.subject.rsplit(".", 1)[-1]
        if result.value is not None:
            out[f"{name}.{result.metric}"] = float(result.value)
        for measure in result.measurements:
            if measure.value is not None:
                out[f"{name}.{measure.key}"] = float(measure.value)
    return out


def replay(spec: Diagnostics, readings: Iterable[Any], *, path: str = "", dx_hz: float | Mapping[str, float] = 1.0,
           now: Callable[[Any], float] | None = None, dx_state: dict[str, Any] | None = None,
           tick: str | None = None) -> Any:
    """Run a recording through the live calls: ``update`` on every reading, ``judge`` whenever ``1 / dx_hz`` s of the clock has
    passed since the last one (the first at the first reading), as a component's dx tick does. ``now(reading)`` is the clock
    (default: the reading's ``header.stamp``). Returns ``[(now, results), ...]``: one entry per tick.

    ``dx_hz={"fast": 10.0, "slow": 0.2}`` runs each tick group on its own rate in one pass and returns ``{tick: [...]}``. WHY
    one pass: ``readings`` may be a stream that can be read only once."""

    clock = now or (lambda reading: float(reading.header.stamp))
    state = dx_state if dx_state is not None else initial_state(spec)
    if isinstance(dx_hz, Mapping):
        if tick is not None:
            raise ValueError("give a rate per tick in dx_hz, or one tick with one rate, not both")
        for name in dx_hz:
            _group(spec, name)  # refuse a tick the spec does not have before reading anything
        periods = {name: 1.0 / float(hz) for name, hz in dx_hz.items()}
    else:
        periods = {tick: 1.0 / float(dx_hz)}
    out: dict[str | None, list[tuple[float, list[Result]]]] = {name: [] for name in periods}
    last: dict[str | None, float | None] = {name: None for name in periods}
    for reading in readings:
        t = clock(reading)
        state = update(spec, state, reading, t)
        for name, period in periods.items():
            if last[name] is None or t - last[name] >= period - 1e-9:
                out[name].append((t, judge(spec, state, t, path, tick=name)))
                last[name] = t
    return out if isinstance(dx_hz, Mapping) else out[tick]


class LiveDiagnostics:
    """Deprecated (0.5.0: a ``Diagnostics`` spec holds its own state: ``dx.update(reading)``, ``dx.get_state()``). The stateful
    holder over the pure functions, for code that would rather not thread ``dx_state`` through:
    ``dx.update(reading, now)``, ``dx.update_metric(name, value, now)`` from anywhere, ``dx.compute(now)``,
    ``dx.diagnose(now, path=)``; ``dx.state`` out and in (a like_keras component's get/set state).

    WHY (Zach, Daily Note 2026-12-11: "we can kinda like batch take all the state out and then batch add all the state back"):
    the functions stay pure underneath. ``lock=True`` serialises updates from several threads into one holder; without it, give
    each thread its own holder and ``merged`` them at compute time."""

    def __init__(self, spec: Diagnostics, state: dict[str, Any] | None = None, *, lock: bool = False) -> None:
        import warnings

        warnings.warn("LiveDiagnostics is deprecated (robot-diagnostics 0.5.0, PEP 0005): a spec holds its own state, so call "
                      "dx.update(reading) / dx.compute() / dx.get_state() on it", DeprecationWarning, stacklevel=2)
        self.spec = spec
        self.state = initial_state(spec) if state is None else state
        self._lock = threading.Lock() if lock else None

    def _apply(self, fn: Callable[..., dict[str, Any]], *args: Any) -> None:
        if self._lock is None:
            self.state = fn(self.spec, self.state, *args)
        else:
            with self._lock:
                self.state = fn(self.spec, self.state, *args)

    def update(self, reading: Any, now: float) -> None:
        self._apply(update, reading, now)

    def update_metric(self, name: str, value: Any, now: float) -> None:
        self._apply(update_metric, name, value, now)

    def compute(self, now: float, *, tick: str | None = None) -> dict[str, Any]:
        return compute(self.spec, self.state, now, tick=tick)

    def judge(self, now: float, path: str = "", *, tick: str | None = None) -> list[Result]:
        return judge(self.spec, self.state, now, path, tick=tick)

    def diagnose(self, now: float, path: str = "", **kwargs: Any) -> list[Any]:
        return diagnose(self.spec, self.state, now, path, **kwargs)

    def merged(self, *others: LiveDiagnostics) -> LiveDiagnostics:
        """A new holder with this one's state merged with the others' (every holder left as it was)."""

        return LiveDiagnostics(self.spec, merge_states(self.spec, self.state, *(other.state for other in others)))

    def reset(self) -> None:
        self.state = initial_state(self.spec)


__all__ = ["HEALTH_OF", "LiveDiagnostics", "SCHEMA", "compute", "diagnose", "health_of", "initial_state", "judge", "merge_states",
           "metrics", "observe", "record", "replay", "results", "ticks", "to_diagnostic_record", "update", "update_metric"]
