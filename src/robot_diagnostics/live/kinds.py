"""A spec's metrics: robot_metrics' plain statistics (``robot_metrics.stats``) bound to where their values come from.

    from robot_diagnostics.live import BoxChart, Rate
    temperature = BoxChart(source="temperature", unit="Cel")     # robot_metrics.stats.BoxChart + where it reads its value
    rate = Rate(source="header.stamp", tick="fast")              # ... and which dx tick publishes it

Each kind here IS the robot_metrics stat (same fields, same pure ``empty`` / ``update`` / ``merge`` / ``compute``), plus the
wiring the stat must not carry (seam review 2026-12-11: "``source=`` is wiring only ... not part of a Stat's identity"):

- ``source``: a path into each reading (``"temperature"``, ``"color.header.stamp"``, ``"[cpu_percent]"``, ``"position[1]"``),
  a getter ``reading -> value``, None (the reading itself: a heartbeat), or ``recorded`` (fed by ``update_metric`` only);
- ``title`` (empty = the field name) and ``tick`` (the dx tick group that publishes it, PEP 0003).

Thresholds do not live here: they are the spec's ``gates`` (``live.gates``, PEP 0004). For the specs written before 0.3.0 a
kind still takes its old inline thresholds (``max=``, ``limits=``, ``max_gap=``, a ``Flags`` code table, ``limits_from=``):
each one becomes a gate on that reading, overriding the spec's gate of the same name. And each keeps the old task methods
(``start`` / ``step`` / ``judge``) as aliases, so a custom task kind and code written against PEP 0002 keep working.
"""

from __future__ import annotations

import dataclasses
import operator
import re
from dataclasses import dataclass, field
from typing import Any, Callable, ClassVar, Protocol, runtime_checkable

from robot_metrics import stats

from ..core import FAIL, NOT_RUN, PASS, WARN, Measure, Thresholds, worst
from .gates import (LIVE_LIMIT_SOURCES, NON_GATING, Gate, Judged, Levels, Outcome, judge_gate)

IDLE = stats.IDLE
DEGREES_PER_RADIAN = stats.DEGREES_PER_RADIAN
display = stats.display

Source = str | Callable[[Any], Any] | None
"""Where a metric reads its value: a path into the reading, a getter ``reading -> value``, None (the reading itself), or
``recorded`` (fed by ``update_metric`` alone)."""

DEFAULT_TICK = "dx"
"""The tick group of a metric that names none: the part's one dx tick (``dx_hz``, 1 Hz by default)."""


# ---------------------------------------------------------------------------------------------------- sources

_TOKEN = re.compile(r"\.?([A-Za-z_][A-Za-z0-9_]*)|\[([^\]]+)\]")


def compile_source(source: Source) -> Callable[[Any], Any] | None:
    """A source as a getter ``reading -> value``. A plain dotted path is ``operator.attrgetter`` (C speed); ``[k]`` indexes (an
    int) or keys (anything else, unquoted: ``[cpu_percent]``, which robot_msgs ``Metrics`` answers by name)."""

    if source is None or callable(source):
        return source
    if not isinstance(source, str) or not source:
        raise TypeError(f"a metric source is a path string, a getter or None, got {source!r}")
    if "[" not in source:
        return operator.attrgetter(source)
    steps: list[tuple[str, Any]] = []
    position = 0
    for match in _TOKEN.finditer(source):
        if match.start() != position:
            break
        position = match.end()
        name, key = match.groups()
        if name is not None:
            steps.append(("attr", name))
        else:
            key = key.strip().strip("'\"")
            steps.append(("item", int(key) if re.fullmatch(r"-?\d+", key) else key))
    if position != len(source) or not steps:
        raise ValueError(f"source {source!r} is not a path like 'a.b', 'a[0]' or '[name]'")

    def get(reading: Any) -> Any:
        for kind, key in steps:
            reading = getattr(reading, key) if kind == "attr" else reading[key]
        return reading

    return get


def recorded(reading: Any) -> None:
    """The source of a metric fed only by ``update_metric`` (a callback, a publisher, any code path), never by ``update``.

    WHY a sentinel getter and not None or a string (PEP 0003): None already means "the reading itself" (a heartbeat) and any
    string is a path into the reading, so ``update`` would also feed the metric and count every event twice."""

    return None


def source_name(source: Source) -> str:
    """How a source is shown: the path, a getter's qualified name, ``"reading"`` or ``"recorded"``."""

    if source is None:
        return "reading"
    if source is recorded:
        return "recorded"
    if callable(source):
        return f"{getattr(source, '__module__', '')}.{getattr(source, '__qualname__', repr(source))}".lstrip(".")
    return source


def source_of(metric: Any) -> Source:
    """A field's source: its ``source``, or ``recorded`` for a plain robot_metrics stat (no wiring: fed by ``update_metric``)."""

    return getattr(metric, "source", recorded) if hasattr(metric, "source") else recorded


def tick_of(metric: Any) -> str:
    """The tick group a metric is judged in: its ``tick``, or ``DEFAULT_TICK`` for a kind without one."""

    return getattr(metric, "tick", None) or DEFAULT_TICK


def is_metric(value: Any) -> bool:
    """True for a stat (``empty`` / ``update`` / ``compute``) or an old-style task kind (``start`` / ``step`` / ``judge``)."""

    if all(callable(getattr(value, name, None)) for name in ("empty", "update", "compute")) and not isinstance(value, type):
        return True
    return all(callable(getattr(value, name, None)) for name in ("start", "step", "judge")) and hasattr(value, "source")


is_task = is_metric
"""Deprecated name of ``is_metric`` (PEP 0004: "Task" went)."""


@runtime_checkable
class TaskKind(Protocol):
    """An old-style task kind (PEP 0002), still accepted in a spec: pure data with ``source`` and three pure methods
    (``start() -> state``, ``step(state, value, now) -> state``, ``judge(state, now) -> Judged``). New code writes a stat
    (``robot_metrics.stats.Stat``) and a gate instead."""

    source: Source

    def start(self) -> Any: ...

    def step(self, state: Any, value: Any, now: float) -> Any: ...

    def judge(self, state: Any, now: float) -> Judged: ...


# ---------------------------------------------------------------------------------------------------- what a function sees


@dataclass(frozen=True)
class Window:
    """What a ``Check``'s (or any ``Samples`` gate's) function sees: the samples in its window, oldest first, and the clock.
    ``values[i]`` was recorded at ``stamps[i]`` on the caller's clock."""

    values: tuple
    stamps: tuple
    now: float

    def __len__(self) -> int:
        return len(self.values)

    @property
    def latest(self) -> Any:
        return self.values[-1] if self.values else None

    @property
    def age(self) -> float | None:
        return self.now - self.stamps[-1] if self.stamps else None

    def numbers(self) -> list[float]:
        return [x for x in (stats.number(v) for v in self.values) if x is not None]

    @classmethod
    def of(cls, result: stats.StatResult, now: float) -> Window:
        return cls(values=tuple(result.samples), stamps=tuple(result.stamps), now=now)


# ---------------------------------------------------------------------------------------------------- judging one metric


def _measurements(result: stats.StatResult) -> tuple[Measure, ...]:
    return tuple(Measure(name, value, result.unit_of(name)) for name, value in result.readings
                 if name != result.reading and isinstance(value, (int, float)) and not isinstance(value, bool))


def headline_of(metric: Any) -> str:
    return getattr(metric, "reading", "value")


def merged_gates(metric: Any, block: list[tuple[str | None, Gate]]) -> list[tuple[str | None, Gate]]:
    """The gates that judge ``metric``: the spec's block for it, with the metric's own inline thresholds (the pre-0.3.0 shape)
    replacing the block's gate on the same reading. An inline threshold is owned by the metric's ``limits_from`` when set,
    else by the block gate it replaces, else by the kind's default (``none`` for a number: shown, not rolled up)."""

    inline = metric.inline_gates() if hasattr(metric, "inline_gates") else []
    if not inline:
        return block
    headline = headline_of(metric)
    out = list(block)
    for reading, judge in inline:
        key = reading or headline
        at = next((i for i, (r, _) in enumerate(out) if (r or headline) == key), None)
        owner = getattr(metric, "limits_from", None) or (out[at][1].owner if at is not None else metric.default_owner)
        gate = dataclasses.replace(judge, owner=owner) if isinstance(judge, Gate) else Gate(judge, owner=owner)
        if at is None:
            out.append((reading, gate))
        else:
            out[at] = (reading, gate)
    return out


def judge_metric(metric: Any, result: stats.StatResult, gates: list[tuple[str | None, Gate]], *, now: float,
                 demote: bool = True) -> Judged:
    """One metric's computed result through its gates: the worst gate decides, the first gate with that verdict names the code
    (and its reading, for a box chart: ``MaxAboveWarnLimit``). A metric with no gate is shown as it is (pass with a value,
    not_run without). ``demote``: an agent's or a proposed gate's fail becomes a warning (``Proposed...``)."""

    label = metric.label() if hasattr(metric, "label") else "value"
    if not gates:
        return Judged(PASS if result.ok else NOT_RUN, result.value, result.unit, result.reading, Thresholds(),
                      "" if result.ok else result.reason, result.message, _measurements(result), warming_up=result.warming_up,
                      idle=result.idle)
    window = Window.of(result, now) if isinstance(metric, stats.Samples) else None
    outcomes: list[Outcome] = []
    for reading, gate in gates:
        if not result.ok and gate.needs_value:
            outcome = Outcome(NOT_RUN, result.reason)
        else:
            outcome = judge_gate(gate, reading, result, kind=metric, label=label, window=window)
        if demote and outcome.verdict == FAIL and gate.owner in NON_GATING:
            # defaults.py's rule (Zach's for the catalog): an agent's or a proposed threshold shows but never gates
            outcome = dataclasses.replace(outcome, verdict=WARN, code=f"Proposed{outcome.code}",
                                          note=outcome.note + f" (the limit is {gate.owner}: it warns, never fails, until you "
                                                              "set your own)")
        outcomes.append(outcome)
    verdict = worst(o.verdict for o in outcomes)
    culprit = next(o for o in outcomes if o.verdict == verdict)
    if culprit.judged is not None:
        return culprit.judged
    limits = next((o.limits for o in outcomes if o.limits is not None), None) or Thresholds()
    message = culprit.message if culprit.message is not None else result.message
    if culprit.metric in ("check", "value"):  # a custom function's own number (or none), as PEP 0003's Check reported it
        value, reading, measurements = culprit.value, culprit.metric, culprit.measurements
    else:
        value, reading = result.value, result.reading
        measurements = culprit.measurements or _measurements(result)
    return Judged(verdict, value, result.unit, reading, limits, culprit.code if verdict != PASS else "", message + culprit.note,
                  measurements, warming_up=result.warming_up, idle=result.idle)


# ---------------------------------------------------------------------------------------------------- the binding


@dataclass(frozen=True)
class Bound:
    """The wiring every kind here adds to its robot_metrics stat (never part of the stat's own math)."""

    source: Source = None
    title: str = ""
    # WHY a field on the metric, not a {tick: [names]} mapping on the spec (PEP 0003): a metric says where it is judged beside
    # what it measures, and moving one is the same ``dataclasses.replace`` as any other change.
    tick: str = DEFAULT_TICK
    # The pre-0.3.0 owner of the metric's inline thresholds (his | his code | agent | proposed | none | contract); None = the
    # owner of the spec gate it replaces. New specs say who set a gate on the gate (``proposed(...)``).
    limits_from: str | None = None

    default_owner: ClassVar[str] = "none"

    def __post_init__(self) -> None:
        super().__post_init__()  # the stat's own checks (window_s, buckets, ...)
        if not isinstance(self.tick, str) or not self.tick:
            raise ValueError(f"tick is a non-empty group name, got {self.tick!r}")
        if self.limits_from is not None and self.limits_from not in LIVE_LIMIT_SOURCES:
            raise ValueError(f"limits_from {self.limits_from!r} not in {LIVE_LIMIT_SOURCES}")
        compile_source(self.source)  # a malformed path is refused when the spec is built, not on the first read

    def label(self) -> str:
        return source_name(self.source)

    def inline_gates(self) -> list[tuple[str | None, Any]]:
        return []

    # ---- the old task methods (PEP 0002), kept as aliases
    def start(self) -> Any:
        return self.empty()

    def step(self, state: Any, value: Any, now: float) -> Any:
        return self.update(state, value, now)

    def judge(self, state: Any, now: float) -> Judged:
        """This metric judged by its own inline thresholds alone (no spec gates, no demotion): the old ``task.judge``."""

        return judge_metric(self, self.compute(state, now), merged_gates(self, []), now=now, demote=False)


def _limits(*pairs: tuple[str | None, Any]) -> list[tuple[str | None, Any]]:
    return [(reading, judge) for reading, judge in pairs if judge is not None]


@dataclass(frozen=True)
class Value(Bound, stats.Value):
    """``robot_metrics.stats.Value`` bound to a source: the latest value and its age."""

    limits: Thresholds | None = None

    def inline_gates(self):
        return _limits((None, self.limits))


@dataclass(frozen=True)
class BoxChart(Bound, stats.BoxChart):
    """``robot_metrics.stats.BoxChart`` bound to a source: min, max, mean, std, rms, p50 / p90 / p95 over the window."""

    min: Thresholds | None = None
    max: Thresholds | None = None
    mean: Thresholds | None = None
    std: Thresholds | None = None

    def inline_gates(self):
        return _limits(("max", self.max), ("min", self.min), ("mean", self.mean), ("std", self.std))

    def stats(self, state: Any, now: float) -> dict[str, float] | None:
        """n, min, max, mean, std, rms and the percentiles over the window; None when it is empty."""

        result = self.compute(state, now)
        return result.as_dict() if result.ok else None


@dataclass(frozen=True)
class Counter(Bound, stats.Counter):
    """``robot_metrics.stats.Counter`` bound to a source: hits in the window, or a cumulative counter's rise."""

    limits: Thresholds | None = None

    def inline_gates(self):
        return _limits((None, self.limits))

    def _what(self) -> str:
        return self.what()


@dataclass(frozen=True)
class Percent(Bound, stats.Percent):
    """``robot_metrics.stats.Percent`` bound to a source: the share of readings that hit, in %."""

    limits: Thresholds | None = None

    def inline_gates(self):
        return _limits((None, self.limits))


@dataclass(frozen=True)
class Rate(Bound, stats.Rate):
    """``robot_metrics.stats.Rate`` bound to a stamp: readings per second and the longest gap."""

    source: Source = "header.stamp"
    limits: Thresholds | None = None   # Hz
    max_gap: Thresholds | None = None  # s

    def inline_gates(self):
        return _limits((None, self.limits), ("max_gap", self.max_gap))


@dataclass(frozen=True)
class Staleness(Bound, stats.Staleness):
    """``robot_metrics.stats.Staleness`` bound to a source: how long it has held the same value."""

    source: Source = "header.stamp"
    limits: Thresholds | None = None
    # WHY: Staleness and Heartbeat are how a part that never answers, or stopped, is caught, so their not_run always counts in
    # the rollup (never "warming up", never "not applicable"). Any kind may declare the same.
    liveness: ClassVar[bool] = True

    def inline_gates(self):
        return _limits((None, self.limits))


@dataclass(frozen=True)
class Heartbeat(Staleness, stats.Heartbeat):
    """``robot_metrics.stats.Heartbeat`` over whole readings: how long ago the last one arrived."""

    source: Source = None


@dataclass(frozen=True)
class Trend(Bound, stats.Trend):
    """``robot_metrics.stats.Trend`` bound to a source: the least-squares slope over the window, per second."""

    limits: Thresholds | None = None

    def inline_gates(self):
        return _limits((None, self.limits))


@dataclass(frozen=True)
class Flags(Bound, stats.Flags):
    """``robot_metrics.stats.Flags`` bound to a source: the latest code and every code flagged in the window. ``code`` is the
    record code's first segment ("" = the field name in CamelCase). The pre-0.3.0 inline table (``warn`` / ``error`` /
    ``unlisted`` / ``names``) is a ``Levels`` gate; new specs put ``levels(...)`` in the gates block."""

    code: str = ""
    warn: tuple | None = None
    error: tuple | None = None
    unlisted: str | None = None
    names: tuple = ()

    default_owner: ClassVar[str] = "contract"

    def __post_init__(self) -> None:
        super().__post_init__()
        if self.unlisted is not None and self.unlisted not in ("ok", "warn", "error"):
            raise ValueError(f"unlisted is ok, warn or error, got {self.unlisted!r}")

    def table(self) -> Levels:
        return Levels(warn=tuple(self.warn or ()), error=tuple(self.error or ()), unlisted=self.unlisted or "error",
                      names=tuple(self.names))

    def inline_gates(self):
        if self.warn is None and self.error is None and self.unlisted is None:
            return []
        return [(None, self.table())]

    def classify(self, value: Any) -> tuple[int, Any]:
        """(rank, code) of one reading's value by the inline table: rank 0 ok, 1 warn, 4 error."""

        code = self.codes(value)
        if code is None:
            return 0, None
        return self.table().classify(code, self.ok)


@dataclass(frozen=True)
class Check(Bound, stats.Samples):
    """Any module-level function of the window as a check (ROS ``FunctionDiagnosticTask``, PEP 0003): ``fn(window: Window)``
    returns a ``Judged``, ``(level, message)`` / ``(level, code, message)``, a number (judged against ``limits``), a bool or
    None. A ``Samples`` stat plus a custom gate in one field; fed by ``update_metric`` by default (``source=recorded``).
    ``needs_samples=False`` calls ``fn`` on an empty window too."""

    fn: Callable[[Window], Any] | None = None
    source: Source = recorded
    limits: Thresholds = field(default_factory=Thresholds)
    needs_samples: bool = True

    # WHY "his code": the verdict comes from a function in the caller's code, so it gates the rollup and may fail.
    default_owner: ClassVar[str] = "his code"

    def __post_init__(self) -> None:
        super().__post_init__()
        if not callable(self.fn):
            raise TypeError("Check needs fn: a module-level function fn(window) -> verdict")
        Gate(self.fn)  # refuses a lambda or a nested function, as before

    def inline_gates(self):
        return [(None, Gate(self.fn, owner=self.limits_from or self.default_owner, thresholds=self.limits,
                            needs_value=self.needs_samples))]

    def window(self, state: Any, now: float) -> Window:
        """The samples inside the window ending at ``now``."""

        return Window.of(self.compute(state, now), now)


KINDS = (Value, BoxChart, Counter, Percent, Rate, Staleness, Heartbeat, Flags, Trend, Check)

__all__ = ["BoxChart", "Bound", "Check", "Counter", "DEFAULT_TICK", "DEGREES_PER_RADIAN", "Flags", "Heartbeat", "IDLE", "KINDS",
           "Percent", "Rate", "Source", "Staleness", "TaskKind", "Trend", "Value", "Window", "compile_source", "display",
           "headline_of", "is_metric", "is_task", "judge_metric", "merged_gates", "recorded", "source_name", "source_of",
           "tick_of"]
