"""The task kinds of live diagnostics: each one is pure data (a frozen dataclass) plus three pure methods.

A task reads one ``source`` of every reading (``"temperature"``, ``"header.stamp"``, ``"[cpu_percent]"`` or a small getter),
folds it into a little plain-data state on every read (``step``: cheap, no statistics), and is judged only when a record is
about to be published (``judge``: the statistics and the thresholds). WHY split (Zach's old lk design, ``how-to-make-functional.md``
§"Diagnostics Integration": "Aggregation - Collect information at high frequency as operations occur; Computation - Calculate
statistics only when needed (e.g., on tick or when requested)"; Daily Note 2026-12-10: "you split like the logging of the data and
then the computation you only need to compute when you are gonna publish").

The kinds, ported from his ``v2/common_tasks.py`` (BoxChartTask, ValueTask, CounterTask, PercentTask, EventPeriodTask):

| kind        | step keeps                                   | judge reads                                   |
|-------------|----------------------------------------------|-----------------------------------------------|
| `Value`     | the latest value                             | it, against `limits`                          |
| `BoxChart`  | per time bucket: n, mean, M2, min, max       | min / max / mean / std over the window        |
| `Counter`   | per bucket: how many readings hit (or a counter's increase) | the count over the window      |
| `Percent`   | per bucket: readings and hits                | the share of hits, in %                       |
| `Rate`      | per bucket: intervals, their sum and the longest | readings per second and the longest gap   |
| `Staleness` | when the value last changed                  | how long ago that was                         |
| `Heartbeat` | when the last reading arrived                | how long ago that was                         |
| `Flags`     | the latest code; per bucket the worst code   | a code now (its level), or one seen in the window (warn) |
| `Check`     | the window's samples (bounded)               | your function of them (ROS FunctionDiagnosticTask) |

Thresholds are ``core.Limits`` and are judged by ``core.judge``, the same rule every offline check uses (a value equal to a bound is
inside it; no value is not_run). Windows are ``window_s`` of the caller's clock split into ``buckets`` buckets, so a read costs the same
at 10 Hz or 10 kHz and the state never grows: WHY buckets and not a deque of samples (his old ``make_queue``): a sample queue is a list
that grows with the rate and is copied on every pure update; a bucket holds five numbers whatever the rate. The window a judgement
sees is the current bucket plus the ``buckets - 1`` before it, so between ``window_s * (1 - 1/buckets)`` and ``window_s`` of data.

A task's state is plain data (lists, floats, ints, strings, None): it is part of ``dx_state``, which round-trips through a
component's get/set state and through JSON.

**Where values come from.** ``observe`` feeds every task its ``source`` of a whole reading; ``engine.record`` feeds one named
task one value from anywhere (a callback, a publisher). A task whose ``source`` is ``recorded`` is fed by ``record`` only.

**When it is judged.** Every task belongs to a tick group (``tick``, default ``DEFAULT_TICK``); ``diagnose(..., tick="fast")``
judges one group, so one spec can publish its fast checks at 10 Hz and its slow ones at 0.2 Hz (PEP 0003).

**Your own kind.** Any frozen dataclass with ``source`` and these three methods is a task (``TaskKind``):
``start() -> state``, ``step(state, value, now) -> new state`` (never mutate ``state``; ``value`` is None when the reading did not
carry the source), ``judge(state, now) -> Judged``. See docs/how-to/custom-task-kind.md.
"""

from __future__ import annotations

import math
import operator
import re
from dataclasses import dataclass, field
from typing import Any, Callable, ClassVar, Protocol, runtime_checkable

from ..core import FAIL, NOT_RUN, PASS, RANK, WARN, Limits, Measure, judge, worst
from ..defaults import LIMIT_SOURCES

Source = str | Callable[[Any], Any] | None
"""Where a task reads its number: a path into the reading (``"temperature"``, ``"color.header.stamp"``, ``"[cpu_percent]"``,
``"position[1]"``), a getter ``reading -> value``, or None (the reading itself: a heartbeat)."""

# WHY "contract" beside defaults.LIMIT_SOURCES: a fault code table can come from the reading type itself (robot_msgs ServoState:
# "fault ... with 0 = no fault"; CanBusStatus: ISO 11898-1 bus states), which is neither Zach's number nor an agent's.
LIVE_LIMIT_SOURCES = LIMIT_SOURCES + ("contract",)
NON_GATING = ("agent", "proposed")
"""Where a threshold came from decides whether it may fail (defaults.py's rule, Zach's for the catalog: an agent's or a proposed
limit shows but never gates). ``engine.results`` reports such a fail as a warning whose code says ``Proposed``."""


@dataclass(frozen=True)
class Judged:
    """What a task says when it is judged: the verdict and the numbers behind it. ``code`` is the reason without the task's prefix
    (``"MaxAboveWarnLimit"``); the engine prefixes it with the task's name (``"Temperature.MaxAboveWarnLimit"``)."""

    verdict: str
    value: float | int | None
    unit: str
    metric: str = "value"
    limits: Limits = field(default_factory=Limits)
    code: str = ""
    message: str = ""
    measurements: tuple[Measure, ...] = ()
    # WHY (2026-12-10): a task that has had readings but not yet enough to judge (one stamp is no rate) is warming up. Its own
    # record stays not_run (missing evidence is never ok), but it stays out of the part's rollup, so a healthy part reads ok
    # after its first read. A task kind sets it only where more readings of the same kind will settle the judgement.
    warming_up: bool = False
    # WHY (2026-12-11, plug-in launcher): a task whose part says it is idle (a camera opened read-only, not streaming) has
    # nothing to judge, and that is not a fault. Its own record stays not_run (code "Idle"); the part's rollup leaves it out.
    idle: bool = False


#: What a source gives for a reading its part marks as idle (``header.meta["stream"] == "idle"``): see ``stream_stamp``.
IDLE = "idle"


@runtime_checkable
class TaskKind(Protocol):
    """A task kind: pure data with three pure methods (see the module docstring)."""

    source: Source

    def start(self) -> Any: ...

    def step(self, state: Any, value: Any, now: float) -> Any: ...

    def judge(self, state: Any, now: float) -> Judged: ...


def is_task(value: Any) -> bool:
    """True for anything that answers the TaskKind protocol (a stock kind or your own)."""

    return all(callable(getattr(value, name, None)) for name in ("start", "step", "judge")) and hasattr(value, "source")


# ---------------------------------------------------------------------------------------------------- sources

_TOKEN = re.compile(r"\.?([A-Za-z_][A-Za-z0-9_]*)|\[([^\]]+)\]")


def compile_source(source: Source) -> Callable[[Any], Any] | None:
    """A source as a getter ``reading -> value``. A plain dotted path is ``operator.attrgetter`` (C speed); ``[k]`` indexes (an
    int) or keys (anything else, unquoted: ``[cpu_percent]``, which robot_msgs ``Metrics`` answers by name)."""

    if source is None or callable(source):
        return source
    if not isinstance(source, str) or not source:
        raise TypeError(f"a task source is a path string, a getter or None, got {source!r}")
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
    """The source of a task fed only by ``engine.record`` (from a callback, a publisher, any code path), never by ``observe``.

    WHY a sentinel getter and not None or a string (PEP 0003): None already means "the reading itself" (a heartbeat) and any
    string is a path into the reading, so ``observe`` would also feed the task and count every event twice. ``observe`` skips
    a task whose source is this function; were it called, it returns None (no sample) anyway."""

    return None


def source_name(source: Source) -> str:
    """How a source is shown and stored in a Result's config: the path, a getter's qualified name, or ``"reading"``."""

    if source is None:
        return "reading"
    if source is recorded:
        return "recorded"
    if callable(source):
        return f"{getattr(source, '__module__', '')}.{getattr(source, '__qualname__', repr(source))}".lstrip(".")
    return source


def _number(value: Any) -> float | None:
    """A finite float, or None (no value, NaN, or not a number)."""

    if value is None or isinstance(value, str):
        return None
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    return number if math.isfinite(number) else None


DEGREES_PER_RADIAN = 180.0 / math.pi


def display(unit: str) -> tuple[float, str]:
    """(factor, unit) a value in ``unit`` is shown with: angles and angular rates in degrees (``rad`` -> ``deg``, ``rad/s`` ->
    ``deg/s``, ``mrad`` -> ``deg``), anything else as it is. WHY (Zach, 2026-11-11, feedback_angles_in_degrees): angles shown to a
    person are degrees, never rad or mrad; arrays, state and Results stay SI, and only a message converts, where it is built."""

    for prefix, factor in (("mrad", DEGREES_PER_RADIAN / 1000.0), ("rad", DEGREES_PER_RADIAN)):
        if unit == prefix or unit.startswith(prefix + "/"):
            return factor, "deg" + unit[len(prefix):]
    return 1.0, unit


def _fmt(value: float | int | None, unit: str = "") -> str:
    if value is None:
        return "none"
    factor, unit = display(unit)
    if factor != 1.0:
        value = float(value) * factor
    text = f"{value:.4g}" if isinstance(value, float) else str(value)
    return f"{text} {unit}".rstrip() if unit and unit != "1" else text


# ---------------------------------------------------------------------------------------------------- the window

DEFAULT_TICK = "dx"
"""The tick group of a task that names none: the part's one dx tick (``dx_hz``, 1 Hz by default), as before PEP 0003."""


def tick_of(task: Any) -> str:
    """The tick group a task is judged in: its ``tick``, or ``DEFAULT_TICK`` for a kind without one (yours, written before)."""

    return getattr(task, "tick", None) or DEFAULT_TICK


@dataclass(frozen=True)
class Task:
    """What every stock kind has. ``title`` empty = the field name; ``limits_from`` = where its thresholds came from
    (his | his code | agent | proposed | none | contract), shown in the reference and deciding whether a fail may fail."""

    source: Source = None
    unit: str = "1"
    title: str = ""
    limits_from: str = "none"
    window_s: float = 10.0  # WHY 10 s: his BoxChartTask's default queue was 10 values at 1 Hz ticks; 10 s keeps the same span
    buckets: int = 10
    # WHY a field on the task, not a {tick: [task names]} mapping on the spec (PEP 0003): a task then says where it is judged
    # beside what it judges, a subclass declares it inline, and moving one is the same ``dataclasses.replace`` as changing a
    # threshold; a mapping would be a second list of names to keep in step with the fields.
    tick: str = DEFAULT_TICK

    def __post_init__(self) -> None:
        if not isinstance(self.tick, str) or not self.tick:
            raise ValueError(f"tick is a non-empty group name, got {self.tick!r}")
        if self.limits_from not in LIVE_LIMIT_SOURCES:
            raise ValueError(f"limits_from {self.limits_from!r} not in {LIVE_LIMIT_SOURCES}")
        if not (self.window_s > 0 and math.isfinite(self.window_s)):
            raise ValueError(f"window_s must be > 0 s, got {self.window_s}")
        if int(self.buckets) < 1:
            raise ValueError(f"buckets must be >= 1, got {self.buckets}")
        compile_source(self.source)  # a malformed path is refused when the spec is built, not on the first read

    @property
    def width(self) -> float:
        return self.window_s / self.buckets

    def _index(self, now: float) -> int:
        return math.floor(now / self.width)

    def _live(self, buckets: list, now: float) -> list:
        """The buckets inside the window ending at ``now``."""

        first = self._index(now) - self.buckets + 1
        return [b for b in buckets if b[0] >= first]

    def _push(self, buckets: list, now: float, fresh: list, merge: Callable[[list], list]) -> list:
        """A new bucket list with the reading folded in: ``merge(last)`` when it lands in the newest bucket, else ``fresh``
        appended and the buckets that left the window dropped. Never mutates ``buckets``."""

        index = self._index(now)
        if buckets and buckets[-1][0] == index:
            return buckets[:-1] + [merge(buckets[-1])]
        first = index - self.buckets + 1
        kept = buckets if not buckets or buckets[0][0] >= first else [b for b in buckets if b[0] >= first]
        return kept + [[index, *fresh]]


def _window_text(task: Task) -> str:
    return f"the last {task.window_s:g} s"


# ---------------------------------------------------------------------------------------------------- Value

@dataclass(frozen=True)
class Value(Task):
    """The latest value against ``limits`` (his ValueTask). For a slow number whose newest reading is the truth."""

    limits: Limits = field(default_factory=Limits)

    def start(self) -> Any:
        return None

    def step(self, state: Any, value: Any, now: float) -> Any:
        number = _number(value)
        return state if number is None else [now, number]

    def judge(self, state: Any, now: float) -> Judged:
        if state is None:
            return Judged(NOT_RUN, None, self.unit, "latest", self.limits, "NoSamples", "no reading yet")
        seen, number = state
        verdict, code = judge(number, self.limits)
        return Judged(verdict, number, self.unit, "latest", self.limits, code,
                      f"{_fmt(number, self.unit)}, {_fmt(now - seen)} s ago", (Measure("age", now - seen, "s"),))


# ---------------------------------------------------------------------------------------------------- BoxChart

@dataclass(frozen=True)
class BoxChart(Task):
    """min / max / mean / std over the window against four ``Limits`` (his BoxChartTask; offline twin: ``stock.box``).
    ``headline`` names the statistic shown as the value; the worst statistic decides the verdict."""

    min: Limits = field(default_factory=Limits)
    max: Limits = field(default_factory=Limits)
    mean: Limits = field(default_factory=Limits)
    std: Limits = field(default_factory=Limits)
    headline: str = "max"

    def __post_init__(self) -> None:
        super().__post_init__()
        if self.headline not in ("min", "max", "mean", "std"):
            raise ValueError(f"headline {self.headline!r} is one of min, max, mean, std")

    def start(self) -> Any:
        return []

    def step(self, state: Any, value: Any, now: float) -> Any:
        x = _number(value)
        if x is None:
            return state

        def merge(last: list) -> list:  # Welford's update: one pass, numerically stable
            index, n, mean, m2, low, high = last
            n += 1
            delta = x - mean
            mean += delta / n
            return [index, n, mean, m2 + delta * (x - mean), low if low < x else x, high if high > x else x]

        return self._push(state, now, [1, x, 0.0, x, x], merge)

    def stats(self, state: Any, now: float) -> dict[str, float] | None:
        """n, min, max, mean, std (population, as numpy's) over the window; None when it is empty. Buckets merge by Chan's rule."""

        n, mean, m2, low, high = 0, 0.0, 0.0, math.inf, -math.inf
        for _, bn, bmean, bm2, blow, bhigh in self._live(state, now):
            total = n + bn
            delta = bmean - mean
            mean += delta * bn / total
            m2 += bm2 + delta * delta * n * bn / total
            n, low, high = total, min(low, blow), max(high, bhigh)
        if n == 0:
            return None
        return {"n": n, "min": low, "max": high, "mean": mean, "std": math.sqrt(max(m2, 0.0) / n)}

    def judge(self, state: Any, now: float) -> Judged:
        limits = getattr(self, self.headline)
        stats = self.stats(state, now)
        if stats is None:
            return Judged(NOT_RUN, None, self.unit, self.headline, limits, "NoSamples", f"no reading in {_window_text(self)}")
        judged = {name: judge(stats[name], getattr(self, name)) for name in ("max", "min", "mean", "std")}
        verdict = worst(v for v, _ in judged.values())
        culprit = next((name for name, (v, _) in judged.items() if v == verdict), self.headline)
        code = "" if verdict == PASS else f"{culprit.capitalize()}{judged[culprit][1]}"
        factor, shown = display(self.unit)
        message = (f"min {_fmt(stats['min'] * factor)}, max {_fmt(stats['max'] * factor)}, mean {_fmt(stats['mean'] * factor)}, "
                   f"std {_fmt(stats['std'] * factor)} {shown} over {stats['n']} readings in {_window_text(self)}")
        if verdict != PASS:
            message += f" ({culprit} {_fmt(stats[culprit], self.unit)} out of {_bounds(getattr(self, culprit), self.unit)})"
        return Judged(verdict, stats[self.headline], self.unit, self.headline, limits, code, message,
                      tuple(Measure(name, stats[name], self.unit) for name in ("min", "max", "mean", "std") if name != self.headline)
                      + (Measure("n", stats["n"]),))


def _bounds(limits: Limits, unit: str = "") -> str:
    factor, shown = display(unit)

    def bound(value: float | None) -> str:
        return _fmt(None if value is None else value * factor)

    parts = []
    if limits.warn_low is not None or limits.warn_high is not None:
        parts.append(f"warn [{bound(limits.warn_low)}, {bound(limits.warn_high)}]")
    if limits.error_low is not None or limits.error_high is not None:
        parts.append(f"error [{bound(limits.error_low)}, {bound(limits.error_high)}]")
    return (", ".join(parts) + (f" {shown}" if parts and shown and shown != "1" else "")) or "no limits"


# ---------------------------------------------------------------------------------------------------- hits: Counter, Percent

@dataclass(frozen=True)
class _Hits(Task):
    """A reading "hits" when its value is above ``above`` or below ``below`` (of its magnitude when ``absolute``); with neither
    set, when it is truthy (non-zero, non-empty)."""

    above: float | None = None
    below: float | None = None
    absolute: bool = False
    source_unit: str = ""  # the unit of the source's values (SI), so ``above`` / ``below`` show in it: rad/s shows as deg/s

    def hit(self, value: Any) -> bool:
        if self.above is None and self.below is None:
            return bool(value)
        x = _number(value)
        if x is None:
            return False
        if self.absolute:
            x = abs(x)
        return (self.above is not None and x > self.above) or (self.below is not None and x < self.below)

    def _what(self) -> str:
        source = source_name(self.source)
        shown = f"|{source}|" if self.absolute else source
        if self.above is None and self.below is None:
            return f"{source} set"
        sides = []
        if self.above is not None:
            sides.append(f"> {_fmt(self.above, self.source_unit)}")
        if self.below is not None:
            sides.append(f"< {_fmt(self.below, self.source_unit)}")
        return f"{shown} {' or '.join(sides)}"


@dataclass(frozen=True)
class Counter(_Hits):
    """How many readings hit in the window (his CounterTask), or with ``delta=True`` how much a cumulative counter in the reading
    rose over it (a transport error count). Judged against ``limits`` (a count)."""

    limits: Limits = field(default_factory=Limits)
    delta: bool = False
    unit: str = "count"

    def start(self) -> Any:
        return [None, []]

    def step(self, state: Any, value: Any, now: float) -> Any:
        previous, buckets = state
        if self.delta:
            x = _number(value)
            if x is None:
                return state
            rise = 0.0 if previous is None or x < previous else x - previous  # a counter that went back restarted
            if rise == 0.0:
                return [x, buckets] if previous != x else state
            return [x, self._push(buckets, now, [rise], lambda last: [last[0], last[1] + rise])]
        if value is None or not self.hit(value):
            return state
        return [previous, self._push(buckets, now, [1], lambda last: [last[0], last[1] + 1])]

    def judge(self, state: Any, now: float) -> Judged:
        previous, buckets = state
        if self.delta and previous is None:
            return Judged(NOT_RUN, None, self.unit, "count", self.limits, "NoSamples", f"no {source_name(self.source)} reading yet")
        count = sum(b[1] for b in self._live(buckets, now))
        count = int(count) if float(count).is_integer() else count
        verdict, code = judge(count, self.limits)
        what = f"{source_name(self.source)} rose by" if self.delta else f"{self._what()}:"
        return Judged(verdict, count, self.unit, "count", self.limits, code, f"{what} {_fmt(count)} in {_window_text(self)}")


@dataclass(frozen=True)
class Percent(_Hits):
    """The share of readings in the window that hit, in % (his PercentTask). Judged against ``limits`` (%)."""

    limits: Limits = field(default_factory=Limits)
    unit: str = "%"

    def start(self) -> Any:
        return []

    def step(self, state: Any, value: Any, now: float) -> Any:
        if value is None:
            return state
        hit = 1 if self.hit(value) else 0
        return self._push(state, now, [1, hit], lambda last: [last[0], last[1] + 1, last[2] + hit])

    def judge(self, state: Any, now: float) -> Judged:
        live = self._live(state, now)
        n = sum(b[1] for b in live)
        if n == 0:
            return Judged(NOT_RUN, None, self.unit, "share", self.limits, "NoSamples", f"no reading in {_window_text(self)}")
        hits = sum(b[2] for b in live)
        share = 100.0 * hits / n
        verdict, code = judge(share, self.limits)
        return Judged(verdict, share, self.unit, "share", self.limits, code,
                      f"{_fmt(share)} % of {n} readings had {self._what()} in {_window_text(self)}",
                      (Measure("hits", hits), Measure("n", n)))


# ---------------------------------------------------------------------------------------------------- Rate

@dataclass(frozen=True)
class Rate(Task):
    """Readings per second from the readings' own stamps, and the longest gap between two (his EventPeriodTask with its units
    fixed: Hz and s, never a frequency-shaped period; offline twin ``stock.sample_rate``). A stamp equal to the previous one is a
    repeat (counted, not an interval); one before it restarts the stream. Needs two stamps; one is not_run."""

    source: Source = "header.stamp"
    limits: Limits = field(default_factory=Limits)  # Hz
    max_gap: Limits = field(default_factory=Limits)  # s
    unit: str = "Hz"

    def start(self) -> Any:
        return [None, []]

    def step(self, state: Any, value: Any, now: float) -> Any:
        if value == IDLE:  # WHY forget the window: a rate across an idle stretch would read as a gap, not a slow stream
            return [IDLE, []]
        stamp = _number(value)
        if stamp is None:
            return state
        last, buckets = state
        if last is None or last == IDLE or stamp < last:
            return [stamp, buckets]
        dt = stamp - last
        if dt == 0.0:
            return [stamp, self._push(buckets, now, [0, 0.0, 0.0, 1], lambda b: [b[0], b[1], b[2], b[3], b[4] + 1])]
        return [stamp, self._push(buckets, now, [1, dt, dt, 0],
                                  lambda b: [b[0], b[1] + 1, b[2] + dt, b[3] if b[3] > dt else dt, b[4]])]

    def judge(self, state: Any, now: float) -> Judged:
        if state[0] == IDLE:
            return Judged(NOT_RUN, None, self.unit, "rate", self.limits, "Idle",
                          "idle: the part is not streaming, so there is no rate to judge", idle=True)
        live = self._live(state[1], now)
        intervals = sum(b[1] for b in live)
        repeats = sum(b[4] for b in live)
        if intervals == 0:
            message = f"fewer than two distinct stamps in {_window_text(self)}" + (f" ({repeats} repeated)" if repeats else "")
            # WHY warming up only without repeats: one stamp so far is a stream starting; the same stamp again is a stream stuck
            return Judged(NOT_RUN, None, self.unit, "rate", self.limits, "NoIntervals", message, (Measure("repeats", repeats),),
                          warming_up=state[0] is not None and repeats == 0)
        span = sum(b[2] for b in live)
        hz = intervals / span
        gap = max(b[3] for b in live)
        (rate_verdict, rate_code), (gap_verdict, gap_code) = judge(hz, self.limits), judge(gap, self.max_gap)
        verdict = worst((rate_verdict, gap_verdict))
        code = "" if verdict == PASS else (rate_code if rate_verdict == verdict else f"Gap{gap_code}")
        message = f"{_fmt(hz)} Hz over {intervals} intervals, longest gap {_fmt(gap)} s in {_window_text(self)}"
        if repeats:
            message += f"; {repeats} repeated stamps"
        return Judged(verdict, hz, self.unit, "rate", self.limits, code, message,
                      (Measure("max_gap", gap, "s"), Measure("intervals", intervals), Measure("repeats", repeats)))


# ---------------------------------------------------------------------------------------------------- Staleness, Heartbeat

@dataclass(frozen=True)
class Staleness(Task):
    """How long (on the caller's clock) the source has held the same value: a stamp that stopped moving. ``limits`` in s."""

    source: Source = "header.stamp"
    limits: Limits = field(default_factory=Limits)
    unit: str = "s"
    # WHY: Staleness and Heartbeat are how a part that never answers, or stopped, is caught, so their not_run always counts in
    # the rollup (never "warming up", never "not applicable"). Any kind may declare the same.
    liveness: ClassVar[bool] = True

    def start(self) -> Any:
        return None

    def step(self, state: Any, value: Any, now: float) -> Any:
        if value is None:
            return state
        if state is None or state[1] != value:
            return [now, value if isinstance(value, (int, float, str)) else _number(value)]
        return state

    def judge(self, state: Any, now: float) -> Judged:
        if state is None:
            return Judged(NOT_RUN, None, self.unit, "age", self.limits, "NoSamples", f"no {source_name(self.source)} yet")
        age = max(0.0, now - state[0])
        verdict, code = judge(age, self.limits)
        return Judged(verdict, age, self.unit, "age", self.limits, code,
                      f"{source_name(self.source)} last changed {_fmt(age)} s ago")


@dataclass(frozen=True)
class Heartbeat(Staleness):
    """How long ago the last reading arrived (his auto-created ``component_heartbeat``): a part that stopped answering."""

    source: Source = None

    def step(self, state: Any, value: Any, now: float) -> Any:
        return state if value is None else [now, None]

    def judge(self, state: Any, now: float) -> Judged:
        judged = super().judge(state, now)
        if state is None:
            return Judged(NOT_RUN, None, self.unit, "age", self.limits, "NoReading", "no reading yet")
        return Judged(judged.verdict, judged.value, self.unit, "age", self.limits, judged.code,
                      f"last reading {_fmt(judged.value)} s ago")


# ---------------------------------------------------------------------------------------------------- Flags

_LEVEL_RANK = {"ok": RANK[PASS], "warn": RANK[WARN], "error": RANK[FAIL]}
_VERDICT_OF_RANK = {RANK[PASS]: PASS, RANK[WARN]: WARN, RANK[FAIL]: FAIL}
_SEGMENT = re.compile(r"[^A-Za-z0-9_]")


def _matches(code: Any, table: tuple) -> bool:
    for entry in table:
        if isinstance(entry, tuple) and len(entry) == 2 and not isinstance(code, str):
            if entry[0] <= code <= entry[1]:
                return True
        elif code == entry:
            return True
    return False


@dataclass(frozen=True)
class Flags(Task):
    """A fault code (or a bitmask with ``bits=True``) classified by a table: ``ok`` codes are healthy, ``warn`` and ``error``
    entries are a code or an inclusive ``(low, high)`` range, anything else is ``unlisted``. A code present now sets the level; a
    code seen in the window that has since cleared warns, so a fault between two publishes is never missed. The record's code is
    ``<code>.<value>`` (``ServoFault.33``). ``names`` = ((value, text), ...) for the message."""

    ok: tuple = (0,)
    warn: tuple = ()
    error: tuple = ()
    unlisted: str = "error"
    bits: bool = False
    code: str = ""  # the record code's first segment; "" = the field name in CamelCase
    names: tuple = ()
    limits_from: str = "contract"

    def __post_init__(self) -> None:
        super().__post_init__()
        if self.unlisted not in ("ok", "warn", "error"):
            raise ValueError(f"unlisted is ok, warn or error, got {self.unlisted!r}")

    def classify(self, value: Any) -> tuple[int, Any]:
        """(rank, code) of one reading's value: rank 0 ok, 1 warn, 4 error."""

        if not isinstance(value, str):
            number = _number(value)
            if number is None:
                return 0, None
            value = int(number) if number.is_integer() else number
        if self.bits and isinstance(value, int):
            worst_rank, worst_code = 0, 0
            bit, rest = 0, value
            while rest:
                if rest & 1:
                    rank, _ = self._one(bit)
                    if rank > worst_rank:
                        worst_rank, worst_code = rank, bit
                rest >>= 1
                bit += 1
            return worst_rank, worst_code
        return self._one(value)

    def _one(self, code: Any) -> tuple[int, Any]:
        if _matches(code, self.ok):
            return 0, code
        if _matches(code, self.error):
            return _LEVEL_RANK["error"], code
        if _matches(code, self.warn):
            return _LEVEL_RANK["warn"], code
        return _LEVEL_RANK[self.unlisted], code

    def start(self) -> Any:
        return [None, None, []]

    def step(self, state: Any, value: Any, now: float) -> Any:
        if value is None:
            return state
        rank, code = self.classify(value)
        if code is None:
            return state
        _, _, buckets = state
        if rank == 0:
            return [rank, code, buckets] if state[0] != 0 or state[1] != code else state
        return [rank, code, self._push(buckets, now, [rank, code, 1],
                                       lambda b: [b[0], *((rank, code) if rank > b[1] else (b[1], b[2])), b[3] + 1])]

    def label(self, code: Any) -> str:
        name = dict(self.names).get(code)
        return f"{code} ({name})" if name else str(code)

    def judge(self, state: Any, now: float) -> Judged:
        rank_now, code_now, buckets = state
        if rank_now is None:
            return Judged(NOT_RUN, None, "1", "code", Limits(), "NoSamples", f"no {source_name(self.source)} reading yet")
        live = self._live(buckets, now)
        seen = sum(b[3] for b in live)
        value = code_now if isinstance(code_now, (int, float)) else None
        if rank_now > 0:
            return Judged(_VERDICT_OF_RANK[rank_now], value, "1", "code", Limits(), _SEGMENT.sub("_", str(code_now)),
                          f"{source_name(self.source)} {self.label(code_now)} now; flagged in {seen} readings in {_window_text(self)}",
                          (Measure("flagged", seen),))
        if live:
            rank, code = max(((b[1], b[2]) for b in live), key=lambda pair: pair[0])
            return Judged(WARN, value, "1", "code", Limits(), _SEGMENT.sub("_", str(code)),
                          f"{source_name(self.source)} {self.label(code)} cleared; flagged in {seen} readings in {_window_text(self)}",
                          (Measure("flagged", seen),))
        return Judged(PASS, value, "1", "code", Limits(), "", f"{source_name(self.source)} {self.label(code_now)}, none flagged in "
                      f"{_window_text(self)}", (Measure("flagged", 0),))


# ---------------------------------------------------------------------------------------------------- Check

_VERDICT_OF = {"ok": PASS, "warn": WARN, "error": FAIL, "unknown": NOT_RUN, PASS: PASS, WARN: WARN, FAIL: FAIL, NOT_RUN: NOT_RUN}
_DEFAULT_CODE = {WARN: "Warn", FAIL: "Error", NOT_RUN: "NotRun", PASS: ""}


@dataclass(frozen=True)
class Window:
    """What a ``Check``'s function sees: the samples in its window, oldest first, and the clock at the judgement.
    ``values[i]`` was recorded (or observed) at ``stamps[i]`` on the caller's clock."""

    values: tuple
    stamps: tuple
    now: float

    def __len__(self) -> int:
        return len(self.values)

    @property
    def latest(self) -> Any:
        """The newest value, or None for an empty window."""

        return self.values[-1] if self.values else None

    @property
    def age(self) -> float | None:
        """Seconds since the newest sample, or None for an empty window."""

        return self.now - self.stamps[-1] if self.stamps else None

    def numbers(self) -> list[float]:
        """The values that are finite numbers, as floats."""

        return [x for x in (_number(v) for v in self.values) if x is not None]


def _plain(value: Any) -> Any:
    """A value as plain data for ``dx_state`` (JSON-safe), or None when it cannot be one. numpy scalars and arrays become Python
    numbers and lists through their own ``tolist`` (numpy is never imported here)."""

    if isinstance(value, bool) or isinstance(value, str):
        return value
    if isinstance(value, (int, float)):
        return value if math.isfinite(value) else None
    tolist = getattr(value, "tolist", None)
    if callable(tolist):
        return _plain(tolist()) if not isinstance(value, (list, tuple)) else None
    if isinstance(value, (list, tuple)):
        items = [_plain(item) for item in value]
        return None if any(item is None for item in items) else items
    return None


def _is_module_level(fn: Any) -> bool:
    qualname = getattr(fn, "__qualname__", None)
    return isinstance(qualname, str) and "<" not in qualname and bool(getattr(fn, "__module__", None))


@dataclass(frozen=True)
class Check(Task):
    """Any function as a check (ROS ``FunctionDiagnosticTask``): ``fn(window: Window)`` is called when the task is judged, with
    the samples recorded in the last ``window_s``, and returns one of

    - a ``Judged`` (full control: value, unit, limits, measurements);
    - ``(level, message)`` or ``(level, code, message)``, level ``ok`` / ``warn`` / ``error`` / ``unknown`` (or a verdict);
    - a number, judged against ``limits`` like any other task (so thresholds stay data, changeable with ``replace``);
    - a bool: True passes, False fails;
    - None: could not tell (not_run, never ok).

    A function that raises is not_run (code ``Raised``), never a crash of the publish. ``fn`` must be a module-level function, so
    two specs holding it compare equal and its name is the provenance in every Result. By default the task is fed by
    ``record`` only (``source=recorded``); give it a ``source`` to have ``observe`` feed it. ``needs_samples=False`` calls
    ``fn`` on an empty window too (a check of something no reading carries).

    WHY samples, not time buckets like every other kind: a function of the window needs the window's values. They are bounded
    by ``window_s`` and ``max_samples`` (the oldest dropped first), and each value must be plain data (a number, a string, a
    bool, a list of them; numpy is converted with ``tolist``) so ``dx_state`` stays JSON. For a fast source (kHz) prefer a
    bucketed kind or a custom kind (``TaskKind``): a ``step`` here copies up to ``max_samples`` entries."""

    fn: Callable[[Window], Any] | None = None
    source: Source = recorded
    limits: Limits = field(default_factory=Limits)
    # WHY "his code": the verdict comes from a function in the caller's code, so it gates the rollup (as "none" would not)
    # and may fail (as "agent" / "proposed" may not). Say "proposed" for a function you are not yet sure of.
    limits_from: str = "his code"
    max_samples: int = 1000
    needs_samples: bool = True

    def __post_init__(self) -> None:
        super().__post_init__()
        if not callable(self.fn):
            raise TypeError("Check needs fn: a module-level function fn(window) -> verdict")
        if not _is_module_level(self.fn):
            raise ValueError(f"Check fn must be a module-level function (a lambda or a nested function never compares equal "
                             f"and has no name to show), got {self.fn!r}")
        if int(self.max_samples) < 1:
            raise ValueError(f"max_samples must be >= 1, got {self.max_samples}")

    def start(self) -> Any:
        return []

    def step(self, state: Any, value: Any, now: float) -> Any:
        if value is None:
            return state
        plain = _plain(value)
        if plain is None:
            return state
        oldest = now - self.window_s
        drop = 0
        while drop < len(state) and state[drop][0] <= oldest:
            drop += 1
        kept = state[drop:] if drop else state
        if len(kept) >= self.max_samples:
            kept = kept[len(kept) - self.max_samples + 1:]
        return [*kept, [now, plain]]

    def window(self, state: Any, now: float) -> Window:
        """The samples inside the window ending at ``now``."""

        oldest = now - self.window_s
        live = [sample for sample in state if sample[0] > oldest]
        return Window(values=tuple(v for _, v in live), stamps=tuple(t for t, _ in live), now=now)

    def judge(self, state: Any, now: float) -> Judged:
        window = self.window(state, now)
        name = source_name(self.fn)
        if self.needs_samples and not window.values:
            return Judged(NOT_RUN, None, self.unit, "check", self.limits, "NoSamples",
                          f"nothing recorded in {_window_text(self)}")
        measurements = (Measure("n", len(window)),)
        try:
            out = self.fn(window)
        except Exception as error:  # WHY: a check that raises could not tell; it must never take the publish down with it
            return Judged(NOT_RUN, None, self.unit, "check", self.limits, "Raised",
                          f"{name} raised {type(error).__name__}: {error}", measurements)
        if isinstance(out, Judged):
            return out
        if out is None:
            return Judged(NOT_RUN, None, self.unit, "check", self.limits, "NoVerdict", f"{name} could not tell", measurements)
        if isinstance(out, bool):
            verdict = PASS if out else FAIL
            return Judged(verdict, None, self.unit, "check", self.limits, "" if out else "False",
                          f"{name}: {'ok' if out else 'failed'} over {len(window)} samples", measurements)
        if isinstance(out, tuple) and len(out) in (2, 3):
            level, *rest = out
            verdict = _VERDICT_OF.get(level)
            if verdict is None:
                return Judged(NOT_RUN, None, self.unit, "check", self.limits, "BadLevel",
                              f"{name} returned level {level!r}; use ok, warn, error or unknown", measurements)
            code, message = (rest[0], rest[1]) if len(rest) == 2 else (_DEFAULT_CODE[verdict], rest[0])
            code = _SEGMENT.sub("_", str(code)) if verdict != PASS else ""
            return Judged(verdict, None, self.unit, "check", self.limits, code or _DEFAULT_CODE[verdict], str(message),
                          measurements)
        number = _number(out)
        if number is None:
            return Judged(NOT_RUN, None, self.unit, "check", self.limits, "BadReturn",
                          f"{name} returned {type(out).__name__}; return a Judged, (level, message), a number, a bool or None",
                          measurements)
        verdict, code = judge(number, self.limits)
        message = f"from {len(window)} samples in {_window_text(self)} by {name}"
        if verdict != PASS:
            message += f" (out of {_bounds(self.limits, self.unit)})"
        return Judged(verdict, number, self.unit, "value", self.limits, code, message, measurements)


__all__ = ["BoxChart", "Check", "DEFAULT_TICK", "Window", "recorded", "tick_of", "Counter", "DEGREES_PER_RADIAN", "Flags", "Heartbeat", "IDLE", "Judged", "LIVE_LIMIT_SOURCES", "NON_GATING", "Percent", "Rate",
           "Source", "Staleness", "Task", "TaskKind", "Value", "compile_source", "display", "is_task", "source_name"]
