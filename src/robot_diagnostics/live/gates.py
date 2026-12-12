"""Gates: judge a metric's computed readings as ok / warn / error. A metric with no gate is only tracked.

    from robot_diagnostics.live import Gates, at_most, at_least, levels, proposed
    gates = Gates({
        "temperature.max": at_most(70.0, warn=60.0),       # "<metric>.<reading>": a stock judge on one reading
        "temperature.mean": at_most(65.0, warn=55.0),
        "rate": at_least(25.0, warn=45.0),                 # "<metric>" alone: its headline reading
        "fault": levels(error=((32, 50),), warn=((96, 105),), unlisted="warn"),   # a code table for Flags
        "heartbeat": proposed(at_most(5.0, warn=0.06)),    # who set it: a proposed limit warns, never fails
        "queue": my_judge,                                 # your own: fn(result) -> (level, code, message)
    })

Zach, Daily Note 2026-12-11 "# Robot Dx feedback": "Then we have this idea of the `judge` ... looks at the metric and then
outputs its state, ok, warn, error. You can make your own custom judge, but we also have stock functions ... take in a
`Thresholds`." And: "if you have a robot part following a stock driver, than really all you will need to change is like the
Gates". So a spec's metrics are its fields and its gates one block keyed by metric name (PEP 0004).

A judge is one of:

- ``Thresholds`` (``at_most``, ``at_least``, ``band``): the reading against warn / error bounds (``core.judge``'s rule: a value
  equal to a bound is inside it, no value is not_run).
- ``Levels`` (``levels``, ``only``): a ``Flags`` metric's code table: the code now sets the level; a flagged code seen in the
  window that has since cleared warns.
- any **module-level function** ``fn(result)``: the metric's ``robot_metrics.stats.StatResult`` (a ``Window`` for a ``Samples``
  / ``Check`` metric), returning a ``Judged``, ``(level, message)`` / ``(level, code, message)`` with level ok / warn / error /
  unknown, a number (judged against the gate's ``thresholds``), a bool, or None (could not tell). WHY module-level: two specs
  holding it compare equal, and its name is the provenance in every Result.

Who set a gate (``owner``) decides whether it may fail (defaults.py's rule, Zach's for the catalog): his / his code / contract
gate; an ``agent`` or ``proposed`` gate warns where it would fail; ``none`` is judged on its record but stays out of the rollup.
"""

from __future__ import annotations

import math
import re
from dataclasses import dataclass, field
from typing import Any, Callable, Iterable, Iterator, Mapping

from ..core import FAIL, NOT_RUN, PASS, RANK, WARN, Measure, Thresholds, judge as judge_value
from ..defaults import LIMIT_SOURCES

# WHY "contract" beside defaults.LIMIT_SOURCES: a fault code table can come from the reading type itself (robot_msgs ServoState:
# "fault ... with 0 = no fault"; CanBusStatus: ISO 11898-1 bus states), which is neither Zach's number nor an agent's.
LIVE_LIMIT_SOURCES = LIMIT_SOURCES + ("contract",)
NON_GATING = ("agent", "proposed")
"""Owners whose fail shows as a warning whose code says ``Proposed`` (an agent's or a proposed limit shows but never gates)."""
NOT_ROLLED_UP = "none"
"""The owner of a gate that is judged on its own record and never rolls up (a threshold kept for display)."""


@dataclass(frozen=True)
class Judged:
    """A metric's verdict and the numbers behind it. ``code`` is the reason without the metric's prefix
    (``"MaxAboveWarnLimit"``); the engine prefixes it with the metric's name (``"Temperature.MaxAboveWarnLimit"``)."""

    verdict: str
    value: float | int | None
    unit: str
    metric: str = "value"
    limits: Thresholds = field(default_factory=Thresholds)
    code: str = ""
    message: str = ""
    measurements: tuple[Measure, ...] = ()
    # WHY (2026-12-10): a metric that has had readings but not yet enough to judge (one stamp is no rate) is warming up. Its own
    # record stays not_run (missing evidence is never ok), but it stays out of the part's rollup.
    warming_up: bool = False
    # WHY (2026-12-11, plug-in launcher): a metric whose part says it is idle (a camera opened read-only) has nothing to judge.
    idle: bool = False


# ---------------------------------------------------------------------------------------------------- stock judges


def at_most(error: float | None = None, warn: float | None = None) -> Thresholds:
    """Lower is better: fail above ``error``, warn above ``warn`` (either may be left out)."""

    return Thresholds(warn_high=warn, error_high=error)


def at_least(error: float | None = None, warn: float | None = None) -> Thresholds:
    """Higher is better: fail below ``error``, warn below ``warn`` (either may be left out)."""

    return Thresholds(warn_low=warn, error_low=error)


def band(low: float | None = None, high: float | None = None, *, warn_low: float | None = None,
         warn_high: float | None = None) -> Thresholds:
    """Inside ``[low, high]`` is ok (fail outside), with optional warn bounds inside it: a supply voltage."""

    return Thresholds(warn_low=warn_low, warn_high=warn_high, error_low=low, error_high=high)


_LEVEL_RANK = {"ok": RANK[PASS], "warn": RANK[WARN], "error": RANK[FAIL]}
_VERDICT_OF_RANK = {RANK[PASS]: PASS, RANK[WARN]: WARN, RANK[FAIL]: FAIL}
_SEGMENT = re.compile(r"[^A-Za-z0-9_]")


def _matches(code: Any, table: Iterable) -> bool:
    for entry in table:
        if isinstance(entry, (tuple, list)) and len(entry) == 2 and not isinstance(code, str):
            try:
                if entry[0] <= code <= entry[1]:
                    return True
            except TypeError:
                continue
        elif code == entry:
            return True
    return False


@dataclass(frozen=True)
class Levels:
    """A code table for a ``Flags`` metric: ``ok`` codes are healthy (None = the metric's own ``ok``), ``warn`` and ``error``
    entries are a code or an inclusive ``(low, high)`` range, anything else is ``unlisted``. ``names`` = ((code, text), ...)
    for the message. A bitmask metric (``Flags(bits=True)``) is classified bit by bit, the worst bit decides."""

    warn: tuple = ()
    error: tuple = ()
    unlisted: str = "error"
    ok: tuple | None = None
    names: tuple = ()

    def __post_init__(self) -> None:
        if self.unlisted not in ("ok", "warn", "error"):
            raise ValueError(f"unlisted is ok, warn or error, got {self.unlisted!r}")

    def rank(self, code: Any, ok: tuple = (0,)) -> int:
        """0 ok, 1 warn, 4 error for one code (``ok`` = the metric's own when this table names none)."""

        if _matches(code, ok if self.ok is None else self.ok):
            return 0
        if _matches(code, self.error):
            return _LEVEL_RANK["error"]
        if _matches(code, self.warn):
            return _LEVEL_RANK["warn"]
        return _LEVEL_RANK[self.unlisted]

    def classify(self, code: Any, ok: tuple = (0,)) -> tuple[int, Any]:
        """(rank, code) of one code, or of the worst bit of a list of set bits."""

        if isinstance(code, (list, tuple)):
            worst_rank, worst_code = 0, 0
            for bit in code:
                rank = self.rank(bit, ok)
                if rank > worst_rank:
                    worst_rank, worst_code = rank, bit
            return worst_rank, worst_code
        return self.rank(code, ok), code

    def label(self, code: Any) -> str:
        name = dict(self.names).get(code)
        return f"{code} ({name})" if name else str(code)


def levels(*, warn: tuple = (), error: tuple = (), unlisted: str = "error", ok: tuple | None = None, names: tuple = ()) -> Levels:
    """A ``Flags`` code table: ``levels(error=((32, 50),), warn=((96, 105),), unlisted="warn")``."""

    return Levels(warn=tuple(warn), error=tuple(error), unlisted=unlisted, ok=None if ok is None else tuple(ok), names=tuple(names))


def only(*codes: Any, otherwise: str = "error") -> Levels:
    """Only these codes are ok; any other is ``otherwise`` (error by default): ``only(0)`` for a servo fault."""

    return Levels(ok=tuple(codes), unlisted=otherwise)


# ---------------------------------------------------------------------------------------------------- the gate


def _is_module_level(fn: Any) -> bool:
    qualname = getattr(fn, "__qualname__", None)
    return isinstance(qualname, str) and "<" not in qualname and bool(getattr(fn, "__module__", None))


@dataclass(frozen=True)
class Gate:
    """One judge on one reading of one metric, and who set it. ``thresholds`` judges a number a custom function returns;
    ``needs_value=False`` calls a custom function even when the metric has no value (a check of something nothing reports)."""

    judge: Any
    owner: str = "his"
    title: str = ""
    thresholds: Thresholds = field(default_factory=Thresholds)
    needs_value: bool = True

    def __post_init__(self) -> None:
        if self.owner not in LIVE_LIMIT_SOURCES:
            raise ValueError(f"owner {self.owner!r} not in {LIVE_LIMIT_SOURCES}")
        if not isinstance(self.judge, (Thresholds, Levels)):
            if not callable(self.judge):
                raise TypeError(f"a gate's judge is Thresholds, Levels or a module-level function, got {self.judge!r}")
            if not _is_module_level(self.judge):
                raise ValueError(f"a judge function must be module-level (a lambda or a nested function never compares equal "
                                 f"and has no name to show), got {self.judge!r}")

    @property
    def gates_rollup(self) -> bool:
        return self.owner != NOT_ROLLED_UP


def _owned(judge: Any, owner: str) -> Gate:
    return Gate(judge.judge, owner=owner, title=judge.title, thresholds=judge.thresholds, needs_value=judge.needs_value) \
        if isinstance(judge, Gate) else Gate(judge, owner=owner)


def proposed(judge: Any) -> Gate:
    """A gate an agent or the catalog proposed and nobody has confirmed: a fail shows as a warning (``Proposed...``)."""

    return _owned(judge, "proposed")


def agent(judge: Any) -> Gate:
    """A gate an agent set from a source it cited: like ``proposed``, it warns and never fails."""

    return _owned(judge, "agent")


def contract(judge: Any) -> Gate:
    """A gate the reading type itself defines (robot_msgs ServoState: 0 = no fault): it gates."""

    return _owned(judge, "contract")


def shown(judge: Any) -> Gate:
    """A threshold judged on the metric's own record but kept out of the part's rollup."""

    return _owned(judge, NOT_ROLLED_UP)


def split_key(key: str) -> tuple[str, str | None]:
    """``"temperature.max"`` -> ("temperature", "max"); ``"rate"`` -> ("rate", None) (the headline reading)."""

    if not isinstance(key, str) or not key or key.count(".") > 1:
        raise ValueError(f"a gate key is '<metric>' or '<metric>.<reading>', got {key!r}")
    metric, _, reading = key.partition(".")
    return metric, reading or None


class Gates:
    """The gates of a spec, keyed ``"<metric>"`` or ``"<metric>.<reading>"``, in order (the first failing one names the
    rollup's code). Plain judges in the mapping are owned by ``owner``; wrap one (``proposed(...)``, ``Gate(..., owner=)``)
    to say otherwise. Frozen and hashable, so a spec holding it stays plain data that compares equal.

    ``gates | {"temperature.max": at_most(80.0)}`` is a new block with that gate replaced (None removes one): how a part
    tunes its stock spec."""

    __slots__ = ("items",)

    def __init__(self, gates: Mapping[str, Any] | Iterable[tuple[str, Any]] = (), *, owner: str = "his") -> None:
        pairs = gates.items() if isinstance(gates, Mapping) else gates
        items: list[tuple[str, Gate]] = []
        for key, judge in pairs:
            split_key(key)
            if judge is None:
                continue
            items.append((key, judge if isinstance(judge, Gate) else Gate(judge, owner=owner)))
        object.__setattr__(self, "items", tuple(items))

    def __setattr__(self, name: str, value: Any) -> None:
        raise AttributeError("Gates is frozen: use gates | {...} for a new block")

    def __reduce__(self) -> tuple:  # copy, deepcopy and pickle rebuild it through __init__ (a component's Config is copied)
        return (Gates, (self.items,))

    def __iter__(self) -> Iterator[tuple[str, Gate]]:
        return iter(self.items)

    def __len__(self) -> int:
        return len(self.items)

    def __eq__(self, other: object) -> bool:
        return isinstance(other, Gates) and self.items == other.items

    def __hash__(self) -> int:
        return hash(self.items)

    def __repr__(self) -> str:
        return f"Gates({dict(self.items)!r})"

    def __or__(self, changes: Mapping[str, Any] | Gates) -> Gates:
        changes = dict(changes.items if isinstance(changes, Gates) else changes)
        items = [(key, changes.pop(key) if key in changes else gate) for key, gate in self.items]
        return Gates([*items, *changes.items()])

    def keys(self) -> list[str]:
        return [key for key, _ in self.items]

    def get(self, key: str, default: Any = None) -> Gate | None:
        return next((gate for k, gate in self.items if k == key), default)

    def for_metric(self, name: str) -> list[tuple[str | None, Gate]]:
        """(reading, gate) for every gate on metric ``name``, in block order (reading None = its headline)."""

        out = []
        for key, gate in self.items:
            metric, reading = split_key(key)
            if metric == name:
                out.append((reading, gate))
        return out


# ---------------------------------------------------------------------------------------------------- judging


@dataclass(frozen=True)
class Outcome:
    """One gate's verdict on one metric: the record code (prefixed with the reading when that names the cause), and either a
    note for the metric's message or a message that replaces it (a custom judge's)."""

    verdict: str
    code: str = ""
    note: str = ""
    message: str | None = None
    value: Any = None
    metric: str | None = None
    unit: str | None = None
    limits: Thresholds | None = None
    measurements: tuple = ()
    judged: Judged | None = None
    owner: str = "his"


_VERDICT_OF = {"ok": PASS, "warn": WARN, "error": FAIL, "unknown": NOT_RUN, PASS: PASS, WARN: WARN, FAIL: FAIL, NOT_RUN: NOT_RUN}
_DEFAULT_CODE = {WARN: "Warn", FAIL: "Error", NOT_RUN: "NotRun", PASS: ""}
# WHY a reading's own prefix: robot_diagnostics' codes before PEP 0004 ("GapAboveWarnLimit" for a rate's longest gap).
_PREFIX = {"max_gap": "Gap"}


def camel(name: str) -> str:
    return "".join(part[:1].upper() + part[1:] for part in re.split(r"[^A-Za-z0-9]+", name) if part)


def bounds_text(limits: Thresholds, unit: str = "") -> str:
    from robot_metrics.stats import display, fmt

    factor, shown_unit = display(unit)

    def bound(value: float | None) -> str:
        return fmt(None if value is None else value * factor)

    parts = []
    if limits.warn_low is not None or limits.warn_high is not None:
        parts.append(f"warn [{bound(limits.warn_low)}, {bound(limits.warn_high)}]")
    if limits.error_low is not None or limits.error_high is not None:
        parts.append(f"error [{bound(limits.error_low)}, {bound(limits.error_high)}]")
    return (", ".join(parts) + (f" {shown_unit}" if parts and shown_unit and shown_unit != "1" else "")) or "no limits"


def _custom(fn: Callable, given: Any, gate: Gate, n: int, unit: str, window_text: str) -> Outcome:
    """A custom judge's return as an Outcome (the ROS FunctionDiagnosticTask contract, PEP 0003's ``Check``)."""

    from robot_metrics.stats import number

    name = f"{getattr(fn, '__module__', '')}.{getattr(fn, '__qualname__', repr(fn))}".lstrip(".")
    measurements = (Measure("n", n),)
    try:
        out = fn(given)
    except Exception as error:  # WHY: a judge that raises could not tell; it must never take the publish down with it
        return Outcome(NOT_RUN, "Raised", message=f"{name} raised {type(error).__name__}: {error}", measurements=measurements,
                       metric="check", limits=gate.thresholds)
    if isinstance(out, Judged):
        return Outcome(out.verdict, out.code, judged=out)
    if out is None:
        return Outcome(NOT_RUN, "NoVerdict", message=f"{name} could not tell", measurements=measurements, metric="check",
                       limits=gate.thresholds)
    if isinstance(out, bool):
        return Outcome(PASS if out else FAIL, "" if out else "False", message=f"{name}: {'ok' if out else 'failed'} over {n} samples",
                       measurements=measurements, metric="check", limits=gate.thresholds)
    if isinstance(out, tuple) and len(out) in (2, 3):
        level, *rest = out
        verdict = _VERDICT_OF.get(level)
        if verdict is None:
            return Outcome(NOT_RUN, "BadLevel", message=f"{name} returned level {level!r}; use ok, warn, error or unknown",
                           measurements=measurements, metric="check", limits=gate.thresholds)
        code, message = (rest[0], rest[1]) if len(rest) == 2 else (_DEFAULT_CODE[verdict], rest[0])
        code = _SEGMENT.sub("_", str(code)) if verdict != PASS else ""
        return Outcome(verdict, code or _DEFAULT_CODE[verdict], message=str(message), measurements=measurements, metric="check",
                       limits=gate.thresholds)
    value = number(out)
    if value is None:
        return Outcome(NOT_RUN, "BadReturn", message=f"{name} returned {type(out).__name__}; return a Judged, (level, message), "
                       "a number, a bool or None", measurements=measurements, metric="check", limits=gate.thresholds)
    verdict, code = judge_value(value, gate.thresholds)
    message = f"from {n} samples in {window_text} by {name}"
    if verdict != PASS:
        message += f" (out of {bounds_text(gate.thresholds, unit)})"
    return Outcome(verdict, code, message=message, value=value, metric="value", measurements=measurements, limits=gate.thresholds)


def _is_boxchart(kind: Any) -> bool:
    from robot_metrics.stats import BoxChart

    return isinstance(kind, BoxChart)


def judge_gate(gate: Gate, reading: str | None, result: Any, *, kind: Any = None, label: str = "value",
               window: Any = None) -> Outcome:
    """One gate on one computed result (``robot_metrics.stats.StatResult``). ``reading`` None is the headline; ``window`` is
    what a custom function is given for a ``Samples`` metric (``Window``); ``kind`` names a BoxChart (its codes always say
    which reading)."""

    from robot_metrics.stats import fmt

    window_text = "the whole run" if result.window_s is None else f"the last {result.window_s:g} s"
    if not isinstance(gate.judge, (Thresholds, Levels)):
        return _custom(gate.judge, result if window is None else window, gate, result.n, result.unit, window_text)
    if not result.ok:
        return Outcome(NOT_RUN, result.reason)
    if isinstance(gate.judge, Levels):
        table = gate.judge
        ok = getattr(kind, "ok", (0,))
        code_now = result["code"]
        rank_now, culprit = table.classify(code_now, ok)
        flagged = result.get("flagged", 0)
        if rank_now > 0:
            return Outcome(_VERDICT_OF_RANK[rank_now], _SEGMENT.sub("_", str(culprit)),
                           message=f"{label} {table.label(culprit)} now; flagged in {flagged} readings in {window_text}",
                           metric="code", measurements=(Measure("flagged", flagged),))
        ranked = [(table.rank(code, ok), code) for code in result.get("seen", ())]
        ranked = [pair for pair in ranked if pair[0] > 0]
        if ranked:
            _, code = max(ranked, key=lambda pair: pair[0])
            return Outcome(WARN, _SEGMENT.sub("_", str(code)), metric="code", measurements=(Measure("flagged", flagged),),
                           message=f"{label} {table.label(code)} cleared; flagged in {flagged} readings in {window_text}")
        return Outcome(PASS, "", metric="code", measurements=(Measure("flagged", 0),),
                       message=f"{label} {table.label(code_now)}, none flagged in {window_text}")
    name = reading or result.reading
    try:
        value = result[name]
    except KeyError:
        return Outcome(NOT_RUN, f"No{camel(name)}", note=f"; {result.kind} has no reading {name!r}")
    verdict, code = judge_value(value, gate.judge)
    boxchart = result.kind == "BoxChart" or type(kind).__name__ == "BoxChart" or _is_boxchart(kind)  # WHY: a box chart's codes always say which reading ("MaxAboveWarnLimit"), as before
    prefix = "" if (name == result.reading and not boxchart) else _PREFIX.get(name, camel(name))
    note = ""
    if verdict not in (PASS, NOT_RUN) and (boxchart or name != result.reading):
        note = f" ({name} {fmt(value, result.unit_of(name))} out of {bounds_text(gate.judge, result.unit_of(name))})"
    return Outcome(verdict, (prefix + code) if verdict != PASS else "", note=note, limits=gate.judge if name == result.reading else None)


__all__ = ["Gate", "Gates", "Judged", "LIVE_LIMIT_SOURCES", "Levels", "NON_GATING", "NOT_ROLLED_UP", "Outcome", "agent", "at_least",
           "at_most", "band", "bounds_text", "camel", "contract", "judge_gate", "levels", "only", "proposed", "shown", "split_key"]
