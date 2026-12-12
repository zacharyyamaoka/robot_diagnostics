"""Offline scorecards: judge robot_metrics' strata (runs grouped by labels) against thresholds, and read a ladder.

    from robot_metrics import catalog, summarize
    from robot_diagnostics.scorecard import Gate, Objective, highest_passing, pendulum_gates
    strata = summarize(catalog.pendulum_arm(0.339).collection(), runs, by=("station", "rung"))
    Objective("tip stop error", "<=", 1.0, unit="mm", share=1.0, on="items")      # "100 % of stops <= 1 mm"
    Objective("tip stop error", "<=", 1.0, unit="mm", on="value")                 # the stratum's (median) stop <= 1 mm
    Objective("tracking RMS", thresholds=at_most(0.5, warn=0.4), unit="deg", on="value")   # any Thresholds, warn included
    Gate("tip stop (every stop)", (objective, ...)).judge(stratum)                # fails if any objective fails
    highest_passing({(station, rung): passed, ...})                               # {station: the highest rung reached}

WHY here (Zach, 2026-12-12: "OK your seam is reasonable. I imagine in just testing code than I can always just compute the metric
and then with like a single line of code just go like metric > x: Pass! ... but then for diagnostics now we are adding in much more
around here, like being able to set standard thresholds"; reports/metrics-math-vs-semantics-2026-12-11.html in robot_metrics,
option B): robot_metrics produces numbers (stats -> measurements -> named metrics), robot_diagnostics judges them. This module was
``robot_metrics.objective`` (+ ``summary.highest_passing`` and ``catalog.pendulum_gates``) until robot-metrics 0.3.0; those names
still import there, with a DeprecationWarning.

ONE judge for live and offline: an Objective's bound IS a ``Thresholds`` (``op`` and ``value`` are shorthand that build one), and
every number is judged by ``core.judge`` (pass / warn / fail / not_run), exactly as a live gate judges a reading. What an Objective
adds on top of ``Thresholds``, and why it is kept:

- ``on="items"`` + ``share``: OpenSLO's occurrence form ("100 % of stops <= 1 mm"), with the count behind it (``passed`` of
  ``total``). The seam review noted it reduces to a quantile gate under ``inverted_cdf``; robot_metrics' BoxChart interpolates
  (numpy's linear method), so the two differ between samples, and the count is what a reader checks. Kept.
- ``unit``: the alias's display unit is checked, never assumed (a Thresholds holds bare numbers). Kept.
- ``owner``: who set the number, as free text ("Zach 2026-11-11"). Provenance only: unlike a live ``Gate``'s ``owner``, a proposed
  objective still fails (as it always did in robot_metrics). Kept.
- strict ``<`` / ``>``: a Thresholds bound is inclusive (equal is inside), so a strict op becomes the next float inward
  (``math.nextafter``): the same verdict for every float. Kept, no behaviour change.
- direction: ``<=`` / ``<`` is ``at_most``, ``>=`` / ``>`` is ``at_least``. Redundant with Thresholds, so it is just the shorthand.
- pass / fail / not_run: robot_metrics' verdicts were already robot_diagnostics' strings; ``warn`` is new and only appears when the
  Thresholds has a warn bound. ``worst`` is ``core.worst`` (fail over not_run over warn over pass): truly redundant, re-exported.
- A value that never settled (inf) still fails a finite bound, as before (``core.judge`` alone would call it not_run).
"""

from __future__ import annotations

import math
import sys
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from typing import TYPE_CHECKING, Any

from .core import FAIL, NOT_RUN, PASS, WARN, Thresholds, judge as judge_value, worst

if TYPE_CHECKING:  # pragma: no cover
    from robot_metrics.summary import Stratum

OPS = ("<=", "lte", "<", "lt", ">=", "gte", ">", "gt")
SYMBOL = {"lte": "<=", "lt": "<", "gte": ">=", "gt": ">"}
_AT_MOST = {"<=", "lte", "<", "lt"}
_STRICT = {"<", "lt", ">", "gt"}


def thresholds_of(op: str, value: float) -> Thresholds:
    """``op value`` as the error bound of a Thresholds: ``("<=", 1.0)`` -> ``at_most(1.0)``; a strict op moves the bound one float
    inward, since a Thresholds bound is inclusive."""

    if op not in OPS:
        raise ValueError(f"op is one of {list(OPS)}, not {op!r}")
    bound = float(value)
    if op in _STRICT:
        bound = math.nextafter(bound, -math.inf if op in _AT_MOST else math.inf)
    return Thresholds(error_high=bound) if op in _AT_MOST else Thresholds(error_low=bound)


def _judge(value: Any, limits: Thresholds) -> str:
    """``core.judge``'s verdict, except that +-inf is a number beyond every finite bound (a stop that never settled fails)."""

    if isinstance(value, (int, float)) and not isinstance(value, bool) and math.isinf(value):
        value = math.copysign(sys.float_info.max, value)
    return judge_value(value, limits)[0]


@dataclass(frozen=True)
class Verdict:
    """One objective judged on one stratum. ``observed`` is the share of occurrences inside the error bound (on="items") or the
    value itself (on="value"); no value is ``not_run``, never a pass ("can't tell is never green")."""

    objective: str
    verdict: str
    observed: float | None
    passed: int
    total: int
    owner: str
    stratum: tuple
    on: str
    share: float
    unit: str
    measure: str          # "share" | "value"
    message: str
    hint: str
    limits: Thresholds = Thresholds()


@dataclass(frozen=True)
class Objective:
    """A threshold on one alias of a stratum. ``op`` + ``value`` is shorthand for ``thresholds`` (give one or the other)."""

    alias: str
    op: str | None = None
    value: float | None = None
    share: float = 1.0
    on: str = "items"           # items: every occurrence (each stop) | value: the stratum's value of the alias
    unit: str | None = None     # checked against the alias's display unit when given
    owner: str = "proposed"
    thresholds: Thresholds | None = None

    def __post_init__(self) -> None:
        if self.thresholds is None:
            if self.op is None or self.value is None:
                raise ValueError("an Objective needs op and value, or thresholds")
            thresholds_of(self.op, self.value)  # validates op
        elif self.op is not None or self.value is not None:
            raise ValueError("give op and value, or thresholds, not both")
        if self.on not in ("items", "value"):
            raise ValueError(f"on is 'items' or 'value', not {self.on!r}")
        if not 0.0 <= self.share <= 1.0:
            raise ValueError(f"share is a fraction in [0, 1], not {self.share!r}")

    @property
    def limits(self) -> Thresholds:
        """The Thresholds every number is judged against (``core.judge``, the live gates' rule)."""

        return self.thresholds if self.thresholds is not None else thresholds_of(self.op, self.value)

    @property
    def title(self) -> str:
        unit = f" {self.unit}" if self.unit else ""
        if self.thresholds is None:
            bound = f"{SYMBOL.get(self.op, self.op)} {self.value:g}{unit}"
        else:
            from .live.gates import bounds_text

            bound = f"in {bounds_text(self.thresholds)}{unit}"
        return f"{self.share:.0%} of {self.alias} {bound}" if self.on == "items" else f"{self.alias} {bound}"

    def judge(self, stratum: Stratum) -> Verdict:
        if self.alias not in stratum.values:
            raise KeyError(f"no alias {self.alias!r} in this stratum: {sorted(stratum.values)}")
        unit = stratum.units.get(self.alias, "")
        if self.unit is not None and self.unit != unit:
            raise ValueError(f"{self.title}: the objective is in {self.unit!r} but the alias's unit is {unit!r}")
        # WHY: the target is read here and never by a metric (Zach 2026-11-17: "keep the target outside of compute"),
        # so judging the same state against a new target recomputes nothing and changes no identity
        limits = self.limits
        if self.on == "value":
            value = stratum.values[self.alias]
            if value is None or (isinstance(value, float) and math.isnan(value)):
                return self._verdict(stratum, NOT_RUN, None, 0, 0, unit, "value", f"{self.alias}: no value")
            verdict = _judge(float(value), limits)
            return self._verdict(stratum, verdict, float(value), int(verdict != FAIL), 1, unit, "value",
                                 f"{self.alias} {float(value):.4g} {unit} ({self.owner})".replace("  ", " "))
        items = stratum.occurrences.get(self.alias)
        if items is None:
            raise KeyError(f"{self.alias!r} has no occurrences to count (a bool alias is judged on='value')")
        if not items:
            return self._verdict(stratum, NOT_RUN, None, 0, 0, "1", "share", f"{self.alias}: no occurrences")
        each = [_judge(float(item), limits) for item in items]
        inside = sum(verdict in (PASS, WARN) for verdict in each)   # within the error bound
        clean = sum(verdict == PASS for verdict in each)            # within the warn bound too
        observed = inside / len(items)
        verdict = FAIL if observed < self.share else WARN if clean / len(items) < self.share else PASS
        return self._verdict(stratum, verdict, observed, inside, len(items), "1", "share",
                             f"{inside} of {len(items)} pass, worst {max(items):.4g} {unit} ({self.owner})")

    def _verdict(self, stratum: Stratum, verdict: str, observed: Any, passed: int, total: int, unit: str, measure: str,
                 message: str) -> Verdict:
        return Verdict(self.title, verdict, observed, passed, total, self.owner, stratum.key, self.on, self.share, unit,
                       measure, message, "distribution" if self.on == "items" else "threshold_band", self.limits)


@dataclass(frozen=True)
class GateVerdict:
    name: str
    verdict: str
    verdicts: tuple[Verdict, ...]


@dataclass(frozen=True)
class Gate:
    """Objectives that must all pass on one stratum: the worst of their verdicts (fail over not_run over warn over pass; no
    objectives is not_run). The offline counterpart of a live ``Gates`` block (``robot_diagnostics.live.Gate`` is one judge on
    one live reading); both judge with ``core.judge`` and ``Thresholds``."""

    name: str
    objectives: tuple[Objective, ...]

    def judge(self, stratum: Stratum) -> GateVerdict:
        verdicts = tuple(objective.judge(stratum) for objective in self.objectives)
        return GateVerdict(self.name, worst(verdict.verdict for verdict in verdicts), verdicts)


def highest_passing(passed: Mapping[tuple, bool]) -> dict[Any, Any]:
    """Per first key (a station), the highest second key (a rung) such that it and every lower one pass; 0.0 when
    the lowest fails. WHY "every rung up to it": a ladder is only as high as its first failing step."""

    by_station: dict[Any, list] = {}
    for (station, rung), ok in passed.items():
        by_station.setdefault(station, []).append((rung, ok))
    out = {}
    for station, rungs in sorted(by_station.items()):
        reached = 0.0
        for rung, ok in sorted(rungs):
            if not ok:
                break
            reached = rung
        out[station] = reached
    return out


AGENT = "agent (pendulum_goal)"
ZACH = "Zach 2026-11-11"


def pendulum_gates() -> dict[str, Gate]:
    """Round 8's three verdicts per (station, rung) cell over ``robot_metrics.catalog.pendulum_arm``'s rows. The thresholds are
    the scorecard's: tracking is the agent's, the tip's 1 mm is Zach's ("we certainly need final tool error sub 1mm"); "every
    stop" is proposed (Zach's 1 mm read on the worst stop, not the median)."""

    return {
        "tracks": Gate("tracks", (
            Objective("servo/tracking RMS", "<=", 0.5, unit="deg", on="value", owner=AGENT),
            Objective("servo/tracking peak", "<=", 1.5, unit="deg", on="value", owner=AGENT),
            Objective("servo/limiter percent", "<=", 2.0, unit="%", on="value", owner=AGENT),
            Objective("faulted runs", "<=", 0, on="value", owner=AGENT),
        )),
        "tip stop (median)": Gate("tip stop (median)", (
            Objective("tip stop error", "<=", 1.0, unit="mm", on="value", owner=ZACH + " (the scorecard's median)"),
            Objective("tip settle", "<=", 0.3, unit="s", on="value", owner=AGENT),
        )),
        "tip stop (every stop)": Gate("tip stop (every stop)", (
            Objective("tip stop error", "<=", 1.0, unit="mm", share=1.0, on="items",
                      owner="proposed: " + ZACH + " on every stop"),
        )),
    }


__all__ = ["AGENT", "FAIL", "Gate", "GateVerdict", "NOT_RUN", "OPS", "Objective", "PASS", "SYMBOL", "Verdict", "WARN", "ZACH",
           "highest_passing", "pendulum_gates", "thresholds_of", "worst"]
