"""Homing repeatability: did this homing land where the earlier ones did?

Every homing measures, per joint, the encoder reading at a physical reference (a pin, a hard stop, the bottom of a
pendulum swing) and defines the zero there. On a healthy robot that reading repeats run after run to within the homing's
own noise. When it does not, something moved: the reference itself (a pin shifted, a stop wore or was bumped), the
transmission between encoder and link (a set screw, a belt tooth, a coupling slipped), or there is more backlash than
before. Any of those can quietly invalidate what was calibrated in the old frame (a hand-eye calibration, a taught pose).

WHY (Zach, 2026-12-01): "if you rehome the robot and you notice that the homing location is very different from where you
thought it was, your robot may have shifted and you may need to redo the hand-eye calibration ... we should expect the
homing to basically be repeatable across runs to a certain amount. And if it's not, then we know that something slipped
... and we want to be alerted to that." And: log every homing, so how it changes over the robot's life can be checked
against what we predict.

Stdlib only. The pieces:

- ``HomingStamp`` (``homing-stamp/1``): one homing of one robot, the raw reading at each joint's reference, and, where
  the homing touched both hard stops, the reading at each.
- ``HomingLog``: an append-only JSONL file of stamps, one per robot (default ``$XDG_DATA_HOME/robot_homing/<robot>.jsonl``).
- ``compare_homing(history, now, config) -> HomingDrift``: per joint, the shift from the previous homing, the deviation
  from the baseline (the median of the last ``baseline_n`` homings) and the spread so far.
- ``stock.homing_repeatability``: the same rule as a registered diagnostic; value = the worst joint's |deviation| in deg.

Two subtleties the comparison handles, because a naive "zero now minus zero then" gets both wrong:

1. **Which frame the reading is in.** An absolute output encoder (a UR's) reads the same angle across power cycles, so
   readings compare directly. A geared joint whose only absolute encoder is on the motor rotor (a moteus with its
   on-board encoder) knows the output only modulo one rotor turn after a power cycle: ``period_rad = 2*pi / ratio``.
   Readings from different board boots are then compared modulo that period (the boot ids say which). A purely
   incremental encoder (``period_rad = 0``) has no persistent frame across boots at all; only same-boot homings compare.
2. **What a shift can blame.** With both stops measured, the span (upper - lower) separates the causes: the reference
   moved with the span unchanged = the encoder slipped against the link (homing has corrected it; the slip itself is the
   longevity signal); the span changed = a stop moved, wore, or backlash grew (the new zero may be wrong). One reference
   alone cannot split them; an outside oracle can (the camera seeing the arm: robot_dashboards ``felt_vs_seen_plane``).

Default limits (``HomingRepeatabilityConfig``): fail above 0.1 deg, warn above 0.05 deg per joint. WHY 0.1 deg: it is the
homing accuracy gate the homing track already scores every method by (homing_agent OBJECTIVES.md, ruler v1/v2: "0.1 deg
per joint"), derived from the 1 mm sim-to-real tool gate (one joint 0.1 deg off moves a tool 0.6-0.85 m out by 1.0-1.5
mm). A homing that moved by more than the accuracy homing is held to is, by that same yardstick, a different zero.
"""

from __future__ import annotations

import json
import math
import os
import statistics
import time
from collections.abc import Iterable, Mapping, Sequence
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any

from ..core import FAIL, NOT_RUN, PASS, WARN, Limits, Measure, judge, result, worst

SCHEMA = "homing-stamp/1"
DEG = 180.0 / math.pi


@dataclass(frozen=True)
class HomingStamp:
    """One homing of one robot.

    ``zero_rad``: joint -> the encoder reading at the joint's reference, in the encoder's own frame (BEFORE the define
    moved it to 0). ``stops_rad``: joint -> (lower, upper) readings at the two hard stops, either may be None.
    ``period_rad``: joint -> how far that frame can jump across a board power cycle (0 = no persistent frame, an
    incremental encoder; absent = an absolute output encoder, the frame persists). ``boot``: joint -> the board's boot
    identity at this homing (``stock.boot``'s board id + uptime origin, any string that is equal for the same boot).
    """

    robot: str
    stamp_s: float
    zero_rad: Mapping[str, float]
    homed: bool = True
    stops_rad: Mapping[str, tuple[float | None, float | None]] = field(default_factory=dict)
    period_rad: Mapping[str, float] = field(default_factory=dict)
    boot: Mapping[str, str] = field(default_factory=dict)
    method: str = ""
    detail: str = ""
    run: str = ""  # evidence: the run folder / recording this homing came from
    reset: tuple[str, ...] = ()  # joints whose baseline restarts HERE: a change someone accepted (a rebuilt hub, a re-anchor)

    def span_rad(self, joint: str) -> float | None:
        lower, upper = self.stops_rad.get(joint, (None, None))
        return None if lower is None or upper is None else upper - lower

    def to_dict(self) -> dict[str, Any]:
        out = {"schema": SCHEMA, **asdict(self)}
        out["stops_rad"] = {j: list(v) for j, v in self.stops_rad.items()}
        return out

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> HomingStamp:
        if data.get("schema", SCHEMA) != SCHEMA:
            raise ValueError(f"not a {SCHEMA} record: {data.get('schema')!r}")
        fields = {k: data[k] for k in cls.__dataclass_fields__ if k in data}
        fields["zero_rad"] = {str(j): float(v) for j, v in fields.get("zero_rad", {}).items()}
        fields["stops_rad"] = {str(j): (None if v[0] is None else float(v[0]), None if v[1] is None else float(v[1]))
                               for j, v in fields.get("stops_rad", {}).items()}
        fields["reset"] = tuple(fields.get("reset", ()))
        return cls(**fields)


def stamp_from_result(result: Any, robot: str, *, stamp_s: float | None = None, period_rad: Mapping[str, float] | None = None,
                      boot: Mapping[str, str] | None = None, method: str = "", run: str = "") -> HomingStamp:
    """A HomingStamp from a robot_skills ``HomingResult`` (duck-typed: ``homed``, ``detail``, ``zero``, ``stops``).

    The hard-stop readings come from ``result.stops`` (a robot_models StopMap: ``sides`` of ``joint``, ``side`` -1/+1,
    ``q_rad``); a joint homed on its stops alone gets their midpoint as its reference reading when ``zero`` lacks it."""

    stops: dict[str, list[float | None]] = {}
    for side in getattr(getattr(result, "stops", None), "sides", ()) or ():
        if side.q_rad is None or side.side not in (-1, 1):
            continue
        stops.setdefault(side.joint, [None, None])[0 if side.side < 0 else 1] = float(side.q_rad)
    zero = {str(j): float(v) for j, v in dict(getattr(result, "zero", {}) or {}).items()}
    for joint, (lower, upper) in stops.items():
        if joint not in zero and lower is not None and upper is not None:
            zero[joint] = 0.5 * (lower + upper)
    return HomingStamp(robot=robot, stamp_s=time.time() if stamp_s is None else stamp_s, zero_rad=zero,
                       homed=bool(getattr(result, "homed", False)), stops_rad={j: (v[0], v[1]) for j, v in stops.items()},
                       period_rad=dict(period_rad or {}), boot=dict(boot or {}), method=method,
                       detail=str(getattr(result, "detail", "")), run=run)


# ---- the log: one append-only JSONL file per robot ---------------------------------------------------------------------


def default_log_path(robot: str) -> Path:
    """``$XDG_DATA_HOME/robot_homing/<robot>.jsonl`` (``~/.local/share/...``). WHY outside any repo: it is the robot's
    lifetime record, written by every checkout and deployment that homes it; git carries code, not this evidence."""

    root = Path(os.environ.get("XDG_DATA_HOME") or Path.home() / ".local/share")
    safe = "".join(c if c.isalnum() or c in "-_." else "_" for c in robot)
    return root / "robot_homing" / f"{safe}.jsonl"


class HomingLog:
    """Append-only homing history. ``append`` writes one line and flushes it; ``read`` skips (and counts) bad lines."""

    def __init__(self, path: str | Path):
        self.path = Path(path)
        self.skipped = 0

    @classmethod
    def for_robot(cls, robot: str) -> HomingLog:
        return cls(default_log_path(robot))

    def append(self, stamp: HomingStamp) -> None:
        self.path.parent.mkdir(parents=True, exist_ok=True)
        with self.path.open("a", encoding="utf-8") as f:
            f.write(json.dumps(stamp.to_dict(), sort_keys=True) + "\n")
            f.flush()
            os.fsync(f.fileno())

    def read(self, robot: str | None = None) -> list[HomingStamp]:
        self.skipped = 0
        if not self.path.exists():
            return []
        stamps = []
        for line in self.path.read_text(encoding="utf-8").splitlines():
            if not line.strip():
                continue
            try:
                stamp = HomingStamp.from_dict(json.loads(line))
            except (ValueError, TypeError, KeyError):
                self.skipped += 1  # WHY skip, not raise: one torn line must not hide a robot's whole history
                continue
            if robot is None or stamp.robot == robot:
                stamps.append(stamp)
        return sorted(stamps, key=lambda s: s.stamp_s)


# ---- the comparison --------------------------------------------------------------------------------------------------


@dataclass(frozen=True)
class HomingRepeatabilityConfig:
    """``limits`` on the worst joint's |deviation from baseline| in deg (fail 0.1, warn 0.05: see the module docstring).
    ``baseline_n``: the baseline is the median of the last n comparable homings (WHY a median: one bad homing in the
    history must not drag the baseline toward itself; WHY 5: gate S4 judges "the spread of 5 homes", robot_skills
    tasks/acceptance/gates.py). A real change therefore stays red until it is either accepted (``HomingStamp.reset``) or
    repeated by 3 of the last 5 homings, when the median moves onto it. ``joint_limits``: per-joint overrides, deg."""

    limits: Limits = Limits.at_most(0.1, warn=0.05)
    baseline_n: int = 5
    joint_limits: Mapping[str, Limits] = field(default_factory=dict)


@dataclass(frozen=True)
class JointDrift:
    joint: str
    verdict: str
    code: str
    zero_deg: float | None  # this homing's reading
    shift_deg: float | None  # minus the previous comparable homing's
    deviation_deg: float | None  # minus the baseline (median of the last baseline_n)
    spread_deg: float | None  # sample std of the comparable history (the repeatability so far); None under 2
    span_change_deg: float | None  # this span minus the baseline span, when both stops were measured
    n_history: int  # comparable earlier homings
    cause: str  # what the numbers can blame, in words
    limit_deg: float | None


@dataclass(frozen=True)
class HomingDrift:
    verdict: str
    code: str
    message: str
    joints: tuple[JointDrift, ...]
    worst_joint: str = ""
    worst_deviation_deg: float | None = None

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


def _wrap(delta: float, period: float | None) -> float:
    if not period:
        return delta
    return (delta + period / 2.0) % period - period / 2.0


def _since_reset(stamps: Sequence[HomingStamp], joint: str) -> list[HomingStamp]:
    """The stamps from the last one that reset ``joint``'s baseline on (all of them when none did); sorted input."""

    for i in range(len(stamps) - 1, -1, -1):
        if joint in stamps[i].reset:
            return list(stamps[i:])
    return list(stamps)


def _comparable(earlier: HomingStamp, now: HomingStamp, joint: str) -> bool:
    """Is ``earlier``'s reading of ``joint`` in a frame ``now``'s can be compared with?"""

    if not earlier.homed or joint not in earlier.zero_rad:
        return False
    period = now.period_rad.get(joint)
    if period is None or period > 0:
        return True  # absolute output encoder, or a known ambiguity we wrap away
    same_boot = now.boot.get(joint) and now.boot.get(joint) == earlier.boot.get(joint)
    return bool(same_boot)  # incremental: only within one board boot


def _relative(earlier: HomingStamp, now: HomingStamp, joint: str) -> float:
    """``earlier``'s reading expressed near ``now``'s (unwrapped by the period when the boots differ)."""

    delta = now.zero_rad[joint] - earlier.zero_rad[joint]
    same_boot = now.boot.get(joint) and now.boot.get(joint) == earlier.boot.get(joint)
    return delta if same_boot else _wrap(delta, now.period_rad.get(joint))


def _cause(deviation: float | None, span_change: float | None, limit: float | None) -> str:
    if deviation is None or limit is None or abs(deviation) <= limit:
        if span_change is not None and limit is not None and abs(span_change) > limit:
            return "the span between the stops changed although the reference held: a stop wore or moved, or backlash grew"
        return ""
    if span_change is None:
        return ("the reference reading moved: the encoder slipped against the link, or the reference itself moved; one "
                "reference cannot tell which (measure both stops, or check against the camera)")
    if abs(span_change) <= limit:
        return ("the reference moved with the stop span unchanged: the encoder slipped against the link (homing has "
                "re-zeroed it; frames taught before it are off by the shift)")
    return "the stop span changed too: a stop moved or wore, or backlash grew; the new zero itself may be wrong"


def compare_homing(history: Sequence[HomingStamp], now: HomingStamp,
                   config: HomingRepeatabilityConfig = HomingRepeatabilityConfig()) -> HomingDrift:
    """Judge ``now`` against the earlier homings of the same robot (``history``, any order; ``now`` itself excluded)."""

    if not now.homed:
        return HomingDrift(NOT_RUN, "NotHomed", f"this homing did not define a zero: {now.detail}", ())
    earlier = sorted((s for s in history if s.robot == now.robot and s is not now and s.stamp_s < now.stamp_s),
                     key=lambda s: s.stamp_s)
    joints = []
    for joint in sorted(now.zero_rad):
        limits = config.joint_limits.get(joint, config.limits)
        limit = limits.error_high
        past = [s for s in _since_reset(earlier, joint) if _comparable(s, now, joint)]
        zero_deg = now.zero_rad[joint] * DEG
        if joint in now.reset:
            shift = _relative(past[-1], now, joint) * DEG if past else None
            joints.append(JointDrift(joint, NOT_RUN, "Rebaselined", zero_deg, shift, None, None, None, len(past),
                                     "accepted as the new baseline (reset)", limit))
            continue
        if not past:
            joints.append(JointDrift(joint, NOT_RUN, "NoHistory", zero_deg, None, None, None, None, 0,
                                     "first comparable homing: this one becomes the baseline", limit))
            continue
        offsets = [_relative(s, now, joint) * DEG for s in past]  # now - each earlier, deg
        shift = offsets[-1]
        recent = offsets[-config.baseline_n:]
        deviation = statistics.median(recent)
        # the spread of the history itself, in now's frame (earlier readings = now - offset)
        spread = statistics.stdev([-o for o in offsets]) if len(offsets) >= 2 else None
        span_now = now.span_rad(joint)
        spans = [s.span_rad(joint) for s in past[-config.baseline_n:]]
        spans = [s for s in spans if s is not None]
        span_change = (span_now - statistics.median(spans)) * DEG if span_now is not None and spans else None
        verdict, code = judge(abs(deviation), limits)
        if verdict == PASS and span_change is not None:
            span_verdict, span_code = judge(abs(span_change), limits)
            if span_verdict != PASS:
                verdict, code = span_verdict, "SpanChanged"
        elif verdict != PASS:
            code = "ZeroMoved"
        joints.append(JointDrift(joint, verdict, code if verdict != PASS else "", zero_deg, shift, deviation, spread,
                                 span_change, len(past), _cause(deviation, span_change, limit), limit))

    judged = [j for j in joints if j.deviation_deg is not None]
    if not judged:
        return HomingDrift(NOT_RUN, "NoHistory", f"first homing of {now.robot} on record: it becomes the baseline",
                           tuple(joints))
    head = max(judged, key=lambda j: abs(j.deviation_deg))
    verdict = worst(j.verdict for j in judged)
    bad = [j for j in judged if j.verdict in (WARN, FAIL)]
    if bad:
        words = "; ".join(f"{j.joint} {j.deviation_deg:+.3f} deg ({j.cause or j.code})" for j in bad)
        message = f"homing moved on {len(bad)} joint(s): {words}"
        code = FAIL_CODE if verdict == FAIL else WARN_CODE
    else:
        message = (f"homing repeated: worst joint {head.joint} {head.deviation_deg:+.3f} deg from its baseline "
                   f"({head.n_history} earlier homings)")
        code = ""
    return HomingDrift(verdict, code, message, tuple(joints), head.joint, head.deviation_deg)


FAIL_CODE, WARN_CODE = "HomingMoved", "HomingDrifting"


# ---- the same rule as a registered diagnostic -------------------------------------------------------------------------


def homing_repeatability(config: HomingRepeatabilityConfig, data) -> Any:
    """``data`` = ``(history, now)``: earlier HomingStamps (or their dicts) and this one. value = the worst joint's
    |deviation from its baseline| in deg; not_run on the first homing of a robot or one that did not home."""

    history, now = data
    history = [HomingStamp.from_dict(s) if isinstance(s, Mapping) else s for s in history]
    now = HomingStamp.from_dict(now) if isinstance(now, Mapping) else now
    drift = compare_homing(history, now, config)
    value = None if drift.worst_deviation_deg is None else abs(drift.worst_deviation_deg)
    head = next((j for j in drift.joints if j.joint == drift.worst_joint), None)
    measures = [Measure("joints", len(drift.joints), "1"),
                Measure("history", head.n_history if head else 0, "1")]
    if head is not None:
        measures += [Measure("shift_from_previous", head.shift_deg, "deg"), Measure("spread", head.spread_deg, "deg")]
    return result(config, value=value, unit="deg", metric="|deviation from baseline|", limits=config.limits,
                  title="homing repeatability", message=drift.message,
                  verdict=drift.verdict, code=drift.code or None,
                  measurements=tuple(measures),
                  why="re-check what was calibrated in the old frame (hand-eye, taught poses); inspect the joint named"
                  if drift.verdict in (WARN, FAIL) else "",
                  # x / y: one point per joint (the series a bar or trend view draws), deviation from baseline in deg
                  payload={"x": [j.joint for j in drift.joints], "y": [j.deviation_deg for j in drift.joints],
                           "drift": drift.to_dict(), "robot": now.robot})


def check_and_log(now: HomingStamp, log: HomingLog | None = None,
                  config: HomingRepeatabilityConfig = HomingRepeatabilityConfig()) -> HomingDrift:
    """What a deployment calls after every homing: compare with the robot's history, THEN append (so a homing is never
    compared with itself). A homing that did not define a zero is logged too: refusals are part of the robot's life."""

    log = log or HomingLog.for_robot(now.robot)
    drift = compare_homing(log.read(now.robot), now, config)
    log.append(now)
    return drift


def series(stamps: Iterable[HomingStamp], joint: str) -> list[tuple[float, float]]:
    """(stamp_s, reading deg) of one joint over a history, every homed stamp unwrapped onto the latest one's frame
    where the frames are comparable; what a trend plot draws."""

    stamps = sorted((s for s in stamps if s.homed and joint in s.zero_rad), key=lambda s: s.stamp_s)
    if not stamps:
        return []
    last = stamps[-1]
    return [(s.stamp_s, (last.zero_rad[joint] - _relative(s, last, joint)) * DEG) for s in stamps
            if s is last or _comparable(s, last, joint)]


__all__ = ["SCHEMA", "HomingDrift", "HomingLog", "HomingRepeatabilityConfig", "HomingStamp", "JointDrift", "check_and_log",
           "compare_homing", "default_log_path", "homing_repeatability", "series", "stamp_from_result"]
