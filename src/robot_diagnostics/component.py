"""``PartDiagnostics``: a like_keras component that turns a robot part's state stream into its catalog diagnostics.

    import like_keras as lk
    from like_keras.part import part_component
    from robot_diagnostics.component import PartDiagnostics

    with lk.System("cell") as cell:
        joint = part_component(servo)                                   # the part (robot_models), on ports
        dx = PartDiagnostics(part_type=("servo", "bldc_driver"), subject="cell.j1")
        dx(read=joint.read)                                             # its readings in; DiagnosticRecords out

What it does, and nothing more (Zach, 2026-11-29: "the components are super light weight basically zero functional code in them.
all they do is add the call backs, buffers, etc"): keep a bounded window of readings (``window_s`` of them), every ``step_s`` of
reading time call the pure core ``robot_diagnostics.part.diagnose_part`` on it, and send the answer out:

- ``diagnostics`` (Out, std/DiagnosticRecord): after each evaluation, the rollup's record (path = ``subject``) and then one record per
  check (path = ``<subject>.<entry id>``), one per step, so a consumer with a queue input gets every one. A new evaluation replaces
  records not yet sent (the newest answer wins over a backlog).
- ``health``: the rollup's verdict (pass -> ok, warn -> warn, fail -> error; a rollup that could not run -> warn).
- ``log``: each verdict that changed, once, as the coded event ``diagnostics.verdict`` (args: entry, verdict, was, reason, value).

``read`` is a queue input, so the component steps once per reading and drops none while it keeps up. Its type is the servo contract's
read type (control/ServoState); ``PartDiagnostics.reading(type)`` is the same component for another part's read type.

Needs like_keras and robot_msgs (the ``like-keras`` extra) and the ``stock`` extra for the arithmetic. ``import robot_diagnostics``
never imports this module.
"""

from __future__ import annotations

import collections
import dataclasses
import re
from typing import Any

import like_keras as lk
from like_keras.component import path as component_path

from .core import FAIL, NOT_RUN, PASS, WARN, Result
from .part import PartDiagnosis, diagnose_part, part_types, reading_row, verdict_events
from .record import LEVEL_OF

READ_QUEUE = 64  # readings held between two steps of a busy group before the oldest is dropped
HEALTH_OF = {PASS: "ok", WARN: "warn", FAIL: "error", NOT_RUN: "warn"}


def to_diagnostic_record(result: Result, *, path: str, stamp: float, expected_period_s: float, mode: str = "operational") -> Any:
    """One Result as a robot_msgs ``DiagnosticRecord`` (the flat record a like_keras ``health`` port carries): level from the
    verdict (not_run -> unknown, never green), code and a one-sentence message. The numbers ride in the message; the full Result is
    ``record.to_record``'s."""

    from robot_msgs.std import DiagnosticRecord, Header

    value = "" if result.value is None else f" = {float(result.value):.4g} {result.unit}"
    return DiagnosticRecord(header=Header(stamp=float(stamp), frame_id=path), path=path, level=LEVEL_OF[result.verdict],
                            code=result.code, message=f"{result.title}{value}: {result.message}", mode=mode,
                            expected_period_s=float(expected_period_s))


class PartDiagnostics(lk.Component):
    """A part's readings in, its catalog diagnostics out (see the module docstring)."""

    @dataclasses.dataclass(frozen=True)
    class Params:
        part_type: str | tuple[str, ...] = "servo"  # a catalog part key, or several (a moteus servo: ("servo", "bldc_driver", "encoder"))
        subject: str = ""  # the path its records name; "" = this component's own path
        window_s: float = 5.0  # how much reading time each evaluation sees
        step_s: float = 1.0  # how often (in reading time) it evaluates; also each record's expected_period_s
        entries: tuple[str, ...] = ()  # run only these catalog entry ids; () = every one a reading stream can run
        member: str = ""  # which servo of a multi-servo reading; "" = its only one
        max_readings: int = 20000  # a hard bound on the buffer, whatever the rate

    read = lk.In("control/ServoState", queue=READ_QUEUE)
    diagnostics = lk.Out("std/DiagnosticRecord")

    def activate(self) -> None:
        params = self.params
        part_types(params.part_type)  # refuse an unknown part type before anything runs
        if not (params.window_s > 0 and params.step_s > 0):
            raise ValueError(f"window_s and step_s must be > 0, got {params.window_s}, {params.step_s}")
        self.readings: collections.deque = collections.deque(maxlen=int(params.max_readings))
        self.outbox: collections.deque = collections.deque()
        self.verdicts: dict[str, str] = {}
        self.latest: PartDiagnosis | None = None
        self.last_evaluated_t: float | None = None

    def forward(self, read: Any) -> Any:
        if read is not None:
            self._take(read)
        return self.outbox.popleft() if self.outbox else None

    def _take(self, read: Any) -> None:
        params = self.params
        row = reading_row(read, member=params.member)
        row.setdefault("t", self.now())  # a reading with no stamp is stamped when it arrived
        t = row["t"]
        if self.readings and t < self.readings[-1]["t"]:  # the part restarted its clock: a new stream
            self.readings.clear()
            self.last_evaluated_t = None
        self.readings.append(row)
        while self.readings and self.readings[0]["t"] < t - params.window_s:
            self.readings.popleft()
        if self.last_evaluated_t is None:
            self.last_evaluated_t = t
        if t - self.last_evaluated_t + 1e-9 < params.step_s:
            return
        self.last_evaluated_t = t
        self._evaluate(t)

    def _evaluate(self, t: float) -> None:
        params = self.params
        subject = params.subject or component_path(self)
        diagnosis = diagnose_part(params.part_type, list(self.readings), subject=subject, entries=params.entries, stamp=t)
        self.latest = diagnosis
        rollup = diagnosis.rollup
        self.health(HEALTH_OF[rollup.verdict], _health_code(rollup))
        events, self.verdicts = verdict_events(self.verdicts, diagnosis)
        for code, level, text, args in events:
            self.log.event(code, text, level=level, **args)
        records = [to_diagnostic_record(rollup, path=subject, stamp=t, expected_period_s=params.step_s)]
        records += [to_diagnostic_record(result, path=f"{subject}.{result.diagnostic}", stamp=t, expected_period_s=params.step_s)
                    for result in diagnosis.results]
        self.outbox.clear()
        self.outbox.extend(records)

    @classmethod
    def reading(cls, read_type: Any) -> type[PartDiagnostics]:
        """The same component with ``read`` typed for another part's read type (a registry name or a message class)."""

        name = re.sub(r"\W+", "", str(read_type).split("/")[-1].split(".")[-1].title())
        return type(f"{cls.__name__}{name}", (cls,), {"read": lk.In(read_type, queue=READ_QUEUE), "__module__": __name__})


def _health_code(rollup: Result) -> str:
    """The rollup's code for health; a pass needs none. WHY "Diagnostics." in front: on a dashboard the part's health code says
    which facility raised it (``Diagnostics.MembersFailing``), as robot_msgs' dotted codes do (``MoteusFault.33``)."""

    if rollup.verdict == PASS:
        return ""
    return f"Diagnostics.{rollup.code or 'NotRun'}"


__all__ = ["PartDiagnostics", "to_diagnostic_record", "HEALTH_OF"]
