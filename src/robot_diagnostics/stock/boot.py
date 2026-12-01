"""Boot continuity: did this board keep power since we last saw it?

A board that counts milliseconds since it booted (moteus ``MILLISECOND_COUNTER``, register 0x070, a uint32 that wraps at
~49.7 days) and reports a fixed identity (moteus ``UUID1..4``, 0x150-0x153) answers that question by itself: read the
pair now, compare with the pair remembered last time, and the counter must have advanced by the host's elapsed time.

WHY (Zach, 2026-11-30): "if the board is still on the same time stamp since it was last turned on then you know the board
didn't lose power ... if so then we can support not recalibrating, if yes then we may need to." Reconnecting a USB adapter
does not power-cycle the board; a power cut resets its counter and may lose its incremental position, which is what homing
re-establishes. So the verdict here decides whether the homed state still holds.

Stdlib only. The pure part is ``classify_boot(last, now, config) -> BootDecision``; the read is the driver's (moteus_servo
``boot_stamp``); ``stock.boot_continuity`` is the same rule as a registered diagnostic.

The rule (``BootToleranceConfig`` holds the numbers and where they came from):

- DIFFERENT_BOARD: both reads carry an identity and they differ.
- REBOOTED: the counter dropped, or it is more than the tolerance below ``last + host elapsed``.
- SAME_BOOT: same identity, the counter did not drop, and ``|counter - (last + host elapsed)|`` is within the tolerance.
- UNKNOWN: no record, no counter (firmware without the register), no identity, a possible counter wrap, a host clock that
  went backwards, or a counter that ran AHEAD of the host. UNKNOWN fails safe: the caller re-homes.

Host elapsed time comes from ``CLOCK_BOOTTIME`` (counts suspend) when both reads were on the same host boot, else from the
wall clock. Each read's host stamp is the midpoint of its query round trip, so half of each round trip is added to the
tolerance.
"""

from __future__ import annotations

from dataclasses import asdict, dataclass
from enum import Enum
from typing import Any, Mapping

from ..core import FAIL, NOT_RUN, PASS, Limits, Measure, result

SCHEMA = "boot-stamp/1"


class BootVerdict(str, Enum):
    SAME_BOOT = "SAME_BOOT"
    REBOOTED = "REBOOTED"
    DIFFERENT_BOARD = "DIFFERENT_BOARD"
    UNKNOWN = "UNKNOWN"


@dataclass(frozen=True)
class BootStamp:
    """One read of a board's identity and uptime counter, with the host's clocks at that moment."""

    board_id: str  # the board's fixed identity (moteus uuid, 32 hex); "" = it did not report one
    uptime_ms: int | None  # ms since the board booted, already unsigned; None = the firmware has no such register
    host_wall_s: float  # time.time() at the read's midpoint
    host_boottime_s: float  # CLOCK_BOOTTIME at the read's midpoint (monotonic, counts suspend)
    host_boot_id: str = ""  # /proc/sys/kernel/random/boot_id: whether host_boottime_s values are comparable
    round_trip_s: float = 0.0  # the query's send -> reply time; the counter was sampled somewhere inside it
    counter_bits: int = 32  # the counter wraps at 2**counter_bits ms
    subject: str = ""  # which board, in words ("272813EF/can11")

    def to_dict(self) -> dict[str, Any]:
        return {"schema": SCHEMA, **asdict(self)}

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> "BootStamp":
        if data.get("schema", SCHEMA) != SCHEMA:
            raise ValueError(f"not a {SCHEMA} record: {data.get('schema')!r}")
        fields = {k: data[k] for k in cls.__dataclass_fields__ if k in data}
        return cls(**fields)


@dataclass(frozen=True)
class BootToleranceConfig:
    """How far the board's counter may disagree with the host's elapsed time and still be the same boot.

    tolerance_ms = abs_ms + drift_ppm * 1e-6 * elapsed_ms + (last.round_trip_s + now.round_trip_s) / 2 * 1000

    WHY these defaults (measured 2026-11-30 on CAN 11, board e68d08fb, moteus r4.11, adapter 272813EF, six query-only reads
    over 48.5 s; evidence bam_ws src/deployments/pendulum_can11/experiments/boot_clock_20261130.json): the board's counter
    ran 663-789 ppm FAST against the host's CLOCK_BOOTTIME (the board clocks from the STM32G4's internal RC oscillator,
    trimmed, not a crystal), and each read sat within half its round trip + 1 ms (the counter's quantum) of that line;
    round trips were 1.8-9.6 ms. drift_ppm 10000 is the RC oscillator's datasheet worst case over temperature (+-1 %,
    STM32G4 HSI16), 13x the measured drift; abs_ms 20 covers scheduler jitter around the read (20x the quantum).
    WHY generous is cheap here: a power cut puts the counter behind by the board's WHOLE uptime at the cut (plus the time
    it was off), so a reboot is missed only if the board had been up less than 20 ms + 1 % of the host time since the
    last read (36 s per hour) when it lost power. Read at every reconnect and that window stays small; too tight a
    tolerance would only cost needless re-homes.
    """

    abs_ms: float = 20.0
    drift_ppm: float = 10000.0


@dataclass(frozen=True)
class BootDecision:
    verdict: BootVerdict
    code: str  # PascalCase reason: SameBoot, CounterDropped, CounterBehind, DifferentBoard, NoRecord, NoCounter, ...
    message: str
    elapsed_s: float | None = None  # host time between the two reads
    expected_ms: float | None = None  # last counter + elapsed
    residual_ms: float | None = None  # counter now - expected (negative = the board lost time: it rebooted)
    tolerance_ms: float | None = None
    clock: str = ""  # which host clock gave elapsed_s: boottime | wall

    @property
    def kept_power(self) -> bool:
        return self.verdict is BootVerdict.SAME_BOOT

    def to_dict(self) -> dict[str, Any]:
        out = asdict(self)
        out["verdict"] = self.verdict.value
        return out


def _unknown(code: str, message: str, **rest) -> BootDecision:
    return BootDecision(BootVerdict.UNKNOWN, code, message, **rest)


def classify_boot(last: BootStamp | None, now: BootStamp, config: BootToleranceConfig = BootToleranceConfig()) -> BootDecision:
    """Same boot, rebooted, a different board, or unknown, from the remembered read ``last`` and the read ``now``."""

    if last is None:
        return _unknown("NoRecord", "no earlier read of this board to compare with")
    if last.uptime_ms is None or now.uptime_ms is None:
        return _unknown("NoCounter", "the board does not report an uptime counter (firmware without the register)")
    if not last.board_id or not now.board_id:
        return _unknown("NoBoardId", "a read carries no board identity, so 'the same board' cannot be shown")
    if last.board_id.lower() != now.board_id.lower():
        return BootDecision(BootVerdict.DIFFERENT_BOARD, "DifferentBoard",
                            f"board identity changed: {last.board_id} -> {now.board_id}")

    if last.host_boot_id and last.host_boot_id == now.host_boot_id:
        elapsed_s, clock = now.host_boottime_s - last.host_boottime_s, "boottime"
    else:
        elapsed_s, clock = now.host_wall_s - last.host_wall_s, "wall"
    elapsed_ms = elapsed_s * 1000.0
    tolerance_ms = (config.abs_ms + config.drift_ppm * 1e-6 * max(elapsed_ms, 0.0)
                    + (last.round_trip_s + now.round_trip_s) / 2.0 * 1000.0)
    expected_ms = last.uptime_ms + elapsed_ms
    residual_ms = now.uptime_ms - expected_ms
    numbers = dict(elapsed_s=elapsed_s, expected_ms=expected_ms, residual_ms=residual_ms, tolerance_ms=tolerance_ms,
                   clock=clock)

    if elapsed_ms < -tolerance_ms:
        return _unknown("HostClockBackwards", f"the host's {clock} clock reads {elapsed_s:.3f} s since the last read",
                        **numbers)
    if now.uptime_ms < last.uptime_ms:
        # WHY before the wrap test: a wrap could also lower the counter, but only once last + elapsed passes 2**bits
        if expected_ms + tolerance_ms >= 2 ** now.counter_bits:
            return _unknown("CounterWrap", "the counter may have wrapped since the last read", **numbers)
        return BootDecision(BootVerdict.REBOOTED, "CounterDropped",
                            f"the counter dropped from {last.uptime_ms} to {now.uptime_ms} ms: the board rebooted", **numbers)
    if expected_ms + tolerance_ms >= 2 ** now.counter_bits:
        return _unknown("CounterWrap", "the counter may have wrapped since the last read", **numbers)
    if abs(residual_ms) <= tolerance_ms:
        return BootDecision(BootVerdict.SAME_BOOT, "SameBoot",
                            f"counter advanced {now.uptime_ms - last.uptime_ms} ms over {elapsed_ms:.0f} ms of host time "
                            f"(residual {residual_ms:+.1f} ms, tolerance {tolerance_ms:.1f} ms): the board kept power",
                            **numbers)
    if residual_ms < 0:
        return BootDecision(BootVerdict.REBOOTED, "CounterBehind",
                            f"counter is {-residual_ms:.0f} ms behind last + elapsed (tolerance {tolerance_ms:.1f} ms): "
                            "the board rebooted since the last read", **numbers)
    return _unknown("CounterAhead", f"counter is {residual_ms:.0f} ms ahead of last + elapsed (tolerance "
                    f"{tolerance_ms:.1f} ms): the host clock or the record is wrong", **numbers)


# ---- the same rule as a registered diagnostic -------------------------------------------------------------------------


@dataclass(frozen=True)
class BootContinuityConfig:
    tolerance: BootToleranceConfig = BootToleranceConfig()


def boot_continuity(config: BootContinuityConfig, data) -> Any:
    """``data`` = ``(last, now)`` BootStamps (or their dicts). value = |residual| in ms; pass only on SAME_BOOT; REBOOTED
    and DIFFERENT_BOARD fail; UNKNOWN is not_run (no evidence either way; a caller deciding on homing treats it as lost)."""

    last, now = data
    last = BootStamp.from_dict(last) if isinstance(last, Mapping) else last
    now = BootStamp.from_dict(now) if isinstance(now, Mapping) else now
    decision = classify_boot(last, now, config.tolerance)
    verdict = {BootVerdict.SAME_BOOT: PASS, BootVerdict.UNKNOWN: NOT_RUN}.get(decision.verdict, FAIL)
    value = None if decision.residual_ms is None else abs(decision.residual_ms)
    limits = Limits.at_most(decision.tolerance_ms) if decision.tolerance_ms is not None else Limits()
    return result(config, value=value, unit="ms", metric="residual", limits=limits, title="board kept power",
                  message=decision.message, verdict=verdict, code=None if verdict == PASS else decision.code,
                  measurements=tuple(Measure(k, v, u) for k, v, u in (
                      ("elapsed", decision.elapsed_s, "s"), ("residual", decision.residual_ms, "ms"),
                      ("tolerance", decision.tolerance_ms, "ms"))),
                  why="re-home: the board's incremental position may be gone" if verdict != PASS else "",
                  payload={"decision": decision.to_dict()})
