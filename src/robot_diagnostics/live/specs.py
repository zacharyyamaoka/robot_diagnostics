"""The standard diagnostics of each robot_msgs reading type, as pure data: its metrics are the fields, its gates one block.

    from robot_diagnostics import ServoDiagnostics
    spec = ServoDiagnostics()                                   # robot_msgs ServoState readings
    spec.temperature                                            # BoxChart(source="temperature", unit="Cel", ...): a metric
    spec.gates.get("temperature.max")                           # Gate(Thresholds(warn_high=60.0, error_high=70.0), "his code")
    hotter = spec.with_gates({"temperature.max": at_most(80.0, warn=70.0)})    # a part tunes its gates, nothing else

Zach, Daily Note 2026-12-11: "you can just define the diaginstics super compactly here at the top"; "if you have a robot part
following a stock driver, than really all you will need to change is like the Gates" (PEP 0004).

Zach, Daily Note 2026-12-10: "for each kinda like standard type it should have its own like CameraDiaginstics which btw is basically
just like pure data ... then all each thing needs to do is kinda define the variables for the diagnistics. and then if you want to
extend it you can always do that etc. for your partiuclar part." So:

- **Use:** ``ServoDiagnostics()``; every field is a metric (a robot_metrics stat bound to its source), ``gates`` judges them.
- **Change a threshold:** ``spec.with_gates({"temperature.max": at_most(80.0)})``. The pre-0.3.0 way still works:
  ``dataclasses.replace(spec, temperature=dataclasses.replace(spec.temperature, max=Limits.at_most(80.0)))`` (an inline
  threshold overrides the block's gate on the same reading).
- **Track without judging:** a metric with no gate is shown, never rolled up. **Turn a metric off:** set its field to None.
- **Extend for your part:** subclass and add fields and gates (``gates = ServoDiagnostics.gates | {...}``).

A field that is not a metric (``member``, ``rollup``, ``gates``) configures the spec itself. Every number below has a WHY and its
provenance; the catalog row it came from is named (``defaults.DEFAULTS``) so the live and offline defaults stay one number.
"""

from __future__ import annotations

import dataclasses
from dataclasses import dataclass, field
import time
from collections.abc import Mapping
from typing import Any, Iterator

from robot_metrics import Metrics

from ..core import Thresholds
from ..rollup import RollupConfig
from .gates import Gates, agent, at_least, at_most, contract, levels, only, proposed
from .kinds import IDLE, BoxChart, Counter, Flags, Heartbeat, Percent, Rate, Staleness, is_metric

# WHY 5 s as every staleness's error bound: robot_msgs DiagnosticRecord.STALE_FLOOR_S (io-diagnostics' rule; rqt, Lichtblick and the
# ROS aggregator use the same floor): past it an observer shows the part stale whatever we say, so a reading this old is an error.
STALE_ERROR_S = 5.0
# WHY 3 periods as the warn bound: the catalog's gap_factor 3 (driver.loop_rate, camera.frame_rate), DroneCAN's and record v0's
# "3x the period" rule for a dropped stretch.
GAP_FACTOR = 3.0


_UNSET: Any = object()


@dataclass(frozen=True)
class Diagnostics(Metrics):
    """The base of every spec: a robot_metrics ``Metrics`` holder (its fields are metrics) plus the ``gates`` that judge them
    and the ``rollup`` that makes the part's one verdict. A heartbeat (his auto-created ``component_heartbeat``: is the part
    still answering), which reading of a multi-member message to read (``member``: a ServoState of several servos), how the
    metrics roll up (``rollup``: stock.rollup's rule; a gate that could not run makes it warn, never pass), and the ``gates``:
    one block keyed ``"<metric>"`` / ``"<metric>.<reading>"`` (a gate on a metric the spec does not have, or turned off, is
    unused).

    It holds its own state (robot-diagnostics 0.5.0, PEP 0005; Zach, 2026-12-12: "each metric has a metric.state so then you
    can easily batch set and get the state from all the metrics"):

        dx = ServoDiagnostics()
        dx.update(reading)                 # every metric reads its source and updates only its own state
        dx.temperature.update(71.2, now)   # or one metric, from anywhere
        snapshot = dx.get_state()          # the dx-state/2 dict: a like_keras component's State holds it
        dx.set_state(snapshot)
        dx.compute()                       # {metric: StatResult}; dx.diagnose(path=...) -> DiagnosticRecords
        ServoDiagnostics()(readings)       # offline: a recorded run in one call

    The pure functions (``update(spec, dx_state, reading, now)``, ``diagnose`` ...) stay and give the same answers: the methods
    run them. Each spec makes its own copies of its metrics, so two parts built from one spec class never share a state."""

    heartbeat: Heartbeat | None = Heartbeat()
    member: int = 0
    rollup: RollupConfig = RollupConfig(title="diagnostics", tolerate_fail=0, not_run_is="warn")
    gates: Gates = Gates({"heartbeat": proposed(at_most(STALE_ERROR_S, warn=1.0))})

    def metrics(self) -> Iterator[tuple[str, Any]]:
        """(name, metric) for every field that holds a metric, in declaration order; a field set to None is off."""

        for spec_field in dataclasses.fields(self):
            value = getattr(self, spec_field.name)
            if value is not None and is_metric(value):
                yield spec_field.name, value

    def named_metrics(self, prefix: str = "") -> Iterator[tuple[str, Any]]:
        for name, value in self.metrics():
            yield prefix + name, value

    def tasks(self) -> Iterator[tuple[str, Any]]:
        """Deprecated name of ``metrics`` (PEP 0004)."""

        return self.metrics()

    def with_gates(self, changes: Any) -> Diagnostics:
        """This spec with some gates replaced or added (None removes one): ``spec.with_gates({"temperature.max": at_most(80)})``.
        Pure: a new spec (with empty states)."""

        return dataclasses.replace(self, gates=self.gates | changes)

    # ---- the stateful face: a robot_metrics Metrics holder, over the dx-state/2 shape -------------------------------------
    def _holder(self) -> dict:
        extra = self.__dict__.get("_dx", _UNSET)
        if extra is _UNSET:
            extra = {"readings": 0, "t": None, "seen": [], "tasks": {}}
            object.__setattr__(self, "_dx", extra)
        return extra

    def get_state(self) -> dict[str, Any]:
        """Every metric's state at once, as the dx-state/2 dict the pure functions read (plain JSON-safe data)."""

        from .engine import SCHEMA

        extra = self._holder()
        states = {}
        for name, metric in self.metrics():
            states[name] = metric.get_state() if hasattr(metric, "get_state") else extra["tasks"].get(name, metric.start())
        return {"schema": SCHEMA, "readings": extra["readings"], "t": extra["t"], "metrics": states,
                "seen": list(extra["seen"])}

    def set_state(self, dx_state: Mapping[str, Any]) -> None:
        """Put back a dx_state (``get_state``'s, or one the pure functions made); a dx-state/1 starts every metric again."""

        from .engine import _states

        states = _states(dx_state)
        extra = self._holder()
        extra.update(readings=dx_state.get("readings", 0), t=dx_state.get("t"),
                     seen=list(dx_state.get("seen") or []), tasks={})
        for name, metric in self.metrics():
            if hasattr(metric, "set_state"):
                if name in states:
                    metric.set_state(states[name])
                else:
                    metric.reset()
            elif name in states:
                extra["tasks"][name] = states[name]

    def reset(self) -> None:
        for _, metric in self.metrics():
            if hasattr(metric, "reset"):
                metric.reset()
        object.__setattr__(self, "_dx", {"readings": 0, "t": None, "seen": [], "tasks": {}})

    def _clock(self, reading: Any, now: float | None) -> float:
        if now is not None:
            return float(now)
        stamp = getattr(getattr(reading, "header", None), "stamp", None)
        return float(stamp) if stamp is not None else time.time()

    def _now(self, now: float | None) -> float:
        if now is not None:
            return float(now)
        t = self._holder()["t"]
        return float(t) if t is not None else time.time()

    def update(self, reading: Any, now: float | None = None) -> None:  # type: ignore[override]
        """Add one whole reading: every metric reads its ``source`` and updates its own state. ``now`` defaults to the
        reading's ``header.stamp`` (else the wall clock)."""

        from . import engine

        self.set_state(engine.update(self, self.get_state(), reading, self._clock(reading, now)))

    def update_metric(self, name: str, value: Any, now: float | None = None) -> None:
        """One value into the metric named ``name``, from any code path (``dx.temperature.update(value, now)`` alike)."""

        from . import engine

        self.set_state(engine.update_metric(self, self.get_state(), name, value, time.time() if now is None else now))

    def close(self) -> None:
        """Nothing to close: a live diagnostic has no run boundary."""

    def compute(self, now: float | None = None, *, tick: str | None = None) -> dict[str, Any]:  # type: ignore[override]
        """``{metric: StatResult}`` at ``now`` (default: the last update's clock): the numbers, no verdicts."""

        from . import engine

        return engine.compute(self, self.get_state(), self._now(now), tick=tick)

    def judge(self, now: float | None = None, path: str = "", *, tick: str | None = None) -> list:
        """The gates' verdicts: the rollup's ``Result`` first, then one per metric."""

        from . import engine

        return engine.judge(self, self.get_state(), self._now(now), path, tick=tick)

    def diagnose(self, now: float | None = None, path: str = "", **kwargs: Any) -> list:
        """``judge`` as robot_msgs ``DiagnosticRecord``s, the rollup first (``path`` is the part's)."""

        from . import engine

        return engine.diagnose(self, self.get_state(), self._now(now), path, **kwargs)

    def merge(self, other: Any) -> None:  # type: ignore[override]
        """Another producer's state (a ``Diagnostics`` of the same spec, or its ``get_state``) merged into this one."""

        from . import engine

        state = other.get_state() if isinstance(other, Diagnostics) else other
        self.set_state(engine.merge_states(self, self.get_state(), state))

    def __call__(self, readings: Any, *, now: Any = None) -> dict[str, Any]:  # type: ignore[override]
        """Offline in one line: every reading of a recorded run through a fresh copy of this spec, then ``compute`` at the
        last reading. ``now(reading)`` is the clock (default: each reading's ``header.stamp``). Pure: this spec's own state
        is not touched."""

        copy = self.fresh()
        last = None
        for reading in readings:
            last = self._clock(reading, None if now is None else now(reading))
            copy.update(reading, last)
        return copy.compute(last)


# ==================================================================================================== servo

# WHY 50 Hz: the catalog's driver.loop_rate (his v5 demo's loop period mean_max warn 0.020 s, "his code"); set it per bus.
SERVO_HZ = 50.0
# WHY 0.98 and 1.1 (agent, robot_components' first rules 2026-12-10): effort within 2 % of its cap is on the cap; a velocity 10 %
# over its limit is over speed. Used by ServoDiagnostics.with_settings, which knows the part's caps.
SATURATION_FRACTION = 0.98
OVERSPEED_FRACTION = 1.1


SERVO_GAP_S = GAP_FACTOR / SERVO_HZ


@dataclass(frozen=True)
class ServoDiagnostics(Diagnostics):
    """A servo's live diagnostics from its robot_msgs ``ServoState`` readings (one servo: ``member`` picks it from a multi-servo
    state). ``saturation`` and ``overspeed`` need the part's effort and velocity caps: ``with_settings(ServoConfig)`` fills them."""

    heartbeat: Heartbeat | None = Heartbeat()
    # The driver returns the same sample again: its stamp stopped moving (robot_components' StateStale, in seconds, not steps).
    stamp: Staleness | None = Staleness(source="header.stamp", title="state stamp")
    rate: Rate | None = Rate(source="header.stamp", title="read rate")
    temperature: BoxChart | None = BoxChart(source="temperature", unit="Cel")
    # WHY no gate: the catalog's driver.bus_voltage band (30-45 V, proposed) is the 36 V rack supply's; a servo's supply is its
    # own. Tracked (min shown) until your part sets one: spec.with_gates({"voltage.min": at_least(30.0)}).
    voltage: BoxChart | None = BoxChart(source="voltage", unit="V", headline="min")
    fault: Flags | None = Flags(source="fault", code="ServoFault")
    saturation: Percent | None = None     # filled by with_settings(ServoConfig): it needs the effort cap
    overspeed: Percent | None = None      # filled by with_settings(ServoConfig): it needs the velocity cap
    gates: Gates = Gates({
        # WHY warn at 3 periods of 50 Hz (0.06 s): GAP_FACTOR, the part stopped answering for three of its ticks
        "heartbeat": proposed(at_most(STALE_ERROR_S, warn=SERVO_GAP_S)),
        "stamp": proposed(at_most(STALE_ERROR_S, warn=SERVO_GAP_S)),
        # catalog driver.loop_rate (his code): warn below 50 Hz - 10 % (ROS FrequencyStatus tolerance), fail below half
        # (stock.sample_rate); a gap over 3 periods is a dropped stretch. WHY no upper bound: a faster read is not a fault.
        "rate": at_least(SERVO_HZ / 2, warn=SERVO_HZ * 0.9),
        "rate.max_gap": at_most(warn=SERVO_GAP_S),
        # catalog driver.board_temp (his code): max warn 60 / error 70 Cel, mean warn 55 / error 65 Cel.
        "temperature.max": at_most(70.0, warn=60.0),
        "temperature.mean": at_most(65.0, warn=55.0),
        # robot_msgs ServoState: "fault the board's integer fault code per servo with 0 = no fault". A driver's own code table
        # (moteus: 32-50 fault, 96-105 limiter) is an extension: spec.with_gates({"fault": levels(error=((32, 50),), ...)}).
        "fault": contract(only(0)),
        # catalog driver.saturation (agent, bam_rack_twin envelope.py SATURATION_GATE): more than 2 % of readings on the cap warns.
        "saturation": agent(at_most(warn=2.0)),
        # robot_components' OverSpeed (agent): any reading over 1.1 x the velocity cap warns.
        "overspeed": agent(at_most(warn=0.0)),
    }, owner="his code")

    def with_settings(self, settings: Any) -> ServoDiagnostics:
        """This spec with ``saturation`` / ``overspeed`` set from a robot_msgs ``ServoConfig``' ``max_effort`` /
        ``max_velocity`` (a cap that is None or 0 leaves its task off). Pure: a new spec."""

        changes: dict[str, Any] = {}
        max_effort = getattr(settings, "max_effort", None)
        if max_effort:
            changes["saturation"] = Percent(source="effort", absolute=True, above=SATURATION_FRACTION * float(max_effort),
                                            source_unit="N.m", title="effort on its cap")
        max_velocity = getattr(settings, "max_velocity", None)
        if max_velocity:
            changes["overspeed"] = Percent(source="velocity", absolute=True, above=OVERSPEED_FRACTION * float(max_velocity),
                                           source_unit="rad/s", title="over speed")
        return dataclasses.replace(self, **changes) if changes else self


# ==================================================================================================== cameras

# WHY 30 fps: the catalog's camera.frame_rate (proposed: "30 fps ... until the stream says"); set it per camera.
CAMERA_FPS = 30.0


def blank_frame(image: Any) -> bool | None:
    """True when every sampled pixel of a robot_msgs ``Image`` holds the same value: a covered lens, a dark scene or a dead stream
    (robot_components' BlankImage). WHY sampled (a grid of about 32 x 32 pixels, a strided view, no copy): a full 1080p min/max is
    milliseconds, and a read must stay cheap; a real scene that is uniform on the grid but not off it is not a working camera
    either."""

    data = getattr(image, "data", None)
    if data is None or not getattr(data, "size", 0):
        return None
    step = max(1, min(data.shape[0], data.shape[1]) // 32)
    grid = data[::step, ::step]
    return bool(grid.min() == grid.max())


def valid_depth_percent(frame: Any) -> float | None:
    """The share of a depth image's sampled pixels with a valid (> 0) depth, in %; reads ``frame.depth`` (a robot_msgs RgbdFrame)
    or the frame itself (a depth Image). Sampled on the same ~32 x 32 grid as ``blank_frame``."""

    depth = getattr(frame, "depth", frame)
    data = getattr(depth, "data", None)
    if data is None or not getattr(data, "size", 0):
        return None
    step = max(1, min(data.shape[0], data.shape[1]) // 32)
    grid = data[::step, ::step]
    return float((grid > 0).mean()) * 100.0


def stream_stamp(image: Any) -> float | str | None:
    """A frame's ``header.stamp``, or ``IDLE`` when the camera marks it idle (``header.meta["stream"] == "idle"``: opened
    read-only and not streaming, as a plug-in launcher opens it; driver_obsbot and driver_realsense write the same mark). The
    frame-rate task judges a stream only; an idle camera reads ok with its frame rate "idle" (2026-12-11)."""

    header = getattr(image, "header", None)
    if header is None:
        return None
    if (getattr(header, "meta", None) or {}).get("stream") == IDLE:
        return IDLE
    return getattr(header, "stamp", None)


def stream_color_stamp(frame: Any) -> float | str | None:
    """``stream_stamp`` of an RGBD frame's colour image."""

    return stream_stamp(getattr(frame, "color", None))


def blank_color(frame: Any) -> bool | None:
    """``blank_frame`` of an RGBD frame's colour image."""

    return blank_frame(getattr(frame, "color", None))


CAMERA_GAP_S = GAP_FACTOR / CAMERA_FPS
_CAMERA_GATES = Gates({
    # WHY warn at 3 frame periods of 30 fps (0.1 s): GAP_FACTOR
    "heartbeat": proposed(at_most(STALE_ERROR_S, warn=CAMERA_GAP_S)),
    "stamp": proposed(at_most(STALE_ERROR_S, warn=CAMERA_GAP_S)),
    # catalog camera.frame_rate (proposed): ROS FrequencyStatus tolerance 10 % below 30 fps warns, under half fails
    # (stock.sample_rate); a gap over 3 frame periods is a dropped stretch.
    "frame_rate": proposed(at_least(CAMERA_FPS / 2, warn=CAMERA_FPS * 0.9)),
    "frame_rate.max_gap": proposed(at_most(warn=CAMERA_GAP_S)),
    # robot_components' BlankImage (agent): any blank frame in the window warns.
    "blank": agent(at_most(warn=0.0)),
    # WHY 50 % (agent, robot_components' min_valid_depth_fraction 0.5): a live scene, not the catalog's flat-target fill rate
    # (depth.fill_rate: 98 / 99 % on a flat target at a known distance, which a working camera misses on a cluttered belt).
    "depth_valid.mean": agent(at_least(warn=50.0)),
})


@dataclass(frozen=True)
class CameraDiagnostics(Diagnostics):
    """A colour camera's live diagnostics from its robot_msgs ``Image`` readings."""

    heartbeat: Heartbeat | None = Heartbeat()
    stamp: Staleness | None = Staleness(source="header.stamp", title="frame stamp")
    # WHY stream_stamp, not "header.stamp": the rate is judged while the camera streams; an idle one (read-only, no frames) is ok.
    frame_rate: Rate | None = Rate(source=stream_stamp)
    blank: Percent | None = Percent(source=blank_frame, title="blank frames")
    gates: Gates = _CAMERA_GATES


@dataclass(frozen=True)
class RgbdCameraDiagnostics(CameraDiagnostics):
    """An RGBD camera's live diagnostics from its robot_msgs ``RgbdFrame`` readings: the colour image's checks (read through
    ``color``) plus how much of the depth image is valid."""

    stamp: Staleness | None = Staleness(source="color.header.stamp", title="frame stamp")
    frame_rate: Rate | None = Rate(source=stream_color_stamp)
    blank: Percent | None = Percent(source=blank_color, title="blank frames")
    depth_valid: BoxChart | None = BoxChart(source=valid_depth_percent, unit="%", headline="mean", title="valid depth")


# ==================================================================================================== IMU

# WHY 200 Hz: the catalog's imu.rate (proposed: "set expected_hz to the IMU's configured rate").
IMU_HZ = 200.0


@dataclass(frozen=True)
class ImuDiagnostics(Diagnostics):
    """An IMU's live diagnostics from its robot_msgs ``Imu`` readings. The catalog's bias, noise and gravity checks need the IMU at
    rest and its datasheet: they stay offline (catalog imu.*)."""

    heartbeat: Heartbeat | None = Heartbeat()
    stamp: Staleness | None = Staleness(source="header.stamp", title="sample stamp")
    rate: Rate | None = Rate(source="header.stamp", title="sample rate")
    gates: Gates = Gates({
        "heartbeat": at_most(STALE_ERROR_S, warn=GAP_FACTOR / IMU_HZ),
        "stamp": at_most(STALE_ERROR_S, warn=GAP_FACTOR / IMU_HZ),
        "rate": at_least(IMU_HZ / 2, warn=IMU_HZ * 0.9),
        "rate.max_gap": at_most(warn=GAP_FACTOR / IMU_HZ),
    }, owner="proposed")


# ==================================================================================================== CAN bus

@dataclass(frozen=True)
class CanBusDiagnostics(Diagnostics):
    """A CAN / CAN-FD bus's live diagnostics from its adapter's robot_msgs ``CanBusStatus`` readings."""

    state: Flags | None = Flags(source="state", code="CanBus", ok=("active",), title="bus state")
    # The transmit / receive error counters' rise over the window (TEC / REC): tracked until a bus's own budget is known.
    tx_errors: Counter | None = Counter(source="tx_error_count", delta=True, title="transmit errors")
    rx_errors: Counter | None = Counter(source="rx_error_count", delta=True, title="receive errors")
    gates: Gates = Gates({
        "heartbeat": proposed(at_most(STALE_ERROR_S, warn=1.0)),
        # ISO 11898-1 fault confinement (robot_msgs CAN_BUS_STATES): warning and passive mean errors are piling up; bus_off
        # means the controller left the bus.
        "state": contract(levels(warn=("warning", "passive"), error=("bus_off",), unlisted="error")),
    })


# ==================================================================================================== the computer

@dataclass(frozen=True)
class ComputerDiagnostics(Diagnostics):
    """A computer's live diagnostics from a robot_msgs ``Metrics`` reading carrying ``cpu_percent`` (the busiest core),
    ``memory_percent``, ``disk_free_percent`` and ``cpu_temp_c`` (any it lacks stays not_run). WHY Metrics: robot_msgs has no
    computer state type yet (robot_models' ComputerState is not a robot_msgs message), and "numbers travel as Metrics"."""

    heartbeat: Heartbeat | None = Heartbeat()
    cpu: BoxChart | None = BoxChart(source="[cpu_percent]", unit="%", headline="mean", title="cpu load")
    memory: BoxChart | None = BoxChart(source="[memory_percent]", unit="%", headline="mean", title="memory used")
    disk_free: BoxChart | None = BoxChart(source="[disk_free_percent]", unit="%", headline="min", title="disk free")
    cpu_temp: BoxChart | None = BoxChart(source="[cpu_temp_c]", unit="Cel", title="cpu temperature")
    gates: Gates = Gates({
        # WHY a slower heartbeat: a host sampler reports about once a second, so warn after 3 of its periods (GAP_FACTOR) and
        # error at twice the stale floor.
        "heartbeat": at_most(STALE_ERROR_S * 2, warn=GAP_FACTOR),
        # ROS 2 diagnostic_common_diagnostics cpu_monitor / ram_monitor: warning_percentage = 90, no error level (2026-12-10).
        "cpu.mean": at_most(warn=90.0),
        "memory.mean": at_most(warn=90.0),
        # ROS 2 diagnostic_common_diagnostics hd_monitor: free_percent_low 5 (warn), free_percent_crit 1 (error).
        "disk_free.min": at_least(1.0, warn=5.0),
        # catalog rack.host (proposed): max warn 85 / error 95 Cel, an agent proposal; ROS has no CPU temperature default.
        "cpu_temp.max": at_most(95.0, warn=85.0),
    }, owner="proposed")


STANDARD_SPECS: dict[str, type[Diagnostics]] = {
    "control/ServoState": ServoDiagnostics,
    "sensor/Image": CameraDiagnostics,
    "sensor/RgbdFrame": RgbdCameraDiagnostics,
    "sensor/Imu": ImuDiagnostics,
    "control/CanBusStatus": CanBusDiagnostics,
    "std/Metrics": ComputerDiagnostics,
}
"""Each robot_msgs reading type (its like_keras registry name) and its standard spec."""


__all__ = ["CAMERA_GAP_S", "SERVO_GAP_S", "stream_color_stamp", "stream_stamp", "CAMERA_FPS", "CanBusDiagnostics", "CameraDiagnostics", "ComputerDiagnostics", "Diagnostics", "GAP_FACTOR", "IMU_HZ",
           "ImuDiagnostics", "OVERSPEED_FRACTION", "RgbdCameraDiagnostics", "SATURATION_FRACTION", "SERVO_HZ", "STALE_ERROR_S",
           "STANDARD_SPECS", "ServoDiagnostics", "blank_color", "blank_frame", "valid_depth_percent"]
