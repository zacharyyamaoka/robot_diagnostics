"""The standard diagnostics of each robot_msgs reading type, as pure data: one frozen dataclass per type whose fields are named tasks.

    from robot_diagnostics import ServoDiagnostics
    spec = ServoDiagnostics()                                   # robot_msgs ServoState readings
    spec.temperature.max                                        # Limits(warn_high=60.0, error_high=70.0)

Zach, Daily Note 2026-12-10: "for each kinda like standard type it should have its own like CameraDiaginstics which btw is basically
just like pure data ... then all each thing needs to do is kinda define the variables for the diagnistics. and then if you want to
extend it you can always do that etc. for your partiuclar part." So:

- **Use:** ``ServoDiagnostics()``; every field is a task with its default thresholds (and where they came from, ``limits_from``).
- **Change a threshold:** ``dataclasses.replace(spec, temperature=dataclasses.replace(spec.temperature, max=Limits.at_most(80.0)))``.
- **Turn a task off:** set its field to None.
- **Extend for your part:** subclass and add fields (``class MoteusServoDiagnostics(ServoDiagnostics): ...``), or override a field's
  default there (a moteus fault table). A task is any ``TaskKind``, yours included.

A field that is not a task (``member``, ``rollup``) configures the spec itself. Every number below has a WHY and its provenance; the
catalog row it came from is named (``defaults.DEFAULTS``) so the live default and the offline default stay one number.
"""

from __future__ import annotations

import dataclasses
from dataclasses import dataclass, field
from typing import Any, Iterator

from ..core import Limits
from ..rollup import RollupConfig
from .tasks import IDLE, BoxChart, Counter, Flags, Heartbeat, Percent, Rate, Staleness, is_task

at_most, at_least = Limits.at_most, Limits.at_least

# WHY 5 s as every staleness's error bound: robot_msgs DiagnosticRecord.STALE_FLOOR_S (io-diagnostics' rule; rqt, Lichtblick and the
# ROS aggregator use the same floor): past it an observer shows the part stale whatever we say, so a reading this old is an error.
STALE_ERROR_S = 5.0
# WHY 3 periods as the warn bound: the catalog's gap_factor 3 (driver.loop_rate, camera.frame_rate), DroneCAN's and record v0's
# "3x the period" rule for a dropped stretch.
GAP_FACTOR = 3.0


@dataclass(frozen=True)
class Diagnostics:
    """The base of every spec: a heartbeat (his auto-created ``component_heartbeat``: is the part still answering), which reading
    of a multi-member message to read (``member``: a ServoState of several servos), and how the tasks roll up into the part's one
    verdict (``rollup``: stock.rollup's rule; a task that could not run makes it warn, never pass)."""

    heartbeat: Heartbeat | None = Heartbeat(limits=at_most(STALE_ERROR_S, warn=1.0), limits_from="proposed")
    member: int = 0
    rollup: RollupConfig = RollupConfig(title="diagnostics", tolerate_fail=0, not_run_is="warn")

    def tasks(self) -> Iterator[tuple[str, Any]]:
        """(name, task) for every field that holds a task, in declaration order; a field set to None is off."""

        for spec_field in dataclasses.fields(self):
            value = getattr(self, spec_field.name)
            if value is not None and is_task(value):
                yield spec_field.name, value


# ==================================================================================================== servo

# WHY 50 Hz: the catalog's driver.loop_rate (his v5 demo's loop period mean_max warn 0.020 s, "his code"); set it per bus.
SERVO_HZ = 50.0
# WHY 0.98 and 1.1 (agent, robot_components' first rules 2026-12-10): effort within 2 % of its cap is on the cap; a velocity 10 %
# over its limit is over speed. Used by ServoDiagnostics.with_settings, which knows the part's caps.
SATURATION_FRACTION = 0.98
OVERSPEED_FRACTION = 1.1


@dataclass(frozen=True)
class ServoDiagnostics(Diagnostics):
    """A servo's live diagnostics from its robot_msgs ``ServoState`` readings (one servo: ``member`` picks it from a multi-servo
    state). ``saturation`` and ``overspeed`` need the part's effort and velocity caps: ``with_settings(ServoSettings)`` fills them."""

    # WHY warn at 3 periods of 50 Hz (0.06 s): GAP_FACTOR; the part stopped answering for three of its ticks
    heartbeat: Heartbeat | None = Heartbeat(limits=at_most(STALE_ERROR_S, warn=GAP_FACTOR / SERVO_HZ), limits_from="proposed")
    # The driver returns the same sample again: its stamp stopped moving (robot_components' StateStale, in seconds, not steps).
    stamp: Staleness | None = Staleness(source="header.stamp", limits=at_most(STALE_ERROR_S, warn=GAP_FACTOR / SERVO_HZ),
                                        limits_from="proposed", title="state stamp")
    # catalog driver.loop_rate (his code): warn below 50 Hz - 10 % (ROS FrequencyStatus tolerance), fail below half (stock.sample_rate);
    # a gap over 3 periods is a dropped stretch. WHY no upper bound: a faster read is not a fault on a live part.
    rate: Rate | None = Rate(source="header.stamp", limits=at_least(SERVO_HZ / 2, warn=SERVO_HZ * 0.9),
                             max_gap=Limits(warn_high=GAP_FACTOR / SERVO_HZ), limits_from="his code", title="read rate")
    # catalog driver.board_temp (his code): max warn 60 / error 70 Cel, mean warn 55 / error 65 Cel.
    temperature: BoxChart | None = BoxChart(source="temperature", unit="Cel", max=at_most(70.0, warn=60.0),
                                            mean=at_most(65.0, warn=55.0), limits_from="his code")
    # WHY no limits: the catalog's driver.bus_voltage band (30-45 V, proposed) is the 36 V rack supply's; a servo's supply is its
    # own. A reading (min shown) until your part sets it: replace(spec.voltage, min=at_least(30.0), max=at_most(45.0)).
    voltage: BoxChart | None = BoxChart(source="voltage", unit="V", headline="min", limits_from="none")
    # robot_msgs ServoState: "fault the board's integer fault code per servo with 0 = no fault". A driver's own code table
    # (moteus: 32-50 fault, 96-105 limiter) is an extension (docs/how-to/extend-a-spec.md).
    fault: Flags | None = Flags(source="fault", code="ServoFault", ok=(0,), unlisted="error", limits_from="contract")
    # catalog driver.saturation (agent, bam_rack_twin envelope.py SATURATION_GATE): more than 2 % of readings on the effort cap warns.
    saturation: Percent | None = None
    # robot_components' OverSpeed (agent): any reading over 1.1 x the velocity cap warns.
    overspeed: Percent | None = None

    def with_settings(self, settings: Any) -> ServoDiagnostics:
        """This spec with ``saturation`` / ``overspeed`` set from a robot_msgs ``ServoSettings``' ``max_effort`` /
        ``max_velocity`` (a cap that is None or 0 leaves its task off). Pure: a new spec."""

        changes: dict[str, Any] = {}
        max_effort = getattr(settings, "max_effort", None)
        if max_effort:
            changes["saturation"] = Percent(source="effort", absolute=True, above=SATURATION_FRACTION * float(max_effort),
                                            source_unit="N.m",
                                            limits=Limits(warn_high=2.0), limits_from="agent", title="effort on its cap")
        max_velocity = getattr(settings, "max_velocity", None)
        if max_velocity:
            changes["overspeed"] = Percent(source="velocity", absolute=True, above=OVERSPEED_FRACTION * float(max_velocity),
                                           source_unit="rad/s",
                                           limits=Limits(warn_high=0.0), limits_from="agent", title="over speed")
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


@dataclass(frozen=True)
class CameraDiagnostics(Diagnostics):
    """A colour camera's live diagnostics from its robot_msgs ``Image`` readings."""

    # WHY warn at 3 frame periods of 30 fps (0.1 s): GAP_FACTOR
    heartbeat: Heartbeat | None = Heartbeat(limits=at_most(STALE_ERROR_S, warn=GAP_FACTOR / CAMERA_FPS), limits_from="proposed")
    stamp: Staleness | None = Staleness(source="header.stamp", limits=at_most(STALE_ERROR_S, warn=GAP_FACTOR / CAMERA_FPS),
                                        limits_from="proposed", title="frame stamp")
    # catalog camera.frame_rate (proposed): ROS FrequencyStatus tolerance 10 % below 30 fps warns, under half fails (stock.sample_rate);
    # a gap over 3 frame periods is a dropped stretch.
    # WHY stream_stamp, not "header.stamp": the rate is judged while the camera streams; an idle one (read-only, no frames) is ok.
    frame_rate: Rate | None = Rate(source=stream_stamp, limits=at_least(CAMERA_FPS / 2, warn=CAMERA_FPS * 0.9),
                                   max_gap=Limits(warn_high=GAP_FACTOR / CAMERA_FPS), limits_from="proposed")
    # robot_components' BlankImage (agent): any blank frame in the window warns.
    blank: Percent | None = Percent(source=blank_frame, limits=Limits(warn_high=0.0), limits_from="agent", title="blank frames")


@dataclass(frozen=True)
class RgbdCameraDiagnostics(CameraDiagnostics):
    """An RGBD camera's live diagnostics from its robot_msgs ``RgbdFrame`` readings: the colour image's checks (read through
    ``color``) plus how much of the depth image is valid."""

    stamp: Staleness | None = Staleness(source="color.header.stamp", limits=at_most(STALE_ERROR_S, warn=GAP_FACTOR / CAMERA_FPS),
                                        limits_from="proposed", title="frame stamp")
    frame_rate: Rate | None = Rate(source=stream_color_stamp, limits=at_least(CAMERA_FPS / 2, warn=CAMERA_FPS * 0.9),
                                   max_gap=Limits(warn_high=GAP_FACTOR / CAMERA_FPS), limits_from="proposed")
    blank: Percent | None = Percent(source=blank_color, limits=Limits(warn_high=0.0),
                                    limits_from="agent", title="blank frames")
    # WHY 50 % (agent, robot_components' min_valid_depth_fraction 0.5): a live scene, not the catalog's flat-target fill rate
    # (depth.fill_rate: 98 / 99 % on a flat target at a known distance, which a working camera misses on a cluttered belt).
    depth_valid: BoxChart | None = BoxChart(source=valid_depth_percent, unit="%", headline="mean", mean=Limits(warn_low=50.0),
                                            limits_from="agent", title="valid depth")


# ==================================================================================================== IMU

# WHY 200 Hz: the catalog's imu.rate (proposed: "set expected_hz to the IMU's configured rate").
IMU_HZ = 200.0


@dataclass(frozen=True)
class ImuDiagnostics(Diagnostics):
    """An IMU's live diagnostics from its robot_msgs ``Imu`` readings. The catalog's bias, noise and gravity checks need the IMU at
    rest and its datasheet: they stay offline (catalog imu.*)."""

    heartbeat: Heartbeat | None = Heartbeat(limits=at_most(STALE_ERROR_S, warn=GAP_FACTOR / IMU_HZ), limits_from="proposed")
    stamp: Staleness | None = Staleness(source="header.stamp", limits=at_most(STALE_ERROR_S, warn=GAP_FACTOR / IMU_HZ),
                                        limits_from="proposed", title="sample stamp")
    rate: Rate | None = Rate(source="header.stamp", limits=at_least(IMU_HZ / 2, warn=IMU_HZ * 0.9),
                             max_gap=Limits(warn_high=GAP_FACTOR / IMU_HZ), limits_from="proposed", title="sample rate")


# ==================================================================================================== CAN bus

@dataclass(frozen=True)
class CanBusDiagnostics(Diagnostics):
    """A CAN / CAN-FD bus's live diagnostics from its adapter's robot_msgs ``CanBusStatus`` readings."""

    # ISO 11898-1 fault confinement (robot_msgs CAN_BUS_STATES): warning and passive mean errors are piling up; bus_off means the
    # controller left the bus.
    state: Flags | None = Flags(source="state", code="CanBus", ok=("active",), warn=("warning", "passive"), error=("bus_off",),
                                unlisted="error", limits_from="contract", title="bus state")
    # The transmit / receive error counters' rise over the window (TEC / REC): readings until a bus's own budget is known.
    tx_errors: Counter | None = Counter(source="tx_error_count", delta=True, limits_from="none", title="transmit errors")
    rx_errors: Counter | None = Counter(source="rx_error_count", delta=True, limits_from="none", title="receive errors")


# ==================================================================================================== the computer

@dataclass(frozen=True)
class ComputerDiagnostics(Diagnostics):
    """A computer's live diagnostics from a robot_msgs ``Metrics`` reading carrying ``cpu_percent`` (the busiest core),
    ``memory_percent``, ``disk_free_percent`` and ``cpu_temp_c`` (any it lacks stays not_run). WHY Metrics: robot_msgs has no
    computer state type yet (robot_models' ComputerState is not a robot_msgs message), and "numbers travel as Metrics"."""

    # WHY a slower heartbeat: a host sampler reports about once a second, so warn after 3 of its periods (GAP_FACTOR) and error at
    # twice the stale floor (the floor is 5 periods of a 1 Hz record; a 1 Hz reading gets the same 10 periods' grace in seconds)
    heartbeat: Heartbeat | None = Heartbeat(limits=at_most(STALE_ERROR_S * 2, warn=GAP_FACTOR), limits_from="proposed")
    # ROS 2 diagnostic_common_diagnostics cpu_monitor: warning_percentage = 90 on any core, no error level (read 2026-12-10).
    cpu: BoxChart | None = BoxChart(source="[cpu_percent]", unit="%", headline="mean", mean=Limits(warn_high=90.0),
                                    limits_from="proposed", title="cpu load")
    # ROS 2 diagnostic_common_diagnostics ram_monitor: warning_percentage = 90, no error level (read 2026-12-10).
    memory: BoxChart | None = BoxChart(source="[memory_percent]", unit="%", headline="mean", mean=Limits(warn_high=90.0),
                                       limits_from="proposed", title="memory used")
    # ROS 2 diagnostic_common_diagnostics hd_monitor: free_percent_low 5 (warn), free_percent_crit 1 (error).
    disk_free: BoxChart | None = BoxChart(source="[disk_free_percent]", unit="%", headline="min", min=at_least(1.0, warn=5.0),
                                          limits_from="proposed", title="disk free")
    # catalog rack.host (proposed): max warn 85 / error 95 Cel, an agent proposal. ROS
    # diagnostic_common_diagnostics has no CPU temperature default (its sensors_monitor reads each chip's own high / crit
    # from lm-sensors); kept as the catalog's proposal until a chip's datasheet replaces them.
    cpu_temp: BoxChart | None = BoxChart(source="[cpu_temp_c]", unit="Cel", max=at_most(95.0, warn=85.0), limits_from="proposed",
                                         title="cpu temperature")


STANDARD_SPECS: dict[str, type[Diagnostics]] = {
    "control/ServoState": ServoDiagnostics,
    "sensor/Image": CameraDiagnostics,
    "sensor/RgbdFrame": RgbdCameraDiagnostics,
    "sensor/Imu": ImuDiagnostics,
    "control/CanBusStatus": CanBusDiagnostics,
    "std/Metrics": ComputerDiagnostics,
}
"""Each robot_msgs reading type (its like_keras registry name) and its standard spec."""


__all__ = ["stream_color_stamp", "stream_stamp", "CAMERA_FPS", "CanBusDiagnostics", "CameraDiagnostics", "ComputerDiagnostics", "Diagnostics", "GAP_FACTOR", "IMU_HZ",
           "ImuDiagnostics", "OVERSPEED_FRACTION", "RgbdCameraDiagnostics", "SATURATION_FRACTION", "SERVO_HZ", "STALE_ERROR_S",
           "STANDARD_SPECS", "ServoDiagnostics", "blank_color", "blank_frame", "valid_depth_percent"]
