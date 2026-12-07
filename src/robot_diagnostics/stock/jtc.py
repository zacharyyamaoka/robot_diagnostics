"""Joint trajectory controller (JTC) diagnostics: what a JTC can know every tick, as numbers you can scrub through.

A JTC streams a target trajectory to the servo boards and reads their state back. Three signals meet in it each tick
(Zach, 2026-11-27: "There is the target trajectory, Then we have the commanded trajectory, Then we have the measured
trajectory"):

- **target**: the trajectory sampled at the controller's clock (position, velocity, and effort = the feed-forward torque a
  model expects);
- **command**: what was actually sent (position, velocity, feed-forward, torque cap; NaN = a field not sent);
- **measured**: what the board reported (position, velocity, torque, mode, fault) and when it sampled it.

``JtcMonitor.step(tick)`` turns one tick into every diagnostic channel below. It keeps only what its detectors need
(the last tick time, dwell timers, a latch) and never looks ahead, so it runs inside ``controller.tick`` on a live robot.
``scan(run)`` runs the same ``step`` over a recorded run. WHY one rule for both (the robot_msgs ``ToleranceMonitor``
lesson): a live run and its replay can never disagree, and the playback shows exactly what the controller saw.

The ``jtc.*`` registry entries wrap ``scan`` as ordinary robot_diagnostics series diagnostics, so a host evaluates them
like any stock check (``evaluate("jtc.collision", JtcConfig(), run, subject="arm")``). WHY a drop-in: Zach, 2026-11-27,
"This should basically be building on the robot_diagnostics package, its just like drop in of that".

Channels (per joint unless marked *scalar*; SI units, angles in rad; viewers convert to degrees):

| group | channel | what | prior art |
|---|---|---|---|
| command | ``command_sent`` | 1 when a position, velocity or torque field was sent this tick | "quickly see if the joints are being sent anything" |
| command | ``command_offset_rad`` | command − target position (0 for a plain JTC; held, aborted or shifted otherwise) | ros2 JTC ``output`` vs ``reference`` |
| command | ``effort_cap_nm`` | the torque cap sent (NaN = the board's own cap) | moteus 0x025 maximum torque |
| timing | ``tick_period_s`` *scalar* | time since the previous tick | ros2_control ``periodicity`` |
| timing | ``missed_ticks`` *scalar* | periods the last gap skipped beyond one (> ``missed_factor`` x nominal) | ros2_control overruns |
| timing | ``state_age_s`` *scalar* | tick time − the state's sample time | ROS ``TimeStampStatus`` |
| timing | ``progress`` *scalar* | target clock / trajectory end, clipped to [0, 1] | JTC ``traj_time_`` |
| timing | ``late_s`` *scalar* | time past the trajectory end while the goal is not met | JTC ``goal_time``, MoveIt duration budget |
| tracking | ``position_error_rad`` | target − measured position | ros2 JTC state ``error`` |
| tracking | ``velocity_error_rad_s`` | target − measured velocity | ros2 JTC state ``error`` |
| tracking | ``path_margin_rad`` | path tolerance − abs(position error), while the target runs (< 0 = violated) | ``constraints.<joint>.trajectory`` |
| tracking | ``settled`` | after the end: abs(error) <= goal tolerance and abs(velocity) <= stopped velocity | ``constraints.<joint>.goal``, ``stopped_velocity_tolerance`` |
| effort | ``effort_residual_nm`` | measured torque − target effort | Haddadin 2017 eq. 32-34 (inverse-dynamics residual) |
| effort | ``effort_residual_filtered_nm`` | the residual through a first-order low-pass at ``residual_filter_hz`` (= the raw one when 0): what contact and collision judge | Haddadin 2017 eq. 47 |
| effort | ``at_cap`` | 1 when abs(measured torque) >= ``cap_fraction`` x the cap | moteus fault-register code 102 |
| contact | ``lead_rad`` | following error along the target's motion: sign(target velocity) x (target − measured) | robot_msgs ``Stall.lead`` |
| contact | ``blocked`` | the target moves, the joint lags by more than ``lead_rad`` and is slow, for ``blocked_dwell_s`` | homing's ``Stall``, generalised to a moving target |
| contact | ``contact`` | abs(residual) > ``contact_nm`` for ``residual_dwell_s``; not latched (warn) | libfranka ``joint_contact`` |
| contact | ``collision`` | blocked, or abs(residual) > ``collision_nm`` for the dwell, or at the cap while lagging; latched (fail) | libfranka ``joint_collision`` |
| speed | ``overspeed_rad_s`` | abs(measured velocity) − ``max_speed_rad_s`` (> 0 = over) | ``JointCommandSequence.max_speed`` |
| speed | ``drive_power_w`` | measured torque x measured velocity (> 0 = the drive adds energy) | the sequence's positive-work guard |
| limits | ``limit_margin_rad`` | distance to the nearest position limit (NaN when none are given) | ``servopos.position_min/max`` |
| servo | ``servo_timeout`` | board mode 11 (watchdog timed out) | moteus mode register |
| servo | ``servo_fault`` | board mode 1 (fault) | moteus fault codes 32-52 |
| verdict | ``outcome`` *scalar* | 0 running, 1 goal met, -4 path violated, -5 goal violated, -6 collision, -7 servo fault | FollowJointTrajectory result codes |
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Iterable, Mapping, Sequence

from .._numpy import np
from ..core import Evidence, Limits, Measure, result

# FollowJointTrajectory result codes (control_msgs), plus two of ours below the ROS range
RUNNING, SUCCEEDED = 0, 1
PATH_TOLERANCE_VIOLATED, GOAL_TOLERANCE_VIOLATED = -4, -5
COLLISION, SERVO_FAULT = -6, -7
OUTCOME_NAMES = {RUNNING: "running", SUCCEEDED: "goal met", PATH_TOLERANCE_VIOLATED: "path tolerance violated",
                 GOAL_TOLERANCE_VIOLATED: "goal tolerance violated", COLLISION: "collision", SERVO_FAULT: "servo fault"}

MODE_FAULT, MODE_POSITION, MODE_TIMEOUT = 1, 10, 11  # moteus mode register

PER_JOINT = ("command_sent", "command_offset_rad", "effort_cap_nm", "position_error_rad", "velocity_error_rad_s",
             "path_margin_rad", "settled", "effort_residual_nm", "at_cap", "lead_rad", "blocked", "contact", "collision",
             "overspeed_rad_s", "drive_power_w", "limit_margin_rad", "servo_timeout", "servo_fault",
             "effort_residual_filtered_nm")
SCALAR = ("tick_period_s", "missed_ticks", "state_age_s", "progress", "late_s", "outcome")
CHANNELS = PER_JOINT + SCALAR
# The flags whose first rise is an event (what a viewer marks and a scorer counts)
FLAGS = ("blocked", "contact", "collision", "servo_timeout", "servo_fault")

PerJoint = float | tuple[float, ...]


@dataclass(frozen=True)
class JtcTick:
    """One tick as the controller saw it. Arrays are per joint, in ``joint_names`` order; None = not known."""

    t: float  # the tick's time, s (one monotonic clock for the run)
    q_target: Sequence[float]  # rad: the target trajectory at the controller's clock
    q: Sequence[float]  # rad: measured
    qd_target: Sequence[float] | None = None
    effort_target: Sequence[float] | None = None  # N·m: the trajectory's effort (the feed-forward a model expects)
    q_command: Sequence[float] | None = None  # rad: the position sent (NaN = not sent)
    qd_command: Sequence[float] | None = None
    effort_command: Sequence[float] | None = None  # N·m: the feed-forward sent
    max_effort: Sequence[float] | None = None  # N·m: the cap sent (NaN = the board's own)
    qd: Sequence[float] | None = None
    effort: Sequence[float] | None = None  # N·m: the board's reported torque
    mode: Sequence[int] | None = None  # moteus mode per joint
    fault: Sequence[int] | None = None
    state_t: float | None = None  # when the measured state was sampled, same clock as t
    target_clock_s: float | None = None  # the controller's own trajectory clock (for progress)
    end_s: float | None = None  # the active trajectory's end on the target clock


@dataclass(frozen=True)
class JtcRun:
    """A recorded run: its ticks in time order, the joint names, and where it came from (an evidence pointer)."""

    ticks: Sequence[JtcTick]
    joint_names: tuple[str, ...]
    run: str = ""


@dataclass(frozen=True)
class JtcConfig:
    """Every threshold the JTC diagnostics use. A per-joint value is a scalar (every joint) or one value per joint.

    The defaults are a starting point, not a measured envelope: thresholds belong to a calibration on clean runs
    (Haddadin 2017 eq. 54: the worst free-motion residual plus a margin), which the JTC Diagnostics track does.
    """

    nominal_period_s: float = 0.01  # the host's tick period (the rack host's 100 Hz)
    missed_factor: float = 1.5  # a gap longer than this x nominal counts the skipped periods
    path_tolerance_rad: PerJoint = 0.05  # ros2 JTC constraints.<joint>.trajectory; 0 = not checked (bam_controllers v1's 0.05)
    goal_tolerance_rad: PerJoint = 0.0175  # constraints.<joint>.goal (1°); 0 = not checked
    stopped_velocity_rad_s: float = 0.01  # constraints.stopped_velocity_tolerance (the ROS default)
    goal_time_s: float = 1.0  # constraints.goal_time: how long after the end the goal may take
    moving_speed_rad_s: PerJoint = 0.05  # a target faster than this "should be moving": lead and blocked are defined
    lead_rad: PerJoint = 0.0175  # following error along the motion before a joint counts as lagging (1°)
    stall_speed_rad_s: PerJoint = 0.05  # measured speed below which a lagging joint is blocked
    blocked_dwell_s: float = 0.02
    contact_nm: PerJoint = 1.0  # abs(residual) above it: contact (warn, not latched)
    collision_nm: PerJoint = 2.5  # abs(residual) above it: collision (fail, latched)
    residual_dwell_s: float = 0.01
    # first-order low-pass on the residual before the contact/collision lines; 0 = off. WHY: the momentum observer's
    # residual is a low-pass of the external torque (Haddadin 2017 eq. 47), and the raw measured-minus-feed-forward
    # torque swings +-5 N·m in plain free motion on the bench (2026-11-27), so an unfiltered line cries wolf
    residual_filter_hz: float = 0.0
    # after the host missed ticks or a board timed out, the contact lines wait this long (s); 0 = off. WHY: a
    # time-driven JTC skips ahead after a stall and its boards catch up with large torques; that torque is explained by
    # the stall the monitor itself just saw, not by a contact (R6.HostStall, 2026-11-27)
    recover_s: float = 0.0
    cap_fraction: float = 0.95
    max_speed_rad_s: PerJoint = 3.0  # 171.9°/s: JointCommandSequence.max_speed's default
    position_limits_rad: tuple[tuple[float, float], ...] = ()  # (low, high) per joint; () = none known


def _per_joint(value: PerJoint, count: int, name: str):
    values = np.asarray(value, dtype=float).reshape(-1)
    if values.size == 1:
        return np.full(count, float(values[0]))
    if values.size != count:
        raise ValueError(f"{name} has {values.size} values for {count} joints")
    return values.copy()


def _array(values, count: int, fill: float = math.nan):
    if values is None:
        return np.full(count, fill)
    return np.asarray(values, dtype=float).reshape(count)


def _since(since: float, condition: bool, t: float) -> float:
    """When a joint's condition became true (NaN while false): the start of its dwell."""

    if not condition:
        return math.nan
    return t if math.isnan(since) else since


class JtcMonitor:
    """Every JTC diagnostic for one tick at a time. Causal: a tick's numbers depend only on it and the ticks before.

    WHY plain floats per joint inside ``step``, not numpy on (J,) arrays: an arm has a handful of joints, and each numpy
    call on a 2-element array costs ~0.5 µs, so the vectorised step took ~95 µs a tick against a 50 µs budget (JTC
    Diagnostics track I-003, 2026-11-27). The rules are the same; only the rows it returns are numpy arrays.
    """

    def __init__(self, config: JtcConfig, joint_names: Sequence[str]) -> None:
        self.config = config
        self.joint_names = tuple(joint_names)
        count = len(self.joint_names)
        self._count = count

        def line(value, name):
            return _per_joint(value, count, name).tolist()

        self._path_tol = line(config.path_tolerance_rad, "path_tolerance_rad")
        self._goal_line = [tol if tol > 0.0 else math.inf for tol in line(config.goal_tolerance_rad, "goal_tolerance_rad")]
        self._moving = line(config.moving_speed_rad_s, "moving_speed_rad_s")
        self._lead = line(config.lead_rad, "lead_rad")
        self._stall = line(config.stall_speed_rad_s, "stall_speed_rad_s")
        self._contact = line(config.contact_nm, "contact_nm")
        self._collision = line(config.collision_nm, "collision_nm")
        self._max_speed = line(config.max_speed_rad_s, "max_speed_rad_s")
        if config.position_limits_rad:
            limits = np.asarray(config.position_limits_rad, dtype=float).reshape(count, 2)
            self._low, self._high = limits[:, 0].tolist(), limits[:, 1].tolist()
        else:
            self._low = self._high = None
        self._nans = [math.nan] * count
        self._last_t: float | None = None
        # WHY "since" times, not summed dts: a dwell is time spent over the line, measured from the first tick that was
        # over it; summing dt would count the gap before that tick (a 10 ms dwell would pass on its first tick)
        self._blocked_since = [math.nan] * count
        self._contact_since = [math.nan] * count
        self._collision_since = [math.nan] * count
        self._latched = [False] * count
        self._filtered: list[float] | None = None  # the low-passed residual (None until the first tick)
        self._disturbed_t = -math.inf  # the last tick that missed periods or saw a board time out or fault
        self._outcome = RUNNING
        self._flag_state = {name: [False] * count for name in FLAGS}
        self.events: list[dict[str, Any]] = []  # {"t", "kind", "joint"}: each flag's rise on each joint, and the outcome

    @property
    def outcome(self) -> int:
        return self._outcome

    def _values(self, values, fill: float = math.nan) -> list[float]:
        if values is None:
            return [fill] * self._count
        out = values.tolist() if hasattr(values, "tolist") else [float(v) for v in values]
        if len(out) != self._count:
            raise ValueError(f"a tick field has {len(out)} values for {self._count} joints")
        return [float(v) for v in out]

    def step(self, tick: JtcTick) -> dict[str, Any]:
        config, count, isfinite, nan = self.config, self._count, math.isfinite, math.nan
        t = float(tick.t)
        dt = 0.0 if self._last_t is None else t - self._last_t
        if dt < 0.0:
            raise ValueError(f"tick times go backwards: {t} after {self._last_t}")
        period = nan if self._last_t is None else dt
        self._last_t = t
        nominal = config.nominal_period_s
        missed = 0.0 if not (period > config.missed_factor * nominal) else float(round(period / nominal) - 1)

        q_target, q = self._values(tick.q_target), self._values(tick.q)
        qd_target, qd = self._values(tick.qd_target, 0.0), self._values(tick.qd)
        effort, effort_target = self._values(tick.effort), self._values(tick.effort_target, 0.0)
        q_command, qd_command = self._values(tick.q_command), self._values(tick.qd_command)
        effort_command, cap = self._values(tick.effort_command), self._values(tick.max_effort)
        mode = None if tick.mode is None else self._values(tick.mode)
        has_qd = tick.qd is not None

        clock = t if tick.target_clock_s is None else float(tick.target_clock_s)
        end = nan if tick.end_s is None else float(tick.end_s)
        running = not (clock >= end)  # NaN end: the target is always running
        progress = nan if not isfinite(end) else (1.0 if end <= 0.0 else min(max(clock / end, 0.0), 1.0))

        # the residual's low-pass (first order), its state seeded on the first tick
        hz = config.residual_filter_hz
        residual = [effort[i] - effort_target[i] for i in range(count)]
        if not hz > 0.0:
            filtered = residual
        elif self._filtered is None or dt <= 0.0:
            filtered = [r if isfinite(r) else 0.0 for r in residual]
        else:
            alpha = dt / (dt + 1.0 / (2.0 * math.pi * hz))
            filtered = [f + alpha * ((r if isfinite(r) else 0.0) - f) for f, r in zip(self._filtered, residual)]
        if hz > 0.0:
            self._filtered = filtered

        disturbed = missed > 0.0 or (mode is not None and any(m in (MODE_TIMEOUT, MODE_FAULT) for m in mode))
        if disturbed:
            self._disturbed_t = t
        holding_off = config.recover_s > 0.0 and t - self._disturbed_t <= config.recover_s

        sent, offset, error, velocity_error, path_margin, settled = [], [], [], [], [], []
        at_cap, lead, blocked, contact, collision = [], [], [], [], []
        overspeed, drive_power, limit_margin, timeout, fault = [], [], [], [], []
        all_goal = True
        for i in range(count):
            e = q_target[i] - q[i]
            sent.append(1.0 if (isfinite(q_command[i]) or isfinite(qd_command[i]) or isfinite(effort_command[i])) else 0.0)
            offset.append(q_command[i] - q_target[i])
            error.append(e)
            velocity_error.append(qd_target[i] - qd[i])
            abs_e = abs(e)
            path_margin.append(self._path_tol[i] - abs_e if running and self._path_tol[i] > 0.0 else nan)
            goal_ok = abs_e <= self._goal_line[i] and (not has_qd or abs(qd[i]) <= config.stopped_velocity_rad_s)
            all_goal = all_goal and goal_ok
            settled.append(nan if running else float(goal_ok))

            capped = isfinite(cap[i]) and cap[i] > 0.0 and isfinite(effort[i]) and abs(effort[i]) >= config.cap_fraction * cap[i]
            at_cap.append(1.0 if capped else 0.0)
            moving = abs(qd_target[i]) > self._moving[i]
            lead_i = (e if qd_target[i] > 0.0 else -e) if moving else nan
            lead.append(lead_i)
            slow = has_qd and abs(qd[i]) < self._stall[i]
            lagging = moving and lead_i > self._lead[i]
            magnitude = abs(filtered[i])
            over_contact, over_collision = magnitude > self._contact[i], magnitude > self._collision[i]
            self._blocked_since[i] = _since(self._blocked_since[i], lagging and slow, t)
            self._contact_since[i] = _since(self._contact_since[i], over_contact, t)
            self._collision_since[i] = _since(self._collision_since[i], over_collision, t)
            blocked_i = lagging and slow and t - self._blocked_since[i] + 1e-12 >= config.blocked_dwell_s
            contact_i = over_contact and t - self._contact_since[i] + 1e-12 >= config.residual_dwell_s
            hit = blocked_i or (over_collision and t - self._collision_since[i] + 1e-12 >= config.residual_dwell_s) \
                or (capped and lagging)
            if holding_off:
                blocked_i = contact_i = hit = False
            self._latched[i] = self._latched[i] or hit
            blocked.append(1.0 if blocked_i else 0.0)
            contact.append(1.0 if contact_i else 0.0)
            collision.append(1.0 if self._latched[i] else 0.0)

            overspeed.append(abs(qd[i]) - self._max_speed[i])
            drive_power.append(effort[i] * qd[i])
            if self._low is None:
                limit_margin.append(nan)
            else:
                low, high = q[i] - self._low[i], self._high[i] - q[i]
                limit_margin.append(min(low, high) if isfinite(low) and isfinite(high) else nan)
            timeout.append(nan if mode is None else float(mode[i] == MODE_TIMEOUT))
            fault.append(nan if mode is None else float(mode[i] == MODE_FAULT))

        late = 0.0 if running or all_goal else max(clock - end, 0.0)

        # verdict: the first decisive thing that happened stays the outcome (ros2 JTC aborts once)
        if self._outcome == RUNNING:
            if any(f > 0.5 for f in fault):
                self._outcome = SERVO_FAULT
            elif any(self._latched):
                self._outcome = COLLISION
            elif any(m < 0.0 for m in path_margin):
                self._outcome = PATH_TOLERANCE_VIOLATED
            elif not running and all_goal:
                self._outcome = SUCCEEDED
            elif not running and clock - end > config.goal_time_s:
                self._outcome = GOAL_TOLERANCE_VIOLATED
            if self._outcome != RUNNING:
                self.events.append({"t": t, "kind": "outcome", "joint": "", "code": self._outcome,
                                    "name": OUTCOME_NAMES[self._outcome]})

        flags = {"blocked": blocked, "contact": contact, "collision": collision, "servo_timeout": timeout, "servo_fault": fault}
        for name, values in flags.items():
            before = self._flag_state[name]
            now = [v > 0.5 for v in values]
            for index in range(count):
                if now[index] and not before[index]:
                    self.events.append({"t": t, "kind": name, "joint": self.joint_names[index]})
            self._flag_state[name] = now

        state_age = nan if tick.state_t is None else t - float(tick.state_t)
        block = np.array((sent, offset, cap, error, velocity_error, path_margin, settled, residual, at_cap, lead, blocked,
                          contact, collision, overspeed, drive_power, limit_margin, timeout, fault, filtered), dtype=float)
        row = dict(zip(_BLOCK, block))
        row.update({"tick_period_s": period, "missed_ticks": missed, "state_age_s": state_age, "progress": progress,
                    "late_s": late, "outcome": float(self._outcome)})
        return row


# the per-joint rows of ``step``'s one (19, J) block, in its order
_BLOCK = ("command_sent", "command_offset_rad", "effort_cap_nm", "position_error_rad", "velocity_error_rad_s",
          "path_margin_rad", "settled", "effort_residual_nm", "at_cap", "lead_rad", "blocked", "contact", "collision",
          "overspeed_rad_s", "drive_power_w", "limit_margin_rad", "servo_timeout", "servo_fault", "effort_residual_filtered_nm")


# ----- coded events: what a host hands the log stream (vault: "C - Logs, Events, Diagnostics, Procedures") ----------------
# WHY here: the monitor knows what each of its events means; the host only forwards them, e.g. in a like_keras component
#     self.seen = emit_new_events(self.monitor, self.seen, lambda code, level, text, args: self.log.event(code, text, level=level, **args))
# and data_recorder.triggers' default rules dump the flight recorder on `jtc.collision` and on any ERROR event.
ERROR, WARNING, INFO = 40, 30, 20  # the stdlib logging numbers (robot_msgs LogRecord.level)
EVENT_LEVELS = {"collision": ERROR, "servo_fault": ERROR, "servo_timeout": ERROR, "blocked": WARNING, "contact": WARNING}


def coded_event(event: Mapping[str, Any]) -> tuple[str, int, str, dict[str, Any]]:
    """One ``JtcMonitor.events`` entry as (code, level, text, args): ``jtc.<flag>`` for a flag's rise on a joint,
    ``jtc.outcome`` for the verdict (ERROR when it is a failure, INFO when the goal was met)."""
    kind, t = event["kind"], float(event["t"])
    if kind == "outcome":
        code = int(event["code"])
        return ("jtc.outcome", ERROR if code < 0 else INFO, f"JTC {event['name']}",
                {"result": str(event["name"]), "result_code": code, **_when(t)})
    joint = str(event.get("joint", ""))
    return f"jtc.{kind}", EVENT_LEVELS.get(kind, WARNING), f"{kind.replace('_', ' ')} on {joint}", {"joint": joint, **_when(t)}


def _when(t: float) -> dict[str, float]:
    """``t_s`` for an event arg, or nothing when the tick time is NaN/inf: a host's `log.event` refuses a non-finite
    arg, and that must not raise out of the control loop's emit."""
    return {"t_s": t} if math.isfinite(t) else {}


def emit_new_events(monitor: JtcMonitor, seen: int, emit) -> int:
    """`emit(code, level, text, args)` for each monitor event after the first `seen`; returns the new count to keep.

    WHY the outcome goes after the flags of its own tick: the monitor appends the verdict first, but a trigger names
    its dump after the first event it sees, and "collision" says more than the verdict "any coded error: jtc.outcome"."""
    pending = sorted(monitor.events[seen:], key=lambda event: (float(event["t"]) if math.isfinite(float(event["t"])) else math.inf,
                                                              event["kind"] == "outcome"))
    for event in pending:
        emit(*coded_event(event))
    return len(monitor.events)


@dataclass(frozen=True)
class JtcSeries:
    """``scan``'s answer: every channel as an array over the run's ticks ((K,) scalar, (K, J) per joint) + the events."""

    t: Any
    joint_names: tuple[str, ...]
    channels: Mapping[str, Any]
    events: tuple[Mapping[str, Any], ...] = ()
    outcome: int = RUNNING


def scan(config: JtcConfig, run: JtcRun) -> JtcSeries:
    """The same ``step`` over a recorded run, tick by tick (so it is causal by construction)."""

    monitor = JtcMonitor(config, run.joint_names)
    rows = [monitor.step(tick) for tick in run.ticks]
    t = np.asarray([tick.t for tick in run.ticks], dtype=float)
    channels = {}
    for name in CHANNELS:
        values = [row[name] for row in rows]
        channels[name] = np.asarray(values, dtype=float) if values else np.zeros((0, len(run.joint_names)) if name in PER_JOINT else 0)
    return JtcSeries(t=t, joint_names=run.joint_names, channels=channels, events=tuple(monitor.events),
                     outcome=monitor.outcome)


def first_event(series: JtcSeries, kinds: Iterable[str]) -> Mapping[str, Any] | None:
    kinds = set(kinds)
    return next((event for event in series.events if event["kind"] in kinds), None)


# ----- the registry entries: each picks one question out of the same scan ---------------------------------------
@dataclass(frozen=True)
class JtcCheckConfig:
    """A ``jtc.*`` check: the monitor's thresholds plus the limits its headline number is judged against."""

    monitor: JtcConfig = field(default_factory=JtcConfig)
    limits: Limits = field(default_factory=Limits)


def _series_result(config: JtcCheckConfig, run: JtcRun, *, channel: str, value_of, unit: str, metric: str, title: str,
                   message, reduce_joints=None):
    series = scan(config.monitor, run)
    values = np.asarray(series.channels[channel], dtype=float)
    y = values if values.ndim == 1 else (reduce_joints(values) if reduce_joints else np.nanmax(values, axis=1))
    value = value_of(series, values) if len(series.t) else None
    worst = int(np.nanargmax(np.abs(np.nan_to_num(y, nan=0.0)))) if len(series.t) else 0
    return result(config, value=value, unit=unit, metric=metric, limits=config.limits, title=title,
                  message=message(series, value), payload={"x": series.t.tolist(), "y": np.where(np.isfinite(y), y, None).tolist(),
                                                           "channel": channel},
                  measurements=(Measure("ticks", len(series.t)), Measure("outcome", series.outcome)),
                  evidence=(Evidence(run.run, channel),) if run.run else (), run=run.run,
                  t0=float(series.t[worst]) if len(series.t) else None, t1=float(series.t[worst]) if len(series.t) else None)


def collision(config: JtcCheckConfig, run: JtcRun):
    """Seconds from the run's start to the first collision; NaN-free: no collision = the run's length, judged pass."""

    def value_of(series, values):
        event = first_event(series, ("collision",))
        return 0.0 if event is None else 1.0

    def message(series, value):
        event = first_event(series, ("collision",))
        return "no collision" if event is None else f"collision on {event['joint']} at {event['t']:.3f} s"

    return _series_result(config, run, channel="collision", value_of=value_of, unit="1", metric="collided",
                          title="JTC collision", message=message)


def path_margin(config: JtcCheckConfig, run: JtcRun):
    """The smallest path margin over the run (rad): below 0 = the path tolerance was violated."""

    def value_of(series, values):
        finite = values[np.isfinite(values)]
        return float(finite.min()) if finite.size else None

    return _series_result(config, run, channel="path_margin_rad", value_of=value_of, unit="rad", metric="min",
                          title="JTC path margin", reduce_joints=lambda v: np.nanmin(np.where(np.isfinite(v), v, np.inf), axis=1),
                          message=lambda s, v: "no path tolerance checked" if v is None else f"smallest path margin {math.degrees(v):.2f}°")


def tick_period(config: JtcCheckConfig, run: JtcRun):
    """The longest gap between ticks (s)."""

    def value_of(series, values):
        finite = values[np.isfinite(values)]
        return float(finite.max()) if finite.size else None

    return _series_result(config, run, channel="tick_period_s", value_of=value_of, unit="s", metric="max",
                          title="JTC tick period", message=lambda s, v: "one tick" if v is None else f"longest gap {v * 1e3:.1f} ms")


def command_sent(config: JtcCheckConfig, run: JtcRun):
    """Share of (tick, joint) cells that carried a command: 1 = every joint got something every tick."""

    return _series_result(config, run, channel="command_sent", value_of=lambda s, v: float(np.mean(v)), unit="1",
                          metric="share", title="JTC command sent", reduce_joints=lambda v: np.nanmin(v, axis=1),
                          message=lambda s, v: f"{v * 100:.1f} % of joint-ticks carried a command")


def servo_mode(config: JtcCheckConfig, run: JtcRun):
    """1 when any board timed out or faulted during the run."""

    def value_of(series, values):
        bad = np.nan_to_num(series.channels["servo_timeout"]) + np.nan_to_num(series.channels["servo_fault"])
        return float(bad.max() > 0) if bad.size else None

    return _series_result(config, run, channel="servo_timeout", value_of=value_of, unit="1", metric="any",
                          title="JTC servo mode", message=lambda s, v: "boards stayed in control" if not v else "a board timed out or faulted")


def _specs():
    from ..registry import Spec

    return [
        Spec("jtc.collision", collision, JtcCheckConfig, "JTC collision", "health", "health", "level_history", "series", "1",
             summary="blocked (lagging and slow), a torque residual over the collision level, or at the cap while lagging; latched"),
        Spec("jtc.path_margin", path_margin, JtcCheckConfig, "JTC path margin", "real_vs_target", "driver", "threshold_band", "series", "rad",
             summary="path tolerance - abs(target - measured) while the target runs (ros2 JTC constraints.<joint>.trajectory)"),
        Spec("jtc.tick_period", tick_period, JtcCheckConfig, "JTC tick period", "health", "health", "threshold_band", "series", "s",
             summary="time between controller ticks; skipped periods counted (ros2_control periodicity)"),
        Spec("jtc.command_sent", command_sent, JtcCheckConfig, "JTC command sent", "health", "health", "level_history", "series", "1",
             summary="share of joint-ticks that carried a position, velocity or torque command"),
        Spec("jtc.servo_mode", servo_mode, JtcCheckConfig, "JTC servo mode", "health", "health", "level_history", "series", "1",
             summary="any board in watchdog timeout (mode 11) or fault (mode 1) during the run"),
    ]


JTC = _specs()
