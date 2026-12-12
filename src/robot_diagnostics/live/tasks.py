"""Deprecated (PEP 0004): the old home of the live "task kinds". A task is now a metric (``live.kinds``: a robot_metrics stat
bound to its source) judged by gates (``live.gates``). Every name that lived here still imports from here."""

from __future__ import annotations

from ..core import Thresholds as Limits  # noqa: F401  (the old module imported it from here too)
from .gates import LIVE_LIMIT_SOURCES, NON_GATING, Judged, bounds_text  # noqa: F401
from .kinds import (DEFAULT_TICK, DEGREES_PER_RADIAN, IDLE, BoxChart, Check, Counter, Flags, Heartbeat, Percent,  # noqa: F401
                    Rate, Source, Staleness, TaskKind, Trend, Value, Window, compile_source, display, is_task, recorded,
                    source_name, tick_of)
from .kinds import Bound as Task  # noqa: F401  (the old base of every stock kind)

__all__ = ["BoxChart", "Check", "DEFAULT_TICK", "Window", "recorded", "tick_of", "Counter", "DEGREES_PER_RADIAN", "Flags",
           "Heartbeat", "IDLE", "Judged", "LIVE_LIMIT_SOURCES", "NON_GATING", "Percent", "Rate", "Source", "Staleness", "Task",
           "TaskKind", "Trend", "Value", "compile_source", "display", "is_task", "source_name"]
