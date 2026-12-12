"""Live diagnostics: metrics (robot_metrics stats bound to a source) updated from anywhere, computed when you publish, judged by
gates.

    from robot_diagnostics.live import ServoDiagnostics, initial_state, update, update_metric, compute, diagnose

The design and why: docs/peps/0004-metrics-then-gates.md (and 0002 / 0003 before it). Runtime needs: the standard library and
robot_metrics' ``stats`` (itself standard library only), plus robot_msgs for the ``DiagnosticRecord`` that ``diagnose`` returns
(imported on that call).
"""

from __future__ import annotations

# WHY ``record`` / ``update_metric`` live here and not on ``robot_diagnostics`` itself: the top-level name ``robot_diagnostics.record``
# is the record module (``to_record`` for RobotDx); exporting the function there would shadow it. Import them from ``.live``.

from .engine import (HEALTH_OF, SCHEMA, LiveDiagnostics, compute, diagnose, health_of, initial_state, judge, merge_states, metrics,
                     observe, record, replay, results, ticks, to_diagnostic_record, update, update_metric)
from .gates import (Gate, Gates, Judged, Levels, agent, at_least, at_most, band, contract, judge_gate, levels, only, proposed,
                    shown)
from .kinds import (DEFAULT_TICK, BoxChart, Bound, Check, Counter, Flags, Heartbeat, Percent, Rate, Staleness, TaskKind, Trend,
                    Value, Window, compile_source, is_metric, is_task, recorded, source_name, tick_of)
from .specs import (STANDARD_SPECS, CameraDiagnostics, CanBusDiagnostics, ComputerDiagnostics, Diagnostics, ImuDiagnostics,
                    RgbdCameraDiagnostics, ServoDiagnostics, blank_color, blank_frame, valid_depth_percent)
from .tasks import Task  # noqa: F401  (deprecated: the old base class)

__all__ = ["BoxChart", "Bound", "CameraDiagnostics", "CanBusDiagnostics", "Check", "ComputerDiagnostics", "Counter", "DEFAULT_TICK",
           "Diagnostics", "Flags", "Gate", "Gates", "HEALTH_OF", "Heartbeat", "ImuDiagnostics", "Judged", "Levels", "LiveDiagnostics",
           "Percent", "Rate", "RgbdCameraDiagnostics", "SCHEMA", "STANDARD_SPECS", "ServoDiagnostics", "Staleness", "Task",
           "TaskKind", "Trend", "Value", "Window", "agent", "at_least", "at_most", "band", "blank_color", "blank_frame",
           "compile_source", "compute", "contract", "diagnose", "health_of", "initial_state", "is_metric", "is_task", "judge",
           "judge_gate", "levels", "merge_states", "metrics", "observe", "only", "proposed", "record", "recorded", "replay",
           "results", "shown", "source_name", "tick_of", "ticks", "to_diagnostic_record", "update", "update_metric",
           "valid_depth_percent"]
