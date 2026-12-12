"""Live diagnostics: a spec per robot_msgs reading type (pure data), ``observe`` on every read (or ``record`` one value from
anywhere), ``diagnose`` when publishing (all tasks, or one ``tick`` group).

    from robot_diagnostics.live import ServoDiagnostics, initial_state, observe, diagnose

The design and why: docs/peps/0002-live-diagnostics-inside-the-component.md. Runtime needs: the standard library, plus robot_msgs
for the ``DiagnosticRecord`` that ``diagnose`` returns (imported on that call).
"""

from __future__ import annotations

# WHY ``record`` lives here and not on ``robot_diagnostics`` itself: the top-level name ``robot_diagnostics.record`` is the
# record module (``to_record`` for RobotDx); exporting the function there would shadow it. Import it from ``.live``.

from .engine import (HEALTH_OF, SCHEMA, diagnose, health_of, initial_state, metrics, observe, record, replay, results, ticks,
                     to_diagnostic_record)
from .specs import (STANDARD_SPECS, CameraDiagnostics, CanBusDiagnostics, ComputerDiagnostics, Diagnostics, ImuDiagnostics,
                    RgbdCameraDiagnostics, ServoDiagnostics, blank_color, blank_frame, valid_depth_percent)
from .tasks import (DEFAULT_TICK, BoxChart, Check, Counter, Flags, Heartbeat, Judged, Percent, Rate, Staleness, Task, TaskKind, Value, Window, compile_source,
                    is_task, recorded, source_name, tick_of)

__all__ = ["Check", "DEFAULT_TICK", "Window", "record", "recorded", "tick_of", "ticks", "BoxChart", "CameraDiagnostics", "CanBusDiagnostics", "ComputerDiagnostics", "Counter", "Diagnostics", "Flags",
           "HEALTH_OF", "Heartbeat", "ImuDiagnostics", "Judged", "Percent", "Rate", "RgbdCameraDiagnostics", "SCHEMA",
           "STANDARD_SPECS", "ServoDiagnostics", "Staleness", "Task", "TaskKind", "Value", "blank_color", "blank_frame",
           "compile_source", "diagnose", "health_of", "initial_state", "is_task", "metrics", "observe", "replay", "results",
           "source_name", "to_diagnostic_record", "valid_depth_percent"]
