"""Live diagnostics: a spec per robot_msgs reading type (pure data), ``observe`` on every read, ``diagnose`` when publishing.

    from robot_diagnostics.live import ServoDiagnostics, initial_state, observe, diagnose

The design and why: docs/peps/0002-live-diagnostics-inside-the-component.md. Runtime needs: the standard library, plus robot_msgs
for the ``DiagnosticRecord`` that ``diagnose`` returns (imported on that call).
"""

from __future__ import annotations

from .engine import (HEALTH_OF, SCHEMA, diagnose, health_of, initial_state, metrics, observe, replay, results,
                     to_diagnostic_record)
from .specs import (STANDARD_SPECS, CameraDiagnostics, CanBusDiagnostics, ComputerDiagnostics, Diagnostics, ImuDiagnostics,
                    RgbdCameraDiagnostics, ServoDiagnostics, blank_color, blank_frame, valid_depth_percent)
from .tasks import (BoxChart, Counter, Flags, Heartbeat, Judged, Percent, Rate, Staleness, Task, TaskKind, Value, compile_source,
                    is_task, source_name)

__all__ = ["BoxChart", "CameraDiagnostics", "CanBusDiagnostics", "ComputerDiagnostics", "Counter", "Diagnostics", "Flags",
           "HEALTH_OF", "Heartbeat", "ImuDiagnostics", "Judged", "Percent", "Rate", "RgbdCameraDiagnostics", "SCHEMA",
           "STANDARD_SPECS", "ServoDiagnostics", "Staleness", "Task", "TaskKind", "Value", "blank_color", "blank_frame",
           "compile_source", "diagnose", "health_of", "initial_state", "is_task", "metrics", "observe", "replay", "results",
           "source_name", "to_diagnostic_record", "valid_depth_percent"]
