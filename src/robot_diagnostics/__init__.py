"""robot_diagnostics (RobotDx): diagnostics as pure functions, live and offline.

Live, inside a part's component (``robot_diagnostics.live``, PEP 0002): a spec per robot_msgs reading type, ``observe`` on every
read into a plain-data ``dx_state``, ``diagnose`` when publishing:

    from robot_diagnostics import ServoDiagnostics, initial_state, observe, diagnose
    spec = ServoDiagnostics()
    dx_state = observe(spec, initial_state(spec), servo_state, now)
    records = diagnose(spec, dx_state, now, path="cell.j1")       # robot_msgs DiagnosticRecords, rollup first

Offline, stock diagnostics, KPIs and gates ``diagnose(config, data) -> Result`` (the ``analysis`` extra). One library, two consumers:
- RobotDx (one robot, its whole history, a system monitor): slice a window of the live stream, evaluate, emit the
  Result as a ``diagnostics-record/0`` status with ``expected_period_s`` (``record.to_record``).
- sim2real (datasets of runs, model vs model vs real): evaluate over runs, keep the Results, draw them with data-ui.

    from robot_diagnostics import evaluate, Limits
    from robot_diagnostics.stock import StopErrorConfig
    r = evaluate("stock.stop_error", StopErrorConfig(limits=Limits.at_most(3.6)), runs, subject="rack/can12")
"""

from __future__ import annotations

from .core import FAIL, NOT_RUN, PASS, WARN, Evidence, Limits, Measure, Result, judge, worst
from .data import Trajectory
from .registry import REGISTRY, Spec, config_from_dict, evaluate, get, load_entry_points, load_toml, names, register
from . import stock  # noqa: F401  (registers the stock diagnostics)
from .live import (CameraDiagnostics, CanBusDiagnostics, ComputerDiagnostics, Diagnostics, ImuDiagnostics, RgbdCameraDiagnostics,
                   ServoDiagnostics, diagnose, initial_state, observe, replay)

__all__ = ["PASS", "WARN", "FAIL", "NOT_RUN", "Evidence", "Limits", "Measure", "Result", "judge", "worst", "Trajectory",
           "REGISTRY", "Spec", "config_from_dict", "evaluate", "get", "load_entry_points", "load_toml", "names", "register",
           "Diagnostics", "ServoDiagnostics", "CameraDiagnostics", "RgbdCameraDiagnostics", "ImuDiagnostics", "CanBusDiagnostics",
           "ComputerDiagnostics", "initial_state", "observe", "diagnose", "replay"]
