"""robot_diagnostics (RobotDx): diagnostics as pure functions, live and offline.

Live (``robot_diagnostics.live``, PEP 0004): metrics first, then gates. A spec per robot_msgs reading type whose fields are
metrics (robot_metrics stats bound to a source) and whose ``gates`` judge them; ``update`` on every read (or ``update_metric``
from anywhere) into a plain-data ``dx_state``, ``compute`` and ``diagnose`` when publishing:

    from robot_diagnostics import ServoDiagnostics, initial_state, update, diagnose
    spec = ServoDiagnostics()
    dx_state = update(spec, initial_state(spec), servo_state, now)
    records = diagnose(spec, dx_state, now, path="cell.j1")       # robot_msgs DiagnosticRecords, rollup first

Offline, stock diagnostics, KPIs and gates ``diagnose(config, data) -> Result`` (the ``analysis`` extra). One library, two consumers:
- RobotDx (one robot, its whole history, a system monitor): slice a window of the live stream, evaluate, emit the
  Result as a ``diagnostics-record/0`` status with ``expected_period_s`` (``record.to_record``).
- sim2real (datasets of runs, model vs model vs real): evaluate over runs, keep the Results, draw them with data-ui.

    from robot_diagnostics import evaluate, Thresholds
    from robot_diagnostics.stock import StopErrorConfig
    r = evaluate("stock.stop_error", StopErrorConfig(limits=Thresholds.at_most(3.6)), runs, subject="rack/can12")
"""

from __future__ import annotations

from .core import FAIL, NOT_RUN, PASS, WARN, Evidence, Limits, Measure, Result, Thresholds, judge, worst
from .data import Trajectory
from .registry import REGISTRY, Spec, config_from_dict, evaluate, get, load_entry_points, load_toml, names, register
from . import stock  # noqa: F401  (registers the stock diagnostics)

# WHY the live names load on first use (PEP 562, 0.3.0): live diagnostics stand on robot_metrics' stats, and the offline core
# (core, registry, record, catalog) must still list, configure and record where robot_metrics, numpy and robot_msgs are absent
# (tests/test_api.py::test_the_core_lists_configures_and_records_without_numpy). ``from robot_diagnostics import X`` works as before.
_LIVE = ("CameraDiagnostics", "CanBusDiagnostics", "ComputerDiagnostics", "Diagnostics", "Gate", "Gates", "ImuDiagnostics",
         "LiveDiagnostics", "RgbdCameraDiagnostics", "ServoDiagnostics", "at_least", "at_most", "band", "compute", "diagnose",
         "initial_state", "levels", "observe", "only", "replay", "update")


def __getattr__(name: str):
    if name in _LIVE:
        from . import live

        value = getattr(live, name)
        globals()[name] = value
        return value
    raise AttributeError(f"module 'robot_diagnostics' has no attribute {name!r}")


def __dir__():
    return sorted(set(globals()) | set(_LIVE))


__all__ = ["PASS", "WARN", "FAIL", "NOT_RUN", "Evidence", "Limits", "Thresholds", "Measure", "Result", "judge", "worst", "Trajectory",
           "REGISTRY", "Spec", "config_from_dict", "evaluate", "get", "load_entry_points", "load_toml", "names", "register",
           "Diagnostics", "ServoDiagnostics", "CameraDiagnostics", "RgbdCameraDiagnostics", "ImuDiagnostics", "CanBusDiagnostics",
           "ComputerDiagnostics", "initial_state", "observe", "update", "compute", "diagnose", "replay", "Gate", "Gates",
           "LiveDiagnostics", "at_least", "at_most", "band", "levels", "only"]
