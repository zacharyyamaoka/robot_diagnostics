"""Our own modules need only the standard library: core, registry and record import and work, every stock Spec still registers,
the live specs build and ``observe`` / ``results`` run, and running a stock diagnostic raises ModuleNotFoundError for numpy (which
the host turns into not_run). Proven in a fresh environment holding this package alone (``uv pip install --no-deps``), where numpy
and robot_msgs are genuinely absent. WHY --no-deps since 0.2.0: the package now declares robot-msgs (PEP 0002), which brings numpy;
this proves that only building a robot_msgs record needs it, not our code. Since 0.3.0 (PEP 0004) the live metrics are
robot_metrics' stats, so robot_metrics' own source is installed beside it (also ``--no-deps``): its ``stats`` module is standard
library only, and the live path must still run with numpy and robot_msgs absent."""

from __future__ import annotations

import json
import os
import shutil
import subprocess
from pathlib import Path

import importlib.util

import pytest

ROOT = Path(__file__).resolve().parents[1]
UV = shutil.which("uv")

PROBE = r"""
import importlib.util, json, sys
out = {"numpy": importlib.util.find_spec("numpy") is not None}
from robot_diagnostics import core, registry, record
from robot_diagnostics import REGISTRY, Limits, evaluate
from robot_diagnostics._numpy import available
from robot_diagnostics.stock import BoxConfig
out["available"] = available()
out["registered"] = sorted(REGISTRY)
from robot_diagnostics.catalog import PRIMITIVES
out["implemented"] = sorted(name for name, p in PRIMITIVES.items() if p.implemented)
out["judge"] = core.judge(61.0, Limits.at_most(70.0, warn=60.0))
line = record.to_record(core.result(BoxConfig(), value=None, unit="Cel", metric="max", limits=Limits(), title="t", message="m", code="NoChannel"))
out["level"] = line["level"]
out["config"] = registry.config_from_dict(BoxConfig, {"max": {"warn_high": 60.0, "error_high": 70.0}}).max.error_high
from robot_diagnostics.data import Trajectory
try:
    evaluate("stock.box", BoxConfig(), [Trajectory(t=[0.0, 1.0], q_rad=[0.0, 0.0], temp_c=[40.0, 41.0])], subject="x")
    out["raised"] = None
except ModuleNotFoundError as error:
    out["raised"] = error.name
from types import SimpleNamespace
from robot_diagnostics.live import ServoDiagnostics, initial_state, observe, results
spec = ServoDiagnostics()
state = initial_state(spec)
for i in range(30):
    reading = SimpleNamespace(header=SimpleNamespace(stamp=i * 0.02), temperature=[65.0], voltage=[24.0], fault=[0])
    state = observe(spec, state, reading, i * 0.02)
out["live"] = [(r.subject, r.verdict) for r in results(spec, state, 0.58, "j1")][:5]
out["robot_msgs"] = "robot_msgs" in sys.modules
print(json.dumps(out))
"""


@pytest.mark.skipif(UV is None, reason="needs uv on PATH (it builds an environment without numpy)")
def test_core_registry_and_record_need_no_numpy(tmp_path):
    env = {key: value for key, value in os.environ.items() if key != "VIRTUAL_ENV"}
    venv = tmp_path / "venv"
    subprocess.run([UV, "venv", "--quiet", str(venv)], check=True, env=env, cwd=tmp_path, timeout=300)
    python = venv / "bin" / "python"
    subprocess.run([UV, "pip", "install", "--quiet", "--no-deps", "--python", str(python), str(ROOT)], check=True, env=env,
                   cwd=tmp_path, timeout=300)
    # WHY copy the package folder, not install its project root (CI red 2026-12-11): robot_metrics is an editable checkout
    # here but a plain git install in CI, where no project root exists. Copying the imported package into the fresh venv's
    # site-packages works for both and still brings no numpy or robot_msgs along.
    package = Path(importlib.util.find_spec("robot_metrics").origin).resolve().parent
    site = subprocess.run([str(python), "-c", "import sysconfig; print(sysconfig.get_paths()['purelib'])"], capture_output=True,
                          text=True, check=True, timeout=60, env=env, cwd=tmp_path).stdout.strip()
    shutil.copytree(package, Path(site) / "robot_metrics", ignore=shutil.ignore_patterns("__pycache__"))
    done = subprocess.run([str(python), "-c", PROBE], capture_output=True, text=True, timeout=300, env=env, cwd=tmp_path)
    assert done.returncode == 0, done.stderr[-2000:]
    out = json.loads(done.stdout.strip().splitlines()[-1])
    assert out["numpy"] is False and out["available"] is False  # really no numpy in that environment
    # every primitive the catalog calls implemented registers without numpy (so a page can list and configure it)
    assert "stock.box" in out["registered"] and "stock.fault_codes" in out["registered"]
    assert out["implemented"] == [name for name in out["registered"] if name.startswith("stock.")] and len(out["implemented"]) >= 13
    assert out["judge"] == ["warn", "AboveWarnLimit"]
    assert out["level"] == "unknown"
    assert out["config"] == 70.0
    # a window with data: without numpy its arithmetic cannot start, and the error names numpy (the host's not_run reason)
    assert out["raised"] == "numpy"
    # the live path runs on plain Python: a heartbeat, a stamp that moves, a read rate, a hot servo, and no robot_msgs imported
    assert out["live"] == [["j1", "warn"], ["j1.heartbeat", "pass"], ["j1.stamp", "pass"], ["j1.rate", "pass"],
                           ["j1.temperature", "warn"]]
    assert out["robot_msgs"] is False
