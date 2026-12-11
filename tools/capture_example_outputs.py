"""Run every gallery example and save what it printed to docs/outputs/<example>.txt, which the tutorial and how-to pages include
verbatim (pymdownx.snippets). WHY a file per example and not prose: the pages show the real output of the code they show, and a
rerun after a change refreshes every page at once (Zach: "Every example run verbatim, its real output pasted into the docs").

    uv run --project . --group dev --group docs python tools/capture_example_outputs.py
"""

from __future__ import annotations

import os
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def main() -> int:
    out_dir = ROOT / "docs" / "outputs"
    out_dir.mkdir(exist_ok=True)
    env = {**os.environ, "MPLBACKEND": "Agg", "BAM_LANE_NO_DEVICES": "1", "PYTHONWARNINGS": "ignore"}
    failed = 0
    for example in sorted((ROOT / "examples").glob("plot_*.py")):
        done = subprocess.run([sys.executable, str(example)], capture_output=True, text=True, env=env, cwd=ROOT, timeout=600)
        if done.returncode != 0:
            print(f"FAIL {example.name}\n{done.stderr[-2000:]}", file=sys.stderr)
            failed += 1
            continue
        (out_dir / f"{example.stem}.txt").write_text(done.stdout)
        print(f"ok   {example.name}: {len(done.stdout.splitlines())} lines")
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
