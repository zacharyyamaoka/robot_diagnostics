"""Build the dx-state report (reports/dx-state-2026-12-10.html): live diagnostics inside the component, PEP 0002.

    env -u VIRTUAL_ENV uv run --project . --group dev --group docs python docs/build_dx_state_report.py --shots <dir> --out <html>

Reads: the built site (site/, for the gallery figures), page screenshots taken headlessly (--shots), docs/outputs/*.txt (the
examples' real output). Runs: a per-read cost measurement, and robot_components' old per-step servo rule (main 35152e4,
`servo_finding`) beside ServoDiagnostics on the same readings. Writes one self-contained HTML page (images inlined as JPEG).
"""

from __future__ import annotations

import argparse
import base64
import dataclasses
import html
import io
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def jpeg(path: Path, width: int = 1100, quality: int = 72) -> str:
    from PIL import Image

    image = Image.open(path).convert("RGB")
    if image.width > width:
        image = image.resize((width, round(image.height * width / image.width)))
    buffer = io.BytesIO()
    image.save(buffer, "JPEG", quality=quality, optimize=True)
    return "data:image/jpeg;base64," + base64.b64encode(buffer.getvalue()).decode()


def cost() -> dict[str, float]:
    """Per-read observe cost (servo, camera 480x640) and one diagnose, median of 5 runs, on this machine."""
    import numpy as np
    from robot_msgs.control import ServoSettings, ServoState
    from robot_msgs.sensor import Image
    from robot_msgs.std import Header

    from robot_diagnostics import CameraDiagnostics, ServoDiagnostics, diagnose, initial_state, observe

    def per_call(spec, reading, count):
        runs = []
        state = initial_state(spec)
        for run in range(5):
            start = time.perf_counter()
            for i in range(count):
                state = observe(spec, state, reading, run * count + i * 0.001)
            runs.append((time.perf_counter() - start) / count)
        start = time.perf_counter()
        for _ in range(50):
            diagnose(spec, state, run * count + count * 0.001, path="x")
        return sorted(runs)[2], (time.perf_counter() - start) / 50

    servo = ServoState(name=("j1",), position=np.zeros(1), velocity=np.zeros(1), effort=np.zeros(1), temperature=np.array([40.0]),
                       voltage=np.array([24.0]), fault=np.array([0]), header=Header(stamp=1.0))
    frame = Image(data=np.random.default_rng(0).integers(0, 255, (480, 640, 3), dtype=np.uint8), encoding="rgb8",
                  header=Header(stamp=1.0))
    servo_read, servo_diag = per_call(ServoDiagnostics().with_settings(ServoSettings(max_effort=2.0, max_velocity=3.0)), servo, 5000)
    camera_read, camera_diag = per_call(CameraDiagnostics(), frame, 2000)
    return {"servo_observe_us": servo_read * 1e6, "servo_diagnose_ms": servo_diag * 1e3,
            "camera_observe_us": camera_read * 1e6, "camera_diagnose_ms": camera_diag * 1e3}


def before_after() -> list[tuple[str, str, str]]:
    """The scenario of robot_components' test_diagnostics_are_computed_in_the_component_from_the_drivers_state, one condition
    per row: the old per-step rule's finding (robot_components main 35152e4) and ServoDiagnostics' rollup on the same reads
    (100 reads of each condition at 100 Hz after 1 s of healthy reads, a fresh state per row, diagnosed after the last read)."""
    import numpy as np
    from robot_msgs.control import ServoSettings, ServoState
    from robot_msgs.std import Header

    from robot_diagnostics import ServoDiagnostics, diagnose, initial_state, observe

    source = subprocess.run(["git", "-C", "/home/bam/robot_components", "show", "35152e4:src/robot_components/servo.py"],
                            capture_output=True, text=True, check=True).stdout
    namespace: dict = {}
    body = source[source.index("def _first"):source.index("class ServoComponent")]
    exec(compile("from typing import Any\n" + body, "robot_components/servo.py@35152e4", "exec"), namespace)  # noqa: S102
    servo_finding = namespace["servo_finding"]

    @dataclasses.dataclass(frozen=True)
    class OldConfig:  # robot_components 35152e4 ServoComponent.Config defaults
        stale_steps: int = 3
        max_temperature_c: float = 80.0
        saturation_fraction: float = 0.98
        overspeed_fraction: float = 1.1

    settings = ServoSettings(max_effort=2.0, max_velocity=3.0, watchdog_timeout=0.1)
    spec = ServoDiagnostics().with_settings(settings)
    healthy = dict(position=0.0, velocity=0.0, effort=0.0, temperature=30.0, fault=0)
    rows = []
    for label, change in (("healthy", {}), ("fault 33", {"fault": 33}), ("temperature 95 Cel", {"temperature": 95.0}),
                          ("effort 1.99 of a 2.0 N.m cap", {"effort": 1.99}), ("velocity 4 of a 3 rad/s cap", {"velocity": 4.0}),
                          ("temperature 65 Cel", {"temperature": 65.0})):
        state, t, old = initial_state(spec), 0.0, None
        for i in range(200):
            values = {**healthy, **(change if i >= 100 else {})}
            t = i * 0.01
            reading = ServoState(name=("j1",), **{k: np.array([v]) for k, v in values.items()}, header=Header(stamp=t))
            state = observe(spec, state, reading, t)
            old = servo_finding(reading, settings, OldConfig(), unchanged_steps=0)
        rollup = diagnose(spec, state, t, path="j1")[0]
        rows.append((label, "ok" if old is None else f"{old[0]} {old[1]}", f"{rollup.level} {rollup.code}".strip()))
    return rows


FACTS = """
<h2>What is true now</h2>
<ul>
<li><b>Live diagnostics are pure functions inside the component.</b> <code>robot_diagnostics.live</code>: task kinds as frozen dataclasses
(Value, BoxChart, Counter, Percent, Rate, Staleness, Heartbeat, Flags, plus a <code>TaskKind</code> protocol for your own); one spec per
robot_msgs reading type (ServoDiagnostics, CameraDiagnostics, RgbdCameraDiagnostics, ImuDiagnostics, CanBusDiagnostics, ComputerDiagnostics);
<code>initial_state</code> / <code>observe</code> / <code>diagnose</code> / <code>replay</code>.</li>
<li><b>The rejected shape is gone:</b> <code>robot_diagnostics.component</code> (PartDiagnostics), <code>robot_diagnostics.part</code>, their 18 tests,
example and README section.</li>
<li><b>Runtime dependency: robot_msgs only</b> (0.2.0); numpy / Pillow / robot-metrics / sim2real are the <code>analysis</code> extra
(<code>stock</code> kept as an alias for io-diagnostics); like_keras only in the dev group.</li>
<li><b>Tests:</b> 543 passed, 3 skipped (510 of the old suite + 32 live + the README test, which now checks the printed output).
<b>Docs:</b> <code>mkdocs build --strict</code> clean; 8 gallery examples run on every build.</li>
<li><b>Package standard:</b> package_template 2ed931d rendered and brought in (mkdocs.yml, Diátaxis docs, PEP 0001, package.toml,
AGENTS.md, tools/), PEP 0002 records this design.</li>
</ul>
<h2>Decided for you (each undoable)</h2>
<ul>
<li>Windows are time buckets of running sums (bounded state at any rate), not his old sample deques. Undo: a task kind with a deque state.</li>
<li>Defaults come from the catalog (board temperature 60/70 Cel his code; loop rate 50 Hz his code; 30 fps, 200 Hz IMU proposed);
staleness warns at 3 periods, errors at 5 s (DiagnosticRecord's STALE_FLOOR_S). Agent / proposed limits warn and never fail, as in the catalog.</li>
<li>A task with no thresholds (a reading, e.g. servo voltage) stays out of the rollup, so a part that does not report the field is not held off ok.</li>
<li>Flags are sticky for the window: a fault now is its level; a cleared fault warns for 10 s.</li>
<li>The rollup's code is its worst task's (<code>ServoFault.33</code>), so health names the cause.</li>
<li>ComputerDiagnostics reads a robot_msgs <code>Metrics</code> (robot_msgs has no computer type); its 90 % / 5 % / 1 % come from ROS 2
diagnostic_common_diagnostics, read 2026-12-10. The catalog's rack.host credits ROS with 85/95 Cel CPU limits ROS does not have: kept as proposed, flagged.</li>
<li>Version 0.2.0; <code>tests/test_api.py</code>'s version and dependency promise updated with it.</li>
<li>CI installs robot-msgs from git (PyPI has 0.3.2); the template's docs workflow is manual-only.</li>
</ul>
<h2>Not done</h2>
<ul>
<li><b>Phase 2 (robot_components): stopped, not raced.</b> Three peer lanes were live in robot_components when I checked
(a75 committed 19:32, cell 19:24, docs-ci 19:26). The cell lane (PEP 0003, merged into lane/docs-ci, not on main) wrote its own stand-in
<code>robot_components/diagnostics.py</code> with ServoDiagnostics and a 1 Hz cadence, saying it becomes a re-export once robot_diagnostics
lands its specs: it now has (robot_diagnostics main). Swapping it also adds robot-diagnostics to robot_components' dependencies, against its PEP 0002
("robot_msgs + like_keras only").</li>
<li><b>Docs site not deployed.</b> The template deploys through a GitHub Actions + Pages workflow; the gallery needs this machine's checkouts
(driver_moteus twin, like_keras, robot_models by path), and Pages is off. Turning Pages on publishes a new public site: left for you.</li>
<li>The offline stock checks are not re-expressed as live tasks (tracking and stop error need the commanded target beside the reading).</li>
</ul>
"""


DIAGRAM = """<svg viewBox="0 0 980 300" xmlns="http://www.w3.org/2000/svg" role="img" aria-label="part to observe to dx_state to 1 Hz diagnose to diagnostics port">
<defs><marker id="a" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto"><path d="M0,0L10,5L0,10z" fill="var(--ink)"/></marker></defs>
<g font-family="system-ui,sans-serif" font-size="14" fill="var(--ink)">
<rect x="10" y="20" width="620" height="130" rx="10" fill="var(--band1)"/><text x="22" y="42" font-weight="600">every read (50 Hz to 1 kHz) · ~{servo_observe:.0f} µs a servo read</text>
<rect x="30" y="62" width="120" height="60" rx="8" fill="var(--box)" stroke="var(--line)"/><text x="90" y="88" text-anchor="middle">part's driver</text><text x="90" y="106" text-anchor="middle" font-size="12">read()</text>
<rect x="190" y="62" width="160" height="60" rx="8" fill="var(--box)" stroke="var(--line)"/><text x="270" y="88" text-anchor="middle">robot_msgs reading</text><text x="270" y="106" text-anchor="middle" font-size="12">ServoState · Image · …</text>
<rect x="390" y="62" width="220" height="60" rx="8" fill="var(--accent)" stroke="var(--line)"/><text x="500" y="88" text-anchor="middle" font-weight="600">observe(spec, dx_state, reading, now)</text><text x="500" y="106" text-anchor="middle" font-size="12">aggregate only: running sums</text>
<line x1="150" y1="92" x2="188" y2="92" stroke="var(--ink)" marker-end="url(#a)"/><line x1="350" y1="92" x2="388" y2="92" stroke="var(--ink)" marker-end="url(#a)"/>
<rect x="680" y="40" width="280" height="90" rx="12" fill="var(--state)" stroke="var(--line)"/><text x="820" y="70" text-anchor="middle" font-weight="600">dx_state</text><text x="820" y="90" text-anchor="middle" font-size="12">in the component's State</text><text x="820" y="108" text-anchor="middle" font-size="12">plain data · JSON · get/set state</text>
<line x1="610" y1="92" x2="678" y2="88" stroke="var(--ink)" marker-end="url(#a)"/>
<rect x="10" y="170" width="960" height="120" rx="10" fill="var(--band2)"/><text x="22" y="192" font-weight="600">every dx tick (dx_hz = 1 Hz) · ~{servo_diagnose:.1f} ms</text>
<rect x="390" y="208" width="220" height="60" rx="8" fill="var(--accent)" stroke="var(--line)"/><text x="500" y="234" text-anchor="middle" font-weight="600">diagnose(spec, dx_state, now)</text><text x="500" y="252" text-anchor="middle" font-size="12">statistics + thresholds</text>
<line x1="820" y1="130" x2="560" y2="206" stroke="var(--ink)" marker-end="url(#a)"/>
<rect x="650" y="208" width="150" height="60" rx="8" fill="var(--box)" stroke="var(--line)"/><text x="725" y="234" text-anchor="middle">diagnostics port</text><text x="725" y="252" text-anchor="middle" font-size="12">rollup record</text>
<rect x="820" y="208" width="140" height="60" rx="8" fill="var(--box)" stroke="var(--line)"/><text x="890" y="234" text-anchor="middle">health</text><text x="890" y="252" text-anchor="middle" font-size="12">from the rollup</text>
<line x1="610" y1="238" x2="648" y2="238" stroke="var(--ink)" marker-end="url(#a)"/><path d="M800,238 L818,238" stroke="var(--ink)" marker-end="url(#a)"/>
<rect x="40" y="208" width="300" height="60" rx="8" fill="none" stroke="var(--line)" stroke-dasharray="5 4"/><text x="190" y="234" text-anchor="middle">spec: ServoDiagnostics() …</text><text x="190" y="252" text-anchor="middle" font-size="12">pure data: named tasks + Limits</text>
<line x1="340" y1="238" x2="388" y2="238" stroke="var(--ink)" stroke-dasharray="4 3" marker-end="url(#a)"/><line x1="250" y1="208" x2="470" y2="124" stroke="var(--ink)" stroke-dasharray="4 3" marker-end="url(#a)"/>
</g></svg>"""


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--shots", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--facts", default="")
    args = parser.parse_args()
    numbers = cost()
    rows = before_after()
    outputs = {path.stem: path.read_text() for path in sorted((ROOT / "docs" / "outputs").glob("plot_*.txt"))}
    figures = {path.stem.removeprefix("mkd_glr_").removesuffix("_001"): jpeg(path, 900)
               for path in sorted((ROOT / "site" / "gallery" / "images").glob("mkd_glr_plot_*_001.png"))}
    shots = [(name, title, jpeg(args.shots / f"{name}.png", 1000, 65)) for name, title in (
        ("index", "Home: the system diagram as the hero, the README's map"),
        ("gallery_index", "Gallery: 8 examples, each run on every build and drawing its real result"),
        ("tutorial", "Tutorial: servo diagnostics in 5 minutes, with the example's real output"),
        ("reference_specs", "Reference: every standard spec's tasks, sources, thresholds and provenance, generated from the code"),
        ("explanation_system", "Explanation: the system"),
        ("how-to_like-keras-component", "How-to: wire it into a like_keras component")) if (args.shots / f"{name}.png").exists()]
    before_code = subprocess.run(["git", "-C", "/home/bam/robot_components", "show", "35152e4:src/robot_components/servo.py"],
                                 capture_output=True, text=True, check=True).stdout
    before_code = before_code[before_code.index("def servo_finding"):before_code.index("class ServoComponent")].rstrip()
    after_code = '''spec = ServoDiagnostics().with_settings(settings)   # pure data: heartbeat, stamp, rate, temperature, voltage,
                                                     # fault, saturation, overspeed (thresholds from the catalog)
dx_state = observe(spec, dx_state, reading, now)     # every read
records = diagnose(spec, dx_state, now, path="j1")   # on the 1 Hz dx tick: records[0] is the rollup'''
    examples = {
        "plot_01_servo_in_5_minutes": "01 · Servo diagnostics in 5 minutes",
        "plot_02_camera_frame_rate": "02 · A camera's frame rate and a frozen stream",
        "plot_03_change_thresholds": "03 · Change a threshold for your part",
        "plot_04_extend_for_moteus": "04 · Extend the servo spec for a moteus (driver_moteus twin)",
        "plot_05_like_keras_component": "05 · Inside a like_keras component, 1 Hz dx tick, get/set state round trip",
        "plot_06_offline_replay": "06 · Offline replay == live",
        "plot_07_custom_task_kind": "07 · A custom task kind (heating trend)",
        "plot_08_this_computer": "08 · This computer, as a part",
    }
    diagram = DIAGRAM.format(servo_observe=numbers["servo_observe_us"], servo_diagnose=numbers["servo_diagnose_ms"])
    example_html = "".join(
        f'<section class="ex"><h3>{html.escape(title)}</h3><div class="pair"><img src="{figures.get(stem, "")}" alt="{html.escape(title)}">'
        f'<pre>{html.escape(outputs.get(stem, ""))}</pre></div></section>' for stem, title in examples.items())
    shot_html = "".join(f'<figure><img src="{src}" alt="{html.escape(title)}"><figcaption>{html.escape(title)}</figcaption></figure>'
                        for _, title, src in shots)
    table = "".join(f"<tr><td>{html.escape(a)}</td><td><code>{html.escape(b)}</code></td><td><code>{html.escape(c)}</code></td></tr>"
                    for a, b, c in rows)
    facts = args.facts or FACTS
    sha = subprocess.run(["git", "-C", str(ROOT), "rev-parse", "--short", "HEAD"], capture_output=True, text=True).stdout.strip()
    page = f"""<!doctype html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>dx_state inside the component</title>
<style>
:root{{--bg:#fff;--ink:#1d2330;--muted:#5b6473;--line:#9aa4b2;--box:#f4f6fa;--accent:#dfe8ff;--state:#e7f5e9;--band1:#f7f9fc;--band2:#fbf7ef;--code:#f3f4f6;--ok:#2e7d32;--warn:#b7791f;--bad:#c62828}}
@media (prefers-color-scheme: dark){{:root:not([data-theme="light"]){{--bg:#12151b;--ink:#e6e9ef;--muted:#9aa3b2;--line:#4b5563;--box:#1d222b;--accent:#22305a;--state:#1d3524;--band1:#171b22;--band2:#1f1c16;--code:#1d222b}}}}
:root[data-theme="dark"]{{--bg:#12151b;--ink:#e6e9ef;--muted:#9aa3b2;--line:#4b5563;--box:#1d222b;--accent:#22305a;--state:#1d3524;--band1:#171b22;--band2:#1f1c16;--code:#1d222b}}
body{{background:var(--bg);color:var(--ink);font:16px/1.55 system-ui,sans-serif;margin:0;padding:24px 16px}}
main{{max-width:1100px;margin:0 auto}} h1{{font-size:26px;margin:0 0 6px}} h2{{margin-top:36px;border-bottom:1px solid var(--line);padding-bottom:4px}}
.verdict{{font-size:18px;font-weight:600;padding:12px 14px;border-left:5px solid var(--ok);background:var(--box)}}
.fail{{border-left-color:var(--warn)}} code,pre{{background:var(--code);font:13px/1.45 ui-monospace,monospace}} code{{padding:1px 4px;border-radius:3px}}
pre{{padding:10px;overflow-x:auto;border-radius:6px;white-space:pre}} img{{max-width:100%;border:1px solid var(--line);border-radius:6px}}
.pair{{display:grid;grid-template-columns:minmax(0,1fr) minmax(0,1fr);gap:12px;align-items:start}} @media(max-width:800px){{.pair{{grid-template-columns:1fr}}}}
table{{border-collapse:collapse;width:100%;font-size:14px}} td,th{{border:1px solid var(--line);padding:6px 8px;text-align:left;vertical-align:top}}
figure{{margin:18px 0}} figcaption{{color:var(--muted);font-size:14px}} .muted{{color:var(--muted)}} svg{{width:100%;height:auto}}
</style></head><body><main>
<h1>Live diagnostics inside the component (robot_diagnostics 0.2.0)</h1>
<p class="muted">2026-12-10 · PEP 0002 · built by docs/build_dx_state_report.py</p>
<p class="verdict">Phase 1 landed: robot_diagnostics main @ {sha} (pushed). Phase 2 (robot_components) stopped, not raced: peer lanes are editing the same files.</p>
{facts}
<h2>The shape: part → observe → dx_state → 1 Hz diagnose → diagnostics port</h2>
{diagram}
<p>Per-read cost, measured while building this page (median of 5 runs): ServoState with the full servo spec
<b>{numbers['servo_observe_us']:.1f} µs</b> per <code>observe</code>, <b>{numbers['servo_diagnose_ms']:.2f} ms</b> per <code>diagnose</code>;
a 480×640 RGB Image with CameraDiagnostics {numbers['camera_observe_us']:.1f} µs per read, {numbers['camera_diagnose_ms']:.2f} ms per diagnose.</p>
<h2>Before / after: robot_components' servo rule</h2>
<p>Before (robot_components main 35152e4, <code>servo_finding</code>): a hand-written rule run every step on the latest reading, thresholds in
the component's Config. After: the type's spec, folded every read and judged on the tick. <b>Not applied to robot_components</b> (phase 2 stopped);
the table runs both on the same reads.</p>
<div class="pair"><pre>{html.escape(before_code)}</pre><pre>{html.escape(after_code)}</pre></div>
<table><tr><th>last 1 s of reads (after 1 s healthy)</th><th>before: servo_finding on the last read</th><th>after: ServoDiagnostics rollup</th></tr>{table}</table>
<p class="muted">Behaviour changes, on purpose: thresholds come from the catalog (board temperature warns over 60 / fails over 70 Cel, his code,
was a warn over 80); a condition is judged over the 10 s window, so a fault that cleared still warns for the window; saturation is
"more than 2 % of reads on the cap" (catalog driver.saturation) instead of any one read; the record code names the task
(<code>Temperature.MaxAboveErrorLimit</code>) where the old rule said <code>OverTemperature</code>.</p>
<h2>The docs site, rendered</h2>{shot_html}
<h2>The gallery: every example's figure and real output</h2>{example_html}
</main></body></html>"""
    args.out.write_text(page)
    print(f"wrote {args.out} ({args.out.stat().st_size / 1e6:.2f} MB); cost {numbers}")
    for row in rows:
        print(row)


if __name__ == "__main__":
    sys.path.insert(0, str(ROOT / "src"))
    main()
