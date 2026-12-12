"""
04 · Metrics and gates as test assertions over a simulated run
==============================================================

The same metrics and gates that watch a live part make a test readable: fold a whole simulated run into the metrics
(``window_s=None`` = the whole run, so percentiles are exact), let the part's own gates judge it, and assert on the verdicts.
The test then fails with the gate's own message (``Temperature.MaxAboveWarnLimit: max 61.3 Cel out of warn ...``) rather than a
bare ``assert 61.3 < 60``.

Below, a pytest-style test of a simulated servo trace: a first-order thermal model of the board, and a read loop with jitter.
It runs here as a plain function (pytest would collect ``test_*`` the same way); the second, hotter run shows a failure.
"""

import dataclasses

import matplotlib.pyplot as plt
import numpy as np
from robot_msgs.control import ServoState
from robot_msgs.std import Header

from robot_diagnostics.live import ServoDiagnostics

# The stock servo spec, with every metric over the whole run instead of a 10 s live window
RUN_SPEC = dataclasses.replace(ServoDiagnostics(), **{name: dataclasses.replace(metric, window_s=None)
                                                     for name, metric in ServoDiagnostics().metrics()})


def simulate_servo(seconds: float = 120.0, ambient: float = 30.0, rise: float = 25.0, seed: int = 0) -> list[ServoState]:
    """A servo read at 50 Hz with 2 ms jitter; its board heats towards ambient + rise with a 40 s time constant."""
    rng = np.random.default_rng(seed)
    t = np.cumsum(np.full(int(seconds * 50), 0.02) + rng.normal(0.0, 0.002, int(seconds * 50)))
    board = ambient + rise * (1.0 - np.exp(-t / 40.0)) + rng.normal(0.0, 0.2, t.size)
    return [ServoState(name=("j1",), position=np.zeros(1), temperature=np.array([board_temperature]), voltage=np.array([24.0]),
                       fault=np.array([0]), header=Header(stamp=float(stamp))) for stamp, board_temperature in zip(t, board)]


def judged(readings: list[ServoState]) -> dict:
    numbers = RUN_SPEC(readings)               # offline, one call: every reading, then compute (RUN_SPEC keeps no state)
    dx = RUN_SPEC.fresh()
    for reading in readings:
        dx.update(reading)                     # the same, a reading at a time, to judge it
    return {record.subject.rsplit(".", 1)[-1]: record for record in dx.judge(path="sim.j1")}, numbers


def test_the_servo_stays_cool_and_reads_at_rate(readings: list[ServoState]) -> None:
    records, _ = judged(readings)
    failing = [f"{record.code}: {record.message}" for name, record in records.items() if name != "j1" and record.verdict not in ("pass",)
               and record.code.split(".")[-1] not in ("NotApplicable",)]
    assert records["j1"].verdict == "pass", "\n".join(failing)


cool, hot = simulate_servo(), simulate_servo(rise=35.0, seed=1)
test_the_servo_stays_cool_and_reads_at_rate(cool)
print("cool run: PASSED")
try:
    test_the_servo_stays_cool_and_reads_at_rate(hot)
    print("hot run: PASSED")
except AssertionError as failure:
    print(f"hot run: FAILED\n{failure}")

figure, axes = plt.subplots(figsize=(8, 4.5))
for label, readings, color in (("cool run (pass)", cool, "#2e7d32"), ("hot run (fail)", hot, "#c62828")):
    _, numbers = judged(readings)
    axes.plot([reading.header.stamp for reading in readings], [float(reading.temperature[0]) for reading in readings], color=color, lw=0.8,
              label=f"{label}: max {numbers['temperature']['max']:.1f}, p95 {numbers['temperature']['p95']:.1f} Cel")
axes.axhline(60.0, color="#f9a825", ls="--", label="gate temperature.max: warn above 60")
axes.axhline(70.0, color="#c62828", ls=":", label="gate temperature.max: error above 70")
axes.set(xlabel="simulated time (s)", ylabel="board temperature (Cel)", title="A test that asserts with the part's own gates")
axes.legend(fontsize=9, loc="lower right")
plt.show()
