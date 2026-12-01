"""Read the BAM FB arm's homed maps (``bam-homed/1``) as a homing history (``stock.homing`` HomingStamps).

The rack's homing writes every map it adopts as a dated copy (``bam_rack_twin.hardware.homed_history.write_latest``, the only
writer) under ``/archive/datasets/bam_rig/full_arm/homed/homed_<ISO>.json``. So the archive already IS the arm's homing
history; this reads it, read-only, and never writes there.

A dated copy is a snapshot of the whole map, not one homing: most joints in it were carried over from an earlier homing,
and a restore (``latest_before_*``) puts an older entry back. One homing of a joint is therefore one distinct
(evidence path, board reading) pair, stamped by the first snapshot it appears in.

The frame each reading is in (``zero_board_rad`` is "software zeros on the boards' power-up frame"): a 10:1 wrist with only
the moteus's rotor encoder knows its output modulo one rotor turn after a power cycle (36 deg), J1 modulo 72 deg (the
2026-11-28 map note: "alternatives -41.0 / +31.0"); J2 and C1 read the same across a power cycle (the 2026-11-28 J2 stall
"within 0.165 deg of 11-22's" after one). Readings are compared modulo those periods.
"""

from __future__ import annotations

import datetime as dt
import json
import math
import re
from collections.abc import Mapping
from pathlib import Path

from ..core import Limits
from ..stock.homing import HomingRepeatabilityConfig, HomingStamp, compare_homing

HOMED_DIR = Path("/archive/datasets/bam_rig/full_arm/homed")
ROBOT = "bam_fb_arm"

# CAN id -> the joint's name on the rig (the homed maps' sources: "the J2 stall", "the C1 stall"; wrists W1-W3 on 14-16)
LABEL = {11: "J1", 12: "J2", 13: "C1", 14: "W1", 15: "W2", 16: "W3", 17: "claw"}

# CAN id -> how far the board's power-up frame can jump, deg at the output. WHY each:
# 14-16: rotor_to_output_ratio 0.1 (bam_rack_twin records/bam-fb-arm/deployment.json), one rotor turn = 36 deg;
#        the archive agrees (W2 -145.0 / -73.1 / -108.9, W3 -59.1 / 12.9 / -23.1 / -95.1: whole multiples of 36).
# 11:    72 deg (homed map 2026-11-28 note on J1's whole-turn count: "alternatives -41.0 / +31.0").
# 12-13: absent = the frame persists (J2's 2026-11-28 stall after a power cycle "within 0.165 deg of 11-22's").
# 17:    absent: the claw's ratio is in no record yet (its readings jumped 38.1 deg on 2026-11-19; NOT a known period).
PERIOD_DEG = {11: 72.0, 14: 36.0, 15: 36.0, 16: 36.0}

# CAN id -> fail limit (deg): sim2real.cards.servo_gates.STOP_ALLOCATION_MRAD, the S4 gate ("sigma of 5 homes <= its
# stop allocation"): 3.6 mrad on 11-13, 10 mrad on 14-15; 16 and 17 have no allocation, so the stock 0.1 deg holds.
ALLOCATION_MRAD = {11: 3.6, 12: 3.6, 13: 3.6, 14: 10.0, 15: 10.0}

# Changes accepted as a joint's new baseline: (rig name, the snapshot's stamp_utc minute) -> why. WHY each:
# J2 / C1 2026-11-22 17:50: the first homing after the 2026-11-21 14:55Z power cut and the rebuild ("hubs unchanged since
#   11-22", the 11-28 J2 note); the hand-eye was refit after it (RUNBOOK step 13), so the arm's frame was re-measured.
# J1 2026-11-22 19:58: the overhead refine that replaced the provisional side-D435 zero (3 captures, sigma 0.009 deg); every
#   J1 change before it was a deliberate re-zeroing, not a homing that drifted.
# Accepted by the agent on Zach's standing rule (take the recommended default, 2026-11-04); undo: delete the entry.
ACCEPTED = {
    ("J2", "2026-11-22T17:50"): "first homing after the 11-21 power cut and rebuild; hand-eye refit after it",
    ("C1", "2026-11-22T17:50"): "first homing after the 11-21 power cut and rebuild; hand-eye refit after it",
    ("J1", "2026-11-22T19:58"): "overhead refine replaced the provisional zero (sigma 0.009 deg)",
}

# Joints that do not move the camera's frame: left out of the verdict that decides a hand-eye recalibration
NOT_IN_HAND_EYE = ("claw",)

_PATH = re.compile(r"(/(?:archive|home)/[^\s,;()]+)")


def joint_name(urdf_name: str, can_id: int | None) -> str:
    """"J1 (revolute_3)": the rig's name first, the URDF's beside it."""

    label = LABEL.get(can_id) if can_id is not None else None
    return f"{label} ({urdf_name})" if label else urdf_name


def config(joints: Mapping[str, int]) -> HomingRepeatabilityConfig:
    """The stock config with per-joint limits from the stop allocations (fail = allocation, warn = half of it)."""

    limits = {}
    for joint, can in joints.items():
        if can in ALLOCATION_MRAD:
            deg = math.degrees(ALLOCATION_MRAD[can] / 1000.0)
            limits[joint] = Limits.at_most(deg, warn=deg / 2)
    return HomingRepeatabilityConfig(joint_limits=limits)


def _stamp(document: Mapping, path: Path) -> float:
    text = document.get("stamp_utc") or ""
    for fmt in ("%Y-%m-%dT%H:%M:%SZ", "%Y%m%dT%H%M%SZ"):
        try:
            return dt.datetime.strptime(text, fmt).replace(tzinfo=dt.UTC).timestamp()
        except ValueError:
            pass
    return dt.datetime.strptime(path.stem.removeprefix("homed_"), "%Y-%m-%dT%H%M%SZ").replace(tzinfo=dt.UTC).timestamp()


def load(folder: str | Path = HOMED_DIR, *, robot: str = ROBOT) -> tuple[list[HomingStamp], dict[str, int]]:
    """(stamps, joint -> CAN id). One HomingStamp per snapshot that brought at least one new homing; it holds only the
    joints homed afresh there. Files with a suffix after .json (``.BAD-...``, ``.stalls-only``) are not adopted maps."""

    folder = Path(folder)
    seen: set[tuple[str, str, float]] = set()
    stamps, cans = [], {}
    for path in sorted(folder.glob("homed_*.json")):
        try:
            document = json.loads(path.read_text())
        except (OSError, ValueError):
            continue
        if document.get("schema") != "bam-homed/1":
            continue
        zero, stops, period, sources = {}, {}, {}, []
        for urdf, entry in (document.get("joints") or {}).items():
            if not entry.get("homed") or entry.get("zero_board_rad") is None:
                continue
            can = entry.get("can_id")
            name = joint_name(urdf, can)
            source = str(entry.get("source") or "")
            match = _PATH.search(source)
            evidence = match.group(1) if match else source[:80]
            reading = float(entry["zero_board_rad"])
            key = (name, evidence, round(reading, 6))
            if key in seen:
                continue  # carried over or restored: not a new homing
            seen.add(key)
            cans[name] = can
            zero[name] = reading
            board_stops = entry.get("stops_board_rad") or []
            if len(board_stops) == 2:
                stops[name] = (min(board_stops), max(board_stops))
            if can in PERIOD_DEG:
                period[name] = math.radians(PERIOD_DEG[can])
            sources.append(f"{name}: {evidence}")
        if zero:
            minute = str(document.get("stamp_utc") or "")[:16]
            reset = tuple(j for j in zero if (j.split()[0], minute) in ACCEPTED)
            stamps.append(HomingStamp(robot=robot, stamp_s=_stamp(document, path), zero_rad=zero, stops_rad=stops,
                                      period_rad=period, method="bam_rack_twin homed map", run=str(path),
                                      detail="; ".join(sources), reset=reset))
    return sorted(stamps, key=lambda s: s.stamp_s), cans


def verdict(folder: str | Path = HOMED_DIR, *, exclude: tuple[str, ...] = NOT_IN_HAND_EYE) -> dict:
    """The newest homing vs the ones before it: {"verdict", "message", "joints": {name: verdict}}; joints whose rig name
    is in ``exclude`` do not count toward the verdict (they are still reported)."""

    stamps, cans = load(folder)
    if not stamps:
        return {"verdict": "not_run", "message": f"no homed maps in {folder}", "joints": {}}
    drift = compare_homing(stamps[:-1], stamps[-1], config(cans))
    counted = [j for j in drift.joints if j.joint.split()[0] not in exclude]
    order = {"not_run": 0, "pass": 1, "warn": 2, "fail": 3}
    judged = [j.verdict for j in counted if j.verdict != "not_run"]
    overall = max(judged, key=order.__getitem__) if judged else "not_run"
    return {"verdict": overall, "message": drift.message, "stamp_s": stamps[-1].stamp_s,
            "joints": {j.joint: j.verdict for j in drift.joints}}


def main(argv: list[str] | None = None) -> None:
    """``python -m robot_diagnostics.adapters.bam_homed verdict [--dir D]``: one JSON line (what RealArm reads)."""

    import argparse

    parser = argparse.ArgumentParser(description="the FB arm's newest homing vs its history")
    parser.add_argument("command", choices=["verdict"])
    parser.add_argument("--dir", type=Path, default=HOMED_DIR)
    args = parser.parse_args(argv)
    print(json.dumps(verdict(args.dir)))


if __name__ == "__main__":
    main()


__all__ = ["ACCEPTED", "NOT_IN_HAND_EYE", "verdict", "main", "ALLOCATION_MRAD", "HOMED_DIR", "LABEL", "PERIOD_DEG", "ROBOT", "config", "joint_name", "load"]
