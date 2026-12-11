"""MkDocs hook: the reference of every standard live spec, read from the code at build time.

`<!-- spec-tables -->` in a page becomes, for each spec in `robot_diagnostics.live.STANDARD_SPECS`, its reading type, its docstring
and one row per task: the kind, the source it reads, its thresholds, its window and where the thresholds came from (`limits_from`).
WHY generated (Zach, 2026-12-10, the package standard: "reference (generated from docstrings — write docstrings, not pages)"): a
default threshold changed in specs.py shows here on the next build, so the page cannot drift from the numbers that run.
"""

from __future__ import annotations

import dataclasses
import inspect

MARKER = "<!-- spec-tables -->"
LIMIT_FIELDS = ("limits", "max_gap", "min", "max", "mean", "std")


def _bounds(limits) -> str:
    low = [f"{name.split('_')[0]} < {value:g}" for name, value in (("warn_low", limits.warn_low), ("error_low", limits.error_low))
           if value is not None]
    high = [f"{name.split('_')[0]} > {value:g}" for name, value in (("warn_high", limits.warn_high), ("error_high", limits.error_high))
            if value is not None]
    return ", ".join(low + high)


def _thresholds(task) -> str:
    from robot_diagnostics.core import Limits
    from robot_diagnostics.live import Flags

    if isinstance(task, Flags):
        parts = [f"ok {list(task.ok)}"] if task.ok else []
        parts += [f"warn {list(task.warn)}"] if task.warn else []
        parts += [f"error {list(task.error)}"] if task.error else []
        parts.append(f"other: {task.unlisted}")
        return "; ".join(parts) + ("; a cleared code warns for the window" if task.window_s else "")
    parts = []
    for name in LIMIT_FIELDS:
        value = getattr(task, name, None)
        if isinstance(value, Limits) and not value.empty:
            label = "" if name == "limits" else f"{name}: "
            unit = "s" if name == "max_gap" else task.unit
            parts.append(f"{label}{_bounds(value)}" + ("" if unit in ("1", "") else f" {unit}"))
    for name in ("above", "below"):
        value = getattr(task, name, None)
        if value is not None:
            parts.insert(0, f"hit when {'|x|' if getattr(task, 'absolute', False) else 'x'} {'>' if name == 'above' else '<'} {value:g}")
    return "; ".join(parts) or "none (a reading)"


def _table(spec_class) -> str:
    from robot_diagnostics.live import source_name

    spec = spec_class()
    rows = ["| Task | Reads | Thresholds | Window | Limits from |", "|---|---|---|---|---|"]
    for name, task in spec.tasks():
        window = f"{task.window_s:g} s / {task.buckets}" if hasattr(task, "buckets") and type(task).__name__ not in (
            "Value", "Staleness", "Heartbeat") else "latest"
        rows.append(f"| `{name}`<br/>{type(task).__name__} | `{source_name(task.source)}` | {_thresholds(task)} | {window} | "
                    f"{task.limits_from} |")
    off = [f.name for f in dataclasses.fields(spec) if getattr(spec, f.name) is None]
    if off:
        rows.append("")
        rows.append(f"Off by default (None): {', '.join(f'`{name}`' for name in off)}.")
    return "\n".join(rows)


def render() -> str:
    from robot_diagnostics.live import STANDARD_SPECS

    out = []
    for reading, spec_class in STANDARD_SPECS.items():
        doc = inspect.cleandoc(spec_class.__doc__ or "")
        out.append(f"## {spec_class.__name__}\n\nReads robot_msgs `{reading}`. {doc}\n\n{_table(spec_class)}\n")
    return "\n".join(out)


def on_page_markdown(markdown, page, config, files, **kwargs):
    if MARKER not in markdown:
        return markdown
    return markdown.replace(MARKER, render())
