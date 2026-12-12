"""MkDocs hook: the reference of every standard live spec, read from the code at build time.

`<!-- spec-tables -->` in a page becomes, for each spec in `robot_diagnostics.live.STANDARD_SPECS`, its reading type, its docstring
and one row per metric: the kind, the source it reads, its window, and its gates (the spec's gates block merged with any inline
threshold, as the engine judges them) with who set each (PEP 0004).
WHY generated (Zach, 2026-12-10, the package standard: "reference (generated from docstrings — write docstrings, not pages)"): a
default threshold changed in specs.py shows here on the next build, so the page cannot drift from the numbers that run.
"""

from __future__ import annotations

import dataclasses
import inspect

MARKER = "<!-- spec-tables -->"


def _bounds(limits) -> str:
    low = [f"{name.split('_')[0]} < {value:g}" for name, value in (("warn_low", limits.warn_low), ("error_low", limits.error_low))
           if value is not None]
    high = [f"{name.split('_')[0]} > {value:g}" for name, value in (("warn_high", limits.warn_high), ("error_high", limits.error_high))
            if value is not None]
    return ", ".join(low + high)


def _judge(reading, gate, metric) -> str:
    from robot_diagnostics.core import Thresholds
    from robot_diagnostics.live import Levels

    key = reading or metric.reading
    judge = gate.judge
    if isinstance(judge, Levels):
        ok = list(metric.ok if judge.ok is None else judge.ok)
        parts = [f"ok {ok}"] + ([f"warn {list(judge.warn)}"] if judge.warn else []) + ([f"error {list(judge.error)}"] if judge.error else [])
        parts.append(f"other: {judge.unlisted}")
        return f"`{key}`: " + "; ".join(parts) + "; a cleared code warns for the window"
    if isinstance(judge, Thresholds):
        unit = "s" if key in ("max_gap", "age") else metric.unit
        return f"`{key}`: {_bounds(judge)}" + ("" if unit in ("1", "") else f" {unit}")
    return f"`{key}`: {getattr(judge, '__qualname__', judge)}()"


def _table(spec_class) -> str:
    from robot_diagnostics.live import source_name
    from robot_diagnostics.live.engine import _entry

    spec = spec_class()
    gates = _entry(spec).gates
    rows = ["| Metric | Reads | Window | Gates | Set by |", "|---|---|---|---|---|"]
    for name, metric in spec.metrics():
        window = "latest" if type(metric).__name__ in ("Value", "Staleness", "Heartbeat") else (
            "whole run" if metric.window_s is None else f"{metric.window_s:g} s / {metric.buckets}")
        hits = []
        for field in ("above", "below"):
            value = getattr(metric, field, None)
            if value is not None:
                hits.append(f"hit when {'|x|' if getattr(metric, 'absolute', False) else 'x'} {'>' if field == 'above' else '<'} {value:g}")
        judged = [_judge(reading, gate, metric) for reading, gate in gates.get(name) or []]
        owners = sorted({gate.owner for _, gate in gates.get(name) or []})
        rows.append(f"| `{name}`<br/>{type(metric).__name__} | `{source_name(metric.source)}` | {window} | "
                    f"{'; '.join(hits + judged) or 'none (tracked, not rolled up)'} | {', '.join(owners) or '-'} |")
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
