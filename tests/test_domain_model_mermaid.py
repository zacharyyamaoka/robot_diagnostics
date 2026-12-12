"""The docs' domain-model diagram must be Mermaid that parses (Zach, 2026-12-11: the "As blocks" diagram showed raw text).

Mermaid's class diagram takes one level of generic (``list~Result~``) and no comma inside ``~``; one bad member line fails the
whole diagram. These tests render every ``<!-- domain-model modules=... -->`` set the docs use and hold each line to the
grammar the hook is meant to emit.
"""

from __future__ import annotations

import importlib.util
import sys
import re
from pathlib import Path

import pytest

griffe = pytest.importorskip("griffe")

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("domain_model_hook", ROOT / "tools" / "mkdocs_hooks" / "domain_model.py")
hook = importlib.util.module_from_spec(spec)
spec.loader.exec_module(hook)
# the overrides file lays Zach's diagram fixes over the template's hook, as mkdocs loads them (by their mkdocs.yml path)
sys.modules["tools/mkdocs_hooks/domain_model.py"] = hook
overrides_spec = importlib.util.spec_from_file_location(
    "tools/mkdocs_hooks/domain_model_overrides.py", ROOT / "tools" / "mkdocs_hooks" / "domain_model_overrides.py")
overrides = importlib.util.module_from_spec(overrides_spec)
overrides_spec.loader.exec_module(overrides)

TYPE = r"[A-Za-z_]\w*(~[A-Za-z_]\w*~)?( or [A-Za-z_]\w*(~[A-Za-z_]\w*~)?)*"
LINE = [
    r"classDiagram",
    r"  direction LR",
    r"\s*namespace \w+ \{",
    r"\s*class \w+ \{",
    r"\s*<<\w+>>",
    rf"\s*\+({TYPE}|any) \w+",            # a field: +type name
    rf"\s*\+\w+\(\)( {TYPE})?",             # a method or function: +name() return
    r"\s*\}",
    r"  \w+ (<\|--|-->|\.\.>) \w+( : \w+(\(\))?)?",  # an edge
]


def marker_sets() -> list[list[str]]:
    found = []
    for page in (ROOT / "docs").rglob("*.md"):
        if "gallery" in page.parts:
            continue
        for match in hook.MARKER.finditer(page.read_text(encoding="utf-8")):
            modules = hook.MODULES.search(match.group(0))
            found.append(modules.group(1).split() if modules else [])
    return found


def mermaid_blocks(markdown: str) -> list[str]:
    return re.findall(r"```mermaid\n(.*?)\n```", markdown, flags=re.S)


@pytest.mark.parametrize("annotation, shown", [
    ("Iterator[tuple[str, Any]]", "Iterator~tuple~"),
    ("list[Result]", "list~Result~"),
    ("dict[str, Any]", "dict"),
    ("float | None", "float or None"),
    ("Heartbeat | None", "Heartbeat or None"),
    ("Callable[[Window], Any] | None", "Callable or None"),
    ("tuple[Measure, ...]", "tuple~Measure~"),
    ("list[tuple[float, list[Result]]]", "list~tuple~"),
    ("robot_msgs.std.Header", "Header"),
    ("str", "str"),
])
def test_an_annotation_becomes_one_level_of_generic_and_no_comma(annotation, shown):
    assert hook._mermaid_type(annotation) == shown


def test_the_docs_use_the_domain_model_marker():
    assert marker_sets(), "no domain-model marker found in docs/"


@pytest.mark.parametrize("modules", marker_sets(), ids=lambda m: " ".join(m) or "package")
def test_every_generated_diagram_line_is_mermaid_the_class_diagram_parses(modules):
    markdown = hook.render(ROOT, modules or None)
    blocks = mermaid_blocks(markdown)
    assert blocks, markdown[:500]
    for block in blocks:
        for line in block.splitlines():
            assert line.count("~") in (0, 2, 4), f"nested generic: {line!r}"
            assert not re.search(r"~[^~]*,[^~]*~", line), f"comma inside a generic: {line!r}"
            assert any(re.fullmatch(pattern, line) for pattern in LINE), f"not class-diagram grammar: {line!r}"
        assert block.count("{") == block.count("}")
        # a class named like a namespace parses but fails to render (mermaid 11: "reading 'attr'"): the page shows raw text
        namespaces = set(re.findall(r"^\s*namespace (\w+) \{", block, flags=re.M))
        classes = set(re.findall(r"^\s*class (\w+) \{", block, flags=re.M))
        assert not namespaces & classes, f"class and namespace share a name: {namespaces & classes}"


def test_the_live_domain_model_reads_calculators_first_specs_last():
    # PEP 0004: the calculators are now the metrics (live.kinds) and the gates (live.gates); live.tasks is a re-export shim and
    # observe an alias of update, so the order is pinned on the new modules: metrics, gates, engine, then specs last.
    markdown = hook.render(ROOT, ["robot_diagnostics.live.kinds", "robot_diagnostics.live.gates", "robot_diagnostics.live.engine",
                                  "robot_diagnostics.live.specs"])
    stubs = markdown.split("```python\n", 1)[1].split("\n```", 1)[0]
    order = [stubs.index(text) for text in ("# kinds", "class Value", "class Check", "# gates", "class Gate", "# engine",
                                             "def update", "def diagnose", "# specs", "class Diagnostics",
                                             "class ServoDiagnostics", "class ComputerDiagnostics")]
    assert order == sorted(order)
    diagram = mermaid_blocks(markdown)[0]
    assert diagram.index("namespace kinds") < diagram.index("namespace gates") < diagram.index("namespace specs")
