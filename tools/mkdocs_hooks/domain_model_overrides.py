"""MkDocs hook: draw the package's domain model from its code — the public types with their fields and methods, and
the public functions — as Python stubs and as a block diagram (Mermaid class diagram).

WHY generated (Zach, 2026-12-10: "a standard page for domain model … the types, their parameters and the functions …
and then also show it with like a block view"): read from the code with Griffe (the static analyser mkdocstrings
already uses; nothing is imported or run), so the picture can't drift from the code. The page around the marker is
hand-written: say what the types mean and how they flow.

`<!-- domain-model modules="pkg.a pkg.b" -->` draws those modules' own types and functions, in one diagram, instead of
the package's top-level exports. WHY (datasheet-extractor, 2026-12-10): a package whose `__init__` re-exports nothing
(its API is `fields.load`, `option1.judge`, `locate.where`) drew an empty model; naming the modules keeps the picture to
the domain (not the CLI or the HTTP server) and still reads every type from the code.
"""

from __future__ import annotations

import re
from pathlib import Path

MARKER = re.compile(r"<!-- domain-model[^>]*-->")
MODULES = re.compile(r'modules="([^"]+)"')


def _source_roots(root: Path) -> list[Path]:
    return [path for path in (root / "src", root / "python" / "src") if path.is_dir()]


def _packages(src: Path) -> list[str]:
    return sorted(path.parent.name for path in src.glob("*/__init__.py"))


def _public(module, own_only: bool = False) -> list:
    names = list(module.exports) if getattr(module, "exports", None) else [n for n in module.members if not n.startswith("_")]
    found = []
    for name in names:
        member = module.members.get(name)
        if member is None or (own_only and member.is_alias):   # own_only: defined here, not imported
            continue
        try:
            target = member.final_target if member.is_alias else member
        except Exception:  # an alias to something outside the package: not part of this domain model
            continue
        if target.kind.value in ("class", "function"):
            found.append(target)
    return found


def _annotation(value) -> str:
    return str(value) if value is not None else ""


def _signature(function) -> str:
    """`(a, /, b: int = 1, *args, c: str, **kwargs) -> R`, with Python's parameter kinds, so the stub is valid Python."""
    parts, slash_done, star_done = [], False, False
    parameters = [p for p in function.parameters if p.name not in ("self", "cls")]
    kinds = [str(getattr(p.kind, "value", p.kind)) for p in parameters]
    for parameter, kind in zip(parameters, kinds):
        if "positional-only" not in kind and not slash_done and "positional-only" in kinds:
            parts.append("/")
            slash_done = True
        if kind == "keyword-only" and not star_done and "variadic positional" not in kinds:
            parts.append("*")
            star_done = True
        prefix = "*" if kind == "variadic positional" else "**" if kind == "variadic keyword" else ""
        text = prefix + parameter.name
        if parameter.annotation is not None:
            text += f": {_annotation(parameter.annotation)}"
        if parameter.default is not None and not prefix:
            text += f" = {parameter.default}"
        parts.append(text)
    if "positional-only" in kinds and not slash_done:
        parts.append("/")
    returns = f" -> {_annotation(function.returns)}" if function.returns is not None else ""
    return f"({', '.join(parts)}){returns}"


def _fields(cls) -> list:
    return [m for n, m in cls.members.items() if not n.startswith("_") and not m.is_alias and m.kind.value == "attribute"]


def _methods(cls) -> list:
    return [m for n, m in cls.members.items() if not n.startswith("_") and not m.is_alias and m.kind.value == "function"]


def _decorators(obj) -> list[str]:
    return [f"@{decorator.value}" for decorator in getattr(obj, "decorators", [])]


def _def(function, indent: str = "", method: bool = False) -> list[str]:
    labels = set(getattr(function, "labels", set()))
    first = "cls, " if "classmethod" in labels else "" if "staticmethod" in labels or not method else "self, "
    signature = _signature(function)
    params, _, returns = signature.partition(")")
    params = params[1:]
    lines = [indent + decorator for decorator in _decorators(function)]
    lines.append(f"{indent}def {function.name}({(first + params).rstrip(', ')}){returns}: ...")
    return lines


def _field(field, indent: str = "    ", dataclass: bool = False) -> list[str]:
    labels = set(getattr(field, "labels", set()))
    annotation = _annotation(field.annotation) or "Any"
    if "property" in labels:  # Griffe reads a @property as an attribute; show it as the property it is
        return [f"{indent}@property", f"{indent}def {field.name}(self) -> {annotation}: ..."]
    # An attribute set in __init__ (`self.cache = cache`) has the parameter as its "value": not a default. A
    # dataclass field is also an "instance-attribute" to Griffe, but its value IS the default, so keep it there.
    instance = "instance-attribute" in labels and not dataclass
    default = f" = {field.value}" if getattr(field, "value", None) is not None and not instance else ""
    return [f"{indent}{field.name}: {annotation}{default}"]


def _pseudocode(objects: list) -> str:
    """Python stubs of the public API: what you'd type to use it, not how it works (bodies are `...`).

    WHY Python, not invented pseudocode (Zach, 2026-12-10: "update the domain model code to be written in python with
    syntax highlighting … like the type you can just do like @dataclass"): it reads as the code it came from.
    """
    lines = []
    for obj in objects:
        if obj.kind.value == "class":
            bases = ", ".join(str(base) for base in obj.bases)
            lines += _decorators(obj)
            lines.append(f"class {obj.name}{f'({bases})' if bases else ''}:")
            is_dataclass = any("dataclass" in str(d.value) for d in getattr(obj, "decorators", []))
            body = [line for field in _fields(obj) for line in _field(field, dataclass=is_dataclass)]
            for method in _methods(obj):
                body += _def(method, "    ", method=True)
            lines += body or ["    ..."]
            lines.append("")
            lines.append("")
    functions = [obj for obj in objects if obj.kind.value == "function"]
    for fn in functions:
        lines += _def(fn)
    return "\n".join(lines).rstrip()


def _split_top(text: str, separator: str) -> list[str]:
    """``text`` split at ``separator`` outside any brackets."""
    parts, depth, start = [], 0, 0
    for index, char in enumerate(text):
        if char == "[":
            depth += 1
        elif char == "]":
            depth -= 1
        elif char == separator and depth == 0:
            parts.append(text[start:index])
            start = index + 1
    parts.append(text[start:])
    return [part.strip() for part in parts if part.strip()]


def _outer(text: str) -> str:
    """The name before any brackets: ``tuple[str, Any]`` -> ``tuple``; ``robot_msgs.Header`` -> ``Header``."""
    return re.sub(r"[^\w]", "", text.split("[", 1)[0].split(".")[-1])


def _mermaid_type(text: str) -> str:
    """A Python annotation as a type Mermaid's class diagram can parse: one level of generic at most, no commas.

    ``Iterator[tuple[str, Any]]`` -> ``Iterator~tuple~``; ``list[Result]`` -> ``list~Result~``; ``dict[str, Any]`` ->
    ``dict``; ``X | None`` -> ``X or None``. WHY (Zach, 2026-12-11: the "As blocks" diagram showed raw text): Mermaid
    rejects nested generics (``Iterator~tuple~str, Any~~``) and commas inside ``~``, and one bad member fails the whole
    diagram. The stubs above it keep the full annotation; the blocks only need the shape.
    """
    shown = []
    for part in _split_top(text.replace(" | ", "|"), "|"):
        name = _outer(part)
        if "[" in part and part.rstrip().endswith("]"):
            args = [arg for arg in _split_top(part[part.index("[") + 1:part.rstrip().rindex("]")], ",") if arg != "..."]
            inner = _outer(args[0]) if len(args) == 1 else ""
            name = f"{name}~{inner}~" if inner else name
        shown.append(name)
    return " or ".join(item for item in shown if item)


def _diagram(objects: list, module_name: str) -> str:
    classes = [obj for obj in objects if obj.kind.value == "class"]
    names = {cls.name for cls in classes}
    lines = ["classDiagram", "  direction LR"]
    edges = set()
    # WHY group by module (2026-12-10: source_capture and dataclass_values drew their many unlinked types as one tall
    # column): Mermaid namespaces put each module's types in their own box, so the picture reads by area.
    modules = {getattr(cls.parent, "name", "") for cls in classes}
    grouped = len(modules) > 1
    blocks: dict[str, list[str]] = {}
    for cls in classes:
        lines_for_module = blocks.setdefault(getattr(cls.parent, "name", ""), [])
        # WHY inheritance edges (2026-12-10, dataclass_values: FloatValue is a Value but drew as an unlinked box).
        for base in cls.bases:
            base_name = str(base).split(".")[-1].split("[")[0]
            if base_name in names and base_name != cls.name:
                edges.add(f"  {base_name} <|-- {cls.name}")
        lines_for_module.append(f"  class {cls.name} {{")
        for field in _fields(cls):
            annotation = _annotation(field.annotation)
            lines_for_module.append(f"    +{_mermaid_type(annotation) or 'any'} {field.name}")
            for other in names - {cls.name}:
                if re.search(rf"\b{re.escape(other)}\b", annotation):
                    edges.add(f"  {cls.name} --> {other} : {field.name}")
        for method in _methods(cls):
            returns = _mermaid_type(_annotation(method.returns))
            lines_for_module.append(f"    +{method.name}() {returns}".rstrip())
            for other in names - {cls.name}:
                if re.search(rf"\b{re.escape(other)}\b", _annotation(method.returns)):
                    edges.add(f"  {cls.name} ..> {other} : {method.name}()")
        lines_for_module.append("  }")
    # WHY in the order the modules= list names them, not sorted (Zach, 2026-12-11: show "the things that calculate it"
    # before the per-type specs): the page author decides what a reader meets first.
    for module, block in blocks.items():
        if grouped:
            lines.append(f"  namespace {re.sub(r'\W', '_', module) or 'package'} {{")
            lines += ["  " + line for line in block]
            lines.append("  }")
        else:
            lines += block
    functions = [obj for obj in objects if obj.kind.value == "function"]
    if functions:
        box = re.sub(r"\W", "_", module_name) or "package"
        if box in names or box in {re.sub(r"\W", "_", module) for module in modules}:  # see render_modules: no name clash
            box += "_functions"
        lines.append(f"  class {box} {{")
        lines.append("    <<functions>>")
        lines += [f"    +{fn.name}() {_mermaid_type(_annotation(fn.returns))}".rstrip() for fn in functions]
        lines.append("  }")
        for fn in functions:
            for other in names:
                if re.search(rf"\b{re.escape(other)}\b", _annotation(fn.returns)):
                    edges.add(f"  {box} ..> {other} : {fn.name}()")
    return "\n".join(lines + sorted(edges))


def render_modules(root: Path, dotted: list[str]) -> str:
    import griffe

    search_paths = [str(src) for src in _source_roots(root)]
    classes, groups, seen = [], [], set()
    for name in dotted:
        package, _, rest = name.partition(".")
        try:
            module = griffe.load(package, search_paths=search_paths, resolve_aliases=True, resolve_external=False)
            for part in filter(None, rest.split(".")):
                module = module.members[part]
        except Exception as error:  # say so on the page rather than fail the build
            return f"_Could not read `{name}`: {error}_"
        # WHY source order, not __all__ order: a module is written to be read top down (Judged before the kinds that return it)
        own = sorted((obj for obj in _public(module, own_only=True) if obj.path not in seen),
                     key=lambda obj: getattr(obj, "lineno", 0) or 0)
        seen.update(obj.path for obj in own)
        classes += [obj for obj in own if obj.kind.value == "class"]
        groups.append((module.name, [obj for obj in own if obj.kind.value == "function"]))
    if not classes and not any(functions for _, functions in groups):
        return "_No public Python types or functions found in " + ", ".join(f"`{n}`" for n in dotted) + "._"
    # WHY one block per module, types then functions, in the modules= order (Zach, 2026-12-11: "I don't like how you
    # introduce kind of the computer diagnostics and all this stuff before you kind of show us first ... the things that
    # calculate it"): all types first put the last module's types (the specs) above the first module's functions.
    pseudocode = []
    for module_name, functions in groups:
        own = [cls for cls in classes if getattr(cls.parent, "name", "") == module_name]
        block = ([_pseudocode(own)] if own else []) + ["\n".join(line for fn in functions for line in _def(fn))] * bool(functions)
        if block:
            pseudocode.append(f"# {module_name}\n" + "\n\n".join(block))
    diagram = [_diagram(classes, "")]
    names = {cls.name for cls in classes}
    edges = set()
    for module_name, functions in groups:
        if not functions:
            continue
        # WHY a suffix (2026-12-11, verified with mermaid 11.17 in Chrome): a class named like a namespace (the module
        # `tasks` holds types, so it is a namespace, and its functions' box was also `tasks`) parses but fails to render
        # ("Cannot read properties of undefined (reading 'attr')"), and the page shows the diagram as raw text.
        box = re.sub(r"\W", "_", module_name) + "_functions"
        diagram.append(f"  class {box} {{\n    <<module>>")
        diagram += [f"    +{fn.name}() {_mermaid_type(_annotation(fn.returns))}".rstrip() for fn in functions]
        diagram.append("  }")
        for fn in functions:
            for other in names:
                if re.search(rf"\b{re.escape(other)}\b", _annotation(fn.returns)):
                    edges.add(f"  {box} ..> {other} : {fn.name}()")
    return (f"**As Python**\n\n```python\n" + "\n\n".join(pseudocode) + "\n```\n\n"
            f"**As blocks**\n\n```mermaid\n" + "\n".join(diagram + sorted(edges)) + "\n```")


def render(root: Path, modules: list[str] | None = None) -> str:
    try:
        import griffe
    except ImportError:
        return "_Griffe is not installed (it comes with mkdocstrings), so the domain model can't be drawn._"
    if modules:
        return render_modules(root, modules)
    blocks = []
    for src in _source_roots(root):
        for name in _packages(src):
            try:
                module = griffe.load(name, search_paths=[str(src)], resolve_aliases=True, resolve_external=False)
            except Exception as error:  # a package Griffe can't read: say so on the page rather than fail the build
                blocks.append(f"_Could not read `{name}`: {error}_")
                continue
            objects = _public(module)
            if not objects:
                continue
            blocks.append(f"### `{name}`\n\n**As Python**\n\n```python\n{_pseudocode(objects)}\n```\n\n"
                          f"**As blocks**\n\n```mermaid\n{_diagram(objects, name)}\n```")
    return "\n\n".join(blocks) or "_No public Python types or functions found under src/._"


def on_page_markdown(markdown, page, config, files, **kwargs):
    if not MARKER.search(markdown):
        return markdown
    root = Path(config["config_file_path"]).parent
    def draw(match):
        named = MODULES.search(match.group(0))
        return render(root, named.group(1).split() if named else None)

    return MARKER.sub(draw, markdown)


# WHY this file exists (2026-12-12): tools/mkdocs_hooks/domain_model.py is the template's, byte for byte (PS102). The
# fixes above are Zach's (2026-12-11) and the template does not have them yet, so they are applied over the template's
# module at load time: every function defined here replaces its namesake in domain_model, whose own on_page_markdown
# then calls these. Delete this file once the template adopts the fixes.
import sys as _sys

_base = _sys.modules.get("tools/mkdocs_hooks/domain_model.py")  # mkdocs registers a hook under its mkdocs.yml path
if _base is not None and _base is not _sys.modules.get(__name__):
    _base.__dict__.update({name: value for name, value in dict(globals()).items()
                           if callable(value) and getattr(value, "__module__", None) == __name__})
