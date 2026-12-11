"""The README's quick start is run, not trusted: it is the first thing anyone copies, and the output shown under it is what it
prints (line for line, trailing spaces aside)."""

import re
from pathlib import Path

README = Path(__file__).resolve().parents[1] / "README.md"


def test_quickstart_runs_and_prints_what_the_readme_shows(capsys):
    section = README.read_text(encoding="utf-8").split("[start:quickstart]")[1].split("[end:quickstart]")[0]
    code = re.search(r"```python\n(.*?)```", section, re.S).group(1)
    shown = re.search(r"```text\n(.*?)```", section, re.S).group(1)
    exec(compile(code, "README quick start", "exec"), {})
    printed = capsys.readouterr().out
    assert printed.strip(), "the quick start should print what it shows"
    assert [line.rstrip() for line in printed.strip().splitlines()] == [line.rstrip() for line in shown.strip().splitlines()]
