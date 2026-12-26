"""What must hold so that the project works on Windows too, checked on any computer."""

from __future__ import annotations

import ast
import re
import shutil
import subprocess
from collections.abc import Iterator
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).parents[1]


def _without_encoding(tree: ast.AST) -> Iterator[int]:
    """Lines that open a text file and leave its encoding to the computer. Windows would take cp1252."""
    for call in ast.walk(tree):
        if not isinstance(call, ast.Call) or any(k.arg == "encoding" for k in call.keywords):
            continue
        name = getattr(call.func, "attr", getattr(call.func, "id", ""))
        words = [a.value for a in call.args if isinstance(a, ast.Constant) and isinstance(a.value, str)]
        modes = [w for w in words if re.fullmatch(r"[rwax][bt+]*", w)]
        plain = isinstance(call.func, ast.Name) or not call.args or bool(modes)  # not webbrowser.open(url)
        if (
            (name == "read_text" and not call.args)
            or (name == "write_text" and len(call.args) < 2)
            or (name == "open" and plain and not any("b" in m for m in modes))
        ):
            yield call.lineno


def test_text_files_are_read_and_written_as_utf_8() -> None:
    bad = "p.read_text()\np.write_text(t)\nopen(p)\nopen(p, 'w')\np.open()\np.open('a')\n"
    good = "p.read_text('utf-8')\np.write_text(t, 'utf-8')\np.open('rb')\nw.open(url)\nopen(p, 'wb')\n"
    assert list(_without_encoding(ast.parse(bad))) == [1, 2, 3, 4, 5, 6]
    assert list(_without_encoding(ast.parse(good))) == []
    found = [
        f"{file.relative_to(ROOT).as_posix()}:{line}"
        for folder in ("src", "designs", "seasons", "team")
        for file in sorted((ROOT / folder).rglob("*.py"))
        for line in _without_encoding(ast.parse(file.read_text("utf-8")))
    ]
    assert found == []


@pytest.mark.skipif(
    shutil.which("git") is None or not (ROOT / ".git").exists(), reason="this is not a checkout of Git"
)
def test_git_writes_the_same_bytes_on_every_computer(tmp_path: Path) -> None:
    """A copy made with the usual setting of Git for Windows, which writes CR LF where nothing forbids it."""

    def git(*words: str) -> str:
        return subprocess.run(["git", *words], cwd=ROOT, capture_output=True, check=True).stdout.decode()

    files = git("ls-files", "-z").split("\0")[:-1]
    into = f"--prefix={tmp_path.as_posix()}/"
    git("-c", "core.autocrlf=true", "-c", "core.eol=crlf", "checkout-index", "--all", into)
    assert len(files) > 300
    assert [f for f in files if b"\r\n" in (tmp_path / f).read_bytes()] == []


def test_the_workflow_ends_runs_once_and_runs_every_test_somewhere() -> None:
    text = (ROOT / ".github/workflows/ci.yml").read_text("utf-8")
    flow = yaml.safe_load(text)
    starts = flow[True]  # YAML reads the key "on" as true
    assert starts["push"] == {"branches": ["main"]}  # a branch with a pull request has a run already
    assert "pull_request" in starts
    assert flow["concurrency"]["cancel-in-progress"] is True
    assert all(0 < job["timeout-minutes"] <= 120 for job in flow["jobs"].values())
    runs = flow["jobs"]["test"]["strategy"]["matrix"]["include"]
    assert [r["os"] for r in runs if not r["tests"]] == ["ubuntu-latest"]  # an empty choice is every test
    assert all("not slow" in r["tests"] for r in runs if r["tests"])
    assert {r["os"].partition("-")[0] for r in runs} == {"ubuntu", "macos", "windows"}
    assert {r["python"] for r in runs} == {"3.12", "3.13", "3.14"}
