"""The documents tell the truth: their examples run, their links lead somewhere, and their commands exist."""

import ast
import builtins
import re
from pathlib import Path

import pytest
import typer.main

from frccad.checks import suite
from frccad.core.assembly import Assembly
from frccad.reference import documents
from frccad.viewer import BrowserNotFoundError

ROOT = Path(__file__).parents[1]
PAGES = sorted([*ROOT.glob("*.md"), *(ROOT / "docs/guides").glob("*.md")])
GENERATED = set(documents())


def _blocks(language: str) -> list[tuple[str, str]]:
    found = []
    for page in PAGES:
        blocks = re.findall(rf"^```{language}\n(.*?)^```", page.read_text("utf-8"), re.S | re.M)
        found += [(f"{page.name}-{i}", block) for i, block in enumerate(blocks)]
    return found


def _needs(code: str) -> set[str]:
    """Names that the example uses and does not make itself."""
    nodes = list(ast.walk(ast.parse(code)))
    made = {n.id for n in nodes if isinstance(n, ast.Name) and isinstance(n.ctx, ast.Store)}
    made |= {a.asname or a.name for n in nodes if isinstance(n, ast.Import | ast.ImportFrom) for a in n.names}
    made |= {n.name for n in nodes if isinstance(n, ast.FunctionDef | ast.ClassDef)}
    made |= {n.arg for n in nodes if isinstance(n, ast.arg)}
    used = {n.id for n in nodes if isinstance(n, ast.Name) and isinstance(n.ctx, ast.Load)}
    return used - made - set(dir(builtins))


@pytest.mark.parametrize(("where", "code"), _blocks("python"), ids=lambda v: v if len(v) < 60 else "")
def test_python_examples_run(where, code, monkeypatch):
    monkeypatch.chdir(ROOT)
    names: dict = {}
    if _needs(code):  # a fragment that uses a robot made elsewhere: at least its imports must work
        code = "\n".join(
            ast.unparse(n) for n in ast.parse(code).body if isinstance(n, ast.Import | ast.ImportFrom)
        )
    try:
        exec(compile(code, where, "exec"), names)
    except BrowserNotFoundError as missing:
        pytest.skip(str(missing))
    built = names["design"]() if callable(names.get("design")) else None
    if isinstance(built, Assembly):
        assert suite.validate(built).counts()["error"] == 0


@pytest.mark.parametrize("page", PAGES, ids=lambda p: p.name)
def test_files_named_in_the_documents_exist(page):
    text = re.sub(r"^```.*?^```", "", page.read_text("utf-8"), flags=re.S | re.M)
    named = re.findall(r"`((?:docs|src|designs|team|seasons|tests)/[\w./-]+|[A-Z_]+\.md)`", text)
    named += [link for link in re.findall(r"\]\(([^)#]+)[^)]*\)", text) if "://" not in link]
    missing = [n for n in named if not ((ROOT / n).exists() or (page.parent / n).exists())]
    assert not missing


def test_every_command_in_the_documents_exists():
    from frccad.cli.main import app
    from frccad.rules.__main__ import app as rules

    top = typer.main.get_command(app)
    top.commands["rules"] = typer.main.get_command(rules)  # type: ignore[attr-defined]  # main() adds it late
    wrong = []
    for page in PAGES:
        text = page.read_text("utf-8")
        lines = re.findall(r"frc-cad ([^`\n#|]+)", text)
        if page.name == "command-line.md":
            lines += re.findall(r"^\| `([a-z]+(?: [^`]+)?)` \|", text.partition("## For programs")[0], re.M)
        for line in lines:
            command, words = top, [w for w in line.replace("<", "").replace(">", "").split() if w]
            while words and hasattr(command, "commands"):
                inner = command.commands.get(words[0].strip(".,:;)"))  # type: ignore[attr-defined]
                if inner is None:
                    wrong.append(f"{page.name}: frc-cad {line}")
                    break
                command, words = inner, words[1:]
            else:
                options = {o for p in command.params for o in (*p.opts, *p.secondary_opts)}
                passes_on = command.context_settings.get("ignore_unknown_options")
                used = [w.partition("=")[0].strip(".,:;)") for w in words if w.startswith("--")]
                if not passes_on:
                    wrong += [f"{page.name}: {o} in frc-cad {line}" for o in used if o not in options]
    assert not wrong


@pytest.mark.parametrize("name", sorted(GENERATED))
def test_generated_documents_are_current(name):
    assert (ROOT / name).read_text("utf-8") == documents()[name](), "run: uv run frc-cad docs"
