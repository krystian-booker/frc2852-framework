"""How every command answers: plain text for people, or one JSON object for programs.

Exit codes are the same everywhere. 0: done, or nothing wrong found. 1: the design has problems. 2: the
request was wrong. 3: nothing wrong was found, but something could not be checked.
"""

from __future__ import annotations

import contextlib
import json
import os
import sys
import traceback
from collections.abc import Callable, Iterator, Mapping, Sequence
from dataclasses import dataclass, field
from pathlib import Path
from typing import Annotated, Any

import typer
from typer.core import TyperGroup

from frccad.core.assembly import Assembly

BAD_REQUEST = 2

Json = Annotated[bool, typer.Option("--json", help="print one JSON object")]


@dataclass(slots=True)
class Answer:
    data: Mapping[str, Any]
    text: str
    code: int = 0
    files: list[Path] = field(default_factory=list)
    warnings: list[str] = field(default_factory=list)  # why the answer may not mean what was asked


class Commands(TyperGroup):
    """The commands. A mistyped one is answered in JSON too, when ``--json`` is among its words."""

    def main(
        self, args: Sequence[str] | None = None, *more: Any, standalone_mode: bool = True, **options: Any
    ) -> Any:
        words = sys.argv[1:] if args is None else args
        if "--json" not in words or not standalone_mode:
            return super().main(args, *more, standalone_mode=standalone_mode, **options)
        try:
            code = super().main(args, *more, standalone_mode=False, **options)
        except typer.TyperException as problem:
            _write_error(type(problem).__name__, getattr(problem, "format_message", problem.__str__)())
            code = getattr(problem, "exit_code", BAD_REQUEST)
        sys.exit(code)


def respond(as_json: bool, work: Callable[[], Answer]) -> None:
    """Run ``work``, print its answer, and exit with its code.

    While it runs, anything printed goes to stderr: by the design, by a library or by the geometry kernel.
    So the output with ``--json`` is always one JSON object and nothing else.
    """
    try:
        with _only_the_answer_on_stdout():
            answer = work()
        said = _json(answer) if as_json else _text(answer)
    except typer.Exit:
        raise
    except Exception as problem:
        message, where = explain(problem)
        if as_json:
            _write_error(type(problem).__name__, message, where)
        else:
            sys.stderr.write(f"{message}\n" + (f"  at {where}\n" if where else ""))
        raise typer.Exit(BAD_REQUEST) from None
    sys.stdout.write(said + "\n")
    raise typer.Exit(answer.code)


def _json(answer: Answer) -> str:
    data = {**answer.data, "exit_code": answer.code}
    if answer.warnings:
        data["warnings"] = answer.warnings
    if answer.files:
        data["files"] = [str(f) for f in answer.files]
    return json.dumps(data, indent=2, default=plain, allow_nan=False)


def _text(answer: Answer) -> str:
    settings = ", ".join(f"{k}={v}" for k, v in answer.data.get("settings", {}).items())
    lines = [f"With {settings}"] if settings else []
    lines += [*(f"WARNING: {w}" for w in answer.warnings), answer.text.rstrip()]
    return "\n".join(line for line in [*lines, *(f"  {f}" for f in answer.files)] if line)


def _write_error(kind: str, message: str, where: str = "") -> None:
    error = {"type": kind, "message": message, "where": where}
    sys.stdout.write(json.dumps({"error": error}, indent=2) + "\n")


def explain(problem: Exception) -> tuple[str, str]:
    """(message, file and line in the user's own code). Set FRCCAD_TRACEBACK=1 for the whole story."""
    if os.environ.get("FRCCAD_TRACEBACK"):
        traceback.print_exception(problem, file=sys.stderr)
    text = str(problem.args[0]) if isinstance(problem, KeyError) and problem.args else str(problem)
    text = "\n  ".join([text, *getattr(problem, "__notes__", ())])
    if fix := getattr(problem, "fix", ""):
        text += f"\n  Fix: {fix}"
    framework = Path(__file__).resolve().parent.parent
    if isinstance(problem, SyntaxError) and problem.filename:  # the traceback ends in Python's importer
        return f"{type(problem).__name__}: {problem.msg}", f"{problem.filename}:{problem.lineno}"
    python = Path(os.__file__).resolve().parent
    frames = [
        f for f in traceback.extract_tb(problem.__traceback__)
        if "site-packages" not in f.filename and not f.filename.startswith("<")
        and not {framework, python} & set(Path(f.filename).resolve().parents)
    ]  # fmt: skip
    own = f"{frames[-1].filename}:{frames[-1].lineno}" if frames else ""
    last = traceback.extract_tb(problem.__traceback__)[-1:]
    # What this framework raises is a sentence that says what to change. Anything else keeps its type.
    ours = bool(last) and framework in Path(last[0].filename).resolve().parents
    known = ours or type(problem).__module__.startswith("frccad") or isinstance(problem, FileNotFoundError)
    return (text if known and text else f"{type(problem).__name__}: {text}"), own


@contextlib.contextmanager
def _only_the_answer_on_stdout() -> Iterator[None]:
    """Send stdout to stderr, including what C++ code prints without asking Python."""
    sys.stdout.flush()
    with contextlib.redirect_stdout(sys.stderr):
        try:
            kept = os.dup(1)
        except OSError:  # there is no real stdout, as in some test runners
            yield
            return
        try:
            os.dup2(2, 1)
            yield
        finally:
            os.dup2(kept, 1)
            os.close(kept)


def plain(value: Any) -> Any:
    """JSON for the values this framework uses."""
    if hasattr(value, "to_dict"):
        return value.to_dict()
    if hasattr(value, "item"):  # a NumPy number
        return value.item()
    if isinstance(value, (set, frozenset)):
        return sorted(value)
    return str(value)


def note_lines(assembly: Assembly) -> list[str]:
    """What a design and its sub-assemblies say to the person who builds it, one line for each note."""
    return [f"  note: {n}" for n in assembly.all_notes()]


def note_data(assembly: Assembly) -> list[dict[str, Any]]:
    """The same as plain data. ``said_by`` holds paths, and ``""`` is the design itself."""
    return [{"text": n.text, "said_by": list(n.said_by)} for n in assembly.all_notes()]


def table(rows: list[tuple[Any, ...]], heads: tuple[str, ...] = ()) -> str:
    """Columns wide enough for their content."""
    if not rows:
        return ""
    text = [tuple(str(c) for c in row) for row in ([heads] if heads else []) + rows]
    widths = [max(len(row[i]) for row in text) for i in range(len(text[0]))]
    return "\n".join("  ".join(c.ljust(w) for c, w in zip(row, widths, strict=True)).rstrip() for row in text)
