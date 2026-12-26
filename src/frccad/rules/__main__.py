"""Commands for keeping the season packages right.

    uv run python -m frccad.rules show 2026            # every limit, with its page
    uv run python -m frccad.rules show 2026 R104       # one rule in full
    uv run python -m frccad.rules diff 2025 2026
    uv run python -m frccad.rules diff 2026@main 2026  # what this branch changed
    uv run python -m frccad.rules manual 2026 build/2026GameManual.pdf
    uv run python -m frccad.rules compare build/old.pdf build/new.pdf
    uv run python -m frccad.rules reviews 2026         # exit code 1 while a person has rules to review

``docs/guides/season-updates.md`` says when to use which. To judge a robot, call ``frccad.rules.judge``.
"""

from __future__ import annotations

from collections.abc import Callable
from pathlib import Path
from typing import Annotated

import typer

from frccad.rules import evaluators as _registered  # noqa: F401  (importing it fills EVALUATORS)
from frccad.rules import updates
from frccad.rules.package import Season, load_season, seasons_dir
from frccad.rules.registry import EVALUATORS
from frccad.rules.schema import Parameter, RuleRecord

app = typer.Typer(
    help="Season rules: show, compare and review the packages in seasons/.", no_args_is_help=True
)

Year = Annotated[int, typer.Argument(help="the season, such as 2026")]
Pdf = Annotated[Path, typer.Argument(exists=True, dir_okay=False, help="a game manual PDF")]
Which = Annotated[str, typer.Argument(help="a season such as 2026, or 2026@main for a git revision")]


def _season(which: str | int) -> Season:
    year, at, revision = str(which).partition("@")
    try:
        if not year.isdigit():
            raise ValueError(f"{which!r} is not a season; write 2026, or 2026@main for a git revision")
        return updates.season_at(int(year), revision, seasons_dir().parent) if at else load_season(int(year))
    except (ValueError, FileNotFoundError) as problem:
        typer.echo(str(problem), err=True)
        raise typer.Exit(2) from None


def _reading[T](work: Callable[[], T]) -> T:
    """Read a manual, or say in words why it cannot be read."""
    try:
        return work()
    except (ValueError, RuntimeError) as problem:
        typer.echo(str(problem), err=True)
        raise typer.Exit(2) from None


def _number(p: Parameter) -> str:
    return ", ".join(p.items) if p.items is not None else updates.show_parameter(p)


@app.command()
def show(year: Year, rule: Annotated[str, typer.Argument(help="a rule such as R104")] = "") -> None:
    """The limits of a season, or everything about one rule."""
    season = _season(year)
    if rule:
        try:
            typer.echo(_in_full(season, season.rule(rule)))
        except KeyError as problem:
            typer.echo(str(problem.args[0]), err=True)
            raise typer.Exit(2) from None
        return
    typer.echo(season.label)
    if season.info.warning:
        typer.echo(season.info.warning.strip())
    for r in season.rules.values():
        page = f", page {r.page}" if r.page else ""
        mark = "" if r.standing == "official" else f" [{r.standing}]"
        typer.echo(f"\n{r.id} {r.title}{mark} ({r.how}{page})")
        for name, p in r.parameters.items():
            typer.echo(f"  {name}: {updates.show_parameter(p)}")


def _in_full(season: Season, r: RuleRecord) -> str:
    lines = [f"{r.id} {r.title} [{r.standing}]", f"source: {season.cite(r)}"]
    lines += [f'quote: "{r.quote}"'] if r.quote else []
    lines += [f"stands in for: {r.stands_in_for}"] if r.stands_in_for else []
    lines += [f"meaning: {r.interpretation}"] if r.interpretation else []
    lines += [f"{name}: {_number(p)}{f'  ({p.note})' if p.note else ''}" for name, p in r.parameters.items()]
    lines.append(f"checked: {r.how}")
    lines += [f"  by {b.evaluator.name}: {b.evaluator.summary}" for b in season.checks(r.id)]
    lines += [f"  a person must: {r.person}"] if r.person else []
    limits = dict.fromkeys(
        [*r.limitations, *(t for b in season.checks(r.id) for t in b.evaluator.limitations)]
    )
    lines += [f"  not seen: {text}" for text in limits]
    changed = [f"{u.id} ({u.date})" for u in season.updates_for(r.id)]
    lines.append(f"changed by: {', '.join(changed) or 'no update'}")
    return "\n".join(lines)


@app.command()
def diff(old: Which, new: Which) -> None:
    """What changed between two seasons, or two revisions of one. Exits with 1 if it finds a PROBLEM."""
    a, b = _season(old), _season(new)
    typer.echo(updates.diff_text(a, b), nl=False)
    problems = updates.package_problems(a, b) if a.year == b.year else []
    for problem in problems:
        typer.echo(f"PROBLEM: {problem}")
    raise typer.Exit(1 if problems else 0)


@app.command()
def manual(year: Year, pdf: Pdf) -> None:
    """Check that a manual is the one the package was written from, and that every quote is on its page."""
    season = _season(year)
    found = _reading(lambda: updates.check_manual(season, pdf))
    typer.echo(found.text(), nl=False)
    raise typer.Exit(0 if found.ok else 1)


@app.command()
def compare(old: Pdf, new: Pdf) -> None:
    """Every rule whose text differs between two manual files, with the changed words."""
    changes = _reading(lambda: updates.compare_manuals(old, new))
    for id, text in changes.items():
        typer.echo(f"{id}: {text}\n")
    typer.echo(f"{len(changes)} rule{'' if len(changes) == 1 else 's'} changed")


@app.command()
def reviews(year: Year) -> None:
    """What a person still has to compare with the manual or a Team Update."""
    season = _season(year)
    waiting = updates.review_problems(season)
    typer.echo("\n".join([season.label, *waiting]) if waiting else f"{season.label}: everything is reviewed")
    raise typer.Exit(1 if waiting else 0)


@app.command()
def evaluators() -> None:
    """The checks that a rule in rules.yaml can name, with their arguments."""
    import inspect

    for name, e in sorted(EVALUATORS.items()):
        arguments = list(inspect.signature(e.run).parameters.values())[1:]
        given = ", ".join(a.name + ("" if a.default is a.empty else " (optional)") for a in arguments)
        typer.echo(f"{name}({given})\n    {e.summary}")


if __name__ == "__main__":
    app()
