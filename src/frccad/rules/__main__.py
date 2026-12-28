"""Commands for keeping the season packages right.

    uv run python -m frccad.rules show 2026            # every limit, with its page
    uv run python -m frccad.rules show 2026 R104       # one rule in full
    uv run python -m frccad.rules show 2026 FUEL       # a game piece: its sizes, and what nobody knows
    uv run python -m frccad.rules diff 2025 2026
    uv run python -m frccad.rules diff 2026@main 2026  # what this branch changed
    uv run python -m frccad.rules manual 2026 build/2026GameManual.pdf
    uv run python -m frccad.rules compare build/old.pdf build/new.pdf
    uv run python -m frccad.rules reviews 2026         # exit code 1 while a person has rules to review

Each is also a command of ``frc-cad rules``, and takes ``--json``.
``docs/guides/season-updates.md`` says when to use which. To judge a robot, call ``frccad.rules.judge``.
"""

from __future__ import annotations

from dataclasses import asdict
from pathlib import Path
from typing import Annotated, Any

import typer

from frccad.cli.output import Answer, Commands, Json, respond
from frccad.rules import evaluators as _registered  # noqa: F401  (importing it fills EVALUATORS)
from frccad.rules import updates
from frccad.rules.package import Season, SeasonDataError, load_season, seasons_dir
from frccad.rules.registry import EVALUATORS
from frccad.rules.schema import DrawnRecord, ElementRecord, Parameter, RuleRecord
from frccad.values import Status

app = typer.Typer(
    cls=Commands,
    help="Season rules: show, compare and review the packages in seasons/.",
    no_args_is_help=True,
)

Year = Annotated[int, typer.Argument(help="the season, such as 2026")]
Manual = Annotated[
    Path, typer.Argument(exists=True, dir_okay=False, help="a game manual: a PDF, or a .txt or .md file")
]
GUESSED = {Status.CALCULATED, Status.ESTIMATED}
Which = Annotated[str, typer.Argument(help="a season such as 2026, or 2026@main for a git revision")]


def _season(which: str | int) -> Season:
    year, at, revision = str(which).partition("@")
    if not year.isdigit():
        raise ValueError(f"{which!r} is not a season; write 2026, or 2026@main for a git revision")
    return updates.season_at(int(year), revision, seasons_dir().parent) if at else load_season(int(year))


def _number(p: Parameter) -> str:
    return ", ".join(p.items) if p.items is not None else updates.show_parameter(p)


@app.command()
def show(
    year: Year,
    which: Annotated[
        str, typer.Argument(metavar="[RULE]", help="a rule such as R104, or a game piece such as FUEL")
    ] = "",
    as_json: Json = False,
) -> None:
    """The limits, game pieces and field of a season, or everything about one of them."""

    def work() -> Answer:
        season = _season(year)
        drawn = {d.id: d for d in (*season.field.game_pieces, *season.field.elements)}
        if which in drawn:
            return Answer(drawn[which].model_dump(mode="json", exclude_defaults=True), _drawn(drawn[which]))
        if which:
            if which not in season.rules and drawn:
                raise SeasonDataError(f"{year} has no {which}; it has: {', '.join([*season.rules, *drawn])}")
            r = season.rule(which)
            return Answer(_as_data(season, r), _in_full(season, r))
        lines = [season.label, *([season.info.warning.strip()] if season.info.warning else [])]
        for r in season.rules.values():
            page = f", page {r.page}" if r.page else ""
            mark = "" if r.standing == "official" else f" [{r.standing}]"
            lines.append(f"\n{r.id} {r.title}{mark} ({r.how}{page})")
            lines += [f"  {name}: {updates.show_parameter(p)}" for name, p in r.parameters.items()]
        lines += [f"\n{_drawn(d)}" for d in drawn.values()]
        rules = [_as_data(season, r) for r in season.rules.values()]
        field = season.field.model_dump(mode="json", exclude_defaults=True)
        data = {"season": season.label, "warning": season.info.warning, "rules": rules, "field": field}
        return Answer(data, "\n".join(lines))

    respond(as_json, work)


def _drawn(d: DrawnRecord) -> str:
    """Everything the season says about a game piece or a field element."""
    kind = f"field element: {d.title}" if isinstance(d, ElementRecord) else "game piece"
    lines = [f"{d.id} ({kind})"]
    for name, m in d.values.items():
        notes = ", ".join(t for t in (m.place, m.status if m.status in GUESSED else "", m.note) if t)
        lines.append(f"  {name}: {m.show()}{f'  ({notes})' if notes else ''}")
    lines += ["  not drawn: it has no solids"] if not d.solids else []
    lines += [f"  {d.note.strip()}"] if d.note else []
    return "\n".join(lines)


def _as_data(season: Season, r: RuleRecord) -> dict[str, Any]:
    return {
        **r.model_dump(mode="json", exclude_defaults=True),
        "standing": r.standing,
        "cite": season.cite(r),
    }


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
def diff(old: Which, new: Which, as_json: Json = False) -> None:
    """What changed between two seasons, or two revisions of one. Exits with 1 if it finds a PROBLEM."""

    def work() -> Answer:
        a, b = _season(old), _season(new)
        problems = updates.package_problems(a, b) if a.year == b.year else []
        changes = [asdict(c) for c in updates.diff_seasons(a, b)]
        text = updates.diff_text(a, b) + "\n".join(f"PROBLEM: {p}" for p in problems)
        data = {"old": a.label, "new": b.label, "changes": changes, "problems": problems}
        return Answer(data, text, 1 if problems else 0)

    respond(as_json, work)


@app.command()
def manual(year: Year, file: Manual, as_json: Json = False) -> None:
    """Check that a manual is the one the package was written from, and that every quote is in its place."""

    def work() -> Answer:
        found = updates.check_manual(_season(year), file)
        return Answer(asdict(found), found.text(), 0 if found.ok else 1)

    respond(as_json, work)


@app.command()
def compare(old: Manual, new: Manual, as_json: Json = False) -> None:
    """Every rule whose text differs between two manual files, with the changed words."""

    def work() -> Answer:
        changes = updates.compare_manuals(old, new)
        count = f"{len(changes)} rule{'' if len(changes) == 1 else 's'} changed"
        text = "\n".join([*(f"{id}: {text}\n" for id, text in changes.items()), count])
        return Answer({"changes": changes}, text)

    respond(as_json, work)


@app.command()
def reviews(year: Year, as_json: Json = False) -> None:
    """What a person still has to compare with the manual or a Team Update."""

    def work() -> Answer:
        season = _season(year)
        waiting = updates.review_problems(season)
        text = "\n".join([season.label, *waiting]) if waiting else f"{season.label}: everything is reviewed"
        return Answer({"season": season.label, "to_review": waiting}, text, 1 if waiting else 0)

    respond(as_json, work)


@app.command()
def evaluators(as_json: Json = False) -> None:
    """The checks that a rule in rules.yaml can name, with their arguments."""
    import inspect

    def work() -> Answer:
        lines, data = [], []
        for name, e in sorted(EVALUATORS.items()):
            arguments = list(inspect.signature(e.run).parameters.values())[1:]
            given = [a.name + ("" if a.default is a.empty else " (optional)") for a in arguments]
            lines.append(f"{name}({', '.join(given)})\n    {e.summary}")
            data.append({"name": name, "arguments": given, "summary": e.summary})
        return Answer({"evaluators": data}, "\n".join(lines))

    respond(as_json, work)


if __name__ == "__main__":
    app()
