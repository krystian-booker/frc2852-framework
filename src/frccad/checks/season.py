"""The season's rules as ordinary checks, so that one report covers engineering and rules.

    from frccad.checks import load_all
    from frccad.checks.context import Context
    from frccad.checks.findings import run_checks

    load_all()
    context = Context(robot, season=2026, options={"circuits": circuits, "confirmed": {"R202": "Ana, 2 Feb"}})
    report = run_checks(context, only=["rules"])

One check covers each topic of the season package: size, extension, weight, bumpers and so on. What only a
person can judge is listed by ``rules.person``. It is always unresolved until somebody confirms it, and never
counted as passed. ``frccad.rules.judge`` gives the same answers rule by rule.
"""

from __future__ import annotations

from collections.abc import Iterator
from dataclasses import replace
from weakref import WeakKeyDictionary

from frccad.checks.context import Context
from frccad.checks.findings import Finding, Method, check, info, unresolved
from frccad.rules import RuleResult, SeasonReport, judge
from frccad.rules.engine import PERSON, package_notices
from frccad.rules.package import Season, load_season
from frccad.rules.schema import How

TOPICS: dict[str, tuple[str, Method]] = {
    "size": ("The starting size and the robot perimeter", Method.MESH),
    "extension": ("Reach and height during a match", Method.MESH),
    "weight": ("The weight limits", Method.EXACT),
    "bumpers": ("Bumpers", Method.MESH),
    "motors": ("Allowed motors, and how many", Method.EXACT),
    "power": ("Battery, breakers and wires", Method.EXACT),
    "control": ("Robot controller, radio and signal light", Method.EXACT),
    "fabrication": ("Item cost and when parts were made", Method.EXACT),
    "safety": ("Sharp edges, traction and other hazards", Method.EXACT),
    "pneumatics": ("Compressed air", Method.EXACT),
    "play": ("Game rules that limit the design", Method.EXACT),
}

_reports: WeakKeyDictionary[Context, SeasonReport] = WeakKeyDictionary()


def _report(ctx: Context) -> SeasonReport | None:
    """The whole report, worked out once for all the checks below. None when no season was asked for."""
    if ctx.season is None:
        return None
    if ctx not in _reports:
        poses = {name: pose for name, pose in ctx.poses.items() if name != "home"}
        _reports[ctx] = judge(
            ctx.assembly,
            ctx.season,
            circuits=ctx.options.get("circuits"),
            confirmed=ctx.options.get("confirmed"),
            poses=poses,
        )
    return _reports[ctx]


def _register(topic: str, title: str, method: Method) -> None:
    @check(
        f"rules.{topic}",
        title,
        method,
        assumes=["the robot stands on z = 0, and its parts carry the tags in frccad.rules.TAGS"],
        limits=[
            "the season package is a summary; the game manual and its Team Updates decide",
            "rules.person lists what this check cannot judge",
        ],
    )
    def run(ctx: Context) -> Iterator[Finding]:
        report = _report(ctx)
        if report is None:
            return
        results = [r for r in report.results if r.rule.topic == topic and (r.rule.checks or r.findings)]
        for r in ctx.examine(results):
            for f in r.findings:
                yield replace(f, message=f"{r.id}: {f.message}", data={**f.data, "rule": r.id})


for _topic, (_title, _method) in TOPICS.items():
    _register(_topic, _title, _method)


@check(
    "rules.person",
    "Rules that a person must check",
    Method.EXACT,
    limits=["the program does not judge these at all; it only keeps the list"],
)
def person(ctx: Context) -> Iterator[Finding]:
    report = _report(ctx)
    if report is None:
        return
    waiting: dict[str, list[RuleResult]] = {}
    for r in ctx.examine([r for r in report.results if r.rule.how is not How.AUTOMATIC]):
        if r.person:
            waiting.setdefault(r.rule.topic, []).append(r)
    for topic, results in waiting.items():
        yield unresolved(
            f"{PERSON} ({topic}): " + ", ".join(f"{r.id} {r.rule.title}" for r in results),
            fix="do what frccad.rules.judge(robot, season).text() says for each rule, then record it: "
            'options={"confirmed": {"R202": "Ana, 2027-02-14: all edges filed"}}',
            data={r.id: r.rule.person for r in results},
        )
    for r in report.results:
        if r.rule.topic not in TOPICS:  # a new topic in the data must not disappear
            for f in r.findings:
                yield replace(f, message=f"{r.id}: {f.message}", data={**f.data, "rule": r.id})


@check(
    "rules.package",
    "The season package itself",
    Method.EXACT,
    limits=["it knows whether a person has reviewed the package, not whether the package is right"],
)
def package(ctx: Context) -> Iterator[Finding]:
    if ctx.season is None:
        return
    season = ctx.season if isinstance(ctx.season, Season) else load_season(ctx.season)
    list(ctx.examine([season]))
    yield info(f"judged by {season.label}")
    yield from package_notices(season)
