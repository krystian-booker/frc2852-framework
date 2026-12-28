"""Judging a robot by a season's rules.

    report = judge(robot, season=2026)
    report.outcome("R104")      # Outcome.FAIL
    print(report.text())

The engine contains no season's numbers and no season's name. Everything comes from the package.
"""

from __future__ import annotations

import datetime as dt
import re
import textwrap
from collections.abc import Iterable, Mapping
from dataclasses import dataclass, replace
from enum import StrEnum
from functools import cached_property

from frccad.checks.findings import Finding, Severity, info, unresolved
from frccad.core.assembly import Assembly
from frccad.rules.limits import Items, Limit
from frccad.rules.package import WRITE_IT, Season, load_season
from frccad.rules.robot import Circuit, RobotView
from frccad.rules.schema import How, RuleRecord, Standing
from frccad.values import MissingDataError

PERSON = "a person must check this"
CONFIRM = (
    "write down who checked it and when, and give that to Design(...), validate(...) or judge(...): "
    'confirmed={"R202": "Ana, 2027-02-14: all edges filed"}'
)


class Outcome(StrEnum):
    FAIL = "fail"
    UNRESOLVED = "unresolved"  # data is missing, so nobody knows
    PERSON = "person must check"  # the program does not judge this rule at all
    WARN = "warn"
    PARTLY = "passes in part"  # what the program checks is fine; a person must check the rest
    PLANNED = "fits our estimate"  # there is no rule yet; the design keeps to our own planning value
    CONFIRMED = "confirmed"  # a named person checked it
    PASS = "pass"

    @property
    def settled(self) -> bool:
        """True when nothing is left to do before inspection."""
        return self in {Outcome.PASS, Outcome.CONFIRMED, Outcome.WARN, Outcome.PLANNED}


@dataclass(frozen=True, slots=True)
class RuleResult:
    rule: RuleRecord
    outcome: Outcome
    findings: tuple[Finding, ...]
    person: Finding | None = None  # what is left for a person, when nobody has confirmed it
    methods: tuple[str, ...] = ()
    limitations: tuple[str, ...] = ()

    @property
    def id(self) -> str:
        return self.rule.id

    def first(self, severity: Severity) -> Finding | None:
        return next((f for f in self.findings if f.severity is severity), None)


_LABEL = {
    Standing.ANNOUNCED: "announced, not final",
    Standing.ESTIMATE: "PLANNING ESTIMATE, NOT A RULE",
    Standing.COPIED: "LAST YEAR'S RULE",
}
_OUTLINE_TOPICS = {"size", "extension", "bumpers"}  # these measure from the robot perimeter


@dataclass(frozen=True)
class SeasonReport:
    """What one season's package says about one robot."""

    robot: str
    season: Season
    results: tuple[RuleResult, ...]
    notices: tuple[Finding, ...]  # about the package itself: provisional, or not reviewed

    @cached_property
    def _by_id(self) -> dict[str, RuleResult]:
        return {r.id: r for r in self.results}

    def rule(self, id: str) -> RuleResult:
        self.season.rule(id)  # a clear error for a rule that this season does not have
        return self._by_id[id]

    def outcome(self, id: str) -> Outcome:
        return self.rule(id).outcome

    def with_outcome(self, *outcomes: Outcome) -> list[RuleResult]:
        return [r for r in self.results if r.outcome in outcomes]

    @property
    def ok(self) -> bool:
        """True only when every rule is settled and the package is final and reviewed."""
        return all(r.outcome.settled for r in self.results) and not any(
            n.severity is Severity.UNRESOLVED for n in self.notices
        )

    def text(self, *, details: bool = False) -> str:
        """The report as plain text. ``details`` adds what passed, and how each rule was checked."""
        lines = [f"{self.robot} judged by {self.season.label}"]
        lines += [_wrapped(f"{n.severity.upper()}: {n.message}", "  ") for n in self.notices]
        counts = {o: len(self.with_outcome(o)) for o in Outcome}
        lines.append("  " + ", ".join(f"{n} {o}" for o, n in counts.items() if n))
        for outcome in Outcome:
            group = self.with_outcome(outcome)
            if not group:
                continue
            lines += ["", outcome.upper()]
            for r in group:
                lines += self._lines(r, details)
        if any(r.person for r in self.results):
            lines += ["", _wrapped(f"When a person has checked a rule, {CONFIRM}", "")]
        return "\n".join(lines) + "\n"

    def _lines(self, r: RuleResult, details: bool) -> list[str]:
        label = f" [{_LABEL[r.rule.standing]}]" if r.rule.standing in _LABEL else ""
        page = f", {r.rule.place}" if r.rule.place else ""
        lines = [f"  {r.id} {r.rule.title}{label}{page}"]
        for f in r.findings:
            if f.severity is Severity.INFO and not details and r.outcome is not Outcome.CONFIRMED:
                continue
            lines.append(_wrapped(f"{f.severity}: {f.message}", "      "))
            if f.fix:
                lines.append(_wrapped(f"fix: {f.fix}", "        "))
        if r.person:
            lines.append(_wrapped(r.person.message, "      "))
        if details:
            lines.append(
                _wrapped(f'the rule: "{r.rule.quote}"' if r.rule.quote else r.rule.interpretation, "      ")
            )
            lines += [_wrapped(f"limit of this check: {text}", "      ") for text in r.limitations]
        return lines


def _wrapped(text: str, indent: str) -> str:
    return textwrap.fill(text, 108, initial_indent=indent, subsequent_indent=indent + "  ")


def judge(
    robot: Assembly | RobotView,
    season: int | Season | None = None,
    *,
    circuits: Iterable[Circuit] | None = None,
    confirmed: Mapping[str, str] | None = None,
    poses: Mapping[str, Mapping[str, float]] | None = None,
) -> SeasonReport:
    """Judge a robot by every rule of a season.

    ``circuits`` describes the wiring. ``confirmed`` records what a person checked and when, by rule:
    ``{"R202": "Ana, 2027-02-14: all edges filed"}``. It settles what the program could not decide about the
    robot. It never overrides a failure, and it ends when a later Team Update changes the rule. ``poses``
    adds named poses to the assembly's own configurations.
    """
    view = robot if isinstance(robot, RobotView) else view_of(robot, season, circuits=circuits, poses=poses)
    confirmed = dict(confirmed or {})
    for id in confirmed:
        view.season.rule(id)
    results = tuple(judge_rule(view, id, confirmed.get(id, "")) for id in view.season.rules)
    return SeasonReport(view.assembly.name, view.season, results, tuple(package_notices(view.season)))


def view_of(
    robot: Assembly,
    season: int | Season | None,
    *,
    circuits: Iterable[Circuit] | None = None,
    poses: Mapping[str, Mapping[str, float]] | None = None,
) -> RobotView:
    """A robot seen through one season's definitions, ready for ``judge`` and ``judge_rule``."""
    if season is None:
        raise ValueError("say which season to judge by, for example season=2026")
    package = season if isinstance(season, Season) else load_season(season)
    named = {"home": robot.pose()} | {n: robot.pose(n) for n in robot.configurations}
    named |= {n: robot.pose(p) for n, p in (poses or {}).items()}
    return RobotView(robot, package, named, None if circuits is None else tuple(circuits))


def judge_rule(robot: RobotView, id: str, confirmed: str = "") -> RuleResult:
    """Judge a robot by one rule. ``confirmed`` is what a person wrote after checking the robot."""
    season = robot.season
    rule = season.rule(id)
    findings: list[Finding] = []
    bound = season.checks(id)
    for check in bound:
        try:
            findings += check(robot)
        except MissingDataError as problem:
            findings.append(
                unresolved(str(problem), fix=getattr(problem, "fix", "add the value to the catalog"))
            )
    unique = {(f.severity, f.message, f.parts): f for f in findings}  # two checks may miss the same thing
    findings = [_by_standing(f, rule) for f in unique.values()]
    about_the_rule = [*_still_last_years(season, rule), *_unreviewed(season, rule)]
    if confirmed and (old := _outdated(season, rule, confirmed)):
        about_the_rule.append(old)
        confirmed = ""
    person = None
    if rule.how is not How.AUTOMATIC and not confirmed:
        person = unresolved(f"{PERSON}: {rule.person}", fix=CONFIRM, data={"rule": rule.id})
    if confirmed:
        findings = [
            replace(f, severity=Severity.INFO) if f.severity is Severity.UNRESOLVED else f for f in findings
        ]
        findings.append(info(f"confirmed by a person: {confirmed}"))
    findings += about_the_rule  # a note about the robot says nothing about the package
    return RuleResult(
        rule,
        _outcome(rule, findings, confirmed),
        tuple(findings),
        person,
        tuple(dict.fromkeys(str(c.evaluator.method) for c in bound)),
        tuple(dict.fromkeys([*rule.limitations, *(text for c in bound for text in c.evaluator.limitations)])),
    )


def _outcome(rule: RuleRecord, findings: list[Finding], confirmed: str) -> Outcome:
    found = {f.severity for f in findings}
    if rule.how is How.MANUAL and not found & {Severity.ERROR, Severity.UNRESOLVED}:
        return Outcome.CONFIRMED if confirmed else Outcome.PERSON
    if not findings:
        return Outcome.UNRESOLVED  # a check that looked at nothing has not passed anything
    for severity, outcome in (
        (Severity.ERROR, Outcome.FAIL),
        (Severity.UNRESOLVED, Outcome.UNRESOLVED),
        (Severity.WARNING, Outcome.WARN),
    ):
        if severity in found:
            return outcome
    if rule.standing is Standing.ESTIMATE:
        return Outcome.PLANNED
    if confirmed:
        return Outcome.CONFIRMED
    return Outcome.PARTLY if rule.how is How.PARTIAL else Outcome.PASS


def _by_standing(f: Finding, rule: RuleRecord) -> Finding:
    """Say so on every finding that does not rest on a released manual."""
    if rule.standing is Standing.OFFICIAL or f.severity is Severity.UNRESOLVED:
        return f
    severity = f.severity
    if rule.standing in {Standing.ESTIMATE, Standing.COPIED} and severity is Severity.ERROR:
        severity = Severity.WARNING  # nobody can break a rule that does not exist
    return replace(f, severity=severity, message=f"{f.message} [{_LABEL[rule.standing]}]")


def _still_last_years(season: Season, rule: RuleRecord) -> Iterable[Finding]:
    """A new season starts from last year's rules, and those say nothing about this year."""
    if rule.standing is Standing.COPIED:
        yield unresolved("this is still last year's rule, so nothing it says counts yet", fix=WRITE_IT)
        return
    outline = season.info.perimeter
    names = [outline.zone_bottom, outline.zone_top, outline.minor_protrusion] * (
        rule.topic in _OUTLINE_TOPICS
    )
    names += [limit.name for bound in season.checks(rule.id) for limit in bound.arguments.values()
              if isinstance(limit, Limit | Items)]  # fmt: skip
    if old := sorted({n.partition(".")[0] for n in names} & set(season.copied)):
        yield unresolved(f"this rule needs {', '.join(old)}, which is still last year's rule", fix=WRITE_IT)


def _unreviewed(season: Season, rule: RuleRecord) -> Iterable[Finding]:
    from frccad.rules.updates import waiting_for_review

    for update in waiting_for_review(season):
        if rule.id in update.rules and rule.id not in update.reviews:
            yield unresolved(
                f"{update.id} changed this rule, and no person has reviewed the package's new text and "
                "numbers",
                fix="compare it with the update, then add a review to amendments.yaml",
            )


def _outdated(season: Season, rule: RuleRecord, note: str) -> Finding | None:
    """What is wrong with a person's note when the rule has changed since they wrote it."""
    updates = season.updates_for(rule.id)
    if not updates:
        return None
    last = updates[-1]
    try:
        found = re.search(r"\d{4}-\d{2}-\d{2}", note)
        written = dt.date.fromisoformat(found.group()) if found else None
    except ValueError:
        written = None
    if written is None:
        return unresolved(
            f"the note {note!r} has no date like 2027-02-14, and {last.id} changed this rule on {last.date}",
            fix="write when the robot was checked, such as 'Ana, 2027-02-14: all edges filed'",
        )
    if written < last.date:
        return unresolved(
            f"the note {note!r} is older than {last.id}, which changed this rule on {last.date}",
            fix="read the rule as it is now, check the robot again, and write a new note",
        )
    return None


def package_notices(season: Season) -> Iterable[Finding]:
    """What every report must say about the package itself."""
    if season.provisional:
        yield unresolved(
            f"{season.info.warning.strip()} This report cannot show that a robot is legal in {season.year}.",
            fix="write the season package from the manual when it is published",
        )
    baseline = season.amendments.baseline
    if baseline is None and not season.provisional:
        yield unresolved(
            "amendments.yaml has no baseline, so nobody can tell which updates the package contains",
            fix="add the baseline: the manual's revision and date, and who wrote the package from it",
        )
    if left := season.copied:
        yield unresolved(
            f"{len(left)} of the {len(season.rules)} rules are still last year's, so they are not checked: "
            f"{', '.join(left)}",
            fix=WRITE_IT,
        )
    if baseline is not None and baseline.review is None:
        yield unresolved(
            f"no person has compared this package with the {season.year} manual. It was written by "
            f"{baseline.transcribed_by} on {baseline.transcribed_on}",
            fix="read each rule beside the manual, then fill in baseline.review in amendments.yaml",
        )
    from frccad.rules.updates import waiting_for_review

    for update in waiting_for_review(season):
        if gone := [i for i in update.rules if i not in season.rules and i not in update.reviews]:
            yield unresolved(
                f"{update.id} changed {', '.join(gone)}, which this package does not judge, and no person "
                "has reviewed that",
                fix="add the rule to rules.yaml or to not_covered in season.yaml, then add a review to "
                "amendments.yaml",
            )
    if (left := season.info.not_covered) and season.provisional:
        yield unresolved(
            f"nothing here judges these {len(left)} subjects of last year's rules: "
            + "; ".join(f"{title} ({id})" for id, title in left.items()),
            fix="read last year's rule, and check again when the manual is out",
        )
    elif left:
        yield info(
            f"{len(left)} more robot rules in the manual are not judged here at all, because a design does "
            f"not decide them or nobody has added them: {', '.join(left)}"
        )
