"""Run every check on a design and report the result in words, in JSON and as an exit code.

::

    from frccad.checks.suite import exit_code, summary, validate

    report = validate(robot)
    print(summary(report))
    raise SystemExit(exit_code(report))

A report never says that a design is good. It lists what was found, how much was looked at, and what was not
covered, because an unqualified "passed" makes people and AI agents stop looking (docs/research/01).
"""

from __future__ import annotations

import json
import math
import re
from collections import Counter, defaultdict
from collections.abc import Iterable, Iterator, Mapping
from dataclasses import asdict, dataclass, replace
from difflib import SequenceMatcher
from pathlib import Path
from typing import Any

from frccad.checks import load_all
from frccad.checks.context import Context
from frccad.checks.findings import (
    REGISTRY,
    CheckResult,
    Finding,
    Method,
    Report,
    Runner,
    Severity,
    check,
    covers,
    error,
    run_checks,
    run_each,
    unresolved,
    warning,
)
from frccad.checks.geometry import counted
from frccad.core.assembly import Assembly, AssemblyError
from frccad.core.contracts import Breach, Contract, ContractError, load_contract
from frccad.team.profile import TeamProfile, load_profile

CLEAR = 0  # no errors, and nothing left unresolved. Warnings may remain.
PROBLEMS = 1  # at least one error
BAD_REQUEST = 2  # validate() raised BadRequestError
NOT_CHECKED = 3  # no errors, but something could not be checked, or nothing was looked at

_ORDER = [Severity.ERROR, Severity.UNRESOLVED, Severity.WARNING, Severity.INFO]

# Within one severity, what stops the robot working comes before what makes it worse. A check whose id is not
# listed by name or by category comes after these.
_CONSEQUENCE = [
    "geometry.solids",
    "contract",
    "structure.connected",
    "geometry.duplicates",
    "motion.travel",
    "geometry.interference",
    "structure",
    "power",
    "motion",
    "performance",
    "robot.tipping",
    "robot.access",
    "rules",
    "fastening",
    "electrical",
    "procurement",
    "manufacturing",
    "fixture",
    "robot",
]


class BadRequestError(ValueError):
    """The question was wrong, so no check was run: exit code 2."""


def validate(
    assembly: Assembly,
    team: TeamProfile | None = None,
    season: Any = None,
    poses: Mapping[str, Mapping[str, float]] | None = None,
    *,
    only: Iterable[str] = (),
    contract: Contract | str | Path | None = None,
    subsystem: str | None = None,
    circuits: Iterable[Any] | None = None,
    motor_limit: int | None = None,
    confirmed: Mapping[str, str] | None = None,
    socket_od_mm: Mapping[str, float] | None = None,
    run: Runner = run_each,
) -> Report:
    """Run every registered check, or those named in ``only`` by id or category.

    ``team`` defaults to ``team/profile.yaml``. Without a ``season``, no game rule is checked. ``poses`` adds
    to the assembly's own configurations. ``contract`` is a subsystem contract or its file; when the assembly
    is one subsystem and not the whole robot, name it with ``subsystem``.

    The rest is what a solid model cannot show, and the checks that need it stay unresolved without it:
    ``circuits`` are the wired circuits (:class:`frccad.rules.robot.Circuit`), ``motor_limit`` the
    most motors allowed when no season says so, ``confirmed`` maps a rule number to who checked it by hand and
    when, and ``socket_od_mm`` maps a nut size to the outside diameter of the team's socket. ``run``
    decides in which process each check runs (:mod:`frccad.checks.parallel`).
    """
    load_all()
    only = [only] if isinstance(only, str) else list(only)
    known = {*REGISTRY, *(c.category for c in REGISTRY.values())}
    if wrong := [name for name in only if name not in known]:
        raise BadRequestError(
            f"no check or category named {', '.join(wrong)}. Categories: "
            f"{', '.join(sorted({c.category for c in REGISTRY.values()}))}"
        )
    if team is None:
        try:
            team = load_profile()
        except FileNotFoundError:
            team = None  # checks that need it report that it is missing
    try:
        if isinstance(contract, (str, Path)):
            contract = load_contract(contract)
        if subsystem is not None:
            if contract is None:
                raise BadRequestError("subsystem= needs contract=")
            contract.subsystem(subsystem)
    except (ContractError, KeyError, OSError) as problem:
        raise BadRequestError(_words(problem)) from problem
    given = {
        "contract": contract,
        "subsystem": subsystem,
        "circuits": None if circuits is None else list(circuits),
        "motor_limit": motor_limit,
        "confirmed": confirmed,
        "socket_od_mm": socket_od_mm,
    }
    options = {name: value for name, value in given.items() if value is not None}
    try:
        context = Context(assembly, team=team, season=season, poses=poses, options=options)
        if not context.parts:
            raise BadRequestError(f"{assembly.name} has no parts in it")
    except (AssemblyError, KeyError) as problem:
        raise BadRequestError(f"{assembly.name} cannot be checked yet: {_words(problem)}") from problem
    report = run_checks(context, only, run)
    results = tuple(replace(r, findings=tuple(sorted(r.findings, key=_rank))) for r in report.results)
    return replace(report, results=results)


def _words(problem: Exception) -> str:
    return str(problem.args[0]) if isinstance(problem, KeyError) else str(problem)


def _rank(f: Finding) -> tuple[Any, ...]:
    places = {name: n for n, name in enumerate(_CONSEQUENCE)}
    place = places.get(f.check, places.get(f.check.partition(".")[0], len(places)))
    size = 0.0
    if f.measured is not None and f.limit is not None:
        size = abs(f.measured - f.limit) / max(abs(f.limit), 1.0)
        size = size if math.isfinite(size) else math.inf
    return _ORDER.index(f.severity), place, f.check, -size


def ranked(report: Report) -> list[Finding]:
    """Every finding, the one that matters most first."""
    return sorted(report.findings(), key=_rank)


def exit_code(report: Report) -> int:
    """0 clear, 1 problems, 3 nothing wrong found but something was not checked.

    2 is for a bad request, which :func:`validate` raises as :class:`BadRequestError`. Warnings do not change
    the code; read them in the summary.
    """
    if report.findings(Severity.ERROR):
        return PROBLEMS
    looked = any(r.examined for r in report.results)
    return NOT_CHECKED if report.findings(Severity.UNRESOLVED) or not looked else CLEAR


def not_covered(report: Report) -> dict[str, list[str]]:
    """What this report does not tell you, by reason."""
    ran = {r.id for r in report.results}
    limits = [
        f"{r.id}: {'; '.join(REGISTRY[r.id].limitations)}"
        for r in report.results
        if r.examined and r.id in REGISTRY
    ]
    return {
        "unresolved": [f"{f.check}: {f.message}" for f in report.findings(Severity.UNRESOLVED)],
        "nothing_to_look_at": [f"{r.id}: {r.title}" for r in report.results if r.outcome == "not_applicable"],
        "not_run": sorted(set(REGISTRY) - ran),
        "limits": limits,
    }


def _by_category(ids: Iterable[str]) -> str:
    """Check ids as text, with a whole category as one word: ``all manufacturing checks``."""
    groups: dict[str, list[str]] = defaultdict(list)
    for i in sorted(ids):
        groups[i.partition(".")[0]].append(i)
    size = Counter(c.category for c in REGISTRY.values())
    return ", ".join(
        f"all {len(g)} {name} checks" if len(g) == size[name] > 1 else ", ".join(g)
        for name, g in groups.items()
    )


@dataclass(slots=True)
class Entry:
    """One numbered line of the printed report: findings that one change to the design puts right."""

    findings: list[Finding]
    more: list[str]  # what to add to the message of each

    @property
    def first(self) -> Finding:
        return self.findings[0]

    def text(self) -> str:
        """The first finding in full, then the words in which each of the others differs from it.

        When each has a number of its own and differs in more than one place, as collisions do, each gets a
        line, the worst first.
        """
        said = [f.message.split(" ") for f in self.findings]
        start, end = _shared(said), _shared([words[::-1] for words in said])
        if any(word.endswith(":") for word in said[0][start:]):
            start = 0  # "Arm plate left:" is a name, and "left:" is not
        rest = []
        for words, more in zip(said[1:], self.more[1:], strict=True):
            stop = max(len(words) - end, start + 1)
            while stop < len(words) and re.fullmatch(r"\(?-?[\d.]+", words[stop - 1]):
                stop += 1  # a number keeps its unit
            rest.append(_differs(said[0], words[start:stop]) + more.rstrip("."))
        if any("..." in words for words in rest) and all(f.measured is not None for f in self.findings):
            return self._one_line_each()
        shown = rest if self.first.severity is Severity.ERROR or len(rest) <= MOST_ALSO else rest[:MOST_ALSO]
        text = f"{self.first.message}.{self.more[0]}"
        if shown:
            text += f"\n   Also: {'; '.join(shown)}"
            text += f"; and {len(rest) - len(shown)} more." if len(rest) > len(shown) else "."
        return text

    def _one_line_each(self) -> str:
        def bad(i: int) -> float:
            f = self.findings[i]
            return -abs((f.measured or 0.0) - (f.limit or 0.0))

        order = sorted(range(len(self.findings)), key=bad)
        first, *others = (f"{self.findings[i].message}.{self.more[i]}" for i in order[:MOST_LINES])
        left = len(order) - 1 - len(others)
        more = [f"{left} more: --json lists each"] if left else []
        return "\n   - ".join([f"{first}\n   Also:", *others, *more])


MOST_ALSO = 12  # written out in one entry, unless they are errors. The rest are counted.
MOST_LINES = 5  # findings of one entry that get a line each


def _differs(first: list[str], words: list[str]) -> str:
    """The words, with dots for each stretch of four or more that the first message has too."""
    out, done = [], 0
    for _, start, size in SequenceMatcher(None, first, words, autojunk=False).get_matching_blocks():
        if size >= 4 or not size:  # the last block is empty, and marks the end
            out += [*words[done:start], *(["..."] if size else [])]
            done = start + size
    return " ".join(out).rstrip(" ,;:.")


def _shared(rows: list[list[str]]) -> int:
    """How many words every row begins with."""
    return next((n for n, words in enumerate(zip(*rows, strict=False)) if len({*words}) > 1), 0)


def entries(findings: Iterable[Finding]) -> list[Entry]:
    """Findings of one check that have the same fix, together. The order of the first ones is kept.

    Findings that name no fix are only put together when they say nearly the same.
    """
    out: list[Entry] = []
    for f, more in _alike(list(findings)):
        for entry in out:
            first = entry.first
            if (f.severity, f.check, f.fix) == (first.severity, first.check, first.fix) and (
                f.fix or _nearly(first.message, f.message)
            ):
                entry.findings.append(f)
                entry.more.append(more)
                break
        else:
            out.append(Entry([f], [more]))
    return out


def _nearly(one: str, two: str) -> bool:
    """Whether at least half of the words of two messages are the same, in the same order."""
    return SequenceMatcher(None, one.split(" "), two.split(" "), autojunk=False).ratio() >= 0.5


def _alike(findings: list[Finding]) -> list[tuple[Finding, str]]:
    """Findings that differ only in which subassembly they are about, such as four swerve modules, as one."""
    subassembly = re.compile(r"[\w.-]+(?=/)")
    groups: dict[tuple[str, str, str], list[Finding]] = defaultdict(list)
    for f in findings:
        groups[f.severity, f.check, subassembly.sub("*", f.message)].append(f)
    out = []
    for group in groups.values():
        shown = set(subassembly.findall(group[0].message))
        others = {name for f in group[1:] for name in subassembly.findall(f.message)} - shown
        more = f" The same is true in {', '.join(sorted(others))}." if others else ""
        if len(group) > 1 + len(others):
            more += f" Reported {len(group)} times in all."
        out.append((group[0], more))
    return out


def summary(report: Report, *, most: int = 25) -> str:
    """The report as plain text, worst first. ``most`` caps the list; the rest are counted, not hidden.

    Findings of one check with the same fix are written, and counted, as one. :func:`to_dict` lists each.
    """
    everything = ranked(report)
    found = [f for f in everything if f.severity is not Severity.INFO]
    listed = entries(found)
    counts = Counter(e.first.severity for e in listed)
    looked = [r for r in report.results if r.examined]
    lines = [
        f"{report.subject}: {counted(counts[Severity.ERROR], 'error')}, "
        f"{counted(counts[Severity.UNRESOLVED], 'thing')} not checked, "
        f"{counted(counts[Severity.WARNING], 'warning')}",
        f"{counted(len(looked), 'check')} looked at {counted(sum(r.examined for r in looked), 'item')} "
        f"in {sum(r.seconds for r in report.results):.1f} s of work",
    ]
    if len(listed) < len(found):
        lines.append(f"What one change puts right is listed as one: {len(found)} findings in all")
    words = {
        Severity.ERROR: "ERROR",
        Severity.UNRESOLVED: "NOT CHECKED",
        Severity.WARNING: "WARNING",
    }
    for n, e in enumerate(listed[:most], 1):
        lines += ["", f"{n}. {words[e.first.severity]} [{e.first.check}] {e.text()}"]
        if again := {f.check for f in report.repeats() if any(covers(g, f) for g in e.findings)}:
            lines.append(f"   Also reported by: {', '.join(sorted(again))}.")
        if e.first.fix:
            lines.append(f"   Fix: {e.first.fix}.")
    if len(listed) > most:
        rest = Counter((e.first.severity.value, e.first.check) for e in listed[most:])
        kinds = ", ".join(f"{n} {severity} from {name}" for (severity, name), n in rest.items())
        lines += ["", f"{len(listed) - most} more kinds are not shown: {kinds}."]
    if not found:
        lines += ["", "No problem was found by the checks below. That does not show that the design works."]
    if notes := entries(f for f in everything if f.severity is Severity.INFO):
        lines += ["", "Notes", *(f"- [{e.first.check}] {e.text()}" for e in notes)]
    lines += ["", "What was looked at", *(f"- {r.title}: {r.examined}" for r in looked)]
    gaps = not_covered(report)
    lines += ["", "What this report does not cover"]
    if counts[Severity.UNRESOLVED]:
        lines.append(f"- {counted(counts[Severity.UNRESOLVED], 'item')} marked NOT CHECKED above")
    if gaps["nothing_to_look_at"]:
        names = _by_category([row.partition(":")[0] for row in gaps["nothing_to_look_at"]])
        lines.append(f"- Nothing in this design for: {names}")
    if gaps["not_run"]:
        lines.append(f"- Not asked for: {_by_category(gaps['not_run'])}")
    lines += [f"- {row}" for row in gaps["limits"]]
    return "\n".join(line.replace("..", ".") if line.endswith("..") else line for line in lines)


def to_dict(report: Report) -> dict[str, Any]:
    """The report as plain data. ``format`` changes only if the layout changes."""

    def row(r: CheckResult) -> dict[str, Any]:
        c = REGISTRY.get(r.id)
        return {
            "id": r.id, "title": r.title, "method": r.method.value, "outcome": r.outcome,
            "examined": r.examined, "seconds": round(r.seconds, 3),
            "repeats": sorted({f.repeats[0] for f in r.findings if f.repeats}),
            "assumptions": list(c.assumptions) if c else [], "limitations": list(c.limitations) if c else [],
        }  # fmt: skip

    out = {
        "format": 1,
        "subject": report.subject,
        "exit_code": exit_code(report),
        "counts": {s.value: len(report.findings(s)) for s in _ORDER},
        "findings": [{**asdict(f), "severity": f.severity.value} for f in ranked(report)],
        "checks": [row(r) for r in report.results],
        "not_covered": not_covered(report),
    }
    return _no_infinity(out)


def _no_infinity(value: Any) -> Any:
    """The same data with nothing where a number is endless or none at all: JSON has no word for those."""
    if isinstance(value, dict):
        return {k: _no_infinity(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_no_infinity(v) for v in value]
    return None if isinstance(value, float) and not math.isfinite(value) else value


def to_json(report: Report) -> str:
    return json.dumps(to_dict(report), indent=2, default=_plain, allow_nan=False)


def _plain(value: Any) -> Any:
    if hasattr(value, "item"):  # a NumPy number
        return value.item()
    if isinstance(value, (set, frozenset)):
        return sorted(value)
    return str(value)


# Contracts --------------------------------------------------------------------------------------------------


def _as_finding(ctx: Context, breach: Breach) -> Finding:
    make = (warning if breach.minor else error) if breach.known else unresolved
    return make(
        f"{breach.subsystem}: {breach.message}",
        *breach.parts,
        fix=breach.fix,
        measured=breach.measured,
        limit=breach.limit,
        unit=breach.unit,
        at=breach.at,
        pose=ctx.poses.get(breach.pose),
    )


@check(
    "contract.subsystems",
    "Each subsystem keeps its contract",
    Method.MESH,
    assumes=[
        "CAN ids are needed only by motor controllers",
        "current is the sum of motor current limits",
        "a hub may sit anywhere along an agreed shaft, as long as all of it is on the shaft",
    ],
    limits=[
        "runs only when a contract is given",
        "between two poses, space is checked in steps of 3 degrees or 15 mm, with all joints moving "
        "together. Joints that move one after another go another way",
        "CAN devices other than motor controllers are not counted",
        "does not check that a design reads the shared numbers",
    ],
)
def subsystem_contracts(ctx: Context) -> Iterator[Finding]:
    contract, name = ctx.options.get("contract"), ctx.options.get("subsystem")
    if not isinstance(contract, Contract):
        return
    for _ in ctx.examine([name] if name else contract.subsystems):
        pass
    breaches = contract.check(name, ctx.assembly) if name else contract.check_robot(ctx.assembly)
    for breach in breaches:
        yield _as_finding(ctx, breach)


@check(
    "contract.agreement",
    "The contracts do not contradict each other",
    Method.EXACT,
    limits=["runs only when a contract is given", "budgets are compared as given, with no reserve added"],
)
def agreement(ctx: Context) -> Iterator[Finding]:
    contract = ctx.options.get("contract")
    if not isinstance(contract, Contract):
        return
    for _ in ctx.examine([*contract.subsystems, *contract.mounts, *contract.keep_out]):
        pass
    for breach in contract.conflicts():
        yield _as_finding(ctx, breach)
