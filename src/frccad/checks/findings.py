"""What a check reports, and how checks are registered and run.

Four outcomes matter:

* ``error``: this will not work, or cannot be built.
* ``warning``: this is risky, or outside normal practice.
* ``info``: something worth knowing.
* ``unresolved``: the check could **not** be completed because data is missing. This is never a pass.

A check that finds nothing wrong still records what it examined. "0 problems in 14 shafts" and "0
problems because there were no shafts" are different results, and the report shows which one it was.

Two checks can find the same fault. The less exact one then says so, and the report lists the fault once::

    yield warning(..., repeats=("structure.empty-holes", plate.path))

That finding is left out only when the named check did report those parts, just as severely or worse. When its
``data`` lists ``holes``, as [part, name of the hole], the named check must have reported those holes too. A
finding about a pose can only repeat another one about a pose.
"""

from __future__ import annotations

import time
import traceback
from collections.abc import Callable, Iterable, Iterator
from dataclasses import asdict, dataclass, field, replace
from enum import StrEnum
from typing import TYPE_CHECKING, Any

from frccad.core.part import settled
from frccad.values import MissingDataError

if TYPE_CHECKING:
    from frccad.checks.context import Context


class Severity(StrEnum):
    ERROR = "error"
    WARNING = "warning"
    UNRESOLVED = "unresolved"
    INFO = "info"


class Method(StrEnum):
    """How a check reaches its answer, so an approximation is never read as an exact result."""

    EXACT = "exact"  # exact solid geometry, or exact arithmetic on known values
    MESH = "mesh"  # triangle meshes, accurate to the tessellation tolerance
    ENVELOPE = "envelope"  # bounding boxes only
    CALCULATION = "calculation"  # a simplified engineering formula
    HEURISTIC = "heuristic"  # a rule of thumb from FRC practice


@dataclass(frozen=True, slots=True)
class Finding:
    """One result. ``fix`` says what to change, in terms of the design's own parameters."""

    severity: Severity
    message: str
    parts: tuple[str, ...] = ()
    fix: str = ""
    measured: float | None = None
    limit: float | None = None
    unit: str = ""
    at: tuple[float, float, float] | None = None  # world position, for the viewer to point at
    pose: dict[str, float] | None = None
    data: dict[str, Any] = field(default_factory=dict)
    check: str = ""  # filled in by the runner
    # The id of a check that may report this same fault, then the parts it has to name. The runner empties
    # this when that check did not.
    repeats: tuple[str, ...] = ()


def error(message: str, *parts: str, **more: Any) -> Finding:
    return Finding(Severity.ERROR, message, parts, **more)


def warning(message: str, *parts: str, **more: Any) -> Finding:
    return Finding(Severity.WARNING, message, parts, **more)


def info(message: str, *parts: str, **more: Any) -> Finding:
    return Finding(Severity.INFO, message, parts, **more)


def unresolved(message: str, *parts: str, **more: Any) -> Finding:
    return Finding(Severity.UNRESOLVED, message, parts, **more)


CheckFunction = Callable[["Context"], Iterator[Finding]]


@dataclass(frozen=True, slots=True)
class Check:
    """A registered check and the documentation every check must carry."""

    id: str  # "power.belt-length"
    title: str
    method: Method
    assumptions: tuple[str, ...]
    limitations: tuple[str, ...]
    run: CheckFunction

    @property
    def category(self) -> str:
        return self.id.partition(".")[0]


REGISTRY: dict[str, Check] = {}


def check(
    id: str, title: str, method: Method, *, assumes: Iterable[str] = (), limits: Iterable[str]
) -> Callable[[CheckFunction], CheckFunction]:
    """Register a check. ``limits`` is required: every check has something it cannot see."""
    limitations = tuple(limits)
    if not limitations:
        raise ValueError(f"check {id} must state at least one limitation")

    def register(function: CheckFunction) -> CheckFunction:
        if id in REGISTRY:
            raise ValueError(f"two checks share the id {id!r}")
        REGISTRY[id] = Check(id, title, method, tuple(assumes), limitations, function)
        return function

    return register


@dataclass(frozen=True, slots=True)
class CheckResult:
    id: str
    title: str
    method: Method
    examined: int  # how many things the check looked at; 0 means it did not apply
    seconds: float
    findings: tuple[Finding, ...]  # with those that repeat another check, which Report.findings leaves out

    @property
    def outcome(self) -> str:
        """``fail``, ``unresolved``, ``warn``, ``not_applicable`` or ``pass``."""
        found = {f.severity for f in self.findings}
        if Severity.ERROR in found:
            return "fail"
        if Severity.UNRESOLVED in found:
            return "unresolved"
        if Severity.WARNING in found:
            return "warn"
        return "pass" if self.examined else "not_applicable"


@dataclass(frozen=True, slots=True)
class Report:
    subject: str
    results: tuple[CheckResult, ...]

    def findings(self, *severities: Severity) -> list[Finding]:
        """Every fault once. :meth:`repeats` has what other checks said about the same ones."""
        found = [f for r in self.results for f in r.findings if not f.repeats]
        return [f for f in found if not severities or f.severity in severities]

    def repeats(self) -> list[Finding]:
        return [f for r in self.results for f in r.findings if f.repeats]

    @property
    def ok(self) -> bool:
        """True only when nothing failed **and** nothing was left unresolved."""
        return not self.findings(Severity.ERROR, Severity.UNRESOLVED)

    def counts(self) -> dict[str, int]:
        out = {s.value: len(self.findings(s)) for s in Severity}
        for outcome in ("pass", "not_applicable"):
            out[outcome] = sum(r.outcome == outcome for r in self.results)
        return out

    def to_dict(self) -> dict[str, Any]:
        return {
            "subject": self.subject,
            "ok": self.ok,
            "counts": self.counts(),
            "results": [{**asdict(r), "outcome": r.outcome} for r in self.results],
        }


def run_each(context: Context, ids: Iterable[str]) -> list[CheckResult]:
    """Run these checks one after the other.

    A check that crashes is reported as unresolved. It must not hide the others, and must not look like a
    pass.
    """
    results = []
    for c in (REGISTRY[i] for i in ids):
        started = time.perf_counter()
        context.start_counting()
        found: list[Finding] = []
        try:
            found.extend(c.run(context))
        except MissingDataError as missing:
            found.append(
                unresolved(f"stopped early: {missing}", fix="add the value to the catalog, with its source")
            )
        except Exception as crash:
            where = traceback.format_exc(limit=-2)
            found.append(
                unresolved(f"the check itself failed: {type(crash).__name__}: {crash}", data={"trace": where})
            )
        named = tuple(Finding(**{**_fields(f), "check": c.id}) for f in found)
        results.append(
            CheckResult(c.id, c.title, c.method, context.examined, time.perf_counter() - started, named)
        )
    return results


type Runner = Callable[[Context, list[str]], list[CheckResult]]


def run_checks(context: Context, only: Iterable[str] = (), run: Runner = run_each) -> Report:
    """Run every check, or those whose id or category is listed in ``only``. ``run`` decides where."""
    from frccad.checks import load_all

    load_all()  # or a check whose module nobody has imported yet would be left out without a word
    wanted = set(only)
    if unknown := wanted - set(REGISTRY) - {c.category for c in REGISTRY.values()}:
        raise KeyError(f"no check or category named {', '.join(sorted(unknown))}")
    ids = sorted(i for i, c in REGISTRY.items() if not wanted or wanted & {i, c.category})
    with settled(p.part for p in context.parts):
        return Report(context.subject, _settle_repeats(run(context, ids)))


def _settle_repeats(results: list[CheckResult]) -> tuple[CheckResult, ...]:
    """Take the ``repeats`` mark off every finding that no other finding covers."""
    first = [f for r in results for f in r.findings if not f.repeats]
    return tuple(
        replace(
            r,
            findings=tuple(
                f if not f.repeats or any(covers(g, f) for g in first) else replace(f, repeats=())
                for f in r.findings
            ),
        )
        for r in results
    )


def covers(told: Finding, again: Finding) -> bool:
    """Whether ``told`` already reports the fault in ``again``: the same parts and holes, and no milder."""
    if not again.repeats or told.check != again.repeats[0] or not {*again.repeats[1:]} <= {*told.parts}:
        return False
    holes, others = ({tuple(h) for h in f.data.get("holes", ())} for f in (told, again))
    if not others <= holes or (again.pose is not None and told.pose is None):
        return False
    return told.severity in (again.severity, Severity.ERROR) or again.severity is Severity.INFO


def _fields(finding: Finding) -> dict[str, Any]:
    return {name: getattr(finding, name) for name in Finding.__dataclass_fields__}
