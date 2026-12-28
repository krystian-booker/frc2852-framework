"""Named evaluators: the reusable code that rules point to by name.

An evaluator knows how to measure something, such as the height of a robot. It knows nothing about any
season. The rule's data says which evaluator to use and which of its parameters to hand over::

    checks:
      - {evaluator: height, limit: starting_height_max, pose: starting}

``limit`` is the evaluator's argument, and ``starting_height_max`` the rule's own parameter. Write
``R405.zone_top`` to use a parameter of another rule in the same package.
"""

from __future__ import annotations

import inspect
from collections.abc import Callable, Iterable, Iterator, Mapping
from dataclasses import dataclass
from typing import TYPE_CHECKING, Any, get_type_hints

from frccad.checks.findings import Finding, Method
from frccad.rules.limits import Items, Limit
from frccad.rules.schema import Parameter, RuleRecord

if TYPE_CHECKING:
    from frccad.rules.robot import RobotView

EvaluatorFunction = Callable[..., Iterator[Finding]]


class SeasonDataError(ValueError):
    """A season package is wrong. The message names the file, the rule and the field."""


@dataclass(frozen=True, slots=True)
class Evaluator:
    name: str
    method: Method
    limitations: tuple[str, ...]
    run: EvaluatorFunction

    @property
    def summary(self) -> str:
        return (self.run.__doc__ or "").strip().splitlines()[0]


EVALUATORS: dict[str, Evaluator] = {}


def evaluator(name: str, method: Method, *, limits: Iterable[str]) -> Callable[[EvaluatorFunction], Any]:
    """Register an evaluator. The function takes a ``RobotView`` and keyword arguments."""
    limitations = tuple(limits)
    if not limitations:
        raise ValueError(f"evaluator {name} must state at least one limitation")

    def register(function: EvaluatorFunction) -> EvaluatorFunction:
        if name in EVALUATORS:
            raise ValueError(f"two evaluators share the name {name!r}")
        EVALUATORS[name] = Evaluator(name, method, limitations, function)
        return function

    return register


@dataclass(frozen=True, slots=True)
class Bound:
    """An evaluator with the arguments one rule gives it."""

    evaluator: Evaluator
    arguments: dict[str, Any]

    def __call__(self, robot: RobotView) -> Iterator[Finding]:
        return self.evaluator.run(robot, **self.arguments)


def bind(rule: RuleRecord, rules: Mapping[str, RuleRecord]) -> list[Bound]:
    """Every check of a rule with its parameters looked up. Mistakes in the data raise here."""
    return [_bind(rule, dict(c), rules) for c in rule.checks]


def _bind(rule: RuleRecord, given: dict[str, Any], rules: Mapping[str, RuleRecord]) -> Bound:
    name = given.pop("evaluator")
    if name not in EVALUATORS:
        raise SeasonDataError(f"{rule.id}: no evaluator {name!r}; there are: {', '.join(sorted(EVALUATORS))}")
    found = EVALUATORS[name]
    signature = list(inspect.signature(found.run).parameters.values())[1:]
    if unknown := set(given) - {p.name for p in signature}:
        wanted = ", ".join(p.name for p in signature)
        raise SeasonDataError(f"{rule.id}: {name} takes {wanted}, not {', '.join(sorted(unknown))}")
    if missing := [p.name for p in signature if p.default is p.empty and p.name not in given]:
        raise SeasonDataError(f"{rule.id}: {name} also needs {', '.join(missing)}")
    kinds = get_type_hints(found.run)
    arguments: dict[str, Any] = {}
    for argument, value in given.items():
        kind = str(kinds[argument])
        if "Limit" in kind or "Items" in kind:
            full, record = lookup(value, rule, rules)
            arguments[argument] = (Items if "Items" in kind else Limit)(full, record)
            if ("Items" in kind) != (record.items is not None):
                raise SeasonDataError(
                    f"{rule.id}: {name} needs {argument} to be a {'list' if 'Items' in kind else 'limit'}"
                )
        else:
            arguments[argument] = value
    return Bound(found, arguments)


def lookup(name: Any, rule: RuleRecord | None, rules: Mapping[str, RuleRecord]) -> tuple[str, Parameter]:
    """A parameter by ``name`` in the same rule, or by ``RULE.name`` in another one."""
    where = rule.id if rule else "season.yaml"
    owner, dot, parameter = str(name).rpartition(".")
    target = rules.get(owner) if dot else rule
    if target is None:
        raise SeasonDataError(f"{where}: {name!r} names a rule that this package does not have")
    if parameter not in target.parameters:
        known = ", ".join(target.parameters) or "none"
        raise SeasonDataError(f"{where}: {target.id} has no parameter {parameter!r}; it has: {known}")
    return f"{target.id}.{parameter}", target.parameters[parameter]
