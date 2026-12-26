"""Limits as evaluators see them, and the one place where a measurement is compared with a limit.

A bumper rule has two numbers: the nominal one in the manual, and the one on the inspection sheet with the
tolerance already applied. Between the two a robot would pass inspection, but the manual asks teams to keep
that tolerance for building errors. A design in that band therefore gets a warning, not an error.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any

from frccad.checks.findings import Finding, error, info, unresolved, warning
from frccad.rules.schema import Parameter, convert
from frccad.values import MissingDataError

ROUNDING = 1e-6  # relative; keeps 279.4000001 mm from failing a 279.4 mm limit


@dataclass(frozen=True, slots=True)
class Limit:
    """One numeric parameter of a rule, in internal units."""

    name: str  # "R104.perimeter_max"
    record: Parameter

    @property
    def none(self) -> bool:
        """The season sets no limit. This is different from not knowing one."""
        return self.record.no_limit

    @property
    def unknown(self) -> bool:
        return self.record.unknown

    @property
    def value(self) -> float:
        if not isinstance(self.record.value, float):
            raise MissingDataError(self.name)
        return convert(self.record.value, self.record.unit)

    @property
    def values(self) -> list[float]:
        """The numbers of a list or a range."""
        if not isinstance(self.record.value, list):
            raise MissingDataError(self.name)
        return [convert(v, self.record.unit) for v in self.record.value]

    @property
    def at_inspection(self) -> float:
        """The inspection sheet's number, or the nominal one when the sheet gives none."""
        given = self.record.checklist
        return self.value if given is None else convert(given, self.record.unit)

    def show(self, internal: float) -> str:
        """A measurement in the limit's own unit."""
        unit = self.record.unit
        number = internal / convert(1.0, unit)
        text = f"{number:.0f}" if unit in {"", "count"} else f"{number:.2f}"
        return f"{text} {unit}".replace(" count", "").strip()


@dataclass(frozen=True, slots=True)
class Items:
    """A list of part numbers or catalog ids that a rule names."""

    name: str
    record: Parameter

    def match(self, *names: str | None) -> bool:
        """Whether any of a part's names is on the list, ignoring case."""
        listed = {i.casefold() for i in self.record.items or ()}
        return any(n.casefold() in listed for n in names if n)

    def __str__(self) -> str:
        return ", ".join(self.record.items or ())


def at_most(what: str, measured: float, limit: Limit, *parts: str, fix: str = "", **more: Any) -> Finding:
    """Judge a maximum. ``what`` starts the sentence, for example ``"the robot perimeter"``."""
    return _judge(what, measured, limit, parts, fix, more, sign=1)


def at_least(what: str, measured: float, limit: Limit, *parts: str, fix: str = "", **more: Any) -> Finding:
    """Judge a minimum."""
    return _judge(what, measured, limit, parts, fix, more, sign=-1)


def _judge(
    what: str,
    measured: float,
    limit: Limit,
    parts: tuple[str, ...],
    fix: str,
    more: dict[str, Any],
    sign: int,
) -> Finding:
    shown = limit.show(measured)
    if limit.unknown:
        note = f" ({limit.record.note})" if limit.record.note else ""
        return unresolved(
            f"{what} is {shown}, and the limit is not known{note}",
            *parts,
            fix="wait for the game manual, then enter the limit in the season package",
            measured=measured,
            **more,
        )
    if limit.none:
        return info(f"{what} is {shown}; this season sets no limit", *parts, measured=measured, **more)
    word = "maximum" if sign > 0 else "minimum"
    nominal, sheet = limit.value, limit.at_inspection
    more = {**more, "measured": measured, "limit": nominal, "unit": _internal_unit(limit)}
    slack = abs(nominal) * ROUNDING
    left = sign * (nominal - measured)
    if left >= -slack:
        spare = f"{limit.show(max(left, 0))} to spare"
        return info(f"{what} is {shown}; the {word} is {limit.show(nominal)}, {spare}", *parts, **more)
    if sheet != nominal and sign * (sheet - measured) >= -slack:
        return warning(
            f"{what} is {shown}, past the manual's {word} of {limit.show(nominal)} but inside the inspection "
            f"tolerance ({limit.show(sheet)}). The tolerance is for building errors, not for the design",
            *parts,
            fix=fix,
            **more,
        )
    beyond = f"{limit.show(-left)} too {'much' if sign > 0 else 'little'}"
    return error(
        f"{what} is {shown}; the {word} is {limit.show(nominal)}, so {beyond}", *parts, fix=fix, **more
    )


_INTERNAL = {"in": "mm", "ft": "mm", "mm": "mm", "lb": "kg", "kg": "kg", "count": ""}


def _internal_unit(limit: Limit) -> str:
    return _INTERNAL.get(limit.record.unit, limit.record.unit)
