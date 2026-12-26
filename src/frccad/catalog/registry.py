"""Finding and reading catalog components."""

from __future__ import annotations

from collections.abc import Iterable, Iterator
from functools import cache
from pathlib import Path
from typing import Any

import yaml
from pydantic import ValidationError

from frccad.catalog.schema import CatalogFile, ComponentRecord
from frccad.units import to_internal
from frccad.values import MissingDataError, Sourced, Status

DATA = Path(__file__).resolve().parent / "data"


class CatalogError(ValueError):
    """A catalog file is wrong. The message names the file, component and field."""


class Component:
    """One catalog entry. Read numbers with :meth:`get`; they come back in internal units."""

    def __init__(self, record: ComponentRecord, file: str) -> None:
        self.record = record
        self.file = file

    @property
    def id(self) -> str:
        return self.record.id

    @property
    def name(self) -> str:
        return self.record.name

    @property
    def category(self) -> str:
        return self.record.category

    def value(self, name: str) -> Sourced:
        """The value with its status and source. Missing names come back as unknown, never as a default."""
        record = self.record.values.get(name)
        return Sourced.unknown("not in the catalog") if record is None else self.record.sourced(record)

    def get(self, name: str) -> float:
        """The number in internal units, or :class:`~frccad.values.MissingDataError` when unknown."""
        return self.value(name).require(name, self.id)

    def text(self, name: str) -> str | None:
        """A non-numeric value, such as a material name."""
        record = self.record.values.get(name)
        return None if record is None or record.value is None else str(record.value)

    def flag(self, name: str) -> bool:
        """A yes-or-no value, such as ``uses_can``. False when the catalog does not say."""
        record = self.record.values.get(name)
        return record is not None and record.value is True

    def table(self, name: str) -> Any:
        """A list or table value with its numbers in internal units, such as hole positions."""
        record = self.record.values.get(name)
        if record is None or record.value is None:
            raise MissingDataError(name, self.id)
        return _converted(record.value, record.unit)

    def option(self, **match: Any) -> dict[str, Any]:
        """The one option whose fields equal ``match``, for example ``option(teeth=24, width_mm=9)``."""
        found = [o for o in self.record.options if all(o.get(k) == v for k, v in match.items())]
        if len(found) != 1:
            raise CatalogError(f"{self.id}: {len(found)} options match {match}; expected exactly one")
        return found[0]

    def weakest_status(self) -> Status:
        known = [v.status for v in self.record.values.values() if v.value is not None]
        return max(known, key=lambda s: s.rank, default=Status.UNKNOWN)

    def __repr__(self) -> str:
        return f"Component({self.id!r})"


def _converted(value: Any, unit: str) -> Any:
    if isinstance(value, dict):
        return {k: _converted(v, unit) for k, v in value.items()}
    if isinstance(value, list):
        return [_converted(v, unit) for v in value]
    return (
        to_internal(value, unit) if isinstance(value, (int, float)) and not isinstance(value, bool) else value
    )


def read_file(path: Path) -> list[Component]:
    try:
        raw = yaml.safe_load(path.read_text("utf-8"))
    except yaml.YAMLError as problem:
        raise CatalogError(f"{path.name} is not valid YAML: {problem}") from problem
    try:
        parsed = CatalogFile.model_validate(raw)
    except ValidationError as problem:
        lines = []
        for e in problem.errors():
            where = list(e["loc"])
            if len(where) > 1 and where[0] == "components" and isinstance(where[1], int):
                entry = raw["components"][where[1]]
                where[:2] = [entry.get("id", f"component {where[1]}") if isinstance(entry, dict) else "?"]
            lines.append(f"  {' > '.join(map(str, where))}: {e['msg']}")
        raise CatalogError(f"{path.name} has {len(lines)} problem(s):\n" + "\n".join(lines)) from None
    return [Component(record, path.name) for record in parsed.components]


@cache
def catalog() -> dict[str, Component]:
    """Every component by id."""
    out: dict[str, Component] = {}
    for path in sorted(DATA.rglob("*.yaml")):
        for component in read_file(path):
            if component.id in out:
                raise CatalogError(f"{component.id} is in both {out[component.id].file} and {path.name}")
            out[component.id] = component
    return out


def component(id: str) -> Component:
    found = catalog().get(id)
    if found is None:
        import difflib

        near = difflib.get_close_matches(id, catalog(), n=3, cutoff=0.5)
        raise CatalogError(f"no component {id!r}" + (f"; did you mean {', '.join(near)}?" if near else ""))
    return found


def of_category(*categories: str) -> Iterator[Component]:
    return (c for c in catalog().values() if c.category in categories)


def search(
    text: str = "", *, category: str | None = None, manufacturer: str | None = None
) -> list[Component]:
    """Components containing every word of ``text``, best matches first."""
    words = text.lower().split()
    scored: list[tuple[int, str, Component]] = []
    for c in catalog().values():
        if category and c.category != category:
            continue
        if manufacturer and manufacturer.lower() not in c.record.manufacturer.lower():
            continue
        title = f"{c.id} {c.name} {c.record.part_number or ''}".lower()
        body = f"{title} {c.category} {c.record.manufacturer} {c.record.notes} {_option_text(c)}".lower()
        if all(w in body for w in words):
            scored.append((-sum(w in title for w in words), c.id, c))
    return [c for _, _, c in sorted(scored, key=lambda s: s[:2])]


def _option_text(c: Component) -> str:
    return " ".join(str(o.get("part_number", "")) for o in c.record.options)


def unverified(components: Iterable[Component]) -> list[tuple[str, str, Status]]:
    """(component, value, status) for each value that does not come from the manufacturer."""
    return [
        (c.id, name, record.status)
        for c in components
        for name, record in c.record.values.items()
        if not record.status.is_firm
    ]
