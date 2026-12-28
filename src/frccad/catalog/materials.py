"""Material properties, read from the catalog so that each one has a source."""

from __future__ import annotations

from functools import cache

from frccad.catalog.registry import Component, catalog
from frccad.values import Sourced


@cache
def _by_name() -> dict[str, Component]:
    out: dict[str, Component] = {}
    for c in catalog().values():
        if c.category in ("material", "sheet"):
            for name in (c.id, c.id.partition(".")[2], c.name, *(c.text("aliases") or "").split("|")):
                if name.strip():
                    out[name.strip().lower()] = c
    return out


def material(name: str) -> Component | None:
    """The catalog entry for a material name such as ``"6061-T6"``, or None when it is not listed."""
    return _by_name().get(name.lower())


def property_of(name: str, value: str) -> Sourced:
    found = material(name)
    return (
        Sourced.unknown(f"material {name!r} is not in the catalog") if found is None else found.value(value)
    )


def density(name: str) -> Sourced:
    """Density in kg/m^3."""
    return property_of(name, "density")
