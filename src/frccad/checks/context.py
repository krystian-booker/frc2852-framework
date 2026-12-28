"""What a check can see: the design, the poses to examine, and the team, season and catalog behind it."""

from __future__ import annotations

from collections.abc import Iterable, Iterator, Mapping
from functools import cached_property
from typing import Any

from frccad.core.assembly import Assembly, AssemblyError, Placed


class Context:
    """Passed to every check. Loop over parts with :meth:`examine`, so the report can say how many it saw."""

    def __init__(
        self,
        assembly: Assembly,
        *,
        team: Any = None,
        season: Any = None,
        poses: Mapping[str, Mapping[str, float]] | None = None,
        options: Mapping[str, Any] | None = None,
    ) -> None:
        self.assembly = assembly
        self.subject = assembly.name
        self.team = team
        self.season = season
        self.poses: dict[str, dict[str, float]] = {"home": assembly.pose()}
        if "home" in {*assembly.configurations, *(poses or {})}:
            raise AssemblyError(
                '"home" is every joint at its own home; give this pose another name, or set Joint(home=...)'
            )
        self.poses |= {name: assembly.pose(name) for name in assembly.configurations}
        self.poses |= {name: assembly.pose(values) for name, values in (poses or {}).items()}
        self.options = dict(options or {})
        self.examined = 0

    @cached_property
    def parts(self) -> list[Placed]:
        """Every part, with the joints at home."""
        return self.assembly.parts()

    def start_counting(self) -> None:
        self.examined = 0

    def examine[T](self, items: Iterable[T]) -> Iterator[T]:
        """Yield each item and count it as examined."""
        for item in items:
            self.examined += 1
            yield item
