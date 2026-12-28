"""Timing belt pulleys: HTD 5M, GT2 3M and REV's RT25.

::

    small = Pulley(component_id="wcp.htd-5m-pulley", teeth=24, bore="8 mm SplineXS", belt_width=15)
    other = Pulley(component_id="rev.rt25-pulley", part_number="REV-21-2201")      # the same, by number
    p1 = a.add(small, "motor_pulley")
    a.on_shaft(p1["bore"], motor["output"], at=12)
    belt_around(a, "wcp.htd-5m-belt-15mm", teeth=90, on=[p1, p2])      # see frccad.parts.belts

The pulley lies along +Z from z=0. Teeth are drawn as a plain cylinder of the right outside diameter; the
flanges are real. ``pitch`` is the belt's line round the teeth: a cylinder of the pitch diameter, as long as
the space between the flanges.
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass
from statistics import mean
from typing import TYPE_CHECKING, Any

from frccad.calc.transmission import GT2_3M, HTD_5M, RATING_TABLES, RT25, pulley_pitch_diameter
from frccad.catalog.registry import CatalogError, Component, catalog, of_category
from frccad.core.frames import Frame
from frccad.core.interfaces import Interface, Profile, Shaft
from frccad.parts.collars import (
    CENTER_GUESS,
    HUB_GUESS,
    ToothedWheel,
    bore_interface,
    bored,
    disc,
    ring_faces,
    row_number,
)
from frccad.values import Sourced

if TYPE_CHECKING:
    from build123d.topology import Compound, Solid

    Body = Solid | Compound


def belt_profile(owner: Component) -> str:
    """The tooth shape of a belt or pulley: ``"HTD 5M"``, ``"GT2 3M"`` or ``"RT25"``.

    Shapes do not mix, even at the same pitch.
    """
    stated = owner.text("tooth_profile")
    if stated:
        return stated
    for mark, profile in (("htd-5m", HTD_5M), ("gt2-3mm", GT2_3M), ("rt25", RT25)):
        if mark in owner.id:
            return profile
    raise CatalogError(f"{owner.id}: add a tooth_profile value to the catalog; its id does not say")


def profile_number(owner: Component, name: str) -> Sourced:
    """A dimension of a belt shape, such as ``pitch_line_offset``, from the part or its Gates table."""
    own = owner.value(name)
    table = catalog().get(RATING_TABLES.get(belt_profile(owner), ""))
    return own if own.known or table is None else table.value(name)


@dataclass(eq=False, kw_only=True)
class Pulley(ToothedWheel):
    """A timing pulley. Give ``belt_width`` (mm) when a size is sold for more than one width of belt."""

    belt_width: float | None = None

    def _matches(self, row: Mapping[str, Any]) -> bool:
        if row.get("kind") and "pulley" not in str(row["kind"]).lower():
            return False
        if not super()._matches(row):
            return False
        if self.belt_width is None:
            return True
        if row.get("pulley_width_mm") is not None:
            return takes_belt(row, self.belt_width)
        return self.belt_width in _belt_widths(row) or not _belt_widths(row)

    def _choices(self, row: Mapping[str, Any]) -> dict[str, Any]:
        widths = _belt_widths(row) or [w for w in _widths_sold(self.profile) if takes_belt(row, w)]
        return {**super()._choices(row), "belt_width": widths}

    def _fill(self) -> None:
        super()._fill()
        if self.belt_width is None:
            widths = _belt_widths(self._row)
            if len(widths) != 1:
                sold = " or ".join(f"{w:g}" for w in widths) or "not stated in the catalog"
                raise CatalogError(f"{self.label}: give belt_width in mm ({sold})")
            self.belt_width = widths[0]
        self.belt_width = float(self.belt_width)

    # Sizes ----------------------------------------------------------------------------------------------

    @property
    def profile(self) -> str:
        """The belt it takes: ``"HTD 5M"``, ``"GT2 3M"`` or ``"RT25"``."""
        return belt_profile(self.component)

    @property
    def pitch(self) -> float:
        return self.component.get("pitch")

    @property
    def pitch_diameter(self) -> float:
        return pulley_pitch_diameter(self.count, self.pitch)

    @property
    def _belt_width(self) -> float:
        assert self.belt_width is not None  # set by _fill
        return self.belt_width

    def _sizes(self) -> tuple[dict[str, float], list[str]]:
        """Every length the shape needs, and a line for each one that is a guess."""
        guesses: list[str] = []
        pd = self.pitch_diameter

        def pick(known: float | None, guess: float, why: str) -> float:
            if known is None:
                guesses.append(why)
            return guess if known is None else known

        offset = profile_number(self.component, "pitch_line_offset").value
        measured = self.number("tooth_od").value
        over_teeth = pick(
            pd - 2 * offset if measured is None and offset is not None else measured,
            pd - 0.2 * self.pitch,
            "diameter over the teeth: taken as the pitch diameter less a fifth of the pitch",
        )
        rise = _beside(
            self.component, "flange_od", lambda row: pulley_pitch_diameter(row["teeth"], self.pitch)
        )
        flange = pick(
            self.number("flange_od").value,
            pd + (rise if rise is not None else 0.8 * self.pitch),
            "flange diameter: scaled from other sizes of this pulley"
            if rise is not None
            else "flange diameter: taken as the pitch diameter plus 0.8 of the pitch",
        )
        extra = _beside(self.component, "overall_width", lambda row: row.get("belt_width_mm"))
        groove = pick(
            self.number("width_between_flanges").value or self.number("pulley_width").value,
            self._belt_width + 1.5,
            "space between the flanges: taken as the belt width plus 1.5 mm, as Gates advises for 5 mm pitch",
        )
        overall = pick(
            self.number("overall_width").value,
            max(self._belt_width + (extra if extra is not None else 6.0), groove + 2 * FLANGE),
            "overall width: belt width plus the same margin as other sizes of this pulley"
            if extra is not None
            else "overall width: taken as the belt width plus 6 mm",
        )
        if not _belt_widths(self._row):
            guesses.append(
                f"belt width: the catalog does not say this pulley takes a {self._belt_width:g} mm belt"
            )
        if not self._centered():
            guesses.append(CENTER_GUESS)
        hub, guessed = self._hub_diameter()
        if guessed and hub > over_teeth:
            hub = over_teeth  # a hub this large is hidden inside the teeth
        elif guessed and overall > groove + 2 * FLANGE + 0.1:
            guesses.append(HUB_GUESS)
        out = {"over_teeth": over_teeth, "flange": flange, "overall": overall, "groove": groove, "hub": hub}
        return out, guesses

    def guesses(self) -> list[str]:
        return self._sizes()[1]

    @property
    def outside_diameter(self) -> float:
        return self._sizes()[0]["over_teeth"]

    @property
    def flange_diameter(self) -> float:
        return self._sizes()[0]["flange"]

    @property
    def length(self) -> float:
        """How much shaft it takes up."""
        return self._sizes()[0]["overall"]

    @property
    def groove(self) -> float:
        """Space between the flanges. The belt is free to wander by the difference to its own width."""
        return self._sizes()[0]["groove"]

    @property
    def clearance_diameter(self) -> float:
        belt = profile_number(self.component, "diameter_over_belt").value
        over_belt = self.outside_diameter + (belt if belt is not None else 0.8 * self.pitch)
        return max(self.flange_diameter, over_belt)

    # Part -----------------------------------------------------------------------------------------------

    @property
    def description(self) -> str:
        what = f"{self.count}T {self.profile} pulley, {self.bore}, {self._belt_width:g} mm belt"
        return self.name or f"{what}{self._unnumbered}"

    def interfaces(self) -> Mapping[str, Interface]:
        s = self._sizes()[0]
        line = Frame.at(z=(s["overall"] - s["groove"]) / 2)
        pitch = Shaft(Profile.ROUND, self.pitch_diameter, s["groove"], self.profile)
        return {
            "bore": bore_interface(self.bore_size, s["overall"], drives=self.grips),
            "pitch": Interface("pitch", line, pitch, "where the belt runs"),
            **ring_faces(s["hub"], s["overall"]),
        }

    def model(self) -> Body:
        s = self._sizes()[0]
        low = (s["overall"] - s["groove"]) / 2
        high = low + s["groove"]
        body = disc(s["hub"], 0, s["overall"]) + disc(s["over_teeth"], low, high)
        for a, b in ((max(0, low - FLANGE), low), (high, min(s["overall"], high + FLANGE))):
            if b - a > 1e-6:
                body += disc(s["flange"], a, b)
        return bored(body, self.bore_size, s["overall"])


FLANGE = 1.0  # mm: thickness of a pressed-on flange, as measured on the CAD of REV-21-2201


def _belt_widths(row: Mapping[str, Any]) -> list[float]:
    """The belt widths a row says it takes."""
    one = row.get("belt_width_mm")
    return [float(w) for w in row.get("belt_widths_mm") or ([] if one is None else [one])]


def takes_belt(row: Mapping[str, Any], width: float) -> bool:
    """Whether a row takes a belt this wide. Some rows give only the width of the teeth."""
    across = row.get("pulley_width_mm")
    return width in _belt_widths(row) or (across is not None and 0.7 * across <= width <= across)


def _widths_sold(profile: str) -> list[float]:
    """Every width that a belt of this tooth shape is sold in."""
    names = ("htd-5m", "gt2-3mm", "rt25")
    belts = [c for c in of_category("belt") if any(n in c.id for n in names) and belt_profile(c) == profile]
    return sorted({w for c in belts if (w := c.value("width").value) is not None})


def _beside(owner: Component, name: str, base: Any) -> float | None:
    """How much ``name`` exceeds ``base(row)`` on average, over the sizes that give both."""
    found = []
    for row in owner.record.options:
        value, under = row_number(owner, row, name).value, base(row)
        if value is not None and under is not None:
            found.append(value - under)
    return mean(found) if found else None
