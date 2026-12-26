"""Hex and round bore bearings and bushings, flanged or not.

A flanged bearing pushed into a hole in a plate, then a shaft through it::

    bearing = Bearing(component_id="rev.bearing", part_number="REV-21-1915-PK4")
    plate.drill("top", 0, 0, bearing.housing_hole(), reason="bearing")
    b = a.add(bearing, "bearing")
    a.mount(b["mount"], a.nodes["plate"]["top"])      # flange on the plate, body in the hole
    a.on_shaft(shaft["axis"], b["bore"], at=-20)

The bearing lies along +Z from z=0. A flange is at the far end, so its ``mount`` face looks back towards z=0
and the body sits in the hole. ``seat`` is the outside that the housing holds.

For a shaft that turns, put the Joint on the join between the shaft and its first bearing. Join the second
bearing as a claim, and join arms and sprockets to the shaft with no joint of their own.
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass
from typing import TYPE_CHECKING, Any

from frccad.catalog.registry import CatalogError
from frccad.core.frames import Frame
from frccad.core.interfaces import Face, Hole, Interface, Profile, Shaft
from frccad.parts.collars import (
    HALF_HEX,
    SIZE_TOLERANCE,
    BoreSize,
    CatalogRow,
    bore_interface,
    bored,
    disc,
    read_bore,
    ring_faces,
    row_number,
    same_bore,
)
from frccad.units import inch, to_inch
from frccad.values import Sourced

if TYPE_CHECKING:
    from build123d.topology import Compound, Solid

    Body = Solid | Compound


@dataclass(eq=False, kw_only=True)
class Bearing(CatalogRow):
    """A ball bearing, needle bearing or bushing.

    Choose it by ``part_number``, or by ``bore``, ``outside_diameter`` and ``flanged``. Some catalog rows
    list several outside diameters, so give the one you want. Raises ``MissingDataError`` when its width is
    asked for and no supplier publishes it. When the catalog does not say whether there is a flange, it is
    drawn without one, and :meth:`guesses` says so.
    """

    bore: str | None = None
    outside_diameter: float | None = None
    flanged: bool | None = None

    def _matches(self, row: Mapping[str, Any]) -> bool:
        if self.bore is not None and not self._has_bore(row, self.bore):
            return False
        if self.outside_diameter is not None and not any(
            abs(d - self.outside_diameter) <= SIZE_TOLERANCE for d in self._diameters(row)
        ):
            return False
        return self.flanged is None or self.flanged in (self._flanges(row) or {True, False})

    def _choices(self, row: Mapping[str, Any]) -> dict[str, Any]:
        return {
            "bore": row.get("bore"),
            "outside_diameter": [round(d, 3) for d in self._diameters(row)],
            "flanged": sorted(self._flanges(row)),
        }

    def _has_bore(self, row: Mapping[str, Any], wanted: str) -> bool:
        stated = row.get("bore") or self.component.text("bore")
        if stated is not None:
            return same_bore(stated, wanted)
        inner, want = row_number(self.component, row, "inner_diameter").value, read_bore(wanted)
        return (
            inner is not None and want.profile is Profile.ROUND and abs(inner - want.size) <= SIZE_TOLERANCE
        )

    def _flanges(self, row: Mapping[str, Any]) -> set[bool]:
        """Whether a row is sold with a flange, without one, or both. Empty when the catalog does not say."""
        kind = str(row.get("type") or self.component.text("type") or "")
        if kind:
            return {True, False} if "or flanged" in kind else {"flanged" in kind}
        return {True} if row_number(self.component, row, "flange_od").known else set()

    def _diameters(self, row: Mapping[str, Any]) -> list[float]:
        single = row_number(self.component, row, "outer_diameter").value
        out = [] if single is None else [single]
        out += [float(d) for d in row.get("outer_diameters_mm", ())]
        return out + [inch(d) for d in row.get("outer_diameters_in", ())]

    def _fill(self) -> None:
        self.bore = self._row.get("bore") or self.component.text("bore")
        choices = self._diameters(self._row)
        if self.outside_diameter is None:
            if len(choices) != 1:
                raise CatalogError(f"{self.label}: give outside_diameter, one of {_list(choices)}")
            self.outside_diameter = choices[0]
        else:
            self.outside_diameter = min(choices, key=lambda d: abs(d - (self.outside_diameter or 0)))
        if self.flanged is None:
            flange = self._flanges(self._row)
            if len(flange) == 2:
                raise CatalogError(
                    f"{self.label} is sold with and without a flange: give flanged=True or False"
                )
            self.flanged = True in flange

    # Sizes ----------------------------------------------------------------------------------------------

    @property
    def od(self) -> float:
        assert self.outside_diameter is not None  # set by _fill
        return self.outside_diameter

    @property
    def bore_size(self) -> BoreSize:
        inner = self.number("inner_diameter")
        if inner.value is not None:
            return BoreSize(Profile.ROUND, inner.value)
        return read_bore(str(self.bore or "unknown"))

    @property
    def width(self) -> float:
        return self.dim("width")

    @property
    def _flange(self) -> tuple[float, float]:
        """(diameter, thickness) of the flange, with an estimate where the catalog has none."""
        thickness = self.number("flange_thickness").value
        diameter = self.number("flange_od").value
        return diameter or 1.09 * self.od, thickness or 0.2 * self.width

    def guesses(self) -> list[str]:
        out = []
        if not self._flanges(self._row):
            shown = "with one" if self.flanged else "without one"
            out.append(f"flange: the catalog does not say whether it has one, and it is drawn {shown}")
        if self.flanged and not self.number("flange_od").known:
            out.append("flange diameter: taken as 9 % over the outside diameter, as on REV-21-1915")
        if self.flanged and not self.number("flange_thickness").known:
            out.append("flange thickness: taken as a fifth of the width, as on REV-21-1915")
        return out

    def housing_hole(self) -> Hole:
        """The hole for the plate or tube that holds it, at the bearing's nominal outside diameter.

        No supplier says how much tighter or looser to make it. Test the fit on scrap first.
        """
        return Hole(self.od)

    def dynamic_load(self) -> Sourced:
        """Basic dynamic radial load rating in newtons. REV and WCP publish none."""
        return self.number("dynamic_radial_load")

    def static_load(self) -> Sourced:
        return self.number("static_radial_load")

    def maximum_speed(self) -> Sourced:
        return self.number("maximum_speed")

    # Part -----------------------------------------------------------------------------------------------

    @property
    def description(self) -> str:
        if self.name:
            return self.name
        kind = "flanged bearing" if self.flanged else "bearing"
        if "bushing" in str(self.bore):
            kind = "bushing"
        bore = self.bore or f"{to_inch(self.bore_size.size):g} in"
        return f"{bore} bore {kind}, {to_inch(self.od):.3f} in OD"

    def interfaces(self) -> Mapping[str, Interface]:
        width = self.width
        seat = width
        out = {}
        if self.flanged:
            diameter, thickness = self._flange
            seat = width - thickness
            face = Face(diameter, diameter)
            out["mount"] = Interface("mount", Frame.looking((0, 0, seat), "-Z"), face, "flange underside")
        out["bore"] = bore_interface(self.bore_size, width, drives=False)
        out["seat"] = Interface("seat", Frame.identity(), Shaft(Profile.ROUND, self.od, seat))
        return out | ring_faces(self.od, width)

    def model(self) -> Body:
        body = disc(self.od, 0, self.width)
        if self.flanged:
            diameter, thickness = self._flange
            body += disc(diameter, self.width - thickness, self.width)
        return bored(body, self.bore_size, self.width)


def _list(values: list[float]) -> str:
    return ", ".join(f"{v:.3f} mm" for v in values) or "none listed"


def half_hex_bearing(name: str = "") -> Bearing:
    """The usual FRC bearing: 1/2 in hex bore, 1.125 in outside diameter, flanged (REV-21-1915)."""
    return Bearing(
        component_id="rev.bearing", bore=HALF_HEX, outside_diameter=inch(1.125), flanged=True, name=name
    )
