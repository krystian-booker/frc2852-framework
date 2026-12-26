"""Thin sheet that is cut and drilled flat, and that its screws then hold in a curve. No machine bends it.

    hood = CurvedSheet(stretches=(70, Bend(110, 40), 34), rows=(14, 157), width=160, thickness=inch(1 / 16))
    hood.drill("hollow2", 0, 45, 5)  # at the second row, 45 mm from the middle of the sheet
    hood.as_cut()                    # the flat plate to make, with that hole 157 mm from its start end

**What stays the same when it curves.** The hollow side gets shorter, the back gets longer, and the middle of
the thickness keeps its length. So a bend of radius ``r`` on the hollow side takes ``angle x (r + t / 2)`` of
flat sheet. This holds for sheet that springs back when it is let go. Metal that a brake has bent for good is
different.

How round a real sheet is between two rows of screws is not calculated.
"""

from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass, replace
from functools import cached_property
from typing import TYPE_CHECKING, Any

from frccad.catalog.registry import component
from frccad.core.features import MadePart, Process
from frccad.core.frames import Frame
from frccad.core.interfaces import Face, Interface
from frccad.core.part import LOD
from frccad.parts.stock import Plate, drill_all
from frccad.units import format_length
from frccad.values import MissingDataError

if TYPE_CHECKING:
    from build123d.topology import Compound, Solid

    Body = Solid | Compound


class TooTightError(ValueError):
    """The sheet would crack, at once or some weeks later."""


def tightest_curve(thickness: float, material: str = "polycarbonate") -> float:
    """The smallest radius that a sheet may be held in without heat, from a sheet supplier's guide."""
    if material != "polycarbonate":
        raise MissingDataError(f"how tight a curve {material} sheet may be held in", "curved sheet")
    return thickness * component("plaskolite.tuffak-gp-polycarbonate").get("cold_curve_radius_min")


@dataclass(frozen=True, slots=True)
class Bend:
    """A round stretch of a sheet: its radius on the hollow side, in mm, and the degrees it turns."""

    radius: float
    angle: float


@dataclass(eq=False, kw_only=True)
class FlatSheet(Plate):
    """A curved sheet as it lies on the bench. ``top`` is the side that will be hollow, and X=0 its start."""

    radius: float  # of the tightest curve that its screws will hold it in

    @property
    def how_it_curves(self) -> str:
        """For a drawing of a flat sheet whose picture in the robot is curved."""
        return (
            "Do not bend or heat it. Its screws hold it in a curve, with TOP on the inside. The tightest "
            f"radius is {format_length(self.radius)}."
        )


@dataclass(eq=False, kw_only=True)
class CurvedSheet(MadePart):
    """A rectangle of sheet that turns one way only, as a row of ``stretches``: straight lengths and bends.

    ``rows`` are the places where it lies on something, in mm from the start of the **flat** sheet. There it
    is flat for ``flat`` mm each side. Each row has two faces: ``hollow1`` looks into the curve, and ``back1``
    away from it. On them X=0 is the row, and Y=0 the middle of the sheet's ``width``. A row on a bend is
    drawn flat there, with a small step at each end.

    The middle of the sheet's length is at the origin. The sheet runs along +Y there, with its hollow side
    towards -X, and its width is along Z. **Make it from** :meth:`as_cut`.
    """

    stretches: tuple[float | Bend, ...]
    rows: tuple[float, ...]
    width: float
    thickness: float
    flat: float = 10.0  # a washer and a little more
    material: str = "polycarbonate"

    def __post_init__(self) -> None:
        bends = [s for s in self.stretches if isinstance(s, Bend)]
        sizes = [s.radius for s in bends] + [s.angle for s in bends]
        sizes += [s for s in self.stretches if not isinstance(s, Bend)]
        if not bends or min(self.width, self.thickness, self.flat, *sizes) <= 0:
            raise ValueError("a curved sheet needs a bend, and every size of it must be more than zero")
        if any(not self.flat - 1e-6 <= r <= self.length - self.flat + 1e-6 for r in self.rows):
            raise ValueError(f"every row must be {self.flat:.1f} mm or more from the ends of the sheet")
        least = tightest_curve(self.thickness, self.material)
        if self.radius < least:
            raise TooTightError(
                f"{self.thickness:.2f} mm {self.material} may be curved to a {least:.0f} mm radius without "
                f"heat, and {self.name or 'this sheet'} has {self.radius:.0f} mm: use a thinner sheet or a "
                "wider curve"
            )

    @property
    def description(self) -> str:
        return self.name or f"Curved {self.material} sheet, {self.length:.0f} x {self.width:.0f} mm flat"

    @property
    def radius(self) -> float:
        """Of its tightest bend, on the hollow side."""
        return min(s.radius for s in self.stretches if isinstance(s, Bend))

    def _uses(self, stretch: float | Bend) -> float:
        """How much flat sheet a stretch takes, at the middle of the thickness."""
        if isinstance(stretch, Bend):
            return math.radians(stretch.angle) * (stretch.radius + self.thickness / 2)
        return stretch

    @property
    def length(self) -> float:
        """Of the flat sheet, along the curve."""
        return sum(self._uses(s) for s in self.stretches)

    def _from_start(self, along: float) -> Frame:
        """The hollow side at a distance along the flat sheet: X goes on along it, Y points into the curve."""
        at = Frame.identity()
        for s in self.stretches:
            here = min(along, self._uses(s))
            if isinstance(s, Bend):
                turn = s.angle * here / self._uses(s)
                at = at.shifted(y=s.radius).turned(turn).shifted(y=-s.radius)
            else:
                at = at.shifted(x=here)
            along -= here
            if along <= 0:
                break
        return at

    @cached_property
    def _start(self) -> Frame:
        """The start of the sheet, when the middle of its length is at the origin and runs along +Y."""
        return Frame.identity().turned(90) @ self._from_start(self.length / 2).inverse()

    def at(self, along: float) -> Frame:
        """Where a point of the flat sheet ends up: on the hollow side, X along the sheet and Z out of it."""
        here = self._start @ self._from_start(along)
        return Frame.looking(here.origin, here.y_axis, here.x_axis)

    def faces(self) -> Mapping[str, Frame]:
        out = {}
        for i, row in enumerate(self.rows, 1):
            out[f"hollow{i}"] = self.at(row)
            out[f"back{i}"] = self.at(row).shifted(z=-self.thickness).flipped()
        return out

    def interfaces(self) -> Mapping[str, Interface]:
        """Every face, and ``edge``: the corner where the sheet starts, on its -Z edge, with X along it."""
        out = {n: Interface(n, f, Face(2 * self.flat, self.width)) for n, f in self.faces().items()}
        corner = self._start.shifted(z=-self.width / 2)
        out["edge"] = Interface("edge", Frame.looking(corner.origin, "-Z", corner.x_axis), Face())
        return out

    def stock(self) -> dict[str, str | float]:
        return self.as_cut().stock()

    def processes(self) -> set[Process]:
        return self.as_cut().processes()

    def as_cut(self) -> FlatSheet:
        """The flat plate to saw and drill. A hole keeps its distance from the row that it was drilled at.

        A hole beside its row, where the sheet has already left the flat of the row, has no known place.
        """
        half, holes = self.width / 2, []
        for h in self.holes:
            side = "hollow" if h.face.startswith("hollow") else "back"
            row = self.rows[int(h.face.removeprefix(side)) - 1]
            off = self.at(row + h.x).distance_to(self.at(row).shifted(x=h.x))
            if abs(h.x) > self.flat + 1e-6 and off > 0.1:  # mm: far less than a drill guide can hold
                raise MissingDataError(
                    f"where the hole {h.x:g} mm beside row {h.face} is on the flat sheet (put a row there)",
                    self.description,
                )
            holes.append(replace(h, face="top" if side == "hollow" else "bottom", x=round(row + h.x, 6)))
        return FlatSheet(
            thickness=self.thickness, material=self.material, name=self.description, part_id=self.part_id,
            outline=((0, -half), (self.length, -half), (self.length, half), (0, half)), holes=holes,
            radius=self.radius,
        )  # fmt: skip

    def mirror_image(self) -> CurvedSheet:
        """The other hand: the same sheet from its other end."""
        last, total = len(self.rows) + 1, self.length
        holes = []
        for h in self.holes:
            side = h.face.rstrip("0123456789")
            holes.append(replace(h, face=f"{side}{last - int(h.face.removeprefix(side))}", x=0.0 - h.x))
        return replace(
            self, stretches=self.stretches[::-1], rows=tuple(total - r for r in reversed(self.rows)),
            holes=holes, name=f"{self.description} (mirrored)",
            part_id=f"{self.part_id}-M" if self.part_id else "",
        )  # fmt: skip

    def build(self, lod: LOD) -> Body:
        from build123d import Align, Box, Line, Pos, ThreePointArc, extrude, make_face

        ends = [0.0]
        for s in self.stretches:
            ends.append(ends[-1] + self._uses(s))

        def spot(along: float, deep: float) -> tuple[float, float]:
            x, y, _ = self.at(along).point((0, 0, -deep))
            return x, y

        edges: list[Any] = [Line(spot(e, 0), spot(e, self.thickness)) for e in (0.0, self.length)]
        for s, low, high in zip(self.stretches, ends, ends[1:], strict=False):
            for deep in (0.0, self.thickness):
                a, middle, b = (spot(x, deep) for x in (low, (low + high) / 2, high))
                edges.append(ThreePointArc(a, middle, b) if isinstance(s, Bend) else Line(a, b))
        body: Any = Pos(0, 0, -self.width / 2) * extrude(make_face(edges), self.width)
        for i, row in enumerate(self.rows, 1):
            on_bend = any(
                isinstance(s, Bend) and row + self.flat > low + 1e-6 and row - self.flat < high - 1e-6
                for s, low, high in zip(self.stretches, ends, ends[1:], strict=False)
            )
            if on_bend:  # flat where it lies on something
                seat, box = (
                    self.faces()[f"hollow{i}"].to_location(),
                    (2 * self.flat, self.width, self.thickness),
                )
                body -= Box(*box, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(seat)
                body += Box(*box, align=(Align.CENTER, Align.CENTER, Align.MAX)).moved(seat)
        depth = {"wall": self.thickness, "all": self.thickness}
        return drill_all(body, self.faces(), self.holes, dict.fromkeys(self.faces(), depth))
