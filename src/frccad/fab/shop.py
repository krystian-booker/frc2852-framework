"""How a part is measured and named in the shop: datum edges, hole labels and drill bushings.

Everything the shop reads (drawings, templates, guides, job cards) gets its hole labels and distances
here, so hole "A3" is the same hole on every sheet and on the printed guide::

    for row in hole_table(tube):
        print(row.tag, row.face, row.from_end, row.from_edge, row.drill)
"""

from __future__ import annotations

import re
from collections.abc import Mapping
from dataclasses import dataclass, replace
from functools import cache
from typing import TYPE_CHECKING, Any, ClassVar

from frccad.catalog.registry import component
from frccad.checks.manufacturing import (
    LARGE_HOLE,
    SAME_DRILL,
    Circle,
    DrillSize,
    drill_for,
    face_outline,
)
from frccad.core.features import DrilledHole, MadePart, Process
from frccad.core.frames import Frame
from frccad.core.interfaces import Bore, Interface, Profile, Shaft
from frccad.parts.bought import BoughtPart
from frccad.units import inch
from frccad.values import MissingDataError

if TYPE_CHECKING:
    from build123d.topology import Compound, Solid

    Body = Solid | Compound

BUSHINGS = "mcmaster.press-fit-drill-bushing"
# The three pocket sizes and the one length that docs/research/09 section 4.1 recommends keeping in stock.
STOCKED_OD_IN = (0.3125, 0.375, 0.5)
STOCKED_LENGTH_IN = 0.5


class FabError(ValueError):
    """A guide, template or sheet cannot be made for this part. The message says what to do instead."""


class HolesTooCloseError(FabError):
    """Two holes leave no room for two bushings. ``tag`` is the hole to leave out of the guide."""

    def __init__(self, first: str, tag: str, distance: float) -> None:
        self.tag = tag
        super().__init__(
            f"holes {first} and {tag} are {distance:.1f} mm apart, too close for two bushings; space them "
            f"further apart, or drill {tag} from a paper template and call drill_guides with skip=[{tag!r}]"
        )


def stamp(part: MadePart) -> str:
    """The six characters that tie a printed guide or a sheet to one exact version of a part."""
    return part.key[:6].upper()


# Datums and hole labels -------------------------------------------------------------------------------


@dataclass(frozen=True, slots=True)
class Datum:
    """The two edges that a face is measured from.

    ``x0`` is the datum end, and ``y0`` the datum edge, in the face's own X and Y. ``side`` is +1 when the
    part lies on the +Y side of the datum edge.
    """

    end: str
    edge: str
    x0: float
    y0: float
    side: int

    def measure(self, x: float, y: float) -> tuple[float, float]:
        """Distances from the datum end and from the datum edge, both positive on the part."""
        return x - self.x0, self.side * (y - self.y0)


def datum(part: MadePart, face: str) -> Datum:
    """Where to measure a face from.

    Tubes use the start end, and the ``right`` or ``bottom`` face beside the drilled one. The same corner
    of the tube serves all four faces, so holes drilled from opposite sides still meet. Plates use the
    lowest X and lowest Y edges of the ``top`` face.
    """
    faces = part.faces()
    if face not in faces:
        raise KeyError(f"{part.description} has no face {face!r}; it has: {', '.join(faces)}")
    form = part.stock().get("form")
    if form == "rectangular tube":
        edge = "right" if face in {"top", "bottom"} else "bottom"
        half = float(part.stock()["width" if face in {"top", "bottom"} else "height"]) / 2
        towards = sum(a * b for a, b in zip(faces[edge].z_axis, faces[face].y_axis, strict=True))
        side = -1 if towards > 0 else 1
        return Datum("start", edge, 0.0, -side * half, side)
    if form == "sheet":
        xs, ys = zip(*outline_corners(part, face), strict=True)
        side = 1 if face == "top" else -1
        return Datum("left edge", "lower edge", min(xs), min(ys) if side > 0 else max(ys), side)
    return Datum("start", "centreline", 0.0, 0.0, 1)


def outline_corners(part: MadePart, face: str) -> list[tuple[float, float]]:
    """The end points of every straight edge of a face."""
    return [p for e in face_outline(part, face) if not isinstance(e, Circle) for p in (e.a, e.b)]


@dataclass(frozen=True, slots=True)
class HoleRow:
    """One line of the hole table. Distances are from the datum end and the datum edge."""

    tag: str  # "A3": the letter is the hole size, the number counts along the part
    face: str
    from_end: float
    from_edge: float
    edge: str
    drill: DrillSize
    hole: DrilledHole
    hollow: bool = False

    def is_for(self, part: MadePart, hole: DrilledHole) -> bool:
        """Whether this line is that hole of the part."""
        return self.hole == _seen_from_top(part, hole)

    @property
    def action(self) -> str:
        """What to do, in the words a student sees."""
        h = self.hole.hole
        if h.thread:
            out = f"drill {self.drill}, tap {h.thread}"
        elif h.diameter > LARGE_HOLE:
            out = f"step drill or hole saw to {self.drill.name}"
        else:
            out = f"drill {self.drill}"
        if h.depth is not None:
            return f"{out}, {h.depth:.1f} mm deep"
        if self.hollow:
            return f"{out}, {'both walls' if self.hole.through == 'all' else 'this wall only'}"
        return f"{out}, through"


def _seen_from_top(part: MadePart, h: DrilledHole) -> DrilledHole:
    """A hole right through a plate is marked and drilled from the top, whichever face it was drawn on."""
    if part.stock().get("form") == "sheet" and h.face == "bottom" and h.hole.depth is None:
        return replace(h, face="top", y=-h.y)
    return h


def hole_table(part: MadePart) -> list[HoleRow]:
    """Every drilled hole with its label, in the order it is marked out."""
    order = list(part.faces())
    holes = [_seen_from_top(part, h) for h in part.holes]
    holes.sort(key=lambda h: (order.index(h.face), round(h.x, 2), round(h.y, 2)))
    letters: dict[tuple[float, str | None, float | None], str] = {}
    counts: dict[str, int] = {}
    out = []
    hollow = part.stock().get("form") == "rectangular tube"
    for h in holes:
        kind = (round(h.hole.diameter, 2), h.hole.thread, h.hole.depth)
        letter = letters.setdefault(kind, _letter(len(letters)))
        counts[letter] = counts.get(letter, 0) + 1
        d = datum(part, h.face)
        along, across = d.measure(h.x, h.y)
        tag = f"{letter}{counts[letter]}"
        out.append(HoleRow(tag, h.face, along, across, d.edge, drill_for(h.hole.diameter), h, hollow))
    return out


def _letter(n: int) -> str:
    usable = "ABCDEFGHJKLMNPQRSTUVWXYZ"  # no I or O, which read as 1 and 0
    return usable[n] if n < len(usable) else usable[n // len(usable) - 1] + usable[n % len(usable)]


# Drill bushings ---------------------------------------------------------------------------------------


@cache
def _oversize() -> dict[float, float]:
    """Largest bushing body size above nominal, in mm, by nominal OD in inches.

    The catalog keeps the maker's text, such as ``+.0013/+.0016``.
    """
    values = component(BUSHINGS)
    out = {}
    for name, sizes in (("od_oversize_small", (0.25, 0.3125, 0.375)), ("od_oversize_half", (0.5,))):
        numbers = [float(n) for n in re.findall(r"\d*\.\d+", values.text(name) or "")]
        if numbers:
            out |= dict.fromkeys(sizes, inch(max(numbers)))
    return out


@dataclass(eq=False, kw_only=True)
class DrillBushing(BoughtPart):
    """A hardened steel sleeve that guides the drill. Z runs down its axis from the top face."""

    component_id: str = BUSHINGS
    material: ClassVar[str] = "steel"

    @property
    def bore(self) -> float:
        return inch(self.option["bore_in"])

    @property
    def length(self) -> float:
        """Length of the body that sits in the pocket, below the head if there is one."""
        return inch(self.option["length_in"])

    @property
    def body(self) -> float:
        """Largest body diameter. Bushings are ground oversize for a press fit."""
        nominal = float(self.option["od_nominal_in"])
        extra = _oversize().get(nominal)
        if extra is None:
            raise MissingDataError(f"the ground size of a {nominal:g} in bushing", self.component_id)
        return inch(nominal) + extra

    @property
    def head(self) -> tuple[float, float] | None:
        """(diameter, height) of the head, or None for a headless bushing."""
        o = self.option
        return (inch(o["head_dia_in"]), inch(o["head_height_in"])) if "head_dia_in" in o else None

    @property
    def description(self) -> str:
        return (
            f"{self.option['drill']} drill bushing, {self.option['od']} OD x {self.option['length_in']:g} in"
        )

    def interfaces(self) -> Mapping[str, Interface]:
        top = Frame.identity()
        return {
            "body": Interface("body", top, Shaft(Profile.ROUND, self.body, self.length)),
            "bore": Interface("bore", top, Bore(Profile.ROUND, self.bore, self.length)),
        }

    def model(self) -> Body:
        from build123d import Cylinder, Pos

        tall = self.head[1] if self.head else 0.0
        out: Any = Pos(0, 0, self.length / 2) * Cylinder(self.body / 2, self.length)
        if self.head:
            out += Pos(0, 0, -tall / 2) * Cylinder(self.head[0] / 2, tall)
        return out - Pos(0, 0, self.length / 2) * Cylinder(self.bore / 2, 3 * (self.length + tall))


def bushing_choices(diameter: float) -> list[DrillBushing]:
    """Bushings whose bore is this drill size, best first.

    Best means the pocket sizes and the length the team keeps in stock, then the smaller body.
    """
    rows = [r for r in component(BUSHINGS).record.options if abs(inch(r["bore_in"]) - diameter) <= SAME_DRILL]
    if not rows:
        return []
    closest = min(abs(inch(r["bore_in"]) - diameter) for r in rows)
    rows = [r for r in rows if abs(inch(r["bore_in"]) - diameter) <= closest + 1e-6]
    rows = [r for r in rows if float(r["od_nominal_in"]) in _oversize()]
    rows.sort(
        key=lambda r: (
            abs(r["length_in"] - STOCKED_LENGTH_IN),
            r["od_nominal_in"] not in STOCKED_OD_IN,
            r["od_nominal_in"],
            "head_dia_in" not in r,  # a head stops the drill pushing the bushing through the print
        )
    )
    return [DrillBushing(part_number=r["part_number"]) for r in rows]


def pilot_choices(hole: DrilledHole) -> list[DrillBushing]:
    """Bushings for a pilot hole, when no bushing matches the finished size. Best first.

    A hole over 13 mm is opened with a hole saw or step drill. Hole saw arbors carry a 1/4 in pilot drill,
    so the largest bushing here suits both. Smaller holes take the largest pilot under 80 % of the hole.
    """
    sizes = sorted({inch(r["bore_in"]) for r in component(BUSHINGS).record.options}, reverse=True)
    limit = 0.8 * hole.hole.diameter
    return [b for size in sizes if size <= limit for b in bushing_choices(size)]


def is_drilled_with_guide(hole: DrilledHole) -> bool:
    return hole.process in {Process.DRILL, Process.LARGE_HOLE}
