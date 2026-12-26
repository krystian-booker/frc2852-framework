"""How a part is measured and named in the shop: datum edges, hole labels and drill bushings.

Everything the shop reads (drawings, templates, guides, job cards) gets its hole labels and distances
here, so hole "A3" is the same hole on every sheet and on the printed guide::

    for row in hole_table(tube):
        print(row.tag, row.face, row.from_end, row.from_edge, row.drill)
"""

from __future__ import annotations

import hashlib
import math
import re
from collections.abc import Mapping, Sequence
from dataclasses import dataclass, replace
from functools import cache, cached_property
from pathlib import Path
from typing import TYPE_CHECKING, Any, ClassVar

import frccad
from frccad.catalog.registry import component
from frccad.checks.manufacturing import (
    LARGE_HOLE,
    SAME_DRILL,
    Circle,
    DrillSize,
    drill_for,
    face_outline,
)
from frccad.core.assembly import Assembly
from frccad.core.features import DrilledHole, MadePart, Process
from frccad.core.frames import Frame
from frccad.core.interfaces import Bore, Interface, Profile, Shaft
from frccad.core.part import Part
from frccad.fab.sheets import both
from frccad.parts.bought import BoughtPart
from frccad.parts.stock import Plate, RectTube
from frccad.units import inch
from frccad.values import MissingDataError

if TYPE_CHECKING:
    from build123d.topology import Compound, Solid

    Body = Solid | Compound

BUSHINGS = "mcmaster.press-fit-drill-bushing"
# The three pocket sizes and the one length that docs/research/09 section 4.1 recommends keeping in stock.
STOCKED_OD_IN = (0.3125, 0.375, 0.5)
STOCKED_LENGTH_IN = 0.5
STRAIGHT = 15.0  # mm: the shortest finished edge of a plate that is worth measuring from


class FabError(ValueError):
    """A guide, template or sheet cannot be made for this part. The message says what to do instead."""


class HoleWithoutBushingError(FabError):
    """One hole cannot have a bushing. ``tag`` is the hole to leave out, so that the others get a guide."""

    def __init__(self, tag: str, problem: str, fix: str = "") -> None:
        self.tag = tag
        super().__init__(
            f"{problem}; {fix}drill {tag} from a paper template and call drill_guides with skip=[{tag!r}]"
        )


class HolesTooCloseError(HoleWithoutBushingError):
    """Two holes, ``first`` and ``tag``, leave no room for two bushings."""

    def __init__(self, first: str, tag: str, distance: float) -> None:
        self.first = first
        super().__init__(
            tag, f"holes {first} and {tag} are {distance:.1f} mm apart, too close for two bushings",
            fix="space them further apart, or ",
        )  # fmt: skip


DO_NOT_MAKE = "DO NOT MAKE"


def refuse_to_make(assembly: Assembly) -> None:
    """Stop when a design says that nobody may build it, in a note that starts with ``DO NOT MAKE``.

    The faulty designs in ``designs/defects`` have such a note, and so has a robot that contains one.
    """
    for note in assembly.notes:
        if note.startswith(DO_NOT_MAKE):
            raise FabError(f"nothing was written for {assembly.name}. {note}")
    for node in assembly.nodes.values():
        if isinstance(node.item, Assembly):
            refuse_to_make(node.item)


@cache
def code_version() -> str:
    """Changes when the code that writes papers, the shapes or the catalog change."""
    root = Path(frccad.__file__).parent
    digest = hashlib.sha256()
    files = [*root.glob("fab/*.py"), *root.glob("core/*.py"), *root.glob("catalog/data/*.yaml")]
    files += [*root.glob("parts/*.py"), root / "units.py"]
    files += [root / "checks/manufacturing.py", root / "checks/fastening.py", root / "export/step.py"]
    for path in sorted(files):
        digest.update(path.read_bytes())
    return digest.hexdigest()


def is_estimate(part: Part) -> bool:
    """Whether the design says that nobody may cut this part yet, because its size is only an estimate."""
    return "DO NOT CUT" in part.name.upper()


def stamp(part: MadePart) -> str:
    """The six characters that tie a printed guide or a sheet to one exact version of a part."""
    return part.key[:6].upper()


def tag_list(tags: Sequence[str]) -> str:
    """Hole labels for a sentence, with three or more in a row in short: ``A1, A2, B1 to B14, C3``."""
    runs: list[list[str]] = []
    for tag in dict.fromkeys(tags):
        letter, number = tag.rstrip("0123456789"), tag.lstrip("ABCDEFGHJKLMNPQRSTUVWXYZ")
        if runs and number.isdigit() and runs[-1][-1] == f"{letter}{int(number) - 1}":
            runs[-1].append(tag)
        else:
            runs.append([tag])
    return ", ".join(f"{r[0]} to {r[-1]}" if len(r) > 2 else ", ".join(r) for r in runs)


def place_list(places: Sequence[tuple[str, str]]) -> str:
    """The same for (hole, wall) pairs. The wall is empty for a hole that has only one place."""
    walls: dict[str, list[str]] = {}
    for tag, face in places:
        walls.setdefault(face, []).append(tag)
    return ", ".join(tag_list(t) + (f" in the {face} wall" if face else "") for face, t in walls.items())


# Datums and hole labels -------------------------------------------------------------------------------


@dataclass(frozen=True, slots=True)
class Datum:
    """The two edges that a face is measured from.

    ``x0`` is the datum end, and ``y0`` the datum edge, in the face's own X and Y. ``way`` is +1 when the part
    lies on the +X side of the datum end, and ``side`` when it lies on the +Y side of the datum edge. A plate
    without two straight edges is measured from the edges of its blank.
    """

    end: str
    edge: str
    x0: float
    y0: float
    side: int
    way: int = 1

    def measure(self, x: float, y: float) -> tuple[float, float]:
        """Distances from the datum end and from the datum edge, both positive on the part."""
        return self.way * (x - self.x0), self.side * (y - self.y0)


def datum(part: MadePart, face: str) -> Datum:
    """Where to measure a face from.

    Tubes use the start end, and the ``right`` or ``bottom`` face beside the drilled one. The same corner
    of the tube serves all four faces, so holes drilled from opposite sides still meet. Plates use the left
    and lower edges of the ``top`` face, or the other pair when the finished plate has no such edge. The end
    of a round bar is measured from its middle.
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
        (x, way), (y, side) = _plate_corner(part)
        names = ("left edge" if way > 0 else "right edge", "lower edge" if side > 0 else "upper edge")
        seen = 1 if face == "top" else -1  # Y reads mirrored on the bottom
        return Datum(*names, x, seen * y, seen * side, way)
    if form == "round bar" and face in {"start", "end"}:
        return Datum("middle", "middle", 0.0, 0.0, 1)
    return Datum("start", "centreline", 0.0, 0.0, 1)


def _plate_corner(part: MadePart) -> tuple[tuple[float, int], tuple[float, int]]:
    """(x, way), (y, side) of the two outermost edges of the top face to measure from.

    The left and lower edges, when both are straight for at least 15 mm. Otherwise the pair with the longest
    straight edges.
    """
    lines = [e for e in face_outline(part, "top") if not isinstance(e, Circle)]
    xs, ys = face_limits(part, "top")
    pairs = []
    for x, way in ((min(xs), 1), (max(xs), -1)):
        for y, side in ((min(ys), 1), (max(ys), -1)):
            level = sum(abs(e.a[0] - e.b[0]) for e in lines if max(abs(e.a[1] - y), abs(e.b[1] - y)) < 0.01)
            upright = sum(abs(e.a[1] - e.b[1]) for e in lines if max(abs(e.a[0] - x), abs(e.b[0] - x)) < 0.01)
            pairs.append((min(level, upright), (x, way), (y, side)))
    best = max(pairs, key=lambda p: p[0])
    first = pairs[0]
    use = first if first[0] >= STRAIGHT or best[0] < STRAIGHT else best
    return use[1], use[2]


def is_shaped(part: MadePart) -> bool:
    """Whether a plate is more than a rectangle, so that its outline must be cut from a drawing."""
    if part.stock().get("form") != "sheet":
        return False
    outline = face_outline(part, "top")
    if any(isinstance(e, Circle) and e.rim for e in outline):
        return True
    ends = [(e.a, e.b) for e in outline if not isinstance(e, Circle)]
    limits = [(f(p[k] for e in ends for p in e), k) for k in (0, 1) for f in (min, max)]
    return not all(any(abs(a[k] - v) < 0.01 and abs(b[k] - v) < 0.01 for v, k in limits) for a, b in ends)


def as_drilled(part: MadePart) -> MadePart:
    """The part as it is when a guide goes on it.

    Angled ends are cut last, because guides push on the end. A shaped plate is drilled as its square blank.
    """
    if isinstance(part, RectTube) and (part.start_cut or part.end_cut):
        return replace(part, start_cut=None, end_cut=None)
    if isinstance(part, Plate) and is_shaped(part):
        xs, ys = face_limits(part, "top")
        low, high = (xs[0], ys[0]), (xs[1], ys[1])
        blank = (low, (high[0], low[1]), high, (low[0], high[1]))
        return replace(part, size=None, outline=blank, corner_radius=0.0, cutouts=())
    return part


def tag_words(tags: Sequence[str], to: str = " to ") -> str:
    """Hole labels in short: ``A1 to A4`` when none is left out between them, else every one of them."""
    letter = tags[0].rstrip("0123456789")
    first = tags[0][len(letter) :]
    for step in (1, -1):
        row = [f"{letter}{int(first) + step * i}" for i in range(len(tags))] if first else []
        if len(tags) > 2 and list(tags) == row:
            return f"{tags[0]}{to}{tags[-1]}"
    return " ".join(dict.fromkeys(tags))


def outline_corners(part: MadePart, face: str) -> list[tuple[float, float]]:
    """The end points of every straight edge of a face."""
    return [p for e in face_outline(part, face) if not isinstance(e, Circle) for p in (e.a, e.b)]


def face_limits(part: MadePart, face: str) -> tuple[tuple[float, float], tuple[float, float]]:
    """The least and the greatest X, and the same for Y, of a face with straight or round edges."""
    ends = outline_corners(part, face)
    for e in face_outline(part, face):
        if isinstance(e, Circle) and e.rim:
            ends += [(e.center[0] + s * e.radius, e.center[1] + s * e.radius) for s in (-1, 1)]
    xs, ys = zip(*ends, strict=True)
    return (min(xs), max(xs)), (min(ys), max(ys))


@dataclass(frozen=True, slots=True)
class HoleRow:
    """One line of the hole table. Distances are from the datum end and the datum edge."""

    tag: str  # "A3": the letter is the size and kind of hole, the number counts along the part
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
        return f"{self.work}, {self.how_deep}"

    @property
    def work(self) -> str:
        h = self.hole.hole
        if not is_drilled_with_guide(self.hole):
            return f"{self.hole.process.value.replace('_', ' ')} to {both(h.diameter)}"
        if h.thread:
            return f"drill {self.drill}, tap {h.thread}"
        if h.diameter > LARGE_HOLE:
            return f"step drill or hole saw to {self.drill.name}"
        return f"drill {self.drill}"

    @property
    def how_deep(self) -> str:
        if self.hole.hole.depth is not None:
            return f"{both(self.hole.hole.depth)} deep"
        if self.hollow:
            return "both walls" if self.hole.through == "all" else "this wall only"
        return "through"


def _seen_from_top(part: MadePart, h: DrilledHole) -> DrilledHole:
    """A hole right through a plate is marked and drilled from the top, whichever face it was drawn on."""
    if part.stock().get("form") == "sheet" and h.face == "bottom" and h.hole.depth is None:
        return replace(h, face="top", y=-h.y)
    return h


def hole_table(part: MadePart) -> list[HoleRow]:
    """Every drilled hole with its label, in the order it is marked out."""
    part = part.as_cut()
    order = list(part.faces())
    holes = [_seen_from_top(part, h) for h in part.holes]
    holes.sort(key=lambda h: (order.index(h.face), round(h.x, 2), round(h.y, 2)))
    letters: dict[tuple[float, str | None, float | None, Process], str] = {}
    counts: dict[str, int] = {}
    out = []
    hollow = part.stock().get("form") in {"rectangular tube", "round tube"}
    for h in holes:
        kind = (round(h.hole.diameter, 2), h.hole.thread, h.hole.depth, h.process)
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
    """A hardened steel sleeve that guides the drill. Z runs down its axis from the top face.

    Planning the guides asks for these sizes very often, so each is read from the catalog only once.
    """

    component_id: str = BUSHINGS
    material: ClassVar[str] = "steel"

    @cached_property
    def bore(self) -> float:
        return inch(self.option["bore_in"])

    @cached_property
    def length(self) -> float:
        """Length of the body that sits in the pocket, below the head if there is one."""
        return inch(self.option["length_in"])

    @cached_property
    def body(self) -> float:
        """Largest body diameter. Bushings are ground oversize for a press fit."""
        nominal = float(self.option["od_nominal_in"])
        extra = _oversize().get(nominal)
        if extra is None:
            raise MissingDataError(f"the ground size of a {nominal:g} in bushing", self.component_id)
        return inch(nominal) + extra

    @cached_property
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


def is_drilled_on_lathe(part: MadePart, hole: DrilledHole) -> bool:
    """Whether a hole is in the middle of the end of a round bar, where the lathe drills it."""
    end = part.stock().get("form") == "round bar" and hole.face in {"start", "end"}
    return end and math.hypot(hole.x, hole.y) < 0.01


def is_drilled_with_guide(hole: DrilledHole) -> bool:
    return hole.process in {Process.DRILL, Process.LARGE_HOLE}
