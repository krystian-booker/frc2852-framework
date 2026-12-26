"""Raw stock the team cuts and drills: rectangular tube, flat plate and hex shaft.

These are the worked examples for writing new parts. Each one shows the whole pattern: parameters as
dataclass fields, named interfaces, faces that can be drilled, geometry, and the processes needed.
"""

from __future__ import annotations

import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass, field, replace
from typing import TYPE_CHECKING, Any, Literal

from frccad.core.features import DrilledHole, EndCut, MadePart, Process
from frccad.core.frames import Frame
from frccad.core.interfaces import Face, Hole, HolePattern, Interface, Profile, Shaft
from frccad.core.part import LOD
from frccad.units import inch, to_inch

if TYPE_CHECKING:
    from build123d.topology import Compound, Solid

    Body = Solid | Compound

OVERSHOOT = 1.0  # cutters run this far past a surface so no paper-thin skin is left behind
ROUNDING = 0.01  # mm: the CAD library needs at least a trace of straight edge between two round corners


def drill_all(
    body: Any, faces: Mapping[str, Frame], holes: Sequence[DrilledHole], depths: Mapping[str, dict]
) -> Any:
    """Cut every hole in one operation. ``depths`` gives each face's "wall" and "all" thickness."""
    if not holes:
        return body
    from build123d import Cylinder, Pos

    cutters = []
    for h in holes:
        depth = h.hole.depth if h.hole.depth is not None else depths[h.face][h.through] + OVERSHOOT
        seat = faces[h.face].shifted(h.x, h.y).to_location()
        length = depth + OVERSHOOT
        cutters.append(seat * Pos(0, 0, OVERSHOOT - length / 2) * Cylinder(h.hole.diameter / 2, length))
    return body - cutters


@dataclass(eq=False, kw_only=True)
class RectTube(MadePart):
    """Rectangular or square tube lying along +X, centred on the X axis.

    ``width`` is the Y size and ``height`` the Z size, so ``width=inch(1), height=inch(2)`` stands on edge.
    ``length`` is the overall length, long point to long point when an end is mitered.

    The long faces are ``top`` (+Z), ``bottom`` (-Z), ``left`` (+Y) and ``right`` (-Y). On each, X is the
    distance from the start end, so hole positions read as they are measured with a tape.
    """

    length: float
    width: float = inch(1)
    height: float = inch(2)
    wall: float = inch(0.125)
    corner_radius: float = 0.0
    start_cut: EndCut | None = None
    end_cut: EndCut | None = None

    def __post_init__(self) -> None:
        if min(self.length, self.width, self.height, self.wall) <= 0:
            raise ValueError("tube sizes must be positive")
        if self.wall * 2 >= min(self.width, self.height):
            raise ValueError(f"a {self.wall:.2f} mm wall leaves no hollow in this tube")
        _check_corners(self.description, self.corner_radius, min(self.width, self.height) / 2)
        for cut in (self.start_cut, self.end_cut):
            if cut and not (abs(cut.angle) < 75 and cut.face in {"top", "left"}):
                raise ValueError("an end cut needs an angle under 75 degrees and face 'top' or 'left'")

    @property
    def description(self) -> str:
        size = f"{to_inch(self.width):g} x {to_inch(self.height):g} x {to_inch(self.wall):g} in tube"
        return self.name or f"{size}, {to_inch(self.length):.3f} in long"

    def faces(self) -> Mapping[str, Frame]:
        y, z = self.width / 2, self.height / 2
        return {
            "top": Frame.looking((0, 0, z), "+Z", "+X"),
            "bottom": Frame.looking((0, 0, -z), "-Z", "+X"),
            "left": Frame.looking((0, y, 0), "+Y", "+X"),
            "right": Frame.looking((0, -y, 0), "-Y", "+X"),
        }

    def interfaces(self) -> Mapping[str, Interface]:
        across = {"top": self.width, "bottom": self.width, "left": self.height, "right": self.height}
        out = {n: Interface(n, f, Face(self.length, across[n])) for n, f in self.faces().items()}
        ends = Face(self.width, self.height)
        out["start"] = Interface("start", Frame.looking((0, 0, 0), "-X", "+Y"), ends)
        out["end"] = Interface("end", Frame.looking((self.length, 0, 0), "+X", "+Y"), ends)
        return out

    def stock(self) -> dict[str, str | float]:
        return {
            "form": "rectangular tube", "material": self.material, "width": self.width,
            "height": self.height, "wall": self.wall, "length": self.length,
        }  # fmt: skip

    def other_hand(self) -> dict[str, Any]:
        def flip(cut: EndCut | None) -> EndCut | None:
            return replace(cut, angle=-cut.angle) if cut and cut.face == "top" else cut

        return {"start_cut": flip(self.start_cut), "end_cut": flip(self.end_cut)}

    def processes(self) -> set[Process]:
        angled = any(c and c.angle for c in (self.start_cut, self.end_cut))
        return super().processes() | {Process.SAW_STRAIGHT} | ({Process.SAW_ANGLE} if angled else set())

    def build(self, lod: LOD) -> Body:
        from build123d import Axis, Box, Pos, fillet

        outer = Pos(self.length / 2, 0, 0) * Box(self.length, self.width, self.height)
        if self.corner_radius > 0:
            outer = fillet(outer.edges().filter_by(Axis.X), self.corner_radius)
        hollow = Box(self.length + 2 * OVERSHOOT, self.width - 2 * self.wall, self.height - 2 * self.wall)
        body = outer - Pos(self.length / 2, 0, 0) * hollow
        for cut in (self.start_cut, self.end_cut):
            if cut and cut.angle:
                body -= self._miter(cut)
        depths = {
            n: {"wall": self.wall, "all": self.height if n in {"top", "bottom"} else self.width}
            for n in self.faces()
        }
        return drill_all(body, self.faces(), self.holes, depths)

    def _miter(self, cut: EndCut) -> Any:
        """The wedge a miter saw removes. A positive angle keeps the long point on the -Y (or -Z) side."""
        from build123d import Box, Pos

        across = self.width if cut.face == "top" else self.height
        axis = "+Z" if cut.face == "top" else "-Y"
        side = 1 if cut.angle > 0 else -1
        away = 1 if cut.end == "end" else -1
        big = 4 * (self.width + self.height) + across * math.tan(math.radians(abs(cut.angle)))
        x = self.length if cut.end == "end" else 0.0
        corner = (x, -side * across / 2, 0) if cut.face == "top" else (x, 0, -side * across / 2)
        blade = Frame.at(*corner).turned(away * cut.angle, axis)
        return blade.to_location() * Pos(away * big / 2, 0, 0) * Box(big, big, big)


@dataclass(eq=False, kw_only=True)
class Plate(MadePart):
    """Flat plate in the XY plane, from z=0 up to ``thickness``.

    Give ``size`` for a rectangle centred on the origin, or ``outline`` for any polygon. ``top`` faces +Z.
    Hole positions are plate coordinates on both faces: X is shared, and Y reads mirrored on ``bottom``.
    """

    thickness: float
    size: tuple[float, float] | None = None
    outline: tuple[tuple[float, float], ...] = ()
    corner_radius: float = 0.0
    cutouts: tuple[tuple[tuple[float, float], ...], ...] = ()

    def __post_init__(self) -> None:
        x, y = (self.size[0] / 2, self.size[1] / 2) if self.size else (0.0, 0.0)
        rectangle = ((-x, -y), (x, -y), (x, y), (-x, y))
        given = len(self.outline) >= 3 and self.outline != rectangle  # dataclasses.replace() passes both
        if (self.size is None) != given:
            raise ValueError("give a plate either a size or an outline of at least three points")
        if self.size is not None:
            self.outline = rectangle
        # A clockwise polygon would be extruded downwards, and a clockwise window would not be cut.
        self.outline = _counter_clockwise(self.outline)
        self.cutouts = tuple(_counter_clockwise(c) for c in self.cutouts)
        if self.corner_radius:
            _check_corners(self.description, self.corner_radius, _roundest(self.outline))

    def faces(self) -> Mapping[str, Frame]:
        return {
            "top": Frame.looking((0, 0, self.thickness), "+Z", "+X"),
            "bottom": Frame.looking((0, 0, 0), "-Z", "+X"),
        }

    def _extent(self) -> tuple[float, float]:
        xs, ys = zip(*self.outline, strict=True)
        return max(xs) - min(xs), max(ys) - min(ys)

    def interfaces(self) -> Mapping[str, Interface]:
        return {n: Interface(n, f, Face(*self._extent())) for n, f in self.faces().items()}

    def stock(self) -> dict[str, str | float]:
        x, y = self._extent()
        return {
            "form": "sheet", "material": self.material, "thickness": self.thickness, "length": max(x, y),
            "width": min(x, y),
        }  # fmt: skip

    def other_hand(self) -> dict[str, Any]:
        def flip(points: tuple[tuple[float, float], ...]) -> tuple[tuple[float, float], ...]:
            return tuple((x, -y) for x, y in reversed(points))

        cutouts = tuple(flip(c) for c in self.cutouts)
        return {"cutouts": cutouts} if self.size else {"outline": flip(self.outline), "cutouts": cutouts}

    def processes(self) -> set[Process]:
        curved = self.corner_radius > 0 or bool(self.cutouts)
        return super().processes() | {Process.SHEET_CUT_CURVED if curved else Process.SHEET_CUT_STRAIGHT}

    def build(self, lod: LOD) -> Body:
        from build123d import Axis, Polygon, extrude, fillet

        body = extrude(Polygon(*self.outline, align=None), self.thickness)
        if self.corner_radius > 0:
            body = fillet(body.edges().filter_by(Axis.Z), self.corner_radius)
        for c in self.cutouts:
            body -= extrude(Polygon(*c, align=None), self.thickness)
        t = {"wall": self.thickness, "all": self.thickness}
        return drill_all(body, self.faces(), self.holes, {"top": t, "bottom": t})


def _counter_clockwise(points: Sequence[tuple[float, float]]) -> tuple[tuple[float, float], ...]:
    given = tuple((float(x), float(y)) for x, y in points)
    area = sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(given, (*given[1:], given[0]), strict=True))
    if len(given) < 3 or abs(area) < 1e-9:
        raise ValueError("a plate outline or cutout needs at least three points that are not on one line")
    return given if area > 0 else given[::-1]


def _corners(outline: Sequence[tuple[float, float]]) -> list[tuple[float, float]]:
    """The points where a polygon turns, without a point given twice or one along a straight side."""
    out = [p for i, p in enumerate(outline) if math.dist(p, outline[i - 1]) > ROUNDING]
    while len(out) > 3:
        for i, (x, y) in enumerate(out):
            (x0, y0), (x1, y1) = out[i - 1], out[(i + 1) % len(out)]
            across = (x - x0) * (y1 - y) - (y - y0) * (x1 - x)
            onward = (x - x0) * (x1 - x) + (y - y0) * (y1 - y) > 0  # and not back the way it came
            if onward and abs(across) <= ROUNDING * math.dist((x0, y0), (x1, y1)):
                del out[i]
                break
        else:
            break
    return out


def _roundest(outline: Sequence[tuple[float, float]]) -> float:
    """The corner radius at which two neighbouring round corners of a polygon meet and leave no straight."""
    outline = _corners(outline)
    count, taken = len(outline), []  # of the edges beside each corner, for each mm of radius
    for i, (x, y) in enumerate(outline):
        (x0, y0), (x1, y1) = outline[i - 1], outline[(i + 1) % count]
        turn = math.atan2(y1 - y, x1 - x) - math.atan2(y - y0, x - x0)
        taken.append(math.tan(abs(math.remainder(turn, math.tau)) / 2))
    sides = [(math.dist(outline[i - 1], outline[i]), taken[i - 1] + taken[i]) for i in range(count)]
    return min((length / t for length, t in sides if t > 0), default=math.inf)


def _check_corners(name: str, radius: float, most: float) -> None:
    """Refuse a radius here, by name, because the CAD library only fails when the shape is built."""
    if radius < 0 or radius > most - ROUNDING:
        raise ValueError(
            f"{name}: a corner_radius of {radius:g} mm does not fit. It must stay under {most:.2f} mm, where "
            "two round corners would meet on one side"
        )


@dataclass(frozen=True, slots=True)
class TurnedEnd:
    """A shaft end turned down to a round ``diameter`` for ``length``."""

    diameter: float
    length: float


@dataclass(frozen=True, slots=True)
class TappedEnd:
    """A threaded hole in the end of a shaft. ``diameter`` is the tap drill."""

    thread: str
    diameter: float
    depth: float


@dataclass(frozen=True, slots=True)
class Groove:
    """A retaining-ring groove, with its near edge ``at`` from the start end."""

    at: float
    width: float
    diameter: float


@dataclass(eq=False, kw_only=True)
class HexShaft(MadePart):
    """Hex shaft along +Z from the origin, with two flats facing +X and -X.

    ``corner_diameter`` is set for rounded hex stock, whose corners are turned down to fit round bearings.
    """

    length: float
    across_flats: float = inch(0.5)
    corner_diameter: float | None = None
    material: str = "7075-T6"
    start_turn: TurnedEnd | None = None
    end_turn: TurnedEnd | None = None
    start_tap: TappedEnd | None = None
    end_tap: TappedEnd | None = None
    grooves: tuple[Groove, ...] = field(default=())

    def __post_init__(self) -> None:
        turned = sum(t.length for t in (self.start_turn, self.end_turn) if t)
        if turned >= self.length:
            raise ValueError("the turned ends are longer than the shaft")
        for turn, tap in ((self.start_turn, self.start_tap), (self.end_turn, self.end_tap)):
            size = turn.diameter if turn else self.across_flats
            if turn and turn.diameter > self.across_flats * 2 / math.sqrt(3):
                raise ValueError("a turned end cannot be wider than the hex stock")
            if tap and tap.diameter >= size:
                raise ValueError("the tapped hole is wider than the shaft end")

    @property
    def description(self) -> str:
        return self.name or f"{to_inch(self.across_flats):g} in hex shaft, {to_inch(self.length):.3f} in long"

    @property
    def profile(self) -> Profile:
        return Profile.ROUNDED_HEX if self.corner_diameter else Profile.HEX

    def faces(self) -> Mapping[str, Frame]:
        """The six flats, numbered counter-clockwise from +X, with X along the shaft."""
        r = self.across_flats / 2
        out = {}
        for i in range(6):
            a = math.radians(60 * i)
            n = (math.cos(a), math.sin(a), 0.0)
            out[f"flat{i}"] = Frame.looking((r * n[0], r * n[1], 0), n, "+Z")
        return out

    def interfaces(self) -> Mapping[str, Interface]:
        """``axis`` is the hex part, measured from the start end. Turned ends are separate journals."""
        a = self.start_turn.length if self.start_turn else 0.0
        b = self.end_turn.length if self.end_turn else 0.0
        out = {
            "axis": Interface(
                "axis",
                Frame.identity(),
                Shaft(self.profile, self.across_flats, self.length, corner=self.corner_diameter or 0.0),
            ),
            "hex": Interface(
                "hex",
                Frame.at(z=a),
                Shaft(
                    self.profile, self.across_flats, self.length - a - b, corner=self.corner_diameter or 0.0
                ),
            ),
        }
        if self.start_turn:
            spec = Shaft(Profile.ROUND, self.start_turn.diameter, a)
            out["start_journal"] = Interface("start_journal", Frame.identity(), spec)
        if self.end_turn:
            spec = Shaft(Profile.ROUND, self.end_turn.diameter, b)
            out["end_journal"] = Interface("end_journal", Frame.at(z=self.length - b), spec)
        for name, tap, z, way in (
            ("start_tap", self.start_tap, 0.0, "-Z"),
            ("end_tap", self.end_tap, self.length, "+Z"),
        ):
            if tap:
                hole = Hole(tap.diameter, tap.depth, tap.thread)
                out[name] = Interface(name, Frame.looking((0, 0, z), way), HolePattern(((0, 0),), hole))
        return out

    def stock(self) -> dict[str, str | float]:
        return {
            "form": self.profile.value.replace("_", " ") + " shaft", "material": self.material,
            "across_flats": self.across_flats, "length": self.length,
        }  # fmt: skip

    def processes(self) -> set[Process]:
        out = super().processes() | {Process.SAW_STRAIGHT}
        if self.start_turn or self.end_turn:
            out.add(Process.LATHE_TURN)
        if self.start_tap or self.end_tap:
            out |= {Process.LATHE_DRILL, Process.TAP}
        if self.grooves:
            out.add(Process.LATHE_GROOVE)
        return out

    def build(self, lod: LOD) -> Body:
        from build123d import Cylinder, Pos, RegularPolygon, extrude

        # RegularPolygon puts a corner on +X; turn it so that a flat faces +X.
        section = RegularPolygon(self.across_flats / 2, 6, major_radius=False, rotation=30)
        body: Any = extrude(section, self.length)

        def rod(diameter: float, z: float, length: float) -> Any:
            return Pos(0, 0, z + length / 2) * Cylinder(diameter / 2, length)

        def reduce_to(diameter: float, z: float, length: float) -> Any:
            return rod(self.across_flats * 2, z, length) - rod(diameter, z, length)

        if self.corner_diameter:
            body &= rod(self.corner_diameter, 0, self.length)
        if self.start_turn:
            t = self.start_turn
            body -= reduce_to(t.diameter, 0, t.length)
        if self.end_turn:
            t = self.end_turn
            body -= reduce_to(t.diameter, self.length - t.length, t.length)
        for g in self.grooves:
            body -= reduce_to(g.diameter, g.at, g.width)
        if self.start_tap:
            body -= rod(self.start_tap.diameter, 0, self.start_tap.depth)
        if self.end_tap:
            body -= rod(self.end_tap.diameter, self.length - self.end_tap.depth, self.end_tap.depth)
        t = {"wall": self.across_flats, "all": self.across_flats}
        return drill_all(body, self.faces(), self.holes, dict.fromkeys(self.faces(), t))


def cut_ends(end: Literal["start", "end"], angle: float, face: str = "top") -> EndCut:
    """A mitered end, for ``RectTube(start_cut=...)`` or ``end_cut=...``."""
    return EndCut(end, angle, face)
