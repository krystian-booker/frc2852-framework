"""Printed shop tools other than drill guides: each one says in ``why`` what it is worth printing for.

::

    from frccad.fab import miter_guide, punch_template, SquaringCorner

    miter_guide(tube, "end")          # scribes the angled saw line on the tube
    punch_template(plate, "top")      # marks hole centres with a transfer punch
    SquaringCorner(leg=100)           # holds a frame corner square while it is drilled and riveted

Tools that were considered and left out, because something simpler does the job as well:

* a guide for square cuts: a stop block clamped to the saw fence repeats a length better than any print;
* a gauge for pulley or sprocket alignment: a straightedge across both faces shows more;
* a gauge for chain or belt tension: press it with a finger, and trust the calculated centre distance;
* a bearing remover: a socket and a vise do it, and printed plastic would creep under the load;
* a full printed copy of a plate's outline: the paper template does it for one sheet of paper.
"""

from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass, replace
from typing import TYPE_CHECKING, Any, ClassVar

from frccad.checks.manufacturing import LARGE_HOLE
from frccad.core.features import EndCut, MadePart
from frccad.core.frames import Frame
from frccad.core.interfaces import Bore, Face, Interface, Profile, Shaft
from frccad.core.part import LOD
from frccad.fab.guides import SIDE, STOP
from frccad.fab.printed import PrintedTool, box, cone, engrave, join, rod
from frccad.fab.shop import DrillBushing, FabError, datum, hole_table, outline_corners
from frccad.parts.bearings import Bearing
from frccad.parts.stock import RectTube
from frccad.team.profile import TeamProfile, load_profile
from frccad.units import inch, to_inch
from frccad.values import MissingDataError

if TYPE_CHECKING:
    from build123d.topology import Compound, Solid

    Body = Solid | Compound

GRIP = 45.0  # mm of tube that a miter guide holds beyond the cut
SCRIBE = 1.4  # mm: a slot wide enough for a scriber or a knife
PUNCH_PILOT = inch(0.25)  # large holes are only marked at their centre, with this transfer punch


@dataclass(eq=False, kw_only=True)
class MarkingTool(PrintedTool):
    """A tool made from one version of one part. It marks; it does not guide a drill or a blade."""

    made_for: str
    part_id: str
    face: str

    @property
    def revision(self) -> str:
        return self.made_for[:6].upper()

    def place(self, part: MadePart) -> Frame:
        """Where the tool sits on the part, in the part's coordinates."""
        return part.faces()[self.face]

    def _labels(self) -> list[Any]:
        return []

    def _text(self) -> list[Any]:
        return self._labels() if self.engraved else []


# Angled cuts ------------------------------------------------------------------------------------------


@dataclass(eq=False, kw_only=True)
class MiterGuide(MarkingTool):
    """A saddle with a slot along an angled cut. The edge of the slot nearest the part is the cut.

    Cut the tube square to its full length first. Push this guide against the square end, scribe along the
    slot, set the saw to the line and cut on the waste side. The blade must not touch the guide.
    """

    end: str
    across: float
    depth: float
    angle: float
    run: float  # how much further back the short side is cut
    long_side: int  # +1 when the long point is on the guide's +Y

    why: ClassVar[str] = (
        "Puts the line at the right length and angle, so a saw set to the wrong side is noticed."
    )

    def place(self, part: MadePart) -> Frame:
        frame = part.faces()[self.face]
        if self.end == "start":
            return frame
        return frame.shifted(x=float(part.stock()["length"])).turned(180)

    def cut_frame(self) -> Frame:
        """On the cut plane at the long point: X along the cut, Z into the waste."""
        s = self.long_side
        return Frame.looking(
            (0, s * self.across / 2, 0), (-self.across, -s * self.run, 0), (self.run, -s * self.across, 0)
        )

    def interfaces(self) -> Mapping[str, Interface]:
        s, middle = self.long_side, -self.depth / 2
        wall = Frame.looking((0, s * self.across / 2, middle), (0, -s, 0), "+X")
        return {
            "seat": Interface("seat", Frame.identity().flipped(), Face()),
            "datum": Interface("datum", wall, Face(), "pushed against the tube's side"),
            "stop": Interface(
                "stop", Frame.looking((0, 0, middle), "+X", "+Y"), Face(self.across, self.depth)
            ),
            "cut": Interface("cut", self.cut_frame(), Face(), "the cut line, waste side out"),
        }

    def print_frame(self) -> Frame:
        return Frame.rotation("+X", 180)

    def build(self, lod: LOD) -> Body:
        me, s, a = Frame.identity(), self.long_side, self.across / 2
        x, roof, low = (-STOP, self.run + GRIP), (0.0, 4.0), -min(12.0, self.depth / 2)
        far = -s * (a + SIDE)  # the roof carries on past the tube, so the slot does not cut it in two
        solids = [
            box(me, x, (s * (a + SIDE), far), roof),
            box(me, x, (s * a, s * (a + SIDE)), (low, 4.0)),
            box(me, (-STOP, 0), (s * (a + SIDE), far), (low, 4.0)),
        ]
        long = math.hypot(self.run, self.across)
        slot = box(self.cut_frame(), (-1.5, long + 2.0), (-10, 10), (0.0, SCRIBE))
        relief = rod(Frame.at(0, s * a, 0), 2.4, (low - 1, 0.0))
        return join(solids) - [slot, relief, *self._text()]

    def _labels(self) -> list[Any]:
        at = Frame.at(self.run + GRIP / 2 + 1, 0, 4.0)
        lines = [f"{self.part_id} {self.revision}".strip(), f"{self.face.upper()} {self.end.upper()}",
                 f"{self.angle:g} DEG", "SCRIBE ONLY"]  # fmt: skip
        return engrave(lines, at, (GRIP - 6, self.across + 2 * SIDE - 6), 5.0, 3.0)


def miter_guide(part: RectTube, end: str, *, material: str = "PETG") -> MiterGuide:
    """A scribing guide for the angled cut at one end (``"start"`` or ``"end"``) of a tube."""
    cuts: dict[str, EndCut | None] = {"start": part.start_cut, "end": part.end_cut}
    if end not in cuts:
        raise FabError("end must be 'start' or 'end'")
    cut = cuts[end]
    if cut is None or not cut.angle:
        raise FabError(
            f"the {end} of {part.description} is cut square; clamp a stop block to the saw fence instead"
        )
    upright = cut.face == "top"
    across, depth = (part.width, part.height) if upright else (part.height, part.width)
    blank = MiterGuide(
        made_for=part.key, part_id=part.part_id, face=cut.face, end=end, material=material, across=across,
        depth=depth, angle=abs(cut.angle), run=across * math.tan(math.radians(abs(cut.angle))), long_side=1,
    )  # fmt: skip
    # A positive angle keeps the long point on the part's -Y side (or -Z, for a cut seen from the left).
    long_way = (0, -1 if cut.angle > 0 else 1, 0) if upright else (0, 0, -1 if cut.angle > 0 else 1)
    local = blank.place(part).inverse().direction(long_way)
    return replace(blank, long_side=1 if local[1] > 0 else -1)


# Hole centres -----------------------------------------------------------------------------------------


@dataclass(eq=False, kw_only=True)
class PunchTemplate(MarkingTool):
    """A thin plate with a hole for a transfer punch at every hole centre."""

    corner: tuple[float, float]  # where the datum end meets the datum edge, in the face's coordinates
    toward: tuple[int, int]
    size: tuple[float, float]
    marks: tuple[tuple[str, float, float, float], ...]  # (hole label, x, y, punch diameter)
    slip: float
    fence: float  # how far the edges reach down the part
    thickness: float = 5.0

    why: ClassVar[str] = (
        "Marks a pattern faster than measuring, with no bushings to buy. Less exact than a guide."
    )

    def interfaces(self) -> Mapping[str, Interface]:
        (x, y), (i, j) = self.corner, self.toward
        z = -self.fence / 2
        out = {
            "seat": Interface("seat", Frame.identity().flipped(), Face()),
            "datum_x": Interface(
                "datum_x", Frame.looking((x, y + j * self.size[1] / 2, z), (i, 0, 0)), Face()
            ),
            "datum_y": Interface(
                "datum_y", Frame.looking((x + i * self.size[0] / 2, y, z), (0, j, 0)), Face()
            ),
        }
        for n, (_, px, py, d) in enumerate(self.marks, 1):
            bore = Bore(Profile.ROUND, d + self.slip, self.thickness)
            out[f"mark{n}"] = Interface(f"mark{n}", Frame.at(px, py, self.thickness).flipped(), bore)
        return out

    def print_frame(self) -> Frame:
        return Frame.rotation("+X", 180)

    def build(self, lod: LOD) -> Body:
        at = Frame.at(*self.corner)
        (i, j), (dx, dy), t = self.toward, self.size, self.thickness
        x, y = (-i * SIDE, i * dx), (-j * SIDE, j * dy)
        solids = [
            box(at, x, y, (0, t)),
            box(at, (-i * SIDE, 0), y, (-self.fence, t)),
            box(at, x, (-j * SIDE, 0), (-self.fence, t)),
        ]
        cuts: list[Any] = [rod(at, 2.4, (-self.fence - 1, 0))]
        for _, px, py, d in self.marks:
            here, wide = Frame.at(px, py), d + self.slip
            cuts += [rod(here, wide, (-1, t + 1)), cone(here, wide, wide + 2.0, (t - 1.0, t + 0.001))]
        return join(solids) - cuts - self._text()

    def _labels(self) -> list[Any]:
        (cx, cy), (i, j), (dx, dy) = self.corner, self.toward, self.size
        line = f"{self.part_id} {self.revision} {self.face.upper()}  PUNCH ONLY".strip()
        strip = Frame.at(cx + i * (dx - SIDE) / 2, cy - j * SIDE / 2, self.thickness)
        out = engrave([line], strip, (dx, SIDE - 2), 5.0, 3.0)
        for tag, px, py, d in self.marks:
            room = d / 2 + 4.5
            for tx, ty in ((0, room), (0, -room), (room + 1, 0), (-room - 1, 0)):
                x, y = px + tx, py + ty
                inside = 3 < i * (x - cx) < dx - 4 and 2.5 < j * (y - cy) < dy - 2.5
                if inside and all(math.hypot(o[1] - x, o[2] - y) > o[3] / 2 + 3.4 for o in self.marks):
                    out += engrave([tag], Frame.at(x, y, self.thickness), (9, 5), 4.0, 2.5)
                    break
        return out

    def punches(self) -> list[str]:
        """Transfer punch sizes to fetch."""
        return sorted({f"{to_inch(d):.4f} in transfer punch" for _, _, _, d in self.marks})


def punch_template(
    part: MadePart, face: str, *, team: TeamProfile | None = None, material: str = "PETG"
) -> PunchTemplate:
    """A template that marks every hole of one face with a transfer punch."""
    team, part = team or load_profile(), part.as_cut()
    rows = [r for r in hole_table(part) if r.face == face]
    if not rows:
        raise FabError(f"{part.description} has no holes on {face!r}")
    form = part.stock().get("form")
    if form not in {"rectangular tube", "sheet"}:
        raise FabError("a flat template needs a tube or a plate; use drill_guides for a shaft")
    d = datum(part, face)
    marks = []
    for r in rows:
        big = r.hole.hole.diameter > LARGE_HOLE
        # Transfer punches are sold in steps of 1/64 in. The largest one that enters the finished hole.
        size = PUNCH_PILOT if big else inch(math.floor(to_inch(r.hole.hole.diameter) * 64 + 1e-6) / 64)
        marks.append((r.tag, r.hole.x, r.hole.y, size))
    if form == "sheet":
        fence = min(0.7 * float(part.stock()["thickness"]), 8.0)
        toward = (1, d.side)
        ends = outline_corners(part, face)
        if not any(math.dist(c, (d.x0, d.y0)) < 0.01 for c in ends):
            raise FabError("this plate has no square corner at its datum; use a paper template")
        reach_y = max(d.side * (m[2] - d.y0) for m in marks) + 9
    else:
        fence, toward = 12.0, (1, d.side)
        reach_y = float(part.stock()["width" if face in {"top", "bottom"} else "height"])
    size = (round(max(m[1] - d.x0 for m in marks) + 12, 2), round(reach_y, 2))
    room = max(max(p.build_mm[:2]) for p in team.printers) - 6
    if max(size) + SIDE > room:
        raise FabError(
            f"a template for {face} would be {max(size) + SIDE:.0f} mm long, and the printer has {room:.0f}; "
            "use drill_guides, which come in pieces, or a paper template"
        )
    slip = max(team.printers, key=lambda p: math.prod(p.build_mm)).clearance_slip_mm
    return PunchTemplate(
        made_for=part.key, part_id=part.part_id, face=face, material=material, corner=(d.x0, d.y0),
        toward=toward, size=size, marks=tuple(marks), slip=slip, fence=fence,
    )  # fmt: skip


# Assembly ---------------------------------------------------------------------------------------------


@dataclass(eq=False, kw_only=True)
class SquaringCorner(PrintedTool):
    """An inside corner block. Clamp both tubes to its two outer faces, then drill and rivet the gusset.

    The corner stands on the build plate on its triangle. ``side_a`` faces +X and ``side_b`` faces +Y.
    """

    leg: float = 100.0  # mm along each tube
    height: float = 50.0
    wall: float = 12.0

    why: ClassVar[str] = (
        "Holds two tubes square while both hands are busy. A print is only square to about 0.1 degree, so "
        "still compare the diagonals of the finished frame."
    )

    def interfaces(self) -> Mapping[str, Interface]:
        middle, z = -self.leg / 2, self.height / 2
        return {
            "side_a": Interface("side_a", Frame.looking((0, middle, z), "+X"), Face(self.leg, self.height)),
            "side_b": Interface("side_b", Frame.looking((middle, 0, z), "+Y"), Face(self.leg, self.height)),
        }

    def build(self, lod: LOD) -> Body:
        from build123d import Polygon, extrude

        me, n, w, h = Frame.identity(), -self.leg, -self.wall, self.height
        web = extrude(Polygon((0, 0), (n, 0), (0, n), align=None), 6.0)
        body = join([box(me, (n, 0), (w, 0), (0, h)), box(me, (w, 0), (n, 0), (0, h)), web])
        # A flat at the corner clears gussets, burrs and rivet tails.
        nose = Frame.at(0, 0, 0).turned(45)
        cuts: list[Any] = [box(nose, (-6, 20), (-30, 30), (-1, h + 1))]
        jaw = (6.0 + 8.0, h - 6.0)
        for x in (0.42 * n, 0.8 * n):  # windows for the jaw of a C-clamp
            half = 0.1 * self.leg
            cuts.append(box(me, (x - half, x + half), (w - 1, w + 5), jaw))
            cuts.append(box(me, (w - 1, w + 5), (x - half, x + half), jaw))
        at = Frame.at(0.36 * n, 0.36 * n, 6.0).turned(-45)
        text = engrave(["SQUARE", f"{self.leg:g} MM"], at, (0.5 * self.leg, 22), 7.0)
        return body - (cuts + text if self.engraved else cuts)


@dataclass(eq=False, kw_only=True)
class BearingPressTool(PrintedTool):
    """A drift that pushes a bearing into its hole by the outer ring only.

    Pushing on the inner ring sends the force through the balls and dents the races. ``ring`` is the width
    of the outer ring's face. No supplier publishes it, so measure it on the bearing with calipers.
    """

    bearing: Bearing
    ring: float | None = None
    slip: float = 0.3

    why: ClassVar[str] = (
        "Keeps the push on the outer ring and square to the hole, which a socket rarely does."
    )

    def __post_init__(self) -> None:
        if self.ring is None:
            raise MissingDataError(
                "the width of the bearing's outer ring; measure it and pass ring=<mm>",
                self.bearing.description,
            )
        if not 0.5 <= self.ring < (self.bearing.od - self.bearing.bore_size.envelope) / 2:
            raise FabError(f"ring={self.ring:g} mm does not fit between this bearing's bore and its outside")

    def interfaces(self) -> Mapping[str, Interface]:
        """``push`` meets the bearing's outer ring. ``pilot`` goes into its bore."""
        down = Frame.identity().flipped()
        return {
            "push": Interface("push", down, Face(self.bearing.od, self.bearing.od), "outer ring only"),
            "pilot": Interface("pilot", down, Shaft(Profile.ROUND, self._pilot, self._pilot_length)),
        }

    @property
    def _pilot(self) -> float:
        """The pilot is round. In a hex bore it touches the flats."""
        return self.bearing.bore_size.size - self.slip

    @property
    def _pilot_length(self) -> float:
        return 0.6 * self.bearing.width

    def print_frame(self) -> Frame:
        return Frame.rotation("+X", 180)

    def build(self, lod: LOD) -> Body:
        assert self.ring is not None
        me, od, relief = Frame.identity(), self.bearing.od, 1.5
        body = rod(me, od - 0.5, (0, 32))
        body = body - rod(me, od - 2 * self.ring, (-1, relief))
        body = body + rod(me, self._pilot, (-self._pilot_length, relief + 0.5))
        lines = ["OUTER", "RING", f"{od:.2f}"]
        return (
            body - engrave(lines, Frame.at(z=32), (0.72 * od, 0.72 * od), 6.0, 3.0) if self.engraved else body
        )


@dataclass(eq=False, kw_only=True)
class SpacingGauge(PrintedTool):
    """A two-ended gauge for the gap between two rollers, or a roller and a plate.

    The GO end must slide in. The NO GO end must not.
    """

    gap: float
    tolerance: float = 0.5

    why: ClassVar[str] = (
        "Compression decides how a roller grips, and a gap between two curves is hard to measure."
    )

    def __post_init__(self) -> None:
        if self.gap - self.tolerance < 8 or self.tolerance <= 0:
            raise FabError("the gauge needs a gap of at least 8 mm and a tolerance above zero")

    @classmethod
    def between_rollers(
        cls, centers: float, diameters: tuple[float, float], tolerance: float = 0.5
    ) -> SpacingGauge:
        """For two rollers whose shafts are ``centers`` mm apart."""
        return cls(gap=centers - sum(diameters) / 2, tolerance=tolerance)

    @property
    def go(self) -> float:
        return self.gap - self.tolerance

    @property
    def no_go(self) -> float:
        return self.gap + self.tolerance

    def interfaces(self) -> Mapping[str, Interface]:
        out = {}
        for name, size, x in (("go", self.go, -30.0), ("no_go", self.no_go, 30.0)):
            out[f"{name}_top"] = Interface(f"{name}_top", Frame.looking((x, size / 2, 3), "+Y"), Face(30, 6))
            out[f"{name}_bottom"] = Interface(
                f"{name}_bottom", Frame.looking((x, -size / 2, 3), "-Y"), Face(30, 6)
            )
        return out

    def build(self, lod: LOD) -> Body:
        me, neck = Frame.identity(), min(self.go - 3, 30.0) / 2
        body = join(
            [
                box(me, (-45, -15), (-self.go / 2, self.go / 2), (0, 6)),
                box(me, (15, 45), (-self.no_go / 2, self.no_go / 2), (0, 6)),
                box(me, (-16, 16), (-neck, neck), (0, 6)),
            ]
        )
        text = engrave(["GO", f"{self.go:.1f}"], Frame.at(-30, 0, 6), (26, self.go - 2), 6.0, 2.5)
        text += engrave(["NO GO", f"{self.no_go:.1f}"], Frame.at(30, 0, 6), (26, self.no_go - 2), 6.0, 2.5)
        return body - text if self.engraved else body


@dataclass(eq=False, kw_only=True)
class PocketCoupon(PrintedTool):
    """A strip of bushing pockets, each a little larger than the last, to find the fit that holds.

    No source says how tight a steel bushing should be in printed plastic. Print this first. Press the
    bushing into each pocket, and put the clearance of the best one into ``team/profile.yaml`` as
    ``clearance_press_mm``.
    """

    bushing: DrillBushing
    clearances: tuple[float, ...] = (-0.10, -0.05, 0.0, 0.05, 0.10, 0.15, 0.20)

    why: ClassVar[str] = "Ten minutes of printing settles a fit that would otherwise spoil a whole guide."

    @property
    def pitch(self) -> float:
        return self.bushing.body + 8.0

    def interfaces(self) -> Mapping[str, Interface]:
        top = self.bushing.length + 2.6
        return {
            f"pocket{i}": Interface(
                f"pocket{i}", Frame.at(i * self.pitch - self.pitch, 0, top).flipped(),
                Bore(Profile.ROUND, self.bushing.body + c, self.bushing.length),
            )
            for i, c in enumerate(self.clearances, 1)
        }  # fmt: skip

    def print_frame(self) -> Frame:
        """Pockets down, the way a guide prints them."""
        return Frame.rotation("+X", 180)

    def build(self, lod: LOD) -> Body:
        b, top = self.bushing, self.bushing.length + 2.6
        r = b.body / 2 + 4
        x = (-r, (len(self.clearances) - 1) * self.pitch + r)
        cuts: list[Any] = []
        for i, c in enumerate(self.clearances):
            at, wide, narrow = Frame.at(i * self.pitch), b.body + c, b.bore + 1.8
            slope, floor = (wide - narrow) / 2, top - b.length
            cuts += [rod(at, wide, (floor, top + 1)), cone(at, narrow, wide, (floor - slope, floor))]
            cuts.append(rod(at, narrow, (-1, floor)))
            if self.engraved:
                cuts += engrave([f"{c:+.2f}"], at.shifted(y=-r - 3.5, z=top), (self.pitch - 2, 6), 4.5, 2.5)
        return box(Frame.identity(), x, (-r - 7, r), (0, top)) - cuts


__all__ = [
    "BearingPressTool", "MarkingTool", "MiterGuide", "PocketCoupon", "PunchTemplate", "SpacingGauge",
    "SquaringCorner", "miter_guide", "punch_template",
]  # fmt: skip
