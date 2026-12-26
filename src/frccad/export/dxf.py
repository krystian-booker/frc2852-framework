"""Full-size DXF drawings of flat plates, for paper templates or for a shop that cuts sheet.

Example::

    from frccad.export.dxf import write_dxf
    write_dxf(gusset, Path("out/gusset.dxf"))  # 1 drawing unit is 1 mm

The view is from the plate's ``top`` face, with X to the right. Outlines are single closed curves with true
arcs, and holes are true circles, so nothing is broken into short lines. The team has no laser or router:
use the file for a printed template, or to order the plate from a supplier.

Layers: OUTLINE, CUTOUTS, HOLES (through), HOLES_BLIND, HOLES_TAPPED (at tap drill size), CENTERS and
NOTES. Hole positions come from the part's hole list, the same list the drill guides use, and are checked
against the solid.
"""

from __future__ import annotations

import copy
import io
import math
from collections import Counter
from collections.abc import Iterator
from contextlib import contextmanager
from dataclasses import dataclass
from itertools import pairwise
from pathlib import Path
from typing import Any

from frccad.core.features import DrilledHole, made
from frccad.core.frames import Frame
from frccad.core.part import LOD, Part
from frccad.export.step import Exported, ExportError, clean_body, product_name, shape_notes
from frccad.parts.curved_sheet import FlatSheet
from frccad.parts.stock import Plate
from frccad.units import format_length

Point = tuple[float, float]
CURVE_ERROR = 0.005  # mm: how far a polyline may stray from a curve that is not a line or an arc

LAYERS = {  # name -> AutoCAD colour number
    "OUTLINE": 7, "CUTOUTS": 5, "HOLES": 1, "HOLES_BLIND": 6, "HOLES_TAPPED": 3, "CENTERS": 8, "NOTES": 7,
}  # fmt: skip
LOST = (
    "thickness and hole depth; they are written on the NOTES layer only",
    "parameters, interfaces and hole purposes; the Python source stays the master",
    "saw kerf and cutter size; lines are the finished edge",
)


@dataclass(frozen=True, slots=True)
class Loop:
    """A closed outline. Each corner has a bulge: 0 for a straight side, tan(angle / 4) for an arc.

    A full circle has no corners and gives ``circle`` as (centre x, centre y, radius).
    """

    corners: tuple[tuple[float, float, float], ...] = ()  # x, y, bulge of the side that starts here
    circle: tuple[float, float, float] | None = None

    @property
    def area(self) -> float:
        """Signed area; positive runs counter-clockwise."""
        if self.circle:
            return math.pi * self.circle[2] ** 2
        total = 0.0
        for (x0, y0, bulge), (x1, y1, _) in zip(
            self.corners, self.corners[1:] + self.corners[:1], strict=True
        ):
            total += (x0 * y1 - x1 * y0) / 2
            if bulge:
                angle = 4 * math.atan(bulge)
                radius = math.hypot(x1 - x0, y1 - y0) / (2 * math.sin(angle / 2))
                total += radius**2 * (angle - math.sin(angle)) / 2
        return total


@dataclass(frozen=True, slots=True)
class FlatHole:
    x: float
    y: float
    diameter: float
    layer: str
    label: str  # "5 mm hole through", "10-32 tapped through (4.04 mm drill)"


@dataclass(frozen=True, slots=True)
class Profile:
    """A flat plate as seen from its ``top`` face, in mm."""

    outline: Loop
    cutouts: tuple[Loop, ...]
    holes: tuple[FlatHole, ...]
    thickness: float
    low: Point  # corners of the box around the plate
    high: Point
    notes: tuple[str, ...]


def flat_profile(part: Part) -> Profile:
    """The plate's outline, cutouts and holes, checked against what the part asks for.

    Raises ``ExportError`` when the part is not a flat plate, or when its solid lacks a window or a hole. A
    sheet that its screws hold in a curve is drawn flat.
    """
    plate = made(part)
    plate = plate and plate.as_cut()
    if plate is None or "top" not in plate.faces():
        raise ExportError(f"{part.description} is not a plate with a 'top' face, so it has no flat profile")
    blank = copy.copy(plate)
    blank.holes = []
    to_flat = plate.faces()["top"].inverse()
    body = clean_body(blank, LOD.MECHANICAL).moved(to_flat.to_location())
    tops = [f for f in body.faces() if _is_top(f)]
    box = body.bounding_box()
    low, high, thickness = (box.min.X, box.min.Y), (box.max.X, box.max.Y), -float(box.min.Z)
    if len(tops) != 1 or abs(body.volume - tops[0].area * thickness) > 1e-5 * body.volume:
        raise ExportError(
            f"{part.description} is not one flat plate of even thickness; export it as STEP instead"
        )
    notes = [plate.how_it_curves] if isinstance(plate, FlatSheet) else []
    face = tops[0]
    outline = _loop(face.outer_wire(), notes)
    cutouts = tuple(_loop(w, notes) for w in face.inner_wires())
    if abs(abs(outline.area) - sum(abs(c.area) for c in cutouts) - face.area) > 1e-4 * face.area:
        raise ExportError(f"the drawn outline of {part.description} does not enclose the plate's area")
    if isinstance(plate, Plate):
        notes += _windows(plate, face, cutouts)
        # A window that reaches the edge changes the outline; _windows has a note for that.
        differs = abs(abs(outline.area) - _asked_area(plate)) > 1e-3 * face.area
        if differs and len(cutouts) == len(plate.cutouts):
            notes.append("the outline is not the one that 'size' or 'outline' asks for; check it")
    holes, sizes = [], []
    solid = plate.shape().moved(to_flat.to_location())
    for h in plate.holes:
        seat = to_flat @ plate.faces()[h.face].shifted(h.x, h.y)
        if abs(seat.z_axis[2]) < 0.999:
            notes.append(f"a hole in face {h.face} is not shown, because it is drilled into the edge")
            continue
        depth = thickness if h.hole.depth is None else min(h.hole.depth, thickness)
        if not _is_open(solid, seat, depth):
            raise ExportError(
                f"the hole at x={h.x:g}, y={h.y:g} in the {h.face} face of {part.description} is missing "
                f"from its solid; correct the part's build() before making it"
            )
        sizes.append(math.pi * h.hole.diameter**2 / 4 * depth)
        holes.append(_flat_hole(h, (seat.origin[0], seat.origin[1]), depth, thickness))
    # A hole on an edge or a window removes less than its own volume.
    if abs(body.volume - sum(sizes) - solid.volume) > 1e-7 * body.volume + 1e-3 * min(sizes, default=0):
        notes.append("some holes overlap each other, an edge or a cutout; check them before cutting")
    order = sorted(holes, key=lambda h: (h.layer, h.diameter, h.x, h.y))
    return Profile(outline, cutouts, tuple(order), thickness, low, high, tuple(dict.fromkeys(notes)))


def _windows(plate: Plate, face: Any, drawn: tuple[Loop, ...]) -> list[str]:
    """Compare the windows in the drawing with those the part asks for."""
    from build123d import Face, Polygon

    asked = [abs(Loop(corners=tuple((x, y, 0.0) for x, y in c)).area) for c in plate.cutouts]
    for corners in plate.cutouts:
        left = face & Face(Polygon(*corners, align=None).wire())
        if left is not None and sum(f.area for f in left.faces()) > 1e-3:
            x, y = corners[0]
            raise ExportError(
                f"the window of {plate.description} with a corner at x={x:g}, y={y:g} is not cut out of its "
                f"solid; correct the part's build() before making it"
            )
    same = len(asked) == len(drawn) and all(
        abs(a - abs(d.area)) < 1e-4 * a
        for a, d in zip(sorted(asked), sorted(drawn, key=lambda d: abs(d.area)), strict=True)
    )
    if same:
        return []
    return [
        f"the part asks for {len(asked)} windows and the drawing has {len(drawn)}: some overlap or reach an "
        f"edge; check that this is wanted"
    ]


def _asked_area(plate: Plate) -> float:
    """The area inside the asked outline. Rounding a corner that turns by ``t`` takes r^2 (tan(t/2) - t/2)."""
    area, taken = 0.0, 0.0
    corners = plate.outline
    for a, b, c in zip(corners[-1:] + corners[:-1], corners, corners[1:] + corners[:1], strict=True):
        area += (b[0] * c[1] - c[0] * b[1]) / 2
        before, after = (math.atan2(q[1] - p[1], q[0] - p[0]) for p, q in ((a, b), (b, c)))
        turn = math.remainder(after - before, 2 * math.pi)
        taken += math.tan(turn / 2) - turn / 2
    return area - plate.corner_radius**2 * taken


def _is_open(solid: Any, seat: Frame, depth: float) -> bool:
    """Whether a hole's centre line is empty from its face to its full depth."""
    from build123d import Vector

    return not any(solid.is_inside(Vector(*seat.point((0, 0, -t * depth)))) for t in (0.02, 0.5, 0.98))


def write_dxf(part: Part, path: Path) -> Exported:
    """Write the plate's profile at full size, then read it back and compare it."""
    profile = flat_profile(part)
    with _fixed_dates():
        _save(_drawing(part, profile), path)
    _compare(path, part, profile)
    return Exported(
        path, "DXF R2010, mm, full size", 1, LOST, (*profile.notes, *shape_notes([part], LOD.MECHANICAL))
    )


def _drawing(part: Part, profile: Profile) -> Any:
    from ezdxf.filemanagement import new

    document = new("R2010")
    document.header["$INSUNITS"] = 4  # millimetres
    document.header["$MEASUREMENT"] = 1
    document.header["$LUNITS"] = 2
    for name, color in LAYERS.items():
        document.layers.add(name, color=color)
    space = document.modelspace()
    for loop, layer in ((profile.outline, "OUTLINE"), *((c, "CUTOUTS") for c in profile.cutouts)):
        if loop.circle:
            x, y, radius = loop.circle
            space.add_circle((x, y), radius, dxfattribs={"layer": layer})
        else:
            space.add_lwpolyline(loop.corners, format="xyb", close=True, dxfattribs={"layer": layer})
    for h in profile.holes:
        space.add_circle((h.x, h.y), h.diameter / 2, dxfattribs={"layer": h.layer})
        for dx, dy in ((1.5, 0.0), (0.0, 1.5)):
            space.add_line((h.x - dx, h.y - dy), (h.x + dx, h.y + dy), dxfattribs={"layer": "CENTERS"})
    _write_notes(space, part, profile)
    for name in sorted(document.entitydb.dxf_types_in_use()):  # otherwise listed in random order
        document.classes.add_class(name)
    return document


def _is_top(face: Any) -> bool:
    from build123d import GeomType

    return (
        face.geom_type == GeomType.PLANE
        and face.normal_at().Z > 0.9999
        and abs(face.center().Z) < 1e-6  # the top face is at z=0 after the move
    )


def _flat_hole(h: DrilledHole, at: Point, depth: float, thickness: float) -> FlatHole:
    through = depth >= thickness - 1e-6
    reach = "through" if through else f"{_mm(depth)} deep from the {h.face} face"
    if h.hole.thread:
        text = f"{h.hole.thread} tapped {reach} ({_mm(h.hole.diameter)} drill)"
        return FlatHole(*at, h.hole.diameter, "HOLES_TAPPED", text)
    layer = "HOLES" if through else "HOLES_BLIND"
    return FlatHole(*at, h.hole.diameter, layer, f"{_mm(h.hole.diameter)} hole {reach}")


def _mm(length: float) -> str:
    return f"{round(length, 3):g} mm"


def _loop(wire: Any, notes: list[str]) -> Loop:
    """A wire's edges, joined end to end into one closed curve."""
    from build123d import GeomType

    edges = list(wire.edges())
    if len(edges) == 1 and edges[0].geom_type == GeomType.CIRCLE:
        center = edges[0].arc_center
        return Loop(circle=(center.X, center.Y, edges[0].radius))
    sides: list[list[tuple[float, float, float]]] = []
    for edge in edges:
        if edge.geom_type == GeomType.LINE:
            sides.append([(*_at(edge, 0), 0.0), (*_at(edge, 1), 0.0)])
        elif edge.geom_type == GeomType.CIRCLE:
            a, middle, b = (_at(edge, t) for t in (0, 0.5, 1))
            sides.append([(*a, _bulge(a, middle, b)), (*b, 0.0)])
        else:
            sides.append(_sampled(edge))
            notes.append(f"curved edges other than arcs are drawn as short lines, within {CURVE_ERROR} mm")
    chain = sides.pop(0)
    while sides:
        end = chain[-1]
        k, reverse = min(
            ((i, r) for i in range(len(sides)) for r in (False, True)),
            key=lambda pick: math.dist(end[:2], sides[pick[0]][-1 if pick[1] else 0][:2]),
        )
        side = _reversed(sides.pop(k)) if reverse else sides.pop(k)
        if math.dist(end[:2], side[0][:2]) > 1e-3:
            raise ExportError("the outline has a gap in it")
        chain = chain[:-1] + side
    if math.dist(chain[0][:2], chain[-1][:2]) > 1e-3:
        raise ExportError("the outline does not close")
    return Loop(corners=tuple(chain[:-1]))


def _at(edge: Any, t: float) -> Point:
    p = edge @ t
    return p.X, p.Y


def _reversed(side: list[tuple[float, float, float]]) -> list[tuple[float, float, float]]:
    """The same side walked the other way. The bulge belongs to the start of a side and changes sign."""
    back = side[::-1]
    bulges = [-b for _, _, b in side[:-1]][::-1]
    return [(x, y, b) for (x, y, _), b in zip(back, [*bulges, 0.0], strict=True)]


def _bulge(a: Point, middle: Point, b: Point) -> float:
    """tan(angle / 4) of the arc through three points; positive when it turns counter-clockwise."""
    cx, cy = b[0] - a[0], b[1] - a[1]
    sx, sy = middle[0] - (a[0] + b[0]) / 2, middle[1] - (a[1] + b[1]) / 2
    size = 2 * math.hypot(sx, sy) / math.hypot(cx, cy)
    return -math.copysign(size, cx * sy - cy * sx)


def _sampled(edge: Any) -> list[tuple[float, float, float]]:
    n = 4
    points: list[Point] = []
    gaps = [math.inf]
    while max(gaps) > CURVE_ERROR and n < 4096:
        n *= 2
        points = [_at(edge, i / n) for i in range(n + 1)]
        gaps = [
            math.dist(_at(edge, (i + 0.5) / n), ((p[0] + q[0]) / 2, (p[1] + q[1]) / 2))
            for i, (p, q) in enumerate(pairwise(points))
        ]
    return [(x, y, 0.0) for x, y in points]


def _write_notes(space: Any, part: Part, profile: Profile) -> None:
    """Text below the plate, and a line of known length to check the printer's scale."""
    left, bottom = profile.low
    plate = made(part)
    material = plate.material if plate else ""
    counts = Counter((h.label, h.layer) for h in profile.holes)
    lines = [
        product_name(part),
        f"{material}, {format_length(profile.thickness)} thick, seen from the top face",
        *(f"{n} x {label}" for (label, _), n in sorted(counts.items())),
        *profile.notes,
        "The line below is 100 mm long. Measure it before using a printed copy.",
    ]
    y = bottom - 12.0
    look = {"layer": "NOTES"}
    for text in lines:
        space.add_text(text, height=4.0, dxfattribs=look).set_placement((left, y))
        y -= 7.0
    space.add_line((left, y), (left + 100, y), dxfattribs=look)
    for x in (left, left + 100):
        space.add_line((x, y - 2), (x, y + 2), dxfattribs=look)


@contextmanager
def _fixed_dates() -> Iterator[None]:
    """Fixed dates and ids in place of the clock and random numbers, so equal plates give equal files."""
    from ezdxf._options import options

    before = options.write_fixed_meta_data_for_testing
    options.write_fixed_meta_data_for_testing = True
    try:
        yield
    finally:
        options.write_fixed_meta_data_for_testing = before


def _save(document: Any, path: Path) -> None:
    text = io.StringIO()
    document.write(text)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(path.name + ".tmp")
    temporary.write_text(text.getvalue(), encoding="utf-8", newline="")
    temporary.replace(path)


def _compare(path: Path, part: Part, profile: Profile) -> None:
    """Raise unless the file, as another program reads it, encloses the area of the solid's own face."""
    from ezdxf.filemanagement import readfile

    space = readfile(path).modelspace()
    circles = {name: list(space.query(f'CIRCLE[layer=="{name}"]')) for name in LAYERS}
    lines = {name: list(space.query(f'LWPOLYLINE[layer=="{name}"]')) for name in LAYERS}

    def area(name: str) -> float:
        round_ones = sum(math.pi * c.dxf.radius**2 for c in circles[name])
        return round_ones + sum(
            abs(Loop(corners=tuple(p.get_points("xyb"))).area)  # type: ignore[arg-type]
            for p in lines[name]
        )

    drawn = area("OUTLINE") - area("CUTOUTS")
    wanted = abs(profile.outline.area) - sum(abs(c.area) for c in profile.cutouts)
    holes = sum(len(circles[n]) for n in ("HOLES", "HOLES_BLIND", "HOLES_TAPPED"))
    if abs(drawn - wanted) > 1e-4 * wanted or holes != len(profile.holes):
        path.unlink(missing_ok=True)
        raise ExportError(f"{path.name} did not match {part.description} when read back, so it was removed")
