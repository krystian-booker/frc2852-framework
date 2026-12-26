"""Working out which guides a part needs: which faces, how many pieces, and which bushings."""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass, replace
from typing import Any

import numpy as np

from frccad.catalog.registry import component
from frccad.checks.manufacturing import (
    LARGE_HOLE,
    Circle,
    Line,
    drill_reach,
    face_outline,
    has_metal,
    is_outside,
    point_length,
)
from frccad.core.features import DrilledHole, MadePart
from frccad.core.frames import Frame
from frccad.fab.guides import (
    EAR,
    EDGE,
    LAND,
    LEDGE,
    MIN_WEB,
    PAD,
    SIDE,
    STOP,
    DrillGuide,
    PlateGuide,
    Setup,
    ShaftGuide,
    Station,
    Style,
    TubeGuide,
    Use,
)
from frccad.fab.shop import (
    DrillBushing,
    FabError,
    HolesTooCloseError,
    bushing_choices,
    datum,
    hole_table,
    is_drilled_with_guide,
    pilot_choices,
)
from frccad.team.profile import Printer, TeamProfile, load_profile
from frccad.units import inch, to_inch
from frccad.values import MissingDataError

LEAD = 14.0  # mm from a guide's own start to its first bushing, when it has no end stop
OPPOSITE = {"top": "bottom", "bottom": "top", "left": "right", "right": "left"}


@dataclass(frozen=True, slots=True)
class Shot:
    """One push of the drill: a hole as seen from the face it is drilled from."""

    tag: str
    face: str
    x: float
    y: float
    hole: DrilledHole


def drill_guides(
    part: MadePart,
    *,
    faces: Sequence[str] | None = None,
    skip: Sequence[str] = (),
    style: Style = "clip_on",
    together: bool = False,
    team: TeamProfile | None = None,
    material: str = "PETG",
) -> list[DrillGuide]:
    """The printed guides that drill a part's holes.

    ``faces`` limits the work to some faces, and ``skip`` leaves out holes by their label in
    ``hole_table(part)``, such as ``["A5"]``. ``style`` applies to tube: ``"clip_on"``, ``"slip_on"`` or
    ``"corner"``. ``together`` puts every face on one guide instead of printing one guide per face.

    A long part gets several guides: one at each end, then guides that are moved along with a pin through
    a hole already drilled. When a repeated pattern allows it, the same guide is moved along again.
    """
    team = team or load_profile()
    printer = max(team.printers, key=lambda p: math.prod(p.build_mm))
    form = str(part.stock().get("form", ""))
    if material not in printer.materials:
        raise FabError(f"{printer.name} does not print {material}; use one of {', '.join(printer.materials)}")
    if not part.holes:
        raise FabError(f"{part.description} has no holes, so it needs no drill guide")
    if unknown := set(faces or ()) - set(part.faces()):
        raise FabError(f"no face named {', '.join(sorted(unknown))}; use {', '.join(part.faces())}")
    if unknown := set(skip) - {r.tag for r in hole_table(part)}:
        raise FabError(f"no hole named {', '.join(sorted(unknown))}; see hole_table(part)")
    _refuse_missing_metal(part, skip)
    job = _Job(part, printer, material, style, frozenset(skip))
    if form == "rectangular tube":
        return _tube(job, faces, together)
    if form == "sheet":
        return _plate(job, faces)
    if "across_flats" in part.stock():
        return _shaft(job, faces)
    raise FabError(f"no drill guide for {form or 'this stock'}; print a paper template instead")


def _refuse_missing_metal(part: MadePart, skip: Sequence[str]) -> None:
    rows = [r for r in hole_table(part) if r.tag not in skip]
    gone = [r.tag for r in rows if not has_metal(part, r.hole)]
    if gone:
        raise FabError(
            f"no metal at the centre of {', '.join(gone)}: it is past an edge or an angled end, or it runs "
            f"into another hole; move it, or leave it out with skip={gone!r}"
        )


@dataclass(frozen=True, slots=True)
class _Job:
    part: MadePart
    printer: Printer
    material: str
    style: Style
    skip: frozenset[str]

    def shots(self) -> list[Shot]:
        return [s for s in shots(self.part) if s.tag not in self.skip]

    @property
    def length(self) -> float:
        return float(self.part.stock()["length"])

    def common(self) -> dict[str, Any]:
        return {
            "made_for": self.part.key, "part_id": self.part.part_id, "material": self.material,
            "press": self.printer.clearance_press_mm, "slip": self.printer.clearance_slip_mm,
        }  # fmt: skip


# Which holes, from which face -------------------------------------------------------------------------


def shots(part: MadePart) -> list[Shot]:
    """Every hole, once for each face it must be drilled from.

    A hole through both walls of a tube is drilled from both faces, unless a normal drill is known to
    reach the far wall through the guide. The drill's lean then never reaches the far wall. A large hole is
    always cut from both faces, because a step drill or hole saw makes one wall at a time.
    """
    out = []
    for row in hole_table(part):
        h = row.hole
        if not is_drilled_with_guide(h):
            continue
        out.append(Shot(row.tag, h.face, h.x, h.y, h))
        if part.stock().get("form") == "rectangular tube" and h.through == "all" and h.hole.depth is None:
            depth = float(part.stock()["height" if h.face in {"top", "bottom"} else "width"])
            if h.hole.diameter > LARGE_HOLE or not _reaches(h.hole.diameter, depth):
                far = part.faces()[h.face].shifted(h.x, h.y, -depth)
                other = OPPOSITE[h.face]
                x, y, _ = part.faces()[other].inverse().point(far.origin)
                out.append(Shot(row.tag, other, round(x, 6), round(y, 6), h))
    return out


def _reaches(diameter: float, depth: float) -> bool:
    try:
        reach = drill_reach(diameter)
    except MissingDataError:
        return False
    guide = inch(0.5) + LEDGE + 2 * diameter
    return guide + depth + point_length(diameter) + 2 <= reach


# Bushings ---------------------------------------------------------------------------------------------

Choice = tuple[DrillBushing, Use]


def choose_bushings(
    points: Sequence[tuple[str, float, float, DrilledHole]], press: float, tags: Sequence[str]
) -> list[Choice]:
    """A bushing for each point (wall, x, y, hole), small enough to leave plastic between neighbours."""
    options: list[list[Choice]] = []
    for _, _, _, h in points:
        exact: list[Choice] = [(b, "drill") for b in bushing_choices(h.hole.diameter)]
        found = exact + [(b, "pilot") for b in pilot_choices(h)]
        longest = max((b.length for b, _ in found if b.length <= inch(0.5) + 0.01), default=0.0)
        found = [c for c in found if abs(c[0].length - longest) < 0.01]
        if not found:
            raise FabError(
                f"no drill bushing in the catalog suits a {h.hole.diameter:.2f} mm hole or its pilot"
            )
        options.append(found)
    pick = [0] * len(points)
    pairs = [
        (i, j)
        for i in range(len(points))
        for j in range(i)
        if points[i][0] == points[j][0] and math.dist(points[i][1:3], points[j][1:3]) < inch(1.25)
    ]
    for i, j in pairs:
        distance = math.dist(points[i][1:3], points[j][1:3])
        while not _apart(options[i][pick[i]][0], options[j][pick[j]][0], distance, press):
            big, other = (i, j) if options[i][pick[i]][0].body >= options[j][pick[j]][0].body else (j, i)
            if not (_smaller(options, pick, big) or _smaller(options, pick, other)):
                raise HolesTooCloseError(tags[j], tags[i], distance)
    # A choice made late can only shrink a bushing, so pairs that passed earlier still pass.
    return [o[k] for o, k in zip(options, pick, strict=True)]


def _apart(a: DrillBushing, b: DrillBushing, distance: float, press: float) -> bool:
    heads = [(p.head or (p.body, 0.0))[0] for p in (a, b)]
    return distance - (a.body + b.body) / 2 - press >= MIN_WEB and distance >= sum(heads) / 2 + 0.3


def _smaller(options: list[list[Choice]], pick: list[int], i: int) -> bool:
    """Move to the next choice that is smaller, and larger in no way. False if there is none."""

    def size(c: Choice) -> tuple[float, float]:
        return c[0].body, (c[0].head or (c[0].body, 0.0))[0]

    body, head = size(options[i][pick[i]])
    for k in range(pick[i] + 1, len(options[i])):
        b, h = size(options[i][k])
        if b <= body and h <= head and (b, h) != (body, head):
            pick[i] = k
            return True
    return False


def _heights(chosen: Sequence[DrillBushing], press: float) -> tuple[float, float]:
    """(chip gap, roof thickness) for a set of bushings."""
    ratio = component("mcmaster.press-fit-drill-bushing").get("chip_clearance_aluminum")
    gap = ratio * max(b.bore for b in chosen)
    ledge = max(max(LEDGE, (b.body + press - b.bore - 1.8) / 2 + 0.6) for b in chosen)
    return round(gap, 2), round(max(b.length for b in chosen) + ledge, 2)


# Splitting a long part --------------------------------------------------------------------------------


@dataclass(frozen=True, slots=True)
class Window:
    """A stretch of the part drilled in one setup. ``origin`` is the guide's X=0 from ``end``."""

    end: str
    origin: float
    locate: str
    chain: int
    shots: tuple[Shot, ...]
    pin: Shot | None = None


def split(items: Sequence[Shot], length: float, room: float) -> list[Window]:
    """Cover every shot with stretches no longer than ``room`` from stop to last bushing."""
    near = [s for s in items if s.x <= room]
    rest = [s for s in items if s.x > room]
    far = [s for s in rest if length - s.x <= room]
    middle = sorted((s for s in rest if length - s.x > room), key=lambda s: (s.x, s.y))
    out = []
    if near:
        out.append(Window("start", 0.0, "stop", 0, tuple(near)))
    if far:
        out.append(Window("end", 0.0, "stop", 0, tuple(far)))
    if middle:
        out += _along(near, middle, room)
    return out


def _along(near: Sequence[Shot], middle: Sequence[Shot], room: float) -> list[Window]:
    """Guides moved along by a pin. Tries equal steps first, so that one print can serve them all."""
    columns = sorted({round(s.x, 3) for s in middle})
    plans = []
    for size in range(1, len(columns) + 1):
        chunks = [columns[i : i + size] for i in range(0, len(columns), size)]
        windows = _chain(near, middle, chunks, room)
        if windows is not None:
            patterns = {_pattern(w) for w in windows}
            plans.append((len(patterns), len(windows), size, windows))
    return min(plans, key=lambda p: p[:3])[3]


def _chain(
    near: Sequence[Shot], middle: Sequence[Shot], chunks: Sequence[Sequence[float]], room: float
) -> list[Window] | None:
    drilled, chain, out = list(near), 0, []
    for chunk in chunks:
        mine = tuple(s for s in middle if chunk[0] - 0.01 <= s.x <= chunk[-1] + 0.01)
        last = max((s.x for s in drilled), default=-math.inf)
        choices = [s for s in drilled if s.x > last - 0.01 and s.hole.hole.diameter <= LARGE_HOLE]
        pin = min(choices, key=lambda s: abs(s.y), default=None)
        if pin is not None and chunk[-1] - pin.x + LEAD <= room:
            chain += 1
            out.append(Window("start", pin.x - LEAD, "pin", chain, mine, pin))
        elif chunk[-1] - chunk[0] + LEAD <= room:
            chain = 0
            out.append(Window("start", chunk[0] - LEAD, "line", 0, mine))
        else:
            return None
        drilled += mine
    return out


def _pattern(w: Window) -> tuple[Any, ...]:
    items = [(round(s.x - w.origin, 3), round(s.y, 3), s.hole.hole.diameter) for s in w.shots]
    pin = (round(w.pin.y, 3), w.pin.hole.hole.diameter) if w.pin else None
    return w.locate, pin, tuple(items)


# Tube -------------------------------------------------------------------------------------------------


def _tube(job: _Job, faces: Sequence[str] | None, together: bool) -> list[DrillGuide]:
    todo = [s for s in job.shots() if faces is None or s.face in faces]
    if not todo:
        raise FabError(f"no holes are drilled from {', '.join(faces or ())}")
    used = [f for f in job.part.faces() if any(s.face == f for s in todo)]
    if faces is not None:
        used = [f for f in faces if f in used]
    groups = [used] if together else [[f] for f in used]
    if job.style == "slip_on" and not together:
        # A sleeve already surrounds the tube, so opposite faces share one.
        groups, left = [], list(used)
        while left:
            f = left.pop(0)
            pair = [f] + [g for g in left if g == OPPOSITE[f]]
            left = [g for g in left if g not in pair]
            groups.append(pair)
    out: list[DrillGuide] = []
    for group in groups:
        main, wall = _main_face(job, group)
        items = [s for s in todo if s.face in group]
        out += _merge([_tube_guide(job, main, wall, w) for w in split(items, job.length, _tube_room(job))])
    return out


def _tube_room(job: _Job) -> float:
    x, y, z = job.printer.build_mm
    bed = z - 4 if job.style == "slip_on" else max(x, y) - 6
    return bed - STOP - PAD - EDGE - 7.0


def _main_face(job: _Job, group: Sequence[str]) -> tuple[str, str]:
    """(face under the roof, face against the datum wall) for a guide that serves these faces."""
    usual = {f: datum(job.part, f).edge for f in group}
    if len(group) == 1:
        return group[0], usual[group[0]]
    if job.style != "slip_on":
        sides = [(f, g) for f in group for g in group if g not in {f, OPPOSITE[f]}]
        if len(group) > 2 or not sides:
            raise FabError(
                f"a {job.style} guide cannot hold bushings on {' and '.join(group)}; use style='slip_on', "
                "or leave together=False to print one guide per face"
            )
        return next(((f, g) for f, g in sides if usual[f] == g), sides[0])
    return group[0], usual[group[0]]


def tube_variation(size: float) -> float:
    """How far the outside of extruded tube may be from its nominal size, away from the corners.

    The catalog holds the table for 1 x 2 in tube. Its 1 in and 2 in rows are used for those sizes only.
    """
    table = component("generic.extruded-tube-1x2-tolerance")
    inches = to_inch(size)
    if abs(inches - round(inches)) > 0.01 or round(inches) not in {1, 2}:
        raise MissingDataError(f"the size tolerance of {inches:g} in tube", table.id)
    return table.get(f"width_{round(inches)}in_mid_face")


def _tube_guide(job: _Job, main: str, wall: str, window: Window) -> TubeGuide:
    part, faces = job.part, job.part.faces()
    stock = part.stock()
    upright = main in {"top", "bottom"}
    across, depth = (
        float(stock["width" if upright else "height"]),
        float(stock["height" if upright else "width"]),
    )
    has_stop = window.locate == "stop"
    side = 1 if sum(a * b for a, b in zip(faces[wall].z_axis, faces[main].y_axis, strict=True)) > 0 else -1
    if window.end == "end":
        side = -side
    blank = TubeGuide(
        **job.common(), stations=(), setups=(), chip_gap=0, roof=0, style=job.style, across=across,
        depth=depth,
        datum_wall="+Y" if side > 0 else "-Y", datum_face=wall, span=0, has_stop=has_stop,
        slack=round(max(tube_variation(across), tube_variation(depth)) + inch(0.010), 3),
    )  # fmt: skip
    setup = _setup(main, window)
    items = ([window.pin] if window.pin else []) + list(window.shots)
    stations, tags = _stations(job, blank, setup, items, pins=1 if window.pin else 0)
    gap, roof = _heights([s.part for s in stations], blank.press)
    edge = max(s.x + (s.part.body + blank.press) / 2 + EDGE for s in stations)
    span = round(edge + PAD, 2)
    ears: tuple[float, ...] = ()
    if job.style != "corner":
        ears = (span - PAD / 2,) if span < 2 * EAR + 14 else (EAR / 2, span - PAD / 2)
    return replace(
        blank, stations=stations, setups=(replace(setup, tags=tags),), chip_gap=gap, roof=roof, span=span,
        screws=ears,
    )  # fmt: skip


def _setup(face: str, w: Window) -> Setup:
    end, locate = w.end, w.locate
    assert end in {"start", "end"}
    assert locate in {"stop", "pin", "line"}
    return Setup(face, end, round(w.origin, 6), locate, w.chain)  # type: ignore[arg-type]


def _stations(
    job: _Job, guide: DrillGuide, setup: Setup, items: Sequence[Shot], pins: int
) -> tuple[tuple[Station, ...], tuple[str, ...]]:
    """Turn holes on the part into bushing positions in the guide, through frames and not by hand."""
    into = guide.place(job.part, setup)
    points = []
    for s in items:
        hole = job.part.faces()[s.face].shifted(s.x, s.y)
        points.append((*_on_wall(guide, into, hole), s.hole))
    tags = tuple(s.tag for s in items)
    chosen = choose_bushings(points, guide.press, tags)
    stations = [
        Station(
            wall, round(x, 6), round(y, 6), h.hole.diameter, b.part_number or "", "pin" if i < pins else use
        )
        for i, ((wall, x, y, h), (b, use)) in enumerate(zip(points, chosen, strict=True))
    ]
    return tuple(stations), tags


def _on_wall(guide: DrillGuide, into: Frame, hole: Frame) -> tuple[str, float, float]:
    """The guide wall that lies over a hole, and the hole's place on it."""
    walls = ("+Z", "-Z", "+Y", "-Y") if isinstance(guide, TubeGuide) else ("+Z",)
    for wall in walls:
        frame = into @ guide.wall_frame(wall)
        x, y, z = frame.inverse().point(hole.origin)
        if abs(z) < 0.01 and np.dot(frame.z_axis, hole.z_axis) > 0.999:
            return wall, x, y
    raise FabError("a hole is not on any face that this guide covers")


def _merge(guides: Sequence[DrillGuide]) -> list[DrillGuide]:
    """Guides that would print the same become one guide with several setups."""
    out: dict[Any, DrillGuide] = {}
    for g in guides:
        kind = (
            tuple(s.signature for s in g.stations),
            getattr(g, "datum_wall", ""),
            g.setups[0].locate,
            g.top,
            getattr(g, "peep", 0.0),
            getattr(g, "span", 0.0),
        )
        if kind in out:
            out[kind] = replace(out[kind], setups=out[kind].setups + g.setups)
        else:
            out[kind] = g
    return list(out.values())


# Shaft ------------------------------------------------------------------------------------------------


def _shaft(job: _Job, faces: Sequence[str] | None) -> list[DrillGuide]:
    todo = [s for s in job.shots() if faces is None or s.face in faces]
    if not todo:
        raise FabError(f"no holes are drilled from {', '.join(faces or ())}")
    room = max(job.printer.build_mm[:2]) - 6 - STOP - PAD - EDGE - 7.0
    out: list[DrillGuide] = []
    for face in dict.fromkeys(s.face for s in todo):
        for w in split([s for s in todo if s.face == face], job.length, room):
            out.append(_shaft_guide(job, face, w))
    return _merge(out)


def _shaft_guide(job: _Job, face: str, window: Window) -> ShaftGuide:
    flats = float(job.part.stock()["across_flats"])
    turned = getattr(job.part, f"{window.end}_turn", None)
    blank = ShaftGuide(
        **job.common(), stations=(), setups=(), chip_gap=0, roof=0, across_flats=flats, span=0,
        has_stop=window.locate == "stop", screws=(),
        peep=round(0.55 * (turned.diameter if turned else flats), 2),
    )  # fmt: skip
    setup = _setup(face, window)
    items = ([window.pin] if window.pin else []) + list(window.shots)
    stations, tags = _stations(job, blank, setup, items, pins=1 if window.pin else 0)
    gap, roof = _heights([s.part for s in stations], blank.press)
    clear = (turned.length if turned and blank.has_stop else 0.0) + 2 * PAD
    edge = max(s.x + (s.part.body + blank.press) / 2 + EDGE for s in stations)
    span = round(max(edge + PAD, clear), 2)
    return replace(
        blank, stations=stations, setups=(replace(setup, tags=tags),), chip_gap=gap, roof=roof, span=span,
        screws=(span - PAD / 2,),
    )  # fmt: skip


# Plate ------------------------------------------------------------------------------------------------


def _plate(job: _Job, faces: Sequence[str] | None) -> list[DrillGuide]:
    out: list[DrillGuide] = []
    todo = job.shots()  # through holes are all drilled from the top
    for face in dict.fromkeys(s.face for s in todo):
        items = [s for s in todo if s.face == face]
        if faces is None or face in faces:
            out.append(_plate_guide(job, face, items))
    if not out:
        raise FabError(f"no holes are drilled from {', '.join(faces or ())}; through holes use the top face")
    return out


def _plate_guide(job: _Job, face: str, items: Sequence[Shot]) -> PlateGuide:
    corner, toward = _datum_corner(job.part, face, items)
    blank = PlateGuide(
        **job.common(), stations=(), setups=(), chip_gap=0, roof=0, corner=corner, toward=toward, size=(0, 0),
        thickness=float(job.part.stock()["thickness"]),
    )  # fmt: skip
    setup = Setup(face)
    points = [("+Z", s.x, s.y, s.hole) for s in items]
    chosen = choose_bushings(points, blank.press, [s.tag for s in items])
    stations = tuple(
        Station("+Z", s.x, s.y, s.hole.hole.diameter, b.part_number or "", use)
        for s, (b, use) in zip(items, chosen, strict=True)
    )
    gap, roof = _heights([s.part for s in stations], blank.press)
    radius = max(s.part.body for s in stations) / 2 + EDGE + LAND
    need = [max(toward[k] * ((s.x, s.y)[k] - corner[k]) for s in stations) + radius for k in (0, 1)]
    for grow in ((0.0, 0.0), (PAD, 0.0), (0.0, PAD), (PAD, PAD)):
        size = (round(max(need[0] + grow[0], 2 * PAD), 2), round(max(need[1] + grow[1], PAD), 2))
        pads = _pads(job.part, face, stations, corner, toward, size)
        if pads:
            break
    bed = sorted(job.printer.build_mm[:2])
    if not all(s + SIDE <= room - 6 for s, room in zip(sorted(size), bed, strict=True)):
        raise FabError(
            f"a guide for {job.part.description} would be {size[0]:.0f} x {size[1]:.0f} mm, too big for "
            f"{job.printer.name}; use a paper template, or split the plate"
        )
    return replace(
        blank, stations=stations, setups=(replace(setup, tags=tuple(s.tag for s in items)),), chip_gap=gap,
        roof=roof, size=size, pads=pads,
    )  # fmt: skip


def _datum_corner(
    part: MadePart, face: str, items: Sequence[Shot]
) -> tuple[tuple[float, float], tuple[int, int]]:
    """The corner whose two edges are longest, preferring the one the drawing measures from."""
    lines = [e for e in face_outline(part, face) if isinstance(e, Line)]
    xs = [p[0] for e in lines for p in (e.a, e.b)]
    ys = [p[1] for e in lines for p in (e.a, e.b)]
    usual = datum(part, face)
    best: tuple[float, tuple[float, float], tuple[int, int]] | None = None
    for x, i in ((min(xs), 1), (max(xs), -1)):
        for y, j in ((min(ys), 1), (max(ys), -1)):
            along_x = sum(abs(e.a[0] - e.b[0]) for e in lines if max(abs(e.a[1] - y), abs(e.b[1] - y)) < 0.01)
            along_y = sum(abs(e.a[1] - e.b[1]) for e in lines if max(abs(e.a[0] - x), abs(e.b[0] - x)) < 0.01)
            score = min(along_x, along_y)
            if score >= 15 and (x, y) == (usual.x0, usual.y0):
                score = math.inf  # one datum on the drawing and on the guide
            if best is None or score > best[0]:
                best = (score, (x, y), (i, j))
    if best is None or best[0] < 15:
        raise FabError(
            f"{part.description} has no two straight edges at a right angle to push a guide against; "
            "use a paper template"
        )
    return best[1], best[2]


def _pads(
    part: MadePart,
    face: str,
    stations: Sequence[Station],
    corner: tuple[float, float],
    toward: tuple[int, int],
    size: tuple[float, float],
) -> tuple[tuple[float, float], ...]:
    """Up to two places where a clamp foot fits on the roof with the plate underneath."""
    lines = [e for e in face_outline(part, face) if isinstance(e, Line)]
    circles = [e for e in face_outline(part, face) if isinstance(e, Circle)]
    foot = PAD / 2 - 2
    spots = []
    for a in np.arange(foot, size[0] - foot + 0.1, 3.0):
        for b in np.arange(foot, size[1] - foot + 0.1, 3.0):
            x, y = corner[0] + toward[0] * float(a), corner[1] + toward[1] * float(b)
            room = min(
                math.hypot(s.x - x, s.y - y) - (s.part.head or (s.part.body, 0))[0] / 2 for s in stations
            )
            solid = not is_outside(lines, x, y) and all(
                math.hypot(c.center[0] - x, c.center[1] - y) > c.radius for c in circles
            )
            if room >= foot and solid:
                spots.append((room, x, y))
    if not spots:
        return ()
    first = max(spots)
    others = [s for s in spots if math.hypot(s[1] - first[1], s[2] - first[2]) > 2 * PAD]
    chosen = [first] + ([max(others, key=lambda s: math.dist(s[1:], first[1:]))] if others else [])
    return tuple((round(x, 2), round(y, 2)) for _, x, y in chosen)


__all__ = ["Shot", "Window", "choose_bushings", "drill_guides", "shots", "split", "tube_variation"]
