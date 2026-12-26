"""Working out which guides a part needs: which faces, how many pieces, and which bushings."""

from __future__ import annotations

import math
from collections.abc import Callable, Collection, Sequence
from dataclasses import dataclass, replace
from functools import partial
from typing import Any, Literal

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
    wall_at,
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
    SCREW_DOWN,
    SCREW_TIP,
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
    HoleWithoutBushingError,
    as_drilled,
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
TIP = 6.0  # mm: a clamp screw keeps this far from the end of the work
FOOT = PAD / 2 - 2.5  # mm: radius of a clamp foot
FOOT_OVER = 5.0  # mm of work round the middle of a clamp foot
NUT_ROOM = 8.5  # mm from a clamp screw to a bushing's body: half a 10-32 nut, and plastic between
PLATE_LEAD = (
    18.0  # mm from the edge of a plate guide to its first bushing: a 1/2 in drill's bushing and a rail
)
FENCE_CONTACT = 60.0  # mm of straight edge that keeps a sliding plate guide from turning
OPPOSITE = {"top": "bottom", "bottom": "top", "left": "right", "right": "left"}


@dataclass(frozen=True, slots=True)
class Shot:
    """One push of the drill: a hole as seen from the face it is drilled from."""

    tag: str
    face: str
    x: float
    y: float
    hole: DrilledHole
    both: bool = False  # the drill goes on through the far wall of the tube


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

    A plate is drilled as a square blank, before its outline is cut, so its shape does not matter. A plate
    larger than the printer gets guides that slide along one of its two datum edges. A hole too far
    from both edges is left out, and ``check_guides`` says which.

    A hole through both walls of a tube is drilled in one go when a normal drill reaches the far wall. If it
    does not, or the hole is large, each wall gets a bushing of its own.
    """
    team, part = team or load_profile(), part.as_cut()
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
    if not job.shots():  # every hole is left out, or needs another tool than a drill
        return []
    if form == "rectangular tube":
        while True:
            guides = _tube(job, faces, together)
            if not (short := _too_deep(part, guides)):
                return guides
            job = replace(job, each_wall=job.each_wall | short)
    if form == "sheet":
        return _plate(job, faces)
    if "across_flats" in part.stock():
        return _shaft(job, faces)
    raise FabError(f"no guide fits {form or 'this stock'}; mark the holes with a rule and a center punch")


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
    each_wall: frozenset[str] = frozenset()  # holes that no drill takes through both walls in one go

    def shots(self) -> list[Shot]:
        """The holes that guides are for. One shot goes through both walls where it can.

        A step drill or hole saw makes one wall at a time, and a sleeve has plastic behind the far wall.
        """
        out = []
        for s in shots(self.part):
            if s.tag in self.skip or not is_drilled_with_guide(s.hole):
                continue
            h, one_go = s.hole, False
            if goes_through_both(self.part, h):
                one_go = not (
                    h.hole.diameter > LARGE_HOLE or self.style == "slip_on" or s.tag in self.each_wall
                )
            if s.face == h.face or not one_go:
                out.append(replace(s, both=one_go))
        return out

    @property
    def length(self) -> float:
        return float(self.part.stock()["length"])

    def common(self) -> dict[str, Any]:
        return {
            "made_for": self.part.key, "part_id": self.part.part_id, "material": self.material,
            "press": self.printer.clearance_press_mm, "slip": self.printer.clearance_slip_mm,
        }  # fmt: skip


# Which holes, from which face -------------------------------------------------------------------------


def goes_through_both(part: MadePart, hole: DrilledHole) -> bool:
    """Whether a hole goes through both walls of a rectangular tube."""
    tube = part.stock().get("form") == "rectangular tube"
    return tube and hole.through == "all" and hole.hole.depth is None


def shots(part: MadePart) -> list[Shot]:
    """Every hole, as it is seen on each face where it comes out of a tube."""
    out = []
    for row in hole_table(part):
        h = row.hole
        out.append(Shot(row.tag, h.face, h.x, h.y, h))
        if goes_through_both(part, h):
            far = part.faces()[h.face].shifted(h.x, h.y, -wall_at(part, h)[1])
            other = OPPOSITE[h.face]
            x, y, _ = part.faces()[other].inverse().point(far.origin)
            out.append(Shot(row.tag, other, round(x, 6), round(y, 6), h))
    return out


def drilled_by(
    part: MadePart, guide: DrillGuide, setup: Setup, at: Frame | None = None
) -> set[tuple[str, str]]:
    """What one setup drills: (hole label, the face of each wall that the drill goes through)."""
    out = set()
    at = at or guide.place(part, setup)
    for station, tag in zip(guide.stations, setup.tags, strict=True):
        if station.use != "pin":
            face = guide.face_under(part, at, station)
            out |= {(tag, face), (tag, OPPOSITE[face])} if station.both else {(tag, face)}
    return out


def not_drilled(part: MadePart, done: Collection[tuple[str, str]]) -> list[tuple[str, str]]:
    """The holes that are left, as (label, face). The face is ``""`` when every wall of the hole is left."""
    walls: dict[str, list[str]] = {}
    for s in shots(part):
        walls.setdefault(s.tag, []).append(s.face)
    out = []
    for tag, faces in walls.items():
        left = [f for f in faces if (tag, f) not in done]
        out += [(tag, "")] if left == faces else [(tag, f) for f in left]
    return sorted(out, key=lambda i: i[1] != "")  # whole holes first


def work_depth(part: MadePart, hole: DrilledHole, *, both: bool) -> float:
    """How far the drill goes below the surface: the hole's depth, one wall, or right through."""
    wall, far = wall_at(part, hole)
    return hole.hole.depth or (far if both else wall)


def drill_needed(guide: DrillGuide, station: Station, depth: float) -> float:
    """How much drill must stick out of the chuck: guide, metal, the drill's point and 2 mm more."""
    head = (station.part.head or (0, 0))[1]
    return guide.top + head + depth + point_length(station.part.bore) + 2


def _too_deep(part: MadePart, guides: Sequence[DrillGuide]) -> frozenset[str]:
    """Holes through both walls whose drill is too short for its guide, or of unknown length."""
    out = set()
    holes = {r.tag: r.hole for r in hole_table(part)}
    for g in guides:
        for i, s in enumerate(g.stations):
            tags = [setup.tags[i] for setup in g.setups]
            if not s.both:
                continue
            needed = drill_needed(g, s, work_depth(part, holes[tags[0]], both=True))
            if not _reaches(s.part.bore, needed):
                out.update(tags)
    return frozenset(out)


def _reaches(diameter: float, needed: float) -> bool:
    try:
        return needed <= drill_reach(diameter)
    except MissingDataError:
        return False


# Bushings ---------------------------------------------------------------------------------------------

Choice = tuple[DrillBushing, Use]


@dataclass(frozen=True, slots=True)
class Point:
    """A hole on a wall of the guide. ``pin`` is the drill that already made it, when it takes the pin."""

    wall: str
    x: float
    y: float
    hole: DrilledHole
    tag: str
    pin: float | None = None

    def choices(self) -> list[Choice]:
        if self.pin is not None:
            return [(b, "pin") for b in bushing_choices(self.pin) if abs(b.bore - self.pin) < 0.01]
        exact: list[Choice] = [(b, "drill") for b in bushing_choices(self.hole.hole.diameter)]
        return exact + [(b, "pilot") for b in pilot_choices(self.hole)]


def choose_bushings(points: Sequence[Point], press: float) -> list[Choice]:
    """A bushing for each point, small enough to leave plastic between neighbours."""
    options: list[list[Choice]] = []
    for p in points:
        found = p.choices()
        longest = max((b.length for b, _ in found if b.length <= inch(0.5) + 0.01), default=0.0)
        found = [c for c in found if abs(c[0].length - longest) < 0.01]
        if not found:
            size = f"{p.hole.hole.diameter:.2f} mm"
            raise HoleWithoutBushingError(
                p.tag, f"no drill bushing in the catalog suits hole {p.tag} of {size}, or a pilot for it"
            )
        options.append(found)
    pick = [0] * len(points)
    pairs = [
        (i, j)
        for i in range(len(points))
        for j in range(i)
        if points[i].wall == points[j].wall and _between(points[i], points[j]) < inch(1.25)
    ]
    for i, j in pairs:
        distance = _between(points[i], points[j])
        while not _apart(options[i][pick[i]][0], options[j][pick[j]][0], distance, press):
            big, other = (i, j) if options[i][pick[i]][0].body >= options[j][pick[j]][0].body else (j, i)
            if not (_smaller(options, pick, big) or _smaller(options, pick, other)):
                raise HolesTooCloseError(points[j].tag, points[i].tag, distance)
    # A choice made late can only shrink a bushing, so pairs that passed earlier still pass.
    return [o[k] for o, k in zip(options, pick, strict=True)]


def _between(a: Point, b: Point) -> float:
    return math.hypot(a.x - b.x, a.y - b.y)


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

    end: Literal["start", "end"]
    locate: Literal["stop", "pin", "line"]
    shots: tuple[Shot, ...]
    pins: tuple[Shot, ...] = ()  # drilled holes that could take the pin, best first

    @property
    def origin(self) -> float:
        if self.locate == "stop":
            return 0.0
        first = self.pins[0].x if self.pins else min(s.x for s in self.shots)
        return first - LEAD


def split(items: Sequence[Shot], length: float, room: float) -> list[Window]:
    """Cover every shot with stretches no longer than ``room`` from stop to last bushing."""
    near = [s for s in items if s.x <= room]
    rest = [s for s in items if s.x > room]
    far = [s for s in rest if length - s.x <= room]
    middle = sorted((s for s in rest if length - s.x > room), key=lambda s: (s.x, s.y))
    out = []
    if near:
        out.append(Window("start", "stop", tuple(near)))
    if far:
        out.append(Window("end", "stop", tuple(far)))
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
    drilled, out = list(near), []
    for chunk in chunks:
        mine = tuple(s for s in middle if chunk[0] - 0.01 <= s.x <= chunk[-1] + 0.01)
        near_enough = [s for s in drilled if chunk[-1] - s.x + LEAD <= room]
        pins = [s for s in near_enough if s.hole.hole.diameter <= LARGE_HOLE]
        if pins:
            pins.sort(key=lambda s: (-round(s.x, 2), abs(s.y)))
            out.append(Window("start", "pin", mine, tuple(pins)))
        elif chunk[-1] - chunk[0] + LEAD <= room:
            out.append(Window("start", "line", mine))
        else:
            return None
        drilled += mine
    return out


def _pattern(w: Window) -> tuple[Any, ...]:
    items = [(round(s.x - w.origin, 3), round(s.y, 3), s.hole.hole.diameter) for s in w.shots]
    pin = (round(w.pins[0].y, 3), w.pins[0].hole.hole.diameter) if w.pins else None
    return w.locate, pin, tuple(items)


@dataclass(frozen=True, slots=True)
class Drilled:
    """What is known about a hole once a guide has made it: the next guide may be pinned there."""

    bore: float  # the drill that made it, which is smaller than the finished hole for a pilot
    chain: int  # moves along by a pin from the first guide to the one that drilled it
    from_line: bool  # whether that first guide was set to a scribed line


Make = Callable[[Window, Drilled | None], DrillGuide]


def _in_turn(
    windows: Sequence[Window], make: Make, drilled: dict[tuple[str, str], Drilled] | None = None
) -> list[DrillGuide]:
    """One guide after the other, so that each pin has the size of its hole at that moment.

    ``drilled`` holds what earlier guides made, and gets what these ones make.
    """
    drilled = {} if drilled is None else drilled
    out = []
    for w in windows:
        guide = _pinned(w, drilled, make)
        setup = guide.setups[0]
        for shot, station in zip(w.shots, guide.stations[-len(w.shots) :], strict=True):
            drilled[shot.tag, shot.face] = Drilled(station.part.bore, setup.chain, setup.from_line)
        out.append(guide)
    return out


def _pinned(w: Window, drilled: dict[tuple[str, str], Drilled], make: Make) -> DrillGuide:
    """The guide with its pin in the best hole that leaves room for it. With none, it is set to a line."""
    for pin in w.pins:
        try:
            return make(replace(w, pins=(pin,)), drilled[pin.tag, pin.face])
        except HolesTooCloseError:
            continue
    return make(replace(w, pins=(), locate="line") if w.pins else w, None)


# Clamping ---------------------------------------------------------------------------------------------


def _span(stations: Sequence[Station], press: float, reach: float) -> float:
    """How long the guide is: past its last bushing, with room for a clamp where there is work under it."""
    edge = max(s.x + (s.part.body + press) / 2 + EDGE for s in stations)
    return round(max(edge, min(edge + PAD, reach)), 2)


def _screws(part: MadePart, guide: TubeGuide, reach: float) -> tuple[float, ...]:
    """Where the clamp screws of a tube guide push: on the tube, and not into a hole in its side."""
    last = min(guide.span - PAD / 2, reach - TIP)
    if last < TIP:
        raise FabError(
            f"{part.description} is too short to clamp in a guide; drill it while it is still part of a "
            "longer tube, then cut it off"
        )
    out_of = guide.place(part, guide.setups[0]).inverse()
    y = -guide.across / 2 if guide.datum_wall == "+Y" else guide.across / 2
    holes = []
    for s in shots(part):
        at = out_of.point(part.faces()[s.face].shifted(s.x, s.y).origin)
        if abs(at[1] - y) < 0.01:
            holes.append((at[0], at[2], s.hole.hole.diameter / 2 + SCREW_TIP))
    places = [round(last - i, 2) for i in range(int(last - TIP) + 1)]
    free = [x for x in places if all(math.hypot(x - a, -SCREW_DOWN - b) >= r for a, b, r in holes)]
    far = (free or places)[0]
    near = min((x for x in free if x >= EAR / 2), default=far)
    return (far,) if far - near < EAR + 15 else (near, far)


def _feet(stations: Sequence[Station], span: float, reach: float) -> tuple[tuple[float, float], ...]:
    """Up to two places on the roof of a tube guide for a clamp foot, clear of bushings and over the tube."""
    last = min(span, reach) - PAD / 2
    places = [last - 2.0 * i for i in range(int((last - PAD / 2) // 2) + 1)] if last >= PAD / 2 else []
    top = [(s, (s.part.head or (s.part.body, 0.0))[0] / 2) for s in stations if s.wall == "+Z"]
    clear = [round(x, 2) for x in places if all(math.hypot(s.x - x, s.y) >= r + FOOT for s, r in top)]
    if not clear:
        return ()
    near, far = min(clear), max(clear)
    return ((near, 0.0), (far, 0.0)) if far - near > PAD else ((far, 0.0),)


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
        windows = split(items, job.length, _tube_room(job))
        out += _merge(_in_turn(windows, partial(_tube_guide, job, main, wall)))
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


def _tube_guide(job: _Job, main: str, wall: str, window: Window, pinned: Drilled | None) -> TubeGuide:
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
        slack=_slack(job.style, across, depth),
    )  # fmt: skip
    setup, stations = _stations(job, blank, main, window, pinned)
    gap, roof = _heights([s.part for s in stations], blank.press)
    reach = job.length - setup.shift
    span = _span(stations, blank.press, reach)
    guide = replace(
        blank, stations=stations, setups=(setup,), chip_gap=gap, roof=roof, span=span,
        pads=_feet(stations, span, reach),
    )  # fmt: skip
    return guide if job.style == "corner" else replace(guide, screws=_screws(part, guide, reach))


def _slack(style: Style, across: float, depth: float) -> float:
    """Room for the biggest tube. A corner guide has no clamp side, so it fits a tube of any size."""
    if style == "corner":
        return 0.0
    return round(max(tube_variation(across), tube_variation(depth)) + inch(0.010), 3)


def _stations(
    job: _Job, guide: DrillGuide, face: str, w: Window, pinned: Drilled | None
) -> tuple[Setup, tuple[Station, ...]]:
    """Turn holes on the part into bushing positions in the guide, through frames and not by hand."""
    items = [*w.pins, *w.shots] if pinned else list(w.shots)
    setup = Setup(
        face, w.end, round(w.origin, 6), w.locate, chain=pinned.chain + 1 if pinned else 0,
        from_line=pinned.from_line if pinned else w.locate == "line", tags=tuple(s.tag for s in items),
    )  # fmt: skip
    into = guide.place(job.part, setup)
    points = []
    for i, s in enumerate(items):
        wall, x, y = _on_wall(guide, into, job.part.faces()[s.face].shifted(s.x, s.y))
        points.append(Point(wall, x, y, s.hole, s.tag, pinned.bore if pinned and i == 0 else None))
    chosen = choose_bushings(points, guide.press)
    stations = tuple(
        Station(p.wall, round(p.x, 6), round(p.y, 6), p.hole.hole.diameter, b.part_number or "", use, s.both)
        for s, p, (b, use) in zip(items, points, chosen, strict=True)
    )
    return setup, stations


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
            getattr(g, "screws", ()),
            g.clamp_pads(),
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
        windows = split([s for s in todo if s.face == face], job.length, room)
        out += _in_turn(windows, partial(_shaft_guide, job, face))
    return _merge(out)


def _shaft_guide(job: _Job, face: str, window: Window, pinned: Drilled | None) -> ShaftGuide:
    flats = float(job.part.stock()["across_flats"])
    turns = [getattr(job.part, f"{end}_turn", None) for end in ("start", "end")]
    here, there = turns if window.end == "start" else turns[::-1]
    blank = ShaftGuide(
        **job.common(), stations=(), setups=(), chip_gap=0, roof=0, across_flats=flats, span=0,
        has_stop=window.locate == "stop", screws=(),
        peep=round(0.55 * (here.diameter if here else flats), 2),
    )  # fmt: skip
    setup, stations = _stations(job, blank, face, window, pinned)
    gap, roof = _heights([s.part for s in stations], blank.press)
    clear = (here.length if here and blank.has_stop else 0.0) + 2 * PAD
    edge = max(s.x + (s.part.body + blank.press) / 2 + EDGE for s in stations)
    span = round(max(edge + PAD, clear), 2)
    # The screw presses on the hex part, which lies between the turned ends.
    low = max(0.0, (here.length if here else 0.0) - setup.shift) + TIP
    high = min(span - PAD / 2, job.length - (there.length if there else 0.0) - setup.shift - TIP)
    places = [round(high - i, 2) for i in range(int(high - low) + 1)] if high >= low else []
    free = [x for x in places if all(abs(s.x - x) >= s.part.body / 2 + NUT_ROOM for s in stations)]
    if not free:
        raise FabError(
            f"{job.part.description} has no room for a clamp screw beside its holes on {face}; hold it in a "
            "V-block in the drill press"
        )
    # Better still where no other guide has made a hole.
    ends = [h.x if window.end == "start" else job.length - h.x for h in job.part.holes]
    rooms = [
        (e - setup.shift, h.hole.diameter / 2 + SCREW_TIP) for e, h in zip(ends, job.part.holes, strict=True)
    ]
    clear = [x for x in free if all(abs(x - at) >= room for at, room in rooms)]
    return replace(
        blank, stations=stations, setups=(setup,), chip_gap=gap, roof=roof, span=span,
        screws=((clear or free)[0],),
    )  # fmt: skip


# Plate ------------------------------------------------------------------------------------------------


def _plate(job: _Job, faces: Sequence[str] | None) -> list[DrillGuide]:
    out: list[DrillGuide] = []
    todo = job.shots()  # through holes are all drilled from the top
    for face in dict.fromkeys(s.face for s in todo):
        items = [s for s in todo if s.face == face]
        if faces is None or face in faces:
            out += _plate_face(job, face, items)
    if not out:
        raise FabError(f"no holes are drilled from {', '.join(faces or ())}; through holes use the top face")
    return out


def _plate_face(job: _Job, face: str, items: Sequence[Shot]) -> list[DrillGuide]:
    """One guide in the datum corner when the printer is large enough for it, or several along one edge."""
    d = datum(job.part, face)
    corner = _Corner(face, (d.x0, d.y0), (d.way, d.side), (d.end, d.edge))
    beds = [job.printer.build_mm[0] - 6, job.printer.build_mm[1] - 6]
    whole = _plate_guide(
        job, corner, 0, Window("start", "stop", tuple(corner.measured(s, 0) for s in items)), None
    )
    if _fits_bed(whole, beds):
        return [whole]
    made, left, drilled = [], list(items), {}
    for axes in ((0, 1), (0, 1)):  # along one edge, then along the other for what is left
        if best := _best_edge(job, corner, axes, left, [s for s in items if s not in left], drilled):
            guides, drilled = best
            made += guides
            left = [s for s in left if (s.tag, s.face) not in drilled]
    if made:
        return made
    raise FabError(
        f"no hole of {job.part.description} is near enough to a straight edge for a guide from "
        f"{job.printer.name}; use a paper template, or split the plate"
    )


Holes = dict[tuple[str, str], "Drilled"]


def _best_edge(
    job: _Job,
    corner: _Corner,
    axes: Sequence[int],
    items: Sequence[Shot],
    done: Sequence[Shot],
    drilled: Holes,
) -> tuple[list[DrillGuide], Holes] | None:
    """Guides along the edge that reaches the most holes, then with the fewest guides.

    The printer's bed is tried both ways round. ``done`` are holes that a pin may use already.
    """
    beds = [b - 6 for b in job.printer.build_mm[:2]]
    plans = []
    for axis in axes:
        for k in (0, 1):
            near = [
                s for s in (corner.measured(s, axis) for s in items) if s.y + PLATE_LEAD + SIDE <= beds[1 - k]
            ]
            pins = [
                s for s in (corner.measured(s, axis) for s in done) if s.y + PLATE_LEAD + SIDE <= beds[1 - k]
            ]
            if not near:
                continue
            holes, make = dict(drilled), partial(_plate_guide, job, corner, axis)
            try:
                guides = _in_turn(_along_edge(near, beds[k] - PLATE_LEAD, SIDE, pins), make, holes)
            except _LooseFenceError:
                continue
            plans.append(((-len(near), len(guides), len(plans)), guides, holes))
    return min(plans, key=lambda p: p[0])[1:] if plans else None


class _LooseFenceError(FabError):
    """There is no straight edge where the guide would slide."""


@dataclass(frozen=True, slots=True)
class _Corner:
    """The two edges that every hole of a plate's face is measured from."""

    face: str
    at: tuple[float, float]
    toward: tuple[int, int]  # which way the plate lies
    edges: tuple[str, str]

    def measured(self, s: Shot, axis: int) -> Shot:
        """The hole by its distances from the two edges, the one along ``axis`` first."""
        far = [(p - o) * way for p, o, way in zip((s.x, s.y), self.at, self.toward, strict=True)]
        return replace(s, x=far[axis], y=far[1 - axis])

    def point(self, along: float, across: float, axis: int) -> tuple[float, float]:
        """The place on the face with these two distances."""
        far = (along, across) if axis == 0 else (across, along)
        x, y = (o + way * f for o, way, f in zip(self.at, self.toward, far, strict=True))
        return round(x, 6), round(y, 6)


def _along_edge(items: Sequence[Shot], room: float, stop: float, done: Sequence[Shot] = ()) -> list[Window]:
    """Guides one after the other along an edge. ``room`` is from a guide's own edge to its last bushing."""
    near = tuple(s for s in items if s.x <= room - stop)
    left = sorted((s for s in items if s not in near), key=lambda s: (s.x, s.y))
    out = [Window("start", "stop", near)] if near else []
    drilled = [*done, *near]
    while left:
        small = [s for s in drilled if s.hole.hole.diameter <= LARGE_HOLE]
        pins = [s for s in small if left[0].x - s.x + PLATE_LEAD <= room]
        start = min(left[0].x, max(s.x for s in pins)) if pins else left[0].x
        mine = tuple(s for s in left if s.x - start + PLATE_LEAD <= room)
        pins = sorted(
            (s for s in pins if mine[-1].x - s.x + PLATE_LEAD <= room), key=lambda s: (-round(s.x, 2), s.y)
        )
        out.append(Window("start", "pin" if pins else "line", mine, tuple(pins)))
        drilled += mine
        left = left[len(mine) :]
    return out


def _fits_bed(guide: PlateGuide, beds: Sequence[float]) -> bool:
    size = [s + SIDE * there for s, there in zip(guide.size, guide.fences, strict=True)]
    return all(s <= bed + 0.01 for s, bed in zip(sorted(size), sorted(beds), strict=True))


def _plate_guide(job: _Job, c: _Corner, axis: int, w: Window, pinned: Drilled | None) -> PlateGuide:
    items, work = [*w.pins, *w.shots] if pinned else list(w.shots), as_drilled(job.part)
    blank = PlateGuide(
        **job.common(), stations=(), setups=(), chip_gap=0, roof=0, corner=c.at, toward=c.toward, size=(0, 0),
        edges=c.edges, thickness=float(job.part.stock()["thickness"]),
        fences=(True, True) if w.locate == "stop" else (axis == 1, axis == 0),
    )  # fmt: skip
    points = [
        Point("+Z", *c.point(s.x, s.y, axis), s.hole, s.tag, pinned.bore if pinned and i == 0 else None)
        for i, s in enumerate(items)
    ]
    chosen = choose_bushings(points, blank.press)
    stations = tuple(
        Station("+Z", p.x, p.y, p.hole.hole.diameter, b.part_number or "", use)
        for p, (b, use) in zip(points, chosen, strict=True)
    )
    gap, roof = _heights([s.part for s in stations], blank.press)
    radii = [s.part.body / 2 + EDGE + LAND for s in stations]
    beds = [b - 6 for b in job.printer.build_mm[:2]]
    first = 0.0
    if w.locate != "stop":
        ends = [(s.x - r, s.x + r) for s, r in zip(items, radii, strict=True)]
        first = _slide_from(work, c, axis, min(a for a, _ in ends), max(b for _, b in ends), min(beds))
    corner = c.point(first, 0.0, axis)
    need = [max(way * (at - o) + r for at, r in zip(ats, radii, strict=True)) for ats, o, way in (
        ([s.x for s in stations], corner[0], c.toward[0]), ([s.y for s in stations], corner[1], c.toward[1]),
    )]  # fmt: skip
    setup = Setup(
        c.face, shift=first, locate=w.locate, chain=pinned.chain + 1 if pinned else 0,
        from_line=pinned.from_line if pinned else w.locate == "line", tags=tuple(s.tag for s in items),
    )  # fmt: skip
    guide = replace(
        blank, stations=stations, setups=(setup,), chip_gap=gap, roof=roof, corner=corner,
        size=(round(max(need[0], 2 * PAD), 2), round(max(need[1], PAD), 2)),
    )  # fmt: skip
    for more in ((0.0, 0.0), (PAD, 0.0), (0.0, PAD), (PAD, PAD)):
        size = (round(guide.size[0] + more[0], 2), round(guide.size[1] + more[1], 2))
        larger = replace(guide, size=size)
        if pads := _fits_bed(larger, beds) and _pads(work, c.face, stations, corner, c.toward, size):
            return replace(larger, pads=pads)
    return guide


def _slide_from(part: MadePart, c: _Corner, axis: int, first: float, last: float, room: float) -> float:
    """Where a guide that is moved along starts, so that enough of its fence lies against straight edge."""
    level = c.at[1 - axis]
    runs = [
        sorted((p[axis] - c.at[axis]) * c.toward[axis] for p in (e.a, e.b))
        for e in face_outline(part, c.face)
        if isinstance(e, Line) and max(abs(e.a[1 - axis] - level), abs(e.b[1 - axis] - level)) < 0.01
    ]
    for start in (first, *(last - PAD * n for n in range(4, int(room / PAD) + 1))):
        near = round(max(0.0, min(start, first)), 2)
        if any(min(high, last) - max(low, near) >= FENCE_CONTACT for low, high in runs):
            return near
    raise _LooseFenceError(
        f"the {c.edges[1 - axis]} of {part.description} is not straight for long enough to slide a guide "
        "along; use a paper template"
    )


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
            if room >= foot and solid and min(e.distance(x, y) for e in lines) >= FOOT_OVER:
                spots.append((room, x, y))
    if not spots:
        return ()
    first = max(spots)
    others = [s for s in spots if math.hypot(s[1] - first[1], s[2] - first[2]) > 2 * PAD]
    chosen = [first] + ([max(others, key=lambda s: math.dist(s[1:], first[1:]))] if others else [])
    return tuple((round(x, 2), round(y, 2)) for _, x, y in chosen)


__all__ = [
    "OPPOSITE", "Shot", "Window", "drill_guides", "drill_needed", "drilled_by", "goes_through_both",
    "not_drilled", "shots", "split", "tube_variation", "work_depth",
]  # fmt: skip
