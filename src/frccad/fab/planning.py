"""Working out which guides a part needs: which faces, how many pieces, and which bushings."""

from __future__ import annotations

import math
from collections import defaultdict
from collections.abc import Callable, Collection, Iterable, Sequence
from contextlib import suppress
from dataclasses import dataclass, replace
from functools import partial
from itertools import combinations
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
from frccad.fab.sheets import inches
from frccad.fab.shop import (
    DrillBushing,
    FabError,
    HolesTooCloseError,
    HoleWithoutBushingError,
    as_drilled,
    bushing_choices,
    datum,
    face_limits,
    hole_table,
    is_drilled_with_guide,
    pilot_choices,
    tag_list,
)
from frccad.team.profile import Accuracy, Printer, TeamProfile, load_profile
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
# Drill-to-bushing clearance, docs/research/09 section 4.2. Bushing slop is tiny next to print accuracy.
DRILL_CLEARANCE = inch(0.0014)
LINE_SIDE = 100.0  # mm of straight side to lay along a line on a plate. A shorter one is hard to set straight
NEAT = inch(1 / 8)  # the line is a whole number of these from the plate's edge, because a tape shows them
NAME = 3.0  # mm more behind the bushings of such a guide, for the names of its holes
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
    a hole already drilled. When a repeated pattern allows it, the same guide is moved along again. Each move
    adds to the error, so the moves stop where marking from the paper template is more accurate.

    A plate is drilled as a square blank, before its outline is cut, so its shape does not matter. A plate
    larger than the printer gets guides that slide along one of its two datum edges.

    A hole that no guide places better than paper does is left out, and ``check_guides`` says which.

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
    if team.accuracy[Accuracy.HAND].value <= team.accuracy[Accuracy.GUIDE].value:
        raise FabError("team/profile.yaml says that marking by hand is as good as a guide; mark the holes")
    _refuse_missing_metal(part, skip)
    job = _Job(part, printer, material, style, frozenset(skip), team)
    if not job.shots():  # every hole is left out, or needs another tool than a drill
        return []
    if form == "rectangular tube":
        while True:
            guides = _tube(job, faces, together)
            if not (separate := _needs_each_wall(job, guides)):
                return guides
            job = replace(job, each_wall=job.each_wall | separate)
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
    team: TeamProfile
    each_wall: frozenset[str] = frozenset()  # holes that must not be drilled through both walls in one go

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

    @property
    def moves(self) -> int:
        """How many times a guide may be moved along and still place a hole better than paper does."""
        n = 0
        while sum(v for _, v in _moved_error(n + 1, self.team)) < self.team.accuracy[Accuracy.HAND].value:
            n += 1
        return n

    def nothing(self, items: Iterable[Shot]) -> FabError:
        """What to say about a face where no guide helps."""
        holes, faces = tag_list([s.tag for s in items]), " and ".join(dict.fromkeys(s.face for s in items))
        return FabError(
            f"{holes} on the {faces} of {self.part.description}: too far from an end or a corner for a "
            "guide to be more accurate than paper; use the paper template there"
        )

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


def _needs_each_wall(job: _Job, guides: Sequence[DrillGuide]) -> frozenset[str]:
    """Holes that need a guide on each wall: the drill is too short or of unknown length, or it leans.

    A drill that leans in its bushing meets the far wall further off, which may be worse than paper. The
    hole that takes the pin is one of them too, because the guide on the far wall needs it there.
    """
    out = set()
    holes, paper = {r.tag: r.hole for r in hole_table(job.part)}, job.team.accuracy[Accuracy.HAND].value
    for g in guides:
        for i, s in enumerate(g.stations):
            for k, setup in enumerate(g.setups if s.both else ()):
                depth = work_depth(job.part, holes[setup.tags[i]], both=True)
                off = place_error(g, k, job.team) + far_wall_error(g, s, depth)
                if off >= paper or not _reaches(s.part.bore, drill_needed(g, s, depth)):
                    out.add(setup.tags[i])
    return frozenset(out)


def _reaches(diameter: float, needed: float) -> bool:
    try:
        return needed <= drill_reach(diameter)
    except MissingDataError:
        return False


# How far off a hole may be ----------------------------------------------------------------------------


def _pin_play() -> float:
    """How far a drill shank can move in a bushing and in the hole that it follows, in mm."""
    shop = component("generic.shop-process-capability")
    oversize = inch(shop.option(process="drill press, hole size")["tolerance_in"])
    return DRILL_CLEARANCE + oversize / 2


def _moved_error(moves: int, team: TeamProfile) -> list[tuple[str, float]]:
    """What adds to the error of a guide that has been moved along so many times, in mm, worst case."""
    one = team.accuracy[Accuracy.GUIDE].value
    out = [("guide", one)]
    if moves:
        out.append((f"{moves} step{'s' * (moves > 1)} along by pin", moves * (one + _pin_play())))
    return out


def _by_a_hole(team: TeamProfile) -> list[tuple[str, float]]:
    """What adds to the error among the holes of a guide that was put on one hole.

    That hole is off from its bushing by the play of the drill. Half of it is enough, because the part that is
    bolted on moves the other half, away from the other holes.
    """
    return [("guide", team.accuracy[Accuracy.GUIDE].value), ("play at its first hole", _pin_play() / 2)]


def error_stack(guide: DrillGuide, setup: int, team: TeamProfile) -> list[tuple[str, float]]:
    """What adds to the error of a hole's distance from the start end, in mm, worst case.

    For a guide that is put on one hole: from its place among the other holes.
    """
    s = guide.setups[setup]
    if s.locate == "hole":
        return _by_a_hole(team)
    cut = [("cut length", team.accuracy[Accuracy.SAW].value)] if s.end == "end" else []
    return _moved_error(s.chain, team) + cut


def place_error(guide: DrillGuide, setup: int, team: TeamProfile) -> float:
    """How far a hole may be from its place, measured from the end or edges that the guide is pushed against.

    This is what is compared with paper. A guide on the far end of a tube puts its holes right from that end.
    How long the tube was cut is not its doing, and moves holes marked from the start just as far from there.
    A guide that is put on one hole is as good as the mark for that hole.
    """
    if guide.setups[setup].locate == "hole":
        return team.accuracy[Accuracy.HAND].value
    return sum(v for _, v in _moved_error(guide.setups[setup].chain, team))


def group_error(
    part: MadePart, guides: Sequence[DrillGuide], tags: Collection[str], team: TeamProfile
) -> float:
    """How far holes may be from their places among each other, in mm, worst case: what a bolt pattern needs.

    One guide in one place puts them all right or all wrong together. Otherwise each is off on its own.
    """
    places = [
        (g, i, {tag for tag, _ in drilled_by(part, g, s)} | set(s.tags[:1] if s.locate == "hole" else ()))
        for g in guides for i, s in enumerate(g.setups)
    ]  # fmt: skip
    for g, i, made in places:
        if made.issuperset(tags):
            by_hole = g.setups[i].locate == "hole" and g.setups[i].tags[0] in tags
            return sum(v for _, v in _by_a_hole(team)) if by_hole else team.accuracy[Accuracy.GUIDE].value
    paper = team.accuracy[Accuracy.HAND].value
    return max(max((place_error(g, i, team) for g, i, m in places if t in m), default=paper) for t in tags)


def shafts_error(
    part: MadePart, guides: Sequence[DrillGuide], first: Collection[str], second: Collection[str],
    team: TeamProfile,
) -> float:  # fmt: skip
    """How far the distance between two shafts may be off, in mm, worst case, from the holes that hold each.

    Both ends can be wrong in opposite ways, so it is twice the error in one guide. In different guides, or by
    hand, each shaft is as far off as its own holes are on the plate.
    """
    both = {*first, *second}
    for g in guides:
        for s in g.setups:
            tags = {tag for tag, _ in drilled_by(part, g, s)} | set(s.tags[:1] if s.locate == "hole" else ())
            if tags >= both:
                return 2 * group_error(part, [g], both, team)
    off = placed_errors(part, guides, team)
    return max(off[t] for t in first) + max(off[t] for t in second)


def placed_errors(part: MadePart, guides: Sequence[DrillGuide], team: TeamProfile) -> defaultdict[str, float]:
    """How far each hole may be from its place on the part, in mm, by its label. By hand without a guide."""
    off = defaultdict[str, float](lambda: team.accuracy[Accuracy.HAND].value)
    for g in guides:
        for i, s in enumerate(g.setups):
            if s.locate == "hole" and isinstance(g, PlateGuide):
                whole = turned_error(part, g, team, off[s.tags[0]])
            else:
                whole = place_error(g, i, team)
            off |= dict.fromkeys({tag for tag, _ in drilled_by(part, g, s)}, whole)
    return off


def turned_error(part: MadePart, guide: PlateGuide, team: TeamProfile, start: float | None = None) -> float:
    """How far the last hole of a guide with a LINE may be from its place, in mm: the first hole's error, and
    what turns with a line whose ends are each as far off as a mark made by hand.

    ``start`` is the first hole's error, when another guide has drilled it.
    """
    assert guide.line is not None
    first, hand = guide.stations[0], team.accuracy[Accuracy.HAND].value
    long = face_limits(as_drilled(part), guide.setups[0].face)[1 - guide.line]
    far = max(math.hypot(s.x - first.x, s.y - first.y) for s in guide.stations)
    return (hand if start is None else start) + far * 2 * hand / (long[1] - long[0])


def far_wall_error(guide: DrillGuide, station: Station, depth: float) -> float:
    """How far a drill can lean by the far wall: clearance x (1/2 + distance / bushing length)."""
    return DRILL_CLEARANCE * (0.5 + (guide.top - station.part.length + depth) / station.part.length)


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
    locate: Literal["stop", "pin"]
    shots: tuple[Shot, ...]
    pins: tuple[Shot, ...] = ()  # drilled holes that could take the pin, best first

    @property
    def origin(self) -> float:
        return 0.0 if self.locate == "stop" else self.pins[0].x - LEAD


def split(items: Sequence[Shot], length: float, room: float, moves: int) -> list[Window]:
    """Stretches no longer than ``room`` from stop to last bushing, for as many of the shots as they reach.

    From the start end a guide may be moved along by a pin ``moves`` times.
    """
    near = [s for s in items if s.x <= room]
    rest = [s for s in items if s.x > room]
    far = [s for s in rest if length - s.x <= room]
    middle = sorted((s for s in rest if length - s.x > room), key=lambda s: (s.x, s.y))
    out = []
    if near:
        out.append(Window("start", "stop", tuple(near)))
    if far:
        out.append(Window("end", "stop", tuple(far)))
    if near and middle:
        out += _along(near, middle, room, moves)
    return out


def _along(near: Sequence[Shot], middle: Sequence[Shot], room: float, moves: int) -> list[Window]:
    """Guides moved along by a pin, for the most holes. Tries equal steps, so that one print can serve all."""
    columns = sorted({round(s.x, 3) for s in middle})
    plans = []
    for size in range(1, len(columns) + 1):
        chunks = [columns[i : i + size] for i in range(0, len(columns), size)]
        windows = _chain(near, middle, chunks, room, moves)
        holes, patterns = sum(len(w.shots) for w in windows), {_pattern(w) for w in windows}
        plans.append((-holes, len(patterns), len(windows), size, windows))
    return min(plans, key=lambda p: p[:4])[4]


def _chain(
    near: Sequence[Shot], middle: Sequence[Shot], chunks: Sequence[Sequence[float]], room: float, moves: int
) -> list[Window]:
    """One guide for each chunk, pinned to a hole that took the fewest moves, until none is near enough."""
    drilled, out = [(0, s) for s in near], []
    for chunk in chunks:
        pins = [
            (n, s)
            for n, s in drilled
            if n < moves and chunk[-1] - s.x + LEAD <= room and s.hole.hole.diameter <= LARGE_HOLE
        ]
        if not pins:
            break
        pins.sort(key=lambda p: (p[0], -round(p[1].x, 2), abs(p[1].y)))
        mine = tuple(s for s in middle if chunk[0] - 0.01 <= s.x <= chunk[-1] + 0.01)
        out.append(Window("start", "pin", mine, tuple(s for _, s in pins)))
        drilled += [(pins[0][0] + 1, s) for s in mine]
    return out


def _pattern(w: Window) -> tuple[Any, ...]:
    items = [(round(s.x - w.origin, 3), round(s.y, 3), s.hole.hole.diameter) for s in w.shots]
    return round(w.pins[0].y, 3), w.pins[0].hole.hole.diameter, tuple(items)


@dataclass(frozen=True, slots=True)
class Drilled:
    """What is known about a hole once a guide has made it: the next guide may be pinned there."""

    bore: float  # the drill that made it, which is smaller than the finished hole for a pilot
    chain: int  # moves along by a pin from the first guide to the one that drilled it


Holes = dict[tuple[str, str], Drilled]
Make = Callable[[Window, Drilled | None], DrillGuide]


def _in_turn(
    windows: Sequence[Window], make: Make, moves: int, drilled: Holes | None = None
) -> list[DrillGuide]:
    """One guide after the other, so that each pin has the size of its hole at that moment.

    ``drilled`` holds what earlier guides made, and gets what these ones make.
    """
    drilled = {} if drilled is None else drilled
    out = []
    for w in windows:
        guide = make(w, None) if w.locate == "stop" else _pinned(w, drilled, make, moves)
        if guide is None:
            continue
        for shot, station in zip(w.shots, guide.stations[-len(w.shots) :], strict=True):
            drilled[shot.tag, shot.face] = Drilled(station.part.bore, guide.setups[0].chain)
        out.append(guide)
    return out


def _pinned(w: Window, drilled: Holes, make: Make, moves: int) -> DrillGuide | None:
    """The guide with its pin in the best hole that leaves room for it. None when there is no such hole."""
    for pin in w.pins:
        hole = drilled.get((pin.tag, pin.face))
        if hole is None or hole.chain >= moves:
            continue
        try:
            return make(replace(w, pins=(pin,)), hole)
        except HolesTooCloseError as close:
            if close.first != pin.tag:
                raise
    return None


def _face_by_face[T](faces: Iterable[T], make: Callable[[T], list[DrillGuide]]) -> list[DrillGuide]:
    """Guides for each face. One that cannot have any does not cost the others theirs."""
    out, problems = [], []
    for face in faces:
        try:
            out += make(face)
        except HoleWithoutBushingError:
            raise  # the caller leaves this hole out and asks again
        except FabError as problem:
            problems.append(str(problem))
    if not out:
        raise FabError(". Also, ".join(problems))
    return out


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

    def make(group: Sequence[str]) -> list[DrillGuide]:
        main, wall = _main_face(job, group)
        items = [s for s in todo if s.face in group]
        windows = split(items, job.length, _tube_room(job), job.moves)
        if not windows:
            raise job.nothing(items)
        return _merge(_in_turn(windows, partial(_tube_guide, job, main, wall), job.moves))

    return _face_by_face(groups, make)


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
        tags=tuple(s.tag for s in items),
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

    def make(face: str) -> list[DrillGuide]:
        items = [s for s in todo if s.face == face]
        windows = split(items, job.length, room, job.moves)
        if not windows:
            raise job.nothing(items)
        return _in_turn(windows, partial(_shaft_guide, job, face), job.moves)

    return _merge(_face_by_face(dict.fromkeys(s.face for s in todo), make))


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
    todo = job.shots()  # through holes are all drilled from the top
    used = [f for f in dict.fromkeys(s.face for s in todo) if faces is None or f in faces]
    if not used:
        raise FabError(f"no holes are drilled from {', '.join(faces or ())}; through holes use the top face")
    return _face_by_face(used, lambda face: _plate_face(job, face, [s for s in todo if s.face == face]))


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
    made: list[DrillGuide] = []
    drilled: Holes = {}
    for _ in range(2):  # along one edge, then along the other for what is left
        guides, drilled = _best_edge(job, corner, items, drilled)
        made += guides
    if not made:
        raise job.nothing(items)
    return made


def _best_edge(
    job: _Job, corner: _Corner, items: Sequence[Shot], drilled: Holes
) -> tuple[list[DrillGuide], Holes]:
    """Guides along the edge that reaches the most holes, then with the fewest guides.

    The printer's bed is tried both ways round. ``drilled`` are holes that a pin may use already.
    """
    beds = [b - 6 for b in job.printer.build_mm[:2]]
    plans: list[tuple[int, list[DrillGuide], Holes]] = [(0, [], drilled)]
    for axis in (0, 1):
        for k in (0, 1):
            near = [
                s for s in (corner.measured(s, axis) for s in items) if s.y + PLATE_LEAD + SIDE <= beds[1 - k]
            ]
            done = [(drilled[s.tag, s.face].chain, s) for s in near if (s.tag, s.face) in drilled]
            left = [s for s in near if (s.tag, s.face) not in drilled]
            holes, make = dict(drilled), partial(_plate_guide, job, corner, axis)
            try:
                windows = _along_edge(left, beds[k] - PLATE_LEAD, SIDE, done, job.moves)
                guides = _in_turn(windows, make, job.moves, holes)
            except _LooseFenceError:
                continue
            plans.append((len(plans), guides, holes))
    return min(plans, key=lambda p: (-len(p[2]), len(p[1]), p[0]))[1:]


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


def _along_edge(
    items: Sequence[Shot], room: float, stop: float, done: Sequence[tuple[int, Shot]], moves: int
) -> list[Window]:
    """Guides one after the other along an edge. ``room`` is from a guide's own edge to its last bushing.

    ``done`` are holes drilled already, with the moves they took. It stops when no pin is near enough.
    """
    near = tuple(s for s in items if s.x <= room - stop)
    left = sorted((s for s in items if s not in near), key=lambda s: (s.x, s.y))
    out = [Window("start", "stop", near)] if near else []
    drilled = [*done, *((0, s) for s in near)]
    while left:
        pins = [
            (n, s)
            for n, s in drilled
            if n < moves and s.hole.hole.diameter <= LARGE_HOLE and abs(left[0].x - s.x) + PLATE_LEAD <= room
        ]
        if not pins:
            left = left[1:]  # this one is left out, and a later one may still have a pin beyond it
            continue
        best = min(n for n, _ in pins)
        start = min(left[0].x, max(s.x for n, s in pins if n == best))
        mine = tuple(s for s in left if s.x - start + PLATE_LEAD <= room)
        pins = [p for p in pins if mine[-1].x - min(p[1].x, left[0].x) + PLATE_LEAD <= room]
        pins.sort(key=lambda p: (p[0], -round(p[1].x, 2), p[1].y))
        out.append(Window("start", "pin", mine, tuple(s for _, s in pins)))
        drilled += [(best + 1, s) for s in mine]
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
        tags=tuple(s.tag for s in items),
    )  # fmt: skip
    guide = replace(
        blank, stations=stations, setups=(setup,), chip_gap=gap, roof=roof, corner=corner,
        size=(round(max(need[0], 2 * PAD), 2), round(max(need[1], PAD), 2)),
    )  # fmt: skip
    return _with_pads(guide, work, beds, _clamp_reach(job.team))


def _with_pads(guide: PlateGuide, work: MadePart, beds: Sequence[float], reach: float) -> PlateGuide:
    """The guide with room for a clamp, a little larger if it must be, and where a clamp reaches if it can."""
    for far in (reach, math.inf):
        for more in ((0.0, 0.0), (PAD, 0.0), (0.0, PAD), (PAD, PAD)):
            size = (round(guide.size[0] + more[0], 2), round(guide.size[1] + more[1], 2))
            larger = replace(guide, size=size)
            if _fits_bed(larger, beds) and (pads := _pads(work, larger, far)):
                return replace(larger, pads=pads)
    return guide


def _clamp_reach(team: TeamProfile) -> float:
    """How far from the edge of a plate a common clamp still holds, in mm. No limit when nobody said."""
    known = team.limits.get("clamp_reach_mm")
    return known.value if known else math.inf


def clamps_reach(part: MadePart, guide: PlateGuide) -> float:
    """How far from the nearest edge of the blank its farthest CLAMP mark is, in mm. 0 when it has none."""
    lines = [e for e in face_outline(as_drilled(part), guide.setups[0].face) if isinstance(e, Line)]
    return max((min(e.distance(*pad) for e in lines) for pad in guide.pads), default=0.0)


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


def _pads(part: MadePart, guide: PlateGuide, reach: float) -> tuple[tuple[float, float], ...]:
    """Up to two places where a clamp foot fits on the roof with the plate underneath.

    A clamp comes straight in from the nearest edge of the plate, and goes no further than ``reach``. So two
    clamps from one edge stand side by side: one behind the other would be in the way.
    """
    face, stations = guide.setups[0].face, guide.stations
    corner, toward, size = guide.corner, guide.toward, guide.size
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
            edge = min(lines, key=lambda e: e.distance(x, y))
            if room >= foot and solid and FOOT_OVER <= edge.distance(x, y) <= reach:
                way = 0 if abs(edge.b[0] - edge.a[0]) > abs(edge.b[1] - edge.a[1]) else 1
                spots.append((room, x, y, lines.index(edge), (x, y)[way]))
    if not spots:
        return ()
    ends = []
    for edge in {s[3] for s in spots}:
        side = [s for s in spots if s[3] == edge]
        ends += [min(side, key=lambda s: (s[4], -s[0])), max(side, key=lambda s: (s[4], s[0]))]
    pairs = [
        (a, b) for a, b in combinations(ends, 2)
        if math.dist(a[1:3], b[1:3]) > 2 * PAD and (a[3] != b[3] or abs(a[4] - b[4]) > 2 * PAD)
    ]  # fmt: skip
    chosen = max(pairs, key=lambda p: math.dist(p[0][1:3], p[1][1:3]), default=(max(spots),))
    return tuple((round(s[1], 2), round(s[2], 2)) for s in chosen)


# Groups far from every edge -----------------------------------------------------------------------------


def group_guides(
    part: MadePart,
    groups: Sequence[Sequence[str]],
    *,
    pins: Sequence[str] = (),
    skip: Sequence[str] = (),
    team: TeamProfile | None = None,
    material: str = "PETG",
) -> list[PlateGuide]:
    """Guides for groups of holes in a plate that must fit something bought, wherever they are on the plate.

    The first hole of each is drilled from a mark made by hand, and the guide is turned to a line: see
    :class:`PlateGuide`. ``groups`` are labels of ``hole_table(part)``. Other holes between those of a group,
    such as the one for a gearbox's shaft, are drilled too, but for ``skip`` and those of another guide. A
    group that no such guide can hold is left out.

    ``pins`` has one label for each group, or ``""``: a hole of a group before it. The guide then goes on that
    hole, and needs none that is drilled by hand. So its holes are right beside that one as well.
    """
    job, out = _group_job(part, team or load_profile(), skip, material), list[PlateGuide]()
    taken = {tag for tags in groups for tag in tags}
    for tags, pin in zip(groups, pins or [""] * len(groups), strict=True):
        with suppress(FabError):
            made = (p for g in out for p in zip(g.setups[0].tags, g.stations, strict=True))
            bore = next((s.part.bore for t, s in made if t == pin and s.use != "pin"), None)
            if pin and bore is None:
                raise FabError(f"no guide before this one drills {pin}")
            out.append(_line_guide(job, tags, taken, (pin, bore) if pin and bore else None))
            taken.update(out[-1].setups[0].tags)
    return out


def _group_job(part: MadePart, team: TeamProfile, skip: Sequence[str] = (), material: str = "PETG") -> _Job:
    printer = max(team.printers, key=lambda p: math.prod(p.build_mm))
    return _Job(part.as_cut(), printer, material, "clip_on", frozenset(skip), team)


def why_no_guide(part: MadePart, tags: Sequence[str], team: TeamProfile) -> tuple[str, str]:
    """Why no printed guide holds these holes, and what the designer can do. Two empty texts if one could."""
    job, rows = _group_job(part, team), [r for r in hole_table(part) if r.tag in tags]
    another = "or hold that part in another way"
    try:
        choose_bushings(
            [Point(r.face, r.hole.x, r.hole.y, r.hole, r.tag) for r in rows], job.printer.clearance_press_mm
        )
        if part.stock().get("form") != "sheet":
            return (
                "they are too far from both ends for one guide that holds them all",
                f"move these holes nearer to an end, {another}",
            )
        _line_guide(job, tags)
    except HolesTooCloseError as close:
        return str(close).partition(";")[0], "hold that part in another way"
    except HoleWithoutBushingError as problem:
        size = next(r.drill for r in rows if r.tag == problem.tag)
        return (
            f"the catalog has no drill bushing for {size}, and none for a smaller drill to start with",
            "choose another drill for these holes, or add a bushing for it to the catalog, with its source",
        )
    except FabError as problem:
        return str(problem), f"move these holes nearer to an edge, {another}"
    return "", ""


def _line_guide(
    job: _Job, tags: Sequence[str], taken: Collection[str] = (), pin: tuple[str, float] | None = None
) -> PlateGuide:
    """The smallest guide for these holes, with either side along the line. FabError says why not.

    It also takes the holes between them, except those that are ``taken``. ``pin`` is a hole that is there
    already, and the size of the drill that made it.
    """
    shots = {s.tag: s for s in job.shots()}
    tags = [pin[0], *tags] if pin else tags
    if not set(tags) <= shots.keys() or len({shots[t].face for t in tags}) > 1:
        raise FabError("they are not all drilled from one face")
    d = datum(job.part, shots[tags[0]].face)
    corner = _Corner(shots[tags[0]].face, (d.x0, d.y0), (d.way, d.side), (d.end, d.edge))
    mine = [corner.measured(shots[t], 0) for t in tags]
    middle = [(min(v) + max(v)) / 2 for v in ([s.x for s in mine], [s.y for s in mine])]
    near = min(mine, key=lambda s: math.dist((s.x, s.y), middle))  # it is near to all the others
    first = mine[0] if pin else near
    mine = [first, *(s for s in mine if s is not first)]
    xs, ys = [s.x for s in mine], [s.y for s in mine]
    others = [
        corner.measured(s, 0) for t, s in shots.items()
        if t not in tags and t not in taken and s.face == corner.face
    ]  # fmt: skip
    between = [s for s in others if min(xs) <= s.x <= max(xs) and min(ys) <= s.y <= max(ys)]
    problem = FabError("no guide with a LINE side fits there")
    for items in ([*mine, *between], mine):  # without the holes between them there may be enough plastic
        found = []
        for along in (0, 1):
            try:
                found.append(_one_line_guide(job, corner, along, items, pin[1] if pin else None))
            except FabError as why:
                problem = why
        if found:
            return min(found, key=lambda g: math.prod(g.size))
    raise problem


def _one_line_guide(
    job: _Job, c: _Corner, along: int, items: Sequence[Shot], pin: float | None = None
) -> PlateGuide:
    """A guide whose longer side, parallel to the plate's first or second datum edge, is marked LINE."""
    work = as_drilled(job.part)
    points = [Point("+Z", *c.point(s.x, s.y, 0), s.hole, s.tag) for s in items]
    points[0] = replace(points[0], pin=pin)
    chosen = choose_bushings(points, job.printer.clearance_press_mm)
    radii = [b.body / 2 + EDGE + LAND for b, _ in chosen]
    plate = [high - low for low, high in face_limits(work, c.face)]
    low, high = [0.0, 0.0], [0.0, 0.0]
    for k, at in enumerate(([s.x for s in items], [s.y for s in items])):
        low[k] = min(a - r for a, r in zip(at, radii, strict=True))
        high[k] = max(a + r for a, r in zip(at, radii, strict=True)) + (0.0 if k == along else NAME)
    beds, reach = [b - 6 for b in job.printer.build_mm[:2]], _clamp_reach(job.team)
    wide = [b - a for a, b in zip(low, high, strict=True)]
    if any(w > bed for w, bed in zip(sorted(wide), sorted(beds), strict=True)):
        raise FabError(
            f"a guide for them is {inches(max(wide))} in long, and the printer makes {inches(max(beds))} in"
        )
    if wide[along] < LINE_SIDE:
        middle = min(max((low[along] + high[along]) / 2, LINE_SIDE / 2), plate[along] - LINE_SIDE / 2)
        low[along] = min(low[along], middle - LINE_SIDE / 2)
        high[along] = max(high[along], middle + LINE_SIDE / 2)
    gap, roof = _heights([b for b, _ in chosen], job.printer.clearance_press_mm)
    problem = "they are too near to an edge for a guide with a LINE side"
    for start, end in _longer(low, high, plate, reach):
        start[1 - along] = NEAT * math.floor(start[1 - along] / NEAT)
        size = [b - a for a, b in zip(start, end, strict=True)]
        if min(start) < 0 or size[along] <= size[1 - along]:
            continue  # over the edge that the line is measured from, or the other side is the longer one
        guide = PlateGuide(
            **job.common(), chip_gap=gap, roof=roof, corner=c.point(start[0], start[1], 0), toward=c.toward,
            size=(round(size[0], 2), round(size[1], 2)), edges=c.edges, fences=(False, False),
            thickness=float(job.part.stock()["thickness"]),
            stations=tuple(
                Station("+Z", p.x, p.y, p.hole.hole.diameter, b.part_number or "", use)
                for p, (b, use) in zip(points, chosen, strict=True)
            ),
            setups=(Setup(c.face, locate="hole", tags=tuple(s.tag for s in items)),),
        )  # fmt: skip
        if _fits_bed(guide, beds) and len(pads := _pads(work, guide, reach)) == 2:  # one would let it turn
            return replace(guide, pads=pads)
        problem = (
            "no guide that the printer can make goes from there to where a common clamp reaches, "
            f"{inches(reach)} in from an edge of the plate"
        )
    raise FabError(problem)


def _longer(
    low: Sequence[float], high: Sequence[float], plate: Sequence[float], reach: float
) -> list[tuple[list[float], list[float]]]:
    """The box round the holes, and boxes that go on towards one edge until clamps reach them, small first.

    Those are wide enough for two clamps side by side.
    """
    boxes, wide = [(list(low), list(high))], 3 * PAD + 6
    for k in (0, 1):
        start, end, other = list(low), list(high), 1 - k
        if end[other] - start[other] < wide:
            middle = min(max((start[other] + end[other]) / 2, wide / 2), plate[other] - wide / 2)
            start[other] = min(start[other], middle - wide / 2)
            end[other] = max(end[other], middle + wide / 2)
        for more in (0.0, PAD):
            near, far = list(start), list(end)
            near[k] = min(near[k], max(0.0, min(near[k], reach - PAD / 2) - more))
            far[k] = max(far[k], min(plate[k], max(far[k], plate[k] - reach + PAD / 2) + more))
            boxes += [(near, list(end)), (list(start), far)]
    return sorted(boxes, key=lambda b: math.prod(e - s for s, e in zip(*b, strict=True)))


__all__ = [
    "DRILL_CLEARANCE", "OPPOSITE", "Shot", "Window", "clamps_reach", "drill_guides", "drill_needed",
    "drilled_by", "error_stack", "far_wall_error", "goes_through_both", "group_error", "group_guides",
    "not_drilled", "place_error", "placed_errors", "shafts_error", "shots", "split", "tube_variation",
    "turned_error",     "why_no_guide", "work_depth",
]  # fmt: skip
