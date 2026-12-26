"""Checking a guide against the part it is for.

``put_on`` builds a small assembly: the part, the guide and its bushings. The checks then compare the real
solids. A bushing pocket and the hole under it are found by their cylinders, so a wrong hole list, a
mirrored pattern or a guide for an old version of the part shows up here::

    report = check_guides(tube, guides, team)
    assert not report.findings(Severity.ERROR)  # report.ok is stricter: it also wants nothing unresolved
"""

from __future__ import annotations

import math
from collections.abc import Collection, Iterator, Mapping, Sequence
from dataclasses import dataclass, replace
from typing import TYPE_CHECKING, Any, ClassVar

from frccad.catalog.registry import component
from frccad.checks.context import Context
from frccad.checks.findings import (
    Finding,
    Method,
    Report,
    check,
    error,
    info,
    run_checks,
    unresolved,
    warning,
)
from frccad.checks.interference import Scene, find_overlaps
from frccad.checks.manufacturing import (
    drill_for,
    drill_reach,
    fits_printer,
    position_needed,
    printed_size,
    width_at,
)
from frccad.core.assembly import Assembly, Placed
from frccad.core.features import MadePart
from frccad.core.frames import Frame
from frccad.core.interfaces import Interface, Profile, Shaft
from frccad.core.part import LOD, Origin, Part, Representation
from frccad.fab.fixtures import MarkingTool, MiterGuide, PunchTemplate
from frccad.fab.guides import (
    EAR,
    FINGER_FORCE,
    MIN_WEB,
    PAD,
    SCREW_DOWN,
    SCREW_TIP,
    WEAK_WAY,
    DrillGuide,
    ShaftGuide,
    Station,
    TubeGuide,
    print_strength,
)
from frccad.fab.planning import OPPOSITE, drill_needed, shots, tube_variation, work_depth
from frccad.fab.printed import PrintedTool
from frccad.fab.shop import hole_table, stamp
from frccad.parts.stock import RectTube
from frccad.team.profile import Accuracy, TeamProfile, load_profile
from frccad.units import format_length, inch
from frccad.values import MissingDataError

if TYPE_CHECKING:
    from build123d.topology import Compound, Solid

    Body = Solid | Compound

POSITION_TOLERANCE = 0.02  # mm between a pocket's axis and its hole's axis on the solids
NUDGE = 0.3  # mm the guide is pushed towards each datum to prove that it really touches there
# Drill-to-bushing clearance, docs/research/09 section 4.2. Bushing slop is tiny next to print accuracy.
DRILL_CLEARANCE = inch(0.0014)


@dataclass(eq=False, kw_only=True)
class DrillPath(Part):
    """The space a drill sweeps, from above the guide down to the far side of its cut. Not a real part."""

    diameter: float
    length: float

    default_origin: ClassVar[Origin] = Origin.REFERENCE

    def interfaces(self) -> Mapping[str, Interface]:
        return {"axis": Interface("axis", Frame.identity(), Shaft(Profile.ROUND, self.diameter, self.length))}

    def representation(self, lod: LOD) -> Representation:
        return Representation.EXACT

    def build(self, lod: LOD) -> Body:
        from build123d import Cylinder, Pos

        return Pos(0, 0, self.length / 2) * Cylinder(self.diameter / 2, self.length)


@dataclass(eq=False, kw_only=True)
class Ring(Part):
    """The plastic that must be there round a pocket. Not a real part."""

    inner: float
    outer: float
    length: float

    default_origin: ClassVar[Origin] = Origin.REFERENCE

    def interfaces(self) -> Mapping[str, Interface]:
        return {}

    def build(self, lod: LOD) -> Body:
        from build123d import Cylinder, Pos

        ring: Any = Cylinder(self.outer / 2, self.length) - Cylinder(self.inner / 2, 2 * self.length)
        return Pos(0, 0, self.length / 2) * ring


def put_on(part: MadePart, guide: DrillGuide | MarkingTool, setup: int = 0) -> Assembly:
    """The guide on the part, with its bushings pressed in, joined by the faces that really touch."""
    if isinstance(guide, MarkingTool):
        out = Assembly(f"{part.part_id or part.description} {guide.face} marking".strip())
        out.add(part, "work", at=Frame.identity())
        out.add(guide, "guide", at=guide.place(part))
        return out
    where = guide.setups[setup]
    out = Assembly(f"{part.part_id or part.description} {where.face} {where.end} {setup + 1}".strip())
    work = out.add(part, "work", at=Frame.identity())
    node = out.add(guide, "guide", at=None if where.face in part.interfaces() else guide.place(part, where))
    if where.face in part.interfaces():
        length = float(part.stock().get("length", 0.0))
        far = where.end == "end"
        seat = work[where.face].shifted(x=length - where.shift if far else where.shift)
        out.mount(node["seat"], seat.turned(180) if far else seat, note="guide sits on the drilled face")
        if isinstance(guide, TubeGuide):
            wall = work[_datum_face(part, guide, setup)].shifted(
                x=length - where.shift if far else where.shift
            )
            out.mount(node["datum"], wall, note="tube is pushed against the datum wall")
            if guide.has_stop:
                out.mount(node["stop"], work[where.end], note="tube end is against the stop")
    elif isinstance(guide, ShaftGuide) and "axis" in part.interfaces():
        at = float(part.stock()["length"]) - where.shift if where.end == "end" else where.shift
        out.on_shaft(node["shaft"], work["axis"], at=at, flip=where.end == "end", note="shaft lies in the V")
    for i, s in enumerate(guide.stations, 1):
        bushing = out.add(s.part, f"bushing{i}")
        out.on_shaft(bushing["body"], node[f"bushing{i}"], contact="press", note="pressed into the print")
    return out


def _datum_face(part: MadePart, guide: TubeGuide, setup: int) -> str:
    """The part's face behind the datum wall, found from where the guide really is."""
    way = guide.place(part, guide.setups[setup]).direction((0, 1 if guide.datum_wall == "+Y" else -1, 0))
    return max(
        part.faces(), key=lambda f: sum(a * b for a, b in zip(part.faces()[f].z_axis, way, strict=True))
    )


def check_guides(
    part: MadePart,
    guides: Sequence[DrillGuide | MarkingTool] | DrillGuide | MarkingTool,
    team: TeamProfile | None = None,
) -> Report:
    """Run every fixture check on every setup of these guides. Punch templates and miter guides work too.

    The report is OK only when each guide fits, matches the part it is given, and can be printed.
    """
    guides = [guides] if isinstance(guides, (DrillGuide, MarkingTool)) else list(guides)
    bench = Assembly(part.part_id or part.description)
    lo, hi = part.bounds()
    pitch = math.dist(lo[1:], hi[1:]) + 200
    n = 0
    for i, g in enumerate(guides, 1):
        for k in range(len(g.setups) if isinstance(g, DrillGuide) else 1):
            bench.add(put_on(part, g, k), f"guide{i}_setup{k + 1}", at=Frame.at(y=n * pitch))
            n += 1
    return run_checks(Context(bench, team=team or load_profile()), only=["fixture"])


# Reading the solids -----------------------------------------------------------------------------------


@dataclass(frozen=True, slots=True)
class _Job:
    """One guide on one part, found in the assembly."""

    path: str
    guide: DrillGuide
    at: Frame
    part: MadePart
    work: Placed  # with square ends, as it is while it is drilled
    placed: Placed
    setup: int

    def tag(self, station: Station) -> str:
        return self.guide.setups[self.setup].tags[self.guide.stations.index(station)]

    def face_of(self, station: Station) -> str:
        """The part's face under a bushing, from where the guide really is."""
        way = (self.work.frame.inverse() @ self.at).direction(self.guide.wall_frame(station.wall).z_axis)
        faces = self.part.faces()
        return max(faces, key=lambda f: sum(a * b for a, b in zip(faces[f].z_axis, way, strict=True)))

    def depth(self, station: Station) -> float:
        """How far the drill goes into the work."""
        hole = next((r.hole for r in hole_table(self.part) if r.tag == self.tag(station)), None)
        if hole is None:  # a guide for another version of the part, which fixture.revision reports
            return _first_wall(self.part)
        return work_depth(self.part, hole, both=station.both)


def _jobs(ctx: Context) -> Iterator[_Job]:
    by_path = {p.path: p for p in ctx.parts}
    for p in ctx.parts:
        if not isinstance(p.part, DrillGuide):
            continue
        folder = p.path.rpartition("/")[0]
        work = by_path.get(f"{folder}/work" if folder else "work")
        if work is None or not isinstance(work.part, MadePart):
            continue
        guide, part, relative = p.part, work.part, work.frame.inverse() @ p.frame
        near = [
            (guide.place(part, s).distance_to(relative), i)
            for i, s in enumerate(guide.setups)
            if s.face in part.faces()
        ]
        setup = min(near)[1] if near else 0
        yield _Job(p.path, guide, p.frame, part, replace(work, part=as_drilled(part)), p, setup)


def as_drilled(part: MadePart) -> MadePart:
    """The part as it is when the guide goes on. Angled ends are cut last, because guides push on the end."""
    if isinstance(part, RectTube) and (part.start_cut or part.end_cut):
        return replace(part, start_cut=None, end_cut=None)
    return part


def _marking(ctx: Context) -> Iterator[tuple[Placed, MarkingTool, Placed, MadePart]]:
    """(the placed tool, the tool, the placed work, the part) for each tool that only marks."""
    by_path = {p.path: p for p in ctx.parts}
    for p in ctx.parts:
        if isinstance(p.part, MarkingTool):
            folder = p.path.rpartition("/")[0]
            work = by_path.get(f"{folder}/work" if folder else "work")
            if work is not None and isinstance(work.part, MadePart):
                yield p, p.part, work, work.part


@dataclass(frozen=True, slots=True)
class Hollow:
    """A cylindrical hole found on a solid: a point on its axis, its direction and its diameter."""

    axis: Frame
    diameter: float
    low: float  # extent along the axis, from the frame's origin
    high: float


_hollows: dict[str, tuple[Hollow, ...]] = {}


def hollows(part: Part) -> tuple[Hollow, ...]:
    """Every inside cylinder of a part's solid, in the part's coordinates."""
    if part.key not in _hollows:
        from build123d import GeomType

        out = []
        for f in part.shape().faces():
            axis = f.axis_of_rotation if f.geom_type == GeomType.CYLINDER else None
            if axis is None or f.radius is None:
                continue
            p, d = axis.position, axis.direction
            frame = Frame.looking((p.X, p.Y, p.Z), (d.X, d.Y, d.Z))
            on, n = f.position_at(0.5, 0.5), f.normal_at(0.5, 0.5)
            x, y, _ = frame.inverse().point((on.X, on.Y, on.Z))
            nx, ny, _ = frame.inverse().direction((n.X, n.Y, n.Z))
            if x * nx + y * ny > 0:
                continue  # an outside surface
            heights = [frame.inverse().point((v.X, v.Y, v.Z))[2] for v in f.vertices()]
            out.append(Hollow(frame, 2 * f.radius, min(heights), max(heights)))
        _hollows[part.key] = tuple(out)
    return _hollows[part.key]


# Checks -----------------------------------------------------------------------------------------------


@check(
    "fixture.revision", "Guides belong to this version of the part", Method.EXACT,
    limits=["Compares the guide file, not the plastic in your hand. Read the code engraved on it."],
)  # fmt: skip
def check_revision(ctx: Context) -> Iterator[Finding]:
    found = [(j.path, j.guide, j.part) for j in _jobs(ctx)]
    found += [(p.path, tool, part) for p, tool, _, part in _marking(ctx)]
    for path, tool, part in ctx.examine(found):
        if tool.made_for != part.key:
            yield error(
                f"this guide was made for version {tool.revision} of {tool.part_id or 'the part'}, "
                f"but the part is now {stamp(part)}", path,
                fix="make the guides again with drill_guides(part), print them and scrap the old ones",
            )  # fmt: skip


@check(
    "fixture.holes", "Every bushing points at its hole", Method.EXACT,
    limits=["Compares the CAD solids. A warped or badly scaled print is not seen."],
)  # fmt: skip
def check_holes(ctx: Context) -> Iterator[Finding]:
    drilled: dict[str, set[tuple[str, str]]] = {}  # by part: (hole, the face of the wall it is drilled in)
    parts: dict[str, tuple[MadePart, str]] = {}
    for j in _jobs(ctx):
        parts[j.part.key] = (j.part, j.path)
        into = j.work.frame.inverse() @ j.at
        pockets = hollows(j.guide)
        for i, s in enumerate(ctx.examine(j.guide.stations), 1):
            name = f"bushing {i} ({drill_for(s.part.bore).name})"
            pocket = _pocket_on_solid(pockets, j.guide, s)
            if pocket is None:
                yield error(f"{name} has no pocket in the guide", j.path)
                continue
            axis = into @ pocket.axis
            best = _hole_under(j, s, axis)
            if best is None:
                yield error(f"{name} points at no hole", j.path, fix="make the guides again")
                continue
            offset, tilt = best
            if offset > POSITION_TOLERANCE or tilt > 0.05:
                yield error(
                    f"{name} is {offset:.2f} mm and {tilt:.2f} degrees from its hole", j.path,
                    measured=offset, limit=POSITION_TOLERANCE, unit="mm", fix="make the guides again",
                )  # fmt: skip
        done = drilled.setdefault(j.part.key, set())
        for s in j.guide.stations:
            if s.use != "pin":
                face = j.face_of(s)
                done |= {(j.tag(s), f) for f in ((face, OPPOSITE[face]) if s.both else (face,))}
    for key, (part, path) in parts.items():
        if missing := not_drilled(part, drilled[key]):
            yield warning(f"no guide here drills {', '.join(missing)}", path)


def not_drilled(part: MadePart, done: Collection[tuple[str, str]]) -> list[str]:
    """Holes that a set of (hole, face) leaves out, with the wall when only one of two is missing."""
    walls: dict[str, list[str]] = {}
    for s in shots(part):
        walls.setdefault(s.tag, []).append(s.face)
    left = {t: [f for f in faces if (t, f) not in done] for t, faces in walls.items()}
    whole = [t for t, faces in left.items() if faces == walls[t]]
    return whole + [f"{t} in the {f} wall" for t, faces in left.items() for f in faces if t not in whole]


@check(
    "fixture.pins", "The pin of a moved guide fits the hole it goes through", Method.EXACT,
    limits=["A pilot opened to its full size too early leaves the pin loose. The job card says when."],
)  # fmt: skip
def check_pins(ctx: Context) -> Iterator[Finding]:
    jobs = list(_jobs(ctx))
    made: dict[tuple[str, str, str], float] = {
        (j.part.key, j.tag(s), j.face_of(s)): s.part.bore
        for j in jobs
        for s in j.guide.stations
        if s.use != "pin"
    }
    pins = [(j, s) for j in jobs for s in j.guide.stations if s.use == "pin"]
    for j, s in ctx.examine(pins):
        tag, bore = j.tag(s), made.get((j.part.key, j.tag(s), j.face_of(s)))
        if bore is None:
            yield unresolved(
                f"no guide here drills {tag}, so the size of the hole for the pin is not known", j.path,
                fix="check all the guides of a part together: check_guides(part, guides)",
            )  # fmt: skip
        elif abs(bore - s.part.bore) > 0.01:
            yield error(
                f"the pin is {drill_for(s.part.bore)}, but {tag} was drilled {drill_for(bore)}", j.path,
                measured=s.part.bore, limit=bore, unit="mm", fix="make the guides again",
            )  # fmt: skip


@check(
    "fixture.marks", "Punch templates and miter guides mark the right places", Method.EXACT,
    limits=["Compares the CAD solids, not how well the mark is made by hand."],
)  # fmt: skip
def check_marks(ctx: Context) -> Iterator[Finding]:
    for p, tool, work, part in ctx.examine(_marking(ctx)):
        for hit in find_overlaps([work, p]):
            yield error(f"the guide cuts {hit.depth:.2f} mm into the work", p.path, at=hit.at)
        into = work.frame.inverse() @ p.frame
        if isinstance(tool, PunchTemplate):
            finished = {r.tag: r.hole.hole.diameter for r in hole_table(part)}
            for tag, x, y, d in tool.marks:
                spot = Frame.at(x, y)
                own = [h for h in hollows(tool) if abs(h.diameter - d - tool.slip) < 0.01]
                own = [h for h in own if h.axis.axis_offset(spot)[0] < 0.5]
                there = [h for h in hollows(part) if abs(h.diameter - finished.get(tag, -1.0)) < 0.01]
                off = min(
                    (max(h.axis.axis_offset(into @ o.axis)) for o in own for h in there), default=math.inf
                )
                if off > POSITION_TOLERANCE:
                    yield error(f"mark {tag} is not over a hole of its size", p.path, fix="make it again")
        elif isinstance(tool, MiterGuide):
            slot, cut = _planes(tool, into), _planes(part, Frame.identity())
            best = min((_plane_gap(a, b) for a in slot for b in cut), default=(math.inf, math.inf))
            if best[1] > POSITION_TOLERANCE or best[0] > 0.02:
                yield error("the slot does not lie on the part's angled cut", p.path, fix="make it again")


def _planes(part: Part, at: Frame) -> list[Frame]:
    """Every flat face that is not square to the part's own axes, as a frame with Z along its normal."""
    from build123d import GeomType

    out = []
    for f in part.shape().faces():
        if f.geom_type == GeomType.PLANE and f.area > 20:
            n, c = f.normal_at(), f.center()
            if max(abs(n.X), abs(n.Y), abs(n.Z)) < 0.9999:
                out.append(at @ Frame.looking((c.X, c.Y, c.Z), (n.X, n.Y, n.Z)))
    return out


def _plane_gap(a: Frame, b: Frame) -> tuple[float, float]:
    """(angle in degrees, distance) between two planes; the direction of the normals does not matter."""
    along = abs(sum(x * y for x, y in zip(a.z_axis, b.z_axis, strict=True)))
    return math.degrees(math.acos(min(1.0, along))), abs(b.inverse().point(a.origin)[2])


def _pocket_on_solid(pockets: Sequence[Hollow], guide: DrillGuide, s: Station) -> Hollow | None:
    wide = s.part.body + guide.press
    want = guide.pocket(s)
    near = [
        h
        for h in pockets
        if abs(h.diameter - wide) < 0.01
        and h.axis.axis_offset(want)[0] < 0.5
        and h.axis.axis_offset(want)[1] < 1
    ]
    return min(near, key=lambda h: want.axis_offset(h.axis)[0], default=None)


def _hole_under(j: _Job, s: Station, axis: Frame) -> tuple[float, float] | None:
    """(offset, tilt) of the nearest hole of the right size in the work, measured at the drilled face."""
    into = j.work.frame.inverse() @ j.at
    surface = into @ j.guide.wall_frame(s.wall)
    entry = surface.shifted(s.x, s.y)
    # On a turned end the metal starts lower than the flat that the guide sits on.
    low = 0.5
    if isinstance(j.guide, ShaftGuide):
        x, _, _ = j.part.faces()[j.face_of(s)].inverse().point(entry.origin)
        round_, r = width_at(j.part, x) / 2, s.finished / 2
        low += j.guide.across_flats / 2 - math.sqrt(max(round_**2 - r**2, 0.0))
    found = []
    for h in hollows(j.part):
        if abs(h.diameter - s.finished) > 0.01:
            continue
        top = max(surface.inverse().point(h.axis.point((0, 0, z)))[2] for z in (h.low, h.high))
        if not -low <= top <= 0.5:
            continue  # this hole does not come out of the face under the bushing
        offset, _ = h.axis.axis_offset(entry)
        found.append((offset, axis.axis_offset(h.axis)[1], axis.axis_offset(h.axis)[0]))
    if not found:
        return None
    offset, tilt, across = min(found)
    return max(offset, across), tilt


@check(
    "fixture.fit", "The guide goes on the work and touches only where it should", Method.EXACT,
    assumes=["Tube size varies as the Aluminum Association tables allow for 1 x 2 in tube."],
    limits=["The work is drawn at its nominal size; bigger work is checked by arithmetic.",
            "Twist and bend of the stock are not included."],
)  # fmt: skip
def check_fit_on_work(ctx: Context) -> Iterator[Finding]:
    for j in ctx.examine(_jobs(ctx)):
        for hit in find_overlaps([j.work, j.placed]):
            yield error(
                f"the guide cuts {hit.depth:.2f} mm into the work", j.path,
                measured=hit.depth, limit=0.0, unit="mm", at=hit.at, fix="make the guides again",
            )  # fmt: skip
        if isinstance(j.guide, TubeGuide) and j.guide.style != "corner":
            try:
                most = max(tube_variation(j.guide.across), tube_variation(j.guide.depth))
            except MissingDataError as missing:
                yield unresolved(str(missing), j.path)
                continue
            if j.guide.slack < most:
                yield error(
                    "the biggest tube allowed by the standard does not fit in this guide", j.path,
                    measured=j.guide.slack, limit=most, unit="mm",
                )  # fmt: skip


@check(
    "fixture.seating", "The guide touches its datum face, datum wall and end stop", Method.MESH,
    limits=["Whether it stays there depends on the clamps."],
)  # fmt: skip
def check_seating(ctx: Context) -> Iterator[Finding]:
    """Joins compare the named faces. Nudging the guide then proves that real plastic is behind them."""
    guides = {j.path for j in _jobs(ctx)}
    for prefix, join in ctx.examine(ctx.assembly.all_joins()):
        if join.moving.node.name != "guide" or prefix + "guide" not in guides:
            continue
        offset, tilt = join.moving.node.parent.claim_error(join)
        if offset > POSITION_TOLERANCE or tilt > 0.05:
            yield error(
                f"{join.note}: not true, it is {offset:.2f} mm and {tilt:.2f} degrees away", prefix + "guide",
                measured=offset, limit=POSITION_TOLERANCE, unit="mm", fix="make the guides again",
            )  # fmt: skip
    scene = Scene()
    for j in _jobs(ctx):
        for what, way in j.guide.rests_on().items():
            moved = j.at.shifted(*(NUDGE * w for w in way))
            hit = scene.overlap(j.work, Placed(j.path, j.guide, moved, j.placed.node, (), frozenset()))
            if hit is None:
                yield unresolved(f"could not test whether the guide rests on {what}", j.path)
            elif hit[0] < 1.0:
                yield error(
                    f"nothing on the guide rests on {what}", j.path, fix="make the guides again",
                    measured=hit[0], limit=1.0, unit="mm3",
                )  # fmt: skip


@check(
    "fixture.pocket-walls", "There is enough plastic round every bushing", Method.MESH,
    limits=["Looks at the bushing's length, not at the slope below it."],
)  # fmt: skip
def check_pocket_walls(ctx: Context) -> Iterator[Finding]:
    scene = Scene()
    for j in _jobs(ctx):
        for i, s in enumerate(ctx.examine(j.guide.stations), 1):
            inner = s.part.body + j.guide.press + 0.05
            ring = Ring(inner=inner, outer=inner + 2 * MIN_WEB - 0.1, length=s.part.length - 1.5)
            at = (j.at @ j.guide.pocket(s)).shifted(z=1.0)  # below the engraving
            found = scene.overlap(j.placed, Placed("ring", ring, at, j.placed.node, (), frozenset()))
            if found is None:
                yield unresolved(f"could not measure the plastic round bushing {i}", j.path)
            elif found[0] < 0.995 * ring.shape().volume:
                yield error(
                    f"bushing {i} has less than {MIN_WEB} mm of plastic round it", j.path, limit=MIN_WEB,
                    unit="mm", fix="use a smaller bushing, or space the holes further apart",
                )  # fmt: skip


@check(
    "fixture.drill-path", "The drill goes through guide and work without touching plastic", Method.EXACT,
    limits=["The drill chuck and the press head are not checked."],
)  # fmt: skip
def check_drill_path(ctx: Context) -> Iterator[Finding]:
    for j in _jobs(ctx):
        here = [j.placed]
        for i, s in enumerate(ctx.examine(j.guide.stations), 1):
            long = 30 + drill_needed(j.guide, s, j.depth(s))  # breaks out behind the last wall
            path = DrillPath(diameter=s.part.bore + 0.4, length=round(long, 3))
            start = (j.at @ j.guide.pocket(s)).shifted(z=-30)
            here.append(Placed(f"bushing {i}", path, start, j.placed.node, (), frozenset()))
        for hit in find_overlaps(here, pairs=[(0, i) for i in range(1, len(here))]):
            yield error(
                f"the drill in {hit.b} cuts into the guide", j.path, measured=hit.depth, limit=0.0,
                unit="mm", at=hit.at,
            )  # fmt: skip


@check(
    "fixture.drill-reach", "A normal drill reaches through the guide and the work", Method.CALCULATION,
    assumes=["Jobber length drills with 25 mm of shank in the chuck."],
    limits=["Assumes the drill stops 2 mm past the far surface."],
)  # fmt: skip
def check_reach(ctx: Context) -> Iterator[Finding]:
    for j in _jobs(ctx):
        need: dict[float, float] = {}
        for s in ctx.examine(j.guide.stations):
            if s.use == "pin":
                continue
            d = s.part.bore
            need[d] = max(need.get(d, 0.0), drill_needed(j.guide, s, j.depth(s)))
        for d, depth in need.items():
            try:
                reach = drill_reach(d)
            except MissingDataError:
                yield unresolved(
                    f"the length of a {drill_for(d)} drill is not in the catalog; "
                    f"this guide needs {format_length(depth)} of it below the chuck", j.path, measured=depth,
                    fix="add a jobber drill length table to the catalog",
                )  # fmt: skip
                continue
            if depth > reach:
                yield error(
                    f"a {drill_for(d)} jobber drill is too short for this guide", j.path,
                    measured=depth, limit=reach, unit="mm", fix="use an extra-length drill",
                )  # fmt: skip


def _first_wall(part: MadePart) -> float:
    stock = part.stock()
    return float(stock.get("wall") or stock.get("thickness") or stock.get("across_flats") or 0.0)


@check(
    "fixture.removal", "The guide can be put on and taken off", Method.MESH,
    assumes=["Pins and clamps are out."],
    limits=["Tests a few positions along a straight path."],
)  # fmt: skip
def check_removal(ctx: Context) -> Iterator[Finding]:
    for j in ctx.examine(_jobs(ctx)):
        guide, far = j.guide, 0.0
        if isinstance(guide, ShaftGuide) or (isinstance(guide, TubeGuide) and guide.style == "slip_on"):
            way = (-1.0, 0.0, 0.0)
            far = guide.span + 10
        else:
            way = (0.0, 0.0, 1.0)
            far = 30.0
        for share in (0.05, 0.3, 0.6, 1.0):
            moved = j.at.shifted(*(share * far * w for w in way))
            there = Placed(j.path, guide, moved, j.placed.node, (), frozenset())
            if hits := find_overlaps([j.work, there], exact=False):
                yield error(
                    "the guide catches on the work when it is taken off", j.path, at=hits[0].at,
                    measured=hits[0].depth, limit=0.0, unit="mm", fix="use style='clip_on' or 'corner'",
                )  # fmt: skip
                break


@check(
    "fixture.clamps", "There is room to clamp the guide, and it survives clamping", Method.CALCULATION,
    assumes=[f"A clamp screw turned hard by hand pushes about {FINGER_FORCE:.0f} N (estimate).",
             "Strength across print layers is a quarter of the datasheet value."],
    limits=["Assumes a solid print. Thin walls and low infill are weaker.",
            "Does not know which clamps the team owns."],
)  # fmt: skip
def check_clamps(ctx: Context) -> Iterator[Finding]:
    for j in ctx.examine(_jobs(ctx)):
        guide = j.guide
        pads = guide.clamp_pads()
        for x, y in pads:
            for s in guide.stations:
                wide = (s.part.head or (s.part.body, 0.0))[0] / 2
                if s.wall == "+Z" and math.hypot(s.x - x, s.y - y) < wide + PAD / 2 - 2.5:
                    yield error(f"a clamp foot at x={x:.0f} mm would sit on a bushing", j.path)
        if not pads and not isinstance(guide, ShaftGuide):
            yield warning(
                "there is no clear place on this guide for a clamp foot", j.path,
                fix="hold the work and the guide together in a vise with soft jaws",
            )  # fmt: skip
        part, into = as_drilled(j.part), j.work.frame.inverse() @ j.at
        whole, drilled = replace(part, holes=[]).shape(), part.shape()
        for what, at in guide.presses():
            ring = [(0, 0), (SCREW_TIP, 0), (-SCREW_TIP, 0), (0, SCREW_TIP), (0, -SCREW_TIP)]
            spots = [(into @ at).point((x, y, -0.5)) for x, y in ring]
            if all(whole.is_inside(p) for p in spots):
                if "screw" in what and not all(drilled.is_inside(p) for p in spots):
                    yield warning(
                        f"the {what} at x={at.origin[0]:.0f} mm pushes where the part has a hole", j.path,
                        fix="drill that hole after this guide is done",
                    )  # fmt: skip
            else:
                yield error(
                    f"the {what} at x={at.origin[0]:.0f} mm is not over the work and holds nothing", j.path,
                    fix="make the guides again, or drill the part before it is cut to length",
                )  # fmt: skip
        if isinstance(guide, TubeGuide) and guide.style == "clip_on":
            root = EAR * guide.ear**2 / 6
            stress = FINGER_FORCE * (SCREW_DOWN + guide.chip_gap) / root
            strong = WEAK_WAY * print_strength(guide.material)
            if stress > strong:
                yield error(
                    "a clamp screw can snap the clamp ear", j.path, measured=stress, limit=strong, unit="MPa"
                )


@check(
    "fixture.printer", "The guide fits a printer the way it must be printed", Method.EXACT,
    limits=["Does not add a brim."],
)  # fmt: skip
def check_printer(ctx: Context) -> Iterator[Finding]:
    team = ctx.team
    if team is None:
        raise MissingDataError("the team profile")
    tools = {p.part.key: p for p in ctx.parts if isinstance(p.part, PrintedTool)}
    for p in ctx.examine(tools.values()):
        assert isinstance(p.part, PrintedTool)
        size = printed_size(p.part)
        if not any(fits_printer(size, q.build_mm) for q in team.printers):
            yield error(
                f"the guide is {' x '.join(f'{s:.0f}' for s in size)} mm, too big to print", p.path,
                measured=max(size), limit=max(max(q.build_mm) for q in team.printers), unit="mm",
            )  # fmt: skip
        if isinstance(p.part, DrillGuide):
            up = p.part.print_frame()
            flat = [s for s in p.part.stations if abs(up.direction(p.part.pocket(s).z_axis)[2]) < 0.9]
            if flat:
                yield info(
                    f"pockets for {len(flat)} bushings print on their side, so they come out slightly oval; "
                    "ream or drill them to size before pressing the bushings in", p.path,
                )  # fmt: skip


@check(
    "fixture.accuracy", "The errors that add up stay within what the holes need", Method.CALCULATION,
    assumes=["Placement accuracy of one setup is the team profile's 'printed_guide' value.",
             "Errors that build up from step to step are added, not averaged (worst case)."],
    limits=["Only holes that name their screw say what they need.",
            "The profile's accuracy values are assumptions until the team measures a first part."],
)  # fmt: skip
def check_accuracy(ctx: Context) -> Iterator[Finding]:
    team = ctx.team
    if team is None:
        raise MissingDataError("the team profile")
    for j in ctx.examine(_jobs(ctx)):
        stack = error_stack(j.guide, j.setup, team)
        if lean := max(
            (far_wall_error(j.guide, s, j.depth(s)) for s in j.guide.stations if s.both), default=0
        ):
            stack.append(("lean to the far wall", lean))
        total = sum(v for _, v in stack)
        names = {r.tag: r.hole for r in hole_table(j.part)}
        needs = [
            n
            for t in j.guide.setups[j.setup].tags
            if t in names and (n := position_needed(names[t])) is not None
        ]
        words = " + ".join(f"{name} {value:.2f}" for name, value in stack)
        if needs and total > min(needs):
            yield warning(
                f"holes may be {total:.2f} mm from their place ({words}), and the tightest needs "
                f"{min(needs):.2f} mm", j.path, measured=total, limit=min(needs), unit="mm",
                fix="drill these holes through the mating part, or use a larger clearance hole",
            )  # fmt: skip
        elif len(stack) > 1:
            yield info(
                f"holes are within about {total:.2f} mm of their place from the start end ({words})", j.path
            )


def error_stack(guide: DrillGuide, setup: int, team: TeamProfile) -> list[tuple[str, float]]:
    """What adds to the error of a hole's distance from the start end, in mm, worst case."""
    one = team.accuracy[Accuracy.GUIDE].value
    s = guide.setups[setup]
    out = [("guide", one)]
    if s.locate == "pin":
        shop = component("generic.shop-process-capability")
        oversize = inch(shop.option(process="drill press, hole size")["tolerance_in"])
        pin = DRILL_CLEARANCE + oversize / 2  # a drill shank in the bushing and in the hole it follows
        out.append((f"{s.chain} step{'s' * (s.chain > 1)} along by pin", s.chain * (one + pin)))
    if s.from_line:
        out.append(("setting to a scribed line", team.accuracy[Accuracy.HAND].value))
    if s.end == "end":
        out.append(("cut length", team.accuracy[Accuracy.SAW].value))
    return out


def far_wall_error(guide: DrillGuide, station: Station, depth: float) -> float:
    """How far a drill can lean by the far wall: clearance x (1/2 + distance / bushing length)."""
    return DRILL_CLEARANCE * (0.5 + (guide.top - station.part.length + depth) / station.part.length)


__all__ = ["DrillPath", "as_drilled", "check_guides", "error_stack", "far_wall_error", "hollows", "put_on"]
