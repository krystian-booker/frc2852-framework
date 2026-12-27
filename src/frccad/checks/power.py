"""Checks on belts, chain, gears, shafts and bearings.

They read what the parts and joins already say, so a design needs no extra input beyond a few tags::

    a.add(roller, "roller", tags={"load"})        # what the motor is supposed to turn
    a.add(axle, "axle", tags={"dead-axle"})       # this shaft is bolted down and does not turn
    a.add(pinion, "pinion", tags={"retained"})    # held along its shaft by something not modelled
    a.add(chain_guide, "guide", tags={"idle"})    # turns freely, and nothing drives it

    report = run_checks(Context(a), only=["power"])
"""

from __future__ import annotations

import heapq
import math
from collections import defaultdict, deque
from collections.abc import Iterator
from dataclasses import dataclass, field, replace
from functools import cached_property
from itertools import pairwise
from weakref import WeakKeyDictionary

import numpy as np

from frccad.calc.shafts import declared
from frccad.calc.transmission import (
    BELT_SLACK,
    BELT_TIGHT,
    CHAIN_CLOSER,
    CHAIN_SLACK,
    CHAIN_TIGHT,
    RATING_TABLES,
    Adjuster,
    Loop,
    LoopError,
    Pass,
    Point,
    Wheel,
    even_links,
    fit_loop,
    pushes,
    take_up,
    teeth_in_mesh,
    wrap_loop,
)
from frccad.catalog.registry import catalog
from frccad.checks.context import Context
from frccad.checks.fastening import _grips, _made, _study
from frccad.checks.findings import Finding, Method, check, error, info, unresolved, warning
from frccad.checks.geometry import RETAINED, end_of, kept_by_tags
from frccad.core.assembly import Assembly, Join, Placed, Ref
from frccad.core.frames import Frame
from frccad.core.interfaces import Bore, Face, Fit, HolePattern, Interface, Profile, Shaft, check_fit
from frccad.core.part import Origin, Part
from frccad.generators.cams import cam_distance, tight_distance
from frccad.generators.idlers import IdlerTube, idler_distance, off_by_hand, off_in_a_guide, one_guide
from frccad.parts.bearings import Bearing
from frccad.parts.belts import Belt, LoopPart, with_names
from frccad.parts.chain import Chain, ChainCam
from frccad.parts.collars import CENTER_GUESS, Collar, ToothedWheel
from frccad.parts.elevator import Turnbuckle
from frccad.parts.fasteners import HARDWARE, RetainingRing, Washer
from frccad.parts.gears import Gear
from frccad.parts.pulleys import Pulley
from frccad.parts.rollers import RollerTube, TubeSpacer
from frccad.team.profile import Accuracy, TeamProfile, load_profile
from frccad.units import inch
from frccad.values import MissingDataError

# Limits. The comment says where each one comes from.
MISALIGNMENT = 0.25  # degrees, angular and parallel together: Gates, for synchronous belts
EXACTLY = 0.01  # mm: a design that uses one of these numbers itself may miss it by rounding, not by more
FEW_TEETH, TOO_FEW_TEETH = 6, 3  # belt teeth in mesh: Gates derates below 6 and says to redesign under 3
CHAIN_WRAP = 120.0  # degrees: the usual rule for roller chain
GEAR_TIGHT, GEAR_GOOD, GEAR_LOOSE = inch(0.001), inch(0.003), inch(0.010)  # WCP adds 0.0015 to 0.003 in;
# the other two are our estimates for 20DP teeth, which are 0.11 in deep
SHAFT_PLAY = 1.5  # mm end to end: our estimate
LOOSE_BORE = 0.3  # mm of play in a bore that has to drive, carry or grip the shaft: our estimate
ON_LINE, ON_LINE_TILT = 1.5, 2.0  # mm and degrees: nearer than this, a bore is meant to be on the shaft
TOUCHING = 0.05  # mm
PRESSED = (
    0.5  # mm: neighbours drawn this far into each other are pushing on each other; interference reports it
)
BEYOND = 10.0  # mm past the end of a shaft where a washer or screw head still counts as on it

POWERED = frozenset({"motor", "gearbox", "gear_stage", "motor_controller", "swerve_module"})


LOOSE_HARDWARE = tuple(h for h in HARDWARE if h not in (RetainingRing, Washer))
LOADS = frozenset({"wheel", "roller", "flywheel", "swerve_module"})


# The model ------------------------------------------------------------------------------------------------


@dataclass(frozen=True, slots=True)
class End:
    """One side of a join: the real part behind it, and the interface in world coordinates."""

    placed: Placed
    interface: Interface
    frame: Frame

    @property
    def path(self) -> str:
        return self.placed.path

    @property
    def part(self) -> Part:
        return self.placed.part

    @property
    def own_frame(self) -> Frame:
        """The interface itself, without any shift that the join gave it."""
        return self.placed.frame @ self.interface.frame


@dataclass(frozen=True, slots=True)
class Link:
    """A join with both of its ends followed down to parts."""

    join: Join
    a: End
    b: End

    def other(self, path: str) -> End:
        return self.b if self.a.path == path else self.a

    def end(self, path: str) -> End:
        return self.a if self.a.path == path else self.b


@dataclass(eq=False, slots=True)
class Rider:
    """Something with a bore on a shaft. ``low`` and ``high`` are mm along the shaft from its start."""

    placed: Placed
    interface: Interface
    low: float
    high: float
    link: Link | None = None  # the join to the shaft, when there is one

    @property
    def path(self) -> str:
        return self.placed.path

    @property
    def part(self) -> Part:
        return self.placed.part

    @property
    def bore(self) -> Bore:
        assert isinstance(self.interface.spec, Bore)
        return self.interface.spec


@dataclass(eq=False)
class Line:
    """A shaft and everything on it. ``fixed`` marks a motor's own shaft, which cannot come out."""

    placed: Placed
    interface: Interface
    frame: Frame
    fixed: bool
    riders: list[Rider] = field(default_factory=list)

    @property
    def path(self) -> str:
        return self.placed.path

    @property
    def shaft(self) -> Shaft:
        assert isinstance(self.interface.spec, Shaft)
        return self.interface.spec

    @property
    def tags(self) -> frozenset[str]:
        return self.placed.tags

    def engaged(self, rider: Rider) -> float:
        """Length of the bore that has shaft in it."""
        return max(0.0, min(rider.high, self.shaft.length) - max(rider.low, 0.0))

    def section_at(self, rider: Rider) -> Shaft:
        """The part of the shaft under a rider: the hex, or a turned end."""
        for name in ("start_journal", "end_journal"):
            journal = self.placed.part.interfaces().get(name)
            if journal is None or not isinstance(journal.spec, Shaft):
                continue
            low = journal.frame.origin[2]
            if rider.low >= low - TOUCHING and rider.high <= low + journal.spec.length + TOUCHING:
                return journal.spec
        return self.shaft

    def size_at(self, z: float) -> float:
        """Across the flats, or the turned diameter, ``z`` mm along the shaft."""
        for name in ("start_journal", "end_journal"):
            journal = self.placed.part.interfaces().get(name)
            if journal is not None and isinstance(journal.spec, Shaft):
                past = z - journal.frame.origin[2]
                if (name == "start_journal" or past >= -TOUCHING) and (
                    name == "end_journal" or past <= journal.spec.length + TOUCHING
                ):
                    return journal.spec.size
        return self.shaft.size

    def fit(self, rider: Rider) -> Fit:
        """Whether the shaft goes in the bore, at the place where the rider sits."""
        return check_fit(Interface("shaft", self.frame, self.section_at(rider)), rider.interface)

    def drives(self, rider: Rider) -> bool:
        """Whether torque passes between the shaft and this rider."""
        if is_bearing(rider.part) or self.engaged(rider) <= 0:
            return False
        held = rider.link is not None and rider.link.join.contact in ("press", "thread")
        return (rider.bore.drives or held) and (held or self.fit(rider).ok)


def is_bearing(part: Part) -> bool:
    return isinstance(part, Bearing) or _category(part) == "bearing"


def _category(part: Part) -> str:
    found = catalog().get(part.catalog_id or "")
    return "" if found is None else found.category


class PowerModel:
    """The shafts, belts and joins of one design at its home pose."""

    def __init__(self, context: Context) -> None:
        self.parts = {p.path: p for p in context.parts}
        self.categories = {path: _category(p.part) for path, p in self.parts.items()}
        self.unreadable: list[tuple[str, MissingDataError]] = []
        self.links = [self._link(prefix, join) for prefix, join in context.assembly.all_joins()]
        self.by_part: dict[str, list[Link]] = defaultdict(list)
        for link in self.links:
            self.by_part[link.a.path].append(link)
            self.by_part[link.b.path].append(link)
        self.lines = self._find_lines()
        self.tags = kept_by_tags(context.assembly)  # what the design says is held by something undrawn
        self.retained = {k.path for k in self.tags}
        self.team: TeamProfile = context.team or load_profile()
        self.travel = {  # by the wheel: how far it can be moved to tighten its belt
            end_of(prefix, a.wheel).path: a.travel for prefix, _, a in declared(context.assembly, Adjuster)
        }

    def _link(self, prefix: str, join: Join) -> Link:
        return Link(join, self._end(prefix, join.moving), self._end(prefix, join.fixed))

    def _end(self, prefix: str, ref: Ref) -> End:
        path, local = prefix + ref.node.name, ref.local
        while isinstance(ref.node.item, Assembly):
            inner = ref.node.item.exposed[ref.name]
            path, local, ref = f"{path}/{inner.node.name}", inner.local @ local, inner
        placed = self.parts[path]
        return End(placed, ref.interface, placed.frame @ ref.interface.frame @ local)

    def _find_lines(self) -> list[Line]:
        lines, bores = [], []
        for placed in self.parts.values():
            if isinstance(placed.part, (LoopPart, *LOOSE_HARDWARE)):
                continue
            try:
                interfaces = placed.part.interfaces()
            except MissingDataError as missing:
                self.unreadable.append((placed.path, missing))
                continue
            bores += [
                (placed, i, placed.frame @ i.frame) for i in interfaces.values() if isinstance(i.spec, Bore)
            ]
            own = (
                "axis" if "axis" in interfaces else "output"
            )  # a tube has a bore as well, and is not a shaft
            i = None if "bore" in interfaces else interfaces.get(own)
            if i is not None and isinstance(i.spec, Shaft):
                lines.append(Line(placed, i, placed.frame @ i.frame, fixed=own == "output"))
        if not bores or not lines:
            return []
        at = np.array([f.origin for _, _, f in bores])
        way = np.array([f.z_axis for _, _, f in bores])
        for line in lines:
            self._find_riders(line, bores, at, way)
        return [line for line in lines if line.riders]

    def _find_riders(self, line: Line, bores: list, at: np.ndarray, way: np.ndarray) -> None:
        declared: dict[tuple[str, str], Link] = {}
        for link in self.by_part[line.path]:
            other = link.other(line.path)
            if link.join.style == "axis" and link.join.contact != "clear":
                declared[other.path, other.interface.name] = link
        origin, axis = np.array(line.frame.origin), np.array(line.frame.z_axis)
        along = (at - origin) @ axis
        apart = np.linalg.norm(at - origin - np.outer(along, axis), axis=1)
        facing = way @ axis
        straight = np.abs(facing) >= math.cos(math.radians(ON_LINE_TILT))
        widest = line.shaft.size + ON_LINE
        if line.shaft.profile in (Profile.HEX, Profile.ROUNDED_HEX):
            widest = line.shaft.size * 2 / math.sqrt(3) + ON_LINE
        for i in np.flatnonzero((apart <= ON_LINE) & straight):
            placed, interface, _ = bores[i]
            if placed.path == line.path:
                continue
            link = declared.get((placed.path, interface.name))
            if link is None and interface.spec.size > widest:
                continue  # a tube or a clearance hole round the shaft
            ends = sorted((along[i], along[i] + math.copysign(interface.spec.length, facing[i])))
            if ends[1] > -BEYOND and ends[0] < line.shaft.length + BEYOND:
                line.riders.append(Rider(placed, interface, float(ends[0]), float(ends[1]), link))
        line.riders.sort(key=lambda r: (r.low + r.high, r.path))

    @cached_property
    def loops(self) -> list[LoopRun]:
        return [LoopRun.read(self, p) for p in self.parts.values() if isinstance(p.part, LoopPart)]

    @cached_property
    def meshes(self) -> list[Link]:
        """Gear meshes: joins between two pitch circles."""
        return [k for k in self.links if k.join.contact == "mesh" and _both(k, Shaft)]

    # Questions the checks ask -----------------------------------------------------------------------------

    def give(self, run: LoopRun) -> Give:
        """How far the two shafts of a belt or a chain may be from where they are drawn, for it to fit.

        Raises :class:`MissingDataError` when nobody said how far its idler or its adjuster can move.
        """
        more = range(len(run.ends)) if len(run.ends) > 2 else ()  # with two, an idler is one of the shafts
        guides = [i for i in more if self._can_guide(run.ends[i])]
        ends = [i for i in range(len(run.ends)) if i not in guides]
        if len(ends) != 2 or len(guides) > 1:
            raise MissingDataError(f"what tightens {run.path}, which runs over {len(run.ends)} wheels")
        length = run.part.nominal_length
        distance = math.dist(*((run.wheels[i].x, run.wheels[i].y) for i in ends))
        # What the belt or the chain allows by itself. It still allows that beside what an adjuster takes up.
        tight, slack = (BELT_TIGHT, BELT_SLACK) if isinstance(run.part, Belt) else (CHAIN_TIGHT, CHAIN_SLACK)
        if guides:
            guide = run.ends[guides[0]]
            pressed, released = self._reach(run, guides[0])
            low, high = take_up(
                run.wheels, guides[0], length, pressed, released, run.room, slack=slack, tight=tight
            )
            motor = any(self._beside_a_motor(run.ends[i]) for i in ends)
            return Give(ends[0], ends[1], distance, low, high, guide.path, motor)
        a, b = run.wheels
        way = (b.x - a.x, b.y - a.y)
        joined = (k.other(run.path) for k in self.by_part[run.path])
        for end in joined:
            if isinstance(end.part, Turnbuckle):
                low, high = (fit_loop(run.wheels, length + d * end.part.adjust, 1, way) for d in (-1, 1))
                return Give(0, 1, distance, slack - low, tight + high, end.path)
        shift = fit_loop(run.wheels, length, 1, way)
        motor = any(self._beside_a_motor(end) for end in run.ends)
        return Give(0, 1, distance, slack - shift, tight + shift, motor=motor)

    def _beside_a_motor(self, end: End) -> bool:
        """Whether the shaft of a wheel goes into a motor or a gearbox."""
        mine = [s for s in self.lines if any(r.path == end.path for r in s.riders)]
        return any(s.fixed or any(self.is_gearbox(r) for r in s.riders) for s in mine)

    def _can_guide(self, end: End) -> bool:
        return isinstance(end.part, ChainCam) or end.path in self.travel or self.is_idler(end)

    def _reach(self, run: LoopRun, i: int) -> tuple[Point, Point]:
        """Where an idler is when it is pressed into its loop as far as it goes, and when it is let go.

        The hole of its screw may be as far off as a mark made by hand, and that is lost at both ends.
        """
        end, wheel = run.ends[i], run.wheels[i]
        assert run.route is not None
        x, y = pushes(run.route, i)
        lost = self.team.accuracy[Accuracy.HAND].value
        if isinstance(end.part, ChainCam):
            to_cam = end.placed.frame.inverse() @ run.placed.frame
            inside, out = (
                (to_cam.inverse() @ Frame.at(*end.part.turned(to_cam.direction((s * x, s * y, 0))))).origin
                for s in (1, -1)
            )
            return (inside[0] - lost * x, inside[1] - lost * y), (out[0] + lost * x, out[1] + lost * y)
        if end.path not in self.travel:
            raise MissingDataError(f"how far {end.path} can be moved to tighten {run.path}", end.path)
        far = max(0.0, self.travel[end.path] - lost)
        return (wheel.x + far * x, wheel.y + far * y), (wheel.x - far * x, wheel.y - far * y)

    def holders(self, wheel: End) -> dict[str, str]:
        """The plates and tubes that hold the axis of a wheel, each with the part on it that does so.

        It follows the joins from the wheel, past what it turns in: a bearing, a gearbox, or a joint of the
        design. A bearing on the same line may be for another shaft. A hood turns round its shooter's wheels,
        on a printed journal with screws of its own.
        """
        out: dict[str, str] = {}
        todo, seen = deque([(wheel.path, False)]), set[str]()
        while todo:
            path, turns = todo.popleft()
            if path in seen:
                continue
            seen.add(path)
            for link in self.by_part[path]:
                here, other = link.end(path), link.other(path)
                if other.path in seen or isinstance(other.part, (LoopPart, *HARDWARE)):
                    continue
                base = _made(other.part)
                plate = base is not None and base.stock().get("form") in ("sheet", "rectangular tube")
                free = link.join.contact == "clear"  # touches nothing, or a journal with play in its hole
                if link.join.contact == "mesh" or (
                    free and (plate or not on_one_axis(other.frame, wheel.frame))
                ):
                    continue
                inside = isinstance(here.part, Bearing) or self.is_powered(path)
                turned = turns or free or inside or link.join.joint is not None
                if turned and plate:
                    out.setdefault(other.path, path)  # and what is bolted to that holds nothing of this
                elif turned:
                    todo.append((other.path, True))
                else:
                    todo.appendleft((other.path, False))  # first all that turns with the wheel
        return out

    def is_idler(self, end: End) -> bool:
        """Whether a wheel only guides its belt: tagged 'idle', or free to turn and fastened to nothing."""
        if "idle" in end.placed.tags:
            return True
        held = [k for k in self.by_part[end.path] if k.join.contact not in ("mesh", "clear")]
        loops = {run.path for run in self.loops}
        free = isinstance(end.part, ToothedWheel) and not end.part.grips
        return free and bool(held) and not self.torque_links()[end.path] - loops

    def is_powered(self, path: str) -> bool:
        """Whether this is a motor, a gearbox or a piece of one."""
        return self.categories[path] in POWERED

    def is_gearbox(self, rider: Rider) -> bool:
        """Whether this bore is the output socket of a gearbox, or the spindle of a motor."""
        return self.is_powered(rider.path)

    def is_load(self, placed: Placed) -> bool:
        if "idle" in placed.tags or placed.part.origin is Origin.REFERENCE:
            return False
        return "load" in placed.tags or self.categories[placed.path] in LOADS

    def must_be_snug(self, rider: Rider) -> bool:
        """Whether this bore turns, carries or grips its shaft. A spline's sizes do not say how it fits."""
        if rider.bore.profile is Profile.SPLINE:
            return False
        grips = isinstance(rider.part, Collar) or self.categories[rider.path] == "collar"
        return rider.bore.drives or grips or is_bearing(rider.part)

    def supports(self, line: Line) -> tuple[list[Rider], list[str]]:
        """What holds a shaft square: bearings joined to a plate or tube, and gearbox sockets.

        Second, why each other bearing on it does not count.
        """
        on_line = {line.path, *(r.path for r in line.riders)}
        held, why = {}, []
        for r in line.riders:
            if self.is_gearbox(r):
                if line.engaged(r) > 0:
                    held[r.path] = r
            elif not is_bearing(r.part):
                continue
            elif line.engaged(r) < (r.high - r.low) / 2:
                why.append(f"{line.path} does not reach through {r.path}")
            elif not self.is_housed(r, on_line):
                why.append(f"{r.path} is on the shaft but not joined to a plate or tube")
            else:
                held[r.path] = r
        return list(held.values()), why

    def is_housed(self, bearing: Rider, on_line: set[str]) -> bool:
        """Whether a join connects this bearing to something that is not on its shaft."""
        links = self.by_part[bearing.path]  # a belt that runs over a bearing does not hold it
        return any(
            k.join.contact not in ("clear", "mesh") and k.other(bearing.path).path not in on_line
            for k in links
        )

    def torque_links(self) -> dict[str, set[str]]:
        """Which parts turn each other."""
        return self._torque_links

    @cached_property
    def _torque_links(self) -> dict[str, set[str]]:
        out: dict[str, set[str]] = defaultdict(set)

        def connect(a: str, b: str) -> None:
            out[a].add(b)
            out[b].add(a)

        for unit in self._power_units():
            for a, b in pairwise(unit):
                connect(a, b)
        riders = {r.path for line in self.lines for r in line.riders}
        for line in self.lines:
            for r in line.riders:
                if line.drives(r):
                    connect(line.path, r.path)
        for run in self.loops:
            kind = run.part.profile if isinstance(run.part, Belt) else run.part.size
            for end in run.ends:
                if isinstance(end.interface.spec, Shaft) and end.interface.spec.standard == kind:
                    connect(run.path, end.path)
            for path in self._pulled(run):
                connect(run.path, path)
        for link in self.links:
            if self._carries_torque(link, riders):
                connect(link.a.path, link.b.path)
        return out

    def _pulled(self, run: LoopRun) -> Iterator[str]:
        """What a belt or chain pulls along: the parts clamped to it that move past its wheels.

        A part that is clamped to it and stays behind anchors it. Then the wheels climb along it, so it pulls
        what they are mounted on: the middle stage of a cascade elevator.
        """
        own, anchored = {*run.placed.moves_with}, False
        for link in self.by_part[run.path]:
            clamped = link.other(run.path)
            if link.join.contact != "mesh" or link.end(run.path).interface.name.startswith("wheel"):
                continue
            if {*clamped.placed.moves_with} - own:
                yield clamped.path
            anchored |= bool(own - {*clamped.placed.moves_with})
        if anchored:
            yield from self._mounts(run)

    def _mounts(self, run: LoopRun) -> Iterator[str]:
        """What the wheels of a belt or chain are mounted on, past their shafts, bearings and screws."""
        seen, todo = {run.path}, [e.path for e in run.ends]
        while todo:
            path = todo.pop()
            if path in seen:
                continue
            seen.add(path)
            for link in self.by_part[path]:
                other = link.other(path)
                if link.join.contact in ("clear", "mesh"):
                    continue
                seated = is_bearing(self.parts[path].part) and link.end(path).interface.name != "bore"
                if isinstance(other.part, HARDWARE) or (link.join.style == "axis" and not seated):
                    todo.append(other.path)
                elif other.path not in seen:
                    yield other.path

    def _carries_torque(self, link: Link, riders: set[str]) -> bool:
        """For joins that are not a part on a shaft, or a belt on a pulley."""
        ends = (link.a, link.b)
        if link.join.contact == "mesh":
            return _both(link, Shaft)
        if link.join.contact == "clear" or any(
            is_bearing(e.part) or isinstance(e.part, (LoopPart, *HARDWARE)) for e in ends
        ):
            return False
        if {*link.a.placed.moves_with} != {*link.b.placed.moves_with}:
            return False  # they turn or slide past each other
        powered = [self.is_powered(e.path) for e in ends]
        if link.join.style == "axis":
            return not any(powered) and _fastened(link)
        if any(powered):
            return all(powered)
        bolted = any(isinstance(e.interface.spec, HolePattern) for e in ends)
        return bolted or link.join.contact == "press" or not any(e.path in riders for e in ends)

    def _power_units(self) -> list[list[str]]:
        """Subassemblies that are one motor with its controller, shaft and gearbox."""
        inside: dict[str, list[str]] = defaultdict(list)
        for path in self.parts:
            steps = path.split("/")
            for n in range(1, len(steps)):
                inside["/".join(steps[:n])].append(path)
        whole = POWERED | {"shaft", "hub", "encoder", "fastener"}
        return [
            [p for p in paths if self.categories[p] != "fastener"]
            for paths in inside.values()
            if sum(self.categories[p] == "motor" for p in paths) == 1
            and all(self.categories[p] in whole for p in paths)
        ]


@dataclass(frozen=True, slots=True)
class Give:
    """How far two shafts may be from their drawn distance, in mm, so that a belt or a chain still fits."""

    first: int  # which wheels of the loop sit on the two shafts
    second: int
    distance: float  # mm between them as drawn
    closer: float
    apart: float
    by: str = ""  # the path of the idler, cam or turnbuckle that takes it up. "" when nothing does
    motor: bool = False  # whether a motor or its gearbox stands on one of the two shafts

    @property
    def least(self) -> float:
        return min(self.closer, self.apart)


def on_one_axis(a: Frame, b: Frame) -> bool:
    offset, tilt = a.axis_offset(b)
    return offset < 0.3 and min(tilt, 180 - tilt) < 1


def _both(link: Link, kind: type) -> bool:
    return isinstance(link.a.interface.spec, kind) and isinstance(link.b.interface.spec, kind)


@dataclass(eq=False)
class LoopRun:
    """A belt or chain with the wheels it runs on, where they really are."""

    placed: Placed
    part: Belt | Chain
    ends: list[End]
    wheels: tuple[Wheel, ...]
    offsets: list[float]  # mm: how far each wheel's teeth are from the loop's own plane
    tilts: list[float]  # degrees

    @property
    def path(self) -> str:
        return self.placed.path

    @cached_property
    def route(self) -> Loop | None:
        """The way it runs round its wheels where they really are. None when no belt can run there."""
        return None if self.problem else wrap_loop(self.wheels, self.part.nominal_length)

    @cached_property
    def problem(self) -> str:
        """Why no belt or chain can run round these wheels, or nothing."""
        try:
            wrap_loop(self.wheels)
        except LoopError as problem:
            return with_names(problem, [e.path for e in self.ends])
        return ""

    @classmethod
    def read(cls, model: PowerModel, placed: Placed) -> LoopRun:
        part = placed.part
        assert isinstance(part, (Belt, Chain))
        ends: dict[int, End] = {}
        for link in model.by_part[placed.path]:
            mine = link.end(placed.path).interface.name
            if mine.startswith("wheel"):
                ends[int(mine.removeprefix("wheel")) - 1] = link.other(placed.path)
        if set(ends) != set(range(len(part.wheels))) or not ends:
            raise MissingDataError(
                f"what {placed.path} runs on (make it with belt_around or chain_around)", placed.path
            )
        inverse = placed.frame.inverse()
        wheels, offsets, tilts = [], [], []
        for i, drawn in enumerate(part.wheels):
            here = inverse @ ends[i].own_frame
            spec = ends[i].interface.spec
            assert isinstance(spec, Shaft)
            x, y, _ = here.origin
            wheels.append(replace(drawn, x=x, y=y))
            offsets.append(here.point((0, 0, spec.length / 2))[2] - part.band_width / 2)
            tilts.append(math.degrees(math.acos(min(1.0, abs(here.z_axis[2])))))
        return cls(placed, part, [ends[i] for i in range(len(wheels))], tuple(wheels), offsets, tilts)

    def teeth(self, i: int) -> int | None:
        """Teeth on a wheel, or None for a plain idler."""
        part = self.ends[i].part
        return part.count if isinstance(part, ToothedWheel) else None

    def room(self, past: Pass) -> float:
        """How far apart the pitch lines of a passing piece and of a wheel must be, so nothing touches."""
        part, wheel = self.part, self.wheels[past.wheel]
        inside, outside = (
            (part.tooth_tip, part.back) if isinstance(part, Belt) else (part.height / 2, part.height / 2)
        )
        if past.covered:  # two pieces of belt face each other
            return 2 * (inside if wheel.outside else outside)
        spec = self.ends[past.wheel].interface.spec
        assert isinstance(spec, Shaft)
        if not spec.standard or (wheel.outside and isinstance(part, Belt)):
            return 0.0  # the wheel's radius already has the belt's thickness in it
        return outside if wheel.outside else inside

    def slack(self, i: int) -> float:
        """How far the belt or chain can sit to one side on this wheel."""
        spec = self.ends[i].interface.spec
        assert isinstance(spec, Shaft)
        room = self.part.between_plates - spec.length if isinstance(self.part, Chain) else 0.0
        if isinstance(self.part, Belt):
            room = spec.length - self.part.band_width
        return max(0.0, room / 2)


_models: WeakKeyDictionary[Context, PowerModel] = WeakKeyDictionary()


def power_model(context: Context) -> PowerModel:
    """The one model of this design, shared by every power check."""
    if context not in _models:
        _models[context] = PowerModel(context)
    return _models[context]


def _names(paths: list[str], most: int = 4) -> str:
    more = len(paths) - most
    return ", ".join(paths) if more <= 0 else f"{', '.join(paths[:most])} and {more} more"


def _in(mm: float) -> str:
    return f"{mm:.2f} mm ({mm / 25.4:.3f} in)"


def _no_route(run: LoopRun) -> Finding:
    """For checks that need the belt's path. ``power.belt-path`` reports what is wrong with it."""
    return unresolved(
        f"{run.path} cannot be judged, because it cannot run round its wheels", run.path,
        fix="correct what power.belt-path reports first", repeats=("power.belt-path", run.path),
    )  # fmt: skip


# Belts and chain ------------------------------------------------------------------------------------------


@check(
    "power.belt-path",
    "Each belt and chain can run round its wheels",
    Method.EXACT,
    assumes=["a belt or chain is tight and runs straight from wheel to wheel"],
    limits=[
        "looks at the home pose only",
        "other parts in the way are found by the interference check, not here",
    ],
)
def belt_path(ctx: Context) -> Iterator[Finding]:
    for run in ctx.examine(power_model(ctx).loops):
        if run.route is None:
            yield error(
                f"{run.path} cannot run here: {run.problem}",
                run.path, *(e.path for e in run.ends),
                fix="move a wheel, list the wheels in the order the belt visits them, or use a second belt",
            )  # fmt: skip
            continue
        near = [(p.gap - run.room(p), p) for p in run.route.passes]
        short, worst = min(near, key=lambda n: n[0], default=(0.0, None))
        if worst is not None and short < -TOUCHING:
            wheel, (a, b) = run.ends[worst.wheel], (run.ends[i].path for i in worst.between)
            where = f"on {a}" if a == b else f"between {a} and {b}"
            on = "the part of itself on " if worst.covered else ""
            yield error(
                f"{run.path} {where} passes too close to {on}{wheel.path}: it needs {-short:.2f} mm more",
                run.path, wheel.path,
                fix=f"move {wheel.path} away from there, or use smaller wheels",
                measured=worst.gap, limit=worst.gap - short, unit="mm", at=wheel.frame.origin,
            )  # fmt: skip


@check(
    "power.coplanar",
    "Pulleys and sprockets are in line",
    Method.EXACT,
    assumes=[
        "a belt can wander by the space left between the flanges",
        f"the {MISALIGNMENT} degree limit is from Gates, for toothed belts; it is used for chain as well",
    ],
    limits=["compares the shafts as drawn; it does not see bent plates or loose bearings"],
)
def coplanar(ctx: Context) -> Iterator[Finding]:
    for run in ctx.examine(power_model(ctx).loops):
        path = run.route
        if path is None:
            yield _no_route(run)
            continue
        worst: tuple[float, int, int, float] = (0.0, 0, 0, 0.0)
        for k, i in enumerate(path.order):
            j = path.order[(k + 1) % len(path.order)]
            apart = abs(run.offsets[i] - run.offsets[j])
            beyond = max(0.0, apart - run.slack(i) - run.slack(j))
            angle = math.degrees(math.atan2(beyond, path.spans[k])) + abs(run.tilts[i] - run.tilts[j])
            if angle > worst[0]:
                worst = (angle, i, j, apart)
        angle, i, j, apart = worst
        if angle > MISALIGNMENT:
            a, b = run.ends[i], run.ends[j]
            yield error(
                f"{a.path} and {b.path} are {_in(apart)} out of line: {run.path} runs at {angle:.2f} degrees",
                a.path, b.path, run.path,
                fix=f"slide {b.path} {_in(apart)} along its shaft, or make the two shafts parallel",
                measured=angle, limit=MISALIGNMENT, unit="deg", at=b.frame.origin,
            )  # fmt: skip
            continue
        guessed = [e for e in run.ends if CENTER_GUESS in _guesses(e.part)]
        # Two of the same wheel, facing the same way, are in line wherever their teeth are.
        if guessed and len({(e.part.key, *(round(v, 3) for v in e.frame.z_axis)) for e in run.ends}) > 1:
            names = sorted({e.path for e in guessed})
            yield unresolved(
                f"{run.path}: the drawing is in line, but no supplier says where the teeth sit along "
                f"{_names(names)}",
                run.path, *names,
                fix="measure from one face to the middle of the teeth. If that is the middle of the part, "
                "add 'tooth_position: centered' to the catalog; if not, move the part by the difference",
            )  # fmt: skip


def _guesses(part: Part) -> list[str]:
    return part.guesses() if isinstance(part, ToothedWheel) else []


@check(
    "power.belt-length",
    "Each belt exists and fits its pulleys",
    Method.CALCULATION,
    assumes=[
        f"the shafts may be up to {BELT_TIGHT:.2f} mm too far apart, or {BELT_SLACK:.2f} mm too close, for "
        "the belt",
    ],
    limits=[
        "belts vary in length: Gates allows about 0.25 mm of centre distance for a belt under 500 mm",
        "looks at the home pose only",
        "does not know about a tensioner that is not drawn",
    ],
)
def belt_length(ctx: Context) -> Iterator[Finding]:
    for run in ctx.examine([r for r in power_model(ctx).loops if isinstance(r.part, Belt)]):
        belt = run.part
        assert isinstance(belt, Belt)
        if not belt.sold:
            sizes = sorted(r["teeth"] for r in belt.component.record.options)
            wanted = belt.count
            near = sorted(sizes, key=lambda t, wanted=wanted: abs(t - wanted))[:4]
            yield error(
                f"{run.path}: {belt.component_id} is not sold with {belt.count} teeth",
                run.path,
                fix=f"use one of {', '.join(map(str, sorted(near)))} and move a shaft to suit",
                measured=belt.count, unit="teeth",
            )  # fmt: skip
        yield from _length(run, BELT_TIGHT, BELT_SLACK, "belt")


@check(
    "power.chain-length",
    "Each chain closes and fits its sprockets",
    Method.CALCULATION,
    assumes=[
        f"the shafts may be up to {CHAIN_TIGHT:.2f} mm too far apart, or {CHAIN_SLACK:.2f} mm too close, for "
        "the chain. The second number is an estimate",
    ],
    limits=[
        "new chain stretches as it wears in, so leave a way to adjust it",
        "looks at the home pose only",
        "does not know about a tensioner or turnbuckle that is not drawn",
    ],
)
def chain_length(ctx: Context) -> Iterator[Finding]:
    for run in ctx.examine([r for r in power_model(ctx).loops if isinstance(r.part, Chain)]):
        chain = run.part
        assert isinstance(chain, Chain)
        if not chain.closes:
            yield error(
                f"{run.path}: {chain.links} links cannot be joined into a loop, because inner and outer "
                "links alternate",
                run.path,
                fix=f"use {chain.links - 1} or {chain.links + 1} links, or set half_link=True and buy one",
                measured=chain.links, unit="links",
            )  # fmt: skip
        yield from _length(run, CHAIN_TIGHT, CHAIN_SLACK, "chain")


def _length(run: LoopRun, tight: float, slack: float, what: str) -> Iterator[Finding]:
    if run.route is None:
        yield _no_route(run)
        return
    needs = run.route.length
    have = run.part.nominal_length
    excess = (needs - have) / 2  # near enough to centre distance for any two spans; made exact below
    move, target = "", ""
    if len(run.wheels) == 2:
        a, b = run.wheels
        now = math.hypot(b.x - a.x, b.y - a.y)
        try:
            shift = fit_loop(run.wheels, have, 1, (b.x - a.x, b.y - a.y))
        except LoopError as problem:
            yield error(f"{run.path}: this {what} cannot fit these wheels: {problem}", run.path)
            return
        excess = -shift
        move = f"set {run.ends[0].path} and {run.ends[1].path} {_in(now + shift)} apart; they are {_in(now)}"
        target = f", so the shafts are {_in(abs(excess))} too {'far apart' if excess > 0 else 'close'}"
    if -slack - EXACTLY <= excess <= tight + EXACTLY:
        return
    unit = run.part.pitch
    better = f"{needs / unit:.2f}"
    if isinstance(run.part, Chain):
        better += f" links; the nearest even count is {even_links(needs / unit)}"
    else:
        better += " teeth"
    yield error(
        f"{run.path} is {'too short' if excess > 0 else 'too long'}: the path is {needs:.2f} mm and the "
        f"{what} is {have:.2f} mm{target}",
        run.path, *(e.path for e in run.ends),
        fix=move or f"move the idler until the path is {have:.2f} mm; it now needs {better}",
        measured=excess, limit=tight if excess > 0 else -slack, unit="mm", data={"path_needs": better},
    )  # fmt: skip


def make_it_fit(run: LoopRun, give: Give, *, together: bool) -> str:
    """What a designer can do about a belt or a chain whose shafts may be too far from their places.

    ``together`` says that one plate holds both shafts, so that one printed guide drills the holes for both if
    they are near enough. The distances come from the same sums as :meth:`PowerModel.give`, so that a design
    that follows them fits.
    """
    near = give.distance <= one_guide()
    # Near enough for one guide, and yet it needs more than that: then no guide could be made for this plate.
    guided = together and not (near and give.least >= off_in_a_guide())
    first, second = run.wheels[give.first], run.wheels[give.second]
    if isinstance(run.part, Belt):
        belt, off = (run.part.component_id, first.radius, second.radius), None if guided else off_by_hand()
        # Further apart, the generators would choose other pulleys, for which this need not be right.
        works = idler_distance(*belt, min(give.distance, one_guide()), off, motor=give.motor)
        at = "nearer together, in one plate" if works is None else f"about {_in(works)} apart"
        if not give.by:
            how = "idler=1 or -1 in plan_link, plan_drive or plan_belt"
            return f"give it an idler that can move ({how}), with its shafts {at}"
        if any(isinstance(end.part, IdlerTube) for end in run.ends):
            return f"put its shafts {at}, where its idler reaches far enough"
        return f"let its idler move further, or use that of frccad.generators.idlers with its shafts {at}"
    assert isinstance(run.part, Chain)
    inches = f"{one_guide() / 25.4:.1f} in"
    where = f"within {inches} of each other, and {CHAIN_CLOSER:.2f} mm closer than the chain is tight at"
    if near:
        where = f"{_in(tight_distance(run.part, first, second) - CHAIN_CLOSER)} apart"
    if near and guided:
        return f"put its shafts {where}, a little closer than the chain is tight at"
    one = "so that one printed guide drills the holes for both"
    ways = [f"hold both of its shafts in one plate, {where}, {one}"]
    if together:
        ways = [f"put its shafts {'nearer together' if near else where}, {one}"]
        ways.append("put a third shaft between them, with a chain to each")
    works = cam_distance(run.part, first, second, off_by_hand())
    if works is not None and not (give.by and abs(works - give.distance) < 0.1):
        ways.append(f"put them {_in(works)} apart, with a printed cam (frccad.generators.cams.chain_cam)")
    return ", or ".join(ways)


@check(
    "power.loop-fit",
    "Belts and chains fit although their holes are drilled by hand",
    Method.CALCULATION,
    assumes=[
        "each hole that one printed guide drills, and each hole that is marked by hand, is off by as much as "
        "team/profile.yaml says, and both shafts of a belt or a chain can be off in opposite directions",
        "a belt or a chain fits within the limits of `power.belt-length` and `power.chain-length`, and an "
        "idler, a cam or a turnbuckle adds to that. An idler and a cam can also be taken off",
        "an idler moves as far as `Adjuster` declares. The hole of its own screw, or of a cam's, may be as "
        "far off as a mark made by hand",
    ],
    limits=[
        "does not try whether one guide can drill the holes for both shafts. `frc-cad package` does",
        "does not count the room of a gearbox's screws in their holes, in which it can be pushed",
        "does not move the idler or the cam, so another part may be in its way before it has gone that far",
        "a chain gets longer as it wears",
    ],
)
def loop_fit(ctx: Context) -> Iterator[Finding]:
    model = power_model(ctx)
    guide, hand = (2 * model.team.accuracy[how].value for how in (Accuracy.GUIDE, Accuracy.HAND))
    longest = max(max(p.build_mm[:2]) for p in model.team.printers)
    for run in ctx.examine([r for r in model.loops if r.route is not None]):
        try:
            give = model.give(run)
        except LoopError:
            continue  # the check on its length says so
        except MissingDataError as missing:
            yield unresolved(
                f"{run.path}: nobody said how far its shafts may be from their places, because this is not "
                f"known: {missing}",
                run.path,
                fix="hand declare(...) an Adjuster(wheel, travel=...) for its idler",
            )
            continue
        if give.least < -EXACTLY and not give.by:
            continue  # the check on its length says so
        least, shafts = give.least + EXACTLY, [run.ends[i] for i in (give.first, give.second)]
        a, b = (model.holders(end) for end in shafts)
        why = ""
        if least < guide:
            why = f"even one printed guide for both only puts them within {_in(guide)}"
        elif least < hand and give.distance > longest:
            why = "that is too far apart for one printed guide"
        elif not give.by and a and b and not a.keys() & b.keys():
            why = "no one part holds both shafts, so no printed guide drills the holes of both"
        by = f"{give.by} takes up no more" if give.by else "nothing drawn tightens it"
        said = (
            f"{run.path}: its shafts may be {_in(max(give.closer, 0.0))} closer together than drawn, or "
            f"{_in(max(give.apart, 0.0))} further apart, and {by}"
        )
        more = {"measured": give.least, "limit": guide if least < guide else hand, "unit": "mm"}
        paths = run.path, *(end.path for end in shafts)
        if why:
            fix = make_it_fit(run, give, together=not (a and b) or bool(a.keys() & b.keys()))
            yield warning(f"{said}. {why[:1].upper()}{why[1:]}", *paths, fix=fix, **more)
        elif least < hand:
            yield info(
                f"{said}. It fits if one printed guide drills the holes of both shafts: `frc-cad package` "
                "says whether one can",
                *paths, **more,
            )  # fmt: skip


@check(
    "power.wrap",
    "Enough teeth are engaged",
    Method.CALCULATION,
    assumes=[
        "Gates derates a belt with fewer than 6 teeth in mesh and says to redesign it below 3",
        f"{CHAIN_WRAP:.0f} degrees is the usual rule for chain, not a supplier's limit",
        "a wheel tagged 'idle', or free to turn on a bearing, carries no torque, so any contact is enough",
    ],
    limits=["does not calculate load; use frccad.calc.transmission.rate_belt for that"],
)
def wrap(ctx: Context) -> Iterator[Finding]:
    model = power_model(ctx)
    for run in ctx.examine(model.loops):
        if run.route is None:
            yield _no_route(run)
            continue
        belt = isinstance(run.part, Belt)
        profile = run.part.profile if isinstance(run.part, Belt) else ""
        table = catalog().get(RATING_TABLES.get(profile, ""))
        for i, degrees in enumerate(run.route.wraps):
            teeth, name = run.teeth(i), run.ends[i].path
            if teeth is None or (run.wheels[i].outside and belt):
                continue
            idler, meshed = model.is_idler(run.ends[i]), teeth_in_mesh(teeth, degrees)
            if not idler and ((belt and meshed < FEW_TEETH) or (not belt and degrees < CHAIN_WRAP)):
                worse = belt and meshed < TOO_FEW_TEETH
                yield (error if worse else warning)(
                    f"{run.path} touches only {degrees:.0f} degrees of {name}: {meshed} teeth",
                    name, run.path,
                    fix="use a larger wheel, move the shafts apart, or add an idler close to this wheel. If "
                    "this wheel only guides the belt, tag it 'idle'",
                    measured=meshed if belt else degrees,
                    limit=FEW_TEETH if belt else CHAIN_WRAP, unit="teeth" if belt else "deg",
                )  # fmt: skip
            least = "minimum_inside_idler_grooves" if idler else "minimum_recommended_grooves"
            limit = table.value(least).value if table else None
            if limit is not None and teeth < limit:
                yield warning(
                    f"{name} has {teeth} teeth; Gates gives "
                    + (f"{limit:.0f} as the smallest idler" if idler else f"no rating below {limit:.0f}")
                    + " for this belt",
                    name,
                    fix="use a larger pulley, or expect the belt to wear out sooner",
                    measured=teeth, limit=limit, unit="teeth",
                )  # fmt: skip


@check(
    "power.belt-match",
    "Belts and chain match their pulleys and sprockets",
    Method.EXACT,
    limits=["trusts the catalog for tooth shape and width"],
)
def belt_match(ctx: Context) -> Iterator[Finding]:
    for run in ctx.examine(power_model(ctx).loops):
        kind = run.part.profile if isinstance(run.part, Belt) else run.part.size
        for i, end in enumerate(run.ends):
            spec = end.interface.spec
            assert isinstance(spec, Shaft)
            toothed = isinstance(end.part, ToothedWheel) and end.interface.name.startswith("pitch")
            if toothed and spec.standard != kind:
                yield error(
                    f"{run.path} is {kind} but {end.path} is made for {spec.standard}",
                    end.path, run.path,
                    fix=f"use a {kind} wheel, or a {spec.standard} belt or chain; the teeth do not mix",
                )  # fmt: skip
                continue
            if run.wheels[i].outside and not toothed:
                if isinstance(run.part, Belt) and run.part.band_width > spec.length + TOUCHING:
                    yield warning(
                        f"{run.path} is {run.part.band_width:g} mm wide, but {end.path}, which its back runs "
                        f"on, is only {spec.length:.2f} mm long. An edge of the belt hangs over",
                        end.path, run.path, fix="use an idler that is at least as wide as the belt",
                        measured=run.part.band_width, limit=spec.length, unit="mm",
                    )  # fmt: skip
                continue
            if isinstance(run.part, Belt) and run.part.band_width > spec.length + TOUCHING:
                fix = "use a narrower belt or a wider pulley"
                yield error(
                    f"{run.path} is {run.part.band_width:g} mm wide, but {end.path} has only "
                    f"{spec.length:.2f} mm for it",
                    end.path, run.path, fix=fix, measured=run.part.band_width, limit=spec.length, unit="mm",
                )  # fmt: skip
            elif isinstance(run.part, Belt) and isinstance(end.part, Pulley):
                takes = end.part.belt_width or 0.0
                if run.part.band_width < takes - 0.5:
                    yield info(
                        f"{run.path} is {run.part.band_width:g} mm wide on {end.path}, which takes "
                        f"{takes:g} mm; it will wander between the flanges",
                        end.path, run.path,
                    )  # fmt: skip


# Gears ----------------------------------------------------------------------------------------------------


@check(
    "power.gear-spacing",
    "Meshing gears are the right distance apart",
    Method.EXACT,
    assumes=[
        f"up to {GEAR_GOOD:.3f} mm of extra distance is the clearance WCP recommends",
        f"more than {GEAR_LOOSE:.2f} mm of extra is too loose for 20DP teeth (estimated)",
    ],
    limits=[
        "only gears joined with mesh_gears are checked",
        "holes drilled by hand are rarely this accurate: drill both from one printed template",
    ],
)
def gear_spacing(ctx: Context) -> Iterator[Finding]:
    for link in ctx.examine(power_model(ctx).meshes):
        a, b = link.a, link.b
        sa, sb = a.interface.spec, b.interface.spec
        assert isinstance(sa, Shaft)
        assert isinstance(sb, Shaft)
        both = (a.path, b.path)
        if sa.standard != sb.standard:
            yield error(f"{a.path} is {sa.standard} and {b.path} is {sb.standard}: they cannot mesh", *both,
                        fix="use two gears of the same pitch")  # fmt: skip
            continue
        yield from _pressure_angles(a, b)
        here = a.own_frame.inverse() @ b.own_frame
        x, y, _ = here.origin
        tilt = math.degrees(math.acos(min(1.0, abs(here.z_axis[2]))))
        if tilt > MISALIGNMENT:
            yield error(
                f"{a.path} and {b.path} are not parallel: {tilt:.2f} degrees",
                *both,
                fix="make the two shafts parallel",
                measured=tilt,
                limit=MISALIGNMENT,
                unit="deg",
            )
        distance, right = math.hypot(x, y), (sa.size + sb.size) / 2
        off = distance - right
        if off < -GEAR_TIGHT or off > GEAR_GOOD + 1e-6:
            bad = off < -GEAR_TIGHT or off > GEAR_LOOSE
            yield (error if bad else warning)(
                f"{a.path} and {b.path} are {_in(abs(off))} too {'close' if off < 0 else 'far apart'}",
                *both,
                fix=f"set the shafts {_in(right)} apart; they are {_in(distance)}. Small pinions are spaced "
                "by their spacing_teeth, not their real tooth count",
                measured=distance, limit=right, unit="mm", at=b.frame.origin,
            )  # fmt: skip
        z = here.point((0, 0, 0))[2]
        low, high = sorted((z, here.point((0, 0, sb.length))[2]))
        shared, narrow = min(high, sa.length) - max(low, 0.0), min(sa.length, sb.length)
        if shared < 0.9 * narrow:
            yield (error if shared < 0.5 * narrow else warning)(
                f"the teeth of {a.path} and {b.path} share only {max(shared, 0):.2f} of {narrow:.2f} mm",
                *both,
                fix="slide one gear along its shaft until the teeth line up",
                measured=max(shared, 0.0), limit=0.9 * narrow, unit="mm",
            )  # fmt: skip


def _pressure_angles(a: End, b: End) -> Iterator[Finding]:
    if not (isinstance(a.part, Gear) and isinstance(b.part, Gear)):
        return
    if a.part.component_id == b.part.component_id:
        return
    found = [(e, e.part.component.value("pressure_angle").value) for e in (a, b) if isinstance(e.part, Gear)]
    known = [v for _, v in found if v is not None]
    if silent := [e for e, v in found if v is None]:
        ids = sorted({str(e.part.catalog_id) for e in silent})
        yield unresolved(
            f"nothing says that {a.path} and {b.path} can mesh: the pressure angle of {' and '.join(ids)} is "
            "not known",
            a.path, b.path,
            fix=f"ask the supplier, and add pressure_angle to {' and '.join(ids)} in the catalog",
        )  # fmt: skip
    elif abs(known[0] - known[1]) > 0.1:
        yield error(
            f"{a.path} has {known[0]:g} degree teeth and {b.path} has {known[1]:g}: they cannot mesh",
            a.path, b.path, fix="use two gears with the same pressure angle",
        )  # fmt: skip


# Shafts ---------------------------------------------------------------------------------------------------


@check(
    "power.shaft-support",
    "Each turning shaft runs in two fixed bearings",
    Method.HEURISTIC,
    assumes=[
        "the output socket of a gearbox supports a shaft like a bearing",
        "a bearing is fixed when a join connects it to something that is not on the shaft",
    ],
    limits=["does not check how far apart the bearings are; frccad.calc.shafts gives the bending"],
)
def shaft_support(ctx: Context) -> Iterator[Finding]:
    model = power_model(ctx)
    turning = [
        s for s in model.lines
        if not s.fixed and "dead-axle" not in s.tags
        and any(is_bearing(r.part) or model.is_gearbox(r) or s.drives(r) for r in s.riders)
    ]  # fmt: skip
    for line in ctx.examine(turning):
        supports, why = model.supports(line)
        fixed = [r.path for r in supports]
        also = "".join(f"; {w}" for w in why)
        if len(fixed) < 2:
            yield error(
                f"{line.path} is held by {len(fixed)} fixed bearing{'' if len(fixed) == 1 else 's'}"
                f"{f' ({fixed[0]})' if fixed else ''}{also}",
                line.path, *fixed,
                fix="join each bearing to its plate, such as a.mount(bearing['mount'], plate['top'])"
                if "not joined" in also
                else "put a bearing in a plate near each end, and join each one to its plate with mount()",
                measured=len(fixed), limit=2, unit="bearings",
            )  # fmt: skip
        elif len(fixed) > 2:
            yield warning(
                f"{line.path} runs in {len(fixed)} fixed bearings: {_names(fixed)}. Holes that are not "
                "exactly in line will make it bind",
                line.path, *fixed,
                fix="keep two, or drill all the plates together through one pilot hole",
                measured=len(fixed), limit=2, unit="bearings",
            )  # fmt: skip


@check(
    "power.bore-fit",
    "Everything on a shaft fits it",
    Method.EXACT,
    assumes=[
        "a bore within 1.5 mm of a shaft's centre line is meant to be on that shaft",
        f"a wheel, bearing or collar with over {LOOSE_BORE} mm of play is on the wrong shaft (estimated)",
    ],
    limits=["uses nominal sizes: real 1/2 in hex varies by several hundredths of a millimetre"],
)
def bore_fit(ctx: Context) -> Iterator[Finding]:
    model = power_model(ctx)
    for path, missing in model.unreadable:
        yield unresolved(f"{path}: {missing}", path, fix="choose a part whose bore is known, or measure it")
    pairs = [(s, r) for s in model.lines for r in s.riders if s.engaged(r) > 0]
    for line, rider in ctx.examine(pairs):
        if isinstance(rider.part, RetainingRing):
            continue
        fit = line.fit(rider)
        pressed = rider.link is not None and rider.link.join.contact == "press"
        if not fit.ok and not (pressed and (fit.clearance or 0) > -0.1):
            yield error(
                f"{rider.path} does not fit {line.path}: {fit.reason}",
                rider.path, line.path,
                fix="choose the same part with a bore that matches the shaft, or change the shaft",
                measured=fit.clearance, limit=0.0, unit="mm", at=rider.placed.frame.origin,
            )  # fmt: skip
        elif fit.ok and model.must_be_snug(rider) and (fit.clearance or 0) > LOOSE_BORE:
            yield error(
                f"{rider.path} is loose on {line.path}, by {fit.clearance:.2f} mm: {fit.reason}",
                rider.path, line.path,
                fix="choose the same part with a bore that matches the shaft, or change the shaft",
                measured=fit.clearance, limit=LOOSE_BORE, unit="mm", at=rider.placed.frame.origin,
            )  # fmt: skip
        length, engaged = rider.high - rider.low, line.engaged(rider)
        if engaged < length - TOUCHING and not model.is_gearbox(rider):
            yield (error if engaged < length / 2 else warning)(
                f"only {engaged:.2f} mm of the {length:.2f} mm bore of {rider.path} is on {line.path}",
                rider.path, line.path,
                fix="lengthen the shaft, or slide this part inward",
                measured=engaged, limit=length, unit="mm",
            )  # fmt: skip


@check(
    "power.retention",
    "Shafts, bearings and wheels cannot slide along the shaft",
    Method.EXACT,
    assumes=[
        "a collar, a snap ring in its groove, a press fit or a thread holds in both directions",
        "a face joined with mount() stops its part from moving through that face, and nothing else",
        "parts next to each other on a shaft stop each other",
        "a hub joined to a tube is fastened to it; power.torque-path says where nothing shows that",
    ],
    limits=[
        "does not check whether a collar or screw is strong enough",
        "stops that are not joined or not on the shaft are not seen; tag the part 'retained' for those",
    ],
)
def retention(ctx: Context) -> Iterator[Finding]:
    model = power_model(ctx)
    for line in ctx.examine(model.lines):
        stack = Stack(model, line)
        ways = {-1: "start", 1: "end"}
        play = [stack.travel(line.path, way) for way in (-1, 1)]
        free = [ways[w] for w, d in zip((-1, 1), play, strict=True) if math.isinf(d)]
        if free and not line.fixed:
            yield error(
                f"nothing stops {line.path} from sliding out towards its {' or its '.join(free)}",
                line.path,
                fix="add a collar against the inside of a bearing, or a screw and washer in the shaft end",
            )
        elif not line.fixed and (lost := _falls_out_of(model, line, play)):
            far, way = max((d, ways[w]) for w, d in zip((-1, 1), play, strict=True))
            yield error(
                f"{line.path} can slide {far:.2f} mm towards its {way}, which takes it out of {lost}",
                line.path, lost,
                fix="add a collar against the inside of a bearing, or spacers in the gap",
                measured=far, limit=SHAFT_PLAY, unit="mm",
            )  # fmt: skip
        elif not line.fixed and sum(play) > SHAFT_PLAY:
            yield warning(
                f"{line.path} can slide {sum(play):.2f} mm from end to end",
                line.path,
                fix="fill the gaps with spacers",
                measured=sum(play), limit=SHAFT_PLAY, unit="mm",
            )  # fmt: skip
        loose: dict[str, float] = {}
        for rider in line.riders:
            if model.is_gearbox(rider) or line.engaged(rider) <= 0:
                continue
            travel = {w: stack.travel(rider.path, w, on_shaft=True) for w in (-1, 1)}
            free = [ways[w] for w, d in travel.items() if math.isinf(d)]
            if not free:
                if sum(travel.values()) > SHAFT_PLAY:
                    loose[rider.path] = sum(travel.values())
                continue
            towards = " or the ".join(free)
            if line.fixed:
                yield warning(
                    f"nothing drawn stops {rider.path} from coming off {line.path} towards the {towards}",
                    rider.path, line.path,
                    fix="add its clip or end screw, or tag it 'retained' if the supplier's own clip holds it",
                )  # fmt: skip
            else:
                yield error(
                    f"nothing stops {rider.path} from sliding towards the {towards} of {line.path}",
                    rider.path, line.path,
                    fix="turn the bearing round, or add a collar beside it or a retaining plate"
                    if is_bearing(rider.part)
                    else "add a collar or spacer beside it",
                )  # fmt: skip

        if loose:
            most = max(loose, key=lambda p: loose[p])
            yield warning(
                f"{_names(list(loose))} can slide up to {loose[most]:.2f} mm along {line.path}",
                *loose, line.path,
                fix="fill the gaps with spacers, or move the collars in",
                measured=loose[most], limit=SHAFT_PLAY, unit="mm",
            )  # fmt: skip


def _falls_out_of(model: PowerModel, line: Line, play: list[float]) -> str:
    """The first support the shaft leaves when it slides as far as it can."""
    to_start, to_end = play
    for r in model.supports(line)[0]:
        if to_end >= r.high or line.shaft.length - to_start <= r.low:
            return r.path
    return ""


class Stack:
    """What stops each part on one shaft from moving along it, and after how much play."""

    def __init__(self, model: PowerModel, line: Line) -> None:
        self.model, self.line = model, line
        self.stops: dict[tuple[str, int], list[tuple[str, float]]] = defaultdict(list)
        self.moving = {line.path, *(r.path for r in line.riders if not model.is_gearbox(r))}
        self._attach()
        self._neighbours()
        self._shoulders()
        self._joins()
        self._found: dict[bool, dict[tuple[str, int], float]] = {}

    def travel(self, path: str, way: int, *, on_shaft: bool = False) -> float:
        """How far a part can move before it is stopped. ``on_shaft`` asks relative to the shaft."""
        if on_shaft not in self._found:
            self._found[on_shaft] = self._solve(on_shaft or self.line.fixed)
        return self._found[on_shaft].get((path, way), math.inf)

    def _rigid(self, a: str, b: str, play: float = 0.0) -> None:
        for way in (-1, 1):
            self.stops[a, way].append((b, play))
            self.stops[b, way].append((a, play))

    def _attach(self) -> None:
        """Add to ``moving`` whatever is fastened to the parts on this shaft."""
        dead = "dead-axle" in self.line.tags
        todo = [r.path for r in self.line.riders if r.path in self.moving]
        if not dead:  # what a dead axle is fastened to is the frame, and that stays where it is
            todo.append(self.line.path)
        while todo:
            path = todo.pop()
            bearing = is_bearing(self.model.parts[path].part)
            for link in self.model.by_part[path]:
                other = link.other(path)
                if other.path in self.moving or self.model.is_powered(other.path):
                    continue
                touching = link.join.contact != "clear"
                if bearing:
                    joined = dead and touching
                else:  # a screw resting on a washer goes where the washer goes
                    joined = _fastened(link) or (touching and isinstance(other.part, HARDWARE))
                if joined:
                    self.moving.add(other.path)
                    if not is_bearing(other.part):
                        todo.append(other.path)

    def _neighbours(self) -> None:
        spots = [
            (r.path, r.low, r.high) for r in self.line.riders
            # A washer no wider than the shaft goes straight through the bore it is meant to stop.
            if not isinstance(r.part, Washer) or r.part.outer_diameter > self.line.size_at(r.low) + 1
        ]  # fmt: skip
        for path, low, high in self._heads():
            spots.append((path, low, high))
            self._rigid(path, self.line.path)
        spots.sort(key=lambda s: s[1] + s[2])
        for i, (a, _, end) in enumerate(spots):
            for b, start, _ in spots[i + 1 :]:
                if start >= end - PRESSED:
                    gap = max(0.0, start - end)
                    self.stops[a, 1].append((b, gap))
                    self.stops[b, -1].append((a, gap))

    def _heads(self) -> Iterator[tuple[str, float, float]]:
        """What is screwed to the shaft's ends and wider than the shaft: a screw's head, or a plate."""
        inverse = self.line.frame.inverse()
        for link in self.model.by_part[self.line.path]:
            other = link.other(self.line.path)
            mine = link.end(self.line.path).interface.name
            if not mine.endswith("_tap") or link.join.style != "face" or link.join.contact == "clear":
                continue
            spec = other.interface.spec
            size = (spec.size_x or 0) if isinstance(spec, Face) else math.inf
            z = (inverse @ other.frame).origin[2]
            if not isinstance(other.part, HARDWARE) or (
                not isinstance(other.part, Washer) and size > self.line.size_at(z) + 1
            ):
                yield (other.path, z - 1, z) if mine == "start_tap" else (other.path, z, z + 1)

    def _shoulders(self) -> None:
        """Where a turned end meets the hex, the step stops anything with a smaller bore."""
        interfaces = self.line.placed.part.interfaces()
        for name, way in (("start_journal", 1), ("end_journal", -1)):
            journal = interfaces.get(name)
            if journal is None or not isinstance(journal.spec, Shaft):
                continue
            step = journal.frame.origin[2] + (journal.spec.length if way == 1 else 0.0)
            for r in self.line.riders:
                near = r.high if way == 1 else r.low
                gap = (step - near) * way
                near_shaft = r.bore.size < self.line.shaft.size
                if near_shaft and gap >= -TOUCHING:
                    self.stops[r.path, way].append((self.line.path, max(0.0, gap)))
                    self.stops[self.line.path, -way].append((r.path, max(0.0, gap)))

    def _joins(self) -> None:
        self._held()
        self._faces()

    def _held(self) -> None:
        for r in self.line.riders:
            part, tagged = r.part, r.path in self.model.retained
            if self.model.is_gearbox(r):
                self._socket(r)
            elif isinstance(part, Collar) or self.model.categories[r.path] == "collar":
                self._rigid(r.path, self.line.path)
            elif isinstance(part, RetainingRing) and (play := self._in_groove(r)) is not None:
                self._rigid(r.path, self.line.path, play)
            elif tagged:
                self._rigid(r.path, GROUND if is_bearing(part) else self.line.path)
        if self.line.fixed:  # the motor's face is where its shaft starts
            for r in self.line.riders:
                self.stops[r.path, -1].append((GROUND, max(0.0, r.low)))
        if self.line.path in self.model.retained:
            self._rigid(self.line.path, GROUND)

    def _faces(self) -> None:
        axis = np.array(self.line.frame.z_axis)
        seen = set()
        for path in sorted(self.moving):
            for link in self.model.by_part[path]:
                if id(link) in seen or link.join.contact in ("clear", "mesh"):
                    continue
                seen.add(id(link))
                a, b = link.a.path, link.b.path
                if _fastened(link):
                    self._rigid(a, b)
                elif link.join.style == "face":
                    gap = abs(link.join.link.origin[2])
                    for end, other in ((link.a, b), (link.b, a)):
                        toward = float(np.dot(end.frame.z_axis, axis))
                        if abs(toward) > 0.9:
                            self.stops[end.path, 1 if toward > 0 else -1].append((other, gap))

    def _socket(self, gearbox: Rider) -> None:
        """A shaft pushed into a gearbox stops at the bottom of its socket."""
        joined = gearbox.link
        if joined is not None and joined.join.contact in ("press", "thread") and _fastened(joined):
            self._rigid(self.line.path, gearbox.path)
        bottom = (self.line.frame.inverse() @ gearbox.placed.frame @ gearbox.interface.frame).origin[2]
        length = self.line.shaft.length
        if bottom <= TOUCHING:
            self.stops[self.line.path, -1].append((gearbox.path, max(0.0, -bottom)))
        if bottom >= length - TOUCHING:
            self.stops[self.line.path, 1].append((gearbox.path, max(0.0, bottom - length)))

    def _in_groove(self, ring: Rider) -> float | None:
        for g in getattr(self.line.placed.part, "grooves", ()):
            if ring.low >= g.at - TOUCHING and ring.high <= g.at + g.width + TOUCHING:
                return max(0.0, g.width - (ring.high - ring.low))
        return None

    def _solve(self, shaft_held: bool) -> dict[tuple[str, int], float]:
        """Shortest total play to something that does not move, for each part and direction."""
        pushed: dict[tuple[str, int], list[tuple[str, float]]] = defaultdict(list)
        queue: list[tuple[float, str, int]] = []
        best: dict[tuple[str, int], float] = {}
        for (path, way), stops in self.stops.items():
            for other, gap in stops:
                if other in self.moving and not (shaft_held and other == self.line.path):
                    pushed[other, way].append((path, gap))
                else:
                    heapq.heappush(queue, (gap, path, way))
        while queue:
            total, path, way = heapq.heappop(queue)
            if (path, way) in best:
                continue
            best[path, way] = total
            for other, gap in pushed[path, way]:
                heapq.heappush(queue, (total + gap, other, way))
        return best


GROUND = "(ground)"


def _slips(join: Join, *specs: object) -> bool:
    """A hex shaft slides through a hex bore, whatever the join says, unless the sizes really overlap."""
    if not any(isinstance(s, Bore) and s.profile is Profile.HEX for s in specs):
        return False
    room = join.fit().clearance
    return room is not None and room >= 0


def _is_roller_tube(end: End) -> bool:
    return isinstance(end.part, RollerTube) and not isinstance(end.part, TubeSpacer)


def _fastened(link: Link) -> bool:
    """Whether a join holds its two parts together along the shaft in both directions."""
    join, specs = link.join, (link.a.interface.spec, link.b.interface.spec)
    if join.contact == "thread" or (join.contact == "press" and not _slips(join, *specs)):
        return True
    if join.contact != "touch" or is_bearing(link.a.part) or is_bearing(link.b.part):
        return False
    if join.style == "face":
        return any(isinstance(s, HolePattern) for s in specs)
    # A hub in a tube, or a wheel over one. Anything else on a shaft can slide: that is what is checked.
    if any(map(_is_roller_tube, (link.a, link.b))):
        return True
    names = {e.interface.name for e in (link.a, link.b) if isinstance(e.interface.spec, Shaft)}
    return not names & {"axis", "hex", "output", "start_journal", "end_journal"}


# Torque path ----------------------------------------------------------------------------------------------


@check(
    "power.torque-path",
    "Every motor turns a load, and every load is turned by a motor",
    Method.EXACT,
    assumes=[
        "wheels, rollers and flywheels are loads, and so is anything tagged 'load'; tag idlers 'idle'",
        "hex, spline, keyed and pressed bores carry torque; plain round bores and bearings do not",
        "a part bolted to a driven hub turns with it",
        "a roller tube turns with a round hub in it when a screw goes through both, or when a tag on the "
        f"tube says what holds it, such as '{RETAINED}: two 10-32 screws in each hub'",
        "a part joined to a strand of a chain is pulled along when a joint moves it past the wheels",
    ],
    limits=[
        "does not check direction, ratio or strength",
        "does not know that a key or a coupling is missing from its slot",
    ],
)
def torque_path(ctx: Context) -> Iterator[Finding]:
    model = power_model(ctx)
    motors = [p for p in model.parts if model.categories[p] == "motor"]
    loads = [p for p, placed in model.parts.items() if model.is_load(placed)]
    joined = model.torque_links()
    for motor in ctx.examine(motors):
        reached = _reach(joined, motor)
        if loads and not reached & set(loads):
            yield error(
                f"{motor} does not turn any load; torque stops at {_names(_last(reached, motor, joined))}",
                motor,
                fix=_gap_hint(model, reached),
            )
        elif not loads and len(reached) > 1:
            yield unresolved(
                f"{motor} turns {_names(_last(reached, motor, joined))}, but nothing is marked as the load",
                motor,
                fix="add tags={'load'} to the part this motor is meant to turn",
            )
        elif not loads:
            yield error(f"{motor} turns nothing", motor, fix="join a pinion, pulley or gearbox to its output")
    driven = set().union(*(_reach(joined, m) for m in motors)) if motors else set()
    yield from _loose_hubs(ctx, model, motors)
    for load in ctx.examine(loads):
        if load not in driven:
            back = _reach(joined, load)
            yield error(
                f"no motor turns {load}",
                load,
                fix=_gap_hint(model, back)
                if motors
                else "add the motor, or add this part with tags={'idle'}",
            )
    running = {e.path for run in model.loops for e in run.ends}
    running |= {e.path for link in model.meshes for e in (link.a, link.b)}
    for path, placed in model.parts.items():
        if isinstance(placed.part, ToothedWheel) and path not in running and "idle" not in placed.tags:
            yield warning(
                f"nothing runs on {path}",
                path,
                fix="join it with belt_around(), chain_around() or mesh_gears(), or tag it 'idle'",
            )


def _loose_hubs(ctx: Context, model: PowerModel, motors: list[str]) -> Iterator[Finding]:
    """Roller tubes on plain round hubs, where neither the drawing nor a tag shows what turns the tube."""
    plain = [k for k in model.links if _turns_freely(k)]
    if not plain or not motors:
        return
    held = [{k.path, k.on} for k in model.tags] + [_grips(f) for f in _study(ctx).fasteners]
    loose = [k for k in plain if not any({k.a.path, k.b.path} <= both for both in held)]
    pairs = {frozenset((k.a.path, k.b.path)) for k in loose}
    sure = {a: {b for b in to if frozenset((a, b)) not in pairs} for a, to in model.torque_links().items()}
    turned = set().union(*(_reach(sure, m) for m in motors))
    ends: dict[str, list[Link]] = defaultdict(list)  # by the part that may stand still
    for k in loose:
        for end in (k.a, k.b):
            if end.path not in turned and k.other(end.path).path in turned and "idle" not in end.placed.tags:
                ends[end.path].append(k)
    for path, links in ends.items():
        hubs = [k.other(path) for k in links]
        room = max(k.join.fit().clearance or 0.0 for k in links)
        makers = catalog().get(hubs[0].part.catalog_id or "")
        way = makers.text("tube_screws") if makers else None
        put_on = next((k for k in links if k.join.places), links[0]).a.path  # a tag speaks for this one
        yield unresolved(
            f"nothing drawn makes {path} turn with {_names([h.path for h in hubs])}: a plain round plug in a "
            f"plain round bore, with {room:.2f} mm of room"
            + (", which is no press fit" if any(k.join.contact == "press" for k in links) else ""),
            path, *(h.path for h in hubs), measured=room, unit="mm",
            fix=(f"its maker holds the hub with {way}. " if way else "")
            + "Fasten the tube to its hubs, or if the screws cannot be drawn, say so with a tag on "
            f"{put_on}: tags={{'{RETAINED}: {way or 'two 10-32 screws in each hub'}'}}",
        )  # fmt: skip


def _turns_freely(link: Link) -> bool:
    """A round hub in a roller tube, or a round part over one, with room between them.

    That a join calls it a press fit does not make it one when the sizes leave room.
    """
    join, specs = link.join, (link.a.interface.spec, link.b.interface.spec)
    if join.style != "axis" or join.contact not in ("touch", "press") or join.joint:
        return False
    if not all(isinstance(s, (Shaft, Bore)) and s.profile is Profile.ROUND for s in specs):
        return False
    if is_bearing(link.a.part) or is_bearing(link.b.part) or not any(map(_is_roller_tube, (link.a, link.b))):
        return False
    room = join.fit().clearance or 0.0
    return room >= 0 if join.contact == "touch" else room > 0


def _reach(joined: dict[str, set[str]], start: str) -> set[str]:
    seen, todo = {start}, [start]
    while todo:
        for other in joined.get(todo.pop(), ()):
            if other not in seen:
                seen.add(other)
                todo.append(other)
    return seen


def _last(reached: set[str], start: str, joined: dict[str, set[str]]) -> list[str]:
    """The parts furthest from the start: where the torque stops."""
    steps, ring, order = {start}, [start], [[start]]
    while ring:
        ring = sorted({o for p in ring for o in joined.get(p, ()) if o in reached} - steps)
        steps |= set(ring)
        order.append(ring)
    return order[-2] if len(order) > 1 else [start]


def _gap_hint(model: PowerModel, reached: set[str]) -> str:
    """What to do about a part that no motor turns."""
    return (
        f"{_gap(model, reached)}. If it is meant to turn freely, add it with tags={{'idle'}} and not 'load'"
    )


def _gap(model: PowerModel, reached: set[str]) -> str:
    """What is on the same shaft as the parts reached, but not turned by it, and why."""
    for line in model.lines:
        for r in line.riders:
            if is_bearing(r.part) or isinstance(r.part, Collar) or line.drives(r):
                continue
            if (r.path in reached) != (line.path in reached):
                why = "its bore is round" if line.fit(r).ok else line.fit(r).reason
                if line.engaged(r) <= 0:
                    why = "it is past the end of the shaft"
                return f"{r.path} does not turn with {line.path}: {why}"
    return "add the missing belt, chain, gear or coupling between these parts and the rest of the drive"


__all__ = ["PowerModel", "Stack", "power_model"]
