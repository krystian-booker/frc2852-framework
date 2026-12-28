"""How every motor, shaft, belt, chain, gear and rope moves when a joint moves.

A joint says where its parts go. It does not say what makes them go. :class:`Drives` works that out, from what
the joints move and back through chains, belts, gears and gearboxes to the motors::

    drives = drives_of(ctx)
    step = drives.step({"swing": 40.0}, "swing")      # a little either way of 40 degrees
    drives.spread(step).motors["lift/motor"]          # how far that motor turns for each degree

Everything is measured against what carries it. A chain inside an arm runs over a sprocket that is bolted to
the robot as soon as the arm swings, and that is what keeps a claw level. When two parts say at what speed one
chain runs, and they do not agree, the mechanism is locked or a joint's ratio is wrong. See ``clashes``.
"""

from __future__ import annotations

import math
from collections import defaultdict
from collections.abc import Iterable, Iterator, Mapping
from dataclasses import dataclass, field
from functools import cached_property
from itertools import pairwise
from weakref import WeakKeyDictionary

import numpy as np
from numpy.typing import NDArray

from frccad.calc.motors import MotorCurve
from frccad.checks.context import Context
from frccad.checks.geometry import model_of
from frccad.checks.motion import Kinematics
from frccad.checks.power import ON_LINE, ON_LINE_TILT, End, Link, LoopRun, PowerModel, power_model
from frccad.core.assembly import Assembly, Placed
from frccad.core.frames import Frame, Vec3
from frccad.core.part import Mirrored
from frccad.generators.winch import WoundRope
from frccad.parts.collars import ToothedWheel
from frccad.parts.planetary import PlanetaryGearbox
from frccad.select.gearbox import STAGE_EFFICIENCY, assumed, train_efficiency
from frccad.values import MissingDataError

LITTLE = 0.01  # degrees or mm: half of the step used to measure a speed
AGREE = 2e-3  # two speeds of one chain may differ by this share. Rounded pitch diameters give much less
STILL = 1e-3  # mm: an axis that moves less than this for each degree or mm does not move

Body = tuple[str, ...]  # the joints that move a part, outermost first


@dataclass(eq=False)
class Spinner:
    """Parts that turn as one. A ``fixed`` one is bolted to the body that it is on, or is part of it."""

    name: str
    parts: frozenset[str]
    body: Body
    axis: Frame  # at home
    fixed: bool
    round: bool = False  # all of it is round about its axis, so it does not matter how far it is turned


@dataclass(frozen=True, slots=True)
class On:
    """A wheel of a chain or belt. ``lever`` is mm of it for each radian, negative for one that turns back."""

    spinner: Spinner
    end: End
    lever: float
    radius: float  # of the pitch circle, always positive


@dataclass(frozen=True, slots=True)
class Clamp:
    """A part pinned to a chain, or the thing that a rope pulls. ``along`` is the way the chain runs there."""

    path: str
    body: Body
    point: Vec3
    along: Vec3


@dataclass(eq=False)
class Band:
    """A belt, a chain, or the rope of a winch, and what it runs over. ``carrier`` holds its wheels."""

    path: str
    part: object
    carrier: Body
    way: Vec3  # the axis that its wheels turn about
    wheels: list[On]
    clamps: list[Clamp]
    run: LoopRun | None = None  # None for a rope


@dataclass(eq=False)
class Pair:
    """Two gears in mesh."""

    link: Link
    carrier: Body
    way: Vec3
    a: On
    b: On


@dataclass(eq=False)
class Drive:
    """A motor with its gearbox and what is on its output."""

    motor: str
    body: Body
    way: Vec3  # of the output shaft
    output: Spinner | None  # None when nothing is on its shaft
    ratio: float  # motor turns for each turn of the output, negative when they turn opposite ways
    efficiency: float
    curve: MotorCurve
    amps: float | None  # the current limit that the design declares
    box: PlanetaryGearbox | None = None
    box_path: str = ""

    @property
    def push(self) -> float | None:
        """N-mm that the motor gives at its current limit, before losses. None without a limit."""
        return None if self.amps is None else 1000 * self.curve.torque_at(0, self.amps)


@dataclass(frozen=True, slots=True)
class Clash:
    """Two things that want one belt, chain or pair of gears to run at different speeds."""

    path: str
    first: str
    second: str


@dataclass
class Rates:
    """Speeds for each degree or mm of the joint that moves. Spinners turn against the body they are on."""

    spinners: dict[Spinner, float] = field(default_factory=dict)  # radians
    bands: dict[str, float] = field(default_factory=dict)  # mm
    motors: dict[str, float] = field(default_factory=dict)  # radians
    clashes: list[Clash] = field(default_factory=list)
    # What each wheel and clamp says about the speed of a belt or chain, or each gear about its mesh, in mm.
    said: dict[str, list[tuple[str, float]]] = field(default_factory=dict)


def apart(rates: Rates, path: str, first: str, second: str) -> float:
    """How far two of the things on one belt, chain or mesh disagree, in mm for each unit."""
    said = dict(rates.said.get(path, ()))
    return said.get(second, 0.0) - said.get(first, 0.0)


class Step:
    """A small move from one pose to another. ``by`` is how far, in degrees or mm of the joint that leads."""

    def __init__(self, moves: Kinematics, low: Mapping[str, float], high: Mapping[str, float], by: float):
        self.moves, self.low, self.high, self.by = moves, low, high, by
        self._ends: dict[Body, tuple[Frame, Frame]] = {}
        self._shifts: dict[tuple[Body, Body], tuple[Frame, Frame]] = {}

    def ends(self, body: Body) -> tuple[Frame, Frame]:
        """How far a body has moved from home, before and after."""
        if body not in self._ends:
            self._ends[body] = self.moves.carry(body, self.low), self.moves.carry(body, self.high)
        return self._ends[body]

    def shift(self, body: Body, carrier: Body) -> tuple[Frame, Frame]:
        """The same, as something fixed to ``carrier`` sees it."""
        key = body, carrier
        if key not in self._shifts:
            (a, b), (c, d) = self.ends(body), self.ends(carrier)
            self._shifts[key] = c.inverse() @ a, d.inverse() @ b
        return self._shifts[key]

    def spin(self, body: Body, carrier: Body, way: Vec3) -> float:
        """Radians that a body turns about ``way``, for each unit."""
        if body == carrier:
            return 0.0
        before, after = self.shift(body, carrier)
        turn = (after @ before.inverse()).matrix
        about = (turn[2, 1] - turn[1, 2], turn[0, 2] - turn[2, 0], turn[1, 0] - turn[0, 1])
        return float(np.dot(about, way)) / 2 / self.by

    def speed(self, body: Body, carrier: Body, point: Vec3) -> Vec3:
        """mm that a point of a body moves, for each unit."""
        before, after = self.shift(body, carrier)
        x, y, z = (np.array(after.point(point)) - before.point(point)) / self.by
        return float(x), float(y), float(z)

    def flows(self, body: Body, points: NDArray[np.float64]) -> NDArray[np.float64]:
        """The same for many points, as the robot sees it."""
        before, after = self.ends(body)
        return (after.points(points) - before.points(points)) / self.by

    def climbs(self, body: Body, points: NDArray[np.float64]) -> NDArray[np.float64]:
        """mm that each point of a body rises, for each unit."""
        return self.flows(body, points)[:, 2]


class Drives:
    """Every drive of one design. ``problems`` says what could not be followed: (path, why, what to do)."""

    def __init__(self, ctx: Context) -> None:
        self.model: PowerModel = power_model(ctx)
        self.moves = Kinematics(model_of(ctx))
        self.parts: dict[str, Placed] = self.model.parts
        self.problems: list[tuple[str, str, str]] = []
        self.outlines = model_of(ctx)
        self._team = ctx.team
        self._joined = {link.a.path for link in self.model.links if link.join.joint is not None}
        self._units = {m: self._unit(m) for m in self.parts if self.model.categories[m] == "motor"}
        self._solid = self._solid_links()
        self._spinners: dict[str, Spinner] = {}
        self._trial = [self.step({}, j) for j in self.moves.free if self.can_move(j)]
        self.bands = [b for b in (self._band(run) for run in self._loops()) if b is not None]
        self.ropes = [
            r for r in (self._rope(p) for p in self.parts.values() if isinstance(p.part, WoundRope)) if r
        ]
        self.pairs = [p for p in map(self._pair, self.model.meshes) if p is not None]
        self.motors = [d for d in map(self._drive, self._units) if d is not None]

    # Moving ---------------------------------------------------------------------------------------------

    def can_move(self, joint: str) -> bool:
        """Whether its limits leave a joint any travel."""
        j = self.moves.joints[joint]
        return j.upper > j.lower

    def step(self, pose: Mapping[str, float], joint: str) -> Step:
        """A little move of a free joint and all that follow it. Joints left out of ``pose`` are at home."""
        j = self.moves.joints[joint]
        here = pose.get(joint, self.moves.home[joint])
        low, high = max(j.lower, here - LITTLE), min(j.upper, here + LITTLE)
        values = self.moves.values
        return Step(self.moves, values({**pose, joint: low}), values({**pose, joint: high}), high - low)

    def alone(self, pose: Mapping[str, float], joint: str) -> Step:
        """The same for any joint while every other one stays, as if nothing made it follow."""
        values = self.moves.values(pose)
        low, high = {**values, joint: values[joint] - LITTLE}, {**values, joint: values[joint] + LITTLE}
        return Step(self.moves, low, high, 2 * LITTLE)

    def outline_of(self, joints: Iterable[str]) -> dict[Body, NDArray[np.float64]]:
        """The corners, at home, of every body that one of these joints moves."""
        out: dict[Body, list[NDArray[np.float64]]] = defaultdict(list)
        wanted = {*joints}
        for p in self.parts.values():
            if wanted & {*p.moves_with} and self.outlines.usable(p.part):
                out[p.moves_with].append(p.frame.points(self.outlines.outline(p.part)))
        return {body: np.vstack(points) for body, points in out.items()}

    def spread(self, step: Step | None, *, motor: str = "", rope: str = "") -> Rates:
        """The speeds of everything that is tied to what moves.

        Without a ``step``, one ``motor`` turns by a radian, or one ``rope`` runs in by a mm, and that goes as
        far as what it turns: past an arm or a clamp, other things decide what moves.
        """
        out = Rates()
        if step is not None:
            fixed = {on.spinner for b in (*self.bands, *self.ropes) for on in b.wheels}
            fixed |= {on.spinner for p in self.pairs for on in (p.a, p.b)}
            fixed |= {d.output for d in self.motors if d.output is not None}
            out.spinners = dict.fromkeys((s for s in fixed if s.fixed), 0.0)
        for drive in self.motors:
            if drive.motor == motor and drive.output is not None:
                out.spinners[drive.output] = _same(drive.output.axis, drive.way) / drive.ratio
        if rope:
            out.bands[rope] = 1.0
        while any([*(self._along(b, out, step) for b in (*self.bands, *self.ropes)),
                   *(self._across(p, out, step) for p in self.pairs)]):  # fmt: skip
            pass
        self._judge(out, step)
        return out

    def _along(self, band: Band, out: Rates, step: Step | None) -> bool:
        """Carry what is known about a belt, chain or rope to its other wheels. True when that adds some."""
        if band.path not in out.bands:
            said = next(self._said(band, out, step), None)
            if said is None:
                return False
            out.bands[band.path] = said[1]
        new = [on for on in band.wheels if on.spinner not in out.spinners]
        for on in new:
            turns = out.bands[band.path] / on.lever - _spin(step, on, band.carrier, band.way)
            out.spinners[on.spinner] = turns * _same(on.spinner.axis, band.way)
        return bool(new)

    def _across(self, pair: Pair, out: Rates, step: Step | None) -> bool:
        """The same for two gears in mesh."""
        for near, far in ((pair.a, pair.b), (pair.b, pair.a)):
            if near.spinner in out.spinners and far.spinner not in out.spinners:
                turns = -self._rim(near, pair, out, step) / far.lever
                turns -= _spin(step, far, pair.carrier, pair.way)
                out.spinners[far.spinner] = turns * _same(far.spinner.axis, pair.way)
                return True
        return False

    def _said(self, band: Band, rates: Rates, step: Step | None) -> Iterator[tuple[str, float]]:
        """What each wheel and clamp says about the speed of a belt, chain or rope."""
        for on in band.wheels:
            if on.spinner in rates.spinners and not (step is None and on.spinner.fixed):
                yield on.end.path, self._rim(on, band, rates, step)
        for clamp in band.clamps:
            if step is None:
                return
            speed = step.speed(clamp.body, band.carrier, clamp.point)
            yield clamp.path, float(np.dot(speed, clamp.along))

    def _rim(self, on: On, at: Band | Pair, rates: Rates, step: Step | None) -> float:
        """mm of belt that a wheel moves."""
        own = rates.spinners[on.spinner] * _same(on.spinner.axis, at.way)
        return on.lever * (own + _spin(step, on, at.carrier, at.way))

    def _judge(self, out: Rates, step: Step | None) -> None:
        """Compare all that is said about each speed, and work out the motors."""
        for band in (*self.bands, *self.ropes):
            said = out.said[band.path] = list(self._said(band, out, step))
            for path, speed in said[1:]:
                if not _alike(said[0][1], speed, band):
                    out.clashes.append(Clash(band.path, said[0][0], path))
                    break
        for pair in self.pairs:
            if pair.a.spinner in out.spinners and pair.b.spinner in out.spinners:
                a, b = self._rim(pair.a, pair, out, step), -self._rim(pair.b, pair, out, step)
                out.said[pair.a.end.path] = [(pair.a.end.path, a), (pair.b.end.path, b)]
                if not _alike(a, b, pair):
                    out.clashes.append(Clash(pair.a.end.path, pair.a.end.path, pair.b.end.path))
        for drive in self.motors:
            if drive.output in out.spinners:
                out.motors[drive.motor] = drive.ratio * self._output(drive, out, step)

    def _output(self, drive: Drive, rates: Rates, step: Step | None) -> float:
        shaft = drive.output
        assert shaft is not None
        turns = rates.spinners[shaft] * _same(shaft.axis, drive.way)
        return turns + (step.spin(shaft.body, drive.body, drive.way) if step else 0.0)

    # Reading the design -----------------------------------------------------------------------------------

    def _unit(self, motor: str) -> frozenset[str]:
        inside = [set(u) for u in self.model._power_units() if motor in u]
        return frozenset({motor}.union(*inside))

    def _solid_links(self) -> dict[str, set[str]]:
        """Which parts turn as one: all torque links but belts, gear meshes and the insides of gearboxes."""
        cut = {frozenset((k.a.path, k.b.path)) for k in self.model.meshes}
        loops = {run.path for run in self.model.loops}
        loops |= {path for path, p in self.parts.items() if isinstance(p.part, WoundRope)}
        inside = frozenset().union(*self._units.values())
        links = self.model.torque_links()
        out: dict[str, set[str]] = defaultdict(set)
        for a, others in links.items():
            if a not in loops and a not in inside:
                ok = (b for b in others if b not in loops and b not in inside)
                out[a] |= {b for b in ok if frozenset((a, b)) not in cut}
        for unit in self._units.values():  # all that one gearbox's shaft turns
            on_it = sorted({b for a in unit for b in links.get(a, ())} - unit - loops)
            for a, b in pairwise(on_it):
                out[a].add(b)
                out[b].add(a)
        return out

    def _spinner(self, path: str, axis: Frame) -> Spinner:
        if path not in self._spinners:
            seen, todo = {path}, [path]
            while todo:
                new = self._solid.get(todo.pop(), set()) - seen
                seen |= new
                todo.extend(new)
            body = self.parts[path].moves_with
            wheel = all(self._is_round(p, axis) for p in seen)
            fixed = bool(seen & self._joined) or not wheel
            whole = Spinner(path, frozenset(seen), body, axis, fixed, wheel)
            self._spinners |= dict.fromkeys(seen, whole)
        return self._spinners[path]

    def _is_round(self, path: str, axis: Frame) -> bool:
        """Whether a part could turn about this axis like a wheel: it has a shaft or bore in its middle."""
        p = self.parts[path]
        lines = (p.frame @ i.frame for i in p.part.interfaces().values() if i.is_axial)
        if not any(off <= ON_LINE and tilt <= ON_LINE_TILT for off, tilt in map(axis.axis_offset, lines)):
            return False
        if not self.outlines.usable(p.part):
            return True
        points = axis.inverse().points(p.frame.points(self.outlines.outline(p.part)))
        low, high = points.min(axis=0), points.max(axis=0)
        return bool(np.hypot(*(low + high)[:2] / 2) < 0.1 * np.max(high - low) + ON_LINE)

    def _loops(self) -> list[LoopRun]:
        return [run for run in self.model.loops if run.route is not None]

    def _carrier(self, own: Body, ends: Iterable[tuple[Body, Vec3]]) -> Body | None:
        """The body that keeps every one of these axes where it is."""
        ends = list(ends)
        some = [own, *(b for b, _ in ends)]
        some += [b[:n] for b in some for n in range(len(b) - 1, -1, -1)]
        for body in dict.fromkeys(some):
            if all(np.linalg.norm(s.speed(b, body, at)) < STILL for s in self._trial for b, at in ends):
                return body
        return None

    def _band(self, run: LoopRun) -> Band | None:
        route, at = run.route, run.placed.frame
        assert route is not None
        wheels = []
        for k, i in enumerate(route.order):
            if run.teeth(i) is None:
                continue  # a plain idler turns nothing
            wheel, leave = run.wheels[i], route.contacts[i].leave
            there = route.contacts[route.order[(k + 1) % len(route.order)]].enter
            run_x, run_y = there[0] - leave[0], there[1] - leave[1]
            turn = (leave[0] - wheel.x) * run_y - (leave[1] - wheel.y) * run_x
            end = run.ends[i]
            spinner = self._spinner(end.path, self._axis_of(end))
            lever = wheel.length_radius or wheel.radius  # a chain moves whole pitches, one for each tooth
            wheels.append(On(spinner, end, math.copysign(lever, turn), wheel.radius))
        clamps = []
        for link in self.model.by_part[run.path]:
            mine, other = link.end(run.path), link.other(run.path)
            if link.join.contact != "mesh" or mine.interface.name.startswith("wheel"):
                continue
            clamps.append(
                Clamp(other.path, other.placed.moves_with, other.frame.origin, mine.own_frame.z_axis)
            )
        own = run.placed.moves_with
        carrier = self._carrier(own, [(e.placed.moves_with, e.own_frame.origin) for e in run.ends])
        if carrier is None:
            self._apart(run.path, [e.path for e in run.ends])
            return None
        return Band(run.path, run.part, carrier, at.z_axis, wheels, clamps, run)

    def _apart(self, path: str, wheels: list[str]) -> None:
        self.problems.append(
            (path, f"a joint moves {' and '.join(wheels)} towards or away from each other",
             "put the wheels on parts that keep their distance, such as an axle on the joint's own axis")
        )  # fmt: skip

    def _axis_of(self, end: End) -> Frame:
        line = next((k for k in self.model.lines if any(r.path == end.path for r in k.riders)), None)
        return line.frame if line is not None and not line.fixed else end.own_frame

    def _rope(self, placed: Placed) -> Band | None:
        part = placed.part
        assert isinstance(part, WoundRope)
        links = self.model.by_part[placed.path]
        drum = next((k for k in links if k.end(placed.path).interface.name == "drum"), None)
        if drum is None:
            self.problems.append((placed.path, "it is not on a drum", "join its 'drum' to the drum's axis"))
            return None
        way = placed.frame.z_axis
        lever = part.drum.diameter_at(part.layer) / 2 * (1 if part.wound == "ccw" else -1)
        end = drum.other(placed.path)
        on = On(self._spinner(end.path, self._axis_of(end)), end, lever, abs(lever))
        clamps = []
        for link in links:
            mine, other = link.end(placed.path), link.other(placed.path)
            if mine.interface.name == "load" and link.join.contact != "clear":
                along = mine.own_frame.z_axis
                clamps.append(Clamp(other.path, other.placed.moves_with, other.frame.origin, along))
        return Band(placed.path, part, placed.moves_with, way, [on], clamps)

    def _pair(self, link: Link) -> Pair | None:
        a, b = link.a, link.b
        if not (isinstance(a.part, ToothedWheel) and isinstance(b.part, ToothedWheel)):
            return None
        carrier = self._carrier(
            a.placed.moves_with, [(e.placed.moves_with, e.own_frame.origin) for e in (a, b)]
        )
        if carrier is None:
            self._apart(a.path, [a.path, b.path])
            return None
        way = a.own_frame.z_axis
        # Teeth say more than sizes here: a small pinion is spaced as if it had one tooth more.
        on = [
            On(self._spinner(e.path, self._axis_of(e)), e, float(n), float(n))
            for e, n in ((a, a.part.count), (b, b.part.count))
        ]
        return Pair(link, carrier, way, *on)

    def _drive(self, motor: str) -> Drive | None:
        unit = self._units[motor]
        part = self.parts[motor].part
        part = part.base if isinstance(part, Mirrored) else part
        links = self.model.torque_links()
        found = sorted({b for a in unit for b in links.get(a, ())} - unit)
        found = [b for b in found if self.model.categories[b] != "swerve_module"]
        boxes = [(p, g) for p, g in self._boxes if motor.startswith(f"{p}/" if p else "")]
        ratio, efficiency, box, box_path = 1.0, 1.0, None, ""
        if boxes:
            box_path, box = boxes[0]
            each = assumed("planetary_stage_efficiency", STAGE_EFFICIENCY, team=self._team)
            efficiency = train_efficiency(box.spec, each.require("stage efficiency"))
            ratio = box.spec.ratio * (1.0 if box.spec.turns_same_way else -1.0)
        elif geared := [p for p in unit if self.model.categories[p] in ("gearbox", "gear_stage")]:
            self.problems.append(
                (motor, f"nobody says what ratio {geared[0]} has", "use MaxPlanetary, whose ratio is known")
            )
            return None
        line = next((k for k in self.model.lines if k.path in unit), None)
        output = None
        way = line.frame.z_axis if line else self.parts[motor].frame.z_axis
        if found:
            axis = line.frame if line else self._any_axis(found[0])
            output = self._spinner(found[0], axis)
            way = axis.z_axis
        amps = box.spec.current_limit_a if box is not None else getattr(part, "current_limit_a", None)
        try:
            curve = MotorCurve.from_catalog(box.spec.motor if box is not None else part.catalog_id or "")
        except MissingDataError as missing:
            self.problems.append((motor, str(missing), "use a motor whose curve is in the catalog"))
            return None
        body = self.parts[motor].moves_with
        return Drive(motor, body, way, output, ratio, efficiency, curve, amps, box, box_path)

    @cached_property
    def _boxes(self) -> list[tuple[str, PlanetaryGearbox]]:
        return list(gearboxes(self.moves.assembly))

    def _any_axis(self, path: str) -> Frame:
        placed = self.parts[path]
        ends = (i.frame for i in placed.part.interfaces().values() if i.is_axial)
        return placed.frame @ next(ends, Frame.identity())


def gearboxes(assembly: Assembly, prefix: str = "") -> Iterator[tuple[str, PlanetaryGearbox]]:
    """Every MAXPlanetary in the tree, with its path."""
    for name, node in assembly.nodes.items():
        if isinstance(node.item, PlanetaryGearbox):
            yield f"{prefix}{name}", node.item
        elif isinstance(node.item, Assembly):
            yield from gearboxes(node.item, f"{prefix}{name}/")
    if isinstance(assembly, PlanetaryGearbox) and not prefix:
        yield "", assembly


def _spin(step: Step | None, on: On, carrier: Body, way: Vec3) -> float:
    return 0.0 if step is None else step.spin(on.spinner.body, carrier, way)


def _same(axis: Frame, way: Vec3) -> int:
    """1 when an axis points this way, and -1 when it points the other way."""
    return 1 if float(np.dot(axis.z_axis, way)) >= 0 else -1


def _alike(a: float, b: float, at: Band | Pair) -> bool:
    wheels = at.wheels if isinstance(at, Band) else [at.a]
    least = max((abs(on.lever) for on in wheels), default=1.0) * 1e-6
    return abs(a - b) <= AGREE * max(abs(a), abs(b)) + least


_drives: WeakKeyDictionary[Context, Drives] = WeakKeyDictionary()


def drives_of(ctx: Context) -> Drives:
    """The one model of this design's drives, shared by every check."""
    if ctx not in _drives:
        _drives[ctx] = Drives(ctx)
    return _drives[ctx]


__all__ = ["Drive", "Drives", "Step", "apart", "drives_of", "gearboxes"]
