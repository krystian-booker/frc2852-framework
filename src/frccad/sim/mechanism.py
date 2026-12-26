"""The neutral model: a design as links, joints and motors, with nothing in it about any simulator.

    from frccad.sim.mechanism import mechanism

    m = mechanism(robot)                       # robot is an Assembly
    print(m.describe())                        # what moves, what drives it, and what is not known
    m = mechanism(robot, masses={"arm/roller_drive_belt": 0.03})     # weighed on a kitchen scale

* A **link** is every part that moves together, with their mass, centre of mass, inertia and simple collision
  shapes. The link named ``fixed`` is the frame of the robot.
* A **joint** connects a link to its parent. Design joints keep their name, limits and followers. A roller has
  no joint in the design; it is found from its shaft and bearings and is named after the shaft.
* An **actuator** is one motor with its curve, current limit, ratio and efficiency.

Nothing is invented. A part with no known mass is listed in ``Link.unweighed``, and what cannot be found is in
``Mechanism.problems``. Exporters refuse to use a link whose mass matters and is not complete.
"""

from __future__ import annotations

import math
from collections import Counter
from collections.abc import Iterable, Mapping, Sequence
from dataclasses import dataclass, field, replace
from typing import Literal

import numpy as np
from numpy.typing import NDArray

from frccad.calc.motors import MotorCurve
from frccad.checks.context import Context
from frccad.checks.geometry import end_of
from frccad.core.assembly import HOME, Assembly, Placed
from frccad.core.frames import Frame, Vec3
from frccad.core.part import Origin, Part
from frccad.parts.fasteners import HARDWARE
from frccad.sim.shapes import Shape, moved, shapes_of
from frccad.sim.trains import Train, find_trains, rotor_inertia
from frccad.values import MissingDataError

FIXED = "fixed"
Tensor = NDArray[np.float64]  # 3 x 3, kg-m^2


@dataclass(frozen=True, slots=True)
class Mass:
    """Mass, centre and inertia about the centre. mm for the centre, kg and kg-m^2 for the rest."""

    kg: float
    centre: Vec3
    inertia: Tensor

    def about(self, frame: Frame) -> float:
        """Inertia about the Z axis of a frame, in kg-m^2."""
        z = np.array(frame.z_axis)
        arm = np.array(self.centre) - np.array(frame.origin)
        return float(z @ self.inertia @ z + self.kg * (arm @ arm - (arm @ z) ** 2) * 1e-6)


@dataclass(frozen=True, slots=True)
class Collider:
    part: str  # path of the part that it stands for
    shape: Shape  # in the link's own coordinates


@dataclass(frozen=True, slots=True)
class Motion:
    """How a link moves in its parent: about or along Z of ``at``, which is in the parent's coordinates.

    Limits are degrees or mm, and infinite for a roller. ``follows`` ties it to another joint:
    value = ratio x other + offset, in degrees or mm.
    """

    kind: Literal["revolute", "prismatic"]
    at: Frame
    lower: float = -math.inf
    upper: float = math.inf
    home: float = 0.0
    follows: str | None = None
    ratio: float = 1.0
    offset: float = 0.0

    def frame(self, value: float) -> Frame:
        return self.at @ (Frame.rotation("+Z", value) if self.kind == "revolute" else Frame.at(z=value))


@dataclass(frozen=True, slots=True)
class Link:
    """Parts that move together. Its own coordinates are those of its joint, with Z along the axis."""

    name: str
    parent: str | None = None
    motion: Motion | None = None  # None for a link that cannot move in its parent
    parts: tuple[str, ...] = ()
    mass: Mass | None = None  # of the parts with a known mass; None when there are none
    unweighed: tuple[str, ...] = ()  # "path: why its mass is not known"
    colliders: tuple[Collider, ...] = ()


@dataclass(frozen=True, slots=True)
class Actuator:
    """One motor and the joint it moves.

    ``turns`` is motor turns for each turn of the joint, negative when it turns the other way. For a slide it
    is motor turns for each turn of the spool or sprocket that pulls it, whose pitch ``diameter`` in mm is
    then needed. ``inertia_kg_m2`` is that of the drive shafts in between, as felt at the joint.
    """

    motor: str  # path in the assembly
    curve: MotorCurve
    joint: str
    turns: float
    efficiency: float  # of the gearbox. An estimate: REV publishes none
    current_limit_a: float | None
    rotor_inertia_kg_m2: float | None  # of one motor
    inertia_kg_m2: float = 0.0
    diameter: float | None = None

    def __post_init__(self) -> None:
        if self.turns == 0 or not 0 < self.efficiency <= 1:
            raise ValueError("turns may not be 0, and efficiency is a fraction such as 0.9")


@dataclass(frozen=True, slots=True)
class Mechanism:
    """Links in an order in which each parent comes before its children. The first one is fixed."""

    name: str
    links: tuple[Link, ...]
    actuators: tuple[Actuator, ...] = ()
    problems: tuple[str, ...] = ()  # what the model could not find out, and what to do about it
    notes: tuple[str, ...] = ()
    poses: Mapping[str, Mapping[str, float]] = field(default_factory=dict)
    # The real part behind each path, and its place in its link: a run compares the simple shapes with it.
    solids: Mapping[str, tuple[Part, Frame]] = field(default_factory=dict)

    def __post_init__(self) -> None:
        known: set[str] = set()
        for link in self.links:
            if link.name in known:
                raise ValueError(f"two links are named {link.name}")
            if (link.parent is None) != (not known):
                raise ValueError(f"link {link.name}: only the first link stands on its own; name its parent")
            if link.parent is not None and link.parent not in known:
                raise ValueError(f"link {link.name} comes before its parent {link.parent}, or has none")
            known.add(link.name)
        for link in self.links:
            if link.motion is not None and link.motion.follows not in (None, *self.moving):
                raise ValueError(f"{link.name} follows {link.motion.follows}, which does not move")
        for a in self.actuators:
            if a.joint not in self.moving:
                raise ValueError(f"{a.motor} drives {a.joint}, which is not a joint; joints: {self.moving}")

    @property
    def moving(self) -> tuple[str, ...]:
        """Every joint. A joint has the name of the link that it moves."""
        return tuple(k.name for k in self.links if k.motion is not None)

    def __getitem__(self, name: str) -> Link:
        for link in self.links:
            if link.name == name:
                return link
        raise KeyError(f"{self.name} has no link {name!r}; it has: {', '.join(k.name for k in self.links)}")

    @property
    def unweighed(self) -> tuple[str, ...]:
        return tuple(w for link in self.links for w in link.unweighed)

    def pose(self, values: str | Mapping[str, float] | None = None) -> dict[str, float]:
        """The value of every joint, with followers worked out. A roller's value is its angle."""
        if values == HOME:
            values = None
        if isinstance(values, str) and values not in self.poses:
            raise KeyError(f"no pose {values!r}; known: {', '.join([HOME, *self.poses])}")
        given = dict(self.poses[values] if isinstance(values, str) else values or {})
        if unknown := set(given) - set(self.moving):
            raise KeyError(f"no joint {', '.join(sorted(unknown))}; known: {', '.join(self.moving)}")
        out: dict[str, float] = {}

        def value(name: str) -> float:
            motion = self[name].motion
            assert motion is not None
            if name not in out:
                free = motion.follows is None
                out[name] = (
                    given.get(name, motion.home)
                    if free
                    else motion.ratio * value(motion.follows or "") + motion.offset
                )
            return out[name]

        for name in self.moving:
            value(name)
        return out

    def place(self, values: str | Mapping[str, float] | None = None) -> dict[str, Frame]:
        """Where each link is, in robot coordinates."""
        pose, out = self.pose(values), {}
        for link in self.links:
            base = out[link.parent] if link.parent else Frame.identity()
            out[link.name] = base @ link.motion.frame(pose[link.name]) if link.motion else base
        return out

    def with_actuators(self, *more: Actuator) -> Mechanism:
        """The same mechanism with motors that the power model cannot see, such as one that winds a rope."""
        return replace(self, actuators=(*self.actuators, *more))

    def describe(self) -> str:
        """What moves, what drives it, and what is missing, for a person to read."""
        lines = [f"{self.name}: {len(self.links)} links"]
        for link in self.links:
            kg = f"{link.mass.kg:.3f} kg" if link.mass else "no known mass"
            gap = f" + {len(link.unweighed)} parts not weighed" if link.unweighed else ""
            lines.append(f"  {link.name}: {len(link.parts)} parts, {kg}{gap}{_moves(link)}")
        for a in self.actuators:
            limit = "no current limit" if a.current_limit_a is None else f"{a.current_limit_a:g} A"
            lines.append(f"  {a.motor} ({a.curve.motor}, {limit}) turns {a.joint} at {abs(a.turns):.4g}:1")
        lines += [f"  not known: {text}" for text in (*self.unweighed, *self.problems)]
        return "\n".join([*lines, *(f"  note: {n}" for n in self.notes)])


def _moves(link: Link) -> str:
    m = link.motion
    if m is None:
        return ""
    unit = "deg" if m.kind == "revolute" else "mm"
    if m.follows:
        return f"; follows {m.follows} x {m.ratio:.4g}"
    ends = "turns freely" if math.isinf(m.upper) else f"{m.lower:g} to {m.upper:g} {unit}"
    return f"; {ends} in {link.parent}"


# From an assembly -------------------------------------------------------------------------------------------


def mechanism(
    assembly: Assembly,
    *,
    masses: Mapping[str, float] | None = None,
    rotor_inertias: Mapping[str, float] | None = None,
) -> Mechanism:
    """Read links, joints and motors from a design.

    ``masses`` gives the weight in kg of parts that the catalog has none for, by path or by catalog id.
    ``rotor_inertias`` does the same in kg-m^2 for motors, by catalog id. Reference parts, such as a game
    piece drawn in the design, are left out.
    """
    ctx = Context(assembly)
    parts = [p for p in ctx.parts if p.part.origin is not Origin.REFERENCE]
    frames, home, joints = {p.path: p.frame for p in ctx.parts}, assembly.pose(), assembly.joints()
    axes: dict[str, Frame] = {}
    for prefix, join in assembly.all_joins():
        if join.joint is not None:
            base = end_of(prefix, join.fixed)
            axes[prefix + join.joint.name] = frames[base.path] @ base.frame
    if curved := [name for name, j in joints.items() if j.curve() is not None]:
        raise NotImplementedError(
            f"{', '.join(curved)}: this joint follows through a formula, as in a four-bar linkage, and the "
            "simulation can only follow in proportion"
        )
    trains = find_trains(ctx, axes)

    spins = {path: t for t in trains.turning.values() for path in t.parts}
    groups: dict[str, list[Placed]] = {}
    for p in parts:
        groups.setdefault(spins[p.path].name if p.path in spins else _link_of(p.moves_with), []).append(p)

    chains = {p.moves_with for p in parts} | {
        p.moves_with[:n] for p in parts for n in range(len(p.moves_with))
    }
    at_home = {FIXED: Frame.identity()}
    outline: list[tuple[str, str | None, Motion | None]] = [(FIXED, None, None)]
    for chain in sorted(chains, key=lambda c: (len(c), c)):
        if chain:
            name, parent, j = chain[-1], _link_of(chain[:-1]), joints[chain[-1]]
            leader = name[: len(name) - len(j.name)] + j.follows if j.follows else None
            motion = Motion(
                j.kind,
                at_home[parent].inverse() @ axes[name],
                j.lower,
                j.upper,
                j.home,
                leader,
                j.ratio,
                j.offset,
            )
            at_home[name] = at_home[parent] @ motion.frame(home[name])
            outline.append((name, parent, motion))
    tied = _ties(trains.motors)
    for t in trains.turning.values():
        if t.is_load:
            parent = _link_of(t.moves_with)
            leader, ratio = tied.get(t.name, (None, 1.0))
            motion = Motion("revolute", at_home[parent].inverse() @ t.axis, follows=leader, ratio=ratio)
            at_home[t.name] = t.axis
            outline.append((t.name, parent, motion))
        else:  # a drive shaft: its weight is carried by the link it runs in
            groups.setdefault(_link_of(t.moves_with), []).extend(groups.pop(t.name, []))

    weigher = _Weigher(masses or {})
    shapes: dict[str, tuple[Shape, ...]] = {}
    links = []
    for name, parent, motion in outline:
        own = groups.get(name, [])
        mass, unweighed = weigher.total(own, at_home[name])
        links.append(
            Link(
                name, parent, motion, tuple(p.path for p in own), mass, unweighed,
                _colliders(own, at_home[name], shapes),
            )
        )  # fmt: skip
    actuators, gaps = _actuators(ctx, trains.motors, weigher, rotor_inertias or {}, tied)
    out = Mechanism(
        assembly.name, tuple(links), tuple(actuators), (*trains.problems, *gaps, *weigher.unused()), NOTES,
        {n: assembly.pose(n) for n in assembly.configurations},
        {p.path: (p.part, at_home[name].inverse() @ p.frame) for name, own in groups.items() for p in own},
    )  # fmt: skip
    _verify(out, assembly, parts)
    return out


NOTES = (
    "screws, nuts, washers and inserts have mass but no collision shape",
    "a bearing counts as part of the plate or shaft that carries it, and never turns",
    "wires, tape and anything not in the design are missing",
)


def as_placed(name: str, parts: list[Placed]) -> Assembly:
    """The same parts in one flat assembly, each fixed where it is now."""
    out = Assembly(name)
    for p in parts:
        out.add(p.part, p.path.replace("/", "."), at=p.frame, tags=set(p.tags))
    return out


def _link_of(chain: Sequence[str]) -> str:
    return chain[-1] if chain else FIXED


def _colliders(
    parts: Iterable[Placed], link: Frame, done: dict[str, tuple[Shape, ...]]
) -> tuple[Collider, ...]:
    into, out = link.inverse(), []
    for p in parts:
        if isinstance(p.part, HARDWARE):
            continue
        key = p.part.key
        if key not in done:
            done[key] = shapes_of(p.part)
        out += [Collider(p.path, moved(s, into @ p.frame)) for s in done[key]]
    return tuple(out)


def _verify(m: Mechanism, assembly: Assembly, parts: Sequence[Placed]) -> None:
    """Pose the design and the model alike and insist that every part lands in the same place."""
    home = m.place()
    kept = {
        p.path: home[k.name].inverse() @ p.frame for k in m.links for p in parts if p.path in set(k.parts)
    }
    free = {n: j for n, j in assembly.joints().items() if j.follows is None}
    for fraction in (0.0, 0.37, 1.0):
        pose = {
            n: j.lower + fraction * (j.upper - j.lower) for n, j in free.items() if math.isfinite(j.upper)
        }
        place = m.place(pose)
        real = {p.path: p.frame for p in assembly.parts(pose)}
        for link in m.links:
            for path in link.parts:
                if not (place[link.name] @ kept[path]).is_close(real[path], 1e-3, 1e-3):
                    raise RuntimeError(f"the model puts {path} in the wrong place; report this as a bug")


# Mass -------------------------------------------------------------------------------------------------------


class _Weigher:
    def __init__(self, given: Mapping[str, float]) -> None:
        if bad := [k for k, kg in given.items() if not kg > 0]:
            raise ValueError(f"the mass of {', '.join(bad)} must be more than zero")
        self.given, self.used = given, set()
        self.known: dict[tuple[str, float | None], Mass | str] = {}

    def one(self, p: Placed) -> Mass | str:
        """A part's mass in its own coordinates, or why it is not known."""
        name = next((k for k in (p.path, p.part.catalog_id) if k in self.given), None)
        kg = None if name is None else self.given[name]
        self.used.add(name)
        key = (p.part.key, kg)
        if key not in self.known:
            self.known[key] = mass_of(p.part, kg)
        return self.known[key]

    def total(self, parts: Iterable[Placed], link: Frame) -> tuple[Mass | None, tuple[str, ...]]:
        """The mass of some parts together, in a link's coordinates, and those that have none."""
        into, known, missing = link.inverse(), [], []
        for p in parts:
            found = self.one(p)
            if isinstance(found, str):
                missing.append(f"{p.path}: {found}")
            else:
                known.append(_placed(found, into @ p.frame))
        return combined(known), tuple(missing)

    def unused(self) -> list[str]:
        return [f"masses[{k!r}] matches no part" for k in self.given if k not in self.used]


def mass_of(part: Part, kg: float | None = None) -> Mass | str:
    """Mass, centre and inertia of one part, or the reason why its mass is not known.

    The mass is spread evenly through the modelled shape. A wheel or roller that states its own inertia keeps
    that value about its axis.
    """
    try:
        found = part.mass_properties()
        weight = found.mass.value if kg is None else kg
        if weight is None:
            return found.mass.note or "no mass recorded"
        body = part.shape()
    except MissingDataError as problem:
        return str(problem)
    inertia = np.array(body.matrix_of_inertia, dtype=float) * weight / body.volume * 1e-6
    own = getattr(part, "inertia", None)
    line = part.interfaces().get("axis") or part.interfaces().get("bore")
    if own is not None and line is not None and kg is None and (stated := own().value) is not None:
        # For anything round, inertia across the axis is half of that about it, plus what its length adds.
        z = np.array(line.frame.z_axis)
        extra = stated - float(z @ inertia @ z)
        inertia = inertia + extra / 2 * (np.eye(3) + np.outer(z, z))
    return Mass(weight, found.center, inertia)


def _placed(m: Mass, frame: Frame) -> Mass:
    r = frame.matrix[:3, :3]
    return Mass(m.kg, frame.point(m.centre), r @ m.inertia @ r.T)


def combined(masses: Sequence[Mass]) -> Mass | None:
    """Several masses, in the same coordinates, as one."""
    kg = sum(m.kg for m in masses)
    if kg <= 0:
        return None
    centre = sum(m.kg * np.array(m.centre) for m in masses) / kg
    inertia = np.zeros((3, 3))
    for m in masses:
        d = (np.array(m.centre) - centre) / 1000
        inertia += m.inertia + m.kg * (d @ d * np.eye(3) - np.outer(d, d))
    x, y, z = map(float, np.asarray(centre))
    return Mass(kg, (x, y, z), inertia)


# Motors -----------------------------------------------------------------------------------------------------


def _ties(trains: Sequence[Train]) -> dict[str, tuple[str, float]]:
    """Rollers that share a motor with something nearer to it: what they follow, and turns for each of its."""
    out: dict[str, tuple[str, float]] = {}
    leaders: set[str] = set()
    for train in trains:
        first, *rest = train.reaches
        leader, n = first.name, first.turns
        if leader in out:  # already tied by another motor, so tie the rest to the same one
            leader, n = out[leader][0], first.turns * out[leader][1]
        leaders.add(leader)
        for r in rest:
            if r.name != leader and r.name not in out and r.name not in leaders:
                out[r.name] = (leader, n / r.turns)
    return out


def _actuators(
    ctx: Context,
    trains: Sequence[Train],
    weigher: _Weigher,
    rotors: Mapping[str, float],
    tied: Mapping[str, tuple[str, float]],
) -> tuple[list[Actuator], list[str]]:
    parts = {p.path: p for p in ctx.parts}
    out, gaps = [], []
    for train in trains:
        first = train.reaches[0]
        joint, turns = first.name, first.turns
        if joint in tied:
            joint, turns = tied[joint][0], turns * tied[joint][1]
        felt = 0.0
        for shaft, n in train.between:
            mass, unweighed = weigher.total([parts[p] for p in sorted(shaft.parts)], Frame.identity())
            felt += mass.about(shaft.axis) * (turns / n) ** 2 if mass else 0.0
            gaps += [f"the inertia of {shaft.name} is too low: {w}" for w in unweighed]
        placed = parts[train.motor]
        which = placed.part.catalog_id or ""
        rotor = rotors.get(which, rotor_inertia(which))
        if rotor is None:
            gaps.append(
                f"the rotor inertia of {which} is not published, so {joint} speeds up too quickly in a "
                f"simulation: at {abs(turns):.3g}:1 it counts {turns**2:.0f} times. Measure it and pass "
                "rotor_inertias"
            )
        limit = getattr(placed.part, "current_limit_a", None)
        if limit is None:
            gaps.append(f"{train.motor} has no current limit; pass current_limit_a where it is made")
        out.append(
            Actuator(
                train.motor,
                MotorCurve.from_catalog(which),
                joint,
                turns,
                train.efficiency,
                limit,
                rotor,
                felt,
            )
        )
    counts = Counter(gaps)
    return out, list(counts)
