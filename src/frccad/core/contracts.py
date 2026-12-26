"""Subsystem contracts: what each part of the robot is promised, so several people can design at once.

One YAML file describes the whole robot. For each subsystem it gives an owner, the space it may use, and
budgets for mass, current, motors and CAN ids. For each place where two subsystems meet it gives one exact
frame and one spec, used by both sides. Nobody has to read anybody else's code to stay compatible::

    from frccad.core.contracts import load_contract

    contract = load_contract("designs/demo/contract.yaml")
    width = contract.value("frame_width")  # shared numbers, always in mm, kg, N and so on
    seat = contract.mount("intake_left").place(bracket.interface("mount"))
    intake.add(bracket, at=seat)  # the bracket now sits exactly on the agreed mount
    intake.expose("intake_left", bracket_node["mount"])
    for breach in contract.check("intake", intake):
        print(breach)

:meth:`Contract.conflicts` looks at the contract alone: budgets that add up to too much, spaces that
overlap, a CAN id given out twice. :meth:`Contract.check` measures one built subsystem against its promises,
and :meth:`Contract.check_robot` measures all of them in the finished robot. The file format is shown in
:data:`EXAMPLE`.
"""

from __future__ import annotations

import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass, replace
from itertools import combinations
from pathlib import Path
from typing import Annotated, Any, Literal

import numpy as np
import yaml
from numpy.typing import NDArray
from pydantic import BaseModel, BeforeValidator, ConfigDict, Field, ValidationError, model_validator

from frccad.core.assembly import Assembly, Placed
from frccad.core.frames import Frame, Vec3
from frccad.core.interfaces import Bore, Face, Hole, HolePattern, Interface, Profile, Shaft, check_fit
from frccad.core.part import LOD, Mirrored, Origin
from frccad.units import UnitError, parse_length, to_internal
from frccad.values import MissingDataError

FRAME_TOLERANCE = 0.1  # mm. A contract frame is exact; this only absorbs rounding in the file
ANGLE_TOLERANCE = 0.1  # degrees
MOVING = "moving"  # in a box's list of poses: it is for the way from one named pose to another
MOVE_STEP = {"revolute": 3.0, "prismatic": 15.0}  # degrees or mm between the places looked at on the way

EXAMPLE = """\
robot: 2027 example
revision: 1
limits: {mass: 115 lb, current: 400 A, motors: 20}   # for the whole robot; leave out what is not known

shared:
  frame_width: {value: 27 in, why: outside of the frame tubes}

subsystems:
  drivetrain:
    owner: agent-1
    space:
      - {min: [-14 in, -14 in, 0], max: [14 in, 14 in, 8 in]}
      - {min: [-5 in, -5 in, 0], max: [5 in, 5 in, 10 in]}   # the battery stands higher
    mass: 60 lb
    current: 240 A
    motors: 8
    can_ids: [1, 2, 3, 4, 5, 6, 7, 8, 11, 12, 13, 14]
  intake:
    owner: agent-2
    space:
      - {min: [6 in, -13 in, 8 in], max: [14 in, 13 in, 20 in], poses: [stowed]}
      - {min: [6 in, -13 in, 2 in], max: [27 in, 13 in, 20 in], poses: [deployed]}
      - {min: [6 in, -13 in, 2 in], max: [27 in, 13 in, 24 in], poses: [moving]}   # from one to the other
    shares_space_with: [drivetrain]
    mass: 12 lb
    current: 80 A
    motors: 2
    can_ids: [21, 22]

mounts:
  intake_left:            # both subsystems expose() an interface with this name
    host: drivetrain      # the frame is on this one, with Z pointing out of its material
    guest: intake         # this one meets it, face to face
    at: [10 in, 12 in, 8 in]
    z: +Z
    x: +X
    holes: {points: [[-1 in, 0], [1 in, 0]], screw: 10-32}

keep_out:
  battery_path:
    min: [-4 in, -4 in, 8 in]
    max: [4 in, 4 in, 30 in]
    why: the battery lifts straight out
    allow: [drivetrain]
"""


class ContractError(ValueError):
    """A contract file is wrong. The message says where."""


def _quantity(kind: str) -> Any:
    def read(value: Any) -> Any:
        if not isinstance(value, str):
            return value
        try:
            if kind == "length":
                return parse_length(value)
            number, _, unit = value.strip().partition(" ")
            return to_internal(float(number), unit.strip(), expect=kind)
        except (UnitError, ValueError) as problem:
            raise ValueError(f"cannot read {value!r} as a {kind}: {problem}") from None

    return BeforeValidator(read)


# A number is in internal units (mm, kg, A). Text such as "1/2 in", "12 lb" or "40 A" carries its own unit.
Length = Annotated[float, _quantity("length")]
Mass = Annotated[float, _quantity("mass")]
Current = Annotated[float, _quantity("current")]
Point = tuple[Length, Length, Length]
Direction = Literal["+X", "-X", "+Y", "-Y", "+Z", "-Z"] | tuple[float, float, float]


class Strict(BaseModel):
    model_config = ConfigDict(extra="forbid", frozen=True, populate_by_name=True)


class Box(Strict):
    """A box from corner ``min`` to corner ``max``, in robot coordinates."""

    low: Point = Field(alias="min")
    high: Point = Field(alias="max")

    @model_validator(mode="after")
    def _has_volume(self) -> Box:
        if any(a >= b for a, b in zip(self.low, self.high, strict=True)):
            raise ValueError("every value of min must be below the same value of max")
        return self

    def shared_with(self, other: Box) -> Vec3 | None:
        """The size of the space two boxes share, or None. Boxes that only touch share nothing."""
        x, y, z = (
            min(b, d) - max(a, c)
            for a, b, c, d in zip(self.low, self.high, other.low, other.high, strict=True)
        )
        return (x, y, z) if min(x, y, z) > 0.01 else None

    def outside(self, points: NDArray[np.float64]) -> NDArray[np.float64]:
        """How far each point is outside the box, in mm."""
        beyond = np.maximum(np.array(self.low) - points, points - np.array(self.high)).clip(0)
        return np.linalg.norm(beyond, axis=1)


class Space(Box):
    """Where a subsystem may be. ``poses`` limits it to named poses; empty means at every pose.

    The name ``moving`` stands for the way between the named poses. All the other boxes count there as well.
    """

    poses: tuple[str, ...] = ()

    @property
    def always(self) -> bool:
        """Whether it says where the subsystem may be on its way between two poses."""
        return not self.poses or MOVING in self.poses


class KeepOut(Box):
    """Space that must stay empty, except for the subsystems in ``allow``.

    A keep-out wins over any space given to a subsystem, so it may be cut out of a larger box.
    """

    why: str
    allow: tuple[str, ...] = ()


class Holes(Strict):
    """A hole pattern in the plane of the mount. Either side may be tapped or have clearance holes.

    A made part may expose the face it was drilled in; its own holes are then compared with these.
    """

    points: tuple[tuple[Length, Length], ...] = Field(min_length=1)
    screw: str | None = None
    diameter: Length | None = None

    @model_validator(mode="after")
    def _says_what_fits(self) -> Holes:
        if (self.screw is None) == (self.diameter is None):
            raise ValueError("give holes either a screw, such as 10-32, or a plain diameter")
        return self


class FaceSpec(Strict):
    size_x: Length
    size_y: Length


class Axial(Strict):
    """A shaft or a bore. ``size`` is across flats for hex and the diameter otherwise."""

    profile: Profile
    size: Length
    length: Length
    standard: str = ""


class Mount(Strict):
    """One place where two subsystems meet. The frame sits on ``host``, with Z out of its material.

    For a shaft or bore, Z runs along the axis into it, as in :mod:`frccad.core.interfaces`.
    """

    name: str = ""
    host: str
    guest: str
    at: Point
    z: Direction
    x: Direction | None = None
    holes: Holes | None = None
    face: FaceSpec | None = None
    shaft: Axial | None = None
    bore: Axial | None = None
    why: str = ""

    @model_validator(mode="after")
    def _one_spec(self) -> Mount:
        given = [n for n in ("holes", "face", "shaft", "bore") if getattr(self, n) is not None]
        if len(given) != 1:
            raise ValueError(f"give exactly one of holes, face, shaft or bore; got {given or 'none'}")
        if self.host == self.guest:
            raise ValueError("a mount joins two different subsystems")
        self.frame  # noqa: B018 - fail here when x and z are parallel
        return self

    @property
    def frame(self) -> Frame:
        """The mount in robot coordinates."""
        return Frame.looking(self.at, self.z, self.x)

    @property
    def interface(self) -> Interface:
        """What the host must offer, in robot coordinates."""
        if self.holes:
            spec: Any = HolePattern(
                self.holes.points, Hole(self.holes.diameter or 0.0, for_fastener=self.holes.screw)
            )
        elif self.face:
            spec = Face(self.face.size_x, self.face.size_y)
        elif self.shaft:
            spec = Shaft(self.shaft.profile, self.shaft.size, self.shaft.length, self.shaft.standard)
        else:
            assert self.bore is not None
            spec = Bore(self.bore.profile, self.bore.size, self.bore.length, standard=self.bore.standard)
        return Interface(self.name, self.frame, spec, self.why)

    @property
    def is_axial(self) -> bool:
        return self.shaft is not None or self.bore is not None

    def place(self, interface: Interface) -> Frame:
        """Where to put a part of the guest so that its interface meets this mount."""
        meeting = self.frame if self.is_axial else self.frame.flipped()
        return meeting @ interface.frame.inverse()

    def place_own(self, interface: Interface) -> Frame:
        """Where to put a part of the host so that its interface *is* this mount."""
        return self.frame @ interface.frame.inverse()


class Subsystem(Strict):
    """What one owner may use. Budgets left out are unknown, and are reported as such."""

    name: str = ""
    owner: str
    purpose: str = ""
    space: tuple[Space, ...] = Field(min_length=1)
    shares_space_with: tuple[str, ...] = ()
    mass: Mass | None = Field(default=None, gt=0)
    current: Current | None = Field(default=None, ge=0)
    motors: int | None = Field(default=None, ge=0)
    can_ids: tuple[int, ...] | None = None

    def space_at(self, pose: str) -> list[Space]:
        """The boxes that apply at a pose."""
        return [s for s in self.space if not s.poses or pose in s.poses]


class Limits(Strict):
    """Totals for the whole robot. A missing total means nobody has decided it yet."""

    mass: Mass | None = Field(default=None, gt=0)
    current: Current | None = Field(default=None, gt=0)
    motors: int | None = Field(default=None, ge=0)


class Shared(Strict):
    """A number that several subsystems read. Text carries a unit; a bare number is in internal units."""

    value: float | str
    why: str = ""

    @property
    def number(self) -> float:
        if not isinstance(self.value, str):
            return self.value
        try:
            return parse_length(self.value)
        except UnitError:
            number, _, unit = self.value.strip().partition(" ")
            return to_internal(float(number), unit.strip())


@dataclass(frozen=True, slots=True)
class Breach:
    """One broken promise. ``known`` is False when something could not be checked.

    ``minor`` marks one to look at that does not stop the robot going together.
    """

    subsystem: str
    message: str
    fix: str = ""
    known: bool = True
    parts: tuple[str, ...] = ()
    measured: float | None = None
    limit: float | None = None
    unit: str = ""
    at: Vec3 | None = None
    pose: str = ""
    minor: bool = False

    def __str__(self) -> str:
        head = "" if self.known else "not checked: "
        return f"{self.subsystem}: {head}{self.message}" + (f". Fix: {self.fix}" if self.fix else "")


_Worst = dict[tuple[str, str], Breach]


class Contract(Strict):
    """The agreement for one robot. See :data:`EXAMPLE` for the file."""

    robot: str
    revision: int = Field(ge=1)
    subsystems: dict[str, Subsystem] = Field(min_length=1)
    mounts: dict[str, Mount] = Field(default_factory=dict)
    keep_out: dict[str, KeepOut] = Field(default_factory=dict)
    shared: dict[str, Shared] = Field(default_factory=dict)
    limits: Limits = Limits()

    @model_validator(mode="before")
    @classmethod
    def _names(cls, raw: Any) -> Any:
        """Give each entry the name it is listed under."""
        if isinstance(raw, dict):
            raw = dict(raw)
            for group in ("subsystems", "mounts"):
                if isinstance(raw.get(group), dict):
                    raw[group] = {
                        k: {**v, "name": k} if isinstance(v, dict) else v for k, v in raw[group].items()
                    }
        return raw

    @model_validator(mode="after")
    def _names_exist(self) -> Contract:
        used = [(f"mount {m.name}", n) for m in self.mounts.values() for n in (m.host, m.guest)]
        used += [(f"keep_out {k}", n) for k, z in self.keep_out.items() for n in z.allow]
        used += [
            (f"{s.name} shares_space_with", n) for s in self.subsystems.values() for n in s.shares_space_with
        ]
        if wrong := [f"{where} names {n!r}" for where, n in used if n not in self.subsystems]:
            raise ValueError(f"{'; '.join(wrong)}; the subsystems are: {', '.join(self.subsystems)}")
        for name, s in self.shared.items():
            try:
                s.number  # noqa: B018
            except (UnitError, ValueError) as problem:
                raise ValueError(f"shared {name}: {problem}") from None
        return self

    # Reading ----------------------------------------------------------------------------------------

    def subsystem(self, name: str) -> Subsystem:
        return _pick(self.subsystems, name, "subsystem")

    def mount(self, name: str) -> Mount:
        return _pick(self.mounts, name, "mount")

    def value(self, name: str) -> float:
        """A shared number in internal units: mm, kg, N, N-m, degrees or rpm."""
        return _pick(self.shared, name, "shared value").number

    def mounts_of(self, subsystem: str) -> list[Mount]:
        """Every mount this subsystem must expose, on either side."""
        self.subsystem(subsystem)
        return [m for m in self.mounts.values() if subsystem in (m.host, m.guest)]

    # The contract against itself --------------------------------------------------------------------

    def conflicts(self) -> list[Breach]:
        """Promises that cannot all be kept, found before anything is designed."""
        return [*self._budget_conflicts(), *self._space_conflicts(), *self._mount_conflicts()]

    def _budget_conflicts(self) -> list[Breach]:
        out = []
        for budget, unit in (("mass", "kg"), ("current", "A"), ("motors", "")):
            given = {n: getattr(s, budget) for n, s in self.subsystems.items()}
            missing = [n for n, v in given.items() if v is None]
            limit = getattr(self.limits, budget)
            total = sum(v for v in given.values() if v is not None)
            amount = f"{total:g} {unit}".strip()
            most = f"{limit:g} {unit}".strip() if limit is not None else ""
            if limit is None:
                out.append(
                    Breach(
                        "contract",
                        f"no {budget} limit is given for the robot, so nobody knows whether {amount} is ok",
                        f"add {budget} under limits",
                        known=False,
                    )
                )
            elif total > limit + 1e-9:
                out.append(
                    Breach(
                        "contract",
                        f"the {budget} budgets add up to {amount}, above the robot's {most}",
                        f"cut {total - limit:g} {unit}".strip() + " from the subsystems",
                        measured=total,
                        limit=limit,
                        unit=unit,
                    )
                )
            if missing:
                out.append(
                    Breach(
                        "contract",
                        f"no {budget} budget for {', '.join(missing)}, so the total of {amount} is too low",
                        f"give each of them a {budget} budget",
                        known=False,
                    )
                )
        owners: dict[int, list[str]] = {}
        for name, s in self.subsystems.items():
            for i in s.can_ids or ():
                owners.setdefault(i, []).append(name)
        for i, names in sorted(owners.items()):
            if len(names) > 1:
                out.append(
                    Breach(
                        "contract",
                        f"CAN id {i} is given to {' and '.join(names)}",
                        "give each device its own id. Reuse one only for a different kind of device or bus",
                    )
                )
        return out

    def _space_conflicts(self) -> list[Breach]:
        out = []
        for a, b in combinations(self.subsystems.values(), 2):
            if b.name in a.shares_space_with or a.name in b.shares_space_with:
                continue
            shared = [
                (size, one, two)
                for one in a.space
                for two in b.space
                if (one.always or two.always or set(one.poses) & set(two.poses))
                and (size := one.shared_with(two))
            ]
            if shared:
                size = max((s for s, _, _ in shared), key=math.prod)
                out.append(
                    Breach(
                        "contract",
                        f"{a.name} and {b.name} are both given the same space, {_size(size)}",
                        "shrink one of the boxes, or list one under the other's shares_space_with",
                    )
                )
        for name, zone in self.keep_out.items():
            for s in self.subsystems.values():
                if s.name in zone.allow:
                    continue
                for box in s.space:
                    size = box.shared_with(zone)
                    if size and math.prod(size) > 0.999 * math.prod(np.subtract(box.high, box.low)):
                        out.append(
                            Breach(
                                "contract",
                                f"keep-out {name} ({zone.why}) covers a whole box of {s.name}, {_size(size)}",
                                f"move one of them, or add {s.name} to allow",
                            )
                        )
                for m in self.mounts_of(s.name):
                    if all(a < v < b for a, v, b in zip(zone.low, m.at, zone.high, strict=True)):
                        out.append(
                            Breach(
                                "contract",
                                f"mount {m.name} is inside keep-out {name} ({zone.why}), where {s.name} may "
                                "not put a part",
                                f"move one of them, or add {s.name} to allow",
                                at=m.at,
                            )
                        )
        return out

    def _mount_conflicts(self) -> list[Breach]:
        out = []
        for m in self.mounts.values():
            for name in (m.host, m.guest):
                away = min(float(b.outside(np.array([m.at]))[0]) for b in self.subsystem(name).space)
                if away > 1.0:
                    out.append(
                        Breach(
                            "contract",
                            f"mount {m.name} is {away:.1f} mm outside the space of {name}",
                            f"move the mount, or enlarge the space of {name}",
                            measured=away,
                            limit=0.0,
                            unit="mm",
                            at=m.at,
                        )
                    )
        for a, b in combinations(self.mounts.values(), 2):
            if a.host == b.host and math.dist(a.at, b.at) < 1.0:
                out.append(
                    Breach(
                        "contract", f"mounts {a.name} and {b.name} are in the same place on {a.host}", at=a.at
                    )
                )
        return out

    # A design against the contract ------------------------------------------------------------------

    def check(self, name: str, assembly: Assembly, *, at: Frame | None = None) -> list[Breach]:
        """How one built subsystem breaks its contract, on its own, before the robot exists.

        ``at`` is where the subsystem's origin sits in the robot. Leave it out when the subsystem was
        designed in robot coordinates, which is the simplest way to work.
        """
        base = at or Frame.identity()
        poses = _poses(assembly)
        placed = {pose: _parts(assembly, values, base) for pose, values in poses.items()}
        return self._check(name, assembly, base, placed, _on_the_way(assembly, poses, base))

    def check_robot(self, robot: Assembly) -> list[Breach]:
        """How the subsystems of a finished robot break the contract.

        Each subsystem must be a direct child of the robot, with the name it has in the contract.
        """
        poses = _poses(robot)
        everything = {pose: _parts(robot, values, Frame.identity()) for pose, values in poses.items()}
        ways = _on_the_way(robot, poses, Frame.identity())
        out: list[Breach] = []
        for name in self.subsystems:
            node = robot.nodes.get(name)
            if node is None or not isinstance(node.item, Assembly):
                out.append(
                    Breach(
                        name,
                        f"{robot.name} has no subassembly named {name!r}, so its contract was not checked",
                        f"add it with robot.add(..., {name!r})",
                        known=False,
                    )
                )
                continue
            mine = {
                pose: [p for p in parts if p.path.startswith(f"{name}/")]
                for pose, parts in everything.items()
            }
            way = [replace(w, parts=[p for p in w.parts if p.path.startswith(f"{name}/")]) for w in ways]
            out += self._check(name, node.item, robot.locate(node), mine, way)
        real = [n for n, node in robot.nodes.items() if not getattr(node.item, "is_hardware", False)]
        if strangers := [n for n in real if n not in self.subsystems]:
            out.append(
                Breach(
                    "contract",
                    f"these are in the robot but in no contract: {', '.join(strangers)}",
                    "add them to a subsystem, or give them a contract of their own",
                    known=False,
                )
            )
        return out

    def _check(
        self,
        name: str,
        assembly: Assembly,
        base: Frame,
        placed: Mapping[str, Sequence[Placed]],
        ways: Sequence[_Way],
    ) -> list[Breach]:
        terms = self.subsystem(name)
        out: list[Breach] = []
        for m in self.mounts_of(name):
            out += _check_mount(m, name, assembly, base)
        parts = [p for p in next(iter(placed.values())) if p.part.origin is not Origin.REFERENCE]
        out += _check_mass(terms, parts)
        out += _check_electrical(terms, parts)
        still = self._check_space(terms, placed)
        return [*out, *still.values(), *self._check_ways(terms, ways, still)]

    def _check_space(self, terms: Subsystem, placed: Mapping[str, Sequence[Placed]]) -> _Worst:
        """What is outside in the named poses, by "space" or the name of the keep-out, and then by part."""
        worst: _Worst = {}
        blind: dict[str, str] = {}
        for pose, parts in placed.items():
            allowed = terms.space_at(pose)
            if not allowed:
                worst["", pose] = Breach(
                    terms.name,
                    f"no space is given for pose {pose!r}, so it was not checked",
                    f"add a box with poses: [{pose}], or one with no poses",
                    known=False,
                    pose=pose,
                )
                continue
            for p in parts:
                if p.part.origin is Origin.REFERENCE:
                    continue
                try:
                    shape = _shape(p)
                except Exception as problem:  # the shape itself is reported by geometry.solids
                    blind[p.path] = str(problem)
                    continue
                out, where = _sticks_out(shape, allowed)
                if out > FRAME_TOLERANCE:
                    _keep_worst(
                        worst,
                        ("space", p.path),
                        Breach(
                            terms.name,
                            f"{p.path} sticks {out:.1f} mm out of its subsystem's space at pose {pose}",
                            "move or shrink it, or agree on a larger space with the other owners",
                            parts=(p.path,),
                            measured=out,
                            limit=0.0,
                            unit="mm",
                            at=where,
                            pose=pose,
                        ),
                    )
                for zone_name, zone in self.keep_out.items():
                    if terms.name in zone.allow:
                        continue
                    deep, where = _reaches_into(shape, zone)
                    if deep > FRAME_TOLERANCE:
                        _keep_worst(
                            worst,
                            (zone_name, p.path),
                            Breach(
                                terms.name,
                                f"{p.path} is {deep:.1f} mm inside keep-out {zone_name} ({zone.why}) "
                                f"at pose {pose}",
                                "move it out of the way",
                                parts=(p.path,),
                                measured=deep,
                                limit=0.0,
                                unit="mm",
                                at=where,
                                pose=pose,
                            ),
                        )
        if blind:
            worst["", "blind"] = Breach(
                terms.name,
                f"{len(blind)} parts have no usable shape, so their space was not checked: "
                f"{', '.join(list(blind)[:4])} ({next(iter(blind.values()))})",
                known=False,
                parts=tuple(blind),
            )
        return worst

    def _outside(self, terms: Subsystem, p: Placed) -> dict[str, tuple[float, Vec3 | None]]:
        """How far a part is out of the subsystem's space, under "", and in each keep-out, under its name."""
        if p.part.origin is Origin.REFERENCE:
            return {}
        try:
            shape = _shape(p)
        except Exception:  # _check_space has reported it
            return {}
        zones = {n: _reaches_into(shape, z) for n, z in self.keep_out.items() if terms.name not in z.allow}
        return {"": _sticks_out(shape, terms.space), **zones}

    def _check_ways(self, terms: Subsystem, ways: Sequence[_Way], still: _Worst) -> list[Breach]:
        """What leaves the subsystem's space, or enters a keep-out, on its way between two poses.

        ``still`` is what was found in the named poses. A part that is no further out on the way is left out.
        """
        worst: dict[str, dict[str, tuple[float, Vec3 | None, _Way, bool]]] = {}  # by zone, then by part
        for way in ways:
            for p in way.parts:
                forced = len(way.joints & set(p.moves_with)) < 2  # one joint cannot go another way
                for zone, (far, where) in self._outside(terms, p).items():
                    mine = worst.setdefault(zone, {})
                    told = still.get((zone or "space", p.path))
                    known = ((told and told.measured) or 0.0) + FRAME_TOLERANCE
                    if far > (mine[p.path][0] if p.path in mine else known):
                        mine[p.path] = far, where, way, forced
        out = []
        for zone, parts in worst.items():
            if not parts:
                continue
            path, (far, where, way, forced) = max(parts.items(), key=lambda item: item[1][0])
            more = f", and {len(parts) - 1} more parts do so too" if len(parts) > 1 else ""
            agreed = bool(zone) or any(s.always for s in terms.space)
            if zone:
                text = f"{path} gets {far:.1f} mm into keep-out {zone} ({self.keep_out[zone].why})"
                fix = "move it out of the way, or let the mechanism stop before it gets there"
            elif agreed:
                text = f"{path} sticks {far:.1f} mm out of its subsystem's space"
                fix = "turn it in, or agree on a larger space with the other owners"
            else:
                text = f"{path} sticks {far:.1f} mm out of every box, and no box is for the way"
                fix = f"agree on a box for the way with the other owners, and write it with poses: [{MOVING}]"
            if not forced:
                more += ". That is so when its joints move together"
                fix += ". If they move one after another, configure() a pose at each corner of the way"
            out.append(
                Breach(
                    terms.name, f"between poses {way.start} and {way.end}, at {way.at}, {text}{more}", fix,
                    known=agreed and forced, parts=(path, *(p for p in parts if p != path)),
                    measured=far, limit=0.0, unit="mm", at=where,
                )
            )  # fmt: skip
        return out


@dataclass(frozen=True, slots=True)
class _Way:
    """One place on the way between two named poses, with the parts that move there."""

    start: str
    end: str
    at: str
    joints: frozenset[str]
    parts: Sequence[Placed]


def _on_the_way(assembly: Assembly, poses: Mapping[str, Mapping[str, float]], base: Frame) -> list[_Way]:
    """Places between every two poses that are neighbours. All joints are taken to move together."""
    joints = {name: j for name, j in assembly.joints().items() if j.follows is None}
    where = {pose: np.array([values[name] for name in joints]) for pose, values in poses.items()}
    out = []
    for (start, a), (end, b) in combinations(where.items(), 2):
        path = b - a
        if not path.any() or any(_is_between(c, a, path) for c in where.values()):
            continue
        steps = max(math.ceil(abs(d) / MOVE_STEP[j.kind]) for d, j in zip(path, joints.values(), strict=True))
        turning = [n for n, d in zip(joints, path, strict=True) if d]
        for k in range(1, steps):
            values = dict(zip(joints, (a + path * k / steps).tolist(), strict=True))
            at = ", ".join(f"{n}={values[n]:.0f}" for n in turning)
            moving = [p for p in assembly.parts(values, at=base) if p.moves_with]
            out.append(_Way(start, end, at, frozenset(turning), moving))
    return out


def _is_between(c: NDArray[np.float64], a: NDArray[np.float64], path: NDArray[np.float64]) -> bool:
    """Whether a pose lies on the straight way that starts at ``a``."""
    t = float((c - a) @ path / (path @ path))
    return 0 < t < 1 and bool(np.allclose(c, a + t * path, atol=1e-6))


def _keep_worst(store: _Worst, key: tuple[str, str], new: Breach) -> None:
    old = store.get(key)
    if old is None or (new.measured or 0) > (old.measured or 0):
        store[key] = new


def _pick(table: Mapping[str, Any], name: str, what: str) -> Any:
    if name not in table:
        raise KeyError(f"the contract has no {what} {name!r}; it has: {', '.join(table) or 'none'}")
    return table[name]


def _size(size: Vec3) -> str:
    return f"{size[0]:.0f} x {size[1]:.0f} x {size[2]:.0f} mm"


def _poses(assembly: Assembly) -> dict[str, dict[str, float]]:
    """The named poses, and home unless one of them is the same as home."""
    named = {name: assembly.pose(name) for name in assembly.configurations}
    home = assembly.pose()
    return named if home in named.values() else {"home": home, **named}


def _parts(assembly: Assembly, pose: Mapping[str, float], base: Frame) -> list[Placed]:
    joints = assembly.joints()
    return assembly.parts({k: v for k, v in pose.items() if joints[k].follows is None}, at=base)


def _check_mount(m: Mount, name: str, assembly: Assembly, base: Frame) -> list[Breach]:
    if m.name not in assembly.exposed:
        known = ", ".join(sorted(assembly.exposed)) or "nothing"
        return [
            Breach(
                name,
                f"does not expose the mount {m.name!r}; it exposes {known}",
                f"{assembly.name}.expose({m.name!r}, node['interface name'])",
            )
        ]
    found = assembly.interface(m.name)
    mine, want = Interface(m.name, base @ found.frame, found.spec), m.interface
    host = name == m.host
    if m.holes and isinstance(mine.spec, Face):
        try:
            drilled = _drilled_pattern(m, assembly, mine, base)
        except MissingDataError as problem:
            return [
                Breach(
                    name,
                    f"the holes of mount {m.name} were not checked: {problem}",
                    "give the part's class an other_hand() method, or write the other hand as its own part",
                    known=False,
                    at=mine.frame.origin,
                )
            ]
        if drilled:
            mine = Interface(m.name, mine.frame, drilled)
    kind = type(want.spec).__name__
    if m.is_axial:
        needed = kind if host else {"Shaft": "Bore", "Bore": "Shaft"}[kind]
        ok_type = type(mine.spec).__name__ == needed
    else:
        needed = kind
        ok_type = type(mine.spec).__name__ == kind or (kind == "Face" and isinstance(mine.spec, HolePattern))
    if not ok_type:
        return [
            Breach(
                name,
                f"mount {m.name} must be a {needed}, but what is exposed is a {type(mine.spec).__name__}",
                "drill the holes, or expose the part that has them"
                if m.holes and isinstance(mine.spec, Face)
                else "expose the right interface of the part that meets the mount",
            )
        ]
    out = _check_mount_frame(m, name, mine, host)
    if isinstance(mine.spec, HolePattern) and isinstance(want.spec, HolePattern):
        return out + _check_mount_holes(m, name, mine, mine.spec)
    if isinstance(mine.spec, (Shaft, Bore)) and isinstance(want.spec, (Shaft, Bore)):
        out += _check_mount_size(m, name, mine, mine.spec, want.spec, host)
        if not host and not out:
            out += _check_mount_length(m, name, mine.frame, mine.spec.length, want.spec.length)
    return out


def _check_mount_size(
    m: Mount, name: str, mine: Interface, own: Shaft | Bore, agreed: Shaft | Bore, host: bool
) -> list[Breach]:
    if not host:
        fit = check_fit(mine, m.interface)
        if fit.ok:
            return []
        return [Breach(name, f"mount {m.name}: {fit.reason}", "use a size that fits the contract")]
    same = own.profile is agreed.profile and own.standard == agreed.standard
    if same and abs(own.size - agreed.size) <= 0.05 and own.length >= agreed.length - FRAME_TOLERANCE:
        return []
    return [
        Breach(
            name,
            f"mount {m.name} should be {agreed.profile} {agreed.size:.2f} mm, {agreed.length:.1f} mm long; "
            f"it is {own.profile} {own.size:.2f} mm, {own.length:.1f} mm long",
            "use the size in the contract",
        )
    ]


def _check_mount_length(m: Mount, name: str, frame: Frame, length: float, agreed: float) -> list[Breach]:
    """Whether a bore and shaft on one line really meet. ``length`` is the guest's own."""
    way = sum(a * b for a, b in zip(m.frame.z_axis, frame.z_axis, strict=True))
    start = m.frame.inverse().point(frame.origin)[2]
    low, high = sorted((start, start + math.copysign(length, way)))
    held, most = min(high, agreed) - max(low, 0.0), min(length, agreed)
    if held >= most - FRAME_TOLERANCE:
        return []
    meets = held > FRAME_TOLERANCE
    what = f"only {held:.1f} mm of" if meets else "no part of"
    return [
        Breach(
            name,
            f"{what} its {length:.1f} mm is on mount {m.name}, which is {agreed:.1f} mm long; "
            f"it goes from {low:.1f} to {high:.1f} mm along the mount",
            f"move it along the axis to between 0 and {agreed:.1f} mm, or agree on a longer mount",
            minor=meets,
            measured=max(held, 0.0),
            limit=most,
            unit="mm",
            at=frame.origin,
        )
    ]


def _drilled_pattern(m: Mount, assembly: Assembly, mine: Interface, base: Frame) -> HolePattern | None:
    """The holes drilled through an exposed face of a made part, seen from that face.

    A part may have other holes in the same face, so only the nearest one to each agreed hole is used.
    """
    from frccad.core.features import made

    ref, path = assembly.exposed[m.name], ""
    while isinstance(ref.node.item, Assembly):
        path += f"{ref.node.name}/"
        ref = ref.node.item.exposed[ref.name]
    path += ref.node.name
    part = made(ref.node.item)  # a mirrored part has its holes on the other side
    if part is None or m.holes is None:
        return None
    at = next(p.frame for p in assembly.parts() if p.path == path)
    seen = mine.frame.inverse() @ base @ at
    faces, open_here = part.faces(), []
    for h in part.holes:
        hole = seen @ faces[h.face].shifted(h.x, h.y)
        x, y, z = hole.origin
        square = abs(hole.z_axis[2]) > 0.9999
        if square and (h.through == "all" or (abs(z) <= FRAME_TOLERANCE and hole.z_axis[2] > 0)):
            open_here.append((x, y, h.hole))
    if not open_here:
        return None
    chosen: list[tuple[float, float, Hole]] = []
    for point in m.holes.points:
        px, py, _ = mine.frame.inverse().point(m.frame.point((point[0], point[1], 0)))
        left = [h for h in open_here if h not in chosen]
        if left:
            chosen.append(min(left, key=lambda h: math.dist((px, py), h[:2])))
    odd = next((h for _, _, h in chosen if _screw_for(h) != m.holes.screw), chosen[0][2])
    return HolePattern(tuple((x, y) for x, y, _ in chosen), odd)


def _check_mount_frame(m: Mount, name: str, mine: Interface, host: bool) -> list[Breach]:
    want = m.frame if host or m.is_axial else m.frame.flipped()
    offset, tilt = want.axis_offset(mine.frame)
    facing = sum(a * b for a, b in zip(want.z_axis, mine.frame.z_axis, strict=True))
    if m.is_axial and not host:
        miss = max(offset, mine.frame.axis_offset(want)[0])  # it may sit anywhere along the line
    elif m.holes:
        along = np.array(mine.frame.origin) - np.array(want.origin)
        miss = abs(float(along @ np.array(want.z_axis)))  # sideways is measured hole by hole
    else:
        miss = want.distance_to(mine.frame)
    if facing < 0 and not (m.is_axial and not host):
        return [
            Breach(
                name,
                f"mount {m.name} faces the wrong way",
                "Z must point out of the part" if host else f"Z must point at {m.host}, out of your own part",
                at=mine.frame.origin,
            )
        ]
    if tilt > ANGLE_TOLERANCE:
        return [
            Breach(
                name,
                f"mount {m.name} is tilted by {tilt:.2f} degrees",
                "square it up",
                measured=tilt,
                limit=ANGLE_TOLERANCE,
                unit="deg",
                at=mine.frame.origin,
            )
        ]
    if miss > FRAME_TOLERANCE:
        x, y, z = mine.frame.origin
        return [
            Breach(
                name,
                f"mount {m.name} is {miss:.2f} mm from its place; it is at ({x:.2f}, {y:.2f}, {z:.2f}) "
                f"and should be at ({', '.join(f'{v:.2f}' for v in m.at)})",
                f"place the part with contract.mount({m.name!r}).{'place_own' if host else 'place'}(...)",
                measured=miss,
                limit=FRAME_TOLERANCE,
                unit="mm",
                at=mine.frame.origin,
            )
        ]
    return []


def _screw_for(hole: Hole) -> str | None:
    """The screw that a hole takes: straight in, through it, or into a rivet nut that sits in it."""
    return hole.thread or hole.screw or hole.for_fastener


def _check_mount_holes(m: Mount, name: str, mine: Interface, spec: HolePattern) -> list[Breach]:
    from scipy.optimize import linear_sum_assignment

    assert m.holes is not None
    out = []
    want = np.array([m.frame.point((x, y, 0)) for x, y in m.holes.points])
    have = np.array([mine.frame.point((x, y, 0)) for x, y in spec.points])
    if len(have) < len(want):
        return [
            Breach(
                name,
                f"mount {m.name} needs {len(want)} holes, but the part has {len(have)}",
                "add the missing holes",
                measured=len(have),
                limit=len(want),
                at=mine.frame.origin,
            )
        ]
    z = np.array(m.frame.z_axis)
    gaps = want[:, None, :] - have[None, :, :]
    flat = np.linalg.norm(gaps - (gaps @ z)[..., None] * z, axis=2)
    rows, columns = linear_sum_assignment(flat**2)
    miss = float(flat[rows, columns].max())
    if miss > FRAME_TOLERANCE:
        out.append(
            Breach(
                name,
                f"the holes of mount {m.name} are up to {miss:.2f} mm from their agreed places",
                "check the part's turn, and that its pattern is not mirrored",
                measured=miss,
                limit=FRAME_TOLERANCE,
                unit="mm",
                at=mine.frame.origin,
            )
        )
    if m.holes.screw:
        named = _screw_for(spec.hole)
        if named is None:
            out.append(
                Breach(
                    name,
                    f"the holes of mount {m.name} do not say which screw they are for",
                    f"set thread={m.holes.screw!r} or for_fastener={m.holes.screw!r} on the Hole",
                    known=False,
                )
            )
        elif named != m.holes.screw:
            out.append(
                Breach(
                    name,
                    f"mount {m.name} is agreed for {m.holes.screw} screws, not {named}",
                    "use the screw in the contract",
                )
            )
    elif m.holes.diameter and abs(spec.hole.diameter - m.holes.diameter) > 0.1:
        out.append(
            Breach(
                name,
                f"mount {m.name} needs {m.holes.diameter:.2f} mm holes, not {spec.hole.diameter:.2f}",
                "use the diameter in the contract",
                measured=spec.hole.diameter,
                limit=m.holes.diameter,
                unit="mm",
            )
        )
    return out


def _check_mass(terms: Subsystem, parts: Sequence[Placed]) -> list[Breach]:
    known, unknown = 0.0, []
    for p in parts:
        try:
            value = p.part.mass_properties().mass.value
        except Exception:  # a part with no shape has no mass; geometry.solids says why
            value = None
        if value is None:
            unknown.append(p.path)
        else:
            known += value
    out = []
    if terms.mass is None:
        out.append(
            Breach(
                terms.name,
                f"weighs {known:.2f} kg, but has no mass budget",
                "add mass to its contract",
                known=False,
            )
        )
    elif known > terms.mass:
        out.append(
            Breach(
                terms.name,
                f"weighs {known:.2f} kg, above its budget of {terms.mass:.2f} kg",
                "remove weight, or agree on a larger budget",
                measured=known,
                limit=terms.mass,
                unit="kg",
            )
        )
    if unknown:
        out.append(
            Breach(
                terms.name,
                f"{len(unknown)} parts have no known mass, so the real weight is above {known:.2f} kg: "
                f"{', '.join(unknown[:4])}{' and more' if len(unknown) > 4 else ''}",
                "add their mass to the catalog, or weigh them",
                known=False,
                parts=tuple(unknown),
            )
        )
    return out


def _needs_can_id(p: Placed) -> bool:
    """Motor controllers, encoders and sensors do. The power hub and pneumatic hub keep their usual id."""
    from frccad.catalog.registry import component

    if not p.part.catalog_id:
        return False
    found = component(p.part.catalog_id)
    return found.flag("uses_can") and found.value("can_id_default").value != 1


def _check_electrical(terms: Subsystem, parts: Sequence[Placed]) -> list[Breach]:
    from frccad.catalog.registry import catalog

    def of(category: str) -> list[Placed]:
        table = catalog()
        return [p for p in parts if (c := table.get(p.part.catalog_id or "")) and c.category == category]

    out = []
    motors = of("motor")
    on_bus = [p for p in parts if _needs_can_id(p)]
    if terms.motors is None and motors:
        out.append(Breach(terms.name, f"has {len(motors)} motors, but no motor budget", known=False))
    elif terms.motors is not None and len(motors) > terms.motors:
        out.append(
            Breach(
                terms.name,
                f"has {len(motors)} motors, above its budget of {terms.motors}",
                "remove a motor, or agree on a larger budget",
                parts=tuple(p.path for p in motors),
                measured=len(motors),
                limit=terms.motors,
            )
        )
    if on_bus and terms.can_ids is None:
        out.append(
            Breach(terms.name, f"has {len(on_bus)} devices that need a CAN id, but no can_ids", known=False)
        )
    elif terms.can_ids is not None and len(on_bus) > len(terms.can_ids):
        out.append(
            Breach(
                terms.name,
                f"has {len(on_bus)} devices that need a CAN id, and {len(terms.can_ids)} ids",
                "agree on more ids; encoders and sensors on the CAN bus need them too",
                measured=len(on_bus),
                limit=len(terms.can_ids),
            )
        )
    if motors:
        limits = [
            getattr(p.part.base if isinstance(p.part, Mirrored) else p.part, "current_limit_a", None)
            for p in motors
        ]
        silent = [p.path for p, a in zip(motors, limits, strict=True) if a is None]
        total = float(sum(a for a in limits if a is not None))
        if terms.current is not None and total > terms.current:
            out.append(
                Breach(
                    terms.name,
                    f"motor current limits add up to {total:g} A, above its {terms.current:g} A",
                    "lower the current limits, or agree on a larger budget",
                    measured=total,
                    limit=terms.current,
                    unit="A",
                )
            )
        if silent or terms.current is None:
            why = (
                f"no current limit is recorded for {', '.join(silent[:4])}" if silent else "it has no budget"
            )
            out.append(
                Breach(
                    terms.name,
                    f"current was not fully checked, because {why}",
                    "record current_limit_a on each motor, and current in the contract",
                    known=False,
                    parts=tuple(silent),
                )
            )
    return out


# Shapes in boxes --------------------------------------------------------------------------------------------


def _shape(p: Placed) -> tuple[Any, NDArray[np.float64]]:
    """The part's mesh in robot coordinates: as a solid (None when it has gaps) and as points."""
    import manifold3d

    from frccad.core import geometry

    m = geometry.mesh(p.part, LOD.MECHANICAL, 0.05)
    points = p.frame.points(m.vertices)
    data = manifold3d.Mesh64(points, m.faces.astype(np.uint64)).merge(1e-4)
    try:
        return manifold3d.Manifold(data), points
    except manifold3d.ManifoldError:
        return None, points


def _box_solid(box: Box) -> Any:
    import manifold3d

    size = [b - a for a, b in zip(box.low, box.high, strict=True)]
    return manifold3d.Manifold.cube((size[0], size[1], size[2])).translate(box.low)


def _sticks_out(shape: tuple[Any, NDArray[np.float64]], allowed: Sequence[Box]) -> tuple[float, Vec3 | None]:
    """How far a part reaches outside the joined boxes, and where."""
    solid, points = shape
    if solid is not None:
        low, high = points.min(axis=0), points.max(axis=0)
        if any((low >= b.low).all() and (high <= b.high).all() for b in allowed):
            return 0.0, None
        rest = solid
        for b in allowed:
            rest = rest - _box_solid(b)
        if rest.is_empty():
            return 0.0, None
        points = np.asarray(rest.to_mesh64().vert_properties)[:, :3]
    away = np.min([b.outside(points) for b in allowed], axis=0)
    k = int(np.argmax(away))
    return float(away[k]), (float(points[k][0]), float(points[k][1]), float(points[k][2]))


def _reaches_into(shape: tuple[Any, NDArray[np.float64]], zone: Box) -> tuple[float, Vec3 | None]:
    """How far a part reaches into a box: the smallest side of the space it takes up there, and where."""
    solid, points = shape
    if solid is None:
        inside = points[zone.outside(points) == 0]
        if not len(inside):
            return 0.0, None
        low, high = inside.min(axis=0), inside.max(axis=0)
    else:
        low, high = points.min(axis=0), points.max(axis=0)
        if (low >= zone.high).any() or (high <= zone.low).any():
            return 0.0, None
        both = solid ^ _box_solid(zone)
        if both.is_empty():
            return 0.0, None
        bounds = both.bounding_box()
        low, high = np.array(bounds[:3]), np.array(bounds[3:])
    middle = (low + high) / 2
    return float((high - low).min()), (float(middle[0]), float(middle[1]), float(middle[2]))


# Files ------------------------------------------------------------------------------------------------------


def parse_contract(text: str, name: str = "contract") -> Contract:
    """Read a contract from YAML text."""
    try:
        return Contract.model_validate(yaml.safe_load(text))
    except yaml.YAMLError as problem:
        raise ContractError(f"{name} is not valid YAML: {problem}") from problem
    except ValidationError as problem:
        lines = [f"  {' > '.join(map(str, e['loc'])) or name}: {e['msg']}" for e in problem.errors()]
        raise ContractError(f"{name} has {len(lines)} problem(s):\n" + "\n".join(lines)) from None


def load_contract(path: str | Path) -> Contract:
    """Read a contract file."""
    path = Path(path)
    return parse_contract(path.read_text("utf-8"), path.name)
