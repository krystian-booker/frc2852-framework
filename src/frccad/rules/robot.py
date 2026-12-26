"""What the rules need to know about a robot, read from its assembly.

The rules care about jobs, not part names, so give parts their job with a tag when you add them::

    robot.add(foam, "front_foam", tags={"bumper_padding"})
    robot.add(drive_motor, tags={"propulsion"})
    robot.configure("starting", pivot=0)
    robot.configure("extended", pivot=95)

``TAGS`` lists every tag. Batteries, motors and fasteners are recognised from the catalog.
"""

from __future__ import annotations

import math
from collections.abc import Callable, Iterable, Mapping, Sequence
from dataclasses import dataclass, field
from functools import cached_property
from itertools import product
from typing import TYPE_CHECKING

import numpy as np

from frccad.catalog.registry import component
from frccad.core import geometry
from frccad.core.assembly import Assembly, Joint, Placed
from frccad.core.frames import Frame
from frccad.core.part import Origin, Part
from frccad.parts.bought import BoughtPart
from frccad.rules.package import Season
from frccad.rules.perimeter import Perimeter, Points, convex_outline
from frccad.units import to_inch
from frccad.values import MissingDataError, Sourced

if TYPE_CHECKING:
    from frccad.rules.bumpers import BumperMap

TAGS: dict[str, str] = {
    "bumper": "a hard part of a bumper that is not its backing, such as a bracket or a bolt",
    "bumper_padding": "bumper foam",
    "bumper_backing": "the plywood or plastic behind the foam",
    "bumper_cover": "the cloth over the foam",
    "battery": "the robot battery (any catalog battery counts without the tag)",
    "battery_lead": "the battery's half of the main connector, with its wire and lugs",
    "event_tag": "a location tag that the event supplies",
    "propulsion": "a motor that drives the robot across the carpet",
    "steering": "a motor that only turns a swerve module",
    "actuator": "a servo, linear actuator, fan or compressor, which a motor limit may or may not count",
    "protrusion": "a small bit such as a cable tie that may stick out of the perimeter a little",
}
FASTENERS = frozenset({"fastener", "nut", "washer", "insert"})
SAME_SIZE = 0.5  # mm: growth that comes from meshing round parts
FLOOR_ERROR = 3.0  # mm: how far the lowest point may be from z = 0
STARTING, HOME = "starting", "home"
_SAMPLES = 1500  # poses tried per moving body before refining


class CannotJudgeError(MissingDataError):
    """A rule cannot be decided for this robot. ``fix`` says what to add to the design."""

    def __init__(self, message: str, fix: str) -> None:
        super().__init__(message)
        self.args = (message,)
        self.fix = fix


@dataclass(frozen=True, slots=True, kw_only=True)
class Circuit:
    """One breaker or fuse on the power distribution device, and everything it feeds.

    ``feeds`` maps each device's part path to the paths of the motors it drives::

        Circuit(breaker_a=40, wire_awg=12, feeds={"drive/fl/spark": ["drive/fl/motor"]})
        Circuit(breaker_a=10, fuse=True, wire_awg=22, feeds={"electronics/camera": []})

    A motor with its controller inside is its own device: ``feeds={"shooter/motor": []}``. A sensor may take
    its power from the adapter board on such a motor. Then name the board, and give the wire before it::

        Circuit(breaker_a=40, wire_awg=12, adapter_board="WCP-1380", feeds={"motor": [], "encoder": []})
    """

    feeds: Mapping[str, Sequence[str]]
    breaker_a: float | None = None
    wire_awg: float | None = None
    fuse: bool = False  # breaker_a is then the rating of a fuse, which some seasons allow thinner wire for
    adapter_board: str | None = None  # part number of the motor power adapter board, if there is one


@dataclass(frozen=True, slots=True)
class Reach:
    """The furthest a moving body gets when its joints use their whole range."""

    parts: tuple[Placed, ...]
    out: float  # mm beyond the perimeter
    out_pose: dict[str, float]
    top: float  # highest z
    top_pose: dict[str, float]
    bottom: float
    bottom_pose: dict[str, float]
    sides: frozenset[int]  # every side it can reach over; -1 is past a corner
    crossing: dict[str, float] | None  # a pose where it is over more than one side at once
    joints: tuple[str, ...]  # the joints that were moved


def is_fastener(part: Part) -> bool:
    return part.catalog_id is not None and component(part.catalog_id).category in FASTENERS


def order_number(part: Part) -> str | None:
    return part.order_number if isinstance(part, BoughtPart) else None


@dataclass
class RobotView:
    """One robot, seen through one season's definitions."""

    assembly: Assembly
    season: Season
    poses: dict[str, dict[str, float]] = field(default_factory=dict)
    circuits: tuple[Circuit, ...] | None = None  # None means nobody described the wiring

    def __post_init__(self) -> None:
        if not self.poses:
            self.poses = {HOME: self.assembly.pose()}
            self.poses |= {name: self.assembly.pose(name) for name in self.assembly.configurations}
        base = self.poses.get(STARTING, self.poses.get(HOME, self.assembly.pose()))
        self.starting_pose = dict(base)
        self.parts = [
            p for p in self.assembly.parts(self._free(base)) if p.part.origin is not Origin.REFERENCE
        ]
        self.by_path = {p.path: p for p in self.parts}
        for p in self.parts:
            for tag in p.tags:
                if tag not in TAGS and tag.startswith("bumper"):
                    raise ValueError(
                        f"{p.path} has the unknown tag {tag!r}; bumper tags are: "
                        f"{', '.join(t for t in TAGS if t.startswith('bumper'))}"
                    )
        for circuit in self.circuits or ():
            for path in (*circuit.feeds, *(m for motors in circuit.feeds.values() for m in motors)):
                if path not in self.by_path:
                    raise KeyError(f"a circuit names {path!r}, which is not a part of {self.assembly.name}")

    # Poses ------------------------------------------------------------------------------------------

    def _free(self, pose: Mapping[str, float]) -> dict[str, float]:
        """A full pose without the joints that follow others, which may not be set directly."""
        joints = self.assembly.joints()
        return {k: v for k, v in pose.items() if joints[k].follows is None}

    @cached_property
    def starting_known(self) -> bool:
        """Whether the size at the start is known: a named pose, or nothing can get bigger than now."""
        return STARTING in self.poses or all(self._never_bigger(r) for r in self.reaches)

    def _never_bigger(self, reach: Reach) -> bool:
        """True for a wheel or a swerve module: it turns all the way round, inside the frame, no higher."""
        joints = self.assembly.joints()
        if not all(
            j.kind == "revolute" and j.upper - j.lower >= 360 for j in map(joints.get, reach.joints) if j
        ):
            return False
        now = max(float(points(p)[:, 2].max()) for p in reach.parts)
        return reach.out <= SAME_SIZE and reach.top - now <= SAME_SIZE

    def require_starting(self) -> None:
        if not self.starting_known:
            raise CannotJudgeError(
                "this robot has moving parts, but no configuration is named 'starting'",
                f"name it: {self.assembly.name}.configure('starting', ...) with the joint values "
                "before a match",
            )

    @cached_property
    def match_poses(self) -> dict[str, dict[str, float]]:
        """Every named configuration. All of them happen in a match, the starting one included."""
        named = {n: p for n, p in self.poses.items() if n != HOME}
        return named or {HOME: self.poses.get(HOME, self.starting_pose)}

    @cached_property
    def names_an_extended_pose(self) -> bool:
        return any(n != HOME and not n.startswith((STARTING, "driving")) for n in self.poses)

    def parts_at(self, pose: Mapping[str, float]) -> list[Placed]:
        return [p for p in self.assembly.parts(self._free(pose)) if p.part.origin is not Origin.REFERENCE]

    # Jobs -------------------------------------------------------------------------------------------

    @staticmethod
    def is_bumper(placed: Placed) -> bool:
        return any(t.startswith("bumper") for t in placed.tags)

    def tagged(self, tag: str) -> list[Placed]:
        return [p for p in self.parts if tag in p.tags]

    @cached_property
    def body(self) -> list[Placed]:
        """Everything except the bumpers."""
        return [p for p in self.parts if not self.is_bumper(p)]

    @cached_property
    def bumpers(self) -> list[Placed]:
        return [p for p in self.parts if self.is_bumper(p)]

    def of_category(self, *categories: str) -> list[Placed]:
        return [
            p for p in self.parts if p.part.catalog_id and component(p.part.catalog_id).category in categories
        ]

    @cached_property
    def batteries(self) -> list[Placed]:
        return [p for p in self.parts if "battery" in p.tags or p in self._catalog_batteries]

    @cached_property
    def _catalog_batteries(self) -> list[Placed]:
        return self.of_category("battery")

    @cached_property
    def motors(self) -> list[Placed]:
        return self.of_category("motor")

    # Geometry ---------------------------------------------------------------------------------------

    @cached_property
    def lowest(self) -> float:
        return min((float(points(p)[:, 2].min()) for p in self.parts), default=math.inf)

    def require_floor(self) -> None:
        """Heights only mean something when the wheels stand on z = 0."""
        if abs(self.lowest) > FLOOR_ERROR:
            where = "above" if self.lowest > 0 else "below"
            raise CannotJudgeError(
                "the robot does not stand on the floor: its lowest point is "
                f"{abs(to_inch(self.lowest)):.2f} in "
                f"{where} z = 0, so heights cannot be judged",
                "place the assembly so that the loaded wheels touch z = 0, or add the wheels",
            )

    @cached_property
    def zone(self) -> tuple[float, float]:
        """The bumper zone's bottom and top, in mm above the floor."""
        d = self.season.info.perimeter
        return self.season.limit(d.zone_bottom).value, self.season.limit(d.zone_top).value

    @cached_property
    def zone_at_inspection(self) -> tuple[float, float]:
        """The part of the zone that the inspection sheet insists on, which may be a little smaller."""
        d = self.season.info.perimeter
        return self.season.limit(d.zone_bottom).at_inspection, self.season.limit(d.zone_top).at_inspection

    @cached_property
    def bumper_map(self) -> BumperMap:
        """The bumper measurements, made once and shared by all bumper rules."""
        from frccad.rules.bumpers import BumperMap

        return BumperMap(self)

    @cached_property
    def minor_protrusion(self) -> float:
        return self.season.limit(self.season.info.perimeter.minor_protrusion).value

    @cached_property
    def perimeter(self) -> Perimeter:
        """The taut string round the fixed parts that pass through the bumper zone.

        Fasteners, and parts tagged ``protrusion``, are left out while they stick out by no more than the
        rule allows. Anything else counts, however thin, which is the safe side for a perimeter limit.
        """
        self.require_floor()
        solid: dict[str, Points] = {}
        small: dict[str, Points] = {}
        for p in self.body:
            if p.moves_with:
                continue
            xy = in_zone(p, self.zone[0] + 0.05, self.zone[1] - 0.05)  # touching the zone is not being in it
            if len(xy):
                group = small if is_fastener(p.part) or "protrusion" in p.tags else solid
                group[p.path] = xy
        if not solid:
            low, high = (to_inch(z) for z in self.zone)
            raise CannotJudgeError(
                f"no fixed part of the robot passes through the bumper zone ({low:g} to {high:g} in above "
                "the floor), so it has no robot perimeter",
                "put the frame rails at bumper height",
            )
        left_out: list[tuple[str, float]] = []
        while True:
            outline = Perimeter(convex_outline(np.vstack(list(solid.values()))), self.minor_protrusion)
            out = {path: float(outline.out(xy).max()) for path, xy in small.items()}
            too_big = [path for path, distance in out.items() if distance > self.minor_protrusion]
            if not too_big:
                left_out = [(path, distance) for path, distance in out.items() if distance > 0]
                break
            worst = max(too_big, key=out.__getitem__)
            solid[worst] = small.pop(worst)
        touching = [path for path, xy in solid.items() if outline.square_out(xy).max() > -0.1]
        return Perimeter(outline.corners, self.minor_protrusion, tuple(left_out), tuple(touching))

    def frame_of(self, path: str, pose: Mapping[str, float]) -> Frame:
        """Where one part sits, without placing the whole robot."""
        frame, assembly, prefix = Frame.identity(), self.assembly, ""
        names = path.split("/")
        for i, name in enumerate(names):
            node = assembly.nodes[name]
            frame = frame @ assembly.locate(node, pose, prefix)
            if i < len(names) - 1:
                assert isinstance(node.item, Assembly)
                assembly, prefix = node.item, f"{prefix}{name}/"
        return frame

    @cached_property
    def reaches(self) -> list[Reach]:
        """How far each moving body can get. Bodies move independently, so each is searched on its own."""
        groups: dict[tuple[str, ...], list[Placed]] = {}
        for p in self.body:
            if p.moves_with:
                groups.setdefault(p.moves_with, []).append(p)
        return [self._reach(chain, parts) for chain, parts in groups.items()]

    def _reach(self, chain: tuple[str, ...], parts: list[Placed]) -> Reach:
        joints = self.assembly.joints()
        leaders: list[str] = []
        for path in chain:
            while (follows := joints[path].follows) is not None:
                path = path[: len(path) - len(joints[path].name)] + follows  # noqa: PLW2901
            if path not in leaders:
                leaders.append(path)
        lead = parts[0]
        to_lead = lead.frame.inverse()
        cloud = hull_points(np.vstack([to_lead.points(points(p)) for p in parts]))
        free = self._free(self.starting_pose)

        def at(values: Sequence[float]) -> tuple[Points, dict[str, float]]:
            pose = self.assembly.pose({**free, **dict(zip(leaders, values, strict=True))})
            return self.frame_of(lead.path, pose).points(cloud), pose

        ranges = [_travel(name, joints[name]) for name in leaders]
        per_joint = max(2, int(_SAMPLES ** (1 / len(ranges))))
        grids = [np.linspace(r.low, r.high, min(per_joint, r.steps)) for r in ranges]
        best: dict[str, tuple[float, tuple[float, ...]]]
        best = dict.fromkeys(("out", "top", "bottom"), (-math.inf, ()))
        scores: dict[str, Callable[[Points], float]] = {
            "out": lambda xyz: float(self.perimeter.square_out(xyz[:, :2]).max()),
            "top": lambda xyz: float(xyz[:, 2].max()),
            "bottom": lambda xyz: float(-xyz[:, 2].min()),
        }
        sides: set[int] = set()
        crossing = None
        for values in product(*grids):
            xyz, pose = at(values)
            for name, score in scores.items():
                if (s := score(xyz)) > best[name][0]:
                    best[name] = (s, values)
            over = self.sides_over(xyz[:, :2])
            sides |= over
            if crossing is None and (len(over) > 1 or -1 in over):
                crossing = pose
        found = {}
        for name, score in scores.items():
            step = [(g[1] - g[0]) / 2 if len(g) > 1 else 0.0 for g in grids]
            values = _climb(lambda v, s=score: s(at(v)[0]), best[name][1], step, ranges)
            found[name] = at(values)
        out_xyz, out_pose = found["out"]
        return Reach(
            tuple(parts),
            float(self.perimeter.out(out_xyz[:, :2]).max()),
            out_pose,
            float(found["top"][0][:, 2].max()),
            found["top"][1],
            float(found["bottom"][0][:, 2].min()),
            found["bottom"][1],
            frozenset(sides),
            crossing,
            tuple(leaders),
        )

    def sides_over(self, xy: Points) -> set[int]:
        """The sides some points are beyond, ignoring minor protrusions. -1 means past a corner."""
        beyond = self.perimeter.out(xy) > self.minor_protrusion
        return (
            {int(i) for i in np.unique(self.perimeter.over(xy[beyond])) if i != -2} if beyond.any() else set()
        )


# Helpers --------------------------------------------------------------------------------------------


@dataclass(frozen=True, slots=True)
class _Range:
    low: float
    high: float
    steps: int


def turns_for_ever(joint: Joint) -> bool:
    """Whether a joint has no ends: no limits, or a full circle and no more. One of 400 degrees has ends."""
    span = joint.upper - joint.lower
    return joint.kind == "revolute" and (math.isinf(span) or abs(span - 360) < 1e-6)


def _travel(name: str, joint: Joint) -> _Range:
    span = joint.upper - joint.lower
    if turns_for_ever(joint):
        low = joint.lower if math.isfinite(joint.lower) else 0.0
        return _Range(low, low + 360.0, 121)
    if joint.kind == "revolute":
        return _Range(joint.lower, joint.upper, max(2, math.ceil(span / 3) + 1))
    if not math.isfinite(span):
        raise CannotJudgeError(
            f"joint {name} has no travel limits", "give the joint its lower and upper limit"
        )
    return _Range(joint.lower, joint.upper, 5)


def _climb(
    score: Callable[[Sequence[float]], float], start: Sequence[float], step: list[float], ranges: list[_Range]
) -> list[float]:
    """Refine a grid maximum by moving one joint at a time and halving the step."""
    here, value = list(start), score(start)
    for _ in range(12):
        moved = False
        for i, s in enumerate(step):
            for sign in (1, -1):
                trial = list(here)
                trial[i] = min(max(here[i] + sign * s, ranges[i].low), ranges[i].high)
                if trial[i] != here[i] and (t := score(trial)) > value + 1e-6:
                    here, value, moved = trial, t, True
        if not moved:
            step = [s / 2 for s in step]
    return here


_hulls: dict[str, Points] = {}


def hull_points(xyz: Points) -> Points:
    """Only the points on the convex hull. Every furthest and highest point is one of them."""
    from scipy.spatial import ConvexHull, QhullError

    try:
        return xyz[ConvexHull(xyz).vertices]
    except (QhullError, ValueError):
        return xyz


def points(placed: Placed) -> Points:
    """World positions of the outermost points of a part."""
    key = placed.part.key + placed.part.geometry_inputs()
    if key not in _hulls:
        _hulls[key] = hull_points(geometry.mesh(placed.part).vertices)
    return placed.frame.points(_hulls[key])


def in_zone(placed: Placed, bottom: float, top: float) -> Points:
    """(x, y) of the part's surface between two heights: enough points to give its true outline there."""
    mesh = geometry.mesh(placed.part)
    v = placed.frame.points(mesh.vertices)
    if v[:, 2].max() < bottom or v[:, 2].min() > top:
        return np.empty((0, 2))
    found = [v[(v[:, 2] >= bottom) & (v[:, 2] <= top)][:, :2]]
    edges = mesh.faces[:, [0, 1, 1, 2, 2, 0]].reshape(-1, 2)
    a, b = v[edges[:, 0]], v[edges[:, 1]]
    for z in (bottom, top):
        cut = (a[:, 2] - z) * (b[:, 2] - z) < 0
        t = (z - a[cut, 2]) / (b[cut, 2] - a[cut, 2])
        found.append(a[cut, :2] + t[:, None] * (b[cut, :2] - a[cut, :2]))
    return np.vstack(found)


def mass_of(part: Part) -> Sourced:
    """The part's mass, without building the shape of bought parts."""
    return part.mass() if isinstance(part, BoughtPart) else part.mass_properties().mass


def paths(parts: Iterable[Placed]) -> tuple[str, ...]:
    return tuple(p.path for p in parts)
