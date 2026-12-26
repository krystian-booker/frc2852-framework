"""A four-bar linkage: two bars that swing on the frame, and a coupler between their far ends.

    from frccad.core.assembly import Joint
    from frccad.generators.linkage import FourBar, bars, drive_linkage, linkage, plan_linkage_drive

    four = FourBar(rocker_pivot=(-6, 192), crank_pin=(98, -320), rocker_pin=(154, -183))
    print(four.text(0, 95))                                   # lengths, toggles and transmission angle

    crank = robot.add(bars(four.crank, over=215, name="Crank"), "crank")   # two plates; stock="1x2" for tube
    rocker = robot.add(bars(four.rocker, over=215, width=50, name="Rocker"), "rocker")
    made = linkage(robot, four, start=left["top"], end=right["bottom"], crank=crank, coupler=tray,
                   rocker=rocker, joint=Joint("lift", "revolute", 0, 95))
    masses, unknown = made.weigh(robot)
    drive_linkage(robot, made, plan_linkage_drive(four, masses, 0, 95, seconds=2, motor_at=(-75, -150)))

**Coordinates.** Points are measured from the crank's axis, in the x of the ``start`` face and the y that is
90 degrees ahead of it about the axis, which runs from ``start`` to ``end``. They describe the linkage as
drawn, with the crank's joint at zero. A positive angle turns right-handed about the axis. With ``start`` on
the robot's left and its x forward, x is forward, y is up and positive raises.

**Members.** Crank, coupler and rocker are each a subassembly with two side walls. :func:`bars` makes a plain
pair. For your own shape, call :func:`expose_corners`. The near corner is the one at the frame for crank and
rocker, and the one at the crank for the coupler.

**Axles.** At each corner a 1/2 in hex axle is screwed to the outer member through its tapped ends, and the
inner member has the bearings. The coupler goes between the bars. Give the frame faces that look at each
other and the bars go between them, on fixed axles. Give faces that look away from each other and the bars
go outside, on axles that turn in the frame's bearings.
"""

from __future__ import annotations

import cmath
import math
from collections.abc import Iterable, Sequence
from dataclasses import dataclass, replace
from functools import cached_property
from typing import Any, Literal

from frccad.calc.fasteners import is_polycarbonate
from frccad.core.assembly import Assembly, Joint, Node, Ref
from frccad.core.frames import Frame
from frccad.core.interfaces import HolePattern
from frccad.core.part import Part
from frccad.generators.drives import (
    along_shaft,
    crossing,
    drillable,
    flange_thickness,
    height_above,
    hex_spacer,
)
from frccad.generators.fastening import fasten, mount_and_fasten
from frccad.generators.pivots import (
    CHAIN_ROOM,
    PLAY,
    SPROCKET_GAP,
    TAP_DEPTH,
    Cam,
    Pivot,
    PivotDrive,
    plan_pivot_drive,
)
from frccad.generators.structure import brace
from frccad.parts.bearings import half_hex_bearing
from frccad.parts.fasteners import thread
from frccad.parts.stock import HexShaft, Plate, RectTube, TappedEnd
from frccad.units import STANDARD_GRAVITY, inch

Point = tuple[float, float]
Which = Literal["crank", "coupler", "rocker"]

BAR_GAP = 10.0  # mm between neighbouring members: a 10-32 head on a washer is about 6 mm high
# Degrees: the least angle between coupler and rocker for a linkage that has to push. A rule of thumb: the
# University of Arkansas text "Mechanical Design" gives 45, and others 40 to 50.
TRANSMISSION = 45.0
SAME = 0.05  # mm: joins in CAD are exact, so anything above rounding error is a mistake
OPPOSITE = {"top": "bottom", "bottom": "top", "left": "right", "right": "left"}
STEPS = 721


class LinkageError(ValueError):
    """The bars cannot be put together, or cannot reach a position. The message says what to change."""


# The loop -------------------------------------------------------------------------------------------------


@dataclass(frozen=True, slots=True)
class Mass:
    """Something heavy on one member, at (x, y) with the linkage as drawn."""

    kg: float
    x: float
    y: float
    on: Which = "coupler"


@dataclass(frozen=True, slots=True)
class Position:
    """The linkage with the crank turned.

    ``coupler`` and ``rocker`` are how far those have turned, from -180 to 180 degrees.
    """

    crank_pin: Point
    rocker_pin: Point
    coupler: float
    rocker: float
    transmission: float  # degrees between coupler and rocker, from 0 at a toggle to 90 at best


@dataclass(frozen=True)
class FourBar:
    """The four corners as drawn, in mm. The crank's axis is the origin."""

    rocker_pivot: Point
    crank_pin: Point
    rocker_pin: Point

    def __post_init__(self) -> None:
        if min(self.crank, self.coupler, self.rocker, self.ground) < 1:
            raise LinkageError("two corners of the linkage are in one place")
        if self._in_line(self._b, self._c):
            raise LinkageError(
                "the coupler and the rocker are in line as drawn, so the linkage could fold either way. "
                "Draw it in another position"
            )

    @classmethod
    def of_lengths(
        cls, *, rocker_pivot: Point, crank: float, coupler: float, rocker: float, crank_deg: float,
        crossed: bool = False,
    ) -> FourBar:  # fmt: skip
        """From the lengths of the bars and the crank's direction. ``crossed`` is the other shape that fits.

        The open one has the rocker's pin to the left of the line from the crank's pin to the rocker's pivot.
        """
        b = cmath.rect(crank, math.radians(crank_deg))
        c = _meet(b, coupler, complex(*rocker_pivot), rocker, 1 if not crossed else -1)
        if c is None:
            apart = abs(complex(*rocker_pivot) - b)
            raise LinkageError(
                f"these bars cannot be put together with the crank at {crank_deg:g} degrees: its pin is "
                f"{apart:.1f} mm from the rocker's pivot, and the coupler and rocker span "
                f"{abs(coupler - rocker):.1f} to {coupler + rocker:.1f} mm"
            )
        return cls(rocker_pivot, _pair(b), _pair(c))

    # Lengths

    @cached_property
    def _d(self) -> complex:
        return complex(*self.rocker_pivot)

    @cached_property
    def _b(self) -> complex:
        return complex(*self.crank_pin)

    @cached_property
    def _c(self) -> complex:
        return complex(*self.rocker_pin)

    @property
    def ground(self) -> float:
        return abs(self._d)

    @property
    def crank(self) -> float:
        return abs(self._b)

    @property
    def coupler(self) -> float:
        return abs(self._c - self._b)

    @property
    def rocker(self) -> float:
        return abs(self._c - self._d)

    # Positions

    def _in_line(self, b: complex, c: complex) -> bool:
        return abs(_cross(c - b, c - self._d)) < 1e-6 * self.coupler * self.rocker

    @cached_property
    def _side(self) -> int:
        """Which of the two ways the coupler and rocker fold. It cannot change without passing a toggle."""
        return 1 if _cross(self._d - self._b, self._c - self._b) > 0 else -1

    def _solve(self, turn: float) -> tuple[complex, complex]:
        b = self._b * cmath.rect(1, math.radians(turn))
        c = _meet(b, self.coupler, self._d, self.rocker, self._side)
        if c is None:
            low, high = self.limits
            raise LinkageError(
                f"the crank cannot turn to {turn:.1f} degrees: the coupler and the rocker come into line at "
                f"{low:.1f} and {high:.1f}, and it jams. Shorten the travel or lengthen one of those two"
            )
        return b, c

    def at(self, turn: float) -> Position:
        """Every corner with the crank ``turn`` degrees from where it is drawn."""
        b, c = self._solve(turn)
        between = abs(math.degrees(cmath.phase((b - c) / (self._d - c))))
        return Position(
            _pair(b), _pair(c), math.degrees(cmath.phase((c - b) / (self._c - self._b))),
            math.degrees(cmath.phase((c - self._d) / (self._c - self._d))), min(between, 180 - between),
        )  # fmt: skip

    def carried(self, point: Point, on: Which, turn: float) -> Point:
        """Where a point of one member goes. ``point`` is its place in the linkage as drawn."""
        p, now = complex(*point), self.at(turn)
        base, start, by = {
            "crank": (0j, 0j, turn),
            "coupler": (complex(*now.crank_pin), self._b, now.coupler),
            "rocker": (self._d, self._d, now.rocker),
        }[on]
        return _pair(base + (p - start) * cmath.rect(1, math.radians(by)))

    def rates(self, turn: float) -> tuple[float, float]:
        """How fast the coupler and the rocker turn, for each degree of the crank. Endless at a toggle."""
        b, c = self._solve(turn)
        if self._in_line(b, c):
            return math.inf, math.inf
        return (
            -_cross(b, c - self._d) / _cross(c - b, c - self._d),
            _cross(b, c - b) / _cross(c - self._d, c - b),
        )

    # Toggles

    @cached_property
    def limits(self) -> tuple[float, float]:
        """How far the crank can turn either way before the coupler and rocker come into line and it jams.

        Infinite for a crank that goes all the way round. These are the toggles that stop the crank.
        """
        a, d = self.crank, self.ground

        def opening(far: float) -> float:
            """Degrees between crank and ground when the crank's pin is ``far`` from the rocker's pivot."""
            return math.degrees(math.acos(min(1.0, max(-1.0, (a * a + d * d - far * far) / (2 * a * d)))))

        longest, shortest = self.coupler + self.rocker, abs(self.coupler - self.rocker)
        outer = opening(longest) if a + d >= longest - 1e-9 else None
        inner = opening(shortest) if abs(a - d) <= shortest + 1e-9 else None
        here = math.degrees(cmath.phase(self._b / self._d))

        def reach(at: float) -> float:
            """How far up the crank can go from ``at``, which is -180 to 180 degrees from the ground line."""
            if at < 0 and inner is not None:
                return -inner
            if outer is not None:
                return outer
            return math.inf if inner is None else 360 - inner

        return -reach(-here) - here, reach(here) - here

    @cached_property
    def dead_points(self) -> tuple[float, ...]:
        """Crank angles where the crank and the coupler are in line, so that the rocker stops and turns back.

        There the crank pushes hardest, and no load on the rocker can turn it. A load on the coupler can.
        """
        low, high = self.limits
        found = set()
        for far in (self.crank + self.coupler, self.crank - self.coupler):  # negative: folded back past zero
            for side in (1, -1):
                c = _meet(0j, abs(far), self._d, self.rocker, side) if abs(far) > 1e-6 else None
                if c is None:
                    continue
                b = c / far * self.crank
                if _cross(self._d - b, c - b) * self._side <= 0:
                    continue  # the linkage folded the other way
                turn = math.degrees(cmath.phase(b / self._b))
                found |= {
                    round(t, 6) for t in (turn - 360, turn, turn + 360) if low < t < high and abs(t) <= 360
                }
        return tuple(sorted(found))

    # Loads

    def _speed(self, mass: Mass, turn: float) -> complex:
        """How far a mass moves, in mm and as a direction, for each radian of the crank."""
        b, _ = self._solve(turn)
        coupler, rocker = self.rates(turn)
        p = complex(*self.carried((mass.x, mass.y), mass.on, turn))
        if mass.on == "crank":
            return 1j * p
        return 1j * (b + coupler * (p - b)) if mass.on == "coupler" else 1j * rocker * (p - self._d)

    def torque_nm(self, masses: Iterable[Mass], turn: float, up: Point = (0.0, 1.0)) -> float:
        """Torque on the crank that holds the masses still, from the work they do. Friction is left out."""
        way = complex(*up) / abs(complex(*up))
        rise = [(m.kg, (self._speed(m, turn) * way.conjugate()).real) for m in masses]
        return sum(kg * STANDARD_GRAVITY * r for kg, r in rise) / 1000

    def inertia_kg_m2(self, masses: Iterable[Mass], turn: float) -> float:
        """What the masses feel like at the crank. It changes with the crank's angle."""
        return sum(m.kg * abs(self._speed(m, turn)) ** 2 for m in masses) * 1e-6

    # Judging

    def check_travel(self, lower: float, upper: float) -> None:
        """Raise a LinkageError when the crank would jam between two angles."""
        low, high = self.limits
        if lower <= low or upper >= high:
            at, side = (low, "lower") if lower <= low else (high, "upper")
            raise LinkageError(
                f"the crank jams at {at:.1f} degrees, where the coupler and the rocker come into line, and "
                f"its {side} limit is {lower if side == 'lower' else upper:g}. Shorten the travel, or "
                "lengthen the coupler or the rocker"
            )

    def problems(self, lower: float, upper: float) -> list[str]:
        """What makes this a poor linkage over a travel that it can make."""
        self.check_travel(lower, upper)
        least, at = min((self.at(t).transmission, t) for t in _between(lower, upper))
        if least >= TRANSMISSION:
            return []
        return [
            f"the coupler meets the rocker at only {least:.1f} degrees when the crank is at {at:.0f}. Below "
            f"about {TRANSMISSION:g} play in the joints grows and the bars are loaded hard: move a pivot or "
            "change a length"
        ]

    def text(self, lower: float, upper: float) -> str:
        """The linkage over a travel, in words."""
        low, high = self.limits
        jams = "never jams" if math.isinf(high) else f"jams at {low:.1f} and {high:.1f} degrees"
        dead = [f"{t:.1f}" for t in self.dead_points if lower <= t <= upper]
        ends = [self.at(t) for t in (lower, upper)]
        lines = [
            f"crank {self.crank:.1f}, coupler {self.coupler:.1f}, rocker {self.rocker:.1f}, "
            f"ground {self.ground:.1f} mm",
            f"the crank {jams}",
            f"crank and coupler in line at {', '.join(dead)} degrees" if dead else
            "the crank and the coupler are never in line",
            f"from {lower:g} to {upper:g} degrees the coupler turns {ends[1].coupler - ends[0].coupler:.1f} "
            f"and the rocker {ends[1].rocker - ends[0].rocker:.1f}",
        ]  # fmt: skip
        return "\n".join([*lines, *self.problems(lower, upper)])


def _cross(p: complex, q: complex) -> float:
    return (p.conjugate() * q).imag


def _pair(p: complex) -> Point:
    return p.real, p.imag


def _between(lower: float, upper: float) -> list[float]:
    return [lower + (upper - lower) * i / (STEPS - 1) for i in range(STEPS)]


def _meet(p: complex, near: float, q: complex, far: float, side: int) -> complex | None:
    """The point ``near`` from p and ``far`` from q, on the left of the line from p to q when side is 1."""
    apart = abs(q - p)
    if apart < 1e-9 or not abs(near - far) - 1e-9 <= apart <= near + far + 1e-9:
        return None
    along = (apart**2 + near**2 - far**2) / (2 * apart)
    return p + (q - p) / apart * complex(along, side * math.sqrt(max(near**2 - along**2, 0.0)))


# The joints that follow ---------------------------------------------------------------------------------


@dataclass(frozen=True, slots=True)
class FollowingJoint(Joint):
    """A joint whose angle comes from the crank through the closed loop.

    :class:`Joint` follows another joint in proportion only. So the **value** of this joint is the crank's
    angle times ``ratio``, and :meth:`motion` works out the real turn from it. ``ratio`` is the fastest that
    this joint ever turns, so that the motion checks, which take speeds from the ratios, never step too far.
    Read real angles from :meth:`FourBar.at`.
    """

    four: FourBar | None = None
    member: Literal["coupler", "rocker"] = "coupler"

    def turned(self, crank: float) -> float:
        """The real angle of this joint in degrees. The coupler's is measured from the crank."""
        assert self.four is not None
        now = self.four.at(crank)
        return now.rocker if self.member == "rocker" else now.coupler - crank

    def motion(self, value: float) -> Frame:
        """The turn, in the frame of the join. Past a toggle the bars cannot follow, so they stay there."""
        assert self.four is not None
        low, high = self.four.limits
        return Frame.rotation("+Z", self.turned(min(max(value / self.ratio, low + 1e-6), high - 1e-6)))

    def curve(self) -> list[tuple[float, float]]:
        """(value, real angle) at every half degree of the crank, for programs that cannot call ``motion``."""
        first, last = self.lower / self.ratio, self.upper / self.ratio
        steps = max(math.ceil(2 * (last - first)), 1)
        cranks = [first + (last - first) * i / steps for i in range(steps + 1)]
        return [(self.ratio * c, self.turned(c)) for c in cranks]


def _following(four: FourBar, member: Literal["coupler", "rocker"], leader: Joint) -> FollowingJoint:
    rates = [four.rates(t) for t in _between(leader.lower, leader.upper)]
    fastest = max(abs(r) if member == "rocker" else abs(c - 1) for c, r in rates)
    ratio = max(1.02 * fastest, 0.01)  # a little over, because the fastest moment may lie between two samples
    return FollowingJoint(
        f"{leader.name}_{member}", "revolute", ratio * leader.lower, ratio * leader.upper,
        follows=leader.name, ratio=ratio, four=four, member=member,
    )  # fmt: skip


# Bars -----------------------------------------------------------------------------------------------------


def bars(
    length: float,
    *,
    over: float,
    stock: Literal["plate", "1x2", "1x1"] = "plate",
    width: float = inch(3),
    thickness: float = inch(0.25),
    material: str = "polycarbonate",
    end: float | None = None,
    brace_at: float | None = None,
    name: str = "Bar",
    part_ids: tuple[str, str] = ("", ""),
) -> Assembly:
    """Two equal bars side by side, ``over`` mm wide outside, with ``length`` between the corners.

    ``stock`` "1x2" is tube on edge, with a bearing in each wall. "1x1" is too narrow for a 1-1/8 in bearing
    and for a sprocket, so it only suits a rocker that is outside at both ends. ``width``, ``thickness`` and
    ``material`` are for plates. ``end`` is how far the bars go on past the near corner. It is half the width
    for plates, and 32 mm for tubes. A crank of plate that carries a sprocket needs 36 mm there and a width
    of 64, so that its screws stay clear of the edges. ``brace_at`` adds a tube between two plates, that far
    from the near corner, which stops the pair racking.
    """
    unit = Assembly(name.lower())
    sides: list[Ref] = []
    for label, number in zip(("start", "end"), part_ids, strict=True):
        first = label == "start"
        if stock == "plate":
            past, half = width / 2 if end is None else end, width / 2
            far, cut = length + half, 0.29 * width  # sawing the corners off leaves about half an octagon
            corners = (
                (-past, half - cut), (-past, cut - half), (cut - past, -half), (far - cut, -half),
                (far, cut - half), (far, half - cut), (far - cut, half), (cut - past, half),
            )  # fmt: skip
            item: Part = Plate(
                thickness=thickness,
                outline=corners,
                material=material,
                name=f"{name} {label}",
                part_id=number,
            )
            node = unit.add(item, label, at=Frame.at(z=0.0 if first else over - thickness))
            sides.append(node["bottom" if first else "top"])
            continue
        deep, past = inch(1), 32.0 if end is None else end  # room for the sprocket's screws past the corner
        item = RectTube(
            length=length + past + deep, width=deep, height=inch(2 if stock == "1x2" else 1),
            name=f"{name} {label}", part_id=number,
        )  # fmt: skip
        at = Frame.at(-past, 0, deep / 2 if first else over - deep / 2).turned(90, "+X")
        node = unit.add(item, label, at=at)
        sides.append(node["right" if first else "left"].shifted(x=past))
    if brace_at is not None:
        if stock != "plate":
            raise ValueError("brace_at is for plates; tubes are held apart by the axles and the coupler")
        inner = [_through(unit, side) for side in sides]
        brace(unit, inner[0].shifted(x=brace_at), inner[1], title=f"{name} brace tube", name="brace")
    expose_corners(unit, sides[0], sides[1], (length, 0))
    return unit


def expose_corners(unit: Assembly, start: Ref, end: Ref, far: Point) -> None:
    """Name the four places where the axles go, on a member that you built yourself, such as a tray.

    ``end`` is the near corner on the outer face of the side at the end, and ``far`` the other corner from
    there, in the x and y of that face. ``start`` names the outer face of the other side.
    """
    other = end.shifted(*far)
    for name, ref in (("near", end), ("far", other)):
        unit.expose(f"{name}_end", ref)
        unit.expose(f"{name}_start", crossing(unit, ref, start))


def room(width: float, *, driven: bool = False) -> float:
    """How wide an outer member must be inside, round an inner one ``width`` mm wide.

    ``driven`` leaves room for a sprocket and chain on the end side. Use it where the crank meets the frame:
    for the frame round the bars, or for bars that go round the frame.
    """
    return BAR_GAP + width + (SPROCKET_GAP + CHAIN_ROOM if driven else BAR_GAP)


def _through(assembly: Assembly, ref: Ref) -> Ref:
    """The same point on the other face of a plate or tube."""
    if not isinstance(ref.node.item, (Plate, RectTube)) or ref.name not in OPPOSITE:
        raise TypeError(
            f"{ref} must be a flat face of a Plate or a RectTube, because an axle goes through it"
        )
    return crossing(assembly, ref, ref.node[OPPOSITE[ref.name]])


# Corners --------------------------------------------------------------------------------------------------


@dataclass(frozen=True)
class _Wall:
    """One side of a member at a corner, seen from the whole linkage and from the member itself."""

    outside: Ref
    inside: Ref
    own_outside: Ref
    own_inside: Ref

    @property
    def tube(self) -> bool:
        return isinstance(self.own_outside.node.item, RectTube)


@dataclass(frozen=True)
class _Pair:
    """Both sides of a member at a corner. An axle that this member holds is added to ``owner``."""

    start: _Wall
    end: _Wall
    owner: Assembly
    unit: Node | None = None  # the member, or None for the frame

    @property
    def name(self) -> str:
        return self.unit.name if self.unit else "the frame"


def _of_frame(assembly: Assembly, start: Ref, end: Ref) -> tuple[_Pair, bool]:
    """The frame's two sides, and whether the bars go between them."""
    a, b = (_frame_of(assembly, r) for r in (start, end))
    if a.axis_offset(b)[1] > SAME:
        raise ValueError(f"{start} and {end} are not parallel")
    ahead, facing = a.inverse().point(b.origin)[2], a.inverse().direction(b.z_axis)[2]
    if facing > 0:
        raise ValueError(
            f"{start} and {end} look the same way: give the two faces that look at each other, or the two "
            "that look away from each other"
        )
    between = ahead > 0
    walls = []
    for ref in (start, crossing(assembly, start, end)):
        other = _through(assembly, ref)
        outside, inside = (other, ref) if between else (ref, other)
        walls.append(_Wall(outside, inside, outside, inside))
    return _Pair(walls[0], walls[1], assembly), between


def _of_member(node: Node, corner: Literal["near", "far"]) -> _Pair:
    """The sides of a crank, coupler or rocker, from the outer faces that it exposes."""
    unit = node.item
    if not isinstance(unit, Assembly):
        raise TypeError(f"{node.name} must be a subassembly with two side walls, such as bars(...)")
    walls = []
    for side in ("start", "end"):
        name = f"{corner}_{side}"
        if name not in unit.exposed:
            raise KeyError(
                f"{node.name} does not expose {name!r}. Call expose_corners() on it, which names "
                "the places where the axles go"
            )
        outer = unit.exposed[name]
        inner = _through(unit, outer)
        unit.expose(f"{name}_inside", inner)
        walls.append(_Wall(node[name], node[f"{name}_inside"], outer, inner))
    return _Pair(walls[0], walls[1], unit, node)


def _frame_of(assembly: Assembly, ref: Ref) -> Frame:
    return assembly.locate(ref.node) @ ref.frame


@dataclass(frozen=True)
class _Swing:
    """How a member that is not placed yet has to lie: its far corner, and the joint it moves on."""

    plane: Frame  # the linkage's x and y, in the assembly
    way: complex  # from this corner to the member's other one, as drawn
    joint: Joint

    @property
    def points(self) -> float:
        """Degrees from the linkage's x to the far corner, as drawn."""
        return math.degrees(cmath.phase(self.way))

    def far_at(self, seat: Ref) -> float:
        """The angle, in an interface at the near corner, to the member's far corner."""
        there = seat.node.item.interface("far_start").frame.origin
        x, y, _ = seat.frame.inverse().point(there)
        if abs(math.hypot(x, y) - abs(self.way)) > SAME:
            raise LinkageError(
                f"the corners of {seat.node.name} are {math.hypot(x, y):.2f} mm apart, and this linkage "
                f"needs {abs(self.way):.2f} mm"
            )
        return math.degrees(math.atan2(y, x))

    def aim(self, onto: Frame) -> float:
        """The angle about ``onto``'s Z at which that far corner has to be."""
        x, y, _ = onto.inverse().direction(self.plane.direction((*_pair(self.way), 0.0)))
        return math.degrees(math.atan2(y, x))


@dataclass(frozen=True)
class _Corner:
    axis: Ref  # of the axle, starting at the inside of the outer member's start side
    span: float  # between the outer member's sides
    first: float  # where the inner member's outer faces lie along the axle
    last: float


@dataclass(frozen=True)
class _Seat:
    """One bearing in the inner member: where it starts along the axle, and the face that its flange is on."""

    label: str
    at: float
    flip: bool  # turned end for end, so that it reaches back from ``at``
    face: Ref


def _corner(
    assembly: Assembly, outer: _Pair, inner: _Pair, swing: _Swing | None, axle_thread: str, name: str
) -> _Corner:
    """An axle screwed to the outer member, on which the inner one has its bearings.

    Whichever member is not placed yet is placed by ``swing``. When both are, the joins only claim that they
    meet, and validation measures how true that is at every pose.
    """
    span = _apart(outer.start.own_inside, outer.end.own_inside)
    width = _apart(inner.start.own_outside, inner.end.own_outside)
    first, last = BAR_GAP, BAR_GAP + width
    if span < last + BAR_GAP - SAME:
        raise ValueError(
            f"{outer.name} is {span:.1f} mm wide inside, and {inner.name} needs {last + BAR_GAP:.1f} mm "
            "there: see room()"
        )
    if swing is None and abs(_gap(assembly, outer, inner) - first) > SAME:
        raise ValueError(
            f"{outer.name} and {inner.name} are {_gap(assembly, outer, inner):.2f} mm apart on the start "
            f"side and must be {first:g}: give the crank and the rocker the same width and stock"
        )
    still = outer.unit is None or outer.unit.is_placed
    axle = _axle(outer, inner, span, axle_thread, name, still=still)
    seats = _seats(inner, first, last, name)
    _spacers(outer.owner, axle, seats, span, name)
    axis = axle["axis"]
    if outer.unit is not None:
        outer.owner.expose(f"{name}_axis", axis)
        axis = outer.unit[f"{name}_axis"]

    nodes = {s.label: assembly.add(half_hex_bearing(), f"{name}_{s.label}") for s in seats}
    if still:
        for s in seats:
            assembly.on_shaft(nodes[s.label]["bore"], axis, at=s.at, flip=s.flip)
        # The bearing at the end looks along the axis, so its joint turns right-handed about the axis.
        for s in sorted(seats, key=lambda s: s.label != "end_bearing"):
            mount = nodes[s.label]["mount"]
            if swing and s.label == "end_bearing":
                turn = swing.aim(_frame_of(assembly, mount)) + swing.far_at(s.face)
                assembly.mount(s.face, mount, turn=turn, joint=swing.joint)
            else:
                assembly.mount(s.face, mount)
        return _Corner(axis, span, first, last)

    assert swing is not None
    for s in seats:
        assembly.mount(nodes[s.label]["mount"], s.face)
    # Give the axis the linkage's own x and y, as drawn, before the member hangs on it.
    outer.owner.expose(axis.name, axle["axis"].turned(swing.far_at(axis) - swing.points))
    bore = nodes[seats[0].label]["bore"]
    turn = swing.aim(_frame_of(assembly, bore)) - swing.far_at(axis)
    assembly.on_shaft(axis, bore, at=-seats[0].at, turn=turn, joint=swing.joint)
    for s in seats[1:]:
        assembly.on_shaft(nodes[s.label]["bore"], axis, at=s.at, flip=s.flip)
    return _Corner(axis, span, first, last)


def _axle(outer: _Pair, inner: _Pair, span: float, axle_thread: str, name: str, *, still: bool) -> Node:
    """An axle held by a screw in each end. ``still`` says that it does not turn in bearings of the frame.

    The screws sit about 10 mm from the inner member, so they get no threadlocker when that is polycarbonate.
    """
    near_pc = any(
        is_polycarbonate(str(getattr(wall.own_outside.node.item, "material", "")))
        for wall in (inner.start, inner.end)
    )
    tap = TappedEnd(axle_thread, thread(axle_thread).hole("tapped").diameter, TAP_DEPTH)
    shaft = HexShaft(length=span, start_tap=tap, end_tap=tap, name=f"{name} axle".replace("_", " "))
    axle = outer.owner.add(shaft, f"{name}_axle", tags={"dead-axle"} if still else None)
    outer.owner.mount(axle["start_tap"], outer.start.own_inside)
    outer.owner.mount(axle["end_tap"], outer.end.own_inside)
    for end, wall in (("start_tap", outer.start), ("end_tap", outer.end)):
        fasten(
            outer.owner, axle[end], [wall.own_inside.node], crush="sleeve" if wall.tube else None,
            threadlocker=False if near_pc else None, reason=shaft.name,
        )  # fmt: skip
    return axle


def _seats(inner: _Pair, first: float, last: float, name: str) -> list[_Seat]:
    """Drill the inner member for its bearings. A plate gets one, and a tube one in each wall."""
    bearing = half_hex_bearing()
    body, hole = bearing.width - flange_thickness(), bearing.housing_hole()
    seats = []
    for side, wall, outside, way in (("start", inner.start, first, 1), ("end", inner.end, last, -1)):
        item, face = wall.own_outside.node.item, wall.own_outside.name
        if isinstance(item, RectTube):
            across = item.height if face in ("left", "right") else item.width
            if across < hole.diameter + 6:
                raise ValueError(
                    f"{item.description} is {across:.1f} mm wide there, and the axle's bearing needs a "
                    f"{hole.diameter:.1f} mm hole: use 1x2 tube on edge or a plate, or put it outside"
                )
            seats.append(_Seat(f"{side}_outer_bearing", outside + way * body, way > 0, wall.outside))
        inside = outside + way * _apart(wall.own_outside, wall.own_inside)
        seats.append(_Seat(f"{side}_bearing", inside - way * body, way < 0, wall.inside))
        x, y, _ = wall.own_outside.local.origin
        drillable(wall.own_outside).drill(face, x, y, hole, reason=f"{name} bearing".replace("_", " "))
    return seats


def _spacers(owner: Assembly, axle: Node, seats: list[_Seat], span: float, name: str) -> None:
    """Loose spacers that fill the axle between the bearings. They touch only the inner rings."""
    width = half_hex_bearing().width
    taken = sorted((s.at - width, s.at) if s.flip else (s.at, s.at + width) for s in seats)
    here = 0.0
    for i, (low, high) in enumerate([*taken, (span, span)]):
        loose = PLAY if i == len(taken) // 2 else 0.0  # in the middle; with none, the bearings bind
        spacer = owner.add(hex_spacer(low - here - loose), f"{name}_spacer{i + 1}")
        owner.on_shaft(spacer["bore"], axle["axis"], at=here)
        here = high


def _apart(start: Ref, end: Ref) -> float:
    """The distance between two parallel faces of one member, at the axis that they share."""
    a, b = (r.node.parent.locate(r.node) @ r.frame for r in (start, end))
    off, tilt = a.axis_offset(b)
    if off > SAME or tilt > SAME:
        raise ValueError(f"{start} and {end} are not on one axis: {off:.2f} mm and {tilt:.2f} degrees apart")
    return a.distance_to(b)


def _gap(assembly: Assembly, outer: _Pair, inner: _Pair) -> float:
    a, b = (_frame_of(assembly, r) for r in (outer.start.inside, inner.start.outside))
    return a.inverse().point(b.origin)[2]


# The whole linkage ------------------------------------------------------------------------------------------


@dataclass(frozen=True)
class Linkage:
    """What :func:`linkage` built.

    ``crank`` and ``rocker`` are the pivots on the frame. Both suit
    :func:`~frccad.generators.pivots.stop_block`, which wants the real angle of that bar: the crank's is the
    joint's own, and the rocker's is ``four.at(crank).rocker``.
    """

    four: FourBar
    crank: Pivot
    rocker: Pivot
    crank_face: Ref  # inside the crank, on the face that looks at the frame's end side: for the sprocket
    crank_at: float  # where that face lies along the crank's axle
    motor_face: Ref  # the frame's end side, on the face away from the crank
    plane: Frame  # the linkage's x and y in the assembly, with Z along the axis

    def weigh(self, assembly: Assembly) -> tuple[list[Mass], list[str]]:
        """Every part that moves, as a :class:`Mass`, and the names of the parts whose mass nobody recorded.

        Reference parts count too, so put the game piece in before you ask.
        """
        lead = self.crank.joint.name
        members: dict[str, Which] = {
            lead: "crank", f"{lead}_coupler": "coupler", f"{lead}_rocker": "rocker",
        }  # fmt: skip
        out, unknown = [], []
        for p in assembly.parts():
            member: Which | None = next((members[j] for j in reversed(p.moves_with) if j in members), None)
            if member is None:
                continue
            found = p.part.mass_properties()
            if found.mass.value is None:
                unknown.append(p.path)
                continue
            x, y, _ = self.plane.inverse().point(p.frame.point(found.center))
            out.append(Mass(found.mass.value, x, y, member))
        return out, unknown


def linkage(
    assembly: Assembly,
    four: FourBar,
    *,
    start: Ref,
    end: Ref,
    crank: Node,
    coupler: Node,
    rocker: Node,
    joint: Joint,
    axle_thread: str = "10-32",
    name: str = "linkage",
) -> Linkage:
    """Hang three members on a frame that is already placed, and close the loop.

    ``start`` is the point on the first side of the frame where the crank's axis goes, and ``end`` names the
    face of the other side. ``joint`` turns the crank, and zero is the linkage as drawn. The coupler and
    rocker get joints of their own that follow it, named after it. ``joint``'s limits must stay clear of the
    toggles.
    """
    if joint.kind != "revolute" or joint.follows or joint.home or not joint.lower <= 0 <= joint.upper:
        raise ValueError(
            "the crank needs a revolute joint with home=0 and limits on both sides of it, or at it, because "
            "zero is the position that the linkage is drawn in"
        )
    four.check_travel(joint.lower, joint.upper)
    assembly.notes += [f"{name}: {p}" for p in four.problems(joint.lower, joint.upper)]
    frame, between = _of_frame(assembly, start, end)
    face = _frame_of(assembly, start)
    plane = face if between else face.flipped()  # Z from start to end
    dx, dy = four.rocker_pivot
    away = Frame.at(dx, dy if between else -dy)
    frame_there, _ = _of_frame(assembly, replace(start, local=start.local @ away), end)

    def swing(way: complex, moves: Joint) -> _Swing:
        return _Swing(plane, way, moves)

    def corner(outer: _Pair, inner: _Pair, moves: _Swing | None, label: str) -> _Corner:
        return _corner(assembly, outer, inner, moves, axle_thread, f"{name}_{label}")

    near = {n.name: _of_member(n, "near") for n in (crank, rocker, coupler)}
    far = {n.name: _of_member(n, "far") for n in (crank, rocker, coupler)}
    b, c, d = four._b, four._c, four._d

    def on_frame(node: Node, sides: _Pair, moves: _Swing, label: str) -> _Corner:
        own = near[node.name]
        return corner(sides, own, moves, label) if between else corner(own, sides, moves, label)

    def pivot(node: Node, at: _Corner, moves: Joint) -> Pivot:
        own = near[node.name]
        if at.axis.name != "axis":  # the axle belongs to the bars
            own.owner.expose("axis", own.owner.exposed[at.axis.name])
        first_wall, last_wall = own.start.own_outside, own.end.own_outside
        return Pivot(at.axis.node, start, node, first_wall, last_wall, moves, at.span, at.first, at.last)

    follow = [_following(four, member, joint) for member in ("coupler", "rocker")]
    first = on_frame(crank, frame, swing(b, joint), "crank_pivot")
    corner(far[crank.name], near[coupler.name], swing(c - b, follow[0]), "crank_pin")
    second = on_frame(rocker, frame_there, swing(c - d, follow[1]), "rocker_pivot")
    corner(far[rocker.name], far[coupler.name], None, "rocker_pin")

    side = near[crank.name].end
    side.own_outside.node.tags |= {"load"}  # what the motor is meant to turn
    face, at, motor = (
        (side.own_outside, first.last, frame.end.outside)
        if between
        else (side.own_inside, first.span, frame.end.inside)
    )
    return Linkage(four, pivot(crank, first, joint), pivot(rocker, second, follow[1]), face, at, motor, plane)


# Drive ------------------------------------------------------------------------------------------------------


def plan_linkage_drive(
    four: FourBar,
    masses: Sequence[Mass],
    lower: float,
    upper: float,
    *,
    seconds: float,
    motor_at: Point,
    up: Point = (0.0, 1.0),
    **more: Any,
) -> PivotDrive:
    """Choose a gearbox and chain that move the masses from one crank angle to the other in a given time.

    The linkage is sized as the arm that needs its hardest torque and has its greatest inertia the whole way.
    ``up`` is the direction against gravity in the linkage's x and y. ``more`` goes to
    :func:`~frccad.generators.pivots.plan_pivot_drive`, such as ``motors``, ``ratio`` or ``availability``.
    """
    four.check_travel(lower, upper)
    turns = _between(lower, upper)
    torque = max(abs(four.torque_nm(masses, t, up)) for t in turns)
    inertia = max(four.inertia_kg_m2(masses, t) for t in turns)
    total = sum(m.kg for m in masses)
    if total <= 0:
        raise ValueError("there is nothing to lift: give the masses that Linkage.weigh() finds")
    return plan_pivot_drive(
        mass_kg=total, reach=torque / (total * STANDARD_GRAVITY) * 1000, inertia_kg_m2=inertia,
        travel_deg=upper - lower, seconds=seconds, motor_at=motor_at, **more,
    )  # fmt: skip


def drive_linkage(
    assembly: Assembly, made: Linkage, drive: PivotDrive, *, turn: float = 0.0, cam: Cam = 0,
    name: str = "linkage_drive",
) -> None:  # fmt: skip
    """Bolt a sprocket to the crank and the gearbox to the frame's end side, and run the chain between them.

    A plate takes all six of the sprocket's screws. A 1x2 tube on edge takes the four that stay clear of its
    edges, and a 1x1 tube has room for none: see :func:`bars`.

    ``cam`` adds a printed cam that sets how tight the chain is: 1 when the weight turns the crank towards
    positive angles, and -1 when towards negative. See :meth:`~frccad.generators.pivots.PivotDrive.install`.
    """
    gap, need = made.crank.span - made.crank.arm_to, SPROCKET_GAP + CHAIN_ROOM
    if gap < need - SAME:
        raise ValueError(
            f"there are {gap:.1f} mm between the crank and the frame on the end side, and the sprocket and "
            f"chain need {need:.1f} mm: see room(..., driven=True)"
        )
    crank, driven = made.crank.arm.item, drive.link.driven.part()
    assert isinstance(crank, Assembly)
    sprocket = crank.add(driven, f"{name}_sprocket")
    pattern, across = sprocket["mount"].interface.spec, made.crank_face.node.item
    assert isinstance(pattern, HolePattern)
    spin, only = 0.0, None
    if isinstance(across, RectTube):
        spin = 30.0
        rows = [(cmath.rect(1, math.radians(spin)) * complex(x, -y)).imag for x, y in pattern.points]
        wide = across.height if made.crank_face.name in ("left", "right") else across.width
        only = [i for i, y in enumerate(rows) if abs(y) < wide / 2 - 8]
        if not only:
            raise ValueError(
                f"{across.description} is {wide:.1f} mm wide, and no screw of the sprocket stays clear of "
                f"its edges: make {made.crank.arm.name} of plate, or of 1x2 tube on edge"
            )
    mount_and_fasten(
        crank, sprocket["mount"], made.crank_face, gap=SPROCKET_GAP, turn=spin, only=only, crush="sleeve",
        reason=f"{name} sprocket",
    )  # fmt: skip
    crank.expose(f"{name}_teeth", sprocket["pitch"])

    axis = made.crank.axle["axis"]
    plate = height_above(assembly, axis, made.motor_face)
    way = 1 if plate > made.crank_at else -1
    middle = made.crank_at + way * (SPROCKET_GAP + along_shaft(driven) / 2)
    drive = drive.closer() if cam else drive  # so that the chain is slack, and the cam takes it up
    first = drive.bolt_on(assembly, axis, made.motor_face, middle=abs(plate - middle), turn=turn, name=name)
    drive.run_chain(
        assembly, axis, made.motor_face.node, first, made.crank.arm[f"{name}_teeth"], middle=middle, cam=cam,
        name=f"{name}_chain",
    )  # fmt: skip
