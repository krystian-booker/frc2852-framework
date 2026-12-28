"""Rollers in a row that move game pieces along a wall, linked so that one motor turns them all.

    ball = {"piece": 150, "squeeze": 14, "wheel": wheel.diameter}
    link = plan_link(spacing=longest_spacing(**ball), torque_nm=3.6, speed_rpm=900)  # exact spacing inside
    row = roller_row(a, left["bottom"].shifted(x=-80), right["top"], link=link, headings=[0, 0, 90],
                     carries=[wheel] * 3)                                # drive=... turns them
    lane = Channel(row, piece=150, squeeze=14, lead_in=hopper_lead_in(**ball, slope=29), lead_out=45)
    wall(a, lane)                                                        # flat, and curved at the bend
    turning = {"torque_nm": 3.6, "speed_rpm": 900}                       # the other way from the row above
    under = floor_rollers(a, lane, slope=29, front=True, **turning)      # they carry a heap to the channel
    front = front_rollers(a, lane, under, **turning)                     # they lift it, against arches
    driven_hopper(a, lane, under, front=front, length=480, height=500)   # the walls round the heap
    print(piece_flow(surface_speed_m_s=2.4, piece=150, lanes=2).text())  # the most that can pass

**Directions.** Positions are x and y on the start plate's inside face, from the first roller's axis. A
heading is an angle in that plane: 0 is along x and 90 along y. Pieces travel from the first roller to the
last, and the wall is on the ``side`` you name, looking that way. With the wall on the right, the rollers
must turn right-handed about their own axes, which point from the start plate to the end plate. With it on
the left they turn the other way.

**What is not known.** :func:`piece_flow` gives upper limits. It assumes that nothing slips and that each
piece touches the next. Jams are not modelled: pieces that arch across a hopper, that arrive two at a time,
or that drag on each other. Nor is how fast they roll down a hopper. Two touching balls that roll along a
wall rub at the full surface speed, because their touching sides move opposite ways. Nobody publishes how
hard FUEL pushes back when it is squeezed. :mod:`frccad.sim` can show an arch, but only for the grip and
squash that you give it. So try the squeeze, the speed and the flow with real game pieces,
and write down what you measure. :func:`walk` shows only that a piece fits all the way, and that a roller
always touches it.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass, replace
from itertools import combinations, groupby, pairwise
from typing import Literal

from frccad.calc.beams import PointLoad, bend, flat_bar
from frccad.calc.rollers import piece_speed_m_s, piece_spin_rpm
from frccad.checks.interference import Scene, find_overlaps
from frccad.core.assembly import Assembly, Node, Placed, Ref
from frccad.core.frames import Frame
from frccad.core.part import Origin, Part
from frccad.generators.drives import SHIM, THIN, along_shaft, flange_thickness, hex_spacer, pick_link
from frccad.generators.fastening import fasten
from frccad.generators.idlers import Side as IdlerSide
from frccad.generators.idlers import Tightened, with_room
from frccad.generators.rollers import END_ROOM, Drum, Roller, RollerDrive, hang, roller
from frccad.generators.structure import brace
from frccad.parts.collars import HALF_HEX
from frccad.parts.curved_sheet import Bend, CurvedSheet
from frccad.parts.stock import Plate
from frccad.parts.wheels import Wheel
from frccad.select.transmission import Availability, DriveOption, Kind, select_drive
from frccad.units import inch
from frccad.values import Sourced

Point = tuple[float, float]
Side = Literal["left", "right"]

GRIP = 2.0  # mm a piece must still press into some wheel at the worst place on its way. Our estimate.
SHEET_ROOM = 0.5  # mm that a wall is narrower than the space between the plates
SHEET_END = (
    20.0  # mm from the end of a sheet to the middle of its last tube, so the next sheet's tube fits too
)
TUBES_APART = 40.0  # mm between two tubes at least: 1 in, the screw heads on both sides, and a little room
FLAT = inch(1)  # of a curved sheet, where a screw pulls it flat against its tube
JOINT = 1.0  # mm between two sheets that follow each other
CLOSER = 8.0  # mm: how much closer than asked two linked rollers may be
STEP = 13.0  # mm: past this there is another HTD 5M belt, 5 teeth longer or shorter
CURVE_STEP = 45.0  # degrees between the tubes behind a curved wall
OVER_ROLLER = 6.0  # mm between the first roller and the front wall of a hopper
# mm between two rollers beside a heap, at most. At 80, a few balls were drawn through them in simulation.
FLOOR_APART = 65.0
FLOOR_FIRST = 36.0  # mm from the end of the channel's wall to the first of them: room for its bearing
FRONT_FIRST = 34.0  # mm up the front wall of a hopper to its first roller, at most
FRONT_PROUD = 20.0  # mm that the front rollers stand out of that wall. Both were tried in simulation only
SHEET_BEHIND = 4.0  # mm of air between the last of them and the still sheet that follows
SHEET_BELOW = 8.0  # mm that this sheet lies lower than the rollers, so that no ball stops against its edge
TUBE_DEEP = inch(2)  # the tubes behind a wall stand on edge
PLUG_HOLE = inch(0.5)  # from the end of a tube to the threaded hole of its plug


# How fast, and how many ------------------------------------------------------------------------------------


@dataclass(frozen=True, slots=True)
class PieceFlow:
    """The most that a row of rollers can pass. See :func:`piece_flow` for what is left out."""

    surface_speed_m_s: float
    piece_speed_m_s: float
    piece_spin_rpm: float
    pieces_per_second: float

    def text(self) -> str:
        return (
            f"upper limit {self.pieces_per_second:.1f} pieces a second: the surface moves at "
            f"{self.surface_speed_m_s:.2f} m/s and a piece at {self.piece_speed_m_s:.2f} m/s, without slip "
            "and with every piece touching the next. Jams are not modelled, so expect less and measure it"
        )


def piece_flow(
    *, surface_speed_m_s: float, piece: float, lanes: int = 1, wall_speed_m_s: float = 0.0
) -> PieceFlow:
    """Speed of the pieces, and how many pass a point in a second at most.

    ``piece`` is a ball's diameter, or a piece's length along its travel. A piece that rolls along a wall that
    stands still moves at half the surface speed. Give ``wall_speed_m_s`` when the other side is driven too.
    Pieces cannot be closer than one diameter, so one lane passes at most speed / diameter. ``lanes`` is how
    many pieces fit side by side. **This is an upper limit**: slip, gaps and jams all make it less.
    """
    if piece <= 0 or lanes < 1:
        raise ValueError("the piece needs a size, and there must be at least one lane")
    speed = piece_speed_m_s(surface_speed_m_s, wall_speed_m_s)
    spin = piece_spin_rpm(surface_speed_m_s, wall_speed_m_s, piece_diameter=piece)
    return PieceFlow(surface_speed_m_s, speed, spin, lanes * speed / (piece / 1000))


def surface_speed_for(
    *, pieces_per_second: float, piece: float, lanes: int = 1, wall_speed_m_s: float = 0.0
) -> float:
    """The least surface speed, in m/s, at which this many pieces could pass: the opposite of piece_flow."""
    return 2 * pieces_per_second / lanes * piece / 1000 - wall_speed_m_s


def longest_spacing(
    *, piece: float, squeeze: float, wheel: float, grip: float = GRIP, beside: float = 0.0
) -> float:
    """How far apart two rollers may be so that a ball never loses them both, in mm.

    ``wheel`` is the diameter of the rollers. Halfway between two of them, the ball must still press ``grip``
    mm into each. Any further apart and the last ball stops there, with nothing to push it. This is the
    geometry of a round ball before it changes shape.

    ``beside`` is how far the middle of a ball can be from the nearest wheel, along the shaft. A ball is
    thinner there: 25 mm to the side, a wheel presses 4 mm less into a 150 mm ball. Without walls between the
    lanes a ball can be anywhere, so give half the distance between two wheels.

    A shorter spacing also helps on a slippery wall: see :func:`grip_needed`.
    """
    touching = (piece + wheel) / 2
    near = touching - squeeze
    if not 0 < squeeze < min(piece, touching):
        raise ValueError("squeeze must be more than zero and less than the size of the piece")
    if not 0 <= beside < piece / 2:
        raise ValueError(f"a wheel {beside:.0f} mm beside the middle of a {piece:.0f} mm ball misses it")
    furthest = math.sqrt((piece / 2) ** 2 - beside**2) + wheel / 2 - grip
    return 2 * math.sqrt(furthest**2 - near**2) if furthest > near else 0.0


def grip_needed(*, piece: float, squeeze: float, wheel: float, spacing: float) -> float:
    """The friction that both the wheels and the still wall need, to draw a ball under the next roller.

    Halfway between two rollers the next one stands in the ball's way. It pulls the ball under itself only if
    the ball does not slip on the wheel, and does not slip on the wall. With less grip on the wall the ball
    spins on the spot between turning rollers, and more grip on the wheels does not help. By balance of
    forces on a round ball at rest, without its weight or the push of the roller behind it. A ball that is
    already moving gets through with less.
    """
    return math.tan(math.atan2(spacing / 2, (piece + wheel) / 2 - squeeze) / 2)


def hopper_lead_in(*, piece: float, squeeze: float, wheel: float, slope: float) -> float:
    """How far the wall must reach back from the first roller to meet a hopper floor that slopes down to it.

    A ball that lies still in the corner between the two then presses :data:`GRIP` mm into the roller, so it
    is always picked up. ``slope`` is the angle between the hopper's floor and the wall, in degrees.
    """
    reach = longest_spacing(piece=piece, squeeze=squeeze, wheel=wheel) / 2
    steepest = 2 * math.degrees(math.atan2(reach, (piece + wheel) / 2 - squeeze))
    if not 0 < slope <= steepest:
        raise ValueError(
            f"a slope of {slope:g} degrees would pinch the piece against the first roller harder than the "
            f"wall does; use at most {math.floor(steepest)}"
        )
    return reach + piece / 2 * math.tan(math.radians(slope / 2))


def wall_stiffness(
    *, thickness: float, every: float, piece: float, material: str = "polycarbonate"
) -> Sourced:
    """Newtons that push a flat wall back by 1 mm, halfway between two tubes that are ``every`` mm apart.

    Counts only a strip as wide as the piece, resting on both tubes. The sheet beside it helps, so the real
    wall is somewhat stiffer. A wall that moves back takes squeeze away.
    """
    strip = flat_bar(width=piece, height=thickness)
    moved = bend(
        strip, length=every, material=material, loads=[PointLoad(every / 2, 1.0)], supports=(0, every)
    )
    give = moved.deflection_mm
    if give.value is None:
        return give
    return Sourced(
        1 / give.value, give.status, give.source, f"a strip {piece:.0f} mm wide across {every:.0f} mm"
    )


# Linking rollers -------------------------------------------------------------------------------------------


@dataclass(frozen=True)
class Link:
    """A belt or chain between two equal rollers. ``spacing`` is how far apart their shafts have to be drawn.

    A belt is exactly tight there, or as tight as its ``idler`` makes it. A chain hangs slack by half of what
    it allows, so that the holes for the shafts may be off either way.
    """

    option: DriveOption
    wide: float = 0.0  # give it at least this much shaft
    idler: IdlerSide = 0  # see plan_link

    @property
    def spacing(self) -> float:
        return self.option.fixed_distance

    @property
    def lane(self) -> float:
        """Length of shaft that one belt needs. A roller between two others carries two of them."""
        return max(self.option.width + SHIM, along_shaft(self.option.driver.part()) + SHIM, self.wide)

    def room(self, lanes: int) -> float:
        """Shaft to leave outside the start plate: ``roller(start_outboard=link.room(2))``."""
        return lanes * self.lane


def plan_link(
    *,
    spacing: float,
    torque_nm: float,
    speed_rpm: float,
    kinds: Sequence[Kind] = ("belt", "chain"),
    beside: Link | None = None,
    idler: IdlerSide = 0,
    availability: Availability | None = None,
) -> Link:
    """Choose a belt or chain that makes two rollers turn together, at ``spacing`` mm or a little closer.

    Belts come in fixed lengths, so read the exact distance from the result. ``torque_nm`` is the most that
    can pass through it. When a piece jams under the last roller that is all the torque of the motor:
    ``drive.peak_torque_nm * drive.link.ratio``. ``beside`` is a link that will share a roller with this one:
    then it needs no more shaft than that one, so that the lanes match.

    ``idler`` gives a belt an idler that tightens it. Holes that are drilled by hand are not good enough for a
    belt alone. For 1 it presses on the run on the left of the way from the roller that drives to the one that
    is driven, seen from the belt's side of the plate, and for -1 on the right. Choose the run that nothing
    pulls: 1 when the rollers turn clockwise, seen from there. The distance is then one at which the idler has
    room and reaches far enough. A chain is drawn without one.
    """
    found = select_drive(
        (0.0, 0.0), (spacing, 0.0), ratio=1.0, torque_nm=torque_nm, speed_rpm=speed_rpm, kinds=kinds,
        driver_bore=HALF_HEX, driven_bore=HALF_HEX, max_shift=STEP if idler else CLOSER, ratio_tolerance=0.0,
        availability=availability, limit=400,
        driver_ok=lambda w: w.adapter is None, driven_ok=lambda w: w.adapter is None,
    )  # fmt: skip
    closer = [
        o for o in found.options
        if o.shift <= 1e-6 and (o.shift >= -CLOSER or (idler and o.kind == "belt"))
        and (beside is None or Link(o).lane <= beside.lane + 1e-6)
    ]  # fmt: skip
    if idler:
        closer = with_room(closer, (0.0, 0.0), nearest=-int(CLOSER), further=0)
    option = pick_link(found, closer, f"{' or '.join(kinds)} for rollers {spacing:.1f} mm apart or less")
    return Link(option, beside.lane if beside else 0.0, idler if option.kind == "belt" else 0)


def link_rollers(
    assembly: Assembly, first: Node, second: Node, link: Link, *, lane: int = 1, plate: Node | None = None,
    name: str = "link",
) -> Node:  # fmt: skip
    """Put a pulley on each of two placed rollers, outside the start plate, and run a belt round them.

    Make the rollers with ``start_outboard=link.room(lanes)``. ``lane`` 1 is next to the plate. A roller with
    two belts has one in lane 1 and one in lane 2. Link in that order, because lane 2 fills an empty lane 1
    with a spacer. A link with an idler needs the ``plate`` beside the belt, for the idler's screw. ``first``
    is then the roller that drives. Returns the belt or chain.
    """
    if link.idler and plate is None:
        raise ValueError(f"give {name} the plate= beside its belt: the screw of its idler goes through it")
    axes = [assembly.locate(n) @ n["axis"].frame for n in (first, second)]
    apart, tilt = axes[0].axis_offset(axes[1])
    if tilt > 0.05:
        raise ValueError(f"{first.name} and {second.name} are not parallel: {tilt:.2f} degrees")
    if abs(apart - link.spacing) > 0.05:
        raise ValueError(
            f"{first.name} and {second.name} are {apart:.2f} mm apart, and this {link.option.kind} needs "
            f"{link.spacing:.2f} mm"
        )
    pulleys = [
        _in_lane(assembly, node, choice.part(), link, lane, name)
        for node, choice in ((first, link.option.driver), (second, link.option.driven))
    ]
    option = link.option
    if link.idler:
        assert plate is not None
        option = Tightened.of(option, plate=plate, side=link.idler)
    made = option.connect(assembly, *pulleys, name=name)
    assert isinstance(made, Node)
    return made


def _in_lane(assembly: Assembly, node: Node, pulley: Part, link: Link, lane: int, name: str) -> Node:
    """A pulley on the plate's side of its lane, and a spacer that fills the rest."""
    unit = node.item
    if not isinstance(unit, Roller):
        raise TypeError(f"{node.name} is not a roller; make it with roller(...)")
    if unit.start_outboard < link.room(lane) - 1e-6:
        raise ValueError(
            f"make {node.name} with start_outboard={link.room(lane):.2f}: it needs that much shaft for "
            f"{lane} belt{'s' if lane > 1 else ''}"
        )
    plate = unit.start_outboard_at - unit.shaft_start  # along the shaft, from its start

    def put(part: Part, label: str, high: float) -> Node:
        new = assembly.add(part, f"{name}_{node.name}_{label}")
        assembly.on_shaft(new["bore"], node["axis"], at=high - along_shaft(part))
        return new

    def taken(n: int) -> bool:
        low, high = plate - n * link.lane, plate - (n - 1) * link.lane
        return any(
            j.fixed.node is node and j.fixed.name == "axis" and low - 1e-6 <= j.link.origin[2] < high - 1e-6
            for j in assembly.joins
        )

    if taken(lane):
        raise ValueError(f"lane {lane} of {node.name} already has a belt; use another lane")
    for n in range(1, lane):
        if not taken(n):
            put(hex_spacer(link.lane), f"lane{n}_spacer", plate - (n - 1) * link.lane)
    high = plate - (lane - 1) * link.lane
    long = along_shaft(pulley)
    last = unit.start_outboard < link.room(lane) + THIN  # the collar comes next
    put(hex_spacer(link.lane - long + (THIN if last else 0.0)), "spacer", high - long)
    return put(pulley, "pulley", high)


# Rows ------------------------------------------------------------------------------------------------------


@dataclass(frozen=True)
class Row:
    """What :func:`roller_row` built. ``centres`` are the axes, in x and y from the first one."""

    rollers: tuple[Node, ...]
    belts: tuple[Node, ...]
    centres: tuple[Point, ...]
    headings: tuple[float, ...]
    link: Link
    start: Ref  # the start plate's inside face, at the first roller's axis
    end: Ref
    gap: float

    @property
    def wheel(self) -> float:
        """Diameter of the biggest thing on the rollers."""
        unit = self.rollers[0].item
        assert isinstance(unit, Roller)
        return unit.touch_diameter

    def spot(self, x: float, y: float) -> Ref:
        """A point on the start plate."""
        return self.start.shifted(x=x, y=y)


def roller_row(
    assembly: Assembly,
    start: Ref,
    end: Ref,
    *,
    link: Link,
    headings: Sequence[float],
    carries: Sequence[Wheel | Drum],
    at: Sequence[float] | None = None,
    drive: RollerDrive | None = None,
    driven: int = 1,
    turn: float = 0.0,
    spare: bool = False,
    name: str = "roller",
) -> Row:
    """Hang equal rollers between two plates, one ``link.spacing`` after the other, and link them all.

    ``start`` is the first roller's axis on the start plate's inside face, and ``end`` the inside face of the
    other plate. ``headings`` gives the direction from each roller to the next, so ``[0, 0, 90]`` is four
    rollers, three in line and the last one round a corner. ``carries`` and ``at`` are as in
    :func:`~frccad.generators.rollers.roller`, and the same for every roller. ``drive`` turns roller number
    ``driven``, counted from 1; its ``motor_at`` is measured from that roller. The belts between the rollers
    run outside the start plate and the drive outside the end plate. ``spare`` leaves room on the first roller
    for one more belt in lane 2, which you must then put there with :func:`link_rollers`. With an idler in
    ``link``, each belt gets one on the side that is given there, seen from the roller that drives it.
    """
    if not headings:
        raise ValueError("headings needs one direction for each roller after the first")
    if not 1 <= driven <= len(headings) + 1:
        raise ValueError(f"driven={driven}, but there are {len(headings) + 1} rollers, counted from 1")
    centres: list[Point] = [(0.0, 0.0)]
    for heading in headings:
        (x, y), a = centres[-1], math.radians(heading)
        centres.append((x + link.spacing * math.cos(a), y + link.spacing * math.sin(a)))
    for (i, p), (j, q) in combinations(enumerate(centres, 1), 2):
        if math.dist(p, q) < link.spacing - 1e-6:
            raise ValueError(
                f"the row folds back: rollers {i} and {j} are only {math.dist(p, q):.1f} mm apart"
            )
    gap = _between(assembly, start, end)
    plate = max(_thickness(start), _thickness(end))
    lanes = [1 + i % 2 for i in range(len(headings))]  # belts that share a roller run side by side
    nodes = []
    for i, (x, y) in enumerate(centres):
        unit = roller(
            gap=gap, carries=carries, at=at, plate=plate, name=f"{name} {i + 1}",
            start_outboard=link.room(2 if spare and i == 0 else max(lanes[max(i - 1, 0) : i + 1])),
            outboard=drive.width if drive and i == driven - 1 else 0.0,
        )  # fmt: skip
        nodes.append(assembly.add(unit, f"{name}{i + 1}"))
        hang(assembly, nodes[-1], start.shifted(x=x, y=y), Ref(end.node, end.name))
    if drive:
        drive.install(assembly, nodes[driven - 1], Ref(end.node, end.name), turn=turn, name=f"{name}_drive")
    belts: dict[int, Node] = {}
    # Before the driven roller the second one of a pair drives, so the loose run is on the other side.
    other: dict[IdlerSide, IdlerSide] = {1: -1, -1: 1, 0: 0}
    for i in sorted(range(len(lanes)), key=lanes.__getitem__):  # lane 1 first, so that no spacer fills it
        side = link.idler if i + 1 >= driven else other[link.idler]
        belts[i] = link_rollers(
            assembly, nodes[i], nodes[i + 1], replace(link, idler=side), lane=lanes[i], plate=start.node,
            name=f"{name}_link{i + 1}",
        )  # fmt: skip
    linked = tuple(belts[i] for i in range(len(lanes)))
    return Row(tuple(nodes), linked, tuple(centres), tuple(headings), link, start, end, gap)


def _between(assembly: Assembly, start: Ref, end: Ref) -> float:
    """The distance from one plate's inside face to the other's."""
    here = assembly.locate(start.node) @ start.frame
    face = assembly.locate(end.node) @ end.node.item.interface(end.name).frame
    gap = here.inverse().point(face.origin)[2]
    if here.axis_offset(face)[1] > 0.05 or gap <= 0:
        raise ValueError(f"{start} and {end} must be two parallel faces that look at each other")
    return gap


def _thickness(ref: Ref) -> float:
    if not isinstance(ref.node.item, Plate):
        raise TypeError(f"{ref.node.name} must be a Plate, because the rollers' bearings go in it")
    return ref.node.item.thickness


# The way a piece takes -------------------------------------------------------------------------------------


@dataclass(frozen=True)
class Channel:
    """The space between a row and the wall opposite it. It makes nothing; :func:`wall` does.

    ``piece`` is the ball's diameter and ``squeeze`` how much narrower the channel is than the ball. The
    squeeze has to be tried out for each game piece. ``side`` is where the wall is, looking along the row;
    at a bend it must be on the outside. ``lead_in`` and ``lead_out`` are how far the wall goes on before
    the first roller and after the last. ``lead_in`` for a hopper comes from :func:`hopper_lead_in`.
    """

    row: Row
    piece: float
    squeeze: float
    side: Side = "right"
    lead_in: float = 0.0
    lead_out: float = 0.0

    def __post_init__(self) -> None:
        most = longest_spacing(piece=self.piece, squeeze=self.squeeze, wheel=self.row.wheel)
        if self.row.link.spacing > most + 1e-6:
            raise ValueError(
                f"a piece would stop between two rollers: they are {self.row.link.spacing:.1f} mm apart, and "
                f"with a {self.squeeze:.1f} mm squeeze it needs them within {most:.1f} mm. Put the rollers "
                "closer together, squeeze more, or use bigger wheels"
            )
        for turn in self.bends:
            if turn * self.out > 0:
                raise ValueError(
                    f"the wall is on the inside of a {abs(turn):g} degree bend; put it on the other side"
                )

    @property
    def out(self) -> int:
        """+1 when the wall is on the left of the row, -1 when it is on the right."""
        return 1 if self.side == "left" else -1

    @property
    def bends(self) -> tuple[float, ...]:
        """How far the row turns at each roller between two others. Positive is to the left."""
        return tuple((b - a + 180) % 360 - 180 for a, b in pairwise(self.row.headings))

    @property
    def reach(self) -> float:
        """From a roller's axis to the wall."""
        return self.row.wheel / 2 + self.piece - self.squeeze

    def runs(self) -> list[tuple[int, int, float]]:
        """The straight parts: (first roller, last roller, heading), with rollers counted from 0."""
        out, i = [], 0
        for heading, group in groupby(self.row.headings):
            n = len(list(group))
            out.append((i, i + n, heading))
            i += n
        return out

    def beside(self, roller: int, heading: float, along: float, out: float) -> Point:
        """The point ``along`` mm further than a roller, and ``out`` mm from the row towards the wall."""
        (x, y), a = self.row.centres[roller], math.radians(heading)
        ux, uy = math.cos(a), math.sin(a)
        return x + along * ux - self.out * out * uy, y + along * uy + self.out * out * ux

    def path(self, *, before: float = 0.0, after: float = 0.0, step: float = 5.0) -> list[Point]:
        """Where the middle of a ball goes while it touches the wall.

        It starts ``before`` mm ahead of the first roller, such as ``hopper.rest``, and ends ``after`` mm past
        the last one.
        """
        out: list[Point] = []
        middle = self.reach - self.piece / 2
        runs = self.runs()
        for k, (i, j, heading) in enumerate(runs):
            a = self.beside(i, heading, -before if k == 0 else 0.0, middle)
            b = self.beside(j, heading, after if k == len(runs) - 1 else 0.0, middle)
            out += _line_of(a, b, step)
            if k < len(runs) - 1:
                bend = self.bends[j - 1]
                n = math.ceil(math.radians(abs(bend)) * middle / step)
                out += [self.beside(j, heading + bend * m / n, 0.0, middle) for m in range(1, n)]
        return out


def _line_of(a: Point, b: Point, step: float) -> list[Point]:
    n = max(1, math.ceil(math.dist(a, b) / step))
    return [(a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n) for i in range(n + 1)]


# Walls -----------------------------------------------------------------------------------------------------


def flat_wall(
    assembly: Assembly,
    start: Ref,
    end: Ref,
    line: tuple[Point, Point],
    *,
    thickness: float = inch(0.125),
    every: float = inch(6),
    name: str = "wall",
) -> Node:
    """A polycarbonate sheet between two side plates, on tubes that hold it from behind.

    ``line`` runs from one end of the sheet to the other in the x and y of ``start``, a point on the first
    plate's inside face. **Pieces are on the left of it.** The tubes are ``every`` mm apart or less. Each is
    screwed between the plates, and holds the sheet with a screw at each end, close to the plates where a ball
    does not reach. Returns the sheet; the tubes are ``{name}_tube1`` and so on.
    """
    (x0, y0), (x1, y1) = line
    length, heading = math.dist(*line), math.degrees(math.atan2(y1 - y0, x1 - x0))
    if length < 2 * SHEET_END + TUBES_APART:
        raise ValueError(
            f"{name} is {length:.0f} mm long; it needs {2 * SHEET_END + TUBES_APART:.0f} for two tubes"
        )
    n = math.ceil((length - 2 * SHEET_END) / every - 1e-9)
    along = [SHEET_END + (length - 2 * SHEET_END) * i / n for i in range(n + 1)]
    width = _between(assembly, start, end) - SHEET_ROOM
    sheet = Plate(thickness=thickness, size=(length, width), material="polycarbonate", name=_title(name))
    ux, uy = (x1 - x0) / length, (y1 - y0) / length
    seats = [
        _Seat("bottom", s - length / 2, (x0 + ux * s, y0 + uy * s), heading) for s in along
    ]  # fmt: skip
    return _hold(assembly, start, end, sheet, seats, name)


def curved_wall(
    assembly: Assembly,
    start: Ref,
    end: Ref,
    *,
    centre: Point,
    radius: float,
    angles: tuple[float, float],
    thickness: float = inch(0.0625),
    name: str = "curve",
) -> Node:
    """A polycarbonate sheet sprung into part of a circle, on tubes behind it. Pieces are on the hollow side.

    ``centre`` is in the x and y of ``start``, and ``radius`` runs from it to the hollow side. ``angles`` are
    where the sheet begins and ends, the smaller one first. A thick sheet cannot take a tight curve:
    see :func:`~frccad.parts.curved_sheet.tightest_curve`. How round the sheet is between two tubes is not
    calculated. Make it from ``as_cut()``, the flat sheet.
    """
    arc = angles[1] - angles[0]
    margin, shortest = (math.degrees(mm / radius) for mm in (SHEET_END, 2 * SHEET_END + TUBES_APART))
    if arc < shortest:
        raise ValueError(f"{name} turns only {arc:.0f} degrees; it needs {shortest:.0f} for two tubes")
    n = math.ceil((arc - 2 * margin) / CURVE_STEP - 1e-9)
    stations = [margin + (arc - 2 * margin) * i / n for i in range(n + 1)]  # degrees from its first end
    sheet = CurvedSheet(
        stretches=(Bend(radius, arc),), thickness=thickness, flat=FLAT / 2,
        rows=tuple(math.radians(s) * (radius + thickness / 2) for s in stations),
        width=_between(assembly, start, end) - SHEET_ROOM, name=_title(name),
    )  # fmt: skip
    seats = []
    for i, station in enumerate(stations, 1):
        a = math.radians(angles[0] + station)
        spot = centre[0] + radius * math.cos(a), centre[1] + radius * math.sin(a)
        seats.append(_Seat(f"back{i}", 0.0, spot, angles[0] + station + 90))
    return _hold(assembly, start, end, sheet, seats, name)


def _title(name: str) -> str:
    return name.replace("_", " ").capitalize()


@dataclass(frozen=True, slots=True)
class _Seat:
    """Where a sheet lies on a tube."""

    face: str  # of the sheet, at its back
    x: float  # on that face
    spot: Point  # the same place on the pieces' side, in x and y of the start plate
    heading: float  # of the sheet there, with the pieces on its left


def _hold(
    assembly: Assembly, start: Ref, end: Ref, sheet: Plate | CurvedSheet, seats: Sequence[_Seat], name: str
) -> Node:
    node, gap = assembly.add(sheet, name), _between(assembly, start, end)
    for i, seat in enumerate(seats, 1):
        a, back = math.radians(seat.heading), sheet.thickness + TUBE_DEEP / 2
        spot = start.shifted(x=seat.spot[0] + back * math.sin(a), y=seat.spot[1] - back * math.cos(a))
        label = f"{name}_tube{i}"
        tube = brace(
            assembly, spot.turned(seat.heading), Ref(end.node, end.name), height=TUBE_DEEP, wall=inch(0.0625),
            name=label,
        )  # fmt: skip
        behind = node[seat.face].shifted(x=seat.x)
        assembly.mount(behind, tube["top"].shifted(x=gap / 2), turn=90)  # a brace's top looks to the left
        toward = assembly.locate(tube).z_axis
        for plug in (assembly.nodes[f"{label}_{which}_plug"] for which in ("start", "end")):
            up = max(
                ("top", "bottom"),
                key=lambda f, p=plug: _dot((assembly.locate(p) @ p[f].frame).z_axis, toward),
            )
            fasten(assembly, plug[up], [tube, node], head="button", reason=_title(name).lower())
    return node


def _dot(a: tuple[float, float, float], b: tuple[float, float, float]) -> float:
    return sum(p * q for p, q in zip(a, b, strict=True))


def wall(
    assembly: Assembly,
    channel: Channel,
    *,
    thickness: float = inch(0.125),
    curve_thickness: float = inch(0.0625),
    name: str = "wall",
) -> list[Node]:
    """The wall opposite a row: a flat sheet beside each straight part, and a curved one round each bend.

    A bend's wall keeps the same distance from the roller there, so the squeeze is the same all the way.
    """
    row, runs, out = channel.row, channel.runs(), []
    side = 90.0 * channel.out  # from the heading to the wall
    for k, (i, j, heading) in enumerate(runs):
        first, last = k == 0, k == len(runs) - 1
        a = channel.beside(i, heading, -channel.lead_in if first else JOINT / 2, channel.reach)
        b = channel.beside(j, heading, channel.lead_out if last else -JOINT / 2, channel.reach)
        line = (a, b) if channel.side == "right" else (b, a)
        out.append(
            flat_wall(assembly, row.start, row.end, line, thickness=thickness, name=f"{name}{len(out) + 1}")
        )
        if not last:
            space = math.degrees(JOINT / 2 / channel.reach)
            ends = sorted((heading + side, heading + side + channel.bends[j - 1]))
            out.append(
                curved_wall(
                    assembly, row.start, row.end, centre=row.centres[j], radius=channel.reach,
                    angles=(ends[0] + space, ends[1] - space), thickness=curve_thickness,
                    name=f"{name}{len(out) + 1}",
                )
            )  # fmt: skip
    return out


@dataclass(frozen=True)
class Hopper:
    """Walls between the side plates. ``path`` is how a ball rolls down the floor to its resting place, which
    is ``rest`` mm ahead of the first roller."""

    floor: Node
    front: Node
    path: tuple[Point, ...]
    rest: float
    back: Node | None = None

    @property
    def sheets(self) -> list[Node]:
        return [n for n in (self.floor, self.front, self.back) if n]


def _hopper_sheet(
    assembly: Assembly, channel: Channel, ends: tuple[Point, Point], thickness: float, name: str
) -> Node:
    """A sheet between two points, each given as mm along the row from its first roller, and mm above the
    channel's wall. Its tubes are far apart, because only the weight of the pieces pushes on it."""
    heading = channel.row.headings[0]
    p, q = (channel.beside(0, heading, u, channel.reach - v) for u, v in ends)
    line = (p, q) if channel.side == "right" else (q, p)
    return flat_wall(
        assembly, channel.row.start, channel.row.end, line, thickness=thickness, every=inch(9), name=name
    )


def hopper(
    assembly: Assembly,
    channel: Channel,
    *,
    slope: float,
    height: float,
    thickness: float = inch(0.125),
    name: str = "hopper",
) -> Hopper:
    """The walls of a hopper that feeds a channel whose wall lies level under the first roller.

    The floor slopes down to the start of the channel's wall, at ``slope`` degrees to it, and the front wall
    stands over the first roller. Both end ``height`` mm above the channel's wall. The two side plates are the
    hopper's other walls, so make them that high too. A ball at rest at the bottom touches the first roller.

    **This is for balls that arrive one at a time.** A heap jams in it: the balls push on each other and form
    an arch between the still floor and the still front wall. Use :func:`driven_hopper` for a heap.
    """
    heading = channel.row.headings[0]
    need = hopper_lead_in(piece=channel.piece, squeeze=channel.squeeze, wheel=channel.row.wheel, slope=slope)
    if abs(channel.lead_in - need) > 0.5:
        raise ValueError(f"give the channel lead_in={need:.1f} for a hopper that slopes {slope:g} degrees")
    over = channel.reach + channel.row.wheel / 2 + OVER_ROLLER
    if height < over + 2 * SHEET_END + TUBES_APART:
        raise ValueError(f"the hopper must be at least {over + 2 * SHEET_END + TUBES_APART:.0f} mm high")
    t, a = height, math.radians(slope)

    def sheet(label: str, p: Point, q: Point) -> Node:
        return _hopper_sheet(assembly, channel, (p, q), thickness, f"{name}_{label}")

    gone = JOINT * math.cos(a), JOINT * math.sin(a)
    floor = sheet("floor", (-need - t / math.tan(a), t), (-need - gone[0], gone[1]))
    front = sheet("front", (0.0, over), (0.0, t))
    # The ball's middle runs beside the floor, half a ball from it, down to the corner.
    r = channel.piece / 2
    rest = -need + r * math.tan(a / 2)
    top = (t - r * math.cos(a) - r) / math.sin(a)  # along the slope, as far as the floor goes beside the ball
    upper, lower = (
        channel.beside(0, heading, rest - d * math.cos(a), channel.reach - r - d * math.sin(a))
        for d in (top, 0)
    )
    return Hopper(floor, front, tuple(_line_of(upper, lower, 5.0)), -rest)


def floor_rollers(
    assembly: Assembly,
    channel: Channel,
    *,
    slope: float,
    torque_nm: float,
    speed_rpm: float,
    count: int = 3,
    drive: RollerDrive | None = None,
    driven: int = 2,
    front: bool = False,
    availability: Availability | None = None,
    name: str = "floor",
) -> Row:
    """Driven rollers under the balls, from the end of a channel's wall up at ``slope`` degrees.

    They are the lower part of a hopper's floor, and carry the heap to the first roller of the channel. Each
    is a tube with a silicone sleeve, as wide as the space between the plates. **They must turn the other way
    from the channel's rollers**, because the balls lie on top of them, so they need their own motor. Finish
    the hopper with :func:`driven_hopper`. ``drive`` and ``driven`` are as in :func:`roller_row`. ``front``
    leaves room on the first roller for the chain to :func:`front_rollers`, which you must then add.
    """
    gap, a = channel.row.gap, math.radians(slope)
    drum = Drum(length=gap - 2 * (flange_thickness() + END_ROOM), sleeve=True)
    under = drum.touch_diameter / 2
    link = plan_link(spacing=FLOOR_APART, torque_nm=torque_nm, speed_rpm=speed_rpm, availability=availability)
    x, y = channel.beside(
        0, channel.row.headings[0],
        -channel.lead_in - FLOOR_FIRST * math.cos(a) - under * math.sin(a),
        channel.reach - FLOOR_FIRST * math.sin(a) + under * math.cos(a),
    )  # fmt: skip
    back = channel.row.headings[0] + 180 + channel.out * slope
    return roller_row(
        assembly, channel.row.spot(x, y), channel.row.end, link=link, headings=[back] * (count - 1),
        carries=[drum], drive=drive, driven=driven, spare=front, name=name,
    )  # fmt: skip


def front_rollers(
    assembly: Assembly,
    channel: Channel,
    floor: Row,
    *,
    torque_nm: float,
    speed_rpm: float,
    lean: float = 15.0,
    count: int = 3,
    availability: Availability | None = None,
    name: str = "front",
) -> Row:
    """Driven rollers in a hopper's front wall, over the first roller of the channel.

    A long chain from the first of the :func:`floor_rollers` turns them, so make those with ``front=True``.
    They turn the same way as the floor's, so their side toward the heap **moves up**. An arch over the
    entrance has one foot on this wall, and that foot is lifted away. Do not turn them the other way: in
    simulation, rollers that pressed the heap down into the entrance jammed it more often than none at all.

    ``lean`` is how far the wall leans over the heap, in degrees, and must be the same in
    :func:`driven_hopper`, which puts a still sheet above them. With an upright wall the chain touches the end
    of the channel's first roller, as the interference check then says.
    """
    first_under = floor.rollers[0].item
    assert isinstance(first_under, Roller)
    if first_under.start_outboard < floor.link.room(2) - 1e-6:
        raise ValueError("make the floor_rollers(...) with front=True, so that the chain has room on them")
    if channel.row.link.lane > floor.link.lane + 0.05:
        raise ValueError(
            f"the chain to the front rollers would rub on the channel's {channel.row.link.option.kind}: that "
            f"takes {channel.row.link.lane:.1f} mm of shaft, and the floor's {floor.link.lane:.1f} mm. Link "
            'the channel with plan_link(..., kinds=["chain"])'
        )
    r, a, heading = floor.wheel / 2, math.radians(lean), channel.row.headings[0]
    up, out = (
        (-math.sin(a), math.cos(a)),
        (math.cos(a), math.sin(a)),
    )  # along the wall, and away from the heap
    foot = 0.0, channel.reach + channel.row.wheel / 2 + OVER_ROLLER
    base = [f + FRONT_FIRST * u + (r - FRONT_PROUD) * o for f, u, o in zip(foot, up, out, strict=True)]
    slope = math.radians(abs((floor.headings[0] - heading) % 360 - 180))
    under = (
        -channel.lead_in - FLOOR_FIRST * math.cos(slope) - r * math.sin(slope),
        FLOOR_FIRST * math.sin(slope) - r * math.cos(slope),
    )
    # The chain has a fixed length: slide the first roller down the wall until it is tight.
    chain = plan_link(
        spacing=math.dist(base, under), torque_nm=torque_nm, speed_rpm=speed_rpm, beside=floor.link,
        availability=availability,
    )  # fmt: skip
    away = [b - u for b, u in zip(base, under, strict=True)]
    along = away[0] * up[0] + away[1] * up[1]
    down = along - math.sqrt(along**2 - away[0] ** 2 - away[1] ** 2 + chain.spacing**2)
    first, second = (
        channel.beside(0, heading, base[0] + s * up[0], channel.reach - base[1] - s * up[1])
        for s in (-down, -down + 1.0)
    )
    rising = math.degrees(math.atan2(second[1] - first[1], second[0] - first[0]))
    row = roller_row(
        assembly, channel.row.spot(*first), channel.row.end, link=floor.link, headings=[rising] * (count - 1),
        carries=[Drum(length=channel.row.gap - 2 * (flange_thickness() + END_ROOM), sleeve=True)], spare=True,
        name=name,
    )  # fmt: skip
    link_rollers(assembly, floor.rollers[0], row.rollers[0], chain, lane=2, name=f"{name}_chain")
    return row


def driven_hopper(
    assembly: Assembly,
    channel: Channel,
    floor: Row,
    *,
    length: float,
    height: float,
    front: Row | None = None,
    lean: float = 15.0,
    slope: float = 35.0,
    thickness: float = inch(0.125),
    name: str = "hopper",
) -> Hopper:
    """The walls of a hopper that holds a heap of balls over :func:`floor_rollers`.

    ``length`` is from the end of the channel's wall to the back wall, and ``height`` is above the channel's
    wall. Behind the last floor roller a still sheet rises at ``slope`` degrees to the back wall. The front
    wall leans ``lean`` degrees over the heap, so the hopper gets wider on the way down. The side plates are
    the other two walls. ``front`` is what :func:`front_rollers` made: the still sheet then starts above them.

    All of this is there against arches. An arch needs two still feet. Under it the floor moves, and with
    ``front`` the wall before it moves as well. Without those it holds only a few balls: a deep heap jams.
    Whether it is enough depends on grip that nobody has measured: simulate it, as docs/guides/simulation.md
    shows.
    """
    heading, r = channel.row.headings[0], channel.piece / 2
    last, first = floor.centres[-1], floor.centres[0]
    run = math.dist(first, last)
    # The angle of the row of rollers to the wall. They lie on a line through the end of the wall.
    a = math.radians(abs((floor.headings[0] - heading) % 360 - 180))
    need = hopper_lead_in(
        piece=channel.piece, squeeze=channel.squeeze, wheel=channel.row.wheel, slope=math.degrees(a)
    )
    if abs(channel.lead_in - need) > 0.5:
        raise ValueError(
            f"give the channel lead_in={need:.1f} for floor rollers that slope {math.degrees(a):g} degrees"
        )
    over, tilt = channel.reach + channel.row.wheel / 2 + OVER_ROLLER, math.radians(lean)
    lowest = _above(channel, front, over, tilt) if front else 0.0  # end of the front sheet, along the wall
    s, rise = FLOOR_FIRST + run + floor.wheel / 2 + SHEET_BEHIND, math.radians(slope)
    foot = -need - s * math.cos(a), s * math.sin(a) - SHEET_BELOW
    top = -need - length, foot[1] + (foot[0] + need + length) * math.tan(rise)
    shortest = 2 * SHEET_END + TUBES_APART
    high = shortest + max(over + lowest * math.cos(tilt), top[1])
    if foot[0] - top[0] < shortest * math.cos(rise) or height < high:
        raise ValueError(
            f"this hopper needs length={s * math.cos(a) + shortest * math.cos(rise):.0f} or more, "
            f"and height={high:.0f} or more"
        )

    def sheet(label: str, p: Point, q: Point) -> Node:
        return _hopper_sheet(assembly, channel, (p, q), thickness, f"{name}_{label}")

    still = sheet("floor", (top[0], top[1]), foot)
    back = sheet("back", (top[0], height), (top[0], top[1] + SHEET_BELOW))
    low = -lowest * math.sin(tilt), over + lowest * math.cos(tilt)
    over_front = sheet("front", low, (-(height - over) * math.tan(tilt), height))
    rest = -need + r * math.tan(a / 2)
    up = s - r * math.tan(a / 2)
    ends = [
        channel.beside(0, heading, rest - d * math.cos(a), channel.reach - r - d * math.sin(a))
        for d in (up, 0.0)
    ]
    return Hopper(still, over_front, tuple(_line_of(ends[0], ends[1], 5.0)), -rest, back)


def _above(channel: Channel, front: Row, over: float, tilt: float) -> float:
    """How far up a front wall the sheet over its rollers starts. The wall goes up from ``over``."""
    x0, y0, _ = channel.row.start.frame.inverse().point(front.start.frame.origin)
    x, y = x0 + front.centres[-1][0], y0 + front.centres[-1][1]
    a = math.radians(channel.row.headings[0])
    u = x * math.cos(a) + y * math.sin(a)
    v = channel.reach - channel.out * (y * math.cos(a) - x * math.sin(a)) - over
    if abs(u * math.cos(tilt) + v * math.sin(tilt) - front.wheel / 2 + FRONT_PROUD) > 0.5:
        raise ValueError(f"make front_rollers(...) with the same lean={math.degrees(tilt):g} as this wall")
    return v * math.cos(tilt) - u * math.sin(tilt) + front.wheel / 2 + SHEET_BEHIND


# Trying it with a piece ------------------------------------------------------------------------------------


@dataclass(frozen=True, slots=True)
class Step:
    """What a piece touches at one place: the wheels that drive it, and anything else, which is in its way."""

    at: Point
    wheels: tuple[str, ...]
    blocked_by: tuple[str, ...]


def walk(assembly: Assembly, row: Row, piece: Part, path: Sequence[Point], *, across: float) -> list[Step]:
    """Carry a piece along a path and note what it touches. ``across`` is its distance from the start plate.

    The piece keeps its shape, so it overlaps the wheels that squeeze it. It touches the walls without
    overlapping them. :func:`trouble` puts the answer in words.
    """
    base = assembly.locate(row.start.node) @ row.start.frame
    parts = [p for p in assembly.parts() if p.part.origin is not Origin.REFERENCE]
    scene, soft = Scene(), {n.name: _driving(n) for n in row.rollers}
    boxes = scene.boxes(parts)
    out = []
    for x, y in path:
        placed = Placed("piece", piece, base @ Frame.at(x, y, across), row.start.node, (), frozenset())
        low, high = scene.boxes([placed])[0].reshape(2, 3)
        near = [i for i, b in enumerate(boxes) if all(b[:3] < high) and all(b[3:] > low)]
        found = find_overlaps(
            [*parts, placed], scene=scene, pairs=[(i, len(parts)) for i in near], exact=False
        )
        hits = sorted(o.a for o in found)
        wheels = tuple(h for h in hits if h.partition("/")[2] in soft.get(h.partition("/")[0], ()))
        out.append(Step((x, y), wheels, tuple(h for h in hits if h not in wheels)))
    return out


def _driving(node: Node) -> set[str]:
    """The parts of a roller that are meant to touch a piece. A drum's tube covers its hubs and the shaft."""
    assert isinstance(node.item, Roller)
    drums = {n for n in node.item.nodes if n.startswith("drum")}
    wheels = {n for n in node.item.nodes if n.startswith("wheel") and "_" not in n}
    return drums | wheels | ({"shaft"} if drums else set())


def trouble(steps: Sequence[Step]) -> list[str]:
    """Where nothing drives the piece, and where something stops it. Empty when the way is clear."""
    out = []
    for text, group in groupby(steps, key=_complaint):
        if text:
            places = [s.at for s in group]
            (x0, y0), (x1, y1) = places[0], places[-1]
            out.append(f"from ({x0:.0f}, {y0:.0f}) to ({x1:.0f}, {y1:.0f}) {text}")
    return out


def _complaint(step: Step) -> str:
    if step.blocked_by:
        return f"the piece runs into {', '.join(step.blocked_by)}"
    return "" if step.wheels else "no roller touches the piece"
