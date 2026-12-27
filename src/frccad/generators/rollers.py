"""Rollers on 1/2 in hex shaft between two side plates, and a motor that drives one by belt or chain.

    from frccad.generators.rollers import Drum, hang, plan_drive, roller

    drive = plan_drive(speed_rpm=1200, torque_nm=1.5, motor_at=(90, 60))   # REV gearbox and belt that fit
    front = a.add(roller(gap=inch(20), carries=[wheel] * 5, outboard=drive.width), "front")
    hang(a, front, left["top"].shifted(x=40, y=0), right["bottom"])        # drills both bearing holes
    drive.install(a, front, right["bottom"])                               # gearbox, pulleys, belt, screws

``carries`` mixes wheels and :class:`Drum` rollers in any order on one shaft. Spacers are cut to fill the gaps
exactly, so nothing slides. In a roller's own coordinates the shaft runs along +Z, z=0 is the inside face of
the ``start`` plate and z=gap the inside face of the ``end`` plate, which is the side the drive is on.

The bearings have their flanges on the inside, so the plates trap them. A collar outside each plate stops the
shaft. Spacers touch only the bearings' inner rings.

The drive includes a small outer plate with a bearing for the far end of the gearbox's shaft; see
:mod:`frccad.generators.drives`.
"""

from __future__ import annotations

from collections.abc import Callable, Sequence
from dataclasses import dataclass
from itertools import pairwise
from typing import TYPE_CHECKING

from frccad.calc.flywheel import inertia_of, total_inertia
from frccad.calc.rollers import rpm_for_surface_speed, surface_speed_m_s
from frccad.core.assembly import Assembly, Node, Ref
from frccad.core.frames import Frame
from frccad.core.interfaces import Profile
from frccad.core.part import Part
from frccad.generators.drives import (
    HEAD_ROOM,
    SHIM,
    THIN,
    GearedDrive,
    along_shaft,
    crossing,
    drillable,
    flange_thickness,
    height_above,
    hex_spacer,
    peak_torque_nm,
    pick_together,
)
from frccad.generators.idlers import Side, Tightened, with_room
from frccad.parts.bearings import half_hex_bearing
from frccad.parts.collars import HALF_HEX, Collar, read_bore
from frccad.parts.rollers import RollerHub, RollerTube, SiliconeSleeve
from frccad.parts.stock import HexShaft
from frccad.parts.wheels import Wheel, WheelHub
from frccad.select.transmission import Availability, DriveChoice, DriveOption, Kind, select_drive
from frccad.units import inch
from frccad.values import Sourced

if TYPE_CHECKING:
    from frccad.parts.planetary import Use

END_ROOM = 3.0  # mm between a bearing's flange and the first thing that turns
TAIL = 2.0  # mm of shaft past the collar
MAXHUB = "REV-21-2037-PK2"  # aluminium, one in each side of a wheel


@dataclass(frozen=True, kw_only=True)
class Drum:
    """A plain tube roller on two hubs. ``length`` includes both hub flanges.

    The default is the Thrifty Bot live-axle kit. For another tube give its sizes, and a ``hub`` whose
    ``plug`` fits it. The radial screws that hold the hubs in the tube are not modelled, because their
    position is not published.
    """

    length: float
    tube: str = "ttb.polycarbonate-tube"
    outside_diameter: float = 0.0
    inside_diameter: float = 0.0
    sleeve: bool = False
    hub: Callable[[], Part] = RollerHub

    def build(self) -> tuple[RollerTube, Part, SiliconeSleeve | None]:
        hub = self.hub()
        flange = hub.interface("plug").frame.origin[2]
        tube = RollerTube(
            stock_id=self.tube, length=self.length - 2 * flange,
            outside_diameter=self.outside_diameter, inside_diameter=self.inside_diameter,
        )  # fmt: skip
        sleeve = SiliconeSleeve(over=tube.outside_diameter, length=tube.length) if self.sleeve else None
        return tube, hub, sleeve

    @property
    def touch_diameter(self) -> float:
        """Of the surface that touches the piece: the sleeve, or the bare tube."""
        tube, _, sleeve = self.build()
        return (sleeve or tube).outside_diameter


class Roller(Assembly):
    """A finished roller. Interfaces: ``axis`` (the shaft), ``start`` and ``end`` (the bearing flanges)."""

    def __init__(self, name: str, *, gap: float, plate: float) -> None:
        super().__init__(name)
        self.gap, self.plate = gap, plate
        self.touch_diameters: list[float] = []  # of each thing carried, in order
        self.shaft_start = 0.0  # where the shaft's start end is, in the roller's own coordinates
        self.outboard_at = 0.0  # where the room for the drive starts, likewise
        self.outboard = 0.0
        self.start_outboard = 0.0  # the same outside the start plate, for belts to other rollers

    @property
    def start_outboard_at(self) -> float:
        """Where the room outside the start plate begins. It runs from here towards the start of the shaft."""
        return -(self.plate + HEAD_ROOM)

    @property
    def touch_diameter(self) -> float:
        """The biggest diameter on the shaft, before any squeeze."""
        return max(self.touch_diameters)

    def rpm_for(self, speed_m_s: float) -> float:
        """Shaft speed at which the biggest wheel's surface moves at ``speed_m_s``."""
        return rpm_for_surface_speed(diameter=self.touch_diameter, speed_m_s=speed_m_s)

    def surface_speeds_m_s(self, rpm: float) -> list[float]:
        """One for each thing carried. They differ when the diameters do, which scrubs the game piece."""
        return [surface_speed_m_s(diameter=d, rpm=rpm) for d in self.touch_diameters]

    def inertia(self) -> Sourced:
        """Of everything that turns, about the shaft, in kg-m^2. Unknown when any part's is unknown."""
        turning = (p for n, p in self._parts() if not n.endswith("_bearing"))
        return total_inertia(inertia_of(p) for p in turning)

    def _parts(self) -> list[tuple[str, Part]]:
        return [(n.name, n.item) for n in self.nodes.values() if isinstance(n.item, Part)]


def roller(
    *,
    gap: float,
    carries: Sequence[Wheel | Drum],
    at: Sequence[float] | None = None,
    plate: float = inch(0.25),
    outboard: float = 0.0,
    start_outboard: float = 0.0,
    play: float = 0.5,
    spacer_material: str = "PETG",
    name: str = "roller",
) -> Roller:
    """A shaft with bearings, collars, spacers and whatever it ``carries``.

    ``gap`` is the distance between the inside faces of the side plates and ``plate`` their thickness; for a
    1x2 tube used as a side, give the tube's full depth. ``at`` places the middle of each thing carried, from
    the start plate; without it they are spread from plate to plate with equal gaps. ``outboard`` is the
    length of shaft wanted outside the end plate for a pulley or sprocket, and ``start_outboard`` the same
    outside the start plate; see :func:`frccad.generators.conveyor.link_rollers`. ``play`` is how far the
    stack may slide between the bearings: with none, the bearings bind when the plates are bolted up.
    """
    bearing, collar = half_hex_bearing(), Collar(component_id="rev.half-hex-shaft-collar", part_number=COLLAR)
    seat = flange_thickness()
    body = bearing.width - seat
    outside = max(plate, body)

    unit = Roller(name, gap=gap, plate=plate)
    sizes = [_length(c) for c in carries]
    middles = _middles(gap, seat, sizes, at)
    unit.start_outboard = start_outboard
    near = plate + HEAD_ROOM + start_outboard + THIN if start_outboard else outside + SHIM
    unit.shaft_start = -(near + collar.length + TAIL)
    unit.outboard_at = gap + (plate + HEAD_ROOM if outboard else outside + SHIM)
    unit.outboard = outboard
    end = unit.outboard_at + outboard + (THIN if outboard else 0.0) + collar.length + TAIL
    shaft = unit.add(HexShaft(length=end - unit.shaft_start), "shaft", at=Frame.at(z=unit.shaft_start))

    def put(part: Part, label: str, z: float, *, flip: bool = False, tags: set[str] | None = None) -> Node:
        node = unit.add(part, label, tags=tags)
        unit.on_shaft(node["bore"], shaft["axis"], at=z - unit.shaft_start, flip=flip)
        return node

    def fill(label: str, z0: float, z1: float) -> None:
        if z1 - z0 > 0.01:
            put(hex_spacer(z1 - z0, spacer_material), label, z0)

    unit.expose("axis", shaft["axis"])
    unit.expose("start", put(bearing, "start_bearing", -body)["mount"])
    unit.expose("end", put(half_hex_bearing(), "end_bearing", gap + body, flip=True)["mount"])

    here = seat
    for i, (item, size, middle) in enumerate(zip(carries, sizes, middles, strict=True), 1):
        fill(f"spacer{i}", here, middle - size / 2)
        unit.touch_diameters.append(_carry(unit, put, item, i, middle - size / 2))
        here = middle + size / 2
    fill(f"spacer{len(sizes) + 1}", here, gap - seat - play)

    fill("start_shim", unit.start_outboard_at if start_outboard else -near, -body)
    put(collar, "start_collar", -(near + collar.length))
    fill("end_shim", gap + body, unit.outboard_at)
    put(collar, "end_collar", end - TAIL - collar.length)
    return unit


COLLAR = "REV-21-2900-PK4"


def _length(item: Wheel | Drum) -> float:
    return item.length


def _middles(gap: float, seat: float, sizes: Sequence[float], at: Sequence[float] | None) -> list[float]:
    """Where the middle of each thing goes, or a ValueError that says what does not fit."""
    if not sizes:
        raise ValueError("a roller must carry at least one wheel or Drum")
    first, last = seat + END_ROOM, gap - seat - END_ROOM
    if at is None:
        spare = last - first - sum(sizes)
        if spare < -1e-6:
            raise ValueError(
                f"the wheels are {sum(sizes):.1f} mm long together, and a {gap:.1f} mm gap has room for "
                f"{last - first:.1f} mm"
            )
        between = spare / (len(sizes) - 1) if len(sizes) > 1 else 0.0
        here, middles = first + (0.0 if len(sizes) > 1 else spare / 2), []
        for size in sizes:
            middles.append(here + size / 2)
            here += size + between
    else:
        middles = [float(z) for z in at]
        if len(middles) != len(sizes):
            raise ValueError(f"at= gives {len(middles)} positions for {len(sizes)} things")
    edges = [(m - s / 2, m + s / 2) for m, s in zip(middles, sizes, strict=True)]
    if edges[0][0] < first - 1e-6 or edges[-1][1] > last + 1e-6:
        raise ValueError(
            f"what the shaft carries must lie from {first:.1f} to {last:.1f} mm, to clear the bearings; it "
            f"runs from {edges[0][0]:.1f} to {edges[-1][1]:.1f} mm"
        )
    for i, (a, b) in enumerate(pairwise(edges), 1):
        space = b[0] - a[1]
        if space < -1e-6:
            raise ValueError(f"things {i} and {i + 1} on the shaft overlap by {-space:.1f} mm")
        if 0.01 < space < THIN:
            raise ValueError(
                f"the spacer between things {i} and {i + 1} would be {space:.2f} mm thick; leave none or "
                f"at least {THIN:g} mm"
            )
    return middles


def _carry(unit: Roller, put: Callable[..., Node], item: Wheel | Drum, i: int, z: float) -> float:
    """Put one wheel or drum on the shaft, starting at ``z``. Returns the diameter that touches the piece."""
    if isinstance(item, Drum):
        tube, hub, sleeve = item.build()
        near = put(hub, f"drum{i}_hub1", z)
        known = isinstance(hub, RollerHub)
        held = {f"retained: {hub.held_by}"} if known else set()
        body = unit.add(tube, f"drum{i}_tube", tags={"load", *held})
        unit.on_shaft(body["bore"], near["plug"])
        far = put(item.hub(), f"drum{i}_hub2", z + item.length, flip=True)
        unit.on_shaft(far["plug"], body["bore"], at=tube.length, flip=True)
        fitting = hub.fitting if known else "nothing says how its hubs are held in the tube: decide that"
        unit.notes.append(f"drum{i}: {fitting}")
        if sleeve is None:
            return tube.outside_diameter
        cover = unit.add(sleeve, f"drum{i}_sleeve")
        unit.on_shaft(cover["bore"], body["axis"], contact="press")
        return sleeve.outside_diameter

    bore = item.bore_size
    if bore.profile in (Profile.HEX, Profile.ROUNDED_HEX):
        put(item, f"wheel{i}", z)
    elif bore == read_bore("MAXSpline"):
        width = item.length
        whole = next((n for n, w in WheelHub.sizes().items() if abs(w - width) < 0.1), None)
        hubs = [(whole, z)] if whole else [(MAXHUB, z), (MAXHUB, z + width - WheelHub.sizes()[MAXHUB])]
        if not whole and width < 2 * WheelHub.sizes()[MAXHUB]:
            raise ValueError(f"{item.label} is too narrow for a hub in each side")
        nodes = [
            put(WheelHub(part_number=n), f"wheel{i}_hub{k}", start) for k, (n, start) in enumerate(hubs, 1)
        ]
        wheel = unit.add(item, f"wheel{i}")
        unit.on_shaft(wheel["bore"], nodes[0]["spline"])
        for (_, start), node in zip(hubs[1:], nodes[1:], strict=True):
            unit.on_shaft(node["spline"], wheel["bore"], at=start - z)
    else:
        raise ValueError(f"{item.label} has no 1/2 in hex or MAXSpline bore, so it cannot go on this shaft")
    return item.diameter


# Between the plates ---------------------------------------------------------------------------------------


def _roller(node: Node) -> Roller:
    if not isinstance(node.item, Roller):
        raise TypeError(f"{node.name} is not a roller; make it with roller(...)")
    return node.item


def hang(assembly: Assembly, roller_node: Node, start: Ref, end: Ref) -> None:
    """Put a roller between two plates, and drill the bearing holes in both.

    ``start`` is the point on the inside face of the start plate where the axis goes. ``end`` names the
    inside face of the other plate; the point on it follows from the axis. Both plates must be placed first.
    """
    unit = _roller(roller_node)
    assembly.mount(roller_node["start"], start)
    far = crossing(assembly, roller_node["axis"], end)
    gap = height_above(assembly, roller_node["axis"], far) + unit.shaft_start
    if abs(gap - unit.gap) > 0.05:
        raise ValueError(
            f"{end} is {gap:.2f} mm from {start}, and the roller was made for a gap of {unit.gap:.2f} mm"
        )
    hole = half_hex_bearing().housing_hole()
    for ref in (start, far):
        x, y, _ = ref.local.origin
        drillable(ref).drill(ref.name, x, y, hole, through="all", reason=f"{roller_node.name} bearing")
    assembly.mount(roller_node["end"], far)


# Drive ----------------------------------------------------------------------------------------------------


@dataclass(frozen=True, kw_only=True)
class RollerDrive(GearedDrive):
    """A gearbox and a belt or chain for a roller. Coordinates are the roller's own."""

    idler: Side = 0  # see plan_drive

    @property
    def width(self) -> float:
        """Shaft length to leave outside the end plate: ``roller(outboard=...)``."""
        return max(along_shaft(self.link.driver.part()), along_shaft(self.link.driven.part()))

    def install(
        self, assembly: Assembly, roller_node: Node, plate: Ref, *, turn: float = 0.0, name: str = "drive"
    ) -> None:
        """Bolt the gearbox to the inside face of the end plate and connect it to the roller outside it."""
        unit, driven = _roller(roller_node), self.link.driven.part()
        if unit.outboard < self.width - 1e-6:
            raise ValueError(
                f"make the roller with outboard={self.width:.2f}: the drive needs that much shaft"
            )
        axis = roller_node["axis"]
        middle = unit.outboard_at + unit.outboard / 2 - unit.gap
        first = self.bolt_on(assembly, axis, plate, middle=middle, turn=turn, name=name)

        def put(part: Part, label: str, z: float) -> Node:
            node = assembly.add(part, f"{name}_{label}")
            assembly.on_shaft(node["bore"], axis, at=z)
            return node

        base = unit.outboard_at - unit.shaft_start
        room = (unit.outboard - along_shaft(driven)) / 2
        if room > THIN:
            put(hex_spacer(room), "inner_spacer", base)
        second = put(driven, "driven", base + room)
        rest = unit.outboard + THIN - room - along_shaft(driven)
        put(hex_spacer(rest), "outer_spacer", base + room + along_shaft(driven))
        link = self.link
        if self.idler and link.kind == "belt":
            link = Tightened.of(link, plate=plate.node, side=self.idler)
        link.connect(assembly, first, second, name=f"{name}_{link.kind}")


def plan_drive(
    *,
    speed_rpm: float,
    torque_nm: float,
    motor_at: tuple[float, float],
    ratio: float = 1.0,
    kinds: Sequence[Kind] = ("belt", "chain"),
    motors: Sequence[str] | None = None,
    current_limit_a: float | None = None,
    use: Use = "roller",
    idler: Side = 0,
    availability: Availability | None = None,
) -> RollerDrive:
    """Choose a MAXPlanetary and a belt or chain that turn a roller at a speed under a load.

    ``speed_rpm`` and ``torque_nm`` are at the roller, at the same moment. ``motor_at`` is where the gearbox
    should go, measured from the roller's axis; the result gives the place, a few millimetres away, for a belt
    or a chain that is on sale. ``ratio`` is gearbox turns for each turn of the roller.

    ``idler`` makes a belt one size longer and adds an idler that tightens it, because holes that are drilled
    by hand are not good enough for a belt alone. It presses on the run on the left of the way from the
    gearbox to the roller, seen from the belt's side of the plate, for 1, and on the right for -1. Choose the
    run that the motor does not pull: 1 when it turns clockwise, seen from there. The gearbox may then stand
    up to 4 mm further away, so that the idler has room. A chain is drawn without one.

    The belt is sized for the motor stalled at its current limit, because a jammed game piece does that. The
    limit is cut to what the strongest belt or chain survives, so read it from the result.
    """

    def links(torque: float) -> tuple[DriveChoice, list[DriveOption]]:
        found = select_drive(
            motor_at, (0.0, 0.0), ratio=ratio, torque_nm=torque, speed_rpm=speed_rpm * ratio, kinds=kinds,
            driver_bore=HALF_HEX, driven_bore=HALF_HEX, availability=availability, limit=2000,
            # A wheel on an adapter hub is left out: one that fits the shaft has fewer parts to go wrong.
            driver_ok=lambda w: w.adapter is None, driven_ok=lambda w: w.adapter is None,
        )  # fmt: skip
        return found, with_room(found.options, motor_at, motor=True) if idler else list(found.options)

    best, link = pick_together(
        links, f"{' or '.join(kinds)} on 1/2 in hex shaft", torque_nm=torque_nm / ratio,
        speed_rpm=speed_rpm * ratio, use=use, motors=motors, current_limit_a=current_limit_a,
    )  # fmt: skip
    dx, dy = link.new_driven  # the selector moves the driven shaft; here the roller stays and the motor moves
    return RollerDrive(
        gearbox=best, link=link, motor_at=link.fixed_at((motor_at[0] - dx, motor_at[1] - dy)),
        peak_torque_nm=peak_torque_nm(best), idler=idler,
    )  # fmt: skip
