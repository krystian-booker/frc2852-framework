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

A belt pulls the gearbox's output shaft sideways, and REV warns that this weakens the gearbox. So the drive
includes a small outer plate on three posts, with a bearing for the far end of that shaft.
"""

from __future__ import annotations

import math
from collections.abc import Callable, Sequence
from dataclasses import dataclass, replace
from itertools import pairwise
from typing import TYPE_CHECKING

from frccad.calc.flywheel import inertia_of, total_inertia
from frccad.calc.motors import MotorCurve
from frccad.calc.rollers import rpm_for_surface_speed, surface_speed_m_s
from frccad.catalog.registry import component
from frccad.core.assembly import Assembly, Node, Ref
from frccad.core.features import MadePart
from frccad.core.frames import Frame
from frccad.core.interfaces import Bore, Profile
from frccad.core.part import Part
from frccad.parts.bearings import half_hex_bearing
from frccad.parts.collars import HALF_HEX, Collar, read_bore
from frccad.parts.planetary import OUTPUT_SHAFT, OUTPUT_STAGE, MaxPlanetary
from frccad.parts.rollers import RollerHub, RollerTube, SiliconeSleeve, TubeSpacer
from frccad.parts.spacers import TurnedSpacer
from frccad.parts.stock import HexShaft, Plate
from frccad.parts.wheels import Wheel, WheelHub
from frccad.select.gearbox import GearboxOption, select_gearbox
from frccad.select.transmission import Availability, DriveOption, Kind, select_drive
from frccad.units import inch
from frccad.values import Sourced

if TYPE_CHECKING:
    from frccad.parts.planetary import Use

SPACER_BORE = 15.0  # mm: slides over 1/2 in hex, which is 14.66 mm across its corners
# mm: meant to clear a bearing's outer ring. No supplier publishes where the inner ring ends, so measure one.
SPACER_OUTSIDE = inch(0.75)
END_ROOM = 3.0  # mm between a bearing's flange and the first thing that turns
THIN = 1.0  # mm: a thinner spacer cannot be printed or turned reliably
LONG_SPACER = 50.0  # mm: past this a printed spacer is tall and slender, and sawn tube is quicker
SHIM = 2.0  # mm: keeps a collar off the bearing's outer ring
HEAD_ROOM = 7.0  # mm from the plate to a pulley or belt: a 10-32 socket head on a washer is about 6 mm high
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


class Roller(Assembly):
    """A finished roller. Interfaces: ``axis`` (the shaft), ``start`` and ``end`` (the bearing flanges)."""

    def __init__(self, name: str, *, gap: float, plate: float) -> None:
        super().__init__(name)
        self.gap, self.plate = gap, plate
        self.touch_diameters: list[float] = []  # of each thing carried, in order
        self.shaft_start = 0.0  # where the shaft's start end is, in the roller's own coordinates
        self.outboard_at = 0.0  # where the room for the drive starts, likewise
        self.outboard = 0.0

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
    play: float = 0.5,
    spacer_material: str = "PETG",
    name: str = "roller",
) -> Roller:
    """A shaft with bearings, collars, spacers and whatever it ``carries``.

    ``gap`` is the distance between the inside faces of the side plates and ``plate`` their thickness; for a
    1x2 tube used as a side, give the tube's full depth. ``at`` places the middle of each thing carried, from
    the start plate; without it they are spread from plate to plate with equal gaps. ``outboard`` is the
    length of shaft wanted outside the end plate for a pulley or sprocket. ``play`` is how far the stack may
    slide between the bearings: with none, the bearings bind when the plates are bolted up.
    """
    bearing, collar = half_hex_bearing(), Collar(component_id="rev.half-hex-shaft-collar", part_number=COLLAR)
    seat = -bearing.interface("mount").frame.origin[2] + bearing.width  # flange thickness
    body = bearing.width - seat
    outside = max(plate, body)

    unit = Roller(name, gap=gap, plate=plate)
    sizes = [_length(c) for c in carries]
    middles = _middles(gap, seat, sizes, at)
    unit.shaft_start = -(outside + SHIM + collar.length + TAIL)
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
            put(_spacer(z1 - z0, spacer_material), label, z0)

    unit.expose("axis", shaft["axis"])
    unit.expose("start", put(bearing, "start_bearing", -body)["mount"])
    unit.expose("end", put(half_hex_bearing(), "end_bearing", gap + body, flip=True)["mount"])

    here = seat
    for i, (item, size, middle) in enumerate(zip(carries, sizes, middles, strict=True), 1):
        fill(f"spacer{i}", here, middle - size / 2)
        unit.touch_diameters.append(_carry(unit, put, item, i, middle - size / 2))
        here = middle + size / 2
    fill(f"spacer{len(sizes) + 1}", here, gap - seat - play)

    fill("start_shim", -(outside + SHIM), -body)
    put(collar, "start_collar", -(outside + SHIM + collar.length))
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
        if spare < 0:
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


def _spacer(length: float, material: str) -> TurnedSpacer | TubeSpacer:
    """Short ones are printed or turned. Long ones are sawn from roller tube."""
    if length > LONG_SPACER:
        return TubeSpacer(length=round(length, 3))
    printed = not material.startswith(("60", "70"))
    return TurnedSpacer(
        length=round(length, 3), bore=SPACER_BORE, outside_diameter=SPACER_OUTSIDE,
        printed=printed, material=material,
    )  # fmt: skip


def _carry(unit: Roller, put: Callable[..., Node], item: Wheel | Drum, i: int, z: float) -> float:
    """Put one wheel or drum on the shaft, starting at ``z``. Returns the diameter that touches the piece."""
    if isinstance(item, Drum):
        tube, hub, sleeve = item.build()
        near = put(hub, f"drum{i}_hub1", z)
        body = unit.add(tube, f"drum{i}_tube", tags={"load"})
        unit.on_shaft(body["bore"], near["plug"])
        far = put(item.hub(), f"drum{i}_hub2", z + item.length, flip=True)
        unit.on_shaft(far["plug"], body["bore"], at=tube.length, flip=True)
        unit.notes.append(f"drum{i}: hold each hub in the tube with radial screws; they are not modelled")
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


def _spot(assembly: Assembly, roller_node: Node, face: Ref, x: float = 0.0, y: float = 0.0) -> Ref:
    """Where the line (x, y) of a placed roller crosses a plate's face."""
    here = assembly.locate(face.node) @ face.node.item.interface(face.name).frame
    line = assembly.locate(roller_node) @ Frame.at(x, y)
    if (tilt := line.axis_offset(here)[1]) > 0.05:
        raise ValueError(f"{face} is {tilt:.2f} degrees from square to the roller")
    p, z = here.inverse().point(line.origin), here.inverse().direction(line.z_axis)
    t = -p[2] / z[2]
    return Ref(face.node, face.name, Frame.at(p[0] + t * z[0], p[1] + t * z[1]))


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
    far = _spot(assembly, roller_node, end)
    place = assembly.locate(roller_node).inverse() @ assembly.locate(end.node) @ far.frame
    if abs(place.origin[2] - unit.gap) > 0.05:
        raise ValueError(
            f"{end} is {place.origin[2]:.2f} mm from {start}, and the roller was made for a gap of "
            f"{unit.gap:.2f} mm"
        )
    hole = half_hex_bearing().housing_hole()
    for ref in (start, far):
        part = ref.node.item
        if not isinstance(part, MadePart):
            raise TypeError(f"{ref.node.name} is not a part the team makes, so it cannot be drilled")
        x, y, _ = ref.local.origin
        part.drill(ref.name, x, y, hole, through="all", reason=f"{roller_node.name} bearing")
    assembly.mount(roller_node["end"], far)


# Drive ----------------------------------------------------------------------------------------------------


@dataclass(frozen=True, kw_only=True)
class RollerDrive:
    """A gearbox and a belt or chain that fit together. ``motor_at`` is the exact place for the gearbox."""

    gearbox: GearboxOption
    link: DriveOption
    motor_at: tuple[float, float]  # from the roller's axis, in the roller's own x and y
    peak_torque_nm: float  # at the gearbox output with the motor stalled at its current limit

    @property
    def width(self) -> float:
        """Shaft length to leave outside the end plate: ``roller(outboard=...)``."""
        return max(_along(self.link.driver.part()), _along(self.link.driven.part()))

    def roller_rpm(self, torque_nm: float) -> float:
        """Speed of the roller under a steady torque on it, at the current limit or below."""
        box = self.gearbox.gearbox
        curve = MotorCurve.from_catalog(box.motor)
        share = torque_nm / (box.ratio * self.link.ratio * _efficiency(self.gearbox))
        return (
            curve.speed_at(share, current_limit_a=self.gearbox.current_limit_a) / box.ratio / self.link.ratio
        )

    def text(self) -> str:
        x, y = self.motor_at
        return "\n".join(
            [f"{self.gearbox.gearbox.title}, limit {self.gearbox.current_limit_a:g} A", str(self.link),
             f"gearbox at x={x:.3f}, y={y:.3f} mm from the roller", *self.link.problems, *self.link.notes]
        )  # fmt: skip

    def install(
        self, assembly: Assembly, roller_node: Node, plate: Ref, *, turn: float = 0.0, name: str = "drive"
    ) -> None:
        """Bolt the gearbox to the inside face of the end plate and connect it to the roller outside it."""
        from frccad.generators.fastening import mount_and_fasten

        unit = _roller(roller_node)
        driver, driven = self.link.driver.part(), self.link.driven.part()
        if unit.outboard < self.width - 1e-6:
            raise ValueError(
                f"make the roller with outboard={self.width:.2f}: the drive needs that much shaft"
            )
        spot = _spot(assembly, roller_node, plate, *self.motor_at)
        if not isinstance(plate.node.item, MadePart):
            raise TypeError(f"{plate.node.name} is not a part the team makes, so it cannot be drilled")

        middle = unit.outboard_at + unit.outboard / 2 - unit.gap  # of the belt, from the plate's inside face
        bearing = half_hex_bearing()
        flange = bearing.width + bearing.interface("mount").frame.origin[2] * -1
        outer = middle + _along(driver) / 2 + SHIM + flange  # inside face of the outer plate
        spec = _with_shaft(self.gearbox, outer - flange + bearing.width)
        box = assembly.add(spec.assembly(), f"{name}_gearbox")
        x, y, _ = spot.local.origin
        plate.node.item.drill(plate.name, x, y, SHAFT_HOLE, through="all", reason=f"{name} shaft")
        mount_and_fasten(assembly, box["mount"], spot, turn=turn, reason=f"{name} gearbox")

        def put(part: Part, label: str, on: Ref, z: float) -> Node:
            node = assembly.add(part, f"{name}_{label}")
            assembly.on_shaft(node["bore"], on, at=z)
            return node

        out, own = box["output"], roller_node["axis"]
        low = middle - _along(driver) / 2
        put(_spacer(low, "PETG"), "spacer", out, 0.0)
        first = put(driver, "driver", out, low)
        put(_spacer(SHIM, "PETG"), "shim", out, low + _along(driver))
        far = assembly.add(bearing, f"{name}_bearing")
        assembly.on_shaft(far["bore"], out, at=outer - flange + bearing.width, flip=True)
        self._outer_plate(assembly, roller_node, plate, spot, far, outer, name)

        base = unit.outboard_at - unit.shaft_start
        room = (unit.outboard - _along(driven)) / 2
        if room > THIN:
            put(_spacer(room, "PETG"), "inner_spacer", own, base)
        second = put(driven, "driven", own, base + room)
        rest = unit.outboard + THIN - room - _along(driven)
        put(_spacer(rest, "PETG"), "outer_spacer", own, base + room + _along(driven))
        self.link.connect(assembly, first, second, name=f"{name}_{self.link.kind}")

    def _outer_plate(
        self, assembly: Assembly, roller_node: Node, plate: Ref, spot: Ref, bearing: Node, inside: float,
        name: str,
    ) -> None:  # fmt: skip
        """A plate on three posts that holds the bearing at the far end of the gearbox's shaft."""
        from frccad.generators.fastening import FastenError, fasten

        thick = inch(0.25)
        away = math.degrees(math.atan2(self.motor_at[1], self.motor_at[0]))
        posts = self._posts()
        hole = half_hex_bearing().housing_hole()
        edge = hole.diameter / 2 + PLATE_EDGE
        low, high = min(-edge, posts[0][0] - PLATE_EDGE), posts[-1][0] + PLATE_EDGE
        middle = (low + high) / 2
        width = 2 * max(edge, posts[0][1] + PLATE_EDGE)
        outer = assembly.add(
            Plate(thickness=thick, size=(high - low, width), name=f"{name} outer plate"),
            f"{name}_outer_plate",
        )
        here = assembly.locate(plate.node) @ spot.frame
        x_axis = (assembly.locate(roller_node) @ Frame.identity().turned(away)).x_axis
        dx, dy, _ = here.inverse().direction(x_axis)
        assembly.mount(
            outer["top"].shifted(x=-middle), spot, gap=-(inside + thick),
            turn=math.degrees(math.atan2(dy, dx)), contact="clear", note="held off by the posts",
        )  # fmt: skip
        seat = _spot(assembly, roller_node, outer["bottom"], *self.motor_at)
        x, y, _ = seat.local.origin
        assert isinstance(outer.item, Plate)
        outer.item.drill("bottom", x, y, hole, reason=f"{name} shaft bearing")
        assembly.mount(bearing["mount"], seat)
        try:
            fasten(
                assembly, outer["top"], [plate.node], points=[(px - middle, py) for px, py in posts],
                crush="sleeve", reason=f"{name} outer plate",
            )  # fmt: skip
        except FastenError as problem:
            raise ValueError(
                f"the posts of the outer plate must stand on {plate.node.name}. Give it "
                f"{math.hypot(*posts[0]) + PLATE_EDGE:.0f} mm of plate all round the gearbox's shaft, or "
                f"move the motor. ({problem})"
            ) from problem

    def _posts(self) -> list[tuple[float, float]]:
        """Three posts round the gearbox's shaft, clear of the belt. X points away from the roller."""
        far, (small, big) = math.hypot(*self.motor_at), (d / 2 for d in self.link.diameters)

        def clear(x: float, y: float) -> bool:
            return all(
                math.hypot(x + t * far, y) > small + t * (big - small) + POST / 2 + 2
                for t in (i / 50 for i in range(51))
            )

        for radius in range(POST_CIRCLE, 200, 2):
            x, y = radius * math.cos(math.radians(105)), radius * math.sin(math.radians(105))
            if clear(x, y) and clear(radius, 0):
                return [(x, y), (x, -y), (float(radius), 0.0)]
        raise ValueError("there is no room for the posts of the outer plate beside this belt")


POST = 12.7  # mm: widest thing on a post's screw, with room to spare
POST_CIRCLE = 48  # mm: smallest radius that clears the gearbox and the heads of its four face screws
PLATE_EDGE = 10.0  # mm from the middle of a post, or the edge of the bearing, to the plate's edge
SHAFT_HOLE = inch(0.875)  # mm: clears the 3/4 in spacer on the gearbox's shaft


def _along(part: Part) -> float:
    """How much shaft a part takes up."""
    spec = part.interface("bore").spec
    assert isinstance(spec, Bore)
    return spec.length


def _with_shaft(option: GearboxOption, reach: float) -> MaxPlanetary:
    """The gearbox with the shortest REV output shaft that reaches ``reach`` mm past its face."""
    socket = component(OUTPUT_STAGE).get("socket_depth")
    sold = sorted(inch(row["length_in"]) for row in component(OUTPUT_SHAFT).record.options)
    long_enough = [length for length in sold if length - socket >= reach]
    if not long_enough:
        raise ValueError(
            f"the drive needs {reach + socket:.0f} mm of output shaft, and REV's longest is {sold[-1]:.0f}: "
            "use a thinner plate or a narrower belt"
        )
    return replace(option.gearbox, output_shaft=long_enough[0])


def _efficiency(option: GearboxOption) -> float:
    from frccad.select.gearbox import STAGE_EFFICIENCY, train_efficiency

    return train_efficiency(option.gearbox, STAGE_EFFICIENCY.require("stage efficiency"))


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
    availability: Availability | None = None,
) -> RollerDrive:
    """Choose a MAXPlanetary and a belt or chain that turn a roller at a speed under a load.

    ``speed_rpm`` and ``torque_nm`` are at the roller, at the same moment. ``motor_at`` is where the gearbox
    should go, measured from the roller's axis; the result gives the exact place, a few millimetres away,
    where a belt that is on sale runs tight. ``ratio`` is gearbox turns for each turn of the roller.

    The belt is sized for the motor stalled at its current limit, because a jammed game piece does that.
    """
    boxes = select_gearbox(
        torque_nm=torque_nm / ratio, speed_rpm=speed_rpm * ratio, use=use, motors=motors,
        current_limit_a=current_limit_a,
    )  # fmt: skip
    best = boxes.best
    curve = MotorCurve.from_catalog(best.gearbox.motor)
    peak = curve.torque_at(0, current_limit_a=best.current_limit_a) * best.gearbox.ratio * _efficiency(best)
    links = select_drive(
        motor_at, (0.0, 0.0), ratio=ratio, torque_nm=peak, speed_rpm=speed_rpm * ratio, kinds=kinds,
        driver_bore=HALF_HEX, driven_bore=HALF_HEX, availability=availability, limit=200,
    )  # fmt: skip
    # A wheel that needs an adapter hub is left out: one that fits the shaft has fewer parts to go wrong.
    direct = [o for o in links.options if o.driver.adapter is None and o.driven.adapter is None]
    if not direct:
        raise LookupError(f"no {' or '.join(kinds)} on 1/2 in hex shaft does this. {links.why()}")
    link = direct[0]
    if link.problems:
        raise LookupError(
            f"every {' or '.join(kinds)} that fits has a problem. The best is {link.title}: "
            f"{'; '.join(link.problems)}. Move the motor, change the ratio or lower the current limit"
        )
    dx, dy = link.new_driven  # the selector moves the driven shaft; here the roller stays and the motor moves
    exact = (motor_at[0] - dx, motor_at[1] - dy)
    return RollerDrive(gearbox=best, link=link, motor_at=exact, peak_torque_nm=peak)
