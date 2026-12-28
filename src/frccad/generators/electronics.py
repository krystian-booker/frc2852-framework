"""Trays, plates and cradles for the control system, and the cables between the devices.

    from frccad.generators.electronics import (
        Spot, cable, cradle, electronics_plate, electronics_tray, fasten_devices,
    )
    from frccad.parts.electrical import MainBreaker, PDH, Radio, Systemcore, device
    from frccad.units import inch

    tray = electronics_tray(
        {"systemcore": Spot(Systemcore(), 0, 45), "power": Spot(device("rev.mini-power-module"), 0, -30)},
        size=(180, 180),
    )
    fasten_devices(tray)
    brain = robot.add(tray, "brain")
    robot.mount(brain["mount"], pan["top"])
    radio = cradle(Radio())                       # for a part without screw holes: held with two cable ties

    shelf = electronics_plate({"pdh": Spot(PDH(), 100, 0), "breaker": Spot(MainBreaker(), -170, -5)},
                              size=(440, 130))
    fasten_devices(shelf)
    power = robot.add(shelf, "power", at=Frame.at(0, 300))
    cable(robot, power["breaker_load_stud"], power["pdh_battery_input"].shifted(7.5), gauge_awg=6,
          name="main_positive")

**Holding devices.** On a printed tray a device with screw holes stands on posts, and its screws go down into
nuts in hexagonal pockets. The pockets are open at the underside, so fit the devices before the tray goes on
the robot. On a plate the screws go right through to nuts underneath, so a plate needs free space under it:
put it across two rails. A device without holes is held by two cable ties, in line with its own notches. On a
tray it lies between two lips, and the ties run through slots and a groove underneath. On a plate they run
through four 1/4 in holes, so the plate must be larger than the device. The tray itself is held by ``mount``:
``fasten(robot, tray["mount"], [pan])``.

:func:`fasten_devices` adds the screws and nuts when the catalog says how thick the device is under their
heads (``screw_seat_height``). When it does not, the notes name the device, and it has no screws until someone
measures it.

**Names.** Both results expose what each device has, as ``<device>_<interface>``: ``pdh_battery_input``.

**Cables.** :func:`cable` leaves each connector straight, bends no tighter than the wire allows, and says
which corner to move when there is no room. It does not find the way by itself: ``via`` is yours. In inches,
``where_in(robot, port)`` says where a port is, and ``point_in(x, y, z)`` is a point for ``via``. A wire is
bought in the gauge that you draw, so give it the gauge that its ``Circuit`` has. The checks compare them.
``generators.drive_wiring`` has a power panel and the main wires for the standard drivetrain.
"""

from __future__ import annotations

import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass, field, replace
from typing import TYPE_CHECKING, Any

from frccad.catalog.registry import component
from frccad.core.assembly import Assembly, Node, Ref
from frccad.core.frames import Frame, Vec3
from frccad.core.interfaces import Face, Hole, HolePattern, Interface, Port, Zone
from frccad.core.part import LOD, Part
from frccad.generators.fastening import _way_down, fasten, rivet, screw_seat, washer_reach
from frccad.generators.structure import gusset_joint
from frccad.parts.battery import Battery, PrintedPart
from frccad.parts.bought import BoughtPart
from frccad.parts.electrical import (
    BatteryConnector,
    MainBreaker,
    PowerDistribution,
    Radio,
    SignalLight,
    Wire,
    tie_notches,
)
from frccad.parts.fasteners import Nut, Screw, thread
from frccad.parts.stock import Plate, RectTube
from frccad.select.fasteners import choose_rivet
from frccad.units import inch, to_inch

if TYPE_CHECKING:
    from build123d.topology import Compound, Solid

    Body = Solid | Compound

POST_WALL = 3.0  # mm of plastic round each hole or nut
NUT_ROOM = 0.3  # mm across flats, so that a nut presses in by hand
LEAST_PLASTIC = 3.0  # mm of post between a device and its nut
TIP_ROOM = 0.5  # mm between the tip of a device's screw and whatever the tray stands on
TIE = (6.0, 2.5)  # mm: slot for the common 4.8 mm cable tie
TIE_HOLE = inch(0.25)  # the same tie through a plate, where the shop drills a round hole
HOLES_APART = 1.5  # mm of plate between two holes, the least that manufacturing.hole-edge accepts
LIP = (3.0, 6.0)  # mm: thickness and height
LIP_GAP = 0.3  # mm between a lip and the device
PASSES_ON = {
    "rev.mini-power-module"
}  # one circuit of the hub goes in, and several with their own fuses come out


TIES_ARE_OURS = (
    "the catalog has no cable-tie notches for it, so the place of the ties is our choice. Check on the real "
    "part that they cover no connector."
)


@dataclass(frozen=True, slots=True)
class Spot:
    """A device and where its centre goes on the tray. ``turn`` is counter-clockwise, seen from above."""

    device: Part
    x: float
    y: float
    turn: float = 0.0


@dataclass(frozen=True, slots=True)
class Seat:
    """The place a tray gives one device. Points are in the device's own X and Y, seen from above."""

    name: str
    x: float
    y: float
    turn: float
    size: tuple[float, float]
    holes: tuple[tuple[float, float], ...] = ()
    hole: float = 0.0
    fastener: str | None = None
    nut: tuple[float, float] | None = None  # across flats, and depth of the pocket
    ties: tuple[float, ...] = ()  # X of each cable tie, for a device without holes
    height: float = 0.0  # of the posts, from the tray's underside
    screw: float | None = None  # length, or None when nobody knows how thick the device is there

    @property
    def post(self) -> float:
        """Post diameter: the wall round the hole, or round the nut's corners where there is one."""
        corners = self.nut[0] * 2 / math.sqrt(3) if self.nut else 0.0
        return max(self.hole, corners) + 2 * POST_WALL

    def corners(self, margin: float = 0.0) -> list[tuple[float, float]]:
        """The footprint on the tray."""
        a, b = self.size[0] / 2 + margin, self.size[1] / 2 + margin
        frame = Frame.at(self.x, self.y).turned(self.turn)
        return [(p[0], p[1]) for p in (frame.point((sx * a, sy * b, 0)) for sx, sy in _CORNERS)]

    def distance(self, x: float, y: float, lip: float = 0.0) -> float:
        """From a point to the nearest edge of the footprint, made wider by a ``lip`` on each long side."""
        px, py, _ = Frame.at(self.x, self.y).turned(self.turn).inverse().point((x, y, 0))
        return math.hypot(max(abs(px) - self.size[0] / 2, 0.0), max(abs(py) - self.size[1] / 2 - lip, 0.0))

    def tie_holes(self) -> list[tuple[float, float]]:
        """Where a plate is drilled for the cable ties: beside the device, close enough to pull it down."""
        frame, y = Frame.at(self.x, self.y).turned(self.turn), (self.size[1] + TIE_HOLE) / 2
        return [(p[0], p[1]) for p in (frame.point((x, side * y, 0)) for x in self.ties for side in (-1, 1))]

    def drilled(self) -> list[tuple[tuple[float, float], float]]:
        """The middle and the width of each hole that a plate gets for this device."""
        frame = Frame.at(self.x, self.y).turned(self.turn)
        screws = [frame.point((x, y, 0)) for x, y in self.holes]
        return [(p, TIE_HOLE) for p in self.tie_holes()] + [((p[0], p[1]), self.hole) for p in screws]


_CORNERS = ((-1, -1), (1, -1), (1, 1), (-1, 1))


def seat_for(name: str, spot: Spot, height: float = 12.0) -> Seat:
    """Work out posts, nuts or cable ties from the device's ``mount`` interface.

    ``height`` is the least height of the posts. They become taller when a listed screw needs it.
    """
    lo, hi = spot.device.bounds()
    size = (hi[0] - lo[0], hi[1] - lo[1])
    if max(abs(lo[0] + hi[0]), abs(lo[1] + hi[1])) > 5:
        size = (2 * max(-lo[0], hi[0]), 2 * max(-lo[1], hi[1]))  # off centre: keep the whole of it
    mount = spot.device.interface("mount").spec
    if not isinstance(mount, HolePattern):
        ties = _notches(spot.device) or (-size[0] / 4, size[0] / 4)
        return Seat(name, spot.x, spot.y, spot.turn, size, ties=ties)
    fastener, points = mount.hole.for_fastener, tuple((x, -y) for x, y in mount.points)
    seat = Seat(name, spot.x, spot.y, spot.turn, size, points, mount.hole.diameter, fastener, height=height)
    if fastener is None:
        return seat
    nut, ear = Nut(thread=fastener), _ear(spot.device)
    wide = nut.across_flats + NUT_ROOM
    if ear is None:
        return replace(seat, nut=(wide, nut.height + 0.5))
    length, tall, pocket = _screw_and_pocket(ear, nut, height)
    return replace(seat, nut=(wide, pocket), height=tall, screw=length)


def _ear(device: Part) -> float | None:
    """How high the screw heads rest above the device's base, or None when nobody has measured it."""
    seat = screw_seat(device)
    return None if seat is None else seat.value


def _screw_and_pocket(ear: float, nut: Nut, height: float) -> tuple[float, float, float]:
    """(screw length, post height, depth of the nut's pocket) for a device whose ears are ``ear`` thick.

    The longest listed screw that fits in the post is best, because then the whole post is squeezed and not
    pulled apart between its layers. When none fits, the post grows to suit the shortest that reaches.
    """
    past = nut.height + 1.5 * nut.info.pitch  # the nut, and the threads that come out of it
    listed = [v for v in Screw.lengths(nut.thread, "socket") if v - ear - past >= LEAST_PLASTIC]
    if not listed:
        raise ValueError(f"no listed {nut.thread} screw is long enough for a device {ear:.1f} mm thick")
    fits = [v for v in listed if v - ear + TIP_ROOM <= height]
    length = max(fits) if fits else min(listed)
    tall = max(height, round(length - ear + TIP_ROOM, 1))
    return length, tall, tall - (length - ear - past)


def _notches(device: Part) -> tuple[float, ...]:
    return tie_notches(device.component) if isinstance(device, BoughtPart) else ()


@dataclass(eq=False, kw_only=True)
class ElectronicsTray(PrintedPart):
    """A flat printed plate with a seat for each device. :func:`electronics_tray` makes it."""

    size: tuple[float, float]
    seats: tuple[Seat, ...]
    screws: tuple[tuple[float, float], ...]
    screw: str = "10-32"
    thickness: float = 4.0
    lift: float = 8.0  # least height of the posts, which leaves room for wires under a device

    def __post_init__(self) -> None:
        self.color = self.color or "#4a90a4"
        for seat in self.seats:
            if seat.nut and seat.height < seat.nut[1] + LEAST_PLASTIC - 1e-6:
                raise ValueError(f"the posts for {seat.name} are too short to hold a nut; raise lift")

    def interfaces(self) -> Mapping[str, Interface]:
        hole = thread(self.screw).hole("close")
        out = {
            "mount": Interface(
                "mount",
                Frame.looking((0, 0, 0), "-Z", "+X"),
                HolePattern(tuple((x, -y) for x, y in self.screws), hole),
            ),
            "top": Interface("top", Frame.at(z=self.thickness), Face(*self.size)),
        }
        for s in self.seats:
            up = s.height if s.holes else self.thickness
            spec = HolePattern(s.holes, Hole(s.hole, for_fastener=s.fastener)) if s.holes else Face(*s.size)
            out[f"seat_{s.name}"] = Interface(
                f"seat_{s.name}", Frame.at(s.x, s.y, up).turned(s.turn), spec,
                "" if s.holes else "hold it with cable ties through the slots",
            )  # fmt: skip
        return out

    def build(self, lod: LOD) -> Body:
        from build123d import Box, Cylinder, Pos, RegularPolygon, Rot, extrude

        t = self.thickness
        body: Any = Pos(0, 0, t / 2) * Box(*self.size, t)
        cuts, posts = [], []
        for s in self.seats:
            at = Pos(s.x, s.y, 0) * Rot(0, 0, s.turn)
            for x, y in s.holes:
                posts.append(at * Pos(x, y, s.height / 2) * Cylinder(s.post / 2, s.height))
                cuts.append(at * Pos(x, y, s.height / 2) * Cylinder(s.hole / 2, s.height + 2))
                if s.nut:
                    flat = RegularPolygon(s.nut[0] / 2, 6, major_radius=False)
                    cuts.append(at * Pos(x, y, -1) * extrude(flat, s.nut[1] + 1))
            if not s.holes:
                width = s.size[1]
                lip, high = LIP
                y_lip = width / 2 + LIP_GAP + lip / 2
                y_tie = width / 2 + TIE[1] / 2 + LIP_GAP
                run = max(s.ties) - min(s.ties) - TIE[0] - 6
                for side in (-1, 1):
                    if run > 5:
                        middle = (max(s.ties) + min(s.ties)) / 2
                        posts.append(at * Pos(middle, side * y_lip, (t + high) / 2) * Box(run, lip, t + high))
                    cuts += [at * Pos(x, side * y_tie, t / 2) * Box(TIE[0], TIE[1], t + 2) for x in s.ties]
                across = 2 * y_tie + TIE[1]
                cuts += [at * Pos(x, 0, 0) * Box(TIE[0], across, 3.0) for x in s.ties]
        hole = thread(self.screw).hole("close").diameter
        cuts += [Pos(x, y, t / 2) * Cylinder(hole / 2, t + 2) for x, y in self.screws]
        if posts:
            body += posts
        return body - cuts


def electronics_tray(
    devices: Mapping[str, Spot],
    *,
    size: tuple[float, float],
    screws: Sequence[tuple[float, float]] | None = None,
    screw: str = "10-32",
    thickness: float = 4.0,
    lift: float = 8.0,
    material: str = "PETG",
    name: str = "electronics tray",
) -> Assembly:
    """A printed tray carrying ``devices``, centred on its own origin with its underside at z=0.

    ``screws`` are the holes that hold the tray down; the default is one in each corner, with room for its
    washer. ``lift`` is the least height of the posts above the plate. Raises ``ValueError`` when two devices
    overlap, one hangs over the edge, or a screw's washer would lie on a post or under a device.
    """
    seats = tuple(seat_for(n, spot, thickness + lift) for n, spot in devices.items())
    half = (size[0] / 2, size[1] / 2)
    if screws is None:
        inset = math.ceil(washer_reach(screw))
        screws = [(sx * (half[0] - inset), sy * (half[1] - inset)) for sx, sy in _CORNERS]
    _refuse_clashes(seats, half, screws, washer_reach(screw))
    unit = Assembly(name)
    tray = unit.add(
        ElectronicsTray(
            size=size, seats=seats, screws=tuple(screws), screw=screw, thickness=thickness, lift=lift,
            material=material, name=name,
        ),
        "tray", at=Frame.identity(),
    )  # fmt: skip
    for n, spot in devices.items():
        _add_device(unit, n, spot.device, tray[f"seat_{n}"])
    for seat in seats:
        if seat.ties and not _notches(devices[seat.name].device):
            unit.notes.append(f"{devices[seat.name].device.description}: {TIES_ARE_OURS}")
    unit.expose("mount", tray["mount"])
    unit.expose("top", tray["top"])
    return unit


def _add_device(unit: Assembly, name: str, device: Part, seat: Ref) -> Node:
    """Place a device, offer its interfaces to the outside, and note what is not known about it."""
    tied = not isinstance(device.interface("mount").spec, HolePattern)
    node = unit.add(device, name, tags={"retained: cable ties"} if tied else None)
    unit.mount(node["mount"], seat)
    for inner in device.interfaces():
        unit.expose(f"{name}_{inner}", node[inner])
    if getattr(device, "provisional", False):
        unit.notes.append(f"{device.description} is provisional: check it before making what holds it.")
    if guesses := getattr(device, "guesses", list)():
        unit.notes.append(f"{device.description}: not in the catalog: {'; '.join(guesses)}.")
    return node


def fasten_devices(unit: Assembly) -> list[str]:
    """Add the screws and nuts that hold the devices of a tray, plate or bracket, and return their names.

    Works on what :func:`electronics_tray`, :func:`electronics_plate` and
    :func:`~frccad.generators.sensor_mounts.sensor_bracket` make, before you add it to the robot. A device
    gets screws only when the catalog has its ``screw_seat_height``. The notes name the ones that do not.
    """
    done = []
    for join in list(unit.joins):
        node, holder = join.moving.node, join.fixed.node
        device = node.item
        if join.moving.name != "mount" or not isinstance(device, BoughtPart):
            continue
        spec = device.interface("mount").spec
        if not isinstance(spec, HolePattern):
            continue  # cable ties hold it
        if spec.hole.for_fastener is None:
            unit.notes.append(f"{device.description}: its maker names no screw for its holes. Choose one.")
        elif _ear(device) is None:
            unit.notes.append(
                f"{device.description}: its screws are missing, because nobody has recorded how thick it is "
                "under their heads. Measure from its base to where a head rests, and add screw_seat_height "
                "to its mount in the catalog. The screws then appear."
            )
        else:
            tray = holder.item
            seats = tray.seats if isinstance(tray, ElectronicsTray) else ()
            length = next((s.screw for s in seats if s.name == node.name), None)
            fasten(
                unit, node["mount"], [holder], head_on=node, name=node.name, length=length,
                washers="none" if seats else "auto",  # the nut is in a pocket, and the head on a metal ear
            )  # fmt: skip
            done.append(node.name)
    return done


def electronics_plate(
    devices: Mapping[str, Spot],
    *,
    size: tuple[float, float] | None = None,
    outline: Sequence[tuple[float, float]] | None = None,
    thickness: float = inch(0.125),
    material: str = "polycarbonate",
    name: str = "electronics plate",
) -> Assembly:
    """A flat plate, cut by hand, that carries ``devices`` on its top face.

    Give ``size`` for a rectangle round the origin, or ``outline`` for any other shape. The underside is at
    z=0. Call :func:`fasten_devices`, put it across two rails and rivet it down through ``top``. The nuts need
    free space under it. A device without screw holes gets four holes for cable ties. Raises ``ValueError``
    when a device or its ties would not lie on the plate, or two devices are in the same place.
    """
    unit = Assembly(name)
    sheet = Plate(
        thickness=thickness, size=size, outline=tuple(outline or ()), material=material,
        name=name, color="#9fb6c3",
    )  # fmt: skip
    plate = unit.add(sheet, "plate", at=Frame.identity())
    seats = {n: seat_for(n, spot) for n, spot in devices.items()}
    _refuse_off_plate(list(seats.values()), sheet)
    for n, spot in devices.items():
        _add_device(unit, n, spot.device, plate["top"].shifted(spot.x, spot.y).turned(spot.turn))
        for x, y in seats[n].tie_holes():
            sheet.drill("top", x, y, TIE_HOLE, reason=f"open: cable tie for {n}")
        if seats[n].ties:
            text = f"{spot.device.description} has no screw holes: two cable ties go through the four holes "
            text += "beside it and round it."
            if not _notches(spot.device):
                text += f" Note that {TIES_ARE_OURS}"
            unit.notes.append(text)
    unit.expose("top", plate["top"])
    unit.expose("bottom", plate["bottom"])
    return unit


# Cables ---------------------------------------------------------------------------------------------------


def cable(
    assembly: Assembly,
    start: Ref,
    end: Ref,
    *,
    gauge_awg: int | None = None,
    ready_made: str = "",
    via: Sequence[Vec3] = (),
    conductors: int = 1,
    straight: float | None = None,
    name: str,
    tags: set[str] | None = None,
) -> Node:
    """A cable between two connectors, through the points ``via`` in the assembly's coordinates.

    ``start`` and ``end`` are ports, or places on one: ``pdh["wires_left"].shifted(40)``. The cable leaves
    each of them square to its face for ``straight`` mm, or one bend radius when that is not given. A corner
    that is too tight raises ``ValueError`` and names the point to move. ``conductors=2`` is a red and black
    pair. Give ``gauge_awg`` for wire, or ``ready_made`` for a cable from the catalog, such as
    ``"c2g.cat6-slim-patch-cable"``. A plug is stiff, so a ready-made cable needs ``straight`` for its length:
    measure it.
    """
    if ready_made and straight is None:
        raise ValueError(
            f"{name}: give straight=, the length of the cable's plug and boot. Measure a real one: nobody "
            "publishes it"
        )
    for r in (start, end):
        room = r.interface.spec
        if isinstance(room, Zone) and any(
            abs(v) > size / 2 + 1e-6 for v, size in zip(r.local.origin[:2], room.size[:2], strict=True)
        ):
            raise ValueError(
                f"{name}: {r} is past the end of {r.node.name}, so the wire would end in the air. That side "
                f"is {room.size[0]:.0f} mm long, so stay within {room.size[0] / 2:.0f} mm of its middle"
            )
    ends = [assembly.locate(r.node) @ r.frame for r in (start, end)]
    kind: dict[str, Any] = {"gauge_awg": gauge_awg, "ready_made": ready_made, "conductors": conductors}
    out = straight
    if out is None:
        out = Wire(path=(ends[0].origin, ends[1].origin), **kind).radius_wanted
    first, last = (f.point((0.0, 0.0, out)) for f in ends)
    path = (ends[0].origin, first, *via, last, ends[1].origin)
    wire = Wire(path=path, **kind)
    for (x, y, z), turn, room in wire.corners():
        if room < wire.radius_wanted - 1e-6:
            raise ValueError(
                f"{name}: the {turn:.0f} degree corner at ({to_inch(x):.2f}, {to_inch(y):.2f}, "
                f"{to_inch(z):.2f}) in has room for a bend of {to_inch(room):.2f} in, and "
                f"{ready_made or f'{gauge_awg} AWG'} needs {to_inch(wire.radius_wanted):.2f} in. Move that "
                "point of via, or its neighbour, further away"
            )
    node = assembly.add(wire, name, at=Frame.identity(), tags=tags)
    for mine, ref, frame in zip(("start", "end"), (start, end), ends, strict=True):
        assembly.mount(node[mine], ref, contact="clear")
        for zone in _wire_zones(ref):
            place = (assembly.locate(ref.node) @ zone.frame).inverse().point(frame.origin)
            assembly.mount(
                node[mine], zone.shifted(*place), contact="clear", note="the space is for this wire"
            )
    return node


def point_in(x: float, y: float, z: float) -> Vec3:
    """A point given in inches, for ``via``."""
    return inch(x), inch(y), inch(z)


def where_in(assembly: Assembly, ref: Ref) -> Vec3:
    """Where a port or a face is in the assembly, in inches."""
    x, y, z = (assembly.locate(ref.node) @ ref.frame).origin
    return to_inch(x), to_inch(y), to_inch(z)


def _wire_zones(ref: Ref) -> list[Ref]:
    """The spaces the same device keeps free for its wires, on the side this port is on, without ``ref``."""
    item = ref.node.item
    if isinstance(item, Assembly):
        inner = item.exposed[ref.name].node
        names = [n for n, r in item.exposed.items() if r.node is inner]
    else:
        names = list(item.interfaces())
    others = [Ref(ref.node, n) for n in names if n != ref.name]
    return [
        o
        for o in others
        if isinstance(o.interface.spec, Zone)
        and "wire" in o.interface.spec.why
        and math.sumprod(o.frame.z_axis, ref.frame.z_axis) > 0.99
    ]


@dataclass(frozen=True, slots=True)
class WireRun:
    """A wire that is drawn, and what each of its ends was put on: a part's path, and its interface there."""

    path: str
    wire: Wire
    ends: Mapping[str, tuple[str, str]] = field(default_factory=dict)  # by "start" and "end"


def wire_runs(assembly: Assembly) -> list[WireRun]:
    """Every wire in the tree. :func:`cable` says what its ends are on; other wires have no ``ends``."""
    out = {p.path: WireRun(p.path, p.part, {}) for p in assembly.parts() if isinstance(p.part, Wire)}
    for prefix, join in assembly.all_joins():
        run = out.get(prefix + join.moving.node.name)
        if run is None or join.moving.name in run.ends:
            continue
        way = _way_down(join.fixed)
        path = prefix + "/".join(r.node.name for r in way)
        out[run.path] = replace(run, ends={**run.ends, join.moving.name: (path, way[-1].name)})
        if (other := out.get(path)) and way[-1].name not in other.ends:  # it ends on another wire
            out[path] = replace(other, ends={**other.ends, way[-1].name: (run.path, join.moving.name)})
    return list(out.values())


@dataclass(frozen=True, slots=True)
class CircuitWires:
    """The drawn wires of one circuit."""

    power: tuple[WireRun, ...] = ()  # they carry its current: from the power hub, or on to its motor
    unclear: tuple[WireRun, ...] = ()  # they end on a device that it feeds, but not on anything we know
    on_data: tuple[WireRun, ...] = ()  # some of ``power`` that end only on ports for data


def circuit_wires(
    assembly: Assembly, feeds: Sequence[Mapping[str, Sequence[str]]]
) -> tuple[list[CircuitWires], list[WireRun]]:
    """The drawn wires of each circuit, in order, and the wires from the power hub that no circuit explains.

    A wire is followed on to the wires that it ends on, so an extension counts too. A wire between two devices
    that only take power, such as a controller and a CANcoder, is taken for a signal wire.
    """
    parts = {p.path: p.part for p in assembly.parts()}
    strings = [s for s in _strings(assembly) if not any(_is_main(parts[p], port) for p, port in s.ends)]
    out = [_wires_of(parts, strings, f) for f in feeds]
    named = {path for f in feeds for device, motors in f.items() for path in (device, *motors)}
    nobody: list[WireRun] = []
    for s in strings:
        givers = _givers(parts, s)
        on_channel = _on_channel(parts, s, givers)
        takers = {p for p, at in s.ends if p not in givers and (on_channel or not _is_signal(parts[p], at))}
        if givers and takers and not takers & named:
            nobody += s.runs
    return out, nobody


def main_wires(assembly: Assembly) -> list[WireRun]:
    """The wires that carry the current of the whole robot: battery, plug, main breaker and hub."""
    parts = {p.path: p.part for p in assembly.parts()}
    main = [s for s in _strings(assembly) if any(_is_main(parts[p], port) for p, port in s.ends)]
    return [run for s in main for run in s.runs]


@dataclass(frozen=True, slots=True)
class _String:
    """Wires that are joined end to end, and what they end on: a part's path, and its interface there."""

    runs: tuple[WireRun, ...]
    ends: tuple[tuple[str, str], ...]


def _strings(assembly: Assembly) -> list[_String]:
    runs = {run.path: run for run in wire_runs(assembly)}
    group = {path: frozenset({path}) for path in runs}
    for run in runs.values():
        for there, _ in run.ends.values():
            if there in runs:
                joined = group[run.path] | group[there]
                group.update(dict.fromkeys(joined, joined))
    out = []
    for paths in dict.fromkeys(group.values()):
        mine = tuple(runs[p] for p in runs if p in paths)
        ends = dict.fromkeys(end for run in mine for end in run.ends.values() if end[0] not in runs)
        out.append(_String(mine, tuple(ends)))
    return out


def _wires_of(
    parts: Mapping[str, Part], strings: Sequence[_String], feeds: Mapping[str, Sequence[str]]
) -> CircuitWires:
    mine = {path for device, motors in feeds.items() for path in (device, *motors)}
    to_motor: list[WireRun] = []
    from_hub: list[WireRun] = []
    likely: list[_String] = []  # from a face of the hub, so this could also be its CAN wire
    powered: set[tuple[str, str]] = set()  # where the wires in ``from_hub`` end
    unclear: list[WireRun] = []
    on_data: list[WireRun] = []
    for s in strings:
        paths = {p for p, _ in s.ends}
        givers = _givers(parts, s)
        here = [(p, port) for p, port in s.ends if p in mine - givers]
        ends = [end for end in here if not _is_signal(parts[end[0]], end[1])]
        if here and _on_channel(parts, s, givers):
            from_hub += s.runs
            powered |= {*here}
            if not ends:
                on_data += s.runs
        elif ends and givers - mine:
            likely.append(s)
        elif any(d in paths and m in paths for d, motors in feeds.items() for m in motors):
            to_motor += s.runs
        elif ends and (len(s.ends) == 1 or not all(_only_takes(parts[p], port) for p, port in s.ends)):
            unclear += s.runs
    for s in likely:
        if not powered:
            from_hub += s.runs
        elif powered & {*s.ends}:  # beside the wire that brings the power. On another port it is CAN
            unclear += s.runs
    return CircuitWires((*from_hub, *to_motor), tuple(unclear), tuple(on_data))


def _on_channel(parts: Mapping[str, Part], s: _String, givers: set[str]) -> bool:
    """Whether these wires start where only power comes out, so that they carry it whatever they end on."""
    return any(
        p in givers and (port.startswith("wires_") or parts[p].catalog_id in PASSES_ON) for p, port in s.ends
    )


def _givers(parts: Mapping[str, Part], s: _String) -> set[str]:
    """What these wires bring power from: the hub, or else a module that passes the hub's power on."""
    hubs = {p for p, _ in s.ends if isinstance(parts[p], PowerDistribution)}
    return hubs or {p for p, _ in s.ends if parts[p].catalog_id in PASSES_ON}


def _is_main(part: Part, port: str) -> bool:
    if isinstance(part, PowerDistribution):
        return port == "battery_input"
    return isinstance(part, Battery | BatteryConnector | MainBreaker)


def _is_signal(part: Part, port: str) -> bool:
    """Whether a port has no power on it. Only a device with a port of its own for power can say so."""
    ports = {name: i.spec for name, i in part.interfaces().items() if isinstance(i.spec, Port)}
    if port not in ports or not any(name.startswith("power") for name in ports):
        return False
    return not port.startswith("power") and "terminal" not in ports[port].connector


def _only_takes(part: Part, port: str) -> bool:
    """Whether no power comes out here: a signal port, or a device that uses power or passes it on."""
    if _is_signal(part, port) or part.catalog_id in PASSES_ON:
        return True
    if any(name.startswith("power") for name in part.interfaces()):
        return True
    id = part.catalog_id
    return id is not None and component(id).category in {"motor", "motor_controller", "sensor", "encoder"}


# Signal light ---------------------------------------------------------------------------------------------


@dataclass(eq=False, kw_only=True)
class LightBracket(PrintedPart):
    """A printed shelf that holds a robot signal light beside a post, with room for its terminals under it.

    Its back lies on the plane x=0, against the post, and the light stands on top at z=0. Two 3/16 in rivets
    hold it, at the height ``-drop``.
    """

    light: SignalLight
    drop: float = 13.0
    wall: float = 5.0
    apart: float = 24.0  # between the two rivets

    def __post_init__(self) -> None:
        self.color = self.color or "#4a90a4"

    @property
    def _body(self) -> tuple[float, float]:
        """Width and depth of the room that the light needs under its panel."""
        room = self.light.interface("behind").spec
        assert isinstance(room, Zone)
        return room.size[0], room.size[2]

    @property
    def reach(self) -> float:
        """From the post to the middle of the light, which leaves room for a rivet tool."""
        return self.wall + 8.0 + self._body[0] / 2

    def interfaces(self) -> Mapping[str, Interface]:
        hole = Hole(choose_rivet(self.wall + inch(0.0625)).hole_range[1], for_fastener="0.1875 in rivet")
        panel = HolePattern(((0.0, 0.0),), self.light.panel_hole)
        back = Frame.looking((0, 0, -self.drop), "-X", "+Y")
        return {
            "mount": Interface("mount", back, HolePattern(((-self.apart / 2, 0), (self.apart / 2, 0)), hole)),
            "light": Interface("light", Frame.at(self.reach), panel),
        }

    def build(self, lod: LOD) -> Body:
        from build123d import Box, Cylinder, Plane, Polygon, Pos, Rot, extrude

        wide, deep = self._body
        t, out, across = self.wall, self.reach + wide / 2 + 1, wide + 2 * self.wall + 2
        low = max(deep, 2 * self.drop)
        body: Any = Pos(t / 2, 0, -low / 2) * Box(t, across, low)
        body += Pos(out / 2, 0, -t / 2) * Box(out, across, t)
        rib = Plane.XZ * Polygon((0, 0), (out, 0), (0, -low), align=None)
        body += [Pos(0, s * (across - t) / 2, 0) * extrude(rib, t / 2, both=True) for s in (-1, 1)]
        table = self.interfaces()
        hole, panel = table["mount"].spec, table["light"].spec
        assert isinstance(hole, HolePattern)
        assert isinstance(panel, HolePattern)
        cuts = [Pos(self.reach, 0, -t / 2) * Cylinder(panel.hole.diameter / 2, t + 2)]
        cuts += [
            Pos(t / 2, y, -self.drop) * Rot(0, 90, 0) * Cylinder(hole.hole.diameter / 2, t + 2)
            for y, _ in hole.points
        ]
        return body - cuts


def radio_mast(
    assembly: Assembly,
    rail: Node,
    *,
    at: float,
    radio_from: float,
    front: str,
    radio: Radio | None = None,
    light: SignalLight | None = None,
    name: str = "mast",
) -> Node:
    """A 2 x 1 tube standing on ``rail``, with the radio on its front and the signal light behind its top.

    ``at`` is the distance along the rail, whose width must be 1 in. ``radio_from`` is how far above the rail
    the radio starts: its maker wants 12 in of free space on every side but the back, where the tube's metal
    carries its heat away. ``front`` is the way the radio looks, such as "+X". The power end is down. Adds the
    nodes ``<name>``, ``<name>_radio``, ``<name>_light`` and what holds them. Two cable ties hold the radio.
    """
    radio, light = radio or Radio(), light or SignalLight()
    size = radio.size()
    down = 13.0  # mm from the top of the tube to the rivets of the light's bracket
    top = radio_from + size[0] + 2 * down + 4
    tube = RectTube(length=round(top, 1), width=inch(1), height=inch(2), wall=inch(0.0625), name=name)
    mast = assembly.add(tube, name)
    gusset_joint(assembly, rail, mast, at=at, face="top", turn=90)
    ahead = Frame.looking((0, 0, 0), front).z_axis
    faces = {f: (assembly.locate(mast) @ tube.faces()[f]).z_axis for f in ("left", "right", "top", "bottom")}
    face = max(faces, key=lambda f: math.sumprod(faces[f], ahead))
    back = {"left": "right", "right": "left", "top": "bottom", "bottom": "top"}[face]
    if math.sumprod(faces[face], ahead) < 0.99 or face in {"top", "bottom"}:
        raise ValueError(f"the wide sides of {name} look across its rail, so the front cannot be {front}")

    box = assembly.add(radio, f"{name}_radio", tags={"retained: two cable ties round the mast"})
    spot = mast[face].shifted(x=radio_from + size[0] / 2)
    assembly.mount(box["mount"], spot, turn=0 if _points_down(assembly, spot) else 180)
    bracket = assembly.add(
        LightBracket(light=light, drop=down, material="PETG", name="signal light bracket"),
        f"{name}_light_bracket",
    )
    high = mast[back].shifted(x=tube.length - down)
    assembly.mount(bracket["mount"], high, turn=_upright(assembly, bracket, high))
    rivet(assembly, bracket["mount"], [mast], head_on=bracket)
    lamp = assembly.add(light, f"{name}_light")
    assembly.mount(lamp["mount"], bracket["light"])
    assembly.mount(lamp["behind"], bracket["light"], contact="clear", note="the panel it is mounted in")
    assembly.notes.append(
        f"{radio.description}: hold it to the {name} with two cable ties round the tube, in its own notches. "
        "Its lights must stay visible."
    )
    return mast


def _points_down(assembly: Assembly, spot: Ref) -> bool:
    """Whether a part mounted here without a turn has its +X end down."""
    return (assembly.locate(spot.node) @ spot.frame).x_axis[2] < 0


def _upright(assembly: Assembly, bracket: Node, spot: Ref) -> float:
    """The turn that keeps the bracket's own Z axis up."""
    face = assembly.locate(spot.node) @ spot.frame
    mine = bracket.item.interface("mount").frame
    for turn in (0.0, 90.0, 180.0, 270.0):
        placed = face @ Frame.identity().turned(turn).flipped() @ mine.inverse()
        if placed.z_axis[2] > 0.99:
            return turn
    raise ValueError("the light can only stand on a tube that is upright")


def _refuse_clashes(
    seats: Sequence[Seat], half: tuple[float, float], screws: Sequence[tuple[float, float]], washer: float
) -> None:
    """``washer`` is how far from its middle each screw of the tray needs a free, flat face."""
    for i, a in enumerate(seats):
        reach = [max(abs(x) for x, _ in a.corners()), max(abs(y) for _, y in a.corners())]
        if reach[0] > half[0] + 1e-6 or reach[1] > half[1] + 1e-6:
            need = f"{2 * reach[0]:.0f} x {2 * reach[1]:.0f} mm"
            raise ValueError(f"{a.name} hangs over the edge of the tray: it needs at least {need}")
        for b in seats[i + 1 :]:
            if _overlap(a.corners(), b.corners()):
                raise ValueError(f"{a.name} and {b.name} are in the same place on the tray; move one")
        at = Frame.at(a.x, a.y).turned(a.turn)
        posts = [at.point((x, y, 0)) for x, y in a.holes]
        for x, y in screws:
            where = f"the tray's screw at ({x:.0f}, {y:.0f}), whose washer needs {washer:.1f} mm round it"
            if any(math.hypot(px - x, py - y) < a.post / 2 + washer for px, py, _ in posts):
                raise ValueError(
                    f"a post for {a.name} is too close to {where}. Make the tray larger, or pass screws=[...]"
                )
            if a.distance(x, y, LIP_GAP + LIP[0] if a.ties else 0.0) < washer - 1e-6:
                raise ValueError(
                    f"{a.name} is too close to {where}. Make the tray larger, or pass screws=[...]"
                )


def _refuse_off_plate(seats: Sequence[Seat], plate: Plate) -> None:
    """A tie needs a hole on each side of its device, with enough plate round the hole."""
    ring = list(zip(plate.outline, [*plate.outline[1:], plate.outline[0]], strict=True))
    edge = TIE_HOLE * (2.0 if "polycarb" in plate.material.lower() else 1.5)

    def off(shape: Sequence[tuple[float, float]]) -> bool:
        x, y = (sum(v) / len(shape) for v in zip(*shape, strict=True))
        crossed = [
            (a[1] > y) != (b[1] > y) and x < a[0] + (b[0] - a[0]) * (y - a[1]) / (b[1] - a[1])
            for a, b in ring
        ]
        return sum(crossed) % 2 == 0 or any(_overlap(edge, shape) for edge in ring)

    for i, one in enumerate(seats):
        for two in seats[i + 1 :]:
            if _overlap(one.corners(), two.corners()):
                raise ValueError(f"{one.name} and {two.name} are in the same place on the plate; move one")
        if off(one.corners()):
            raise ValueError(
                f"{one.name} hangs over the edge of the plate. Move it, or make the plate larger"
            )
        for x, y in one.tie_holes():
            box = [(x + a * edge, y + b * edge) for a, b in _CORNERS]
            if off(box):
                raise ValueError(
                    f"{one.name} has no screw holes, so cable ties hold it, and there is no plate for a tie "
                    f"at ({x:.0f}, {y:.0f}): the middle of its hole must be {edge:.1f} mm from the edge. "
                    "Move it, or make the plate larger"
                )
            if two := next((s for s in seats if s is not one and s.distance(x, y) < TIE_HOLE / 2), None):
                raise ValueError(
                    f"{two.name} covers the hole at ({x:.0f}, {y:.0f}) for the cable tie of {one.name}. Move "
                    "them further apart"
                )
        for two in seats[i + 1 :]:
            pairs = [
                (math.dist(p, q) - (d + e) / 2, max(d, e)) for p, d in one.drilled() for q, e in two.drilled()
            ]
            between, wide = min(pairs, default=(math.inf, 0.0))
            if between < HOLES_APART:
                raise ValueError(
                    f"the holes in the plate for {one.name} and {two.name} run into each other, or nearly. "
                    f"Put the two {math.ceil(wide - between)} mm further apart"
                )


def _overlap(a: Sequence[tuple[float, float]], b: Sequence[tuple[float, float]]) -> bool:
    """Whether two convex shapes share area: true unless some edge direction separates them."""
    for shape in (a, b):
        for (x0, y0), (x1, y1) in zip(shape, [*shape[1:], shape[0]], strict=True):
            nx, ny = y1 - y0, x0 - x1
            one = [nx * x + ny * y for x, y in a]
            two = [nx * x + ny * y for x, y in b]
            slack = 1e-6 * math.hypot(nx, ny)
            if max(one) <= min(two) + slack or max(two) <= min(one) + slack:
                return False
    return True


def cradle(
    device: Part, *, name: str | None = None, screw: str = "10-32", material: str = "PETG"
) -> Assembly:
    """A small tray for one device, with a screw tab at each side. The two screws are on the X=0 line."""
    seat = seat_for("device", Spot(device, 0, 0))
    tab = 2 * washer_reach(screw)
    beside = max([seat.size[1] / 2 + LIP_GAP + LIP[0], *(abs(y) + seat.post / 2 for _, y in seat.holes)])
    length = seat.size[0] + (2 * POST_WALL if seat.holes else 0)
    width = 2 * (beside + tab)
    y = width / 2 - tab / 2
    label = name or f"cradle for {device.description}"
    return electronics_tray(
        {"device": Spot(device, 0, 0)}, size=(length, width), screws=[(0, -y), (0, y)], screw=screw,
        material=material, name=label,
    )  # fmt: skip
