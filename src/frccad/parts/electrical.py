"""Control system parts: Systemcore, power distribution, radio, breaker, signal light, connectors and wire.

Every device lies flat: length along X, width along Y, its mounting face at z=0 and its lid facing +Z.

    from frccad.parts.electrical import PDH, Systemcore, Wire, device

    brain = Systemcore()              # .provisional is True until the 2027 manual and a real unit confirm it
    hub = PDH()                       # hub.channels -> {"high": 20, "low": 3, "switched": 1}
    imu = device("ctre.pigeon-2")     # any other boxed part in the catalog, by id
    feed = Wire(gauge_awg=12, path=((0, 0, 0), (100, 0, 0), (100, 80, 0)))
    net = Wire(ready_made="c2g.cat6-slim-patch-cable", path=((0, 0, 0), (100, 0, 0), (100, 80, 0)))

Catalog numbers are read when they are needed. A part whose size nobody has published raises
``MissingDataError`` when its shape is asked for, and says what to measure.
"""

from __future__ import annotations

import math
import re
import warnings
from collections.abc import Iterable, Mapping
from dataclasses import dataclass, field
from itertools import pairwise
from typing import TYPE_CHECKING, Any, ClassVar

from frccad.catalog.assets import place_cad
from frccad.catalog.registry import Component, component
from frccad.catalog.schema import InterfaceRecord
from frccad.core.frames import Frame, Vec3
from frccad.core.interfaces import Face, Hole, HolePattern, Interface, Port, Zone
from frccad.core.part import LOD, MassProperties, Representation
from frccad.parts.bought import BoughtPart
from frccad.units import to_internal
from frccad.values import MissingDataError, Sourced, Status

if TYPE_CHECKING:
    from build123d.topology import Compound, Solid

    Body = Solid | Compound

OUT_OF = {"+X": "+X", "-X": "-X", "+Y": "+Y", "-Y": "-Y", "+Z": "+Z"}
MISPLACED = 5.0  # mm: a maker's file further than this from our part is probably turned
CONTROL_WIRE_AWG = 22  # the size of CAN and sensor wire on REV and Systemcore cables


@dataclass(frozen=True, slots=True)
class Connector(Port):
    """A port wider than one wire: a plug, or a row of sockets that are drawn as one.

    ``size`` is the width and height of the sockets, along the frame's X and Y. None means that nobody has
    recorded it, and the connector check then says so. A plain ``Port`` is a single wire.
    """

    size: tuple[float, float] | None = None


def interface_record(part: Component, name: str) -> InterfaceRecord:
    found = next((i for i in part.record.interfaces if i.name == name), None)
    if found is None:
        raise MissingDataError(f"interface {name!r}", part.id)
    return found


def interface_value(part: Component, interface: str, name: str) -> Sourced:
    """A number kept under one of a component's catalog interfaces, in internal units."""
    record = interface_record(part, interface).values.get(name)
    return Sourced.unknown("not in the catalog") if record is None else part.record.sourced(record)


def socket_size(part: Component, interface: str) -> tuple[float, float] | None:
    """Width and height of a connector's opening, or of the whole row. None when the catalog has none."""
    width, height = (interface_value(part, interface, n).value for n in ("socket_width", "socket_height"))
    return None if width is None or height is None else (width, height)


def tie_notches(part: Component) -> tuple[float, ...]:
    """X of the cable-tie notches in the long edges of a part. Empty when the catalog has none."""
    for record in part.record.interfaces:
        for name in ("spacing", "notch_pitch"):
            if record.kind == "strap_notch" and name in record.values:
                half = interface_value(part, record.name, name).require(name, part.id) / 2
                return (-half, half)
    return ()


def positions(part: Component, interface: str) -> list[tuple[float, float]]:
    """The (x, y) places, in mm, that a catalog interface describes in words.

    Reads ``centre (-38.17, 26.22) mm`` and ``y = 28.54 mm, x = -4.91, 8.79 mm``.
    """
    text = interface_record(part, interface).position or ""
    if found := re.search(r"centre \((-?[\d.]+), *(-?[\d.]+)\) *mm", text):
        return [(float(found[1]), float(found[2]))]
    row = re.search(r"y = (-?[\d.]+) *mm, *x = ((?:-?[\d.]+(?:, *)?)+) *mm", text)
    if row:
        return [(float(x), float(row[1])) for x in re.findall(r"-?[\d.]+", row[2])]
    raise MissingDataError(f"position of {interface}", part.id)


def wire_component(gauge_awg: int) -> Component:
    welding = "generic.wire-6awg-welding" if gauge_awg == 6 else f"generic.wire-{gauge_awg}awg"
    return component(welding)


def bend_radius_min(gauge_awg: int | None) -> Sourced:
    """The tightest bend for a wire size, measured to the middle of the wire. Estimated: see the catalog.

    A ready-made cable has no wire size: use ``Wire.smallest_bend``, which knows both.
    """
    if gauge_awg is None:
        return Sourced.unknown()
    return wire_component(gauge_awg).value("bend_radius_min")


_THREADS = {"M3": 3.0, "M4": 4.0, "M5": 5.0, "M6": 6.0}  # an ISO metric thread is named by its size
_INCH_THREADS = ("8-32", "10-32", "1/4-20")


def screw_for(hole_diameter: float) -> str | None:
    """The largest common screw that passes a hole with at least 0.13 mm to spare, or None.

    That is just under what the standard close-fit hole leaves for #8 and #10, and too little for M5 in a
    #10 hole.
    """
    table = component("generic.thread-and-hole-table-inch").record.options
    sizes = _THREADS | {o["thread"]: o["major_dia_in"] * 25.4 for o in table if o["thread"] in _INCH_THREADS}
    fits = [(size, name) for name, size in sizes.items() if size + 0.13 <= hole_diameter]
    return max(fits)[1] if fits else None


class FromMakersFile(BoughtPart):
    """A bought part whose detailed shape comes from the cached and repaired copy of its maker's file.

    It warns when that file does not lie where the simplified part does, which means that nobody has said how
    the file's axes run. See :func:`frccad.catalog.assets.place_cad`.
    """

    def build(self, lod: LOD) -> Body:
        vendor = self._vendor() if lod is LOD.DETAILED else None
        if vendor is None:
            return self.model()
        body = vendor.body()
        (low, high), box = self.bounds(), body.bounding_box()
        off = max(abs(a - b) for a, b in zip((*low, *high), (*box.min, *box.max), strict=True))
        if off > MISPLACED:
            warnings.warn(
                f"{self.component_id}: the maker's file is up to {off:.0f} mm from where the simplified part "
                f"is. If it is turned or moved, add place_cad({self.component_id!r}, origin=..., z=..., "
                "x=...) beside the part's class",
                stacklevel=2,
            )
        return body


@dataclass(eq=False, kw_only=True)
class Device(FromMakersFile):
    """A boxed electrical part, built from its catalog length, width, height and hole pattern.

    ``port_room`` is the straight space, in mm, that a plug and its wire need outside each connector. Few
    makers publish it. Measure it with a real plug fitted; until then the connector check says so.
    """

    port_room: float | None = field(default=None, metadata={"buy": False})

    provisional: ClassVar[bool] = False
    pin_colour: ClassVar[str] = "#2b2f36"

    def __post_init__(self) -> None:
        self.color = self.color or self.pin_colour
        self._guessed: list[str] | None = None

    # Catalog reading --------------------------------------------------------------------------------------

    def size(self) -> Vec3:
        return self.dim("length"), self.dim("width"), self.dim("height")

    def _or_guess(self, value: Sourced, fallback: float, what: str) -> float:
        """The catalog value, or a stand-in that is reported by :meth:`guesses`."""
        if value.value is not None:
            return value.value
        if self._guessed is not None and what not in self._guessed:
            self._guessed.append(what)
        return fallback

    def guesses(self) -> list[str]:
        self._guessed = []
        try:
            self.interfaces()
            found = self._guessed
        except MissingDataError as missing:
            found = [str(missing)]
        finally:
            self._guessed = None
        return [*found, *self._shape_guesses()]

    def _shape_guesses(self) -> list[str]:
        spec = self.mount_interface().spec
        if not isinstance(spec, HolePattern):
            return []
        seat, width = self._head_pocket(spec.hole.diameter)
        if seat.value is None:
            return ["how high the screw heads rest (drawn on top of the part)"]
        return ["how wide the space for a screw head is"] if width == 2.2 * spec.hole.diameter else []

    # Interfaces -------------------------------------------------------------------------------------------

    def interfaces(self) -> Mapping[str, Interface]:
        length, width, height = self.size()
        out = {"top": Interface("top", Frame.at(z=height), Face(length, width))}
        out["mount"] = self.mount_interface()
        for port in self.ports():
            out[port.name] = port
        return out

    def ports(self) -> Iterable[Interface]:
        """Connectors. The base class has none, because the catalog does not say where they are."""
        return ()

    @property
    def ports_known(self) -> bool:
        """Whether this part says where its connectors are."""
        return type(self).ports is not Device.ports

    def _port(
        self,
        name: str,
        at: Vec3,
        way: str,
        connector: str,
        *,
        wire_awg: int | None = None,
        size: tuple[float, float] | None = None,
        single: bool = False,
        note: str = "",
    ) -> Interface:
        """``wire_awg`` is given for bare wire in a terminal, where the bend is all the room needed.

        ``size`` is across the side and up it. ``single`` is for one wire, which needs no size.
        """
        room = self.port_room
        if room is None and wire_awg is not None:
            room = bend_radius_min(wire_awg).value
        spec = Port(connector, room) if single else Connector(connector, room, size=size)
        return Interface(name, Frame.looking(at, OUT_OF[way], "+Y" if "X" in way else "+X"), spec, note)

    def mount_interface(self) -> Interface:
        """The screw holes, or a plain face for a part that has none. It points out of the base."""
        length, width, _ = self.size()
        seat = Frame.looking((0, 0, 0), "-Z", "+X")
        records = [i for i in self.component.record.interfaces if _is_mount(i.kind)]
        if not records:
            return Interface(
                "mount", seat, Face(length, width), "no screw holes: hold it with ties or a clip"
            )
        record = records[0]
        diameter = self._or_guess(
            interface_value(self.component, record.name, "hole_diameter"), 3.4, "mounting hole diameter"
        )
        points = tuple((x, -y) for x, y in self._hole_points(record))  # Y reads reversed from below
        return Interface("mount", seat, HolePattern(points, Hole(diameter, for_fastener=screw_for(diameter))))

    def _hole_points(self, record: InterfaceRecord) -> list[tuple[float, float]]:
        def get(name: str) -> Sourced:
            return interface_value(self.component, record.name, name)

        if record.kind == "hole_list":
            value = record.values["positions"]
            return [(to_internal(x, value.unit), to_internal(y, value.unit)) for x, y in _points(value.value)]
        if record.kind == "hole_row":
            half = get("spacing").require(f"{record.name}.spacing", self.component_id) / 2
            x0 = self._or_guess(get("offset_x"), 0.0, "where the hole row sits along the part")
            y0 = self._or_guess(get("offset_y"), 0.0, "where the hole row sits across the part")
            return [(x0 - half, y0), (x0 + half, y0)]
        x = get("spacing_x").require(f"{record.name}.spacing_x", self.component_id) / 2
        y = get("spacing_y").require(f"{record.name}.spacing_y", self.component_id) / 2
        if record.kind == "rectangular_hole_pattern":
            return [(-x, -y), (x, -y), (x, y), (-x, y)]
        way = record.values.get("diagonal")  # "+x+y" or "+x-y", seen from above
        self._or_guess(Sourced.calculated(1, "") if way else Sourced.unknown(), 1, "which diagonal has holes")
        side = -1 if way is not None and way.value == "+x-y" else 1
        return [(-x, -side * y), (x, side * y)]

    # Geometry ---------------------------------------------------------------------------------------------

    def model(self) -> Body:
        from build123d import Box, Pos

        length, width, height = self.size()
        return self._drilled(Pos(0, 0, height / 2) * Box(length, width, height))

    def _drilled(self, body: Any) -> Any:
        from build123d import Cylinder, Pos

        spec = self.mount_interface().spec
        if not isinstance(spec, HolePattern):
            return body
        _, _, height = self.size()
        drill = [
            Pos(x, -y, height / 2) * Cylinder(spec.hole.diameter / 2, height * 1.2) for x, y in spec.points
        ]
        seat, width = self._head_pocket(spec.hole.diameter)
        if seat.value is not None and seat.value < height:  # room for the screw heads above thin ears
            deep = height - seat.value + 1
            drill += [Pos(x, -y, seat.value + deep / 2) * Cylinder(width / 2, deep) for x, y in spec.points]
        return body - drill

    def _head_pocket(self, hole: float) -> tuple[Sourced, float]:
        """How high above the base a screw head rests, and how wide the space for it is."""
        record = next(i for i in self.component.record.interfaces if _is_mount(i.kind))
        seat, wide = (
            interface_value(self.component, record.name, n)
            for n in ("screw_seat_height", "screw_seat_diameter")
        )
        return seat, wide.value or 2.2 * hole  # see guesses()


_MOUNTS = ("rectangular_hole_pattern", "diagonal_hole_pair", "hole_row", "hole_list")


def _points(value: Any) -> list[tuple[float, float]]:
    return [(float(x), float(y)) for x, y in value]


def _is_mount(kind: str) -> bool:
    return kind in _MOUNTS


@dataclass(eq=False, kw_only=True)
class Systemcore(Device):
    """The 2027 robot controller. Provisional: from CAD dated 2026-11 and alpha documents.

    Every connector faces +Z, so the space above it must stay open. Its 4.5 mm holes do not pass a #10
    screw. ``plug_height`` is how far a fitted plug stands above the lid. Nobody has published it. Measure
    one and pass it here; until then the room above each port counts only the wire.
    """

    component_id: str = "limelight.systemcore"
    plug_height: float | None = field(default=None, metadata={"buy": False})

    provisional: ClassVar[bool] = True
    pin_colour: ClassVar[str] = "#d9dce1"

    @property
    def wire_room(self) -> float:
        """Straight wire behind a plug, plus the bend. The plug itself is not included."""
        bend = bend_radius_min(CONTROL_WIRE_AWG).require("bend radius", "sensor wire")
        return self.dim("free_wire_behind_connector") + bend

    def ports(self) -> Iterable[Interface]:
        room = self.port_room
        note = ""
        if room is None:
            room = self.wire_room + (self.plug_height or 0.0)
            note = "" if self.plug_height is not None else "plug height unknown: room counts the wire only"
        lid, tall = self.dim("lid_height"), self.dim("height")
        for record in self.component.record.interfaces:
            if record.cable_exit != "+Z":
                continue
            size = socket_size(self.component, record.name)
            for name, signals, (x, y) in _named_ports(record, positions(self.component, record.name)):
                z = tall if record.kind.startswith(("usb_a", "rj45")) else lid
                yield Interface(name, Frame.at(x, y, z), Connector(record.kind, room, signals, size), note)

    def interfaces(self) -> Mapping[str, Interface]:
        out = dict(super().interfaces())
        length, width, height = self.size()
        room = self.port_room if self.port_room is not None else self.wire_room + (self.plug_height or 0)
        size = (length, width, room)
        out["plug_room"] = Interface(
            "plug_room", Frame.at(z=height), Zone(size, "plugs and wire above Systemcore"), "provisional"
        )
        return out

    def model(self) -> Body:
        """A slab to the lid, and a raised block between the screw corners up to the tallest connector."""
        from build123d import Box, Pos

        length, width, height = self.size()
        lid = self.dim("lid_height")
        pattern = self.mount_interface().spec
        assert isinstance(pattern, HolePattern)
        clear = 2 * (length / 2 - max(x for x, _ in pattern.points) + pattern.hole.diameter)
        raised = Pos(0, 0, (lid + height) / 2) * Box(length - clear, width, height - lid)
        return self._drilled(Pos(0, 0, lid / 2) * Box(length, width, lid) + raised)


def _named_ports(
    record: InterfaceRecord, places: list[tuple[float, float]]
) -> Iterable[tuple[str, tuple[str, ...], tuple[float, float]]]:
    """One port for each place. ``can_s0_to_s4`` becomes can_s0 ... can_s4."""
    span = re.match(r"(.*?)(\d+)_to_\D*(\d+)$", record.name)
    if span is None:
        yield record.name, (), places[0]
        return
    names = [f"{span[1]}{i}" for i in range(int(span[2]), int(span[3]) + 1)]
    if len(names) == len(places):
        for name, place in zip(names, places, strict=True):
            yield name, (name,), place
    else:  # the catalog gives only the middle of the block of sockets
        yield span[1].rstrip("_"), tuple(names), places[0]


@dataclass(eq=False, kw_only=True)
class PowerDistribution(Device):
    """A power distribution device. ``PDH()`` is the usual one; pass ``component_id`` for another.

    Wires leave both long sides, so ``wires_left`` and ``wires_right`` are keep-clear zones. The battery
    input is at the -X end.
    """

    component_id: str = "rev.pdh"
    branch_wire_awg: int = field(default=12, metadata={"buy": False})

    pin_colour: ClassVar[str] = "#33373f"

    @property
    def channels(self) -> dict[str, int]:
        """How many circuits it can feed: ``high`` (motor controllers), ``low`` and ``switched``."""
        c = self.component
        high = c.value("high_current_channels")
        if high.known:
            return {
                "high": int(high.require("high_current_channels")),
                "low": int(c.value("low_current_channels").value or 0),
                "switched": int(c.value("switched_channels").value or 0),
            }
        return {"high": int(c.get("channels")), "low": 0, "switched": 0}

    @property
    def overall_height(self) -> float:
        fitted = self.component.value("height_with_breakers")
        return fitted.value if fitted.value is not None else self.dim("height")

    def size(self) -> Vec3:
        """Case length, width over the terminal levers, and height with breakers fitted."""
        over = self.component.value("width_over_terminals").value
        return self.dim("length"), over or self.dim("width"), self.overall_height

    @property
    def _input_end(self) -> float:
        """X of the battery terminals, which stick out past the case on some hubs."""
        length = self.dim("length")
        return length / 2 - (self.component.value("length_over_terminals").value or length)

    def ports(self) -> Iterable[Interface]:
        _, _, height = self.size()
        side, up = (interface_value(self.component, "battery_input", n) for n in ("offset_y", "offset_z"))
        y = self._or_guess(side, 0.0, "where the battery terminals sit across the input end")
        z = self._or_guess(up, height / 2, "how high the battery terminals are")
        size = socket_size(self.component, "battery_input")
        yield self._port(
            "battery_input", (self._input_end, y, z), "-X", "lever terminals", wire_awg=6, size=size,
            note="both terminals, positive and negative",
        )  # fmt: skip

    def interfaces(self) -> Mapping[str, Interface]:
        out = dict(super().interfaces())
        length, width, height = self.size()
        room = self.port_room or bend_radius_min(self.branch_wire_awg).require("bend radius", "branch wire")
        for name, side in (("wires_left", 1), ("wires_right", -1)):
            seat = Frame.looking((0, side * width / 2, height / 2), "+Y" if side > 0 else "-Y", "+X")
            out[name] = Interface(name, seat, Zone((length, height, room), "wires leaving the power hub"))
        return out

    def model(self) -> Body:
        """The case at its body size, and a terminal strip along each long side at the size over terminals."""
        from build123d import Box, Pos

        length, width, height = self.size()
        body = Pos(0, 0, height / 2) * Box(length, self.dim("width"), height)
        pattern = self.mount_interface().spec
        assert isinstance(pattern, HolePattern)
        strip = 2 * max(x for x, _ in pattern.points) - 4 * pattern.hole.diameter
        body += Pos(0, 0, height / 2) * Box(strip, width, height / 2)
        inputs = next(iter(self.ports()))
        assert isinstance(inputs.spec, Connector)
        (x, y, z), (wide, tall) = inputs.frame.origin, inputs.spec.size or (width / 4, height / 2)
        return self._drilled(body + Pos(x / 2, y, z) * Box(-x, wide, tall))


def PDH(**fields: Any) -> PowerDistribution:  # noqa: N802 - reads like the part it makes
    """REV Power Distribution Hub."""
    return PowerDistribution(component_id="rev.pdh", **fields)


@dataclass(eq=False, kw_only=True)
class Radio(Device):
    """The VH-109 robot radio. It has no screw holes: hold it with ``generators.electronics.cradle(Radio())``.

    Do not use this outline for the Robot Radio V2, whose size is not published.
    """

    component_id: str = "vivid.vh-109"

    pin_colour: ClassVar[str] = "#1f3a5f"

    def ports(self) -> Iterable[Interface]:
        """One port for all the sockets of an end, and then the two that a robot uses, which are in end B."""
        length, _, height = self.size()
        for name, side in (("ports_end_a", -1), ("ports_end_b", 1), ("rio", 1), ("power_in", 1)):
            y, z = (interface_value(self.component, name, n) for n in ("offset_y", "offset_z"))
            at = (
                side * length / 2,
                self._or_guess(y, 0.0, f"where the sockets of {name} are across the end"),
                self._or_guess(z, height / 2, f"how high the sockets of {name} are"),
            )
            kind = interface_record(self.component, name).kind
            size = socket_size(self.component, name)
            yield self._port(name, at, "+X" if side > 0 else "-X", kind, size=size)


@dataclass(eq=False, kw_only=True)
class MainBreaker(Device):
    """The 120 A main breaker. ``hand_room`` is open space above it, so it can be switched off quickly.

    The dimensions come from a distributor's catalogue. Measure a real one before drilling a plate.
    """

    component_id: str = "bussmann.cb185-120"
    hand_room: float = field(default=75.0, metadata={"buy": False})  # our choice: room for a flat hand

    pin_colour: ClassVar[str] = "#3b3b3b"

    def interfaces(self) -> Mapping[str, Interface]:
        out = dict(super().interfaces())
        length, width, height = self.size()
        zone = Zone((length, width, self.hand_room), "reaching the main breaker")
        out["access"] = Interface("access", Frame.at(z=height), zone)
        return out

    def ports(self) -> Iterable[Interface]:
        """Where each cable leaves the breaker, in line with its stud. The studs are on opposite corners."""
        length, _, _ = self.size()
        z = self.dim("base_thickness")
        studs = interface_record(self.component, "terminals").values["stud_positions"]
        for (x, y), (name, way) in zip(
            sorted(_points(studs.value)), (("battery_stud", "-X"), ("load_stud", "+X")), strict=True
        ):
            note = f"the stud is {length / 2 - abs(x):.1f} mm in from this end"
            at = (length / 2 if x > 0 else -length / 2, y, z)
            yield self._port(name, at, way, "1/4-28 stud", wire_awg=6, single=True, note=note)

    def model(self) -> Body:
        from build123d import Box, Pos

        length, width, height = self.size()
        base = self.dim("base_thickness")
        pattern = self.mount_interface().spec
        assert isinstance(pattern, HolePattern)
        clear = length / 2 - max(x for x, _ in pattern.points) + pattern.hole.diameter
        body = Pos(0, 0, base / 2) * Box(length, width, base)
        body += Pos(0, 0, (base + height) / 2) * Box(length - 2 * clear, width, height - base)
        return self._drilled(body)


@dataclass(eq=False, kw_only=True)
class BatteryConnector(Device):
    """One half of an SB50 battery connector, mating face at +X. ``mated=True`` draws the joined pair."""

    component_id: str = "anderson.sb50"
    mated: bool = field(default=False, metadata={"buy": False})
    pull_room: float = field(default=60.0, metadata={"buy": False})  # our choice: room to grip and pull

    pin_colour: ClassVar[str] = "#b3261e"

    def size(self) -> Vec3:
        length = self.dim("mated_length") if self.mated else self.dim("length")
        return length, self.dim("width"), self.dim("height")

    def _hole_points(self, record: InterfaceRecord) -> list[tuple[float, float]]:
        spacing = interface_value(self.component, record.name, "spacing").require("hole spacing", self.name)
        half = self.dim("length")
        from_face = self._or_guess(
            interface_value(self.component, record.name, "first_hole_from_face"),
            half - 1.5 * spacing,
            "how far the first hole is behind the mating face",
        )
        fixed_end = -self.size()[0] / 2
        first = fixed_end + half - from_face
        return [(first, 0.0), (first - spacing, 0.0)]

    def ports(self) -> Iterable[Interface]:
        length, width, height = self.size()
        size = (width, height)
        yield self._port("cable", (-length / 2, 0, height / 2), "-X", "6 AWG pair", wire_awg=6, size=size)
        if not self.mated:
            grip = Connector("SB50", self.pull_room, size=size)
            yield Interface("plug", Frame.looking((length / 2, 0, height / 2), "+X", "+Y"), grip)


NECK_ROOM = 0.5  # mm that the light's neck is drawn smaller than its hole


@dataclass(eq=False, kw_only=True)
class SignalLight(BoughtPart):
    """The robot signal light. Pass sizes that you measured yourself to replace the catalog's.

    ``mount`` lies on a panel that has a ``panel_hole`` for its neck. ``behind`` is the room its body and
    terminals need under the panel, and the wire is joined at ``terminals``, under that.
    """

    component_id: str = "rockwell.855pb-b12me522"
    diameter: float | None = field(default=None, metadata={"buy": False})
    height: float | None = field(default=None, metadata={"buy": False})
    mount_hole: float | None = field(default=None, metadata={"buy": False})

    def _need(self, name: str) -> float:
        value = getattr(self, name)
        return self.dim(name) if value is None else value

    @property
    def panel_hole(self) -> Hole:
        return Hole(self._need("mount_hole"))

    def interfaces(self) -> Mapping[str, Interface]:
        d, h = self._need("diameter"), self._need("height")
        deep = self.dim("depth_behind_panel")
        wire = Port("two wires", bend_radius_min(CONTROL_WIRE_AWG).value)
        return {
            "mount": Interface("mount", Frame.looking((0, 0, 0), "-Z", "+X"), Face(d, d)),
            "top": Interface("top", Frame.at(z=h), Face(d, d)),
            "behind": Interface(
                "behind", Frame.looking((0, 0, 0), "-Z", "+X"),
                Zone((d, d, deep), "the light's body, terminals and wires"),
            ),
            "terminals": Interface("terminals", Frame.looking((0, 0, -deep), "-Z", "+X"), wire),
        }  # fmt: skip

    def guesses(self) -> list[str]:
        return [f"width of the part behind the panel (drawn {NECK_ROOM:g} mm smaller than its hole)"]

    def model(self) -> Body:
        """The light on the panel, and the neck and terminals that go through its hole. Not its nut."""
        from build123d import Cylinder, Pos

        h, deep = self._need("height"), self.dim("depth_behind_panel")
        neck = Pos(0, 0, -deep / 2) * Cylinder((self._need("mount_hole") - NECK_ROOM) / 2, deep)
        body: Any = Pos(0, 0, h / 2) * Cylinder(self._need("diameter") / 2, h) + neck
        return body


# REV draws these parts standing on edge: the file's Y is our Z. The hub's battery terminals are at the
# file's +Z end, which is our -X.
place_cad("rev.radio-power-module", z="-Y", x="+X")
place_cad("rev.pdh", z="-X", x="-Y")

_CLASSES: dict[str, type[Device]] = {
    "limelight.systemcore": Systemcore,
    "rev.pdh": PowerDistribution,
    "ctre.pdp-2": PowerDistribution,
    "ctre.pdp": PowerDistribution,
    "andymark.ampd": PowerDistribution,
    "thriftybot.power-hub": PowerDistribution,
    "vivid.vh-109": Radio,
    "bussmann.cb185-120": MainBreaker,
    "anderson.sb50": BatteryConnector,
}


def device(component_id: str, **fields: Any) -> Device:
    """The part for a boxed device in the catalog, such as ``device("rev.mini-power-module")``.

    Motor controllers are in :mod:`frccad.parts.controllers`, and sensors in :mod:`frccad.parts.sensors`.
    """
    found = component(component_id)  # a wrong id fails here, with suggestions
    if found.category in {"motor", "motor_controller"}:
        raise ValueError(f"{found.name} is made by frccad.parts.motors.motor() or parts.controllers.SparkMax")
    return _CLASSES.get(component_id, Device)(component_id=component_id, **fields)


# Wire ----------------------------------------------------------------------------------------------------

STRAIGHT = 0.1  # mm: a point no further than this from the line between its neighbours is not a bend


def _off_line(point: Vec3, start: Vec3, end: Vec3) -> float:
    """How far a point is from a line segment."""
    along = [b - a for a, b in zip(start, end, strict=True)]
    to = [b - a for a, b in zip(start, point, strict=True)]
    size = math.sumprod(along, along)
    part = max(0.0, min(1.0, math.sumprod(along, to) / size)) if size > 0 else 0.0
    return math.dist(to, [part * a for a in along])


@dataclass(eq=False, kw_only=True)
class Wire(BoughtPart):
    """A run of wire along straight lines through ``path``, with a round bend at each corner.

    ``gauge_awg`` is 22, 18, 14, 12, 10 or 6. ``conductors`` lays that many side by side as one bundle.
    Instead of a gauge, ``ready_made`` is the catalog id of a ready-made cable, such as a network cable. The
    shortest listed one that is long enough is then chosen. How long its plugs are is not counted.
    ``bend_radius`` is to the middle of the wire; leave it out to use the smallest the catalog allows.
    """

    component_id: str = ""
    gauge_awg: int | None = None
    ready_made: str = ""
    path: tuple[Vec3, ...]
    bend_radius: float | None = None
    conductors: int = 1

    def __post_init__(self) -> None:
        if (self.gauge_awg is None) == (not self.ready_made):
            raise ValueError(
                "give a wire either gauge_awg, such as 12, or ready_made, the catalog id of a cable"
            )
        if len(self.path) < 2:
            raise ValueError("a wire needs a path of at least two points")
        for a, b in pairwise(self.path):
            if math.dist(a, b) < 1e-6:
                raise ValueError(f"two points in a row are the same: {a}")
        if self.conductors < 1:
            raise ValueError("conductors must be 1 or more")
        self.color = self.color or ("#2c6fbb" if self.ready_made else "#c0392b")
        if self.gauge_awg is not None:
            self.component_id = wire_component(self.gauge_awg).id
            return
        self.component_id = self.ready_made
        if self.conductors != 1:
            raise ValueError("draw each cable by itself: conductors is for single wires")
        if self.part_number is None:
            self.part_number = self._long_enough()

    def _long_enough(self) -> str | None:
        """The shortest listed cable that covers the run. None when the catalog lists no lengths."""
        sold = {
            o["part_number"]: to_internal(o["length"]["value"], o["length"]["unit"])
            for o in self.component.record.options if "length" in o
        }  # fmt: skip
        fits = [(length, number) for number, length in sold.items() if length >= self.length()]
        if sold and not fits:
            raise ValueError(
                f"this run is {self.length():.0f} mm and the longest listed {self.component.name} is "
                f"{max(sold.values()):.0f} mm. Move the devices closer, or add a longer one to the catalog"
            )
        return min(fits)[1] if fits else None

    @property
    def description(self) -> str:
        if self.ready_made:
            return self.name or f"{self.component.name}, {self.option.get('name', 'length not listed')}"
        count = f"{self.conductors} x " if self.conductors > 1 else ""
        return self.name or f"{count}{self.gauge_awg} AWG wire, {self.length():.0f} mm"

    @property
    def diameter(self) -> float:
        """Over the insulation, using the thicker listed wire. A bundle counts as one round of equal area."""
        c = self.component
        for name in ("od", "od_general_purpose", "od_thin_wall"):
            if c.value(name).known:
                packing = 1.0 if self.conductors == 1 else math.sqrt(self.conductors / 0.75)
                return c.get(name) * packing
        raise MissingDataError("outside diameter", c.id)

    @property
    def radius_wanted(self) -> float:
        if self.bend_radius is not None:
            return self.bend_radius
        return self.smallest_bend.require("bend_radius_min", self.component_id)

    @property
    def smallest_bend(self) -> Sourced:
        """The tightest bend that the catalog allows, to the middle of the wire."""
        return self.component.value("bend_radius_min")

    def turning_points(self) -> list[Vec3]:
        """The path without the points that lie on a straight run, such as a clip or a grommet."""
        kept = [self.path[0]]
        for here, after in pairwise(self.path[1:]):
            if _off_line(here, kept[-1], after) > STRAIGHT:
                kept.append(here)
        return [*kept, self.path[-1]]

    def corners(self) -> list[tuple[Vec3, float, float]]:
        """Each corner: where it is, the turn in degrees, and the largest radius its straight parts allow.

        A bend of radius r uses r x tan(turn / 2) of the straight part on each side of its corner, so two
        corners with a run of length L between them have room for r = L / (tan + tan) each.
        """
        p = self.turning_points()
        runs = [math.dist(a, b) for a, b in pairwise(p)]
        ways = [[(b - a) / run for a, b in zip(p[i], p[i + 1], strict=True)] for i, run in enumerate(runs)]
        turns = [math.acos(max(-1.0, min(1.0, math.sumprod(u, v)))) for u, v in pairwise(ways)]
        uses = [0.0, *(math.tan(t / 2) for t in turns), 0.0]  # nothing bends at the two ends
        return [
            (
                p[i],
                math.degrees(t),
                min(runs[i - 1] / (uses[i - 1] + uses[i]), runs[i] / (uses[i] + uses[i + 1])),
            )
            for i, t in enumerate(turns, 1)
        ]

    def tightest_bend(self) -> tuple[Vec3, float] | None:
        """The sharpest corner as it will really be bent: (where, radius). None for a straight wire."""
        bends = [(where, min(self.radius_wanted, room)) for where, _, room in self.corners()]
        return min(bends, key=lambda b: b[1]) if bends else None

    def length(self) -> float:
        """Length along the middle of the wire, with rounded corners."""
        total = sum(math.dist(a, b) for a, b in pairwise(self.turning_points()))
        for _, turn, room in self.corners():
            r, half = min(self.radius_wanted, room), math.radians(turn) / 2
            total -= 2 * r * (math.tan(half) - half)
        return total

    def interfaces(self) -> Mapping[str, Interface]:
        first, last = self.path[0], self.path[-1]
        back = [a - b for a, b in zip(first, self.path[1], strict=True)]
        on = [b - a for a, b in zip(self.path[-2], last, strict=True)]
        spec = Port("plug" if self.ready_made else f"{self.gauge_awg} AWG wire end")
        return {
            "start": Interface("start", Frame.looking(first, back), spec),
            "end": Interface("end", Frame.looking(last, on), spec),
        }

    def mass(self) -> Sourced:
        per = self.component.value("mass_per_length")
        if per.value is None:
            return per
        note = f"{self.length():.0f} mm at the catalog mass per length"
        return Sourced(
            per.value * self.length() / 1000 * self.conductors, Status.CALCULATED, per.source, note
        )

    def representation(self, lod: LOD) -> Representation:
        return Representation.ENVELOPE if lod is LOD.ENVELOPE else Representation.SIMPLIFIED

    def model(self) -> Body:
        from build123d import Circle, FilletPolyline, Plane, Polyline, sweep

        corners = self.corners()
        points = self.turning_points()
        if corners:
            limit = min(min(self.radius_wanted, room) for _, _, room in corners)
            line = FilletPolyline(*points, radius=max(limit * 0.999, 0.05))
        else:
            line = Polyline(*points)
        way = [b - a for a, b in zip(points[0], points[1], strict=True)]
        start = Frame.looking(points[0], way).to_location()
        return sweep(Plane(start) * Circle(self.diameter / 2), path=line)

    def mass_properties(self) -> MassProperties:
        c = self.shape().center()
        return MassProperties(self.mass(), (c.X, c.Y, c.Z), Status.CALCULATED)
