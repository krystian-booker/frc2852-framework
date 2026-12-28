"""Printed mounts for sensors, with the space each sensor looks through.

    from frccad.generators.sensor_mounts import beam_break, encoder_mount, sensor_bracket
    from frccad.parts.sensors import RangeSensor, ThroughBoreEncoder

    pair = beam_break(gap=300, diameter=8, length=20, height=40)     # measure the barrel of your own sensor
    eye = sensor_bracket(RangeSensor(component_id="ctre.canrange", sees=250, beam_width=60), height=50)
    angle = encoder_mount(ThroughBoreEncoder(), bolts=[(-30, -30), (30, -30), (30, 30), (-30, 30)])

Each returns an assembly that stands on z=0 and exposes its screw holes. What the sensor sees is a ``Zone``
called ``sensing``. The check ``electrical.beams`` reports any robot part inside it.

``electronics.fasten_devices(eye)`` adds the screws that hold a sensor to its bracket, when the catalog knows
how thick the sensor's ears are (``screw_seat_height``). The M3 screw that closes a beam-break clamp is not
added. The hole for it is there.
"""

from __future__ import annotations

import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from typing import TYPE_CHECKING, Any

from frccad.core.assembly import Assembly
from frccad.core.frames import Frame
from frccad.core.interfaces import Bore, HolePattern, Interface, Profile
from frccad.core.part import LOD
from frccad.generators.fastening import SlotPattern, washer_reach
from frccad.parts.battery import PrintedPart
from frccad.parts.electrical import Device
from frccad.parts.fasteners import Nut, thread
from frccad.parts.sensors import SENSING, BeamBreakHalf, ThroughBoreEncoder

if TYPE_CHECKING:
    from build123d.topology import Compound, Solid

    Body = Solid | Compound

NUT_ROOM = 0.3  # mm across flats, so that a nut presses in by hand


FOOT = Frame.looking((0, 0, 0), "-Z", "+X")  # every mount stands on z=0


# Any flat sensor ------------------------------------------------------------------------------------------


@dataclass(eq=False, kw_only=True)
class SensorBracket(PrintedPart):
    """An L-shaped bracket. The foot lies on z=0 behind the wall; the sensor is on the wall's +X face.

    The two foot holes are slots along X, so the sensor can be moved ``adjust`` mm towards its target and
    back. ``turn`` spins the sensor on the wall: at 0 its length is horizontal.
    """

    sensor: Device
    height: float  # from the foot's underside to the middle of the sensor
    turn: float = 0.0
    adjust: float = 10.0
    wall: float = 6.0
    screw: str = "10-32"

    def __post_init__(self) -> None:
        self.color = self.color or "#4a90a4"
        _, tall = self._spread()
        if self.height - tall / 2 < self.wall:
            raise ValueError(
                f"the sensor would hit the foot: height must be at least {tall / 2 + self.wall:.0f} mm"
            )

    def _spread(self) -> tuple[float, float]:
        """Width and height of the sensor on the wall."""
        a = math.radians(self.turn)
        x, y, _ = self.sensor.size()
        c, s = abs(math.cos(a)), abs(math.sin(a))
        return x * c + y * s, x * s + y * c

    @property
    def width(self) -> float:
        wide, _ = self._spread()
        return max(wide + 4, 4 * washer_reach(self.screw) + self.wall)

    @property
    def foot_length(self) -> float:
        hole = thread(self.screw).hole("close").diameter
        return self.adjust + 4 * hole + 6

    def _pattern(self) -> HolePattern:
        spec = self.sensor.interface("mount").spec
        if not isinstance(spec, HolePattern):
            raise ValueError(
                f"{self.sensor.description} has no screw holes; use generators.electronics.cradle"
            )
        return spec

    def interfaces(self) -> Mapping[str, Interface]:
        spec = self._pattern()
        seat = Frame.looking((0, 0, self.height), "+X", "+Y").turned(self.turn)
        points = tuple((x, -y) for x, y in spec.points)
        hole = thread(self.screw).hole("close")
        x = -self.wall - self.foot_length / 2
        y = (self.width - self.wall) / 2 - washer_reach(self.screw)  # beside the rib, which is wall/2 thick
        return {
            "seat": Interface("seat", seat, HolePattern(points, spec.hole)),
            "mount": Interface(
                "mount", FOOT, SlotPattern(((x, -y), (x, y)), hole, travel=self.adjust),
                f"middle of two slots, {self.adjust:g} mm of adjustment along X",
            ),
        }  # fmt: skip

    def build(self, lod: LOD) -> Body:
        from build123d import Box, Cylinder, Pos, SlotOverall, extrude

        _, tall = self._spread()
        top, w, t, back = self.height + tall / 2 + 2, self.width, self.wall, self.foot_length + self.wall
        body: Any = Pos(-t / 2, 0, top / 2) * Box(t, w, top)
        body += Pos(-back / 2, 0, t / 2) * Box(back, w, t)
        body += [Pos(0, side * (w / 2 - t / 4), 0) * _rib(back, min(top, back), t / 2) for side in (-1, 1)]
        table = self.interfaces()
        seat, mount = table["seat"], table["mount"]
        assert isinstance(seat.spec, HolePattern)
        assert isinstance(mount.spec, SlotPattern)
        hole = mount.spec.hole.diameter
        slot = SlotOverall(self.adjust + hole, hole)
        cuts = [Pos(x, -y, -1) * extrude(slot, t + 2) for x, y in mount.spec.points]
        at = seat.frame.to_location()
        cuts += [
            at * Pos(x, y, 0) * Cylinder(seat.spec.hole.diameter / 2, 3 * t) for x, y in seat.spec.points
        ]
        return body - cuts


def _rib(run: float, rise: float, thick: float) -> Any:
    """A triangular side rib in the XZ plane, centred on y=0, joining a wall at x=0 to a foot behind it."""
    from build123d import Plane, Polygon, extrude

    flat = Polygon((-run, 0), (0, 0), (0, rise), align=None)
    return extrude(Plane.XZ * flat, thick / 2, both=True)


def sensor_bracket(
    sensor: Device,
    *,
    height: float,
    turn: float = 0.0,
    adjust: float = 10.0,
    screw: str = "10-32",
    material: str = "PETG",
) -> Assembly:
    """A distance sensor, colour sensor, magnetic switch or touch sensor on an adjustable bracket.

    The sensor faces +X with its middle ``height`` above z=0. Exposes ``mount`` and, when the sensor has them,
    ``sensing`` or ``trigger``. For a touch sensor, add a hard stop that takes the load.
    """
    unit = Assembly(f"bracket for {sensor.description}")
    base = unit.add(
        SensorBracket(sensor=sensor, height=height, turn=turn, adjust=adjust, screw=screw, material=material),
        "bracket", at=Frame.identity(),
    )  # fmt: skip
    eye = unit.add(sensor, "sensor")
    unit.mount(eye["mount"], base["seat"])
    unit.expose("mount", base["mount"])
    for name in (SENSING, "trigger", "port"):
        if name in sensor.interfaces():
            unit.expose(name, eye[name])
    if guesses := sensor.guesses():
        unit.notes.append(
            f"{sensor.description}: not in the catalog: {'; '.join(guesses)}. Measure before printing."
        )
    return unit


# Beam break -----------------------------------------------------------------------------------------------


@dataclass(eq=False, kw_only=True)
class BarrelMount(PrintedPart):
    """A split block that clamps one barrel sensor. The beam leaves through its +X face, along +X.

    One M3 screw across the slit closes the clamp. Two screws hold the foot.
    """

    diameter: float
    length: float
    height: float  # from the foot's underside to the beam
    fit: float = 0.3  # mm of clearance on the diameter before the clamp is closed
    wall: float = 5.0
    screw: str = "10-32"

    def __post_init__(self) -> None:
        self.color = self.color or "#4a90a4"
        least = self.diameter / 2 + 2 * self.wall
        if self.height < least:
            raise ValueError(f"the beam is too low for this barrel: height must be at least {least:.0f} mm")

    @property
    def _block(self) -> tuple[float, float, float]:
        clamp = Nut(thread="M3").across_flats + 4
        return self.length * 0.7, self.diameter + 2 * self.wall + 2, self.height + self.diameter / 2 + clamp

    def interfaces(self) -> Mapping[str, Interface]:
        x, y, _ = self._block
        hole = thread(self.screw).hole("close")
        out = y / 2 + washer_reach(self.screw)
        bore = Bore(Profile.ROUND, self.diameter + self.fit, x)
        return {
            "bore": Interface("bore", Frame.looking((0, 0, self.height), "-X", "+Y"), bore),
            "mount": Interface("mount", FOOT, HolePattern(((-x / 2, -out), (-x / 2, out)), hole)),
        }

    def build(self, lod: LOD) -> Body:
        from build123d import Box, Cylinder, Pos, Rot

        x, y, z = self._block
        hole = thread(self.screw).hole("close").diameter
        room = washer_reach(self.screw)
        foot = y + 4 * room
        body: Any = Pos(-x / 2, 0, z / 2) * Box(x, y, z)
        body += Pos(-x / 2, 0, self.wall / 2) * Box(max(x, 2 * room), foot, self.wall)
        clamp = thread("M3").hole("close").diameter
        top = (z + self.height + self.diameter / 2) / 2
        mount = self.interfaces()["mount"].spec
        assert isinstance(mount, HolePattern)
        cuts = [
            Pos(-x / 2, 0, self.height) * Rot(0, 90, 0) * Cylinder((self.diameter + self.fit) / 2, x + 2),
            Pos(-x / 2, 0, (self.height + z + 1) / 2) * Box(x + 2, 2.0, z + 1 - self.height),
            Pos(-x / 2, 0, top) * Rot(90, 0, 0) * Cylinder(clamp / 2, y + 2),
        ]
        cuts += [Pos(px, -py, self.wall / 2) * Cylinder(hole / 2, self.wall + 2) for px, py in mount.points]
        return body - cuts


def beam_break(
    *,
    gap: float,
    diameter: float,
    length: float,
    height: float,
    beam_width: float = 5.0,
    screw: str = "10-32",
    material: str = "PETG",
) -> Assembly:
    """Both halves of a beam break in clamps, facing each other across ``gap`` mm along X.

    The origin is on the mounting surface, half way between the lenses. ``diameter`` and ``length`` are the
    barrel's, measured on the sensor you have, because the catalog gives none. The two clamps are separate
    prints: fix both to one rigid part, or they will not stay in line.
    """
    unit = Assembly("beam break")
    clamp = BarrelMount(diameter=diameter, length=length, height=height, screw=screw, material=material)
    left = unit.add(clamp, "sender_mount", at=Frame.at(-gap / 2))
    right = unit.add(clamp, "receiver_mount", at=Frame.at(gap / 2).turned(180))
    halves = (
        ("sender", left, BeamBreakHalf(diameter=diameter, length=length, beam=gap, beam_width=beam_width)),
        ("receiver", right, BeamBreakHalf(diameter=diameter, length=length)),
    )
    for name, holder, half in halves:
        node = unit.add(half, name)
        unit.on_shaft(node["barrel"], holder["bore"])
        unit.expose(f"{name}_mount", holder["mount"])
    unit.expose(SENSING, unit.nodes["sender"][SENSING])
    return unit


# Through-bore encoder -------------------------------------------------------------------------------------


@dataclass(eq=False, kw_only=True)
class EncoderPlate(PrintedPart):
    """A flat printed plate that holds a Through Bore Encoder over a shaft. The shaft runs along Z.

    The encoder sits on top. Its two ear screws go down into nuts in pockets on the underside.
    """

    encoder: ThroughBoreEncoder
    bolts: tuple[tuple[float, float], ...]
    shaft_hole: float
    thickness: float = 8.0
    screw: str = "10-32"

    def __post_init__(self) -> None:
        self.color = self.color or "#4a90a4"
        if len(self.bolts) < 2:
            raise ValueError("the plate needs at least two bolts, or it turns with the shaft and reads wrong")

    def _ears(self) -> HolePattern:
        spec = self.encoder.interface("mount").spec
        assert isinstance(spec, HolePattern)
        return spec

    def interfaces(self) -> Mapping[str, Interface]:
        ears, t = self._ears(), self.thickness
        hole = thread(self.screw).hole("close")
        bore = Bore(Profile.ROUND, self.shaft_hole, t)
        return {
            "seat": Interface(
                "seat", Frame.at(z=t), HolePattern(tuple((x, -y) for x, y in ears.points), ears.hole)
            ),
            "shaft": Interface("shaft", Frame.identity(), bore, "clears the shaft"),
            "mount": Interface("mount", FOOT, HolePattern(tuple((x, -y) for x, y in self.bolts), hole)),
        }

    def outline(self) -> tuple[tuple[float, float], tuple[float, float]]:
        """The plate's corners: round every bolt, and under the whole encoder."""
        margin = 2 * thread(self.screw).hole("close").diameter
        lo, hi = self.encoder.bounds()
        xs = [lo[0], hi[0], *(x + s * margin for x, _ in self.bolts for s in (-1, 1))]
        ys = [lo[1], hi[1], *(y + s * margin for _, y in self.bolts for s in (-1, 1))]
        return (min(xs), min(ys)), (max(xs), max(ys))

    def build(self, lod: LOD) -> Body:
        from build123d import Box, Cylinder, Pos, RegularPolygon, extrude

        (x0, y0), (x1, y1) = self.outline()
        t, ears = self.thickness, self._ears()
        body: Any = Pos((x0 + x1) / 2, (y0 + y1) / 2, t / 2) * Box(x1 - x0, y1 - y0, t)
        cuts = [Pos(0, 0, t / 2) * Cylinder(self.shaft_hole / 2, t + 2)]
        cuts += [Pos(x, -y, t / 2) * Cylinder(ears.hole.diameter / 2, t + 2) for x, y in ears.points]
        if ears.hole.for_fastener:
            nut = Nut(thread=ears.hole.for_fastener)
            flat = RegularPolygon((nut.across_flats + NUT_ROOM) / 2, 6, major_radius=False)
            cuts += [Pos(x, -y, -1) * extrude(flat, nut.height + 1.5) for x, y in ears.points]
        bolt = thread(self.screw).hole("close").diameter
        cuts += [Pos(x, y, t / 2) * Cylinder(bolt / 2, t + 2) for x, y in self.bolts]
        return body - cuts


def encoder_mount(
    encoder: ThroughBoreEncoder,
    *,
    bolts: Sequence[tuple[float, float]],
    shaft_hole: float = 16.0,
    thickness: float = 8.0,
    screw: str = "10-32",
    material: str = "PETG",
) -> Assembly:
    """A Through Bore Encoder on a printed plate. The shaft is the Z axis, and the plate stands on z=0.

    ``bolts`` are the plate's own screws, measured from the shaft. ``shaft_hole`` clears a 1/2 in hex shaft by
    default, whose corners measure 14.7 mm. Exposes ``bore`` for ``on_shaft``, ``mount``, ``port``.
    """
    unit = Assembly("encoder mount")
    plate = unit.add(
        EncoderPlate(
            encoder=encoder, bolts=tuple(bolts), shaft_hole=shaft_hole, thickness=thickness, screw=screw,
            material=material,
        ),
        "plate", at=Frame.identity(),
    )  # fmt: skip
    node = unit.add(encoder, "encoder")
    unit.mount(node["mount"], plate["seat"])
    unit.expose("mount", plate["mount"])
    unit.expose("bore", node["bore"])
    unit.expose("port", node["port"])
    unit.notes.append(
        f"Through Bore Encoder V{encoder.version}: set its limits in the code for this version, and "
        "measure the zero offset after it is bolted down."
    )
    return unit
