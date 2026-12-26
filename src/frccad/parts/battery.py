"""The robot battery and the printed parts that hold it.

    from frccad.parts.battery import Battery, BatteryBox

    battery = Battery()                    # stands on z=0, long side along X
    box = BatteryBox()                     # a printed tray that fits it, screwed down through its floor

The box stops the battery from sliding. A strap over the top must hold it down, because the rules ask
that it stays put in any orientation (2026 R606). ``generators.drivetrain`` joins all three.
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass, field
from typing import TYPE_CHECKING, Any, ClassVar

from frccad.catalog.materials import density
from frccad.core.frames import Frame, Vec3
from frccad.core.interfaces import Face, Hole, HolePattern, Interface, Zone
from frccad.core.part import LOD, MassProperties, Origin, Part, Representation
from frccad.parts.bought import BoughtPart
from frccad.parts.fasteners import Screw, Washer
from frccad.units import inch, to_inch
from frccad.values import Sourced, Status

if TYPE_CHECKING:
    from build123d.topology import Compound, Solid

    Body = Solid | Compound


@dataclass(eq=False, kw_only=True)
class Battery(BoughtPart):
    """A 12 V battery standing on z=0, centred, with its long side along X.

    ``lift_out`` is the open height needed above it to pull it straight out. ``terminal_room`` covers the
    lugs and cables on top. Nobody publishes their height: measure your own battery with its cables fitted.
    The default is our estimate. ``size_tolerance`` is how far a legal battery may exceed the rule size on
    each side; 0.1 in is the 2026 value (R601).
    """

    component_id: str = "enersys.np18-12"
    lift_out: float = field(default=inch(8), metadata={"buy": False})
    terminal_room: float = field(default=inch(1.5), metadata={"buy": False})
    size_tolerance: float = field(default=inch(0.1), metadata={"buy": False})

    def __post_init__(self) -> None:
        self.color = self.color or "#34495e"

    def size(self) -> Vec3:
        return self.dim("length"), self.dim("width"), self.dim("height")

    def largest(self) -> Vec3:
        """The biggest battery the size rule allows, or this one if it is bigger. Holders use this."""
        out = []
        for name, own in zip(("length", "width", "height"), self.size(), strict=True):
            rule = self.component.value(f"rule_{name}").value
            out.append(max(own, rule + self.size_tolerance) if rule is not None else own)
        return out[0], out[1], out[2]

    def interfaces(self) -> Mapping[str, Interface]:
        length, width, height = self.size()
        big = self.largest()
        removal = Zone((big[0], big[1], self.lift_out), "battery removal")
        lugs = Zone((length, width, self.terminal_room), "battery terminals and cables")
        note = "height is an estimate until the team measures a battery with its cables"
        return {
            "mount": Interface("mount", Frame.looking((0, 0, 0), "-Z", "+X"), Face(length, width)),
            "top": Interface("top", Frame.at(z=height), Face(length, width)),
            "terminals": Interface("terminals", Frame.at(z=height), lugs, note),
            "removal": Interface("removal", Frame.at(z=height), removal),
        }

    def model(self) -> Body:
        from build123d import Box, Pos

        length, width, height = self.size()
        return Pos(0, 0, height / 2) * Box(length, width, height)


@dataclass(eq=False, kw_only=True)
class PrintedPart(Part):
    """A 3D-printed part that goes on the robot. Its holes are printed, so it has no drilling to do.

    The mass is for solid plastic. A real print with infill is lighter.
    """

    material: str = "PETG"

    default_origin: ClassVar[Origin] = Origin.PRINTED

    def representation(self, lod: LOD) -> Representation:
        return Representation.ENVELOPE if lod is LOD.ENVELOPE else Representation.EXACT

    def mass_properties(self) -> MassProperties:
        shape = self.shape()
        c, rho = shape.center(), density(self.material)
        if rho.value is None:
            mass = Sourced.unknown(f"no density for {self.material}")
        else:
            note = f"volume x {self.material} density, as if printed solid"
            mass = Sourced(shape.volume * 1e-9 * rho.value, Status.ESTIMATED, rho.source, note)
        return MassProperties(mass, (c.X, c.Y, c.Z), Status.ESTIMATED)


@dataclass(eq=False, kw_only=True)
class BatteryBox(PrintedPart):
    """A printed tray: a floor, four low walls, and a groove under the floor for the strap.

    The battery stands on ``seat``. ``mount`` is the underside with four counterbored holes for button-head
    screws on large washers, whose heads end below the battery. The inside fits the largest battery the size
    rule allows, plus ``clearance`` in total each way. The strap passes under the floor, so it holds battery
    and tray together and the screws hold the tray to the robot.
    """

    battery: Battery = field(default_factory=Battery)
    wall: float = 5.0
    floor: float = 8.0
    wall_height: float = inch(1.75)
    clearance: float = 1.0
    strap_width: float = inch(1.5)
    groove: float = 3.0
    screw: str = "10-32"
    screw_hole: float = inch(0.201)

    def __post_init__(self) -> None:
        self.color = self.color or "#e08a1e"
        if self.groove > self.floor - 4:
            raise ValueError("leave at least 4 mm of floor above the strap groove; make the floor thicker")
        if self.counterbore()[1] > self.floor - 3:
            raise ValueError("leave at least 3 mm under the screw heads; make the floor thicker")
        if self.wall_height <= self.floor:
            raise ValueError("wall_height counts from the underside, so it must be more than the floor")

    @property
    def inside(self) -> tuple[float, float]:
        length, width, _ = self.battery.largest()
        return length + self.clearance, width + self.clearance

    @property
    def outside(self) -> Vec3:
        a, b = self.inside
        return a + 2 * self.wall, b + 2 * self.wall, self.wall_height

    def screw_points(self) -> tuple[tuple[float, float], ...]:
        """The four screws, seen from above."""
        a, b = self.inside
        x, y = a / 2 - inch(0.75), b / 2 - inch(0.75)
        return ((-x, -y), (x, -y), (x, y), (-x, y))

    def counterbore(self) -> tuple[float, float]:
        """Diameter and depth that take a button head on a large washer, below the battery."""
        washer = Washer(thread=self.screw, style="large")
        head = Screw.lengths(self.screw, "button")[0]  # every length has the same head
        tall = Screw(thread=self.screw, head="button", length=head).head_height
        return washer.outer_diameter + 1.0, tall + washer.thickness + 0.5

    def interfaces(self) -> Mapping[str, Interface]:
        a, b = self.inside
        hole = Hole(self.screw_hole, for_fastener=self.screw)
        points = tuple((x, -y) for x, y in self.screw_points())
        return {
            "seat": Interface("seat", Frame.at(z=self.floor), Face(a, b)),
            "mount": Interface("mount", Frame.looking((0, 0, 0), "-Z", "+X"), HolePattern(points, hole)),
        }

    def build(self, lod: LOD) -> Body:
        from build123d import Box, Cylinder, Pos

        a, b = self.inside
        x, y, z = self.outside
        body: Any = Pos(0, 0, z / 2) * Box(x, y, z)
        body -= Pos(0, 0, self.floor + z / 2) * Box(a, b, z)
        body -= Pos(0, 0, 0) * Box(self.strap_width + 2, y + 2, 2 * self.groove)
        wide, deep = self.counterbore()
        for px, py in self.screw_points():
            body -= Pos(px, py, self.floor / 2) * Cylinder(self.screw_hole / 2, self.floor + 2)
            body -= Pos(px, py, self.floor - deep / 2) * Cylinder(wide / 2, deep)
        return body


@dataclass(eq=False, kw_only=True)
class BatteryStrap(Part):
    """A buckle strap round the battery and its tray. It comes off to change the battery.

    The buckle is not drawn and the mass is unknown. Its origin is under the middle of the battery. Tag its
    node ``removable``, so that the battery removal check knows it does not block the way.
    """

    battery: Battery = field(default_factory=Battery)
    width: float = inch(1.5)
    thickness: float = 2.0
    below: float = 2.0  # from the battery's underside down to the strap's outer face
    side: float = 0.0  # from the battery's long side out to the strap's inner face

    def __post_init__(self) -> None:
        self.color = self.color or "#202020"
        if self.below < self.thickness:
            raise ValueError("the strap passes under the battery, so `below` is at least its thickness")

    @property
    def description(self) -> str:
        return self.name or f"buckle strap, {to_inch(self.width):g} in wide"

    def interfaces(self) -> Mapping[str, Interface]:
        _, y, z = self.battery.size()
        return {
            "battery": Interface("battery", Frame.identity(), Face(self.width, y)),
            "top": Interface("top", Frame.at(z=z + self.thickness), Face(self.width, y)),
        }

    def build(self, lod: LOD) -> Body:
        from build123d import Box, Pos

        _, y, z = self.battery.size()
        inner_y, tall = y + 2 * self.side, z + self.thickness + self.below
        hole = tall - 2 * self.thickness
        ring: Any = Pos(0, 0, tall / 2 - self.below) * Box(self.width, inner_y + 2 * self.thickness, tall)
        return ring - Pos(0, 0, hole / 2 - self.below + self.thickness) * Box(self.width + 2, inner_y, hole)
