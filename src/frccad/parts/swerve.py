"""The SDS MK4i swerve module with NEO V1.1 or NEO Vortex motors.

    from frccad.parts.swerve import mk4i

    module = mk4i(ratio="L2", motor="rev.neo-vortex")   # an Assembly
    robot.add(module, "fl", at=Frame.at(wheelbase / 2, track / 2))
    robot.joints()                                      # {"fl/steer": ...} turns the wheel about +Z

**Coordinates.** The origin is on the floor, straight under the steering axis. The outer frame corner is
towards +X and +Y, so an unturned module is the robot's front left. The same module fits the other corners
when it is *turned*, never mirrored: back left 90, back right 180, front right -90 degrees. Pass
``heading`` to undo that turn for the wheel, so that all four wheels point forward at the home pose.

**Frame rails** are 2 x 1 in tube on edge, held between two plates. ``rail_x`` is the seat for the rail that
runs away along -X, and ``rail_y`` for the one along -Y. X of each seat is the distance from the tube's cut
end. The frame screws come up from below, so ``clamp_x`` and ``clamp_y`` meet the tubes' undersides.

**Motors.** SDS documents NEO V1.1, and NEO Vortex with the 8 mm keyed shaft. Anything else is refused.
"""

from __future__ import annotations

import math
import re
from collections.abc import Iterable, Mapping
from dataclasses import dataclass, field
from enum import StrEnum
from fractions import Fraction
from functools import lru_cache
from typing import TYPE_CHECKING, Any, Literal

from frccad.calc.transmission import belt_center_distance
from frccad.catalog.assets import place_cad
from frccad.catalog.registry import CatalogError, Component, component
from frccad.core.assembly import Assembly, Joint
from frccad.core.frames import Frame
from frccad.core.interfaces import Bore, Face, Hole, HolePattern, Interface, Profile, Shaft
from frccad.core.part import LOD, MassProperties, Part, Representation
from frccad.parts.bought import BoughtPart
from frccad.parts.controllers import tap_drill
from frccad.parts.electrical import interface_record, interface_value
from frccad.parts.fasteners import Screw
from frccad.parts.motors import motor as make_motor
from frccad.parts.sensors import CANcoder
from frccad.units import inch, to_inch, to_internal
from frccad.values import Sourced, Status

if TYPE_CHECKING:
    from build123d.topology import Compound, Solid

    Body = Solid | Compound

MODULE = "sds.mk4i"
KIT_16T = "sds.mk4i-16t-adapter-kit"
NEO = "rev.neo-v1-1"
VORTEX = "rev.neo-vortex"
WHEELS = {"billet": "sds.wheel-billet-4x1-5", "colson": "sds.wheel-colson-4x1-5"}
GEAR_PITCH = 20  # teeth per inch of pitch diameter: SDS lists every spur gear in the module as "20DP"
BELT_PITCH = 5.0  # mm: the steering belt is HTD 5M
Role = Literal["drive", "steer"]

# SDS's file has its origin at the outer frame corner on the floor, +Y up, with the module in -X and -Z.
_CORNER = component(MODULE).get("steering_axis_offset")
place_cad(MODULE, origin=(_CORNER, _CORNER, 0), z="+X", x="+Y")


@lru_cache
def _output_of(motor: str) -> Shaft:
    """The shaft of a motor. A module asks for it each time that anybody looks at one of its interfaces."""
    shaft = make_motor(motor).interface("output").spec
    assert isinstance(shaft, Shaft)
    return shaft


# Gearing --------------------------------------------------------------------------------------------------


@dataclass(frozen=True, slots=True)
class DriveRatio:
    """One published gearing. ``stages`` are (driving teeth, driven teeth), from the motor to the wheel."""

    name: str
    stages: tuple[tuple[int, int], ...]
    adapter: str | None = None  # the extra kit it needs

    @property
    def ratio(self) -> Fraction:
        """Motor turns for one turn of the wheel."""
        out = Fraction(1)
        for driving, driven in self.stages:
            out *= Fraction(driven, driving)
        return out

    @property
    def pinion(self) -> int:
        return self.stages[0][0]


def drive_ratios() -> dict[str, DriveRatio]:
    """Every gearing SDS sells for the MK4i. The ones with a "+" need the 16-tooth adapter kit."""
    out: dict[str, DriveRatio] = {}
    published: dict[str, float] = {}
    for o in component(MODULE).record.options:
        if "pinion" in o:
            bevel, wheel = (int(t) for t in str(o["bevel"]).split(":"))
            stages = (
                (o["pinion"], o["first_driven"]),
                (o["second_driving"], o["second_driven"]),
                (bevel, wheel),
            )
            out[o["key"]] = DriveRatio(o["key"], stages)
            published[o["key"]] = o["drive_ratio"]
    for o in component(KIT_16T).record.options:
        base = out.get(str(o["key"]).rstrip("+")) if "drive_ratio" in o else None
        if base is not None:
            # The kit changes only the first pinion, so its tooth count follows from the two ratios.
            pinion = round(base.pinion * float(base.ratio) / o["exact"])
            stages = ((pinion, base.stages[0][1]), *base.stages[1:])
            out[o["key"]] = DriveRatio(o["key"], stages, KIT_16T)
            published[o["key"]] = o["drive_ratio"]
    for name, found in out.items():
        if abs(float(found.ratio) - published[name]) > 0.011:  # printed to two places
            raise CatalogError(
                f"{MODULE} {name}: teeth give {float(found.ratio):.3f}, SDS prints {published[name]}"
            )
    return out


def drive_ratio(name: str) -> DriveRatio:
    known = drive_ratios()
    if name not in known:
        raise ValueError(f"no MK4i ratio {name!r}; SDS sells {', '.join(known)}")
    return known[name]


def steering_ratio() -> Fraction:
    """Motor turns for one turn of the wheel fork: a 14:50 gear pair, then the belt."""
    record = component(MODULE)
    big, small = (int(t) for t in (record.text("steering_belt_pulley_teeth") or "").split(":"))
    first = next(iter(drive_ratios().values())).stages[0]  # SDS gives steering the same first gear pair
    ratio = Fraction(first[1], first[0]) * Fraction(big, small)
    printed = record.get("steering_ratio")
    if abs(float(ratio) - printed) > 0.001:
        raise CatalogError(f"{MODULE}: steering teeth give {float(ratio):.4f}, SDS prints {printed}")
    return ratio


def free_speed(ratio: str, motor_rpm: float) -> float:
    """No-load ground speed in m/s with a new wheel. A real robot is slower.

    v = motor speed / ratio x pi x wheel diameter. State which motor speed you used: SDS's own table uses
    5,820 rpm for NEO, and REV publishes 5,676.
    """
    per_second = motor_rpm / float(drive_ratio(ratio).ratio) / 60
    return per_second * math.pi * component(MODULE).get("wheel_diameter") / 1000


# Which motors are allowed ---------------------------------------------------------------------------------


class Support(StrEnum):
    DOCUMENTED = "documented"  # SDS says it works
    INFERRED = "inferred"  # made of documented halves, but nobody at SDS says so
    UNDOCUMENTED = "undocumented"  # might fit; no source says it works
    IMPOSSIBLE = "impossible"  # the mounting holes or shaft do not match


class UnsupportedBuildError(ValueError):
    """These parts are not documented to work together."""


def support(drive_motor: str, steer_motor: str | None = None) -> tuple[Support, str]:
    """How well a motor choice is supported in an MK4i, and why."""
    pair = (drive_motor, steer_motor or drive_motor)
    module = component(MODULE)
    for id in pair:
        motor = component(id)
        if motor.category != "motor":
            raise ValueError(f"{id} is not a motor")
        circle = interface_value(module, "motor_mount_drive", "diameter").require("motor bolt circle", MODULE)
        if abs(_bolt_circle(motor) - circle) > 0.1:
            return Support.IMPOSSIBLE, f"the bolt circle of {motor.name} does not match the module's"
    unknown = [component(id).name for id in dict.fromkeys(pair) if id not in module.record.compatible_with]
    if unknown:
        return Support.UNDOCUMENTED, f"SDS does not document {' or '.join(unknown)} in the MK4i; ask SDS"
    if pair[0] != pair[1]:
        return Support.INFERRED, "SDS documents each motor alone, not this mix of two"
    return Support.DOCUMENTED, "SDS sells the module and pinion kit for this motor"


def _bolt_circle(motor: Component) -> float:
    """The bolt circle of a motor's mounting face, or 0 when the catalog has none."""
    for record in motor.record.interfaces:
        if record.name in {"front_mount", "front_mount_docked"} and "diameter" in record.values:
            return motor.record.sourced(record.values["diameter"]).value or 0.0
    return 0.0


def clockings(motor_holes: Iterable[float], needed: Iterable[float]) -> list[float]:
    """Every way to turn a motor so that each needed hole meets a tapped one. All in degrees.

    A NEO has 7 holes and a SPARK Flex 6, both on a 45 degree grid with gaps, so not every turn works.
    """
    have, want = list(motor_holes), list(needed)

    def met(angle: float) -> bool:
        return any(abs((angle - a + 180) % 360 - 180) < 0.5 for a in have)

    turns = {round((want[0] - a) % 360, 3) for a in have}
    return sorted(t for t in turns if all(met(w - t) for w in want))


# The module itself ----------------------------------------------------------------------------------------


@dataclass(eq=False, kw_only=True)
class MK4iBody(BoughtPart):
    """Everything in the module that does not steer: three plates, spacers, gears and the encoder guard.

    ``build_mk4i`` checks the choices; use :func:`mk4i` rather than this class.
    """

    component_id: str = MODULE
    ratio: str = "L2"
    drive_motor: str = VORTEX
    steer_motor: str = VORTEX
    wheel: Literal["billet", "colson"] = "billet"
    rail_start: float = field(default=inch(4.25), metadata={"buy": False})

    def __post_init__(self) -> None:
        self.color = self.color or "#aeb6bf"
        self.gearing = drive_ratio(self.ratio)
        least = self.dim("tube_end_min_offset")
        if self.rail_start < least:
            raise ValueError(
                f"the frame tube would hit the module's plates: it must start at least {least:.1f} mm from "
                f"the outer corner, not {self.rail_start:.1f} mm"
            )

    @property
    def description(self) -> str:
        return self.name or f"SDS MK4i, {self.ratio}, {self.wheel} wheel"

    # Where things are -------------------------------------------------------------------------------------

    @property
    def corner(self) -> float:
        """The outer frame corner is at (corner, corner)."""
        return self.dim("steering_axis_offset")

    def _kit(self, name: str) -> float | None:
        return component(KIT_16T).value(name).value if self.gearing.adapter else None

    def motor_axis(self, role: Role) -> tuple[float, float]:
        near, far = self.dim("drive_motor_axis_y"), self.dim("drive_motor_axis_x")
        if role == "drive":
            far = self._kit("drive_motor_axis_x") or far
            return self.corner - near, self.corner - far
        return self.corner - far, self.corner - near

    def motor_face(self, role: Role) -> float:
        """Height of the motor's mounting face above the floor."""
        moved = self._kit("motor_face_height") if role == "drive" else None
        if moved is not None:
            return moved
        motor = self.drive_motor if role == "drive" else self.steer_motor
        thin = component("sds.semicircle-spacer").get("thickness") if motor == VORTEX else 0.0
        return self.dim("motor_mount_face_height") - thin

    def on_adapter(self, role: Role) -> bool:
        """Whether this motor sits on the 16T kit's adapter plate. Only the drive motor can."""
        return role == "drive" and self.gearing.adapter is not None

    def motor_holes(self, role: Role) -> list[float]:
        """Directions of the motor screws from the motor's axis, in part coordinates.

        There are three, or four on the 16T adapter. The catalog gives them for the drive motor in the axes of
        SDS's file, as atan2(z, x). There, x runs along our Y and z along our X, so our angle is 90 minus
        theirs. Steering is the mirror image of drive about the corner's diagonal, which is 90 minus the angle
        once more.
        """
        name = "used_hole_angles_neo_vortex"
        if self.on_adapter(role) and self._kit_angles(name):
            return [(90 - a) % 360 for a in self._kit_angles(name)]
        table = _numbers(self.component, "motor_mount_drive", name)
        return [a % 360 if role == "steer" else (90 - a) % 360 for a in table]

    def wire_exit(self, role: Role) -> tuple[float, float] | None:
        """The directions SDS allows for this motor's wires, as (from, to) counter-clockwise. None is any."""
        shaded = self._kit_angles("wire_exit_neo_vortex") if self.on_adapter(role) else []
        return ((90 - shaded[1]) % 360, (90 - shaded[0]) % 360) if shaded else None

    def _kit_angles(self, name: str) -> list[float]:
        """A list kept under the kit's motor face. Empty when the catalog has none."""
        kit = component(KIT_16T)
        return _numbers(kit, "motor_face", name) if name in interface_record(kit, "motor_face").values else []

    def guesses(self) -> list[str]:
        out = []
        if self.gearing.adapter and self._kit("drive_motor_axis_x") is None:
            out.append("drive motor position with the 16T adapter: drawn where the 14T pinion puts it")
        if self.gearing.adapter and not self._kit_angles("used_hole_angles_neo_vortex"):
            out.append("drive motor screws with the 16T adapter: drawn where the 14T mount has them")
        return out

    # Interfaces -------------------------------------------------------------------------------------------

    def interfaces(self) -> Mapping[str, Interface]:
        c, top = self.corner, self.dim("frame_tube_top_height")
        low = self.dim("frame_tube_bottom_height")
        edge = c - interface_value(self.component, "frame_mount", "hole_offset_from_outer_edge").require(
            "hole_offset_from_outer_edge", MODULE
        )
        start = c - self.rail_start
        table = _numbers(self.component, "frame_mount", "hole_offsets_from_outer_corner")
        points = tuple((x - self.rail_start, 0.0) for x in table)
        tapped = HolePattern(points, Hole(tap_drill("10-32"), None, "10-32"))
        clear = HolePattern(points, Hole(frame_hole(), for_fastener="10-32", set_by="SDS (MK4i)"))
        plate = top + self.dim("main_plate_thickness")
        # In SDS's file the screw heads are flush with the underside, in counterbores.
        under = low - self.dim("bottom_plate_thickness") + frame_screw().head_height
        ring = Face(self.dim("wheel_diameter"), self.dim("wheel_diameter"))
        out = {
            "rail_x": Interface("rail_x", Frame.looking((start, edge, top), "-Z", "-X"), tapped),
            "rail_y": Interface("rail_y", Frame.looking((edge, start, top), "-Z", "-Y"), tapped),
            "clamp_x": Interface("clamp_x", Frame.looking((start, edge, low), "+Z", "-X"), clear),
            "clamp_y": Interface("clamp_y", Frame.looking((edge, start, low), "+Z", "-Y"), clear),
            "screw_x": Interface("screw_x", Frame.looking((start, edge, under), "-Z", "-X"), clear),
            "screw_y": Interface("screw_y", Frame.looking((edge, start, under), "-Z", "-Y"), clear),
            "axis": Interface("axis", Frame.identity(), Face(), "the steering axis, at the floor"),
            "turntable": Interface("turntable", Frame.at(z=plate), ring, "the big bearing in the main plate"),
            "contact": Interface("contact", Frame.looking((0, 0, 0), "-Z", "+X"), Face()),
            "encoder": Interface("encoder", Frame.at(z=self.dim("motor_plate_top_height")), Face()),
            "top": Interface("top", Frame.at(z=self.dim("overall_height")), Face()),
        }
        r = interface_value(self.component, "motor_mount_drive", "diameter").require("bolt circle") / 2
        hole = Hole(frame_hole(), for_fastener="10-32")
        for role in ("drive", "steer"):
            x, y = self.motor_axis(role)
            seat = Frame.looking((x, y, self.motor_face(role)), "-Z", "+X")
            angles = [math.radians(-a) for a in self.motor_holes(role)]  # seen from below
            pattern = HolePattern(tuple((r * math.cos(a), r * math.sin(a)) for a in angles), hole)
            out[f"{role}_motor"] = Interface(f"{role}_motor", seat, pattern)
            motor = self.drive_motor if role == "drive" else self.steer_motor
            shaft = _output_of(motor)
            pinion = Bore(shaft.profile, shaft.size, shaft.length, standard=shaft.standard, drives=True)
            out[f"{role}_pinion"] = Interface(
                f"{role}_pinion", Frame.at(x, y, self.motor_face(role)), pinion, "starts at the motor's face"
            )
        return out

    # Mass -------------------------------------------------------------------------------------------------

    def mass(self) -> Sourced:
        """The published module mass less its two NEO motors. It includes the wheel, encoder and wires."""
        whole, motor = self.component.value("mass_with_neo"), component(NEO).value("mass")
        if whole.value is None or motor.value is None:
            return Sourced.unknown("module or NEO mass")
        note = "published mass with two NEO motors, less the motors; includes wheel and encoder"
        return Sourced(whole.value - 2 * motor.value, Status.CALCULATED, whole.source, note)

    # Geometry ---------------------------------------------------------------------------------------------

    def build(self, lod: LOD) -> Body:
        vendor = self._vendor() if lod is LOD.DETAILED else None
        if vendor is None:
            return self.model()
        # The file overlaps all three gear sets, holds old NEO motors, and has the wheel at 45 degrees.
        sweep = self.dim("wheel_swept_radius")
        return _together(
            [p for name, p in vendor.labelled_bodies() if self._fixed(name) and not _steers(p, sweep)]
        )

    def _fixed(self, name: str) -> bool:
        if name.startswith(("Motor,", "CANcoder", "Machine Key", "Screw, 10-32 X 2.5,")):
            return False
        gear = re.match(r"Double Gear, 20DP, (\d+)T", name)
        return gear is None or int(gear[1]) == self.gearing.stages[1][0]

    def model(self) -> Body:
        from build123d import Box, Circle, Cylinder, Pos, extrude, make_hull

        c, leg, lane = self.corner, self.dim("plate_leg_length"), self.dim("frame_leg_width")
        low, top = self.dim("frame_tube_bottom_height"), self.dim("frame_tube_top_height")

        def bar(x: float, y: float, dx: float, dy: float, z0: float, z1: float) -> Any:
            """A block from corner (x, y) reaching back by dx and dy."""
            return Pos(x - dx / 2, y - dy / 2, (z0 + z1) / 2) * Box(dx, dy, z1 - z0)

        def rod(x: float, y: float, r: float, z0: float, z1: float) -> Any:
            return Pos(x, y, (z0 + z1) / 2) * Cylinder(r, z1 - z0)

        def plate(z0: float, z1: float, inner: Any, opening: float) -> Any:
            legs = bar(c, c, leg, lane, z0, z1) + bar(c, c, lane, leg, z0, z1)
            return (legs + inner) - rod(0, 0, opening, z0 - 1, z1 + 1)

        around_wheel = self.dim("wheel_swept_radius") + 1.5  # simplified: the real edge is about there
        z0 = low - self.dim("bottom_plate_thickness")
        body = plate(z0, low, bar(c, c, c, c, z0, low), around_wheel)

        # Upper plates. Their outline follows the drawing's overall size round each motor.
        high = self.dim("motor_plate_top_height")
        under = high - self.dim("motor_plate_thickness")
        reach = self.dim("overall_width_plan") - self.dim("drive_motor_axis_x")
        near, far = c - self.dim("drive_motor_axis_y"), c - self.dim("drive_motor_axis_x")
        rounds = [Pos(near, far) * Circle(reach), Pos(far, near) * Circle(reach), Circle(c - lane)]
        hull: Any = make_hull([e for r in rounds for e in r.edges()])
        body += Pos(0, 0, under) * extrude(hull, high - under)

        z1 = top + self.dim("main_plate_thickness")
        middle = Pos(0, 0, top) * extrude(hull, z1 - top) & bar(c, c, 2 * c, 2 * c, top, z1)
        for x, y in ((near, far), (far, near)):
            middle -= rod(x, y, reach, top - 1, z1 + 1)
        # The turntable bearing is as wide as the wheel: 4 in on both.
        body += plate(top, z1, middle, self.dim("wheel_diameter") / 2)

        body += self._gears(z1, under, rod)
        spacer = _spacer_diameter(self.component, "motor_mount_drive") / 2
        for role in ("drive", "steer"):
            x, y = self.motor_axis(role)
            face = self.motor_face(role)
            for a in self.motor_holes(role):
                px = x + inch(1) * math.cos(math.radians(a))
                py = y + inch(1) * math.sin(math.radians(a))
                body += rod(px, py, spacer, face, under)
        at = _numbers(self.component, "corner_standoff", "position_from_corner")
        body += rod(c - at[0], c - at[1], spacer, low, top)

        # Encoder guard: a lid on corner posts, clear of the encoder under it.
        encoder = CANcoder().size()
        half, lid = encoder[0] / 2 + 5, high + encoder[2]
        body += Pos(0, 0, (lid + self.dim("overall_height")) / 2) * Box(
            2 * half, 2 * half, self.dim("overall_height") - lid
        )
        for sx in (-1, 1):
            for sy in (-1, 1):
                body += rod(sx * (half - 2.5), sy * (half - 2.5), 2.5, high, lid)

        faces = self.interfaces()
        cuts = []
        for role in ("drive", "steer"):
            seat = faces[f"{role}_pinion"]
            assert isinstance(seat.spec, Bore)
            cuts.append(rod(*self.motor_axis(role), seat.spec.size / 2, seat.frame.origin[2], high + 1))
        head = frame_screw().head_diameter / 2 + 0.25
        for name, z, wide in (("rail_x", top, tap_drill("10-32")), ("clamp_x", low, frame_hole())):
            for seat in (name, name.replace("_x", "_y")):
                spec = faces[seat].spec
                assert isinstance(spec, HolePattern)
                for px, py in spec.points:
                    hx, hy, _ = faces[seat].frame.point((px, py, 0))
                    cuts.append(rod(hx, hy, wide / 2, z - 12, z + 12))
                    if name == "clamp_x":
                        cuts.append(rod(hx, hy, head, z0 - 1, faces["screw_x"].frame.origin[2]))
        return body - cuts

    def _gears(self, floor: float, ceiling: float, rod: Any) -> Any:
        """Plain discs one tooth height over the pitch circle, at the centre distances their teeth give."""

        def outside(teeth: float) -> float:
            return inch(teeth + 2) / GEAR_PITCH / 2

        def apart(a: float, b: float) -> float:
            return inch(a + b) / GEAR_PITCH / 2

        pinion, big = self.gearing.stages[0]
        above = floor + pulley_height(self.component)
        half = (above + ceiling) / 2
        column = 3.0  # simplified: thin posts hold the gears. The idler hangs from the motor plate
        parts = [rod(0, 0, outside(big), above + 1, ceiling)]
        drive, steer = self.motor_axis("drive"), self.motor_axis("steer")
        idler = _meet(drive, apart(pinion, big), apart(big, big))
        parts += [rod(*idler, outside(big), half, ceiling), rod(*idler, column, half, ceiling + 1)]
        parts += [rod(*drive, outside(pinion), half, ceiling), rod(*steer, outside(pinion), half, ceiling)]
        small = belt_teeth(self.component)[1]
        shaft = _meet(steer, apart(pinion, big), belt_centres(self.component))
        low = [
            rod(*shaft, column, floor - 1, ceiling + 1),
            rod(*shaft, small * BELT_PITCH / math.tau, floor + 2, half),
        ]
        clear = self.dim("motor_mount_face_height") + 5  # over the raised centre of the motor's face
        parts += [*low, rod(*shaft, outside(big), clear, half)]
        first, *rest = parts
        return first + rest


def belt_teeth(module: Component) -> tuple[int, int]:
    """(large, small) pulley of the steering belt."""
    large, small = (int(t) for t in (module.text("steering_belt_pulley_teeth") or "").split(":"))
    return large, small


def belt_centres(module: Component) -> float:
    """Centre distance of the steering belt, from its length and its two pulleys."""
    large, small = belt_teeth(module)
    return belt_center_distance(small, large, module.get("steering_belt") / BELT_PITCH, BELT_PITCH)


def pulley_height(module: Component) -> float:
    """Room above the main plate for the steering belt: its width and 3 mm. The belt's name ends in it."""
    note = module.record.values["steering_belt"].note or ""
    width = re.search(r"(\d+) mm wide", note)
    if width is None:
        raise CatalogError(f"{MODULE}: the steering belt's note no longer gives its width")
    return float(width[1]) + 3


def _meet(a: tuple[float, float], from_a: float, from_axis: float) -> tuple[float, float]:
    """The point at both distances from ``a`` and from the steering axis, on the side away from the frame."""
    d = math.hypot(*a)
    along = (from_axis**2 - from_a**2 + d**2) / (2 * d)
    off = math.sqrt(max(from_axis**2 - along**2, 0))
    ux, uy = a[0] / d, a[1] / d
    options = [(along * ux - s * off * uy, along * uy + s * off * ux) for s in (-1, 1)]
    return min(options, key=sum)


def frame_screw() -> Screw:
    """The screw SDS sends for clamping a module to its tubes, six per module.

    It threads into aluminum with nothing else to lock it, so it is marked for threadlocker. SDS's guide does
    not mention that; it is our choice.
    """
    text = str(interface_record(component(MODULE), "frame_mount").values["screw"].value)
    size = re.match(r"([\d/]+-\d+) x ([\d.]+) socket head cap", text)
    if size is None:
        raise CatalogError(f"{MODULE}: cannot read the frame screw {text!r}")
    return Screw(thread=size[1], length=inch(float(size[2])), threadlocker=True)


def frame_hole() -> float:
    """The clearance hole for the module's 10-32 frame screws."""
    return component("generic.thread-and-hole-table-inch").get("frc_clearance_10_standard")


def _numbers(part: Component, interface: str, name: str) -> list[float]:
    """A list kept under a catalog interface, in internal units."""
    found = interface_record(part, interface).values.get(name)
    if found is None or not isinstance(found.value, list):
        raise CatalogError(f"{part.id}: {interface}.{name} should be a list of numbers")
    return [to_internal(float(v), found.unit) for v in found.value]


def _spacer_diameter(part: Component, interface: str) -> float:
    """Outside diameter from a spacer's text, such as ``0.196 x 0.313 x 1.125 in``."""
    text = str(interface_record(part, interface).values["spacer"].value)
    sizes = re.match(r"([\d.]+) x ([\d.]+) x ([\d.]+) in", text)
    if sizes is None:
        raise CatalogError(f"{part.id}: cannot read the spacer size {text!r}")
    return inch(float(sizes[2]))


def _together(pieces: list[Any]) -> Any:
    from build123d import Compound

    return Compound(children=pieces)


def _steers(piece: Any, radius: float) -> bool:
    """Whether a piece of SDS's file turns with the wheel: it is close to the axis and low enough.

    The screws that hold the turntable bearing in the main plate are just outside the wheel's sweep.
    """
    top = component(MODULE).get("motor_mount_face_height") + 1
    far = max((math.hypot(v.X, v.Y) for v in piece.vertices()), default=0.0)
    return far < radius and piece.bounding_box().max.Z < top


@dataclass(eq=False, kw_only=True)
class MK4iWheel(Part):
    """The wheel, its fork and the big steering pulley: everything that steers. It rolls along +X.

    Its mass is part of :class:`MK4iBody`, because SDS publishes one mass for the module. The fork is drawn
    out to the circle it sweeps, which is a little larger than the real one.
    """

    wheel: Literal["billet", "colson"] = "billet"

    def __post_init__(self) -> None:
        self.color = self.color or "#20252b"

    @property
    def description(self) -> str:
        return self.name or f"MK4i {self.wheel} wheel and fork (part of the module)"

    @property
    def comes_with(self) -> str:
        return MODULE

    def geometry_inputs(self) -> str:
        return MK4iBody().geometry_inputs()

    def representation(self, lod: LOD) -> Representation:
        return MK4iBody().representation(lod)

    def interfaces(self) -> Mapping[str, Interface]:
        module = component(MODULE)
        r, w = module.get("wheel_diameter") / 2, module.get("wheel_width")
        plate = module.get("frame_tube_top_height") + module.get("main_plate_thickness")
        roll = Shaft(Profile.ROUND, 2 * r, w)
        return {
            "turntable": Interface("turntable", Frame.looking((0, 0, plate), "-Z", "+X"), Face(2 * r, 2 * r)),
            "roll": Interface(
                "roll", Frame.looking((0, -w / 2, r), "+Y", "+X"), roll, "the wheel's own axis"
            ),
            "contact": Interface("contact", Frame.looking((0, 0, 0), "-Z", "+X"), Face()),
        }

    def mass_properties(self) -> MassProperties:
        note = "counted in the mass of the module body"
        return MassProperties(Sourced.calculated(0.0, note), self.bounds_center(), Status.ESTIMATED)

    def build(self, lod: LOD) -> Body:
        from build123d import Box, Cylinder, Pos, Rot

        module = component(MODULE)
        r, w, sweep = (module.get(n) for n in ("wheel_diameter", "wheel_width", "wheel_swept_radius"))
        r /= 2
        vendor = MK4iBody()._vendor() if lod is LOD.DETAILED else None
        if vendor is not None:
            # The wheel's axle is at 45 degrees in SDS's file.
            turning = [p for _, p in vendor.labelled_bodies() if _steers(p, sweep)]
            return _together([p.moved(Rot(0, 0, 45)) for p in turning])
        top = module.get("frame_tube_top_height")
        plate = top + module.get("main_plate_thickness")
        body: Any = Pos(0, 0, r) * Rot(90, 0, 0) * Cylinder(r, w)
        hub = top - module.get("main_plate_thickness")
        long = sweep / 2
        deep = math.sqrt(sweep**2 - long**2)
        for side in (-1, 1):
            y = side * (w / 2 + deep) / 2
            low = 0.85 * r  # simplified: a little below the axle
            body += Pos(0, y, (low + hub) / 2) * Box(2 * long, deep - w / 2, hub - low)
        # Simplified: a disc that just clears the main plate stands for the turntable bearing, and a thin lip
        # on top of the plate carries it.
        body += Pos(0, 0, (hub + plate) / 2) * Cylinder(r - 0.25, plate - hub)
        body += Pos(0, 0, plate + 0.5) * Cylinder(r + 1, 1)
        pulley = belt_teeth(module)[0] * BELT_PITCH / math.tau
        tall = pulley_height(module)
        return body + Pos(0, 0, plate + tall / 2) * Cylinder(pulley, tall)


# Putting it together --------------------------------------------------------------------------------------


def mk4i(
    *,
    ratio: str,
    motor: str,
    steer_motor: str | None = None,
    wheel: Literal["billet", "colson"] = "billet",
    heading: float = 0.0,
    current_limit_a: float | None = None,
    steer_current_limit_a: float | None = None,
    rail_start: float = inch(4.25),
    allow_undocumented: bool = False,
) -> Assembly:
    """One module with its motors, wheel and CANcoder.

    ``ratio`` is ``"L1"`` (slowest) to ``"L3+"``: see :func:`drive_ratios`. ``motor`` is a catalog id, used
    for both jobs unless ``steer_motor`` is given. ``heading`` is where the wheel points at the home pose, in
    degrees from the module's +X. ``rail_start`` is from the outer frame corner to the cut end of the tubes.
    The current limits are the ones the robot code will set.

    A motor that SDS does not document is refused. ``allow_undocumented=True`` lets you draw one that would
    bolt on, such as NEO 2.0, and the check ``electrical.swerve-build`` then keeps reporting it.
    """
    steer = steer_motor or motor
    level, why = support(motor, steer)
    if level is Support.IMPOSSIBLE:
        raise UnsupportedBuildError(f"{why}. Use {NEO} or {VORTEX}")
    if level is Support.UNDOCUMENTED and not allow_undocumented:
        raise UnsupportedBuildError(
            f"{why}. Until then use {NEO} or {VORTEX}. To draw it anyway, pass allow_undocumented=True"
        )
    gearing = drive_ratio(ratio)
    unit = Assembly(f"MK4i {ratio}")
    body = unit.add(
        MK4iBody(ratio=ratio, drive_motor=motor, steer_motor=steer, wheel=wheel, rail_start=rail_start),
        "body", at=Frame.identity(),
    )  # fmt: skip
    turning = unit.add(MK4iWheel(wheel=wheel), "wheel")
    home = (heading + 180) % 360 - 180
    unit.mount(
        turning["turntable"], body["turntable"], joint=Joint("steer", "revolute", -180, 180, home=home)
    )

    jobs: tuple[tuple[Role, str, float | None, str], ...] = (
        ("drive", motor, current_limit_a, "propulsion"),
        ("steer", steer, steer_current_limit_a, "steering"),
    )
    for role, which, amps, tag in jobs:
        item = make_motor(which, current_limit_a=amps)
        node = unit.add(item, role, tags={tag})
        unit.on_shaft(node["output"], body[f"{role}_pinion"], turn=motor_turn(body.item, role, item))
    sensor = CANcoder(included_in="the MK4i module")
    encoder = unit.add(sensor, "encoder")
    unit.mount(encoder["mount"].shifted(sensor.sensing_x), body["encoder"])  # its magnet is on the steer axis

    seats = ("rail_x", "rail_y", "clamp_x", "clamp_y", "screw_x", "screw_y")
    for name in (*seats, "axis", "drive_motor", "steer_motor", "top"):
        unit.expose(name, body[name])
    unit.expose("contact", turning["contact"])
    unit.notes.extend(build_notes(motor, steer, gearing, level, why))
    return unit


def motor_turn(body: Any, role: Role, motor: Part | Assembly) -> float:
    """How far to turn a motor so that its holes line up and its wires leave away from the wheel.

    On the 16T adapter the wires must also leave inside the area that SDS shades in its drawing.
    """
    spec = motor.interface("mount").spec
    assert isinstance(spec, HolePattern)
    holes = [math.degrees(math.atan2(y, x)) for x, y in spec.points]
    turns = clockings(holes, body.motor_holes(role))
    if not turns:
        raise UnsupportedBuildError(f"no way to turn {motor.name} so that its holes meet the {role} mount")
    x, y = body.motor_axis(role)
    try:
        way = motor.interface("leads").frame.z_axis
        leads = math.degrees(math.atan2(way[1], way[0]))
    except KeyError:
        return turns[0]  # the catalog does not say where this motor's wires leave
    away = math.degrees(math.atan2(y, x))
    allowed = body.wire_exit(role)
    if allowed is not None:
        start, end = allowed
        turns = [t for t in turns if (t + leads - start) % 360 <= (end - start) % 360 + 0.5] or turns
    return min(turns, key=lambda t: abs((t + leads - away + 180) % 360 - 180))


def build_notes(motor: str, steer: str, gearing: DriveRatio, level: Support, why: str) -> list[str]:
    """What the person building the module must know, from the catalog."""
    module, out = component(MODULE), []
    if level is not Support.DOCUMENTED:
        out.append(f"{level.value.upper()}: {why}.")
    frame = interface_record(module, "frame_mount").values["screw"].value
    out.append(f"Frame screws: {frame}, up through the bottom plate and the tube into the main plate.")
    out.append(
        "Frame holes: the outer hole of each group is only 0.25 in from the end of a tube cut at 4.25 in. "
        "That is SDS's own pattern, but it is less than 1.5 hole diameters, so drill it with a guide."
    )
    out.append(
        "No source says which way the bevel gear faces at zero degrees. Choose one for all four modules."
    )
    if gearing.adapter:
        out.append(f"{gearing.name} needs the {component(gearing.adapter).name}.")
        out.append(
            "Drive motor on the 16T adapter: four 10-32 x 5/16 in screws in adapter holes 1, 2, 4 and 6, and "
            "no semicircle spacer. Its wires leave inside the shaded area of SDS's adapter drawing."
        )
    if VORTEX in (motor, steer):
        vortex, reaches = component(VORTEX), []
        if VORTEX in (steer, None if gearing.adapter else motor):
            out.append("Vortex motors on the module's own plate: fit the semicircle spacer.")
            reaches.append(module.get("motor_screw_engagement_vortex"))
        if gearing.adapter and motor == VORTEX:
            reaches.append(component(gearing.adapter).get("motor_screw_engagement"))
        most = interface_value(component("rev.spark-flex"), "front_mount", "max_screw_depth").require("depth")
        out.append(
            f"Vortex motors: the screws reach {to_inch(max(reaches)):.4f} in and a SPARK Flex allows "
            f"{to_inch(most):.2f} in, so check every screw with the depth gauge etched on the controller."
        )
        out.append(
            f"Vortex motors: faceplate date code {vortex.text('faceplate_date_code_for_inverted_swerve')}, "
            "because older die-cast faceplates cracked in MK4i modules (reported on a public forum)."
        )
        out.append("SPARK Flex: use only units with the white dot above the logo; the others were recalled.")
    return out
