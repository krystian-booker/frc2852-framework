"""A gearbox bolted to a plate, with a pulley or sprocket on its shaft and a bearing beyond it.

Rollers and pivots share this. A belt or chain pulls the gearbox's output shaft sideways, and REV warns that
this weakens the gearbox. So the far end of the shaft runs in a bearing in a small outer plate on three posts.

Use it through :func:`frccad.generators.rollers.plan_drive` or
:func:`frccad.generators.pivots.plan_pivot_drive`, which choose the parts.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass, replace

from frccad.calc.motors import MotorCurve
from frccad.catalog.registry import component
from frccad.core.assembly import Assembly, Node, Ref
from frccad.core.features import MadePart
from frccad.core.frames import Frame
from frccad.core.interfaces import Bore
from frccad.core.part import Part
from frccad.generators.fastening import FastenError, fasten, mount_and_fasten
from frccad.parts.bearings import half_hex_bearing
from frccad.parts.planetary import OUTPUT_SHAFT, OUTPUT_STAGE, MaxPlanetary
from frccad.parts.rollers import TubeSpacer
from frccad.parts.spacers import TurnedSpacer
from frccad.parts.stock import Plate
from frccad.select.gearbox import STAGE_EFFICIENCY, GearboxOption, train_efficiency
from frccad.select.transmission import DriveChoice, DriveOption
from frccad.units import inch

SPACER_BORE = 15.0  # mm: slides over 1/2 in hex, which is 14.66 mm across its corners
# mm: meant to clear a bearing's outer ring. No supplier publishes where the inner ring ends, so measure one.
SPACER_OUTSIDE = inch(0.75)
THIN = 1.3  # mm: a thinner spacer cannot be printed or turned reliably
LONG_SPACER = 50.0  # mm: past this a printed spacer is tall and slender, and sawn tube is quicker
SHIM = 2.0  # mm: keeps what turns off the bearing's outer ring
HEAD_ROOM = 7.0  # mm from a plate to a pulley or belt: a 10-32 socket head on a washer is about 6 mm high
POST = 12.7  # mm: widest thing on a post's screw, with room to spare
POST_CIRCLE = 48  # mm: smallest radius that clears the gearbox and the heads of its four face screws
PLATE_EDGE = 10.0  # mm from the middle of a post, or the edge of the bearing, to the plate's edge
SHAFT_HOLE = inch(0.875)  # clears the 3/4 in spacer on the gearbox's shaft


def crossing(assembly: Assembly, line: Ref, face: Ref, x: float = 0.0, y: float = 0.0) -> Ref:
    """The point on a face where a line crosses it. ``x`` and ``y`` move the line sideways first."""
    here = assembly.locate(face.node) @ face.node.item.interface(face.name).frame
    there = assembly.locate(line.node) @ line.frame @ Frame.at(x, y)
    if (tilt := there.axis_offset(here)[1]) > 0.05:
        raise ValueError(f"{face} is {tilt:.2f} degrees from square to {line.node.name}")
    p, z = here.inverse().point(there.origin), here.inverse().direction(there.z_axis)
    t = -p[2] / z[2]
    return Ref(face.node, face.name, Frame.at(p[0] + t * z[0], p[1] + t * z[1]))


def height_above(assembly: Assembly, line: Ref, face: Ref) -> float:
    """How far along a line, from its start, a face lies."""
    here = assembly.locate(line.node) @ line.frame
    return here.inverse().point((assembly.locate(face.node) @ face.frame).origin)[2]


def drillable(ref: Ref) -> MadePart:
    """The part a face belongs to, when the team makes it."""
    if not isinstance(ref.node.item, MadePart):
        raise TypeError(f"{ref.node.name} is not a part the team makes, so it cannot be drilled")
    return ref.node.item


def along_shaft(part: Part) -> float:
    """How much shaft a part takes up."""
    spec = part.interface("bore").spec
    assert isinstance(spec, Bore)
    return spec.length


def hex_spacer(length: float, material: str = "PETG") -> TurnedSpacer | TubeSpacer:
    """A loose spacer for 1/2 in hex. Short ones are printed or turned, long ones are sawn from tube."""
    if length > LONG_SPACER:
        return TubeSpacer(length=round(length, 3))
    printed = not material.startswith(("60", "70"))
    return TurnedSpacer(
        length=round(length, 3), bore=SPACER_BORE, outside_diameter=SPACER_OUTSIDE,
        printed=printed, material=material,
    )  # fmt: skip


def flange_thickness() -> float:
    """Of the usual 1/2 in hex bearing: how far it stands out of its plate."""
    bearing = half_hex_bearing()
    return bearing.width - bearing.interface("mount").frame.origin[2]


def efficiency(option: GearboxOption) -> float:
    return train_efficiency(option.gearbox, STAGE_EFFICIENCY.require("stage efficiency"))


def peak_torque_nm(option: GearboxOption) -> float:
    """At the gearbox's output, with the motor stalled at its current limit."""
    curve = MotorCurve.from_catalog(option.gearbox.motor)
    stalled = curve.torque_at(0, current_limit_a=option.current_limit_a)
    return stalled * option.gearbox.ratio * efficiency(option)


def pick_link(choice: DriveChoice, wanted: Sequence[DriveOption], what: str) -> DriveOption:
    """The first of ``wanted`` that has no problem, or a LookupError that says what to change."""
    if not wanted:
        raise LookupError(f"no {what} does this. {choice.why()}")
    if wanted[0].problems:
        raise LookupError(
            f"every {what} that fits has a problem. The best is {wanted[0].title}: "
            f"{'; '.join(wanted[0].problems)}. Move the motor, change the ratio or lower the current limit"
        )
    return wanted[0]


@dataclass(frozen=True, kw_only=True)
class GearedDrive:
    """A gearbox and a belt or chain that fit together. ``motor_at`` is the exact place for the gearbox."""

    gearbox: GearboxOption
    link: DriveOption
    motor_at: tuple[float, float]  # from the driven axis, in that axis's own x and y
    peak_torque_nm: float  # at the gearbox's output, with the motor stalled at its current limit

    def driven_rpm(self, torque_nm: float) -> float:
        """Speed of the driven shaft under a steady torque on it, at the current limit or below."""
        box = self.gearbox.gearbox
        curve = MotorCurve.from_catalog(box.motor)
        turns = box.ratio * self.link.ratio
        share = torque_nm / (turns * efficiency(self.gearbox))
        return curve.speed_at(share, current_limit_a=self.gearbox.current_limit_a) / turns

    def text(self) -> str:
        x, y = self.motor_at
        lines = [
            f"{self.gearbox.gearbox.title}, limit {self.gearbox.current_limit_a:g} A",
            str(self.link),
            f"gearbox at x={x:.3f}, y={y:.3f} mm from the driven axis",
        ]
        return "\n".join([*lines, *self.link.problems, *self.link.notes])

    def bolt_on(
        self, assembly: Assembly, line: Ref, plate: Ref, *, middle: float, turn: float, name: str,
        far_plate: Ref | None = None,
    ) -> Node:  # fmt: skip
        """Bolt the gearbox to ``plate``, with its shaft through it, and return the driver on that shaft.

        ``line`` is the driven axis, and ``middle`` the distance from the plate's face to the middle of the
        belt or chain. ``far_plate`` is the inside face of a plate that already stands beyond the belt: it
        takes the bearing at the far end of the shaft. Without it, a small plate on posts is added.
        """
        part, driver, bearing = drillable(plate), self.link.driver.part(), half_hex_bearing()
        spot = crossing(assembly, line, plate, *self.motor_at)
        flange = flange_thickness()
        low = middle - along_shaft(driver) / 2
        outer = low + along_shaft(driver) + SHIM + flange  # inside face of the outer plate
        if far_plate is not None:
            least, outer = (
                outer,
                abs(height_above(assembly, line, far_plate) - height_above(assembly, line, plate)),
            )
            if outer < least - 1e-6:
                raise ValueError(f"{far_plate} must be at least {least:.1f} mm from {plate}, not {outer:.1f}")

        box = assembly.add(
            _with_shaft(self.gearbox, outer - flange + bearing.width).assembly(), f"{name}_gearbox"
        )
        x, y, _ = spot.local.origin
        part.drill(plate.name, x, y, SHAFT_HOLE, through="all", reason=f"{name} shaft")
        mount_and_fasten(assembly, box["mount"], spot, turn=turn, reason=f"{name} gearbox")

        def put(item: Part, label: str, z: float, *, flip: bool = False) -> Node:
            node = assembly.add(item, f"{name}_{label}")
            assembly.on_shaft(node["bore"], box["output"], at=z, flip=flip)
            return node

        put(hex_spacer(low), "spacer", 0.0)
        node = put(driver, "driver", low)
        put(hex_spacer(outer - flange - low - along_shaft(driver)), "shim", low + along_shaft(driver))
        far = put(bearing, "bearing", outer - flange + bearing.width, flip=True)
        hole = half_hex_bearing().housing_hole()
        if far_plate is None:
            made = self.plate_on_posts(
                assembly, line, spot, gap=-(outer + inch(0.25)), edge=hole.diameter / 2 + PLATE_EDGE,
                name=f"{name}_outer_plate",
            )  # fmt: skip
            far_plate = made["bottom"]
        seat = crossing(assembly, line, far_plate, *self.motor_at)
        drillable(seat).drill(seat.name, *seat.local.origin[:2], hole, reason=f"{name} shaft bearing")
        assembly.mount(far["mount"], seat)
        return node

    def plate_on_posts(
        self, assembly: Assembly, line: Ref, spot: Ref, *, gap: float, edge: float, name: str
    ) -> Node:
        """A small plate round the gearbox's shaft, parallel to the plate of ``spot``, on three posts.

        Its top is ``gap`` mm in front of ``spot`` and faces it, or behind when ``gap`` is negative. ``edge``
        is the least distance from the shaft to the plate's edge.
        """
        posts = self._posts()
        low, high = min(-edge, posts[0][0] - PLATE_EDGE), posts[-1][0] + PLATE_EDGE
        middle = (low + high) / 2
        width = 2 * max(edge, posts[0][1] + PLATE_EDGE)
        plate = assembly.add(
            Plate(thickness=inch(0.25), size=(high - low, width), name=name.replace("_", " ")), name
        )
        away = math.degrees(math.atan2(self.motor_at[1], self.motor_at[0]))
        x_axis = (assembly.locate(line.node) @ line.frame @ Frame.identity().turned(away)).x_axis
        dx, dy, _ = (assembly.locate(spot.node) @ spot.frame).inverse().direction(x_axis)
        assembly.mount(
            plate["top"].shifted(x=-middle), spot, gap=gap, turn=math.degrees(math.atan2(dy, dx)),
            contact="clear", note="held off by the posts",
        )  # fmt: skip
        try:
            fasten(
                assembly, plate["top" if gap < 0 else "bottom"], [spot.node],
                points=[(px - middle, py) for px, py in posts], crush="sleeve", reason=name.replace("_", " "),
            )  # fmt: skip
        except FastenError as problem:
            raise ValueError(
                f"the posts of {name} must stand on {spot.node.name}. Give it "
                f"{math.hypot(*posts[0]) + PLATE_EDGE:.0f} mm of plate all round the gearbox's shaft, or "
                f"move the motor. ({problem})"
            ) from problem
        return plate

    def _posts(self) -> list[tuple[float, float]]:
        """Three posts round the gearbox's shaft, clear of the belt. X points away from the driven axis."""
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
