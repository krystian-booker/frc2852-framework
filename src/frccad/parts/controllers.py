"""Motor controllers, and which one can drive which motor.

    how_to_drive("rev.neo-550", "rev.spark-flex").adapter      # "rev.flex-dock"
    controllers_for("rev.neo-vortex")     # SPARK Flex first, then SPARK MAX with an adapter

    box = Assembly("electronics")
    box.mount(box.add(SparkMax(), "intake_spark")["mount"], panel["top"])

A SPARK Flex or a Solo Adapter bolts to the back of a Vortex and becomes its mounting face, so those two are
normally added by :func:`frccad.parts.motors.motor`. A SPARK MAX is a loose box with **no screw holes**.
"""

from __future__ import annotations

import math
import re
from collections.abc import Mapping
from dataclasses import dataclass
from functools import cache
from typing import TYPE_CHECKING, Any

from frccad.catalog.registry import Component, component, of_category
from frccad.core.frames import Frame
from frccad.core.interfaces import Bore, Face, Hole, HolePattern, Interface, Profile
from frccad.parts.bought import BoughtPart
from frccad.parts.electrical import Connector
from frccad.units import inch
from frccad.values import MissingDataError

if TYPE_CHECKING:
    from build123d.topology import Compound, Solid

    Body = Solid | Compound


# Which controller drives which motor ----------------------------------------------------------------


@dataclass(frozen=True, slots=True)
class Drive:
    """Whether a controller can run a motor, and what goes between them."""

    ok: bool
    motor: str
    controller: str
    adapter: str | None
    reason: str


def _linked(a: str, b: str) -> bool:
    """True when either catalog entry lists the other as compatible."""
    return b in component(a).record.compatible_with or a in component(b).record.compatible_with


def _is_adapter(controller: str) -> bool:
    return component(controller).flag("is_adapter")


def how_to_drive(motor: str, controller: str) -> Drive:
    """Whether ``controller`` runs ``motor`` directly, through an adapter, or not at all.

    Read from the ``compatible_with`` lists in the catalog, which follow REV's documentation. A Solo Adapter
    or a Flex Dock runs nothing by itself, so as a ``controller`` it is always refused.
    """
    if component(motor).category != "motor":
        raise ValueError(f"{motor} is not a motor")
    if component(controller).category != "motor_controller":
        raise ValueError(f"{controller} is not a motor controller")
    name, box = component(motor).name, component(controller).name
    if _is_adapter(controller):
        reason = f"{box} is an adapter, not a controller: it only joins a motor to a controller"
        return Drive(False, motor, controller, None, reason)
    if _linked(motor, controller):
        return Drive(True, motor, controller, None, f"{box} drives {name} directly")
    for c in of_category("motor_controller"):
        if _is_adapter(c.id) and _linked(c.id, controller) and _linked(c.id, motor):
            return Drive(True, motor, controller, c.id, f"{box} drives {name} through a {c.name}")
    return Drive(False, motor, controller, None, f"REV documents no way to run {name} from a {box}")


def controllers_for(motor: str) -> list[Drive]:
    """Every controller that can run a motor. Direct ones come first."""
    found = [how_to_drive(motor, c.id) for c in of_category("motor_controller")]
    return sorted((d for d in found if d.ok), key=lambda d: (d.adapter is not None, d.controller))


# Reading mounting holes from the catalog ------------------------------------------------------------


def measure(c: Component, interface: str, value: str) -> float:
    """A number from one of a component's catalog interfaces, in internal units."""
    record = c.record.interfaces
    found = next((i.values[value] for i in record if i.name == interface and value in i.values), None)
    if found is None:
        raise MissingDataError(f"{interface}.{value}", c.id)
    return c.record.sourced(found).require(f"{interface}.{value}", c.id)


def measure_or_none(c: Component, interface: str, value: str) -> float | None:
    try:
        return measure(c, interface, value)
    except MissingDataError:
        return None


@cache
def tap_drill(thread: str) -> float:
    """Tap drill for a thread such as ``"10-32"`` or ``"M3"``, from the catalog's thread tables."""
    if thread.startswith("M"):
        return float(component("generic.thread-and-hole-table-metric").option(thread=thread)["tap_drill_mm"])
    table = component("generic.thread-and-hole-table-inch")
    return inch(table.option(thread=thread)["tap_drill_aluminum_in"])


def tapped_circle(c: Component, name: str, *, evenly_spaced: bool = False) -> HolePattern:
    """A motor-style ring of tapped holes, with each hole at the angle the catalog gives.

    ``Hole.depth`` is the deepest a screw may go, because going deeper is what ruins a motor or controller.
    When the catalog lists no angles this raises, because most of these patterns have gaps. Pass
    ``evenly_spaced=True`` only for a pattern you have confirmed.
    """
    record = next((i for i in c.record.interfaces if i.name == name), None)
    if record is None or record.count is None or record.hole is None:
        raise MissingDataError(f"interface {name!r} with its count and hole", c.id)
    thread = re.match(r"M\d+|\d+-\d+", record.hole)
    if thread is None:
        raise MissingDataError(f"thread of {name!r}", c.id)
    depth = measure_or_none(c, name, "max_screw_depth")
    if depth is None:
        depth = measure_or_none(c, name, "thread_depth")
    hole = Hole(tap_drill(thread[0]), depth, thread[0])
    listed = record.values.get("hole_angles")
    if listed is not None and isinstance(listed.value, list):
        angles = [float(a) for a in listed.value]
    elif evenly_spaced:
        angles = [360 * i / record.count for i in range(record.count)]
    else:
        raise MissingDataError(f"{name}.hole_angles", c.id)
    if len(angles) != record.count:
        raise ValueError(f"{c.id}: {name} says {record.count} holes but lists {len(angles)} angles")
    r = measure(c, name, "diameter") / 2
    return HolePattern(
        tuple((r * math.cos(math.radians(a)), r * math.sin(math.radians(a))) for a in angles), hole
    )


def flat_sided_disc(diameter: float, flats: float, thickness: float) -> Any:
    """A disc from z=0 down to ``-thickness``, cut to ``flats`` along Y. The shape of a Vortex or NEO 2.0."""
    from build123d import Box, Cylinder, Pos

    return Pos(0, 0, -thickness / 2) * (
        Cylinder(diameter / 2, thickness) & Box(2 * diameter, flats, 2 * thickness)
    )


def drill_pattern(body: Any, pattern: HolePattern, frame: Frame, fallback_depth: float) -> Any:
    """Cut a pattern's holes. ``frame`` is the face, with Z out of the material."""
    from build123d import Cylinder, Pos

    depth = pattern.hole.depth if pattern.hole.depth is not None else fallback_depth
    over = 1.0
    drill = Pos(0, 0, (over - depth) / 2) * Cylinder(pattern.hole.diameter / 2, depth + over)
    seat = frame.to_location()
    return body - [seat * Pos(x, y, 0) * drill for x, y in pattern.points]


# Parts ----------------------------------------------------------------------------------------------


@dataclass(eq=False, kw_only=True)
class SparkMax(BoughtPart):
    """SPARK MAX: a box lying on z=0, with its length along X. It has no screw holes.

    REV gives it notches for zip ties. ``mount`` is the flat underside, for ties, VHB tape or a printed
    cradle. The leads leave at the two ends. The notches are not drawn.
    """

    component_id: str = "rev.spark-max"
    color: str = "#2b2b2e"

    def interfaces(self) -> Mapping[str, Interface]:
        x, y, z = self.dim("length"), self.dim("width"), self.dim("height")
        note = "no screw holes: use zip ties, VHB tape or a printed cradle"
        wire = self.component.text("power_motor_wire") or ""
        return {
            "mount": Interface("mount", Frame.looking((0, 0, 0), "-Z", "+X"), Face(x, y), note),
            "top": Interface("top", Frame.looking((0, 0, z), "+Z", "+X"), Face(x, y)),
            "leads_a": Interface("leads_a", Frame.looking((x / 2, 0, z / 2), "+X", "+Y"), Connector(wire)),
            "leads_b": Interface("leads_b", Frame.looking((-x / 2, 0, z / 2), "-X", "+Y"), Connector(wire)),
        }

    def model(self) -> Body:
        from build123d import Box, Pos

        z = self.dim("height")
        return Pos(0, 0, z / 2) * Box(self.dim("length"), self.dim("width"), z)


@dataclass(eq=False, kw_only=True)
class VortexBack(BoughtPart):
    """What bolts to a Vortex and carries its mounting face: a SPARK Flex or a Solo Adapter.

    The mounting face is z=0 and faces +Z; the motor docks at the other side. X is the long (60 mm) axis and
    the leads leave along +X. ``mount`` has six tapped holes that are **not** evenly spaced. A screw that goes
    deeper than its hole depth destroys the controller. ``dock`` meets the motor.
    """

    component_id: str = "rev.spark-flex"
    color: str = "#2b2b2e"

    def _shape_source(self) -> Component:
        """REV says a Solo Adapter has the same outline and mounting pattern as a SPARK Flex."""
        return component("rev.spark-flex")

    def interfaces(self) -> Mapping[str, Interface]:
        t = self.dim("body_length")
        flex = self._shape_source()
        across = Face(flex.get("footprint_round"), flex.get("footprint_flats"))
        lead = self.component.text("power_wire") or self.component.text("phase_wire") or ""
        return {
            "mount": Interface(
                "mount", Frame.identity(), tapped_circle(flex, "front_mount"),
                "a screw deeper than the hole depth here permanently damages the controller",
            ),
            "dock": Interface("dock", Frame.looking((0, 0, -t), "-Z", "+X"), across, "for a NEO Vortex only"),
            "through": Interface(
                "through", Frame.at(z=-t), Bore(Profile.ROUND, self.dim("through_bore"), t)
            ),
            "leads": Interface(
                "leads", Frame.looking((flex.get("footprint_round") / 2, 0, -t / 2), "+X", "+Y"),
                Connector(lead),
                "leaves along +X; the height is drawn at mid-thickness",
            ),
        }  # fmt: skip

    def model(self) -> Body:
        from build123d import Cylinder

        t, flex = self.dim("body_length"), self._shape_source()
        body = flat_sided_disc(flex.get("footprint_round"), flex.get("footprint_flats"), t)
        body -= Cylinder(self.dim("through_bore") / 2, 3 * t)
        mount = self.interface("mount")
        assert isinstance(mount.spec, HolePattern)
        return drill_pattern(body, mount.spec, mount.frame, t)
