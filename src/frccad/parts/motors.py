"""REV motors with their real mounting holes and shafts.

    intake = Assembly("intake")
    plate = intake.add(Plate(thickness=6.35, size=(120, 80)), "plate", at=Frame.identity())
    drive = intake.add(motor("rev.neo-vortex", shaft="8mm", current_limit_a=60), "drive")
    intake.mount(drive["mount"], plate["bottom"])          # the shaft comes up through the plate
    intake.on_shaft(pinion["bore"], drive["output"], at=9)  # 9 mm from the mounting face

Every motor uses the same coordinates: the mounting face is z=0, the shaft points +Z, the body hangs below.
``mount`` is the ring of tapped holes and ``output`` is the shaft, **measured from the mounting face**.

* No motor here has evenly spaced holes except the NEO 550. Take the points from ``mount``.
* ``Hole.depth`` on ``mount`` is the deepest a screw may go. On a Vortex a longer screw ruins the controller.
* "NEO" is two motors. V1.1 has an 8 mm keyed shaft and 2.0 has a 15-tooth spline, so pinions do not swap.
* A Vortex is never used alone: :func:`motor` returns it docked to a controller, with a shaft.
"""

from __future__ import annotations

import re
from collections.abc import Mapping
from dataclasses import dataclass, field, replace
from typing import TYPE_CHECKING, Any

from frccad.catalog.assets import LocalCad
from frccad.catalog.registry import catalog, component
from frccad.core.assembly import Assembly
from frccad.core.frames import Frame
from frccad.core.interfaces import Bore, Face, HolePattern, Interface, Port, Profile, Shaft
from frccad.core.part import Part
from frccad.parts.bought import BoughtPart
from frccad.parts.controllers import (
    VortexBack,
    drill_pattern,
    flat_sided_disc,
    how_to_drive,
    measure,
    tapped_circle,
)
from frccad.values import MissingDataError, Sourced, weakest

if TYPE_CHECKING:
    from build123d.topology import Compound, Solid

    Body = Solid | Compound

VORTEX = "rev.neo-vortex"
SPLINE_15T = "SplineXS"  # 15 teeth, module 0.5: NEO 2.0, the 15T Vortex shaft, and pinions that fit them
SPLINE_FALCON = "Falcon 14T"
KEY_2MM = "2 mm key"


def _spindle_size() -> float:
    """Across-flats size of the hex hole through a Vortex rotor."""
    return measure(component(VORTEX), "spindle", "hex")


def spline_diameter(text: str) -> float:
    """Outside diameter of an external 30 degree spline from its description: module x (teeth + 1), ISO 4156.

    Reads both forms used by REV: ``"EXT 15z x 0.5m x 30R"`` and ``"15T, module 0.5, 30 deg"``.
    """
    teeth = re.search(r"(\d+)\s*[zT]\b", text)
    module = re.search(r"module\s*([\d.]+\d)|x\s*([\d.]+)m\b", text)
    if not teeth or not module:
        raise MissingDataError(f"spline size in {text!r}")
    return float(module[1] or module[2]) * (int(teeth[1]) + 1)


@dataclass(eq=False, kw_only=True)
class Motor(BoughtPart):
    """A NEO V1.1, NEO 2.0 or NEO 550. Use :func:`motor`, which also handles the Vortex.

    ``current_limit_a`` is the limit set in the controller. Checks need it: the SPARK default is 80 A, which
    burns out a stalled NEO 550 in about two seconds.

    ``shaft_cut_to`` is the length in mm, from the mounting face, that the shaft is cut to. Leave it out for a
    shaft as sold.
    """

    current_limit_a: float | None = field(default=None, metadata={"key": False})
    shaft_cut_to: float | None = None
    color: str = "#565b64"

    def __post_init__(self) -> None:
        if self.shaft_cut_to is None:
            return
        boss, whole = self.component.value("pilot_height").value or 0.0, self._full_shaft_length()
        if not boss < self.shaft_cut_to <= whole:
            raise ValueError(
                f"a {self.component.name} shaft can be cut to between {boss:g} and {whole:g} mm from the "
                f"mounting face, not {self.shaft_cut_to:g}"
            )

    @property
    def description(self) -> str:
        cut = "" if self.shaft_cut_to is None else f", shaft cut to {self.shaft_cut_to:g} mm"
        return self.name or f"{self.component.name}{cut}"

    def _vendor(self) -> LocalCad | None:
        return super()._vendor() if self.shaft_cut_to is None else None  # REV's CAD has the full shaft

    @property
    def body_length(self) -> float:
        return self.dim("body_length")

    def _outline(self) -> tuple[float, float]:
        """(diameter, width across the flats). A round motor has the same number twice."""
        c = self.component
        size = c.value("body_diameter")
        diameter = size if size.known else c.value("body_diameter_max")
        across = c.value("body_width_across_flats")
        width = diameter.require("body_diameter", c.id)
        return width, across.value if across.value is not None else width

    def _full_shaft_length(self) -> float:
        """From the mounting face to the tip, as sold."""
        length = self.component.value("shaft_length_from_face").value
        return self.dim("pilot_height") + self.dim("shaft_length_above_pilot") if length is None else length

    def _shaft(self) -> Shaft:
        c = self.component
        length = self._full_shaft_length() if self.shaft_cut_to is None else self.shaft_cut_to
        if spline := c.text("shaft_spline"):
            return Shaft(Profile.SPLINE, spline_diameter(spline), length, SPLINE_15T)
        # A NEO 550 pinion is pressed onto a plain round shaft. The NEO V1.1 has an 8 mm shaft with a key.
        if self.component_id == "rev.neo-550":
            return Shaft(Profile.ROUND, self.dim("shaft_diameter"), length, "press fit")
        return Shaft(Profile.KEYED, self.dim("shaft_diameter"), length, KEY_2MM)

    def interfaces(self) -> Mapping[str, Interface]:
        d, flats = self._outline()
        boss = self.component.value("pilot_height").value
        inside = f"; the first {boss:g} mm are inside the pilot boss" if boss else ""
        out = {
            "mount": Interface("mount", Frame.identity(), self._mount(), "holes are not evenly spaced"),
            "output": Interface("output", Frame.identity(), self._shaft(), f"from the mounting face{inside}"),
            "rear": Interface("rear", Frame.looking((0, 0, -self.body_length), "-Z", "+X"), Face(d, flats)),
        }
        angle = self.component.value("wire_exit_angle").value
        if angle is not None:
            way = Frame.rotation("+Z", angle).direction((1, 0, 0))
            seat = (way[0] * d / 2, way[1] * d / 2, -self.body_length / 2)
            wires = self.component.text("phase_wire") or "motor wires"
            out["leads"] = Interface(
                "leads", Frame.looking(seat, way, "+Z"), Port(wires),
                "the direction is real; the height is drawn at mid-length",
            )  # fmt: skip
        return out

    def _mount(self) -> HolePattern:
        c = self.component
        pilot = {
            "pilot_diameter": c.value("pilot_diameter").value,
            "pilot_height": c.value("pilot_height").value,
        }
        # REV's drawing and CAD show the NEO 550's four holes 90 degrees apart, with one on the X axis.
        even = self.component_id == "rev.neo-550"
        return replace(tapped_circle(c, "front_mount", evenly_spaced=even), **pilot)

    def guesses(self) -> list[str]:
        if self.component.value("pilot_height").known:
            return []
        return ["height of the pilot boss is not in the catalog, so the boss is not drawn"]

    def model(self) -> Body:
        from build123d import Cylinder, Pos

        d, flats = self._outline()
        length = self.body_length
        body = flat_sided_disc(d, flats, length)
        mount, shaft = self._mount(), self._shaft()
        if mount.pilot_diameter and mount.pilot_height:
            boss = mount.pilot_height
            body += Pos(0, 0, boss / 2) * Cylinder(mount.pilot_diameter / 2, boss)
        body = drill_pattern(body, mount, Frame.identity(), length / 4)
        # The shaft starts inside the body, so that the two fuse into one solid.
        root = 1.0
        return body + Pos(0, 0, (shaft.length - root) / 2) * Cylinder(shaft.size / 2, shaft.length + root)


@dataclass(eq=False, kw_only=True)
class VortexMotor(BoughtPart):
    """The Vortex by itself, which has **no mounting face**: its only front interface is ``dock``.

    The dock face is z=0. The whole body is drawn at its largest outline. Most of it is the outer can, which
    **spins**, so nothing may touch it.
    """

    component_id: str = VORTEX
    current_limit_a: float | None = field(default=None, metadata={"key": False})
    color: str = "#c2410c"

    @property
    def body_length(self) -> float:
        """What shows behind the controller: docked length less the controller's thickness."""
        return self.dim("docked_length") - component("rev.spark-flex").get("body_length")

    def interfaces(self) -> Mapping[str, Interface]:
        length = self.body_length
        across = Face(self.dim("footprint_round"), self.dim("footprint_flats"))
        spindle = self.dim("docked_length") - self.dim("spindle_offset_depth")
        hex_size = _spindle_size()
        return {
            "dock": Interface(
                "dock", Frame.identity(), across, "bolt a SPARK Flex or Solo Adapter here; never the robot"
            ),
            "spindle": Interface(
                "spindle", Frame.at(z=-length), Bore(Profile.HEX, hex_size, spindle, drives=True),
                "takes 1/2 in hex shaft of any length, right through the motor",
            ),
            "rear": Interface("rear", Frame.looking((0, 0, -length), "-Z", "+X"), across, "this end spins"),
        }  # fmt: skip

    def model(self) -> Body:
        from build123d import Pos, RegularPolygon, extrude

        length = self.body_length
        hole = extrude(RegularPolygon(_spindle_size() / 2, 6, major_radius=False, rotation=30), 3 * length)
        body = flat_sided_disc(self.dim("footprint_round"), self.dim("footprint_flats"), length)
        return body - Pos(0, 0, -2 * length) * hole


def vortex_shafts() -> dict[str, str]:
    """Shafts REV sells for the Vortex: the name to pass as ``shaft=``, and the catalog id."""
    prefix = "rev.vortex-shaft-"
    return {i.removeprefix(prefix): i for i in catalog() if i.startswith(prefix)}


@dataclass(eq=False, kw_only=True)
class VortexShaft(BoughtPart):
    """A shaft for the Vortex, seated in the motor. z=0 is the controller's mounting face.

    ``output`` is the part that sticks out. Inside the motor it is drawn as plain 1/2 in hex; the real one
    has a centring taper. It is held by an end screw at the back of the motor.
    """

    color: str = "#c9ccd1"

    def _output(self) -> Shaft:
        c, length = self.component, self.dim("exposed_length")
        if c.value("teeth").known:
            size = self.dim("pitch_diameter_effective")
            return Shaft(Profile.ROUND, size, length, f"{self.dim('teeth'):.0f}T 20DP gear")
        if spline := c.text("spline"):
            name = SPLINE_15T if spline.startswith("15T") else SPLINE_FALCON
            return Shaft(Profile.SPLINE, spline_diameter(spline), length, name)
        return Shaft(Profile.KEYED, self.dim("diameter"), length, KEY_2MM)

    def interfaces(self) -> Mapping[str, Interface]:
        gear = " (a gear, drawn at its pitch diameter)" if self.component.value("teeth").known else ""
        note = f"measured from the mounting face{gear}"
        return {"output": Interface("output", Frame.identity(), self._output(), note)}

    def guesses(self) -> list[str]:
        out = []
        if not self.component.value("overall_length").known:
            out.append("overall length is not published; the hidden end is drawn to the back of the motor")
        if self.component.value("teeth").known:
            out.append("face width of the gear is not published; it is drawn along the whole exposed length")
        return out

    def model(self) -> Body:
        from build123d import Cylinder, Pos, RegularPolygon, extrude

        out, motor = self._output(), component(VORTEX)
        seat = motor.get("spindle_offset_depth")
        overall = self.component.value("overall_length").value
        rear = overall - out.length if overall is not None else motor.get("docked_length")
        section = RegularPolygon(_spindle_size() / 2, 6, major_radius=False, rotation=30)
        body: Any = Pos(0, 0, -rear) * extrude(section, rear - seat)
        root = 1.0
        rod = out.length + seat + root
        return body + Pos(0, 0, out.length - rod / 2) * Cylinder(out.size / 2, rod)


def motor(
    which: str,
    *,
    current_limit_a: float | None = None,
    shaft: str | None = "8mm",
    controller: str = "rev.spark-flex",
) -> Part | Assembly:
    """A motor ready to bolt on, with ``mount`` and ``output`` interfaces.

    ``which`` is a catalog id: ``rev.neo-vortex``, ``rev.neo-v1-1``, ``rev.neo-2-0`` or ``rev.neo-550``.
    ``current_limit_a`` is the limit the robot code will set; checks need it.

    ``shaft`` and ``controller`` apply only to the Vortex. ``shaft`` is a name from :func:`vortex_shafts`, or
    ``None`` to run your own 1/2 in hex shaft through it: join that to the unit's ``spindle``. ``controller``
    is ``rev.spark-flex``, or ``rev.vortex-solo-adapter`` to run it from a SPARK MAX. Both are the same size.
    """
    found = component(which)
    if found.category != "motor":
        raise ValueError(f"{which} is a {found.category.replace('_', ' ')}, not a motor")
    if which != VORTEX:
        return Motor(component_id=which, current_limit_a=current_limit_a)
    if controller not in ("rev.spark-flex", "rev.vortex-solo-adapter"):
        link = how_to_drive(VORTEX, controller)
        hint = f"; {link.reason}, so pass controller={link.adapter!r}" if link.adapter else ""
        raise ValueError(f"a Vortex docks to a SPARK Flex or a Solo Adapter, not {controller}{hint}")
    known = vortex_shafts()
    if shaft is not None and shaft not in known:
        raise ValueError(f"no Vortex shaft {shaft!r}; choose from {', '.join(known)}, or None for hex stock")

    unit = Assembly("NEO Vortex")
    back = unit.add(VortexBack(component_id=controller), "controller", at=Frame.identity())
    body = unit.add(VortexMotor(current_limit_a=current_limit_a), "motor")
    unit.mount(body["dock"], back["dock"])
    unit.expose("mount", back["mount"])
    unit.expose("leads", back["leads"])
    unit.expose("rear", body["rear"])
    unit.expose("spindle", body["spindle"])
    if shaft is not None:
        rod = unit.add(VortexShaft(component_id=known[shaft]), "shaft", at=Frame.identity())
        unit.expose("output", rod["output"])
        unit.notes.append(
            f"Hold the {component(known[shaft]).name} with a #10-32 shaft end screw, tightened to "
            f"{found.text('shaft_screw_torque')} in-lb."
        )
    unit.notes.append("Dock the controller to the motor with four M3 x 25 mm socket head screws.")
    unit.notes.append("Check every mounting screw against the depth gauge etched on the controller's side.")
    return unit


def mass_of(item: Part | Assembly) -> Sourced:
    """Total mass of a motor or any assembly. Unknown when any part's mass is unknown."""
    parts = [item] if isinstance(item, Part) else [p.part for p in item.parts()]
    masses = [p.mass() if isinstance(p, BoughtPart) else p.mass_properties().mass for p in parts]
    missing = [p.description for p, m in zip(parts, masses, strict=True) if not m.known]
    if missing:
        return Sourced.unknown(f"no mass for {', '.join(missing)}")
    return Sourced(sum(m.value or 0.0 for m in masses), weakest(*masses), note="sum of catalog masses")
