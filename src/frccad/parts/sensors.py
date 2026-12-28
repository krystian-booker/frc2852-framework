"""Sensors: encoders, limit switches, distance sensors and beam breaks.

    from frccad.parts.sensors import BeamBreakHalf, RangeSensor, ThroughBoreEncoder

    encoder = ThroughBoreEncoder()                              # version 2, for a 1/2 in hex shaft
    ranger = RangeSensor(component_id="ctre.canrange", sees=200, beam_width=30)
    sender = BeamBreakHalf(diameter=8, length=20, beam=250)     # sizes measured on the team's own sensor

What a sensor looks at is a ``Zone`` interface called ``sensing``. It starts at the sensor and runs along
+Z, so the checks can find a part that blocks the view. Game pieces are meant to be seen and never count.
"""

from __future__ import annotations

import math
from collections.abc import Iterable, Mapping
from dataclasses import dataclass, field
from typing import TYPE_CHECKING, Any, ClassVar, Literal

from frccad.catalog.assets import place_cad
from frccad.core.frames import Frame, Vec3
from frccad.core.interfaces import Bore, Face, Hole, HolePattern, Interface, Port, Profile, Zone
from frccad.core.part import LOD
from frccad.parts.bought import BoughtPart
from frccad.parts.electrical import (
    CONTROL_WIRE_AWG,
    Connector,
    Device,
    FromMakersFile,
    bend_radius_min,
    interface_record,
    interface_value,
    screw_for,
    socket_size,
)
from frccad.values import MissingDataError, Sourced

if TYPE_CHECKING:
    from build123d.topology import Compound, Solid

    Body = Solid | Compound

SENSING = "sensing"

# How each maker's file lies on our part, read from the file itself: the base is on z=0 and the lid faces +Z.
place_cad("rev.through-bore-encoder-v1", origin=(0, 0, 2.0))
place_cad("rev.through-bore-encoder-v2", origin=(0, 0, 1.79))
place_cad("rev.color-sensor-v3", z="-Y", x="+X")
place_cad("rev.touch-sensor", origin=(0, 0, 5.8), z="-Y", x="+X")
place_cad("rev.magnetic-limit-switch", origin=(0, 20, 0), z="-Y", x="+X")
place_cad("grapple.lasercan", origin=(-132.5, 112.5, 1.8))


@dataclass(eq=False, kw_only=True)
class ThroughBoreEncoder(FromMakersFile):
    """REV Through Bore Encoder on a 1/2 in hex shaft.

    The mounting face is z=0 and the body is above it. The connector end points along +X. The two ears are
    on one line, 129 degrees from +X. Versions 1 and 2 bolt on alike but need different software constants.
    ``port_room`` is the measured straight room for the plug and wire.
    """

    component_id: str = ""
    version: Literal[1, 2] = 2
    port_room: float | None = field(default=None, metadata={"buy": False})

    def __post_init__(self) -> None:
        if self.version not in (1, 2):
            raise ValueError("the Through Bore Encoder has version 1 and version 2")
        self.component_id = f"rev.through-bore-encoder-v{self.version}"
        self.color = self.color or "#d35400"

    def _slot(self, name: str) -> float:
        return interface_value(self.component, "ear_slots", name).require(
            f"ear_slots.{name}", self.component_id
        )

    @property
    def ear_angle(self) -> float:
        """Direction of the ear line, in degrees from the connector end, seen from the lid."""
        return self._slot("angle_from_body_axis")

    @property
    def connector_end(self) -> float:
        """How far the connector end is from the shaft axis."""
        tip = (self.dim("width_across_ears") - self._slot("spacing")) / 2
        back = self._slot("spacing") / 2 * abs(math.cos(math.radians(self.ear_angle))) + tip
        return self.dim("length") - back

    @property
    def body_width(self) -> float:
        """Width of the body, without the ears."""
        width = self.component.value("body_width").value
        return width if width is not None else self.dim("bearing_clearance_diameter")

    def guesses(self) -> list[str]:
        known = self.component.value("body_width").known
        return [] if known else ["body width: drawn as wide as the bearing clearance circle"]

    def interfaces(self) -> Mapping[str, Interface]:
        a, r = math.radians(self.ear_angle), self._slot("spacing") / 2
        ears = [(r * math.cos(a + turn), r * math.sin(a + turn)) for turn in (0, math.pi)]
        width = self._slot("slot_width")
        offset, thick = self.dim("mounting_face_offset"), self.dim("body_thickness")
        pattern = HolePattern(tuple((x, -y) for x, y in ears), Hole(width, for_fastener=screw_for(width)))
        end = Frame.looking((self.connector_end, 0, offset + thick / 2), "+X", "+Y")
        signals = ("A", "B", "index", "duty cycle")
        plug = Connector("JST-PH 6-pin", self.port_room, signals, socket_size(self.component, "port"))
        return {
            # The bore's flats face its own X axis, as they do on HexShaft.
            "bore": Interface(
                "bore",
                Frame.looking((0, 0, offset), "+Z", "+Y"),
                Bore(Profile.HEX, self.dim("bore_hex"), thick, drives=True),
            ),
            "mount": Interface(
                "mount",
                Frame.looking((0, 0, 0), "-Z", "+X"),
                pattern,
                "ear slots at their outer end; they allow the screws to sit nearer the shaft",
            ),
            "top": Interface("top", Frame.at(z=offset + thick), Face(self.body_width, self.body_width)),
            "port": Interface("port", end, plug),
        }

    def model(self) -> Body:
        from build123d import Box, Cylinder, Pos, RegularPolygon, Rot, extrude

        offset, thick = self.dim("mounting_face_offset"), self.dim("body_thickness")
        half, end = self.body_width / 2, self.connector_end
        body: Any = Pos(0, 0, offset + thick / 2) * Cylinder(half, thick)
        body += Pos(end / 2, 0, offset + thick / 2) * Box(end, 2 * half, thick)
        ear_t, tip = 2 * offset, self.dim("width_across_ears") / 2
        ear_w = self.dim("width_across_ears") - self._slot("spacing")
        reach = tip - ear_w / 2
        turned = Rot(0, 0, self.ear_angle)
        ears: Any = Pos(0, 0, ear_t / 2) * Box(2 * reach, ear_w, ear_t)
        for side in (-1, 1):
            ears += Pos(side * reach, 0, ear_t / 2) * Cylinder(ear_w / 2, ear_t)
        slots = []
        w, inner, outer = self._slot("slot_width"), self._slot("radius_inner"), self._slot("radius_outer")
        for side in (-1, 1):
            slots.append(Pos(side * (inner + outer) / 2, 0, ear_t / 2) * Box(outer - inner, w, 2 * ear_t))
            slots += [Pos(side * r, 0, ear_t / 2) * Cylinder(w / 2, 2 * ear_t) for r in (inner, outer)]
        body += turned * ears
        body -= [turned * s for s in slots]
        clear = self.dim("bearing_clearance_diameter") / 2
        body -= Pos(0, 0, offset / 2) * Cylinder(clear, offset)
        hexagon = RegularPolygon(self.dim("bore_hex") / 2, 6, major_radius=False, rotation=0)
        return body - extrude(hexagon, offset + thick + 1)


@dataclass(eq=False, kw_only=True)
class CANcoder(Device):
    """CTRE CANcoder: an absolute encoder that reads a magnet on the axis under it, through z=0.

    The magnet's axis is ``sensing_x`` from the middle of the box, away from the connector. Put that point
    on the shaft: ``mount(encoder["mount"].shifted(encoder.item.sensing_x), ...)``.

    ``included_in`` names an assembly whose published mass already counts this encoder.
    """

    component_id: str = "ctre.cancoder"
    included_in: str = ""

    def size(self) -> Vec3:
        height = self.component.value("height").value
        return self.dim("length"), self.dim("width"), height or self.dim("height_on_mk4i")

    @property
    def sensing_x(self) -> float:
        return self.dim("sensing_offset_x")

    def mass(self) -> Sourced:
        if self.included_in:
            return Sourced.calculated(0.0, f"already counted in the mass of {self.included_in}")
        return super().mass()

    def ports(self) -> Iterable[Interface]:
        """Its wires are soldered on. Two CAN pairs and the power leave the middle of the straight edge."""
        length, _, height = self.size()
        wires = str(interface_record(self.component, "leads").values["wires"].value)
        high = self._or_guess(
            Sourced.unknown(), height / 2, "how high its wires leave (drawn at half height)"
        )
        yield self._port("leads", (-length / 2, 0, high), "-X", wires, wire_awg=CONTROL_WIRE_AWG)

    def interfaces(self) -> Mapping[str, Interface]:
        out = dict(super().interfaces())
        gap = self.dim("air_gap_max_ideal")
        out["magnet"] = Interface(
            "magnet",
            Frame.looking((self.sensing_x, 0, 0), "-Z", "+X"),
            Face(self.dim("magnet_diameter"), self.dim("magnet_diameter")),
            f"put the magnet's face {self.dim('air_gap_min'):g} to {gap:g} mm away, on the axis",
        )
        return out


@dataclass(eq=False, kw_only=True)
class LimitSwitch(Device):
    """REV Magnetic Limit Switch (``rev.magnetic-limit-switch``) or Touch Sensor (``rev.touch-sensor``).

    ``trigger`` is on the lid, where the magnet passes or the plunger is pressed. A hard stop must take the
    load, never the switch.
    """

    component_id: str = "rev.magnetic-limit-switch"

    pin_colour: ClassVar[str] = "#d35400"

    @property
    def magnetic(self) -> bool:
        return self.component.value("magnet_length").known

    def ports(self) -> Iterable[Interface]:
        length, _, height = self.size()
        x = length / 2
        note = "drawn at the end of the part; the socket itself is set further in"
        size = socket_size(self.component, "port")
        yield self._port("port", (x, 0, height / 2), "+X", "JST-PH 4-pin", size=size, note=note)

    def interfaces(self) -> Mapping[str, Interface]:
        out = dict(super().interfaces())
        _, _, height = self.size()
        x = 0.0
        if self.magnetic:
            over, beside = self.dim("sensing_distance_top"), self.dim("sensing_distance_side")
            note = f"senses its own magnet about {over:.0f} mm above the lid and {beside:.0f} mm at the sides"
        else:
            note = "the plunger's travel is not published: test it"
            offset = self.component.value("plunger_offset_x")
            x = self._or_guess(offset, 0.0, "where the plunger is along the lid (it is not in the middle)")
        out["trigger"] = Interface("trigger", Frame.at(x, 0, height), Face(), note)
        return out

    def build(self, lod: LOD) -> Body:
        if lod is not LOD.DETAILED or not self.magnetic or (vendor := self._vendor()) is None:
            return super().build(lod)
        # REV's file has the magnet lying beside the switch. It belongs on the moving part, so leave it out.
        from build123d import Compound

        reach = self.dim("width") / 2 + 0.1
        return Compound(children=[s for s in vendor.body().solids() if abs(s.center().Y) < reach])


@dataclass(eq=False, kw_only=True)
class RangeSensor(Device):
    """A distance or colour sensor that looks out of its lid, along +Z.

    ``sees`` is how far this mechanism needs it to look, in mm. ``beam_width`` is the width of the view at
    that distance. Leave it out only for a sensor whose field of view is in the catalog.
    """

    sees: float = field(metadata={"buy": False})
    beam_width: float | None = field(default=None, metadata={"buy": False})

    pin_colour: ClassVar[str] = "#146c43"

    def __post_init__(self) -> None:
        super().__post_init__()
        if self.sees <= 0:
            raise ValueError("sees must be a distance above zero")
        far, near = self.component.value("range_max").value, self.component.value("range_min").value
        if far is not None and self.sees > far:
            raise ValueError(f"{self.component.name} sees at most {far:.0f} mm, so not {self.sees:.0f} mm")
        if near is not None and self.sees < near:
            raise ValueError(f"{self.component.name} needs at least {near:.0f} mm, so not {self.sees:.0f} mm")

    @property
    def view_width(self) -> float:
        if self.beam_width is not None:
            return self.beam_width
        view = self.component.value("field_of_view_max")
        if view.value is None:
            raise MissingDataError("field of view (pass beam_width=... at the target)", self.component_id)
        return 2 * self.sees * math.tan(math.radians(view.value) / 2)

    def interfaces(self) -> Mapping[str, Interface]:
        out = dict(super().interfaces())
        _, _, height = self.size()
        w = self.view_width
        zone = Zone((w, w, self.sees), f"view of the {self.component.name}")
        out[SENSING] = Interface(SENSING, Frame.at(z=height), zone, "a box round the cone it really sees")
        return out


@dataclass(eq=False, kw_only=True)
class BeamBreakHalf(BoughtPart):
    """One half of a beam break: a round barrel along +Z whose lens is at z=0, looking along +Z.

    The catalog has no dimensions for the usual beam break, and the team's own model is not recorded. So
    ``diameter`` and ``length`` are required: measure the barrel. ``beam`` is the distance to the other
    half, and only the sending half has it.

    A product that is sold as a pair is ordered once, for the sending half.
    """

    component_id: str = "adafruit.beam-break-5mm"
    diameter: float = field(metadata={"buy": False})
    length: float = field(metadata={"buy": False})
    beam: float | None = field(default=None, metadata={"buy": False})
    # our choice: keep the path clear by about the size of the lens
    beam_width: float = field(default=5.0, metadata={"buy": False})
    port_room: float | None = field(default=None, metadata={"buy": False})

    def __post_init__(self) -> None:
        self.color = self.color or ("#8e44ad" if self.beam else "#2c3e50")
        if min(self.diameter, self.length) <= 0:
            raise ValueError("measure the sensor: diameter and length must be above zero")
        far = self.component.value("range_max").value
        if self.beam is not None and far is not None and self.beam > far:
            raise ValueError(
                f"{self.component.name} reaches at most {far:.0f} mm, so not {self.beam:.0f} mm. It reaches "
                "less than that on 3.3 V. Move the halves closer, or use a RangeSensor"
            )

    @property
    def comes_with(self) -> str:
        pair = self.component.value("halves_per_product").value == 2
        return self.component_id if pair and self.beam is None else ""

    @property
    def description(self) -> str:
        role = "sender" if self.beam else "receiver"
        return self.name or f"beam break {role} ({self.diameter:g} x {self.length:g} mm, measured)"

    def interfaces(self) -> Mapping[str, Interface]:
        bend = bend_radius_min(CONTROL_WIRE_AWG).value
        room = self.port_room if self.port_room is not None else bend
        out = {
            "barrel": Interface(
                "barrel", Frame.looking((0, 0, 0), "-Z", "+X"), _barrel(self.diameter, self.length)
            ),
            "lens": Interface("lens", Frame.identity(), Face(self.diameter, self.diameter)),
            "wire": Interface(
                "wire", Frame.looking((0, 0, -self.length), "-Z", "+X"), Port("captive wire", room)
            ),
        }
        if self.beam is not None:
            zone = Zone((self.beam_width, self.beam_width, self.beam), "beam between the two halves")
            out[SENSING] = Interface(SENSING, Frame.identity(), zone)
        return out

    def model(self) -> Body:
        from build123d import Cylinder, Pos

        return Pos(0, 0, -self.length / 2) * Cylinder(self.diameter / 2, self.length)


def _barrel(diameter: float, length: float) -> Any:
    from frccad.core.interfaces import Shaft

    return Shaft(Profile.ROUND, diameter, length)
