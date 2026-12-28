"""Parts of an elevator: bearing blocks between its stages, and what joins a chain to a stage.

    from frccad.parts.elevator import ChainTab, ElevatorBlock, LiftChain

    front, rear = ElevatorBlock(), ElevatorBlock()      # one pair clamps a 1x2 tube between them
    a.mount(front["mount"], upright["top"].shifted(x=20))

**Bearing block.** REV sells it in pairs. The body bolts to the 1 in face of one stage's tube. One roller runs
on the 1 in face of the next stage's tube and two small ones on its 2 in side, so the two tubes stay exactly
``ElevatorBlock.gap()`` apart. Both blocks of a pair, on either side of the robot, are the same part.

**Chain.** An elevator chain never runs right round its sprockets. It is a strand with both ends pinned to a
:class:`ChainTab` on the moving stage. :class:`LiftChain` is still drawn as a whole loop, because the tab
slides along it when the stage moves and a drawing cannot cut it anew at each height. So the tab, its
connecting links and the turnbuckle overlap the chain in the model; in the shop those links are left out.
:attr:`LiftChain.pieces` says what is really cut, and that is what the lists show.
"""

from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass, replace
from typing import TYPE_CHECKING, Any

from frccad.calc.fasteners import bearing_strength
from frccad.catalog.registry import component
from frccad.core.features import MadePart, Process
from frccad.core.frames import Frame
from frccad.core.interfaces import Bore, Face, Hole, HolePattern, Interface, Profile, Shaft
from frccad.core.part import LOD
from frccad.parts.bought import BoughtPart
from frccad.parts.chain import Chain
from frccad.parts.fasteners import thread
from frccad.parts.stock import Plate, drill_all
from frccad.units import inch, to_inch
from frccad.values import Sourced

if TYPE_CHECKING:
    from build123d.topology import Compound, Solid

    Body = Solid | Compound

BLOCK = "rev.clamping-elevator-block"
CHAIN = "ansi.25-chain"
PIN_DRILL = inch(3 / 32)  # the drill just above the 0.091 in pin of #25 chain
CHAIN_AIR = 2.0  # mm between a chain and the block that holds its tab


# Bearing block --------------------------------------------------------------------------------------------


@dataclass(eq=False, kw_only=True)
class ElevatorBlock(BoughtPart):
    """REV clamping elevator bearing block, as its maker's CAD file lies.

    The face that sits on the tube is z=0, with the block above it. Y runs along the tube, the middle of the
    tube's 1 in face is x=0, and the rollers reach out towards -X. ``clear`` and ``tapped`` are its two screw
    holes. The body is drawn a little fuller than the real casting.
    """

    component_id: str = BLOCK
    part_number: str | None = "REV-21-2636-PK2"

    @staticmethod
    def gap() -> float:
        """Between the tubes of two neighbouring stages."""
        return component(BLOCK).get("stage_gap")

    @property
    def reach(self) -> float:
        """How far the block stands out from the tube's 1 in face."""
        return self.dim("face_roller_height") + self.dim("face_roller_diameter") / 2

    @property
    def half_length(self) -> float:
        """From its middle to either end, along the tube."""
        return self.dim("body_width") / 2

    def interfaces(self) -> Mapping[str, Interface]:
        half, pad = inch(0.25), self.dim("pad_thickness")
        clear = Hole(inch(0.1969), for_fastener="10-32", set_by="REV")
        tapped = Hole(thread("10-32").hole("tapped").diameter, thread="10-32", set_by="REV")
        middle = ((0.0, 0.0),)
        side = (-inch(1), 0.0, -self.dim("side_roller_depth") / 2)
        return {
            "mount": Interface("mount", Frame.looking((0, 0, 0), "-Z", "+X"), Face(inch(1), inch(0.98))),
            "clear": Interface("clear", Frame.at(0, half, pad), HolePattern(middle, clear), "for a head"),
            "tapped": Interface(
                "tapped", Frame.looking((0, -half, 0), "-Z", "+X"), HolePattern(middle, tapped),
                "takes the screw from the other block of the pair",
            ),
            "runs_on_side": Interface("runs_on_side", Frame.looking(side, "-X", "+Y"), Face()),
        }  # fmt: skip

    def model(self) -> Body:
        from build123d import Box, Cylinder, Polygon, Pos, Rot, extrude

        pad = self.dim("pad_thickness")
        foot = extrude(Polygon(*[(inch(x), inch(y)) for x, y in _FOOT], align=None), pad)
        hump = Pos(-inch(0.41), 0, inch(0.571) / 2) * Box(inch(1.18), inch(0.6), inch(0.571))
        for y in (inch(0.25), -inch(0.25)):  # room for the two screw heads
            hump -= Pos(0, y, inch(0.5) + pad) * Cylinder(inch(0.2), inch(1))
        deep, height = self.dim("side_roller_depth"), self.dim("face_roller_height")
        width = self.dim("face_roller_width")
        side = Pos(-self.dim("side_roller_offset"), 0, -deep / 2) * Cylinder(
            self.dim("side_roller_diameter") / 2, deep
        )
        face = Pos(-inch(1) - width / 2, 0, height) * Rot(0, 90, 0) * Cylinder(
            self.dim("face_roller_diameter") / 2, width
        )  # fmt: skip
        out = self.dim("face_roller_screw_end") - inch(1) - width
        head = Pos(-inch(1) - width - out / 2, 0, height) * Rot(0, 90, 0) * Cylinder(inch(0.18), out)
        low = self.dim("side_roller_screw_end") - deep
        nose = Pos(-self.dim("side_roller_offset"), 0, -deep - low / 2) * Cylinder(inch(0.112), low)
        body: Any = foot + hump + side + face + head + nose
        for name in ("clear", "tapped"):
            i = self.interface(name)
            assert isinstance(i.spec, HolePattern)
            x, y, _ = i.frame.origin
            body -= Pos(x, y, 0) * Cylinder(i.spec.hole.diameter / 2, 3 * pad)
        return body

    def mass(self) -> Sourced:
        return self.component.value("mass_each")


# The foot's outline in inches, read from the maker's CAD file at z = 0.1 in.
_FOOT = ((0.5, -0.49), (0.5, 0.49), (-0.64, 0.49), (-0.94, 0.18), (-0.94, -0.18), (-0.64, -0.49))


@dataclass(eq=False, kw_only=True)
class StopPuck(MadePart):
    """A slice of 1 in aluminum bar for a hard stop. One on each tube, in the gap between them, meet.

    It stands on z=0 along +Z. Two pucks overlap by twice their length less the gap. A longer one reaches past
    the gap and stops the end of the next tube.
    """

    length: float = inch(0.375)
    diameter: float = inch(1)
    material: str = "6061-T6"

    @property
    def description(self) -> str:
        return self.name or f"Turned stop puck, {to_inch(self.length):.3f} in long"

    def faces(self) -> Mapping[str, Frame]:
        return {"end": Frame.at(z=self.length), "start": Frame.looking((0, 0, 0), "-Z")}

    def interfaces(self) -> Mapping[str, Interface]:
        return {n: Interface(n, f, Face(self.diameter, self.diameter)) for n, f in self.faces().items()}

    def stock(self) -> dict[str, str | float]:
        return {
            "form": "round bar", "material": self.material, "diameter": self.diameter, "length": self.length,
        }  # fmt: skip

    def processes(self) -> set[Process]:
        return super().processes() | {Process.LATHE_TURN, Process.LATHE_DRILL}

    def build(self, lod: LOD) -> Body:
        from build123d import Cylinder, Pos

        body = Pos(0, 0, self.length / 2) * Cylinder(self.diameter / 2, self.length)
        depth = {"wall": self.length, "all": self.length}
        return drill_all(body, self.faces(), self.holes, dict.fromkeys(self.faces(), depth))


# Chain ----------------------------------------------------------------------------------------------------


@dataclass(eq=False, kw_only=True)
class LiftChain(Chain):
    """A chain whose straight runs are places for a tab. ``strand1`` is the one that leaves ``wheel1``.

    It is drawn as a loop of ``links``. ``pieces`` is how many links each piece of it is cut to. That is less,
    because tabs, connecting links and turnbuckles take the place of the others.
    """

    pieces: tuple[int, ...] = ()

    @property
    def cut_to(self) -> str:
        """Every piece, in links and from the middle of its first hole to the middle of its last."""
        long = [(n, n * self.pitch) for n in self.pieces]
        return " and ".join(f"{n} links ({to_inch(mm):g} in, {mm:.0f} mm)" for n, mm in long)

    @property
    def description(self) -> str:
        cut = f"cut to {self.cut_to}" if self.pieces else f"loop of {self.links} links, length to cut unknown"
        return self.name or f"{self.component.name}, {cut}"

    def length(self) -> float:
        """How much chain it takes, all pieces together. Without ``pieces`` that is the whole loop."""
        return self.pitch * (sum(self.pieces) or self.links)

    def mass(self) -> Sourced:
        loop = super().mass()
        if loop.value is None:
            return loop
        return replace(loop, value=loop.value * self.length() / self.nominal_length)

    def interfaces(self) -> Mapping[str, Interface]:
        out = dict(super().interfaces())
        path, middle = self.path, self.band_width / 2
        for k, here in enumerate(path.order):
            there = path.order[(k + 1) % len(path.order)]
            (x, y), (u, v) = path.contacts[here].leave, path.contacts[there].enter
            run = path.spans[k]
            along = ((u - x) / run, (v - y) / run, 0.0)
            name = f"strand{here + 1}"
            out[name] = Interface(
                name, Frame.looking((x, y, middle), along, "+Z"), Bore(Profile.ROUND, self.height, run),
                "a straight run, in the direction the chain visits its wheels",
            )  # fmt: skip
        return out


def _rides(length: float, z: Frame) -> Interface:
    """The line of a part that takes the place of some links, to join to a strand."""
    return Interface("links", z, Shaft(Profile.ROUND, component(CHAIN).get("roller_diameter"), length))


@dataclass(eq=False, kw_only=True)
class ChainTab(Plate):
    """A 1/8 in plate that both ends of a chain are pinned to, ``pitches`` apart along its Y axis.

    The pins are on x=0, and the plate's screws beside them, ``screws_at`` along X, clear of the chain. The
    plate goes between the outer plates of a connecting link, so each cut end of the chain has to be an inner
    link: every strand is cut to an odd number of links.
    """

    thickness: float = inch(0.125)
    pitches: int = 8
    material: str = "6061-T6"

    def __post_init__(self) -> None:
        if self.pitches < 7:
            raise ValueError("a chain tab spans at least 7 links, to leave room for its two screws")
        high = self.span / 2 + self.edge
        far = self.screws_at + inch(0.5)
        self.outline = ((-self.edge, -high), (far, -high), (far, high), (-self.edge, high))
        super().__post_init__()
        if not self.holes:
            hole = Hole(PIN_DRILL, set_by="the pitch of #25 chain")  # see ``edge``
            for y in (-self.span / 2, self.span / 2):
                self.drill("top", 0, y, hole, reason="#25 connecting link pin")
            for y in self.screws:
                self.drill("top", self.screws_at, y, thread("10-32").hole("close"), reason="chain tab")

    @property
    def description(self) -> str:
        return self.name or f"Chain tab, {self.pitches} links"

    @property
    def span(self) -> float:
        """From pin to pin."""
        return self.pitches * component(CHAIN).get("pitch")

    @property
    def edge(self) -> float:
        """From a pin to the plate's edge: all the room there is before the next link of the chain.

        It is less than the usual 1.5 pin diameters, as in the chain's own plates; see ``strength_n``.
        """
        chain = component(CHAIN)
        return chain.get("pitch") - chain.get("plate_height") / 2 - 0.2

    @property
    def screws_at(self) -> float:
        """How far the plate's screws are to the side of the chain."""
        return component(CHAIN).get("plate_height") / 2 + inch(0.5) + CHAIN_AIR

    @property
    def screws(self) -> tuple[float, float]:
        """Where the two screws are along Y."""
        return -inch(0.5), inch(0.5)

    def strength_n(self) -> Sourced:
        """The pull at which a pin tears out of the plate or crushes its hole."""
        pin = component(CHAIN).get("pin_diameter")
        return bearing_strength(pin, self.thickness, self.material, self.edge)

    def interfaces(self) -> Mapping[str, Interface]:
        out = dict(super().interfaces())
        half = self.span / 2
        for name, y in (("low_pin", -half), ("high_pin", half)):
            out[name] = Interface(name, Frame.at(0, y, 0), Bore(Profile.ROUND, PIN_DRILL, self.thickness))
        out["links"] = _rides(self.span, Frame.looking((0, -half, self.thickness / 2), "+Y", "+X"))
        return out


@dataclass(eq=False, kw_only=True)
class ConnectingLink(BoughtPart):
    """A #25 connecting link: one pin on the Z axis, the other one pitch along +X, both centred on z=0."""

    component_id: str = "rev.25-chain"
    part_number: str | None = "REV-41-1366-PK5"

    @property
    def _width(self) -> float:
        return component(CHAIN).get("overall_width_over_pin")

    @property
    def description(self) -> str:
        return self.name or "#25 connecting link"

    def guesses(self) -> list[str]:
        return ["width over the clip side: taken as that of the chain's own pins"]

    def interfaces(self) -> Mapping[str, Interface]:
        chain, w = component(CHAIN), self._width
        pin = Shaft(Profile.ROUND, chain.get("pin_diameter"), w)
        pitch = chain.get("pitch")
        return {
            "pin": Interface("pin", Frame.at(z=-w / 2), pin),
            "far_pin": Interface("far_pin", Frame.at(pitch, 0, -w / 2), pin),
            "links": _rides(pitch, Frame.looking((0, 0, 0), "+X", "+Z")),
        }

    def model(self) -> Body:
        from build123d import Box, Cylinder, Pos

        chain, w = component(CHAIN), self._width
        pitch, tall, thick = chain.get("pitch"), chain.get("plate_height"), chain.get("plate_thickness")
        inside = chain.get("width_between_inner_plates") + 2 * thick  # it straddles an inner link
        body: Any = Pos(0, 0, 0) * Cylinder(chain.get("pin_diameter") / 2, w)
        body += Pos(pitch, 0, 0) * Cylinder(chain.get("pin_diameter") / 2, w)
        for side in (-1, 1):
            z = side * (inside + thick) / 2
            body += Pos(pitch / 2, 0, z) * Box(pitch, tall, thick)
            body += Pos(0, 0, z) * Cylinder(tall / 2, thick) + Pos(pitch, 0, z) * Cylinder(tall / 2, thick)
        return body

    def mass(self) -> Sourced:
        return Sourced.unknown("the supplier gives no mass for one connecting link")


@dataclass(eq=False, kw_only=True)
class Turnbuckle(BoughtPart):
    """REV's #25 chain turnbuckle at the middle of its adjustment, lying along Z between its two pins."""

    component_id: str = "rev.25-chain-turnbuckle"

    @property
    def span(self) -> float:
        """From pin to pin as drawn: the middle of what it can be set to."""
        return (self.dim("retracted_length") + self.dim("extended_length")) / 2

    @property
    def adjust(self) -> float:
        """How far it can be set either way from there."""
        return (self.dim("extended_length") - self.dim("retracted_length")) / 2

    def interfaces(self) -> Mapping[str, Interface]:
        half, wide = self.span / 2, self.dim("eye_width")
        hole = Bore(Profile.ROUND, self.dim("eye_hole"), wide)
        return {
            "low_pin": Interface("low_pin", Frame.looking((-wide / 2, 0, -half), "+X", "+Z"), hole),
            "high_pin": Interface("high_pin", Frame.looking((-wide / 2, 0, half), "+X", "+Z"), hole),
            "links": _rides(self.span, Frame.at(z=-half)),
        }

    def model(self) -> Body:
        from build123d import Box, Cylinder, Pos, Rot

        half, wide, eye = self.span / 2, self.dim("eye_width"), self.dim("eye_height")
        body: Body = Cylinder(self.dim("body_diameter") / 2, self.dim("body_length"))
        body += Cylinder(thread("10-32").major / 2, 2 * (half - 0.7 * eye))
        for z in (-half, half):
            body += Pos(0, 0, z) * Rot(0, 90, 0) * Cylinder(eye / 2, wide)
            body += Pos(0, 0, z - math.copysign(eye / 2, z)) * Box(wide, 0.9 * eye, eye)
        for z in (-half, half):
            body -= Pos(0, 0, z) * Rot(0, 90, 0) * Cylinder(self.dim("eye_hole") / 2, 2 * wide)
        return body


__all__ = ["ChainTab", "ConnectingLink", "ElevatorBlock", "LiftChain", "StopPuck", "Turnbuckle"]
