"""Roller chain as a closed loop, built from the sprockets it runs on.

::

    chain = chain_around(a, "ansi.25-chain", links=114, on=[small, large])
    chain.item.tightness       # mm of chain the path needs beyond what it has; 0 is a perfect fit

The loop has the real outside size of the chain: as tall as its plates and as wide as its pins, so it can be
used to check clearance. The space between the plates is left open where the teeth go. The chain is drawn
tight; it does not show sag.
"""

from __future__ import annotations

import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass, replace
from typing import TYPE_CHECKING, ClassVar

from frccad.calc.transmission import Wheel, chain_clearance_diameter, chain_length, even_links
from frccad.core.assembly import Assembly, AssemblyError, Node, Ref
from frccad.core.features import MadePart, Process
from frccad.core.frames import Frame
from frccad.core.interfaces import Face, Interface, Profile, Shaft
from frccad.core.part import LOD, Origin
from frccad.parts.belts import LoopPart, band, loop_wheels, place_loop
from frccad.parts.bought import BoughtPart
from frccad.parts.collars import ToothedWheel, disc
from frccad.parts.sprockets import chain_size, chain_standard
from frccad.parts.stock import drill_all
from frccad.values import Sourced

if TYPE_CHECKING:
    from build123d.topology import Compound, Solid

    Body = Solid | Compound


@dataclass(eq=False, kw_only=True)
class Chain(LoopPart, BoughtPart):
    """A loop of ``links`` pitches, counting inner and outer links. Make one with :func:`chain_around`.

    ``half_link`` allows an odd number. A half link is weaker than the rest of the chain.
    """

    links: int
    half_link: bool = False
    wheels: tuple[Wheel, ...] = ()

    @property
    def pitch(self) -> float:
        return self.component.get("pitch")

    @property
    def size(self) -> str:
        """``"#25"`` or ``"#35"``. #25H chain is ``"#25"`` too, because it runs on the same sprockets."""
        return chain_size(self.pitch)

    @property
    def closes(self) -> bool:
        """Whether the ends can be joined: an even count, or an odd one with a half link."""
        return self.links > 0 and (self.links % 2 == 1) == self.half_link

    @property
    def nominal_length(self) -> float:
        return self.links * self.pitch

    @property
    def description(self) -> str:
        half = " including a half link" if self.half_link else ""
        return self.name or f"{self.component.name}, {self.links} links{half}"

    # Sizes ----------------------------------------------------------------------------------------------

    def _size(self, *names: str) -> float:
        """A width or height: this chain's own number, or that of standard chain of the same pitch."""
        for name in names:
            if (known := self.component.value(name).value) is not None:
                return known
        return chain_standard(self.size).get(names[0])

    @property
    def band_width(self) -> float:
        """Width over the pins. A connecting link can stick out further; no supplier says how much."""
        return self._size("overall_width_over_pin", "overall_width")

    @property
    def height(self) -> float:
        """Height of the link plates."""
        return self._size("plate_height")

    @property
    def between_plates(self) -> float:
        """Space between the inner plates, where the sprocket teeth go."""
        return self._size("width_between_inner_plates")

    def guesses(self) -> list[str]:
        if self.component.value("plate_height").known:
            return []
        return [f"plate height, and any width not listed: taken from {chain_standard(self.size).name}"]

    # Part -----------------------------------------------------------------------------------------------

    def interfaces(self) -> Mapping[str, Interface]:
        toothed = [w.length_radius is not None for w in self.wheels]
        sizes = [
            2 * (w.radius if on_teeth else w.radius - self.height / 2)
            for w, on_teeth in zip(self.wheels, toothed, strict=True)
        ]
        return self._wheel_interfaces(sizes, self.size)

    def model(self) -> Body:
        from build123d import Pos

        width, gap = self.band_width, self.between_plates
        plate, roller = self.height / 2, self._size("roller_diameter") / 2
        low, high = (width - gap) / 2, (width + gap) / 2
        sides = band(self.path, -plate, plate, 0, low) + band(self.path, -plate, plate, high, width)
        # The rollers tie the two sides together, but only away from the sprocket teeth.
        rollers = band(self.path, -roller, roller, low, high)
        for w in self.wheels:
            if w.length_radius is not None:
                clear = chain_clearance_diameter(_teeth(w, self.pitch), self.pitch)
                rollers -= Pos(w.x, w.y) * disc(clear, low - 1, high + 1)
        return sides + rollers

    def mass(self) -> Sourced:
        own = self.component.value("mass_per_length")
        per_metre = own if own.known else chain_standard(self.size).value("mass_per_length")
        if per_metre.value is None:
            return per_metre
        return replace(per_metre, value=per_metre.value * self.nominal_length / 1000, dimension="mass")


def _teeth(wheel: Wheel, pitch: float) -> int:
    assert wheel.length_radius is not None
    return round(2 * math.pi * wheel.length_radius / pitch)


def roller_seat(wheel: ToothedWheel) -> float | None:
    """The direction from a sprocket's middle to a place where a roller sits, in degrees from its X axis.

    There is another one every tooth. None when nobody has measured where the teeth are: a bolt circle or a
    hex bore says nothing about them. The splines of a bore are not drawn, so they have no direction either.
    """
    splined = (wheel.bore or "").strip().lower() == "maxspline"
    return None if splined else wheel.component.value("roller_seat_angle").value


def chain_around(
    assembly: Assembly,
    chain: str = "ansi.25-chain",
    *,
    links: int,
    on: Sequence[Node | Ref],
    outside: Sequence[Node | Ref] = (),
    name: str = "chain",
    half_link: bool = False,
    carried_by: Node | None = None,
) -> Node:
    """Run a chain round sprockets that are already on their shafts, and return its node.

    ``links`` counts every pitch and must be even unless ``half_link`` is set. ``on`` lists every wheel in
    the order the chain visits them; idlers that press on the outside also go in ``outside``. For a double
    sprocket give the row, such as ``sprocket["pitch2"]``. A plain roller or tensioner block is given by its
    round face.

    The chain is carried by the *first* wheel. If one of the wheels turns when you pose the robot, such as
    the big sprocket of an arm, list a wheel that does not turn first. A chain that runs along an arm swings
    with it: give the arm's node as ``carried_by``, and see :func:`~frccad.parts.belts.place_loop`.
    """
    plain = Chain(component_id=chain, links=links, half_link=half_link)
    if not plain.closes:
        odd = f"{links} links do not close"
        near = f"use {links - 1} or {links + 1}"
        raise AssemblyError(
            f"{odd}: an even number has no half link; set half_link=False"
            if half_link
            else f"{odd}: inner and outer links alternate, so the count is even; {near}, or half_link=True"
        )

    refs, wheels = chain_wheels(assembly, plain, on, outside)
    part = Chain(component_id=chain, links=links, half_link=half_link, wheels=wheels)
    return place_loop(assembly, part, refs, name, carried_by)


def chain_wheels(
    assembly: Assembly, plain: Chain, on: Sequence[Node | Ref], outside: Sequence[Node | Ref] = ()
) -> tuple[list[Ref], tuple[Wheel, ...]]:
    """The faces that a chain runs on, and the wheels they make: see :func:`chain_around`."""

    def running(spec: Shaft, back: bool) -> tuple[float, float | None]:
        del back  # chain has teeth space on both sides
        radius = spec.size / 2
        if not spec.standard:
            return radius + plain.height / 2, None
        teeth = round(math.pi / math.asin(min(1.0, plain.pitch / spec.size)))
        return radius, teeth * plain.pitch / (2 * math.pi)

    return loop_wheels(assembly, on, outside, running)


# Adjuster -------------------------------------------------------------------------------------------------


@dataclass(eq=False, kw_only=True)
class ChainCam(MadePart):
    """A printed disc with its screw off-centre, for the back of a chain. Turn it and it presses in further.

    It stands on z=0, on the plate that carries it, and ``middle`` is how far the middle of the chain is from
    there. The disc's axis is Z. Its screw comes through that plate into a heat-set insert, ``OFF`` mm along
    X. The chain slides on the ``rim``.
    """

    middle: float
    material: str = "PETG"

    default_origin: ClassVar[Origin] = Origin.PRINTED

    DIAMETER: ClassVar[float] = 36.0  # mm: leaves two diameters of the insert's hole round its middle
    OFF: ClassVar[float] = 5.0  # mm: half of how far the rim moves in half a turn
    PAST: ClassVar[float] = 3.5  # mm from the middle of #25 chain to just past the outside of its plates

    @property
    def height(self) -> float:
        return self.middle + self.PAST

    def turned(self, way: tuple[float, float, float]) -> tuple[float, float, float]:
        """Where the middle of the disc is when it is turned as far as it goes in a direction.

        Both are in its own coordinates as it is drawn. It turns round its screw.
        """
        return self.OFF + self.OFF * way[0], self.OFF * way[1], 0.0

    @property
    def description(self) -> str:
        return self.name or f"Printed chain cam, {self.height:.1f} mm high"

    def faces(self) -> Mapping[str, Frame]:
        return {"top": Frame.at(z=self.height), "base": Frame.looking((0, 0, 0), "-Z", "+X")}

    def interfaces(self) -> Mapping[str, Interface]:
        wide = chain_standard("#25").get("overall_width_over_pin")
        out = {n: Interface(n, f, Face(self.DIAMETER, self.DIAMETER)) for n, f in self.faces().items()}
        rim = Shaft(Profile.ROUND, self.DIAMETER, wide)
        out["rim"] = Interface("rim", Frame.at(z=self.middle - wide / 2), rim, "where the chain slides")
        return out

    def stock(self) -> dict[str, str | float]:
        return {"form": "print", "material": self.material, "length": self.height}

    def processes(self) -> set[Process]:
        return (super().processes() - {Process.DRILL, Process.LARGE_HOLE}) | {Process.PRINT_3D}

    def build(self, lod: LOD) -> Body:
        body = disc(self.DIAMETER, 0, self.height)
        depth = {"wall": self.height, "all": self.height}
        return drill_all(body, self.faces(), self.holes, dict.fromkeys(self.faces(), depth))


__all__ = ["Chain", "ChainCam", "chain_around", "chain_length", "chain_wheels", "even_links", "roller_seat"]
