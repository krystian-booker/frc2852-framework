"""Spacers, standoffs and crush supports for bolted joints.

    from frccad.parts.spacers import CrushBlock, Spacer, Standoff, spacer
    from frccad.units import inch

    Spacer(length=inch(0.75))             # a stocked aluminium spacer; fails if nobody lists that length
    spacer(inch(0.83))                    # stocked if possible, otherwise one turned to length
    Standoff(length=inch(2))              # 10-32 tapped, 3/8 in hex
    CrushBlock.inside(tube, length=20)    # printed block that stops a bolt from crushing the tube

A crush block or sleeve sits inside a tube where a bolt goes through both walls. A printed block is quick
and slides along the tube, but plastic creeps, so the bolt slowly loses tension. For a joint that must stay
tight, use a metal sleeve: a spacer whose length equals the inside of the tube.
"""

from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass
from typing import TYPE_CHECKING, Any, ClassVar, Literal

from frccad.catalog.registry import component
from frccad.core.features import MadePart, Process
from frccad.core.frames import Frame
from frccad.core.interfaces import Bore, Face, HolePattern, Interface, Profile
from frccad.core.part import LOD, MassProperties, Origin
from frccad.parts.bought import BoughtPart
from frccad.parts.fasteners import (
    LENGTH_TOLERANCE,
    UnlistedLengthError,
    _fraction,
    _hex,
    _mass_of,
    _rod,
    _sizes,
    row_value,
    thread,
)
from frccad.parts.stock import RectTube, drill_all
from frccad.units import inch, to_inch
from frccad.values import MissingDataError, Sourced, Status

if TYPE_CHECKING:
    from build123d.topology import Compound, Solid

    Body = Solid | Compound

_SPACERS = {"aluminum": "wcp.aluminium-spacers", "nylon": "rev.10-spacers"}


def _tube_interfaces(length: float, outside: float, bore: float) -> dict[str, Interface]:
    return {
        "start": Interface("start", Frame.looking((0, 0, 0), "-Z"), Face(outside, outside)),
        "end": Interface("end", Frame.at(z=length), Face(outside, outside)),
        "bore": Interface("bore", Frame.identity(), Bore(Profile.ROUND, bore, length)),
    }


@dataclass(eq=False, kw_only=True)
class Spacer(BoughtPart):
    """A stocked round spacer for a #10 screw, standing on z=0 along +Z."""

    component_id: str = ""
    length: float
    material: Literal["aluminum", "nylon"] = "aluminum"
    outside_diameter: float = inch(0.375)

    def __post_init__(self) -> None:
        self.component_id = _SPACERS[self.material]
        listed = self.lengths(self.material, self.outside_diameter)
        near = [v for v in listed if abs(v - self.length) <= LENGTH_TOLERANCE]
        if not near:
            raise UnlistedLengthError(
                f"no {self.material} spacer {to_inch(self.outside_diameter):g} in outside is listed at "
                f"{to_inch(self.length):.3f} in. Listed: {_sizes(listed, False) if listed else 'none'}. "
                f"Use spacer(length) to have one turned instead"
            )
        self.length = near[0]
        if self.material == "nylon":
            self.part_number = str(self._row["part_number"])

    @staticmethod
    def lengths(material: str = "aluminum", outside_diameter: float = inch(0.375)) -> tuple[float, ...]:
        """Listed lengths in mm, shortest first."""
        owner = component(_SPACERS[material])
        return tuple(
            sorted(
                row_value(r, owner.id, "length")
                for r in owner.record.options
                if abs(_outside(owner.id, r) - outside_diameter) <= LENGTH_TOLERANCE
            )
        )

    @property
    def _row(self) -> dict[str, Any]:
        return next(
            r
            for r in self.component.record.options
            if abs(row_value(r, self.component_id, "length") - self.length) <= LENGTH_TOLERANCE
            and abs(_outside(self.component_id, r) - self.outside_diameter) <= LENGTH_TOLERANCE
        )

    @property
    def inside_diameter(self) -> float:
        return self.dim("inside_diameter")

    @property
    def description(self) -> str:
        return self.name or f"#10 {self.material} spacer, {_fraction(to_inch(self.length))} in long"

    def interfaces(self) -> Mapping[str, Interface]:
        return _tube_interfaces(self.length, self.outside_diameter, self.inside_diameter)

    def model(self) -> Body:
        return _rod(self.outside_diameter, 0, self.length) - _rod(self.inside_diameter, -1, self.length + 1)

    def mass(self) -> Sourced:
        if self.material != "aluminum":
            return Sourced.unknown("no density for nylon in the catalog")
        ring = math.pi / 4 * (self.outside_diameter**2 - self.inside_diameter**2)
        return _mass_of(ring * self.length, "generic.aluminum-6061-t6")

    def mass_properties(self) -> MassProperties:
        return MassProperties(self.mass(), (0.0, 0.0, self.length / 2), Status.ESTIMATED)


def _outside(owner: str, row: Mapping[str, Any]) -> float:
    try:
        return row_value(row, owner, "outside_diameter")
    except MissingDataError:
        return component(owner).get("outside_diameter")


@dataclass(eq=False, kw_only=True)
class TurnedSpacer(MadePart):
    """A round spacer made to any length: turned on the lathe, or printed with ``printed=True``.

    ``bore`` is normally the clearance hole of the screw. Set ``material`` to the filament for a printed
    one. A printed spacer must not carry a bolt that has to stay tight.
    """

    length: float
    bore: float
    outside_diameter: float = inch(0.375)
    printed: bool = False

    def __post_init__(self) -> None:
        if not 0 < self.bore < self.outside_diameter or self.length <= 0:
            raise ValueError("a spacer needs a length, and a bore smaller than its outside diameter")
        if self.printed and self.material == "6061-T6":
            raise ValueError('name the filament of a printed spacer, such as material="PETG"')

    @property
    def origin(self) -> Origin:
        return Origin.PRINTED if self.printed else Origin.MADE

    @property
    def description(self) -> str:
        how = "Printed" if self.printed else "Turned"
        return self.name or f"{how} spacer {self.material}, {to_inch(self.length):.3f} in long"

    def faces(self) -> Mapping[str, Frame]:
        return {"end": Frame.at(z=self.length), "start": Frame.looking((0, 0, 0), "-Z")}

    def interfaces(self) -> Mapping[str, Interface]:
        return _tube_interfaces(self.length, self.outside_diameter, self.bore)

    def stock(self) -> dict[str, str | float]:
        return {
            "form": "print" if self.printed else "round bar", "material": self.material,
            "diameter": self.outside_diameter, "length": self.length,
        }  # fmt: skip

    def processes(self) -> set[Process]:
        made = {Process.PRINT_3D} if self.printed else {Process.LATHE_TURN, Process.LATHE_DRILL}
        return super().processes() | made

    def print_frame(self) -> Frame:
        """A printed one stands on its end, so that the layers are pressed together."""
        return Frame.identity()

    def build(self, lod: LOD) -> Body:
        body = _rod(self.outside_diameter, 0, self.length) - _rod(self.bore, -1, self.length + 1)
        depth = {"wall": self.length, "all": self.length}
        return drill_all(body, self.faces(), self.holes, dict.fromkeys(self.faces(), depth))


def spacer(length: float, thread_name: str = "10-32") -> Spacer | TurnedSpacer:
    """An aluminium spacer of exactly this length: a stocked one when it exists, else one to turn."""
    if abs(thread(thread_name).major - thread("10-32").major) < 0.01:
        try:
            return Spacer(length=length)
        except UnlistedLengthError:
            pass
    hole = thread(thread_name).hole("close").diameter
    outside = max(inch(0.375), math.ceil(hole / inch(0.125) + 1.4) * inch(0.125))  # keep a 0.09 in wall
    return TurnedSpacer(length=length, bore=hole, outside_diameter=outside)


@dataclass(eq=False, kw_only=True)
class Standoff(BoughtPart):
    """A hex standoff, drilled through and tapped 10-32 at both ends, standing on z=0 along +Z.

    ``start`` and ``end`` are its tapped holes, so ``fasten(asm, standoff["end"], through=[plate])`` works.
    """

    component_id: str = "rev.10-32-standoffs"
    length: float

    def __post_init__(self) -> None:
        listed = self.lengths()
        near = [v for v in listed if abs(v - self.length) <= LENGTH_TOLERANCE]
        if not near:
            raise UnlistedLengthError(
                f"no standoff is listed at {to_inch(self.length):.3f} in. Listed: {_sizes(listed, False)}"
            )
        self.length = near[0]
        rows = self.component.record.options
        self.part_number = next(
            str(r["part_number"])
            for r in rows
            if abs(row_value(r, self.component_id, "length") - self.length) <= LENGTH_TOLERANCE
        )

    @staticmethod
    def lengths() -> tuple[float, ...]:
        owner = component("rev.10-32-standoffs")
        return tuple(sorted(row_value(r, owner.id, "length") for r in owner.record.options))

    @property
    def thread(self) -> str:
        return "10-32"

    @property
    def thread_depth(self) -> float:
        """Depth of thread in each end. Short standoffs are tapped right through."""
        known = self.component.value("thread_depth").value
        return min(self.length / 2, inch(0.5) if known is None else known)

    def guesses(self) -> list[str]:
        if self.component.value("thread_depth").known or self.length <= inch(1):
            return []
        return ["thread depth (taken as 1/2 in)"]

    @property
    def description(self) -> str:
        return self.name or f"10-32 standoff, 3/8 in hex, {_fraction(to_inch(self.length))} in long"

    def interfaces(self) -> Mapping[str, Interface]:
        # Each end keeps to its own half, so that two screws cannot meet in the middle.
        hole = thread(self.thread).hole("tapped", self.thread_depth)
        pattern = HolePattern(((0.0, 0.0),), hole)
        return {
            "start": Interface("start", Frame.looking((0, 0, 0), "-Z"), pattern),
            "end": Interface("end", Frame.at(z=self.length), pattern),
        }

    def model(self) -> Body:
        drill = thread(self.thread).hole("tapped").diameter
        return _hex(self.dim("hex"), 0, self.length) - _rod(drill, -1, self.length + 1)

    def mass(self) -> Sourced:
        area = math.sqrt(3) / 2 * self.dim("hex") ** 2 - math.pi / 4 * thread(self.thread).pitch_diameter ** 2
        return _mass_of(area * self.length, "generic.aluminum-6061-t6")

    def mass_properties(self) -> MassProperties:
        return MassProperties(self.mass(), (0.0, 0.0, self.length / 2), Status.ESTIMATED)


@dataclass(eq=False, kw_only=True)
class CrushBlock(MadePart):
    """A printed block that fills a tube so a bolt cannot crush it.

    It lies along +X, centred on the X axis, like the tube it goes in. Its holes are drilled by ``fasten``
    or with ``drill("top", x, y, ...)``. Each one is also a bore, ``bore_1`` and so on, for the bolt through
    it. Print it with the bolt load across the layers squeezing them together, with 4 to 6 walls.
    """

    length: float
    width: float
    height: float
    material: str = "PETG"

    default_origin: ClassVar[Origin] = Origin.PRINTED

    @classmethod
    def inside(
        cls, tube: RectTube, *, length: float, clearance: float | None = None, **more: Any
    ) -> CrushBlock:
        """A block that slides into ``tube``. ``clearance`` is the total gap; the printer profile sets it."""
        if clearance is None:
            clearance = printed_slip()
        return cls(
            length=length,
            width=tube.width - 2 * tube.wall - clearance,
            height=tube.height - 2 * tube.wall - clearance,
            **more,
        )

    @property
    def description(self) -> str:
        size = f"{to_inch(self.width):.3f} x {to_inch(self.height):.3f} x {to_inch(self.length):.3f} in"
        return self.name or f"Printed crush block {size}"

    def faces(self) -> Mapping[str, Frame]:
        y, z = self.width / 2, self.height / 2
        return {
            "top": Frame.looking((0, 0, z), "+Z", "+X"),
            "bottom": Frame.looking((0, 0, -z), "-Z", "+X"),
            "left": Frame.looking((0, y, 0), "+Y", "+X"),
            "right": Frame.looking((0, -y, 0), "-Y", "+X"),
        }

    def interfaces(self) -> Mapping[str, Interface]:
        across = {"top": self.width, "bottom": self.width, "left": self.height, "right": self.height}
        out = {n: Interface(n, f, Face(self.length, across[n])) for n, f in self.faces().items()}
        ends = Face(self.width, self.height)
        out["start"] = Interface("start", Frame.looking((0, 0, 0), "-X", "+Y"), ends)
        out["end"] = Interface("end", Frame.looking((self.length, 0, 0), "+X", "+Y"), ends)
        for i, h in enumerate(self.holes, 1):
            deep = self.height if h.face in {"top", "bottom"} else self.width
            mouth = self.faces()[h.face].shifted(h.x, h.y).flipped()
            out[f"bore_{i}"] = Interface(f"bore_{i}", mouth, Bore(Profile.ROUND, h.hole.diameter, deep))
        return out

    def stock(self) -> dict[str, str | float]:
        return {"form": "print", "material": self.material, "length": self.length}

    def processes(self) -> set[Process]:
        return (super().processes() - {Process.DRILL, Process.LARGE_HOLE}) | {Process.PRINT_3D}

    def build(self, lod: LOD) -> Body:
        from build123d import Box, Pos

        body = Pos(self.length / 2, 0, 0) * Box(self.length, self.width, self.height)
        depths = {
            n: dict.fromkeys(("wall", "all"), self.height if n in {"top", "bottom"} else self.width)
            for n in self.faces()
        }
        return drill_all(body, self.faces(), self.holes, depths)


def printed_slip() -> float:
    """Total clearance for a printed part that must slide over or into another, from the team profile."""
    from frccad.team.profile import load_profile

    return max(p.clearance_slip_mm for p in load_profile().printers)
