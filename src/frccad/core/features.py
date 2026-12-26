"""Parts the team makes, described by the operations that make them.

A :class:`MadePart` starts as stock and records each cut and hole as data. The CAD, the drawing, the
hole table and the drill guide all read that same list, so they cannot disagree with each other.
"""

from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass, field, replace
from enum import StrEnum
from typing import ClassVar, Literal

from frccad.core.frames import Frame
from frccad.core.interfaces import Hole
from frccad.core.part import LOD, MassProperties, Origin, Part, Representation
from frccad.values import Sourced, Status


class Process(StrEnum):
    """Manufacturing processes. The team profile says which of these the team can do."""

    SAW_STRAIGHT = "saw_straight"
    SAW_ANGLE = "saw_angle"
    NOTCH = "notch"
    DRILL = "drill"
    LARGE_HOLE = "large_hole"  # step drill or hole saw
    TAP = "tap"
    COUNTERSINK = "countersink"
    HAND_FINISH = "hand_finish"
    LATHE_TURN = "lathe_turn"
    LATHE_DRILL = "lathe_drill"
    LATHE_GROOVE = "lathe_groove"
    CHAMFER = "chamfer"
    SHEET_CUT_STRAIGHT = "sheet_cut_straight"
    SHEET_CUT_CURVED = "sheet_cut_curved"
    PRINT_3D = "print_3d"
    CNC_MILL = "cnc_mill"
    CNC_ROUTER = "cnc_router"
    LASER = "laser"
    WATERJET = "waterjet"
    BEND = "bend"
    WELD = "weld"


Through = Literal["wall", "all"]


@dataclass(frozen=True, slots=True)
class DrilledHole:
    """A hole in a named flat face.

    ``x`` runs along the part from its start end and ``y`` across the face from its centreline, which is
    how the hole is measured in the shop. ``through="wall"`` goes through the first wall only;
    ``"all"`` continues out of the far side.
    """

    face: str
    x: float
    y: float
    hole: Hole
    through: Through = "all"
    process: Process = Process.DRILL
    reason: str = ""  # what the hole is for; shown on drawings

    def same_place(self, other: DrilledHole, tol: float = 0.01) -> bool:
        return self.face == other.face and math.hypot(self.x - other.x, self.y - other.y) <= tol


@dataclass(frozen=True, slots=True)
class EndCut:
    """A saw cut at one end. ``angle`` is the miter from square, about the named face's normal."""

    end: Literal["start", "end"]
    angle: float = 0.0
    face: str = "top"


class HoleConflictError(ValueError):
    """Two different holes were asked for in the same place."""


@dataclass(eq=False, kw_only=True)
class MadePart(Part):
    """A part made by the team from stock. Subclasses define the stock and its faces."""

    part_id: str = field(default="", metadata={"key": False})  # shop number, such as "INT-003"
    material: str = "6061-T6"
    holes: list[DrilledHole] = field(default_factory=list)

    default_origin: ClassVar[Origin] = Origin.MADE

    def faces(self) -> Mapping[str, Frame]:
        """Named machinable faces. X runs along the part, Y across the face, Z out of the material."""
        raise NotImplementedError

    def stock(self) -> dict[str, str | float]:
        """What to take from the rack: at least ``form`` and ``length``."""
        raise NotImplementedError

    def processes(self) -> set[Process]:
        """Every process needed to make this part."""
        out = {h.process for h in self.holes}
        if any(h.hole.thread for h in self.holes):
            out.add(Process.TAP)
        return out

    def drill(
        self,
        face: str,
        x: float,
        y: float = 0.0,
        hole: Hole | float = 5.0,
        *,
        through: Through = "all",
        reason: str = "",
        process: Process | None = None,
    ) -> DrilledHole:
        """Add a hole. Asking again for the same hole is harmless; a different one there is an error."""
        if face not in self.faces():
            raise KeyError(f"{self.description} has no face {face!r}; it has: {', '.join(self.faces())}")
        spec = Hole(float(hole)) if isinstance(hole, (int, float)) else hole
        if process is None:
            process = Process.LARGE_HOLE if spec.diameter > 13 else Process.DRILL
        new = DrilledHole(face, round(x, 6), round(y, 6), spec, through, process, reason)
        for i, old in enumerate(self.holes):
            if old.same_place(new):
                if abs(old.hole.diameter - spec.diameter) > 1e-6 or old.hole.thread != spec.thread:
                    raise HoleConflictError(
                        f"{self.description}: {face} at x={x:.2f}, y={y:.2f} already has a "
                        f"{old.hole.diameter:.2f} mm hole for {old.reason or 'another part'}; "
                        f"asked for {spec.diameter:.2f} mm for {reason or 'this part'}"
                    )
                if through == "all" and old.through == "wall":
                    self.holes[i] = replace(old, through="all")
                return self.holes[i]
        self.holes.append(new)
        return new

    def representation(self, lod: LOD) -> Representation:
        return Representation.ENVELOPE if lod is LOD.ENVELOPE else Representation.EXACT

    def density_kg_m3(self) -> Sourced:
        from frccad.catalog.materials import density

        return density(self.material)

    def mass_properties(self) -> MassProperties:
        shape = self.shape()
        c = shape.center()
        density = self.density_kg_m3()
        if density.value is None:
            return MassProperties(
                Sourced.unknown(f"no density for {self.material}"), (c.X, c.Y, c.Z), Status.CALCULATED
            )
        status = max(Status.CALCULATED, density.status, key=lambda s: s.rank)
        mass = Sourced(
            shape.volume * 1e-9 * density.value, status, density.source, f"volume x {self.material} density"
        )
        return MassProperties(mass, (c.X, c.Y, c.Z), Status.CALCULATED)
