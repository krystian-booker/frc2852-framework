"""Parts the team makes, described by the operations that make them.

A :class:`MadePart` starts as stock and records each cut and hole as data. The CAD, the drawing, the
hole table and the drill guide all read that same list, so they cannot disagree with each other.
"""

from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass, field, replace
from enum import StrEnum
from typing import Any, ClassVar, Literal

from frccad.core.frames import Frame
from frccad.core.interfaces import Hole
from frccad.core.part import LOD, MassProperties, Mirrored, Origin, Part, Representation
from frccad.values import MissingDataError, Sourced, Status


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

    def shop_notes(self) -> list[str]:
        """Lines for this part's own job card, such as "Turn the outside only after both hubs are in"."""
        return []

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

    def as_cut(self) -> MadePart:
        """The part as it lies on the bench: what the shop cuts, measures and drills.

        That is the part itself, except for a sheet that its screws hold in a curve later. Everything for the
        shop reads this, because a hole in a curved sheet is measured along the flat one.
        """
        return self

    def mirror_image(self) -> MadePart:
        """The other hand of this part, reflected in its own XZ plane, as a part of the same kind.

        It works when the undrilled stock is symmetric, so that each face has a partner. A class whose shape
        has a left and a right adds the changed fields in :meth:`other_hand`.
        """
        faces = self.faces()
        partner: dict[str, str] = {}
        for name, frame in faces.items():
            want = frame.mirrored("XZ")
            for other, there in faces.items():
                distance, tilt = want.distance_to(there), want.axis_offset(there)[1]
                if distance < 1e-6 and tilt < 1e-6 and _dot(want.z_axis, there.z_axis) > 0:
                    partner[name] = other
        holes = []
        for h in self.holes:
            if h.face not in partner:
                raise MissingDataError(f"the mirror image of face {h.face}", self.description)
            x, y, z = faces[h.face].point((h.x, h.y, 0))
            there = faces[partner[h.face]].inverse().point((x, -y, z))
            holes.append(replace(h, face=partner[h.face], x=round(there[0], 6), y=round(there[1], 6)))
        return replace(
            self, holes=holes, name=f"{self.description} (mirrored)",
            part_id=f"{self.part_id}-M" if self.part_id else "", **self.other_hand(),
        )  # fmt: skip

    def other_hand(self) -> dict[str, Any]:
        """Fields, other than holes, that differ in the mirror image. Symmetric stock has none."""
        return {}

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


_twins: dict[str, MadePart] = {}


def made(part: Part) -> MadePart | None:
    """The part the shop makes: the part itself, or the other hand of a :class:`Mirrored` one.

    None for bought parts. The other hand is compared with the mirrored solid, so a class that forgets a
    left-or-right feature raises :class:`~frccad.values.MissingDataError` instead of giving a wrong part.
    """
    if isinstance(part, MadePart):
        return part
    if isinstance(part, Mirrored) and isinstance(part.base, Mirrored):
        return made(part.base.base)  # the mirror image of a mirror image is the part itself
    if not isinstance(part, Mirrored) or not isinstance(part.base, MadePart):
        return None
    if part.key not in _twins:
        twin = part.base.mirror_image()
        ours, wanted = twin.shape(), part.shape()
        a, b = ours.bounding_box(), wanted.bounding_box()
        off = max(
            *(abs(p - q) for p, q in zip((*a.min, *a.max), (*b.min, *b.max), strict=True)),
            *(abs(p - q) for p, q in zip(ours.center(), wanted.center(), strict=True)),
        )
        if off > 0.01 or abs(ours.volume - wanted.volume) > 1e-4 * wanted.volume:
            raise MissingDataError(
                f"the mirror image of {type(part.base).__name__} (give the class an other_hand() method)",
                part.description,
            )
        _twins[part.key] = twin
    twin = _twins[part.key]
    base_id = part.base.part_id
    return replace(
        twin, name=part.description, part_id=part.part_id or (f"{base_id}-M" if base_id else ""),
        holes=list(twin.holes),
    )  # fmt: skip


def _dot(a: tuple[float, float, float], b: tuple[float, float, float]) -> float:
    return sum(p * q for p, q in zip(a, b, strict=True))
