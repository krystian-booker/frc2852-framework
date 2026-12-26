"""A plate with a pocket milled into it to save weight. The team has saws, drills and a lathe, and no mill."""

from dataclasses import dataclass, fields
from typing import Any

from designs import demo_structure
from frccad.core.features import Process
from frccad.core.part import LOD
from frccad.design import Design
from frccad.parts.stock import Plate
from frccad.units import inch


@dataclass(eq=False, kw_only=True)
class PocketedPlate(Plate):
    """A plate with a flat-bottomed pocket in its underside, clear of the holes."""

    pocket: tuple[float, float, float] = (inch(5), inch(0.6), inch(0.125))  # length, width and depth
    pocket_at: tuple[float, float] = (0.0, inch(1))

    def processes(self) -> set[Process]:
        return super().processes() | {Process.CNC_MILL}

    def build(self, lod: LOD) -> Any:
        from build123d import Box, Pos

        deep = self.pocket[2]
        return super().build(lod) - Pos(*self.pocket_at, deep / 2) * Box(*self.pocket)


def design(fault: bool = True) -> Design:
    """The tube frame of demonstration A."""
    frame = demo_structure.design()
    if fault:
        plate = frame.nodes["plate"]
        plate.item = PocketedPlate(**{f.name: getattr(plate.item, f.name) for f in fields(Plate)})
    return Design(frame)
