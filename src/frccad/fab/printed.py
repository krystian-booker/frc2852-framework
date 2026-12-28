"""Shared base for the printed shop tools: guides, templates and assembly fixtures.

A :class:`PrintedTool` is an ordinary part, so it can be placed in an assembly, checked for overlap and
looked at in the viewer. It also knows how it lies on the print bed::

    path = guide.write_stl(Path("out/guide.stl"))   # already turned the right way up for the slicer
"""

from __future__ import annotations

import hashlib
import struct
from collections.abc import Sequence
from dataclasses import dataclass, replace
from functools import cache
from pathlib import Path
from typing import TYPE_CHECKING, Any, ClassVar, Self

import numpy as np

from frccad.core import geometry
from frccad.core.frames import Frame
from frccad.core.part import LOD, Origin, Part, Representation

if TYPE_CHECKING:
    from build123d.topology import Compound, Solid

    Body = Solid | Compound

ENGRAVE = 0.6  # mm deep: three normal layers, which stays readable on the face that touches the print bed
STROKE = 0.8  # mm: two nozzle widths


@dataclass(eq=False, kw_only=True)
class PrintedTool(Part):
    """Something printed for the shop. It never goes on the robot."""

    material: str = "PETG"
    engraved: bool = True  # False leaves the text out, for measuring walls

    default_origin: ClassVar[Origin] = Origin.PRINTED
    why: ClassVar[str] = ""  # what this tool is worth printing for

    def geometry_inputs(self) -> str:
        return _package_fingerprint()

    def representation(self, lod: LOD) -> Representation:
        return Representation.ENVELOPE if lod is LOD.ENVELOPE else Representation.EXACT

    def without_text(self) -> Self:
        """The same tool without its engraving. Letters look like thin walls to a wall check."""
        return replace(self, engraved=False)

    def print_frame(self) -> Frame:
        """Turns the part the way it is printed: bed below, build direction up."""
        return Frame.identity()

    def write_stl(self, path: Path) -> Path:
        """Write a binary STL in mm, turned for printing and resting on the bed."""
        mesh = geometry.mesh(self, tolerance=0.03)
        v = self.print_frame().points(mesh.vertices)
        v = v - np.array(
            [(v[:, 0].min() + v[:, 0].max()) / 2, (v[:, 1].min() + v[:, 1].max()) / 2, v[:, 2].min()]
        )
        tri = v[mesh.faces].astype("<f4")
        normal = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
        size = np.linalg.norm(normal, axis=1, keepdims=True)
        rows = np.zeros(len(tri), dtype=[("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
        rows["n"], rows["v"] = normal / np.where(size > 0, size, 1), tri
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(b"frccad, millimetres".ljust(80) + struct.pack("<I", len(tri)) + rows.tobytes())
        return path


@cache
def _package_fingerprint() -> str:
    """Changes when any file of this package changes, because tools share their building code."""
    digest = hashlib.sha256()
    for path in sorted(Path(__file__).parent.glob("*.py")):
        digest.update(path.read_bytes())
    return digest.hexdigest()[:16]


# Building blocks --------------------------------------------------------------------------------------


def box(at: Frame, x: tuple[float, float], y: tuple[float, float], z: tuple[float, float]) -> Any:
    """A box between two limits on each axis of a frame. The limits may be given in either order."""
    from build123d import Box, Pos

    lo, hi = [min(v) for v in (x, y, z)], [max(v) for v in (x, y, z)]
    size = [b - a for a, b in zip(lo, hi, strict=True)]
    middle = [(a + b) / 2 for a, b in zip(lo, hi, strict=True)]
    return at.to_location() * Pos(*middle) * Box(size[0], size[1], size[2])


def rod(at: Frame, diameter: float, z: tuple[float, float]) -> Any:
    """A cylinder on a frame's Z axis between two heights."""
    from build123d import Cylinder, Pos

    return at.to_location() * Pos(0, 0, sum(z) / 2) * Cylinder(diameter / 2, abs(z[1] - z[0]))


def cone(at: Frame, bottom: float, top: float, z: tuple[float, float]) -> Any:
    """A cone on a frame's Z axis; ``bottom`` is its diameter at the lower height."""
    from build123d import Cone, Pos

    return at.to_location() * Pos(0, 0, sum(z) / 2) * Cone(bottom / 2, top / 2, abs(z[1] - z[0]))


def hexagon(at: Frame, across_flats: float, z: tuple[float, float]) -> Any:
    """A hex prism on a frame's Z axis, with a corner on +Y."""
    from build123d import Pos, RegularPolygon, extrude

    flat = RegularPolygon(across_flats / 2, 6, major_radius=False, rotation=90)
    return at.to_location() * Pos(0, 0, min(z)) * extrude(flat, abs(z[1] - z[0]))


def join(solids: Sequence[Any]) -> Any:
    """Fuse solids in one operation."""
    first, *rest = solids
    return first + rest if rest else first


@cache
def _font() -> str:
    """The stroke font that ships with build123d, so that text is the same on every computer."""
    import build123d

    return str(next((Path(build123d.__file__).parent / "data" / "fonts").rglob("*.otf")))


def text_width(text: str, size: float) -> float:
    return _text(text, size).bounding_box().size.X if text.strip() else 0.0


@cache
def _text(text: str, size: float) -> Any:
    from build123d import Text

    return Text(text, size, font_path=_font(), single_line_width=max(STROKE, 0.13 * size))


def engrave(
    lines: Sequence[str], at: Frame, room: tuple[float, float], size: float = 6.0, smallest: float = 3.5
) -> list[Any]:
    """Cutters for text centred on a surface whose outward direction is the frame's Z.

    The text shrinks to fit ``room`` (width, height). When even the smallest readable size does not fit,
    lines are dropped from the end, so put the most important line first.
    """
    from build123d import Pos, extrude

    lines, scale = [t for t in lines if t.strip()], 1.0
    while lines:
        widest = max(text_width(t, size) for t in lines)
        scale = min(1.0, room[0] / widest, room[1] / (1.35 * size * len(lines)))
        if size * scale >= smallest:
            break
        lines = lines[:-1]
    out = []
    for i, line in enumerate(lines):
        real = round(size * scale, 2)
        y = ((len(lines) - 1) / 2 - i) * 1.35 * real
        flat = _text(line, real)
        middle = flat.bounding_box().center()
        out.append(at.to_location() * Pos(-middle.X, y, 0.1) * extrude(flat, -(ENGRAVE + 0.1)))
    return out
