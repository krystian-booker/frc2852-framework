"""Building, caching and meshing part geometry.

Shapes are cached twice: in memory for this run, and on disk between runs. A cache entry is named by
the part's key plus the version of the code and the data that it can depend on (:mod:`frccad.core.sources`),
so editing a parameter *or* the building code gives a new entry. Nothing stale is ever reused, and nothing
needs to be cleared by hand.
"""

from __future__ import annotations

import hashlib
import os
from collections.abc import Mapping
from dataclasses import dataclass, fields, is_dataclass
from io import BytesIO
from pathlib import Path
from typing import TYPE_CHECKING, Any, cast

import numpy as np
from numpy.typing import NDArray

from frccad.core.frames import Vec3
from frccad.core.kept import keep, kept
from frccad.core.part import LOD, Part
from frccad.core.sources import Version, version_of

if TYPE_CHECKING:
    from build123d.topology import Compound, Solid

    Body = Solid | Compound


class GeometryError(RuntimeError):
    """A part produced no solid, or an invalid one."""


@dataclass(frozen=True)
class Mesh:
    """Triangles in part coordinates, outward facing."""

    vertices: NDArray[np.float64]
    faces: NDArray[np.int64]


_shapes: dict[str, Body] = {}
_meshes: dict[str, Mesh] = {}
_bounds: dict[str, tuple[Vec3, Vec3]] = {}
stats = {"built": 0, "disk": 0, "memory": 0}


def cache_dir() -> Path:
    """``$FRCCAD_CACHE``, or ``.frccad-cache`` in the working directory."""
    return Path(os.environ.get("FRCCAD_CACHE", ".frccad-cache"))


def _classes(value: Any) -> set[type]:
    """The classes of a part and of what is in its fields, such as the base of a mirrored part."""
    if isinstance(value, Part):
        inside = value.parameters().values()
    elif isinstance(value, Mapping):
        return set[type]().union(*map(_classes, value.values()))
    elif isinstance(value, (list, tuple, set, frozenset)):
        return set[type]().union(*map(_classes, value))
    elif is_dataclass(value) and not isinstance(value, type):
        inside = [getattr(value, f.name) for f in fields(value)]
    else:
        return set()
    return {type(value)}.union(*map(_classes, inside))


def version_for(part: Part) -> Version:
    """Of the code and the data that this part's shape can depend on."""
    return version_of(frozenset(_classes(part)))


def cache_name(part: Part, lod: LOD) -> str:
    """Changes with the parameters of a part and with every file that its shape can depend on."""
    inputs = part.geometry_inputs()
    extra = "-" + hashlib.sha256(inputs.encode()).hexdigest()[:12] if inputs else ""
    return f"{part.key}-{version_for(part).name}{extra}-{int(lod)}"


def _may_be_kept(part: Part, lod: LOD, name: str) -> bool:
    """Whether everything that a shape was made from is still what its name says."""
    return version_for(part).holds() and cache_name(part, lod) == name


def shape(part: Part, lod: LOD = LOD.MECHANICAL) -> Body:
    """The part's geometry in its own coordinates. Treat it as read-only: it is shared."""
    entry = cache_name(part, lod)
    if entry in _shapes:
        stats["memory"] += 1
        return _shapes[entry]
    path = cache_dir() / "brep" / f"{entry}.bin"
    built = _read_brep(path)
    if built is None:
        built = _envelope(part) if lod is LOD.ENVELOPE else part.build(lod)
        _require_solid(built, part)
        if _may_be_kept(part, lod, entry):
            _write_brep(built, path)
        stats["built"] += 1
    else:
        stats["disk"] += 1
    _shapes[entry] = built
    return built


def _envelope(part: Part) -> Body:
    from build123d import Box, Pos

    lo, hi = part.bounds()
    dx, dy, dz = (max(h - low, 1e-3) for low, h in zip(lo, hi, strict=True))
    return Pos(*part.bounds_center()) * Box(dx, dy, dz)


def _require_solid(built: Body, part: Part) -> None:
    if built is None or not built.solids():
        raise GeometryError(f"{part.description} produced no solid geometry")
    if not built.is_valid:
        raise GeometryError(f"{part.description} produced an invalid solid; check its dimensions")


def bounds(part: Part) -> tuple[Vec3, Vec3]:
    entry = cache_name(part, LOD.MECHANICAL)
    if entry not in _bounds:
        box = shape(part, LOD.MECHANICAL).bounding_box()
        _bounds[entry] = ((box.min.X, box.min.Y, box.min.Z), (box.max.X, box.max.Y, box.max.Z))
    return _bounds[entry]


def mesh(part: Part, lod: LOD = LOD.MECHANICAL, tolerance: float = 0.1, angle_deg: float = 15) -> Mesh:
    """Triangles for display and collision. ``tolerance`` is the largest gap from the true surface."""
    name = cache_name(part, lod)
    entry = f"{name}-{tolerance:g}-{angle_deg:g}"
    if entry in _meshes:
        return _meshes[entry]
    path = cache_dir() / "mesh" / f"{entry}.npz"
    result = _read_mesh(path)
    if result is None:
        points, triangles = _triangles(shape(part, lod), tolerance, float(np.radians(angle_deg)))
        result = Mesh(np.array([tuple(p) for p in points], dtype=float), np.array(triangles, dtype=np.int64))
        if _may_be_kept(part, lod, name):
            _write_mesh(result, path)
    _meshes[entry] = result
    return result


def _triangles(body: Body, tolerance: float, angle: float) -> tuple[Any, Any]:
    """Triangulate to an absolute tolerance.

    build123d asks the kernel for a tolerance relative to each edge's length, so a large round part is cut
    coarser than asked. It also reuses triangles that an earlier, coarser call left on the shape.
    """
    from nanocct.BRepMesh import BRepMesh_IncrementalMesh
    from nanocct.BRepTools import BRepTools

    BRepTools.Clean_s(body.wrapped)
    BRepMesh_IncrementalMesh(body.wrapped, tolerance, False, angle, True)
    return body.tessellate(tolerance, angle)


def _read_brep(path: Path) -> Body | None:
    data = kept(path)
    if data is None:
        return None
    from build123d import import_brep

    try:
        loaded = cast("Body", import_brep(BytesIO(data), binary=True))
        return loaded if loaded.solids() else None
    except Exception:  # whatever is wrong with it, the shape is built again
        return None


def _write_brep(built: Body, path: Path) -> None:
    from build123d import export_brep

    data = BytesIO()
    export_brep(built, data, binary=True, triangulation=False)
    keep(path, data.getvalue())


def _read_mesh(path: Path) -> Mesh | None:
    data = kept(path)
    if data is None:
        return None
    try:
        with np.load(BytesIO(data)) as arrays:
            return Mesh(arrays["v"], arrays["f"])
    except Exception:  # whatever is wrong with it, the mesh is made again
        return None


def _write_mesh(mesh: Mesh, path: Path) -> None:
    data = BytesIO()
    np.savez_compressed(data, v=mesh.vertices, f=mesh.faces)
    keep(path, data.getvalue())


def forget() -> None:
    """Drop the in-memory cache. Tests use this to prove that the disk cache works."""
    _shapes.clear()
    _meshes.clear()
    _bounds.clear()
    stats.update(built=0, disk=0, memory=0)
