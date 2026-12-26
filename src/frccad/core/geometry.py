"""Building, caching and meshing part geometry.

Shapes are cached twice: in memory for this run, and on disk between runs. A cache entry is named by
the part's key plus a fingerprint of the code that builds it, so editing a parameter *or* the building
code gives a new entry. Nothing stale is ever reused, and nothing needs to be cleared by hand.
"""

from __future__ import annotations

import ast
import hashlib
import inspect
import os
import sys
import tempfile
from collections.abc import Callable
from dataclasses import dataclass
from functools import cache
from importlib.metadata import version
from pathlib import Path
from typing import IO, TYPE_CHECKING, Any, cast

import numpy as np
from numpy.typing import NDArray

from frccad.core.frames import Vec3
from frccad.core.part import LOD, Part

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


@cache
def _framework_fingerprint() -> str:
    root = Path(__file__).resolve().parent.parent
    digest = hashlib.sha256(version("build123d").encode() + version("nanocct").encode())
    for folder in ("core", "parts", "generators", "fab", "catalog", "rules", "sim"):  # what may define parts
        for path in sorted((root / folder).rglob("*.*")):
            if path.suffix in {".py", ".yaml"}:
                digest.update(path.read_bytes())
    return digest.hexdigest()[:16]


def _classes(part: Part) -> set[type]:
    """The part's class, and those of the parts in its fields, such as the base of a mirrored part."""
    out = {type(part)}
    for value in part.parameters().values():
        for item in value if isinstance(value, (list, tuple)) else (value,):
            if isinstance(item, Part):
                out |= _classes(item)
    return out


@cache
def _code_fingerprint(classes: frozenset[type]) -> str:
    """Changes when the framework's building code changes, or any design file that these classes use."""
    digest = hashlib.sha256(_framework_fingerprint().encode())
    files: dict[str, Path] = {}
    for base in {b for c in classes for b in c.__mro__ if b is not object}:
        if base.__module__.partition(".")[0] == "frccad":
            continue
        try:
            _follow_imports(Path(inspect.getfile(base)).resolve(), base.__module__, files)
        except (TypeError, OSError):
            digest.update(f"{base.__module__}.{base.__qualname__}".encode())
    for path in sorted(set(files.values())):
        digest.update(path.read_bytes())
    return digest.hexdigest()[:16]


def _follow_imports(path: Path, module: str, files: dict[str, Path]) -> None:
    """Add a design file and every file of the same project that it imports, directly or not."""
    if module in files:
        return
    files[module] = path
    package = module if path.name == "__init__.py" else module.rpartition(".")[0]
    for node in ast.walk(ast.parse(path.read_bytes())):
        names: list[str] = []
        if isinstance(node, ast.Import):
            names = [a.name for a in node.names]
        elif isinstance(node, ast.ImportFrom):
            above = package.split(".")[: len(package.split(".")) - node.level + 1] if node.level else []
            source = ".".join([*above, *([node.module] if node.module else [])])
            names = [source, *(f"{source}.{a.name}" for a in node.names)]
        for name in names:
            found = getattr(sys.modules.get(name), "__file__", None)
            if found and name.partition(".")[0] != "frccad" and _is_design_file(Path(found)):
                _follow_imports(Path(found).resolve(), name, files)


def _is_design_file(path: Path) -> bool:
    """Not part of Python and not an installed package."""
    return (
        path.suffix == ".py" and "site-packages" not in path.parts and _PYTHON not in path.resolve().parents
    )


_PYTHON = Path(ast.__file__).resolve().parent


def cache_name(part: Part, lod: LOD) -> str:
    inputs = part.geometry_inputs()
    extra = "-" + hashlib.sha256(inputs.encode()).hexdigest()[:12] if inputs else ""
    return f"{part.key}-{_code_fingerprint(frozenset(_classes(part)))}{extra}-{int(lod)}"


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
    entry = f"{cache_name(part, lod)}-{tolerance:g}-{angle_deg:g}"
    if entry in _meshes:
        return _meshes[entry]
    path = cache_dir() / "mesh" / f"{entry}.npz"
    if path.exists():
        try:
            with np.load(path) as data:
                _meshes[entry] = Mesh(data["v"], data["f"])
            return _meshes[entry]
        except (OSError, ValueError, KeyError):
            path.unlink(missing_ok=True)
    points, triangles = _triangles(shape(part, lod), tolerance, float(np.radians(angle_deg)))
    result = Mesh(np.array([tuple(p) for p in points], dtype=float), np.array(triangles, dtype=np.int64))
    _atomic_write(path, lambda f: np.savez_compressed(f, v=result.vertices, f=result.faces))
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
    if not path.exists():
        return None
    from build123d import import_brep

    try:
        loaded = cast("Body", import_brep(path, binary=True))
        return loaded if loaded.solids() else None
    except Exception:  # a damaged cache file is rebuilt, never trusted
        path.unlink(missing_ok=True)
        return None


def _write_brep(built: Body, path: Path) -> None:
    from build123d import export_brep

    _atomic_write(path, lambda f: export_brep(built, f.name, binary=True, triangulation=False))


def _atomic_write(path: Path, write: Callable[[IO[bytes]], object]) -> None:
    """Write beside the target and rename, so parallel workers never see half a file."""
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as handle:
        temporary = Path(handle.name)
        try:
            write(handle)
        except BaseException:
            temporary.unlink(missing_ok=True)
            raise
    temporary.replace(path)


def forget() -> None:
    """Drop the in-memory cache. Tests use this to prove that the disk cache works."""
    _shapes.clear()
    _meshes.clear()
    _bounds.clear()
    stats.update(built=0, disk=0, memory=0)
