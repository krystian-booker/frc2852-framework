"""The assembly as one GLB file, for the viewer, headless rendering and AdvantageScope-style tools.

Each distinct part is stored once and placed many times. The file is ordinary glTF 2.0 in metres, with Y
up as the format requires, so any glTF program opens it.

``extras.frccad`` on the scene adds what a CAD viewer needs: part details, joints and configurations.
Joints use the product-of-exponentials form, which needs no knowledge of the assembly tree::

    world(q) = J1 M1(q1) J1^-1  J2 M2(q2) J2^-1 ... world(0)

where ``J`` is a joint's frame with every joint at zero and ``M`` turns or slides along its Z axis.
:func:`scene_data` checks this against the real assembly at several poses before writing anything.
"""

from __future__ import annotations

import hashlib
import json
import struct
from collections.abc import Mapping
from pathlib import Path
from typing import Any

import numpy as np
from numpy.typing import NDArray

from frccad.core import geometry
from frccad.core.assembly import Assembly, Placed
from frccad.core.frames import Frame
from frccad.core.part import LOD, Mirrored, Origin, Part
from frccad.export.step import shop_number, write_whole

# mm with Z up, to metres with Y up.
_TO_GLTF = np.array([[1e-3, 0, 0, 0], [0, 0, 1e-3, 0], [0, -1e-3, 0, 0], [0, 0, 0, 1]])

MATERIAL_COLORS = {  # material name prefix -> (red, green, blue, opacity, metalness, roughness)
    "6061": (0.76, 0.78, 0.80, 1.0, 0.85, 0.45), "6063": (0.76, 0.78, 0.80, 1.0, 0.85, 0.45),
    "5052": (0.74, 0.76, 0.78, 1.0, 0.85, 0.50), "7075": (0.62, 0.65, 0.69, 1.0, 0.90, 0.35),
    "steel": (0.45, 0.46, 0.48, 1.0, 0.90, 0.40), "4130": (0.40, 0.41, 0.43, 1.0, 0.90, 0.40),
    "brass": (0.80, 0.65, 0.30, 1.0, 0.90, 0.30), "polycarbonate": (0.70, 0.85, 0.95, 0.35, 0.0, 0.10),
    "acetal": (0.92, 0.92, 0.90, 1.0, 0.0, 0.50), "rubber": (0.10, 0.10, 0.10, 1.0, 0.0, 0.90),
}  # fmt: skip
ORIGIN_COLORS = {
    Origin.BOUGHT: (0.30, 0.33, 0.38, 1.0, 0.2, 0.6),
    Origin.MADE: (0.76, 0.78, 0.80, 1.0, 0.7, 0.45),
    Origin.PRINTED: (0.93, 0.46, 0.16, 1.0, 0.0, 0.75),
    Origin.REFERENCE: (0.98, 0.80, 0.20, 0.5, 0.0, 0.8),
}


def appearance(placed: Placed) -> tuple[float, float, float, float, float, float]:
    part = placed.part
    base = ORIGIN_COLORS[part.origin]
    material = str(_material(part) or "").lower()
    for prefix, look in MATERIAL_COLORS.items():
        if material.startswith(prefix):
            base = look
    if part.color:
        rgb = [int(part.color.lstrip("#")[i : i + 2], 16) / 255 for i in (0, 2, 4)]
        base = (rgb[0], rgb[1], rgb[2], *base[3:])
    return base


def _material(part: Part) -> str | None:
    return getattr(part.base if isinstance(part, Mirrored) else part, "material", None)


def _joint_frames(
    assembly: Assembly, at_zero: Mapping[str, float], prefix: str = "", base: Frame | None = None
) -> dict[str, Frame]:
    """Each joint's frame in world coordinates with every joint at zero."""
    base = base or Frame.identity()
    out: dict[str, Frame] = {}
    done: dict[str, Any] = {}
    for join in assembly.joins:
        if join.joint is not None:
            node = assembly._locate(join.fixed.node, at_zero, prefix, done)[0]
            out[prefix + join.joint.name] = base @ node @ assembly._ref_frame(join.fixed, at_zero, prefix)[0]
    for node in assembly.nodes.values():
        if isinstance(node.item, Assembly):
            where = base @ assembly._locate(node, at_zero, prefix, done)[0]
            out |= _joint_frames(node.item, at_zero, f"{prefix}{node.name}/", where)
    return out


def scene_data(assembly: Assembly, lod: LOD = LOD.MECHANICAL) -> dict[str, Any]:
    """Everything about the assembly except its triangles."""
    joints = assembly.joints()
    at_zero = dict.fromkeys(joints, 0.0)
    frames = _joint_frames(assembly, at_zero)
    placed = list(assembly._walk(at_zero, Frame.identity(), "", (), frozenset()))
    parts = [_part_data(p, lod) for p in placed]
    _verify_motion(assembly, frames, placed)
    return {
        "version": 1,
        "name": assembly.name,
        "units": "mm",
        "notes": [str(n) for n in assembly.all_notes()],
        "parts": parts,
        "joints": {
            path: {
                "kind": j.kind, "lower": j.lower, "upper": j.upper, "home": j.home,
                "follows": path[: len(path) - len(j.name)] + j.follows if j.follows else None,
                "ratio": j.ratio, "offset": j.offset, "curve": j.curve(), "frame": _matrix(frames[path]),
            }
            for path, j in joints.items()
        },
        "configurations": {name: assembly.pose(name) for name in assembly.configurations},
    }  # fmt: skip


def _part_data(p: Placed, lod: LOD) -> dict[str, Any]:
    mass = p.part.mass_properties()
    return {
        "path": p.path,
        "key": p.part.key,
        "name": p.part.description,
        "type": type(p.part).__name__,
        "origin": p.part.origin.value,
        "catalog_id": p.part.catalog_id,
        "part_id": shop_number(p.part) or None,
        "material": _material(p.part),
        "representation": p.part.representation(lod).value,
        "mass_kg": mass.mass.value,
        "mass_status": mass.mass.status.value,
        "center_of_mass": list(mass.center),
        "frame": _matrix(p.frame),
        "moves_with": list(p.moves_with),
        "tags": sorted(p.tags),
        "interfaces": [
            {"name": n, "kind": type(i.spec).__name__, "frame": _matrix(i.frame)}
            for n, i in p.part.interfaces().items()
        ],
    }


def _matrix(frame: Frame) -> list[float]:
    """Row-major 3x4."""
    return [round(float(v), 9) for v in frame.matrix[:3, :].ravel()]


def _verify_motion(assembly: Assembly, frames: Mapping[str, Frame], at_zero: list[Placed]) -> None:
    """Pose the assembly both ways at several joint values and insist that they agree."""
    joints = assembly.joints()
    free = [path for path, j in joints.items() if j.follows is None]
    if not free:
        return
    for fraction in (0.0, 0.37, 1.0):
        pose = assembly.pose(
            {p: joints[p].lower + fraction * (joints[p].upper - joints[p].lower) for p in free}
        )
        for zero, real in zip(at_zero, assembly.parts({p: pose[p] for p in free}), strict=True):
            frame = Frame.identity()
            for path in zero.moves_with:
                j = frames[path]
                frame = frame @ j @ joints[path].motion(pose[path]) @ j.inverse()
            if not (frame @ zero.frame).is_close(real.frame, 1e-4, 1e-3):
                raise RuntimeError(
                    f"{zero.path} would move wrongly in the viewer. It is attached through a joint inside "
                    f"its own subassembly; join the subassembly by its base instead"
                )


def write_glb(
    assembly: Assembly,
    path: Path,
    *,
    pose: str | Mapping[str, float] | None = None,
    lod: LOD = LOD.MECHANICAL,
    tolerance: float = 0.1,
    extras: Mapping[str, Any] | None = None,
) -> Path:
    """Write the assembly at one pose. ``extras`` adds more viewer data, such as findings."""
    data = {**scene_data(assembly, lod), "pose": assembly.pose(pose)}
    buffer, views, accessors, meshes, materials, nodes = _Buffer(), [], [], [], [], []
    mesh_index: dict[tuple[str, tuple[float, ...]], int] = {}
    material_index: dict[tuple[float, ...], int] = {}
    geometry_index: dict[str, dict[str, Any]] = {}
    mesh_name: dict[str, str] = {}

    def accessor(array: NDArray[Any], component: int, shape: str, target: int, bounds: bool = False) -> int:
        views.append({"buffer": 0, **buffer.add(array), "target": target})
        entry: dict[str, Any] = {"bufferView": len(views) - 1, "componentType": component, "type": shape}
        entry["count"] = array.size if shape == "SCALAR" else len(array)
        if bounds:
            entry |= {"min": array.min(axis=0).tolist(), "max": array.max(axis=0).tolist()}
        accessors.append(entry)
        return len(accessors) - 1

    for p in assembly.parts(pose):
        look = appearance(p)
        if look not in material_index:
            material_index[look] = len(materials)
            r, g, b, opacity, metal, rough = look
            color = [_linear(v) for v in (r, g, b)]
            pbr = {"baseColorFactor": [*color, opacity], "metallicFactor": metal, "roughnessFactor": rough}
            see_through = {"alphaMode": "BLEND", "doubleSided": True} if opacity < 1 else {}
            materials.append({"pbrMetallicRoughness": pbr, **see_through})
        key = p.part.key
        if key not in geometry_index:
            m = geometry.mesh(p.part, lod, tolerance)
            mesh_name[key] = f"{key}-{_digest(m)}"
            geometry_index[key] = {
                "attributes": {
                    "POSITION": accessor(m.vertices.astype("<f4"), 5126, "VEC3", 34962, bounds=True),
                    "NORMAL": accessor(vertex_normals(m).astype("<f4"), 5126, "VEC3", 34962),
                },
                "indices": accessor(m.faces.astype("<u4").ravel(), 5125, "SCALAR", 34963),
            }
        if (key, look) not in mesh_index:
            mesh_index[key, look] = len(meshes)
            meshes.append(
                {
                    "name": mesh_name[key],
                    "primitives": [{**geometry_index[key], "material": material_index[look]}],
                }
            )
        matrix = p.frame.matrix.T.ravel().tolist()
        nodes.append({"name": p.path, "mesh": mesh_index[key, look], "matrix": matrix})

    root = {"name": assembly.name, "matrix": _TO_GLTF.T.ravel().tolist(), "children": list(range(len(nodes)))}
    document = {
        "asset": {"version": "2.0", "generator": "frccad"},
        "scene": 0,
        "scenes": [{"nodes": [len(nodes)], "extras": {"frccad": {**data, **(extras or {})}}}],
        "nodes": [*nodes, root],
        "meshes": meshes, "materials": materials, "accessors": accessors, "bufferViews": views,
        "buffers": [{"byteLength": len(buffer.data)}],
    }  # fmt: skip
    return write_whole(path, _pack(document, bytes(buffer.data)))


def _digest(m: geometry.Mesh) -> str:
    """Tells the viewer whether a part still has the shape that somebody measured. The key of a part stays the
    same when only the code that builds it changes."""
    return hashlib.sha256(m.vertices.tobytes() + m.faces.tobytes()).hexdigest()[:16]


def vertex_normals(m: geometry.Mesh) -> NDArray[np.float64]:
    """Smooth within a CAD face and sharp between faces, because the kernel meshes each face separately."""
    a, b, c = (m.vertices[m.faces[:, i]] for i in range(3))
    weighted = np.cross(b - a, c - a)
    out = np.zeros_like(m.vertices)
    for i in range(3):
        np.add.at(out, m.faces[:, i], weighted)
    length = np.linalg.norm(out, axis=1, keepdims=True)
    return np.where(length > 0, out / np.where(length > 0, length, 1), (0.0, 0.0, 1.0))


class _Buffer:
    def __init__(self) -> None:
        self.data = bytearray()

    def add(self, array: NDArray[Any]) -> dict[str, int]:
        start = len(self.data)
        self.data += array.tobytes()
        self.data += b"\0" * (-len(self.data) % 4)
        return {"byteOffset": start, "byteLength": array.nbytes}


def _pack(document: dict[str, Any], binary: bytes) -> bytes:
    text = json.dumps(document, separators=(",", ":"), allow_nan=False).encode()
    text += b" " * (-len(text) % 4)
    total = 12 + 8 + len(text) + 8 + len(binary)
    header = struct.pack("<4sII", b"glTF", 2, total)
    return (
        header
        + struct.pack("<I4s", len(text), b"JSON")
        + text
        + struct.pack("<I4s", len(binary), b"BIN\0")
        + binary
    )


def _linear(v: float) -> float:
    """A display (sRGB) colour value as the linear value that glTF asks for."""
    return v / 12.92 if v <= 0.04045 else ((v + 0.055) / 1.055) ** 2.4
