"""STL and 3MF files for 3D printing.

Example::

    from frccad.export.meshes import write_3mf
    write_3mf(bracket, Path("out/bracket.3mf"))

Prefer 3MF. It carries millimetres, the part's name, its shop number and its colour. An STL holds bare
triangles, so a slicer has to guess the unit. Both are checked before they are written: the mesh must be
closed and have the volume of the real solid. The same part always gives the same file.
"""

from __future__ import annotations

import io
import math
import struct
import zipfile
from pathlib import Path
from typing import Any
from xml.sax.saxutils import quoteattr

import numpy as np
from numpy.typing import NDArray

from frccad.core.features import MadePart
from frccad.core.geometry import Mesh
from frccad.core.part import LOD, Mirrored, Part
from frccad.export.step import Exported, ExportError, clean_body, product_name, shape_notes

TOLERANCE = 0.01  # mm: a 5 mm hole then prints within 0.02 mm of round
WELD = 1e-4  # mm: corners closer than this are one corner
LOST = (
    "exact curves; round surfaces are flat triangles",
    "parameters, interfaces, threads and hole callouts; the Python source stays the master",
    "material choice, infill, supports and print direction",
)


def solid_mesh(part: Part, *, lod: LOD = LOD.MECHANICAL, tolerance: float = TOLERANCE) -> Mesh:
    """Triangles of a part with shared corners joined, proven closed and of the right volume."""
    body = clean_body(part, lod)
    points, triangles = body.tessellate(tolerance, math.radians(10))
    vertices, faces = _weld(np.array([tuple(p) for p in points]), np.array(triangles, dtype=np.int64))
    edges = np.concatenate([faces[:, [0, 1]], faces[:, [1, 2]], faces[:, [2, 0]]])
    size = len(vertices)
    forward, back = edges[:, 0] * size + edges[:, 1], edges[:, 1] * size + edges[:, 0]
    if not np.array_equal(np.sort(forward), np.sort(back)):
        raise ExportError(f"the mesh of {part.description} has gaps, so a slicer would misread it")
    a, b, c = (vertices[faces[:, i]] for i in range(3))
    volume = float(np.einsum("ij,ij->", a, np.cross(b, c))) / 6
    # The kernel can overshoot the tolerance a little on small curved faces, so allow three times as much.
    if abs(volume - body.volume) > 3 * tolerance * body.area + 1e-6 * body.volume:
        raise ExportError(
            f"the mesh of {part.description} holds {volume:.1f} mm^3, but the solid holds {body.volume:.1f}"
        )
    return Mesh(vertices, faces)


def _weld(
    vertices: NDArray[np.float64], faces: NDArray[np.int64]
) -> tuple[NDArray[np.float64], NDArray[np.int64]]:
    """Join corners that coincide. The kernel meshes each face by itself and repeats them."""
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components
    from scipy.spatial import KDTree

    pairs = KDTree(vertices).query_pairs(WELD, output_type="ndarray")
    n = len(vertices)
    links = coo_matrix((np.ones(len(pairs)), (pairs[:, 0], pairs[:, 1])), shape=(n, n))
    _, group = connected_components(links, directed=False)
    _, first, index = np.unique(group, return_index=True, return_inverse=True)
    order = np.argsort(first)  # keep corners in the order the kernel gave them
    rank = np.empty_like(order)
    rank[order] = np.arange(len(order))
    joined = rank[index][faces]
    keep = (joined[:, 0] != joined[:, 1]) & (joined[:, 1] != joined[:, 2]) & (joined[:, 2] != joined[:, 0])
    return vertices[first[order]], joined[keep]


def write_stl(part: Part, path: Path, *, lod: LOD = LOD.MECHANICAL, tolerance: float = TOLERANCE) -> Exported:
    """Write a binary STL in millimetres, in the part's own coordinates."""
    m = solid_mesh(part, lod=lod, tolerance=tolerance)
    corners = m.vertices[m.faces]
    normals = np.cross(corners[:, 1] - corners[:, 0], corners[:, 2] - corners[:, 0])
    length = np.linalg.norm(normals, axis=1, keepdims=True)
    row = np.dtype([("normal", "<f4", 3), ("corners", "<f4", (3, 3)), ("extra", "<u2")])
    out = np.zeros(len(corners), dtype=row)
    out["normal"] = np.divide(normals, length, out=np.zeros_like(normals), where=length > 0)
    out["corners"] = corners
    title = f"frccad, millimetres, {product_name(part)}".encode("ascii", "replace")[:80]
    _write(path, title.ljust(80) + struct.pack("<I", len(out)) + out.tobytes())
    lost = ("units; tell the slicer it is in millimetres", "name, shop number and colour", *LOST)
    return Exported(path, "STL, mm", 1, lost, shape_notes([part], lod))


def write_3mf(part: Part, path: Path, *, lod: LOD = LOD.MECHANICAL, tolerance: float = TOLERANCE) -> Exported:
    """Write a 3MF in millimetres with the part's name, number and colour."""
    m = solid_mesh(part, lod=lod, tolerance=tolerance)
    base: Any = part.base if isinstance(part, Mirrored) else part
    number = base.part_id if isinstance(base, MadePart) else ""
    number = f"{number or part.key}{' (mirrored)' if number and isinstance(part, Mirrored) else ''}"
    low = m.vertices.min(axis=0)  # a printer's plate starts at zero, so nothing may be negative
    vertices = "".join(f'<vertex x="{x:.5f}" y="{y:.5f}" z="{z:.5f}"/>' for x, y, z in m.vertices.tolist())
    triangles = "".join(f'<triangle v1="{a}" v2="{b}" v3="{c}"/>' for a, b, c in m.faces.tolist())
    material = str(getattr(base, "material", "") or "unspecified")
    name = product_name(part)
    metadata = {
        "Title": name,
        "Application": "frccad",
        "Description": f"Material: {material}. Not included: {'; '.join(LOST)}",
    }
    model = (
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        '<model unit="millimeter" xml:lang="en-US"'
        ' xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">'
        + "".join(f"<metadata name={quoteattr(k)}>{_escaped(v)}</metadata>" for k, v in metadata.items())
        + f'<resources><basematerials id="1"><base name={quoteattr(material)}'
        f' displaycolor="{_hex_color(part)}"/></basematerials>'
        f'<object id="2" type="model" name={quoteattr(name)} partnumber={quoteattr(number)}'
        ' pid="1" pindex="0">'
        f"<mesh><vertices>{vertices}</vertices><triangles>{triangles}</triangles></mesh></object></resources>"
        f'<build><item objectid="2" transform="1 0 0 0 1 0 0 0 1'
        f' {-low[0] + 0.0:.5f} {-low[1] + 0.0:.5f} {-low[2] + 0.0:.5f}"/></build></model>\n'
    )
    _write(path, _package(model))
    return Exported(path, "3MF, mm", 1, LOST, shape_notes([part], lod))


_TYPES = (
    '<?xml version="1.0" encoding="UTF-8"?>\n'
    '<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">'
    '<Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>'
    '<Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/>'
    "</Types>\n"
)
_LINKS = (
    '<?xml version="1.0" encoding="UTF-8"?>\n'
    '<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">'
    '<Relationship Target="/3D/3dmodel.model" Id="rel0"'
    ' Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>\n'
)


def _package(model: str) -> bytes:
    """The three files of a 3MF in a zip whose dates are fixed, so equal parts give equal files."""
    out = io.BytesIO()
    with zipfile.ZipFile(out, "w") as package:
        for name, text in (
            ("[Content_Types].xml", _TYPES), ("_rels/.rels", _LINKS), ("3D/3dmodel.model", model),
        ):  # fmt: skip
            entry = zipfile.ZipInfo(name, (1980, 1, 1, 0, 0, 0))
            entry.compress_type, entry.create_system = zipfile.ZIP_DEFLATED, 3
            package.writestr(entry, text.encode())
    return out.getvalue()


def _hex_color(part: Part) -> str:
    from frccad.export.step import part_color

    return "#" + "".join(f"{round(v * 255):02X}" for v in part_color(part))


def _escaped(text: str) -> str:
    return text.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")


def _write(path: Path, data: bytes) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(path.name + ".tmp")
    temporary.write_bytes(data)
    temporary.replace(path)
