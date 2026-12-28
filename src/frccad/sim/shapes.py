"""A part as the few simple solids that a physics engine can collide quickly.

    from frccad.sim.shapes import shapes_of

    shapes_of(plate)          # (Hull, Hull, Hull): an L-shaped plate in three convex pieces
    shapes_of(wheel)          # (Cylinder,)

MuJoCo fills every mesh out to its convex hull, so a ball could never enter a notch in a plate. Parts with a
notch or a hollow that a game piece could enter are therefore cut into convex pieces. Narrow hollows stay
filled: screw holes, bearing holes and the inside of a 1x2 tube. A curved sheet becomes a row of flat boards
that stay within :data:`SLICE` mm of its curve. :func:`depth` tells how deep a ball really is in a part, to
compare with the simple shape.
"""

from __future__ import annotations

import math
from collections.abc import Iterator, Mapping
from dataclasses import dataclass, replace
from typing import TYPE_CHECKING, Any, ClassVar

import numpy as np
from numpy.typing import NDArray

from frccad.core import geometry
from frccad.core.features import made
from frccad.core.frames import Frame, Vec3
from frccad.core.interfaces import Interface
from frccad.core.part import LOD, Mirrored, Origin, Part
from frccad.parts.belts import LoopPart
from frccad.parts.curved_sheet import Bend, CurvedSheet

if TYPE_CHECKING:
    from frccad.core.part import Body

Points = NDArray[np.float64]

HOLLOW = 15.0  # mm: no point of the filled-in shape is further than this from the real surface
SAME_VOLUME = 0.97  # of the hull's volume over that of a box, cylinder or ball round it: then it is one
MESH = 0.5  # mm between the mesh used here and the true surface
MOST_PIECES = 32  # for one part: a part that would need more keeps some hollows filled
SLICE = 0.2  # mm at most between a curved sheet and the flat boards that stand for it


@dataclass(frozen=True, slots=True)
class Box:
    """``frame`` is at the middle. ``size`` is along its X, Y and Z."""

    frame: Frame
    size: Vec3


@dataclass(frozen=True, slots=True)
class Cylinder:
    """``frame`` is at the middle, with Z along the axis."""

    frame: Frame
    diameter: float
    length: float


@dataclass(frozen=True, slots=True)
class Ball:
    frame: Frame
    diameter: float


@dataclass(frozen=True, slots=True, eq=False)
class Hull:
    """The convex solid round some points, which are in the coordinates of ``frame``."""

    frame: Frame
    points: Points


Shape = Box | Cylinder | Ball | Hull


def moved(shape: Shape, by: Frame) -> Shape:
    """The same shape after ``by`` is applied to it, for example to go from part to robot coordinates."""
    return replace(shape, frame=by @ shape.frame)


def corners(shape: Shape) -> Points:
    """Points whose convex hull is the shape. A ball gives the corners of its box."""
    if isinstance(shape, Hull):
        return shape.frame.points(shape.points)
    if isinstance(shape, Cylinder):
        turns = np.linspace(0, 2 * math.pi, 48, endpoint=False)
        ring = np.stack([np.cos(turns), np.sin(turns), np.zeros(48)], axis=1) * shape.diameter / 2
        ends = np.array([0, 0, shape.length / 2])
        return shape.frame.points(np.concatenate([ring - ends, ring + ends]))
    size = shape.size if isinstance(shape, Box) else (shape.diameter,) * 3
    signs = np.array([(x, y, z) for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)], dtype=float)
    return shape.frame.points(signs * np.array(size) / 2)


@dataclass(eq=False, kw_only=True)
class ShapePart(Part):
    """A shape as a part, for a picture of what the simulator sees. Place it at the shape's own ``frame``."""

    kind: str
    size: tuple[float, ...] = ()
    points: tuple[Vec3, ...] = ()
    default_origin: ClassVar[Origin] = Origin.REFERENCE

    @classmethod
    def of(cls, shape: Shape, color: str = "") -> ShapePart:
        if isinstance(shape, Hull):
            return cls(kind="hull", points=tuple(map(_vec, shape.points)), color=color)
        size = (shape.diameter, getattr(shape, "length", 0.0)) if not isinstance(shape, Box) else shape.size
        return cls(kind=type(shape).__name__.lower(), size=size, color=color)

    def interfaces(self) -> Mapping[str, Interface]:
        return {}

    def build(self, lod: LOD) -> Body:
        import build123d as b

        if self.kind == "box":
            x, y, z = self.size
            return b.Box(x, y, z)
        if self.kind == "cylinder":
            return b.Cylinder(self.size[0] / 2, self.size[1])
        if self.kind == "ball":
            return b.Sphere(self.size[0] / 2)
        import manifold3d

        mesh = manifold3d.Manifold.hull_points(np.array(self.points)).simplify(0.01).to_mesh64()
        at = np.asarray(mesh.vert_properties)[:, :3]
        faces = [b.Face(b.Wire.make_polygon([_vec(at[i]) for i in f])) for f in np.asarray(mesh.tri_verts)]
        return b.Solid(b.Shell(faces))


def shapes_of(part: Part, *, hollow: float = HOLLOW) -> tuple[Shape, ...]:
    """Simple solids that cover a part, in its own coordinates.

    Hollows and notches less than about twice ``hollow`` mm wide are filled in. A belt or chain is taken as
    one solid, with the space inside its loop filled.
    """
    base = part
    while isinstance(base, Mirrored):
        base = base.base
    if isinstance(base, CurvedSheet):
        sheet = made(part)  # the other hand of a sheet is a sheet too
        assert isinstance(sheet, CurvedSheet)
        return tuple(_boards(sheet))
    m = geometry.mesh(part, LOD.MECHANICAL, MESH)
    solid = _solid(m)
    if solid is None:  # the mesh has gaps, so it cannot be cut: use the shape round all of it
        return (_simplest(part, m.vertices),)
    simple = _simplest(part, m.vertices)
    if isinstance(part, LoopPart) or not isinstance(simple, Hull) or _emptiest(solid)[0] <= hollow:
        return (simple,)
    return tuple(_simplest(None, _points(piece)) for piece in _split(solid, hollow))


def filled(part: Part) -> float:
    """How far a place inside the one simple shape of a part can be from the real part, in mm, or 0."""
    solid = _solid(geometry.mesh(part, LOD.MECHANICAL, MESH))
    return _emptiest(solid)[0] if solid is not None and len(shapes_of(part)) == 1 else 0.0


def _boards(sheet: CurvedSheet) -> Iterator[Box]:
    """Flat boards along a curved sheet. The small flats that a drawing shows at its screws are left out."""
    start = 0.0
    for s in sheet.stretches:
        n = 1
        if isinstance(s, Bend):  # a board across an angle a of radius r stands r (1 - cos(a/2)) inside it
            n = math.ceil(s.angle / math.degrees(2 * math.acos(1 - SLICE / s.radius)))
        long = sheet.uses(s) / n
        for i in range(n):
            a, b = (np.array(sheet.at(start + k * long).origin) for k in (i, i + 1))
            way = sheet.at(start + (i + 0.5) * long)
            board = Frame.looking(_vec((a + b) / 2), way.z_axis, way.x_axis).shifted(z=-sheet.thickness / 2)
            yield Box(board, (float(np.linalg.norm(b - a)), sheet.width, sheet.thickness))
        start += sheet.uses(s)


def depth(part: Part, middles: Points, across: float) -> Points:
    """How deep a ball ``across`` mm wide really is in a part, for each place of its middle, in mm.

    The middles are in the part's own coordinates. Minus means that the ball does not touch it.
    """
    m = geometry.mesh(part, LOD.MECHANICAL, MESH)
    some = max(1, 500_000 // len(m.faces))  # at a time, to save memory
    a, b, c = (m.vertices[m.faces[:, i]] for i in range(3))
    groups = np.array_split(middles, math.ceil(len(middles) / some))
    return across / 2 - np.concatenate([_to_triangles(g[:, None], a, b, c) for g in groups])


def _to_triangles(points: Points, a: Points, b: Points, c: Points) -> Points:
    """From each point to the nearest of some triangles."""
    normal = np.cross(b - a, c - a)
    normal /= np.maximum(np.linalg.norm(normal, axis=1), 1e-12)[:, None]
    over = np.ones((len(points), len(a)), dtype=bool)  # the point is straight above the triangle
    nearest = np.full(len(points), math.inf)
    for p, q in ((a, b), (b, c), (c, a)):
        side, away = q - p, points - p
        over &= np.einsum("ijk,jk->ij", away, np.cross(normal, side)) >= 0
        along = np.einsum("ijk,jk->ij", away, side) / np.maximum((side**2).sum(axis=1), 1e-12)
        gap = away - np.clip(along, 0, 1)[..., None] * side
        nearest = np.minimum(nearest, np.sqrt((gap**2).sum(axis=2)).min(axis=1))
    above = np.abs(np.einsum("ijk,jk->ij", points - a, normal))
    return np.minimum(nearest, np.where(over, above, math.inf).min(axis=1))


def _solid(m: geometry.Mesh) -> Any:
    import manifold3d

    try:
        solid = manifold3d.Manifold(manifold3d.Mesh64(m.vertices, m.faces.astype(np.uint64)).merge(1e-4))
    except manifold3d.ManifoldError:
        return None
    return None if solid.is_empty() else solid


def _points(solid: Any) -> Points:
    return np.asarray(solid.hull().to_mesh64().vert_properties)[:, :3]


# One simple solid -----------------------------------------------------------------------------------------


def _simplest(part: Part | None, points: Points) -> Shape:
    """A ball, cylinder or box when the convex hull of the points is one, and otherwise that hull."""
    import manifold3d

    hull = manifold3d.Manifold.hull_points(points)
    volume, points = hull.volume(), _points(hull)
    low, high = points.min(axis=0), points.max(axis=0)
    middle, size = (low + high) / 2, high - low
    round_all = 2 * float(np.linalg.norm(points - middle, axis=1).max())
    if volume >= SAME_VOLUME * math.pi / 6 * round_all**3:
        return Ball(_at(middle), round_all)
    if volume >= 0.985 * float(np.prod(size)):
        return Box(_at(middle), _vec(size))
    for axis in _axes(part, middle):
        local = axis.inverse().points(points)
        across = 2 * float(np.hypot(local[:, 0], local[:, 1]).max())
        bottom, top = float(local[:, 2].min()), float(local[:, 2].max())
        if volume >= SAME_VOLUME * math.pi / 4 * across**2 * (top - bottom):
            return Cylinder(axis.shifted(z=(bottom + top) / 2), across, top - bottom)
    return Hull(Frame.identity(), points)


def _at(point: Points) -> Frame:
    return Frame.at(*map(float, point))


def _vec(values: Points) -> Vec3:
    x, y, z = map(float, values)
    return x, y, z


def _axes(part: Part | None, middle: Points) -> Iterator[Frame]:
    """Lines that a round part might be round about: its own shafts and bores, then X, Y and Z."""
    if part is not None:
        yield from (i.frame for i in part.interfaces().values() if i.is_axial)
    for way in ("+Z", "+X", "+Y"):
        yield Frame.looking(_vec(middle), way)


# Several convex pieces ------------------------------------------------------------------------------------


def _emptiest(solid: Any) -> tuple[float, Points]:
    """How far the convex hull strays from the real surface, in mm, and the hull point where it does."""
    from scipy.spatial import KDTree

    x0, y0, z0, x1, y1, z1 = solid.bounding_box()
    step = max(3.0, max(x1 - x0, y1 - y0, z1 - z0) / 60)
    outside = np.asarray(solid.hull().refine_to_length(2 * step).to_mesh64().vert_properties)[:, :3]
    surface = np.asarray(solid.refine_to_length(step).to_mesh64().vert_properties)[:, :3]
    away, _ = KDTree(surface).query(outside)
    worst = int(np.argmax(away))
    return max(0.0, float(away[worst]) - step / 2), outside[worst]


def _split(solid: Any, hollow: float) -> list[Any]:
    """Cut a solid along the planes of its own faces until each piece is nearly convex."""
    done, todo = [], [solid]
    while todo:
        piece = todo.pop()
        empty, where = _emptiest(piece)
        halves = None if empty <= hollow or len(done) + len(todo) >= MOST_PIECES else _cut(piece, where)
        if halves is None:
            done.append(piece)
        else:
            todo.extend(halves)
    return done


def _cut(solid: Any, where: Points) -> tuple[Any, Any] | None:
    """The cut that leaves the least empty space inside the hulls of the two halves."""
    before, best, found = solid.hull().volume(), 0.0, None
    for normal, offset in _planes(solid, where):
        halves = solid.split_by_plane(normal, offset)
        if any(h.is_empty() or h.volume() < 1e-3 * solid.volume() for h in halves):
            continue
        saved = before - sum(h.hull().volume() for h in halves)
        if saved > best + 1e-6 * before:
            best, found = saved, halves
    return found if best > 1e-3 * before else None


def _planes(solid: Any, where: Points) -> Iterator[tuple[Vec3, float]]:
    """The planes of the largest faces that cut through the part, then three through the emptiest place."""
    m = solid.to_mesh64()
    points, faces = np.asarray(m.vert_properties)[:, :3], np.asarray(m.tri_verts).astype(np.int64)
    a, b, c = (points[faces[:, i]] for i in range(3))
    cross = np.cross(b - a, c - a)
    area = np.linalg.norm(cross, axis=1)
    keep = area > 1e-9
    normal = cross[keep] / area[keep, None]
    offset = np.einsum("ij,ij->i", normal, a[keep])
    keys, group = np.unique(np.round(np.column_stack([normal, offset / 20]), 2), axis=0, return_inverse=True)
    total = np.bincount(group.ravel(), weights=area[keep], minlength=len(keys))
    for k in np.argsort(-total)[:40]:
        i = int(np.flatnonzero(group.ravel() == k)[0])
        along = points @ normal[i]
        if along.max() - offset[i] > 1 and offset[i] - along.min() > 1:
            yield _vec(normal[i]), float(offset[i])
    for i in range(3):
        yield _vec(np.eye(3)[i]), float(where[i])
