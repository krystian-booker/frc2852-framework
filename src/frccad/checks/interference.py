"""Finding parts that occupy the same space.

Three stages, each cheaper than the next and each passing on only what it cannot settle:

1. **Envelope**: world bounding boxes that do not overlap cannot collide.
2. **Mesh**: triangle meshes are intersected. Two parts that merely touch give a sliver no thicker than
   the mesh error, because a faceted shaft never matches a faceted bore. Such slivers are contact. A long
   round fit has many of them, so any thicker place among them is looked for and judged on its own.
3. **Confirm**: anything thicker is measured on the true solids. If those report no overlap, a much finer
   mesh decides, because the kernel's boolean can return zero for solids that really do intersect (seen on
   threaded screws in vendor CAD). A zero from the kernel never clears a pair on its own.

Parts meant to overlap say so on their join: ``contact="press"`` for a press fit, ``"thread"`` for a screw
in a tapped hole, ``"mesh"`` for gear teeth, ``"compress"`` for a soft wheel. Those overlaps are listed
but are not errors.
"""

from __future__ import annotations

from collections.abc import Iterable, Iterator, Mapping, Sequence
from dataclasses import dataclass
from typing import Any

import numpy as np
from numpy.typing import NDArray

from frccad.core import geometry
from frccad.core.assembly import Assembly, Placed
from frccad.core.part import LOD

MESH_TOLERANCE = 0.05  # mm between a mesh and the true surface
CONTACT_DEPTH = 0.03  # mm: a thinner mesh overlap is two faces touching; thicker ones are confirmed
FINE_TOLERANCE = 0.01  # mm: the mesh used to confirm; a seated shaft then overlaps by about 0.002
CONFIRMED_DEPTH = 0.02  # mm: a thinner confirmed overlap is rounding, not material
LUMP = 3.0  # times the mesh tolerance: a place this thick cannot be a sliver between two facets
INTENDED = frozenset({"press", "thread", "mesh", "compress"})


@dataclass(frozen=True, slots=True)
class Overlap:
    """Two parts sharing space. ``depth`` is the mean thickness of the shared volume, or of its thick part
    when the rest is only the sliver of a round fit."""

    a: str
    b: str
    volume: float  # mm^3
    depth: float  # mm
    at: tuple[float, float, float]
    exact: bool
    intended: str = ""  # the declared reason, when there is one


class UncheckedPairError(RuntimeError):
    """Two parts could not be compared, because a mesh has gaps and the exact solids gave no answer."""

    def __init__(self, a: str, b: str) -> None:
        super().__init__(f"could not tell whether {a} and {b} overlap: a mesh is not watertight")


def intended_contacts(assembly: Assembly) -> dict[frozenset[str], str]:
    """Pairs of part paths whose join declares that they overlap on purpose."""
    out: dict[frozenset[str], str] = {}
    for prefix, join in assembly.all_joins():
        if join.contact in INTENDED:
            ends = [_leaf(prefix, ref) for ref in (join.moving, join.fixed)]
            out[frozenset(ends)] = join.contact
    return out


def _leaf(prefix: str, ref: Any) -> str:
    """The path of the real part behind an interface, following exposed interfaces downwards."""
    path = prefix + ref.node.name
    while isinstance(ref.node.item, Assembly):
        ref = ref.node.item.exposed[ref.name]
        path += "/" + ref.node.name
    return path


class Scene:
    """Meshes and boxes for one set of parts, reused across poses."""

    def __init__(self, tolerance: float = MESH_TOLERANCE) -> None:
        self.tolerance = tolerance
        self._solids: dict[str, Any] = {}

    def mesh(self, placed: Placed) -> geometry.Mesh:
        return geometry.mesh(placed.part, LOD.MECHANICAL, self.tolerance)

    def boxes(self, parts: Sequence[Placed]) -> NDArray[np.float64]:
        """World bounds as rows of (min x, y, z, max x, y, z), from the actual vertices."""
        out = np.empty((len(parts), 6))
        for i, p in enumerate(parts):
            v = p.frame.points(self.mesh(p).vertices)
            out[i, :3], out[i, 3:] = v.min(axis=0), v.max(axis=0)
        return out

    def _manifold(self, placed: Placed) -> Any:
        """A watertight solid from the mesh, or None when the mesh is not closed."""
        key = placed.part.key
        if key not in self._solids:
            import manifold3d

            m = self.mesh(placed)
            # The kernel meshes each face separately; merge() returns a copy with the seams joined.
            data = manifold3d.Mesh64(m.vertices, m.faces.astype(np.uint64)).merge(1e-4)
            try:
                self._solids[key] = manifold3d.Manifold(data)
            except manifold3d.ManifoldError:
                self._solids[key] = None  # not watertight, so the exact check decides
        solid = self._solids[key]
        return None if solid is None else solid.transform(placed.frame.matrix[:3, :])

    def overlap(self, a: Placed, b: Placed) -> tuple[float, float, tuple[float, float, float]] | None:
        """(volume, mean depth, centre) of the mesh overlap; None when a mesh is unusable."""
        first, second = self._manifold(a), self._manifold(b)
        if first is None or second is None:
            return None
        both = first ^ second
        volume, area = both.volume(), both.surface_area()
        if volume <= 0 or area <= 0:
            return 0.0, 0.0, (0.0, 0.0, 0.0)
        depth = 2 * volume / area
        if depth < CONTACT_DEPTH and (lump := thick_part(both, LUMP * self.tolerance)) is not None:
            both, depth = lump, 2 * lump.volume() / lump.surface_area()
        x0, y0, z0, x1, y1, z1 = both.bounding_box()
        return volume, depth, ((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2)


def thick_part(solid: Any, width: float) -> Any:
    """The largest place where a mesh solid is more than ``width`` thick in every direction, or None.

    Only points whose neighbours half a width away along X, Y and Z are all inside survive, so a sheet or
    shell thinner than ``width / 1.74`` leaves nothing, whichever way it faces.
    """
    import manifold3d

    h = width / 2
    steps = [(h, 0, 0), (-h, 0, 0), (0, h, 0), (0, -h, 0), (0, 0, h), (0, 0, -h)]
    core = manifold3d.Manifold.batch_boolean([solid.translate(s) for s in steps], manifold3d.OpType.Intersect)
    if core.volume() <= 1e-6:
        return None
    x0, y0, z0, x1, y1, z1 = max(core.decompose(), key=lambda m: m.volume()).bounding_box()
    around = manifold3d.Manifold.cube((x1 - x0 + width, y1 - y0 + width, z1 - z0 + width))
    return solid ^ around.translate((x0 - h, y0 - h, z0 - h))


def near_pairs(boxes: NDArray[np.float64], margin: float = 0.0) -> Iterator[tuple[int, int]]:
    """Index pairs whose boxes overlap, by sweeping along X. ``margin`` also catches near misses."""
    order = np.argsort(boxes[:, 0])
    low, high = boxes[order, :3] - margin, boxes[order, 3:]
    for i in range(len(order)):
        stop = int(np.searchsorted(low[:, 0], high[i, 0], side="right"))
        j = np.arange(i + 1, stop)
        if j.size:
            hit = np.all((low[j, 1:] <= high[i, 1:]) & (low[i, 1:] <= high[j, 1:]), axis=1)
            for k in j[hit]:
                a, b = int(order[i]), int(order[k])
                yield (a, b) if a < b else (b, a)


def exact_overlap(a: Placed, b: Placed) -> tuple[float, float, tuple[float, float, float]]:
    """(volume, mean depth, centre) of the overlap between the true solids. The deepest piece decides."""
    first = a.part.shape().moved(a.frame.to_location())
    second = b.part.shape().moved(b.frame.to_location())
    common = first & second
    solids = common.solids() if common is not None else []
    volume = sum(s.volume for s in solids)
    if volume <= 0:
        return 0.0, 0.0, (0.0, 0.0, 0.0)
    deepest = max(solids, key=lambda s: s.volume / s.area)
    c = deepest.center()
    return volume, 2 * deepest.volume / deepest.area, (c.X, c.Y, c.Z)


def find_overlaps(
    parts: Sequence[Placed],
    *,
    scene: Scene | None = None,
    intended: Mapping[frozenset[str], str] | None = None,
    pairs: Iterable[tuple[int, int]] | None = None,
    exact: bool = True,
) -> list[Overlap]:
    """Every pair of parts that shares real volume, deepest first.

    ``pairs`` limits the search to given index pairs. ``exact=False`` stops after the mesh stage, for
    quick looks; results then have ``exact=False``.
    """
    scene = scene or Scene()
    reasons = intended or {}
    out: list[Overlap] = []
    for i, j in near_pairs(scene.boxes(parts)) if pairs is None else pairs:
        a, b = parts[i], parts[j]
        reason = reasons.get(frozenset((a.path, b.path)), "")
        meshed = scene.overlap(a, b)
        if meshed is not None and meshed[1] < CONTACT_DEPTH:
            continue
        if meshed is not None and (reason or not exact):
            out.append(Overlap(a.path, b.path, *meshed, False, reason))
            continue
        solid = exact_overlap(a, b)
        if solid[1] >= CONFIRMED_DEPTH:
            out.append(Overlap(a.path, b.path, *solid, True, reason))
            continue
        fine = Scene(FINE_TOLERANCE).overlap(a, b)
        if fine is None:
            raise UncheckedPairError(a.path, b.path)
        if fine[1] >= CONFIRMED_DEPTH:
            out.append(Overlap(a.path, b.path, *fine, False, reason))
    return sorted(out, key=lambda o: -o.depth)


def motion_overlaps(
    assembly: Assembly, poses: Mapping[str, Mapping[str, float]], *, exact: bool = True
) -> dict[str, list[Overlap]]:
    """Overlaps at each pose. Pairs that never move relative to each other are checked only once.

    Poses are samples. A thin part can pass through another between two of them, so use steps small enough
    that nothing moves further than its own thickness.
    """
    scene, reasons = Scene(), intended_contacts(assembly)
    out: dict[str, list[Overlap]] = {}
    for n, (name, pose) in enumerate(poses.items()):
        parts = assembly.parts(pose)
        pairs = [
            (i, j)
            for i, j in near_pairs(scene.boxes(parts))
            if n == 0 or parts[i].moves_with != parts[j].moves_with
        ]
        out[name] = find_overlaps(parts, scene=scene, intended=reasons, pairs=pairs, exact=exact)
    return out


def sweep(
    assembly: Assembly, joint: str, steps: int = 13, start: str | None = None
) -> dict[str, dict[str, float]]:
    """Evenly spaced poses that move one joint through its whole range."""
    j = assembly.joints()[joint]
    base = {k: v for k, v in assembly.pose(start).items() if assembly.joints()[k].follows is None}
    values = np.linspace(j.lower, j.upper, max(steps, 2))
    return {f"{joint}={v:.1f}": assembly.pose({**base, joint: float(v)}) for v in values}
