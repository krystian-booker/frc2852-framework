"""Checks on the shapes themselves: sound solids, no parts sharing space, no part added twice.

The other geometry checks (joins, motion, whole robot) build on :class:`Model`, which holds one design at
every pose and remembers each answer, so the same two parts in the same relation are only measured once::

    from frccad.checks.suite import summary, validate

    print(summary(validate(robot, only=["geometry"])))
"""

from __future__ import annotations

import math
from collections import defaultdict
from collections.abc import Iterator, Mapping
from dataclasses import dataclass, replace
from functools import cached_property
from itertools import product
from typing import Any
from weakref import WeakKeyDictionary

import numpy as np
from numpy.typing import NDArray

from frccad.catalog.registry import catalog
from frccad.checks.context import Context
from frccad.checks.findings import Finding, Method, check, error, info, unresolved, warning
from frccad.checks.interference import (
    LUMP,
    MESH_TOLERANCE,
    Overlap,
    Scene,
    UncheckedPairError,
    find_overlaps,
    intended_contacts,
    near_pairs,
    thick_part,
)
from frccad.core import geometry
from frccad.core.assembly import Assembly, Node, Placed, Ref
from frccad.core.frames import Frame
from frccad.core.interfaces import Bore, Interface, Profile, Shaft
from frccad.core.part import LOD, Origin, Part
from frccad.values import MissingDataError

TOUCH = 2 * MESH_TOLERANCE  # mm: closer than this, two meshes cannot be told from touching

# How deep a *declared* overlap may be, in mm, before the declaration stops explaining it. Estimated: a
# press fit is hundredths of a millimetre, the coarsest allowed thread (3/8-16) is about 1 mm deep, and
# gear teeth and soft wheels go deeper. The limits only have to separate a real fit from a crash.
DEEPEST_INTENDED = {"press": 0.25, "thread": 1.2, "mesh": 4.0, "compress": 25.0}
SHEET = 1.75  # times that depth: a place this thick in every direction is not part of an even layer

ON_AXIS = 1.5  # mm: a shaft this close to a bore's centre line is meant to run in it
SAME_AXIS = 0.05  # mm: joins in CAD are exact, so anything above rounding error is another line
SOCKETS = frozenset({"motor", "gearbox", "gear_stage"})  # catalog categories with bores that turn inside


@dataclass(frozen=True, slots=True)
class End:
    """One side of a join, followed down to the real part behind it."""

    path: str
    part: Part
    frame: Frame  # the interface in the part's own coordinates
    interface: Interface


def end_of(prefix: str, ref: Ref) -> End:
    """The part behind an interface. Exposed interfaces are followed into the subassembly."""
    path, local = prefix + ref.node.name, ref.local
    while isinstance(ref.node.item, Assembly):
        inner = ref.node.item.exposed[ref.name]
        path, local, ref = f"{path}/{inner.node.name}", inner.local @ local, inner
    return End(path, ref.node.item, ref.interface.frame @ local, ref.interface)


RETAINED = "retained"  # the tag, alone or with what holds the part: "retained: glued"


@dataclass(frozen=True, slots=True)
class Kept:
    """What a ``retained`` tag says: something that is not drawn holds this part to what it was put on.

    It says nothing about any other part, whether that is fastened to this one or stands beside it.
    """

    path: str
    on: str | None  # None when the part was placed by numbers, so nobody can tell what holds it
    by: str  # empty when the tag says only that something does
    turns: bool = False  # it moves on a joint there


def kept_by_tags(assembly: Assembly) -> list[Kept]:
    """Every ``retained`` tag. On a subassembly it speaks for the part by which that was put on something."""
    joins = [(end_of(prefix, j.moving).path, end_of(prefix, j.fixed).path, prefix, j)
             for prefix, j in assembly.all_joins()]  # fmt: skip
    joins.sort(key=lambda j: (not j[3].places, -j[2].count("/")))  # what placed a part comes before claims
    out = []
    for path, node in _nodes(assembly):
        said = [tag.partition(":")[2].strip() for tag in node.tags if tag.partition(":")[0] == RETAINED]
        if not said:
            continue
        whole = isinstance(node.item, Assembly)
        mine = (j for j in joins if (j[2] + j[3].moving.node.name if whole else j[0]) == path)
        moving, on, _, join = next(mine, (path, None, "", None))
        out.append(Kept(moving, on, max(said, key=len), join is not None and join.joint is not None))
    return out


def _nodes(assembly: Assembly, prefix: str = "") -> Iterator[tuple[str, Node]]:
    for node in assembly.nodes.values():
        yield prefix + node.name, node
        if isinstance(node.item, Assembly):
            yield from _nodes(node.item, f"{prefix}{node.name}/")


def category_of(part: Part) -> str:
    """The catalog category of a bought part, or empty."""
    found = catalog().get(part.catalog_id or "")
    return "" if found is None else found.category


def is_bearing(part: Part) -> bool:
    """A bearing or bushing: the catalog says so, or it has a round ``seat`` round a ``bore``."""
    if category_of(part) == "bearing":
        return True
    ends = part.interfaces()
    return all(n in ends and isinstance(ends[n].spec, kind) for n, kind in (("seat", Shaft), ("bore", Bore)))


def engagement(shaft_at: Frame, shaft: Shaft, bore_at: Frame, bore: Bore) -> float:
    """Length of a shaft that lies inside a bore on the same line, in mm. Zero when they are apart."""
    local = shaft_at.inverse() @ bore_at
    start = local.origin[2]
    low, high = sorted((start, start + math.copysign(bore.length, local.z_axis[2])))
    return max(0.0, min(shaft.length, high) - max(0.0, low))


@dataclass(frozen=True, slots=True)
class Profiled:
    """The hex, splined and keyed bores and shafts of one part."""

    bores: list[tuple[Frame, Bore]]
    shafts: list[tuple[Frame, Shaft]]
    turning: bool  # whether the bores turn inside the part


@dataclass(frozen=True, slots=True)
class Spin:
    """A shaft in a bore that turns with it: a bearing's inner race, or the socket of a gearbox or motor."""

    axis: Frame  # the bore, in world coordinates
    turn: float  # degrees from the bore's X axis to the shaft's
    who: int  # which of the two parts is round outside the fit, so that turning it changes nothing: 0 or 1
    centred: bool
    hexagonal: bool


def parts_at(assembly: Assembly, pose: Mapping[str, float]) -> list[Placed]:
    """Every part at a full pose. Joints that follow another are left out, because they set themselves."""
    joints = assembly.joints()
    return assembly.parts({k: v for k, v in pose.items() if joints[k].follows is None})


class _Scene(Scene):
    """A scene that looks parts up by identity, which is much faster than hashing their parameters."""

    def __init__(self, model: Model) -> None:
        super().__init__()
        self.model = model

    def mesh(self, placed: Placed) -> geometry.Mesh:
        return self.model.mesh(placed.part)

    def _manifold(self, placed: Placed) -> Any:
        solid = self.model.solid(placed.part)
        return None if solid is None else solid.transform(placed.frame.matrix[:3, :])


class Model:
    """One design at every pose, with each mesh and each comparison kept for reuse.

    Parts whose geometry cannot be built are left out and listed in :attr:`broken`, so one bad part does
    not hide problems elsewhere.
    """

    def __init__(self, context: Context) -> None:
        self.assembly = context.assembly
        self.poses = context.poses
        self.scene = _Scene(self)
        self.broken: dict[str, tuple[Placed, Exception]] = {}  # by part key
        self._keys: dict[int, str] = {}
        self._meshes: dict[str, geometry.Mesh] = {}
        self._solids: dict[str, Any] = {}
        self._outlines: dict[str, NDArray[np.float64]] = {}
        self._placed: dict[str, list[Placed]] = {}
        self._bodies: dict[str, Any] = {}
        self._overlaps: dict[Any, Any] = {}
        self._touching: dict[Any, bool] = {}
        self._profiles: dict[str, Profiled] = {}
        self.distinct: dict[str, Placed] = {}
        for p in context.parts:
            self.distinct.setdefault(self.key(p.part), p)
        for key, p in self.distinct.items():
            try:
                self._meshes[key] = geometry.mesh(p.part, LOD.MECHANICAL, MESH_TOLERANCE)
            except Exception as problem:  # reported by geometry.solids, with the reason
                self.broken[key] = (p, problem)

    def key(self, part: Part) -> str:
        """The part's key, hashed once. Parts must not change while a report is being made."""
        if id(part) not in self._keys:
            self._keys[id(part)] = part.key
        return self._keys[id(part)]

    def usable(self, part: Part) -> bool:
        return self.key(part) not in self.broken

    def at(self, pose: str) -> list[Placed]:
        """Every part that has geometry, at a named pose."""
        if pose not in self._placed:
            self._placed[pose] = [p for p in parts_at(self.assembly, self.poses[pose]) if self.usable(p.part)]
        return self._placed[pose]

    def mesh(self, part: Part) -> geometry.Mesh:
        return self._meshes[self.key(part)]

    def solid(self, part: Part) -> Any:
        """The part as a Manifold solid in its own coordinates, or None when its mesh has gaps."""
        key = self.key(part)
        if key not in self._solids:
            import manifold3d

            m = self._meshes[key]
            data = manifold3d.Mesh64(m.vertices, m.faces.astype(np.uint64)).merge(1e-4)
            try:
                self._solids[key] = manifold3d.Manifold(data)
            except manifold3d.ManifoldError:
                self._solids[key] = None
        return self._solids[key]

    def outline(self, part: Part) -> NDArray[np.float64]:
        """The corners of the part's convex hull. Bounds and reach measured on them are exact."""
        key = self.key(part)
        if key not in self._outlines:
            from scipy.spatial import ConvexHull, QhullError

            points = self._meshes[key].vertices
            try:
                self._outlines[key] = points[ConvexHull(points).vertices]
            except QhullError:  # flat or nearly flat
                self._outlines[key] = np.unique(points, axis=0)
        return self._outlines[key]

    def boxes(self, parts: list[Placed]) -> NDArray[np.float64]:
        """World bounds, one row (min x, y, z, max x, y, z) for each part."""
        out = np.empty((len(parts), 6))
        for i, p in enumerate(parts):
            v = p.frame.points(self.outline(p.part))
            out[i, :3], out[i, 3:] = v.min(axis=0), v.max(axis=0)
        return out

    def _profiled(self, part: Part) -> Profiled:
        """A part's bores and shafts that are not round. Round ones need no turning to suit each other."""
        key = self.key(part)
        if key not in self._profiles:
            try:
                specs = [(i.frame, i.spec) for i in part.interfaces().values()]
                turning = is_bearing(part) or category_of(part) in SOCKETS
            except MissingDataError:  # the power checks report a part whose bore is not known
                specs, turning = [], False
            self._profiles[key] = Profiled(
                [(f, s) for f, s in specs if isinstance(s, Bore) and s.profile != Profile.ROUND],
                [(f, s) for f, s in specs if isinstance(s, Shaft) and s.profile != Profile.ROUND],
                turning,
            )
        return self._profiles[key]

    def spin(self, a: Placed, b: Placed) -> Spin | None:
        """How one of two parts turns with the other in it, or None when neither can."""
        return self._spin(a, b, self._live_shafts)

    def interlocked(self, a: Placed, b: Placed) -> bool:
        """Whether one part's hex or splined shaft is in the other's bore, so that they turn as one."""
        return self._spin(a, b, frozenset((a.path, b.path))) is not None

    @cached_property
    def _live_shafts(self) -> frozenset[str]:
        """Shafts that turn with what is on them, in a design that gives the joint to that and not the shaft.

        A bearing or socket must let the shaft turn. Everything on it must move as one and suit one angle of
        the shaft, because a hex or splined shaft locks it all together.
        """
        parts, free, on = self.at("home"), set(), defaultdict(set)
        for i, j in near_pairs(self.boxes(parts)):
            pair = parts[i], parts[j]
            for shaft, other in (pair, pair[::-1]):
                if not self._profiled(shaft.part).shafts:
                    continue
                if self._spin(shaft, other, frozenset()):
                    if shaft.moves_with == other.moves_with:
                        free.add(shaft.path)
                elif spin := self._spin(shaft, other, frozenset((shaft.path,))):
                    angle = round(spin.turn % 60) % 60 if spin.hexagonal else 0
                    on[shaft.path].add((other.moves_with, angle, other.moves_with == shaft.moves_with))
        return frozenset(s for s in free if len(on[s]) == 1 and not next(iter(on[s]))[2])

    def _spin(self, a: Placed, b: Placed, live: frozenset[str]) -> Spin | None:
        for n, (outer, inner) in enumerate(((a, b), (b, a))):
            holder = self._profiled(outer.part)
            if not holder.bores or not (holder.turning or inner.path in live):
                continue
            for (local, bore), (start, shaft) in product(holder.bores, self._profiled(inner.part).shafts):
                axis, own = outer.frame @ local, inner.frame @ start
                off, tilt = axis.axis_offset(own)
                if off > ON_AXIS or tilt > 2 or engagement(own, shaft, axis, bore) <= 0:
                    continue
                who = n
                if not (holder.turning and is_bearing(outer.part)):
                    # The rest of this part is not round, so only a shaft with nothing on it may turn.
                    points = own.inverse().points(inner.frame.points(self.outline(inner.part)))
                    if np.hypot(points[:, 0], points[:, 1]).max() > shaft.size / 3**0.5 + 0.1:
                        continue
                    who = 1 - n
                x, y, _ = axis.inverse().direction(own.x_axis)
                turn = float(np.degrees(np.arctan2(y, x)))
                hexagonal = bore.profile in (Profile.HEX, Profile.ROUNDED_HEX)
                return Spin(axis, turn if who == n else -turn, who, off <= SAME_AXIS, hexagonal)
        return None

    def _lined_up(self, a: Placed, b: Placed) -> tuple[Placed, Placed]:
        """The two parts with a turning bore brought round to suit the shaft in it."""
        spin = self.spin(a, b)
        if spin is None:
            return a, b
        about = spin.axis.turned(spin.turn) @ spin.axis.inverse()
        pair = [a, b]
        pair[spin.who] = replace(pair[spin.who], frame=about @ pair[spin.who].frame)
        return pair[0], pair[1]

    def _relation(self, a: Placed, b: Placed) -> tuple[Any, ...]:
        """The same for any two parts of the same kinds in the same relative position."""
        return self.key(a.part), self.key(b.part), (a.frame.inverse() @ b.frame).rounded(4)

    def overlap(self, a: Placed, b: Placed, reason: str = "", exact: bool = True) -> Overlap | None:
        """The space two parts share, or None. Raises ``UncheckedPairError`` when it cannot be told.

        ``depth`` of a declared overlap is that of its thickest place when it is no even layer: a key that
        runs into the wall beside a press fit, for example.
        """
        a, b = self._lined_up(a, b)
        key = (*self._relation(a, b), reason, exact)
        if key not in self._overlaps:
            pair = [replace(a, path="a"), replace(b, path="b")]
            told: dict[frozenset[str], str] = {frozenset(("a", "b")): reason} if reason else {}
            try:
                found = find_overlaps(pair, scene=self.scene, intended=told, pairs=[(0, 1)], exact=exact)
                hit = found[0] if found else None
                if hit and exact and not reason and not hit.exact and hit.depth < TOUCH:
                    hit = None  # facets of two round faces of one size, which the exact solids do not confirm
                if (
                    hit
                    and reason
                    and (lump := self._lump(pair[0], pair[1], SHEET * DEEPEST_INTENDED[reason]))
                ):
                    hit = replace(hit, depth=max(hit.depth, lump))
                self._overlaps[key] = hit and replace(hit, at=a.frame.inverse().point(hit.at))
            except UncheckedPairError as problem:
                self._overlaps[key] = problem
        stored = self._overlaps[key]
        if isinstance(stored, UncheckedPairError):
            raise UncheckedPairError(a.path, b.path)
        return stored and replace(stored, a=a.path, b=b.path, at=a.frame.point(stored.at), intended=reason)

    def _lump(self, a: Placed, b: Placed, width: float) -> float:
        """The mean depth of the largest place where two parts overlap by more than ``width`` all round."""
        first, second = self.scene._manifold(a), self.scene._manifold(b)
        lump = None if first is None or second is None else thick_part(first ^ second, width)
        return 0.0 if lump is None else 2 * lump.volume() / lump.surface_area()

    def shared_region(self, a: Placed, b: Placed) -> tuple[float, float, float] | None:
        """The size in X, Y and Z of the space two parts share, which shows how far one has to move."""
        a, b = self._lined_up(a, b)
        first, second = self.scene._manifold(a), self.scene._manifold(b)
        if first is None or second is None:
            return None
        x0, y0, z0, x1, y1, z1 = (first ^ second).bounding_box()
        return (x1 - x0, y1 - y0, z1 - z0) if x1 > x0 else None

    def touching(self, a: Placed, b: Placed, within: float = TOUCH) -> bool:
        """Whether the real surfaces come within ``within`` mm of each other."""
        key = (*self._relation(a, b), round(within, 4))
        if key not in self._touching:
            import fcl

            pair = self.collider(a), self.collider(b)
            hit = fcl.collide(*pair, fcl.CollisionRequest(), fcl.CollisionResult()) > 0
            if not hit:
                first, second = self.scene._manifold(a), self.scene._manifold(b)
                if first is None or second is None:
                    hit = self.distance(a, b) <= within
                else:
                    hit = first.min_gap(second, within * 1.01) <= within
            self._touching[key] = hit
        return self._touching[key]

    def collider(self, p: Placed) -> Any:
        import fcl

        key = self.key(p.part)
        if key not in self._bodies:
            m = self._meshes[key]
            self._bodies[key] = mesh_tree(m.vertices, m.faces)
        return fcl.CollisionObject(
            self._bodies[key], fcl.Transform(p.frame.matrix[:3, :3], p.frame.matrix[:3, 3])
        )

    def distance(self, a: Placed, b: Placed) -> float:
        """The gap between two surfaces, in mm. Zero when they cross."""
        import fcl

        gap = fcl.distance(
            self.collider(a), self.collider(b), fcl.DistanceRequest(False), fcl.DistanceResult()
        )
        return max(0.0, float(gap))

    def twins(self, parts: list[Placed]) -> list[tuple[Placed, Placed]]:
        """Pairs that are the same part in the same place."""
        from scipy.spatial import KDTree

        groups: dict[str, list[Placed]] = defaultdict(list)
        for p in parts:
            groups[self.key(p.part)].append(p)
        out = []
        for key, same in groups.items():
            if len(same) < 2:
                continue
            solid, m = self.solid(same[0].part), self._meshes[key]
            middle = (m.vertices.min(axis=0) + m.vertices.max(axis=0)) / 2
            tree = KDTree(np.array([p.frame.point(middle.tolist()) for p in same]))
            for i, j in sorted(tree.query_pairs(0.5)):
                if solid is None:
                    alike = same[i].frame.is_close(same[j].frame, 0.01, 0.01)
                else:
                    shared = self.scene.overlap(same[i], same[j])
                    alike = shared is not None and shared[0] > 0.95 * solid.volume()
                if alike:
                    out.append((same[i], same[j]))
        return out


def mesh_tree(vertices: NDArray[np.float64], faces: NDArray[Any]) -> Any:
    """A mesh in the form that FCL searches quickly."""
    import fcl

    tree = fcl.BVHModel()
    tree.beginModel(len(faces), len(vertices))
    tree.addSubModel(vertices, faces.astype(np.int64))
    tree.endModel()
    return tree


_models: WeakKeyDictionary[Context, Model] = WeakKeyDictionary()


def model_of(context: Context) -> Model:
    """The one :class:`Model` for this run, shared by every check."""
    if context not in _models:
        _models[context] = Model(context)
    return _models[context]


def counted(n: int, what: str) -> str:
    """``1 part`` or ``1,200 parts``."""
    return f"{n:,} {what}{'' if n == 1 else 's'}"


def listed(paths: list[str], most: int = 4) -> str:
    """``a, b, c and 7 more``."""
    if len(paths) <= most:
        return ", ".join(paths)
    return f"{', '.join(paths[:most])} and {len(paths) - most} more"


@check(
    "geometry.solids",
    "Every part has a sound solid",
    Method.MESH,
    assumes=["a part the team makes is one piece"],
    limits=[
        "does not check that a shape matches the real part, only that it is a closed solid",
        "thin walls and small gaps inside one part are not measured",
    ],
)
def solids(ctx: Context) -> Iterator[Finding]:
    model = model_of(ctx)
    users: dict[str, list[str]] = defaultdict(list)
    for p in ctx.parts:
        users[model.key(p.part)].append(p.path)
    for key, first in ctx.examine(model.distinct.items()):
        name, paths = f"{first.path} ({first.part.description})", users[key]
        if key in model.broken:
            reason = model.broken[key][1]
            if isinstance(reason, MissingDataError):
                yield unresolved(
                    f"{name} has no shape, because {reason}. No geometry check could look at it",
                    *paths,
                    fix="add the value to the catalog, with its source",
                )
            else:
                yield error(
                    f"{name} cannot be built: {type(reason).__name__}: {reason}",
                    *paths,
                    fix="correct the part's dimensions; no other geometry check could look at it",
                )
            continue
        solid = model.solid(first.part)
        if solid is None:
            yield unresolved(
                f"the mesh of {name} has gaps, so checks of holes and motion may miss it",
                *paths,
                fix="simplify the shape, or report the part that builds it",
            )
        elif first.part.origin in (Origin.MADE, Origin.PRINTED):
            pieces = [s.volume() for s in solid.decompose() if s.volume() > 0]
            if len(pieces) > 1:
                yield error(
                    f"{name} falls into {len(pieces)} separate pieces",
                    *paths,
                    fix="move or shrink the hole or cut that goes right through it",
                    measured=len(pieces),
                    limit=1,
                    data={"volumes_mm3": sorted(pieces, reverse=True)},
                )


@check(
    "geometry.duplicates",
    "No part was added twice in one place",
    Method.MESH,
    limits=["finds only copies of the same part; two different parts in one place are an interference"],
)
def duplicates(ctx: Context) -> Iterator[Finding]:
    model = model_of(ctx)
    parts = [p for p in ctx.examine(ctx.parts) if model.usable(p.part)]
    for a, b in model.twins(parts):
        yield error(
            f"{a.path} and {b.path} are the same part ({a.part.description}) in the same place",
            a.path,
            b.path,
            fix="delete one, or join it to the place it was meant for",
            at=a.frame.origin,
        )


@check(
    "geometry.interference",
    "Parts do not share space, at any named pose",
    Method.EXACT,
    assumes=[
        "an overlap thinner than about 0.02 mm is contact, not a collision",
        "overlaps declared on a join (press, thread, mesh, compress) are intended while they stay shallow",
    ],
    limits=[
        "looks only at home and the named poses; the motion checks look between them",
        "simplified parts can hide a clash with detail that they leave out",
        f"where the exact solids give no answer, an overlap under {TOUCH:g} mm deep counts as contact",
        f"where one part also fits in the other, a clash under {LUMP * MESH_TOLERANCE:g} mm thick is missed",
        "clashes with reference parts, such as game pieces, are listed but not judged",
        "a belt or chain that cuts through its own wheel is judged by power.belt-path, not here",
    ],
)
def interference(ctx: Context) -> Iterator[Finding]:
    model, intended = model_of(ctx), intended_contacts(ctx.assembly)
    if len(model.at("home")) < 2:
        return
    for _ in ctx.examine(model.at("home")):
        pass
    same_place = {frozenset((a.path, b.path)) for a, b in model.twins(model.at("home"))}
    worst: dict[frozenset[str], tuple[Overlap, str, Placed, Placed]] = {}
    seen_at: dict[frozenset[str], list[str]] = defaultdict(list)
    unknown: dict[frozenset[str], str] = {}
    for n, pose in enumerate(model.poses):
        parts = model.at(pose)
        for i, j in near_pairs(model.boxes(parts)):
            a, b = parts[i], parts[j]
            pair = frozenset((a.path, b.path))
            if (n and a.moves_with == b.moves_with) or pair in same_place:
                continue
            try:
                hit = model.overlap(a, b, intended.get(pair, ""))
            except UncheckedPairError as problem:
                unknown[pair] = str(problem)
                continue
            if hit is None:
                continue
            seen_at[pair].append(pose)
            if pair not in worst or hit.depth > worst[pair][0].depth:
                worst[pair] = (hit, pose, a, b)
    yield from _overlap_findings(model, worst, seen_at)
    if unknown:
        yield unresolved(
            f"{counted(len(unknown), 'pair')} could not be compared: {'; '.join(list(unknown.values())[:3])}",
            *sorted({path for pair in unknown for path in pair}),
            fix="look at these pairs in the viewer with a section cut, and fix the parts whose mesh has gaps",
        )


def _overlap_findings(
    model: Model,
    worst: Mapping[frozenset[str], tuple[Overlap, str, Placed, Placed]],
    seen_at: Mapping[frozenset[str], list[str]],
) -> Iterator[Finding]:
    """One finding for each kind of clash: twelve screws that hit the same way are one mistake."""
    kinds: dict[Any, list[frozenset[str]]] = defaultdict(list)
    for pair, (hit, _, a, b) in worst.items():
        sides = tuple(sorted((model.key(a.part), model.key(b.part))))
        kinds[sides, round(hit.depth, 1), hit.intended].append(pair)
    declared: dict[str, list[Overlap]] = defaultdict(list)
    for pairs in kinds.values():
        hit, pose, a, b = worst[pairs[0]]
        paths = [path for pair in pairs for path in (worst[pair][0].a, worst[pair][0].b)]
        limit = DEEPEST_INTENDED.get(hit.intended, 0.0)
        if hit.intended and hit.depth <= limit:
            declared[hit.intended] += [worst[pair][0] for pair in pairs]
            continue
        size = model.shared_region(a, b)
        region = f", in a region {size[0]:.1f} x {size[1]:.1f} x {size[2]:.1f} mm (X, Y, Z)" if size else ""
        others = len(pairs) - 1
        more = f". The same happens at {counted(others, 'more pair')} of these parts" if others else ""
        poses = seen_at[pairs[0]]
        where = "" if len(poses) == len(model.poses) else f" at pose {', '.join(poses)}"
        common: dict[str, Any] = {
            "measured": hit.depth, "limit": limit, "unit": "mm", "at": hit.at, "pose": model.poses[pose],
            "data": {
                "volume_mm3": hit.volume, "region_mm": size, "poses": poses, "exact": hit.exact,
                "pairs": len(pairs),
            },
        }  # fmt: skip
        text = f"{hit.a} and {hit.b} share space{where}: {hit.depth:.2f} mm deep on average{region}{more}"
        if Origin.REFERENCE in {a.part.origin, b.part.origin}:
            yield info(f"{text}. One of them is a reference part, so this is not judged", *paths, **common)
        elif hit.intended:
            yield warning(
                f"{text}. The join declares {hit.intended!r}, which explains only about {limit:g} mm",
                *paths,
                fix="check the position and size of both parts; the declaration may be hiding a clash",
                **common,
            )
        else:
            yield error(
                text,
                *paths,
                fix="move or resize one of them. If they are meant to overlap, say so on their join with "
                'contact="press", "thread", "mesh" or "compress"',
                **common,
            )
    if declared:
        counts = ", ".join(f"{len(hits)} {reason}" for reason, hits in sorted(declared.items()))
        deepest = max((h for hits in declared.values() for h in hits), key=lambda h: h.depth)
        yield info(
            f"declared overlaps, not counted as clashes: {counts}. The deepest is {deepest.a} in "
            f"{deepest.b}, {deepest.depth:.2f} mm ({deepest.intended})",
            data={r: [[h.a, h.b, round(h.depth, 3)] for h in hits] for r, hits in declared.items()},
        )
