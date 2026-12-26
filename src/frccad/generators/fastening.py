"""Bolting and riveting parts together: holes, screws, nuts and washers from one hole pattern.

    from frccad.generators.fastening import fasten, mount_and_fasten, rivet

    # A bought gearbox on a plate the team drills. The screws go into the gearbox's own threads.
    joint = mount_and_fasten(asm, gearbox["mount"], plate["bottom"])

    # Two holes through a tube and a plate, with locknuts and a sleeve that stops the tube crushing.
    joint = fasten(asm, plate["top"], points=[(0, 0), (25.4, 0)], through=[tube], crush="sleeve")
    print(joint.text())

    rivet(asm, gusset["top"], through=[rail, crossbar])       # near walls only, tails inside the tubes

What ``fasten`` does for every hole of the pattern: it looks along the hole's axis through the real shape of
each named part, drills the parts the team makes, checks that bought parts already have a hole there,
measures the stack with any gaps, and adds the shortest screw that a maker lists.

**Shared parts.** A hole belongs to the part, not to the place where the part is used. If one ``RectTube``
object is in the assembly twice, both copies get the hole, because the shop makes one drawing. The result
lists every such copy in ``also_drilled``. Pass ``only_here=True`` to split off a separate part instead.

Fasten parts *after* placing them. If a part moves later, the claims this module adds to each clamped part
become false, and validation reports them.
"""

from __future__ import annotations

import copy
import math
from collections.abc import Iterable, Iterator, Sequence
from contextlib import contextmanager
from dataclasses import dataclass, field, replace
from typing import Any, Literal

import numpy as np
from numpy.typing import NDArray

from frccad.calc.fasteners import (
    OVERLAP,
    THREADS_MINIMUM,
    THREADS_WANTED,
    is_polycarbonate,
    material_kind,
)
from frccad.catalog.registry import component
from frccad.checks.manufacturing import SAME_DRILL, drill_for
from frccad.core import geometry
from frccad.core.assembly import Assembly, Contact, Node, Placed, Ref
from frccad.core.features import DrilledHole, MadePart, Through
from frccad.core.frames import Frame, Vec3
from frccad.core.interfaces import Hole, HolePattern
from frccad.core.part import LOD, Mirrored, Origin, Part
from frccad.parts.electrical import Device, _is_mount, interface_value
from frccad.parts.fasteners import (
    HARDWARE,
    BlindRivet,
    Head,
    HeatSetInsert,
    Nut,
    NutStyle,
    RivetNut,
    Screw,
    Washer,
    thread,
)
from frccad.parts.gussets import Gusset
from frccad.parts.spacers import CrushBlock, printed_slip, spacer
from frccad.parts.stock import RectTube
from frccad.select.fasteners import (
    NoFastenerError,
    choose_insert,
    choose_rivet,
    choose_rivet_nut,
    choose_washer,
    screw_for_nut,
    screw_for_thread,
)
from frccad.units import inch, to_inch
from frccad.values import MissingDataError, Sourced

Into = Literal["auto", "nut", "tapped", "rivet_nut", "insert"]
Washers = Literal["auto", "none", "head", "nut", "both"]
Interval = tuple[float, float]

SAME_HOLE = 0.02  # mm between two drilled holes that are one hole
ALIGNED = 0.15  # mm between a hole axis and an existing hole that count as the same hole
NEAR_MISS = 4.0  # mm: closer than this, an existing hole was probably meant to line up
GAP_IGNORED = 0.5  # mm of air that tightening closes without harm
SMALL_HOLE = 13.0  # mm: larger holes are bores and cutouts, which really are missing from the stack
PROBE_OUTSIDE = 0.3  # mm beyond the hole's edge where the material is measured
SQUARE = 0.3  # mm that a surface may vary across the hole and still count as flat
MESH_TOLERANCE = 0.05
BLOCK_MARGIN = 2.6  # diameters of crush block beyond the outermost hole; plastic needs 2.5
ASIDE = np.array([(2e-4, 1.1e-4, 0), (-1.3e-4, 1.9e-4, 0), (-1.7e-4, -1.2e-4, 0), (0.9e-4, -2.1e-4, 0)])  # mm
_ANGLES = np.radians([7, 53, 98, 141, 188, 232, 277, 324])  # uneven, so rays miss mesh edges


NOTHING_ELSE = "name the other parts to fasten: through=[node, ...]"


class FastenError(ValueError):
    """The parts cannot be fastened as asked. The message says what to change."""


class _EdgeError(FastenError):
    """A hole that is partly off a part. Fatal, except for the spare holes of a gusset."""


@dataclass(frozen=True, slots=True)
class SlotPattern(HolePattern):
    """Slots along the face's X, given by their middles. Each lets its screw move ``travel`` mm in all."""

    travel: float = 0.0


# Results -----------------------------------------------------------------------------------------------


@dataclass(frozen=True, slots=True)
class Layer:
    """One wall that the fastener passes through. ``start`` is measured from the bearing surface."""

    part: str
    start: float
    thickness: float


@dataclass(frozen=True, slots=True)
class Gap:
    """Air between two layers. ``inside`` names the hollow part, or is empty between separate parts."""

    start: float
    length: float
    inside: str
    filled: bool = False


@dataclass(frozen=True, slots=True)
class HoleStack:
    """What one fastener holds together."""

    index: int  # position in the pattern, from 0
    at: Vec3  # the bearing surface under the head, in assembly coordinates
    layers: tuple[Layer, ...]
    gaps: tuple[Gap, ...]
    grip: float  # bearing surface to nut, or to the start of the thread; without washers
    engagement: float  # length of thread that carries load
    into: str  # what the thread is in, or "" for a rivet


@dataclass(slots=True)
class Fastening:
    """Everything ``fasten`` or ``rivet`` added, and what it wants you to know."""

    fasteners: list[Node] = field(default_factory=list)  # screws or rivets, one per hole
    nuts: list[Node] = field(default_factory=list)  # nuts, rivet nuts or inserts
    washers: list[Node] = field(default_factory=list)
    supports: list[Node] = field(default_factory=list)  # sleeves or crush blocks
    stacks: list[HoleStack] = field(default_factory=list)
    also_drilled: list[str] = field(default_factory=list)  # other places that use a part drilled here
    notes: list[str] = field(default_factory=list)

    @property
    def needs_crush_support(self) -> list[HoleStack]:
        """Holes where tightening would squeeze a hollow part or bend the joint."""
        return [s for s in self.stacks if any(not g.filled for g in s.gaps)]

    @property
    def nodes(self) -> list[Node]:
        return [*self.fasteners, *self.nuts, *self.washers, *self.supports]

    def text(self) -> str:
        """A short summary, one line per kind of fastener and one per note."""
        kinds: dict[str, int] = {}
        for node in self.nodes:
            assert isinstance(node.item, Part)
            kinds[node.item.description] = kinds.get(node.item.description, 0) + 1
        return "\n".join([*(f"{n} x {name}" for name, n in kinds.items()), *(f"- {n}" for n in self.notes)])


# Looking through parts ---------------------------------------------------------------------------------


def crossings(mesh: geometry.Mesh, origins: NDArray[Any], direction: Vec3) -> list[list[Interval]]:
    """The solid stretches that parallel rays pass through, as distances from each origin."""
    d = np.array(direction, dtype=float)
    d /= np.linalg.norm(d)
    helper = np.eye(3)[int(np.argmin(np.abs(d)))]
    u = np.cross(helper, d)
    u /= np.linalg.norm(u)
    v = np.cross(d, u)  # u, v, d are right-handed
    axes = np.stack((u, v, d), axis=1)
    points, triangles = mesh.vertices @ axes, mesh.faces
    rays = np.atleast_2d(np.asarray(origins, dtype=float)) @ axes
    corners = points[triangles]  # (faces, 3 corners, u v t)
    low, high = corners[:, :, :2].min(axis=1), corners[:, :, :2].max(axis=1)
    near = np.all((low <= rays[:, :2].max(axis=0)) & (high >= rays[:, :2].min(axis=0)), axis=1)
    corners = corners[near]
    out = []
    for ray in rays:
        found = [_along(corners, ray)]
        # Along a face, a ray can miss where it goes in or out. Then it is sent again, a hair to the side.
        for aside in ASIDE if found[0][1] else ():
            found.append(_along(corners, ray + aside))
            if not found[-1][1]:
                break
        out.append((found[0] if found[-1][1] else found[-1])[0])
    return out


def _along(corners: NDArray[Any], ray: NDArray[Any]) -> tuple[list[Interval], bool]:
    """The solid stretches along one ray, and whether its ways in and out do not match."""
    a, b, c = (corners[:, i, :2] - ray[:2] for i in range(3))
    wa, wb, wc = _cross(b, c), _cross(c, a), _cross(a, b)
    area = wa + wb + wc
    inside = ((wa >= 0) & (wb >= 0) & (wc >= 0)) | ((wa <= 0) & (wb <= 0) & (wc <= 0))
    inside &= np.abs(area) > 1e-12
    weights = np.stack((wa, wb, wc), axis=1)[inside] / area[inside, None]
    t = (weights * corners[inside][:, :, 2]).sum(axis=1) - ray[2]
    return _intervals(t, np.where(area[inside] < 0, 1, -1))


def _cross(a: NDArray[Any], b: NDArray[Any]) -> NDArray[Any]:
    return a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]


def _intervals(t: NDArray[Any], step: NDArray[Any]) -> tuple[list[Interval], bool]:
    """Pair entries (+1) with exits (-1), and say whether any was left over.

    A ray through a shared mesh edge reports the same crossing twice.
    """
    events: list[tuple[float, int]] = []
    for at, kind in sorted(zip(t.tolist(), step.tolist(), strict=True)):
        if not any(abs(at - seen) < 1e-6 and kind == k for seen, k in events[-3:]):
            events.append((at, kind))
    out, depth, start, odd = [], 0, 0.0, False
    for at, kind in events:
        if depth == 0 and kind > 0:
            start = at
        depth += kind
        odd |= depth < 0
        if depth == 0 and kind < 0 and at - start > 1e-3:
            out.append((start, at))
    return out, odd or depth != 0


def walls_around(part: Part, point: Vec3, direction: Vec3, radius: float) -> list[list[Interval]]:
    """Solid stretches along eight lines set in a circle round an axis, in part coordinates.

    At a slot, half of the circle moves to each end, because the screw may be anywhere between them.
    """
    axis = Frame.looking(point, direction)
    ring = np.stack((radius * np.cos(_ANGLES), radius * np.sin(_ANGLES), np.zeros(len(_ANGLES))), axis=1)
    lines = axis.points(ring)
    if (slot := _slot(part, point, direction)) is not None:
        lines += np.sign((lines - point) @ slot)[:, None] * slot
    return crossings(geometry.mesh(part, LOD.MECHANICAL, MESH_TOLERANCE), lines, direction)


def _slot(part: Part, point: Vec3, direction: Vec3) -> NDArray[Any] | None:
    """From the middle of the slot on this axis to the middle of its round end."""
    for i in part.interfaces().values():
        if isinstance(i.spec, SlotPattern) and abs(_dot(i.frame.z_axis, direction)) > 0.9999:
            for x, y in i.spec.points:
                to = np.subtract(i.frame.point((x, y, 0.0)), point)
                if np.linalg.norm(np.cross(to, direction)) <= ALIGNED:
                    return np.array(i.frame.x_axis) * i.spec.travel / 2
    return None


def undrilled(part: Part) -> Part:
    """The same part without its screw holes, so a second look at a hole still finds the material.

    Bores and other large holes stay, because no material is there to clamp.
    """
    if isinstance(part, Mirrored):
        return Mirrored(base=undrilled(part.base))
    if not isinstance(part, MadePart) or not any(h.hole.diameter <= SMALL_HOLE for h in part.holes):
        return part
    clone = copy.copy(part)
    clone.holes = [h for h in part.holes if h.hole.diameter > SMALL_HOLE]
    return clone


def kind_of(part: Part) -> str | None:
    """ "metal", "plastic", "wood" or "composite". "" is a bought part that does not say, None not known."""
    if part.origin is Origin.PRINTED:
        return "plastic"
    name = _material(part)
    return material_kind(name) if name or _made(part) else ""


def screw_seat(part: Part) -> Sourced | None:
    """How high above its mounting face a boxed device holds the head of a screw. None for other parts.

    A :class:`Device` is drawn as a full box, so its shape does not show the thin ears of the real one.
    """
    base = part.base if isinstance(part, Mirrored) else part
    if not isinstance(base, Device):
        return None
    record = next((i for i in base.component.record.interfaces if _is_mount(i.kind)), None)
    return record and interface_value(base.component, record.name, "screw_seat_height")


def ear(seat: float, point: Vec3, direction: Vec3) -> Interval:
    """The material a screw goes through in a boxed device, along a line in the device's coordinates."""
    a, b = ((z - point[2]) / direction[2] for z in (0.0, seat))
    return min(a, b), max(a, b)


# One part on one hole axis -----------------------------------------------------------------------------


@dataclass(slots=True)
class _Crossing:
    """One part, seen along one hole. Distances run along the pattern's Z axis from the pattern."""

    leaf: Placed
    walls: list[Interval]
    hole: Hole | None = None  # the hole it already has there
    face_at: float = 0.0  # where that hole starts
    opens: int = 0  # +1 when that hole opens towards the pattern's +Z
    depth_unknown: bool = False  # a blind thread whose maker does not say how deep it is

    @property
    def name(self) -> str:
        return self.leaf.path

    @property
    def threaded(self) -> bool:
        return self.hole is not None and self.hole.thread is not None


def _made(part: Part) -> MadePart | None:
    """The part whose hole list to edit, or None for a bought part."""
    base = part.base if isinstance(part, Mirrored) else part
    return base if isinstance(base, MadePart) else None


def _flip_y(v: Vec3) -> Vec3:
    return (v[0], -v[1], v[2])


def _dot(a: Vec3, b: Vec3) -> float:
    return sum(p * q for p, q in zip(a, b, strict=True))


EVERYWHERE: Interval = (-math.inf, math.inf)


def declared_hole(
    leaf: Placed, axis: Frame, *, within: Interval = EVERYWHERE, wall: Interval = EVERYWHERE
) -> tuple[Hole, float, int] | float | None:
    """The hole that a part says it has on a line: (hole, where it starts, which way it opens).

    When nothing is there but a hole is close by, returns its distance in mm instead. ``within`` limits
    where along the line the mouth of the hole may be. ``wall`` does the same for holes that go through one
    wall only: a rivet hole in the top of a tube says nothing about the bottom.
    """
    best: tuple[tuple[bool, float, bool], tuple[Hole, float, int]] | None = None
    miss = math.inf
    for frame, points, hole, one_wall in _declared_holes(leaf.part):
        world = leaf.frame @ frame
        facing = _dot(world.z_axis, axis.z_axis)
        if abs(facing) < 0.9999:
            continue
        for x, y in points:
            local = axis.inverse().point(world.point((x, y, 0.0)))
            off = math.hypot(local[0], local[1])
            low, high = wall if one_wall else within
            if not low <= local[2] <= high:
                continue
            if off > ALIGNED:
                miss = min(miss, off)
                continue
            # A thread wins over a plain hole, then the nearest mouth: a standoff has a thread at each end.
            rank = (hole.thread is not None, -round(abs(local[2]), 2), facing > 0)
            if best is None or rank > best[0]:
                best = (rank, (hole, local[2], 1 if facing > 0 else -1))
    if best is not None:
        return best[1]
    return miss if miss < NEAR_MISS else None


def nearest_hole(leaf: Placed, axis: Frame, wall: Interval) -> tuple[float, Hole] | None:
    """How far beside a line the nearest hole is that runs along it through this wall, and that hole."""
    line, best = axis.inverse(), None
    for frame, points, hole, one_wall in _declared_holes(leaf.part):
        world = leaf.frame @ frame
        if abs(_dot(world.z_axis, axis.z_axis)) < 0.9999:
            continue
        for x, y in points:
            local = line.point(world.point((x, y, 0.0)))
            off = math.hypot(local[0], local[1])
            if one_wall and not wall[0] <= local[2] <= wall[1]:
                continue
            if best is None or off < best[0]:
                best = off, hole
    return best


def _declared_holes(part: Part) -> Iterator[tuple[Frame, tuple[tuple[float, float], ...], Hole, bool]]:
    """(face, points on it, hole, whether it goes through one wall only)"""
    for i in part.interfaces().values():
        if isinstance(i.spec, HolePattern):
            yield i.frame, i.spec.points, i.spec.hole, False
    made = _made(part)
    if made is not None:
        mirrored = isinstance(part, Mirrored)
        for h in made.holes:
            frame = made.faces()[h.face]
            point = frame.point((h.x, h.y, 0.0))
            way = frame.z_axis
            if mirrored:
                point, way = _flip_y(point), _flip_y(way)
            yield Frame.looking(point, way), ((0.0, 0.0),), h.hole, h.through == "wall"


def _look(leaf: Placed, axis: Frame, clearance: float, hole_name: str) -> _Crossing | None:
    """What the part has along the axis, or None when the axis misses it.

    ``clearance`` is the width that has to be solid all round, at least the hole for the screw.
    """
    inverse = leaf.frame.inverse()
    point, direction = inverse.point(axis.origin), inverse.direction(axis.z_axis)
    shape = undrilled(leaf.part)
    here = walls_around(shape, point, direction, clearance / 2 + PROBE_OUTSIDE)[0]
    nearest = min(here, key=lambda w: min(abs(w[0]), abs(w[1])), default=EVERYWHERE)
    found = declared_hole(leaf, axis, wall=(nearest[0] - SQUARE, nearest[1] + SQUARE))
    hole, face_at, opens = found if isinstance(found, tuple) else (None, 0.0, 0)
    radius = max(clearance, hole.diameter if hole else 0.0) / 2 + PROBE_OUTSIDE
    rays = walls_around(shape, point, direction, radius)
    hits = sum(bool(r) for r in rays)
    if hole is not None and hole.thread:
        return _look_at_thread(_Crossing(leaf, [], hole, face_at, opens), rays, point, direction, hole_name)
    if hits == 0:
        return None
    if hits < len(rays) or len({len(r) for r in rays}) > 1:
        raise _EdgeError(
            f"{hole_name} runs into an edge, corner or side wall of {leaf.path}. Move the hole at least two "
            f"screw diameters from the edge, or leave it out with only=[...]"
        )
    walls = []
    for one in zip(*rays, strict=True):
        starts, ends = zip(*one, strict=True)
        if max(starts) - min(starts) > SQUARE or max(ends) - min(ends) > SQUARE:
            raise FastenError(
                f"{hole_name} meets a surface of {leaf.path} that is not flat and square to the screw. Give "
                f"the part a flat seat there, or move the hole"
            )
        walls.append((float(np.median(starts)), float(np.median(ends))))
    if hole is None and not any(crossings(_mesh(shape), np.array([point]), direction)[0]):
        hole = _undeclared_hole(shape, point, direction)
        if hole is None:
            raise FastenError(
                f"{leaf.path} has a hole on the axis of {hole_name}, but it is too small for this screw and "
                f"the part does not say what it is for"
            )
        face_at, opens = walls[-1][1], 1
    if hole is None and _made(leaf.part) is None:
        near = f"; its nearest hole is {found:.2f} mm away" if isinstance(found, float) else ""
        raise FastenError(
            f"{leaf.path} is a bought part and has no hole at {hole_name}{near}. Line the parts up with its "
            f"hole pattern, or fasten from that pattern"
        )
    if hole is None and isinstance(found, float) and found < clearance:
        raise FastenError(
            f"{hole_name} would cut into an existing hole of {leaf.path} that is {found:.2f} mm away. Line "
            f"the two up exactly, or move one by at least {2.5 * clearance:.0f} mm"
        )
    seat = screw_seat(leaf.part)
    if seat is not None:
        if seat.value is None:
            raise FastenError(
                f"nobody says how thick {leaf.path} is under its screw heads, so no screw length can be "
                f"chosen. Measure from its mounting face to where the head rests, and add that as "
                f"screw_seat_height to the mount of {getattr(leaf.part, 'component_id', leaf.path)} in the "
                f"catalog"
            )
        walls = [ear(seat.value, point, direction)]
    return _Crossing(leaf, walls, hole, face_at, opens)


def _any_walls(leaf: Placed, axis: Frame, clearance: float) -> list[Interval]:
    """Everything of a part that this hole would touch, also where it is not flat or runs off an edge."""
    inverse = leaf.frame.inverse()
    point, direction = inverse.point(axis.origin), inverse.direction(axis.z_axis)
    rays = walls_around(undrilled(leaf.part), point, direction, clearance / 2 + PROBE_OUTSIDE)
    return sorted({wall for ray in rays for wall in ray})


def _look_at_thread(
    out: _Crossing, rays: list[list[Interval]], point: Vec3, direction: Vec3, hole_name: str
) -> _Crossing:
    """The stretch of full thread behind the mouth of a threaded hole."""
    assert out.hole is not None
    mouth, deep = out.face_at, out.hole.depth
    if deep is not None:
        # The maker's thread depth, not the shape of a simplified model, says what a screw can use.
        end = mouth - out.opens * deep
        out.walls = [(min(mouth, end), max(mouth, end))]
        return out
    behind = [[w for w in r if abs((w[1] if out.opens > 0 else w[0]) - mouth) < SQUARE] for r in rays]
    if not all(behind):
        raise _EdgeError(f"the threaded hole of {out.name} at {hole_name} is not surrounded by metal")
    # The far end may break into a round pocket. Only thread that is full all the way round counts.
    wall = (max(w[0][0] for w in behind), min(w[0][1] for w in behind))
    out.walls = [wall]
    if _made(out.leaf.part) is None:
        solid = crossings(_mesh(out.leaf.part), np.array([point]), direction)[0]
        out.depth_unknown = any(min(b, wall[1]) - max(a, wall[0]) > SQUARE for a, b in solid)
    return out


def _mesh(part: Part) -> geometry.Mesh:
    return geometry.mesh(part, LOD.MECHANICAL, MESH_TOLERANCE)


def _undeclared_hole(part: Part, point: Vec3, direction: Vec3) -> Hole | None:
    """The size of a hole that is in the shape only, such as a spacer's bore: the largest clear circle."""
    clear = 0.0
    for tenth in range(5, 131):
        if any(walls_around(part, point, direction, tenth / 20)):
            break
        clear = tenth / 10
    return Hole(clear) if clear >= 2 else None


# Planning one hole -------------------------------------------------------------------------------------


@dataclass(slots=True)
class _Plan:
    """One fastener, worked out but not yet built. Distances run from the bearing surface into the stack."""

    index: int
    axis: Frame  # the hole, with Z along the pattern's Z
    side: int  # +1: the head is on the pattern's +Z side
    top: float  # bearing surface, along the pattern's Z
    clamped: list[tuple[_Crossing, Interval]]  # in order from the head
    gaps: list[Gap]
    grip: float
    target: _Crossing | None  # what holds the thread, or None for a nut or rivet
    thread_length: float = 0.0
    blind: bool = False
    room: float = math.inf  # from the bearing surface to the next wall that no hole goes through

    def seat(self, raised: float = 0.0) -> Frame:
        """The bearing surface, Z pointing out towards the head."""
        frame = self.axis.shifted(z=self.top + self.side * raised)
        return frame if self.side > 0 else frame.flipped()


@dataclass(slots=True)
class _Request:
    """The caller's choices, so that helpers need not repeat them."""

    into: str
    head_on: Node | None
    near_wall: bool
    own: Node
    own_has_holes: bool
    head: Head = "socket"
    named: frozenset[str] = frozenset()  # parts of an assembly that the caller named one by one


def _belongs(crossing: _Crossing, node: Node) -> bool:
    return crossing.name == node.name or crossing.name.startswith(node.name + "/")


def _nearest_walls(
    found: list[_Crossing], own: _Crossing, named: frozenset[str]
) -> list[tuple[_Crossing, Interval]]:
    """One wall of each part, starting at the pattern and always taking the wall closest to those chosen.

    An assembly that was named as a whole gives the part that is there. What lies behind it across a gap, such
    as the belly pan under a rail, is not in the joint. When nothing else is there to hold, the closest of
    those is what the caller means, and the gap in front of it is then reported.
    """
    first = min(own.walls, key=lambda w: min(abs(w[0]), abs(w[1])))
    chosen = [(own, first)]
    rest = [f for f in found if f is not own]
    behind_a_gap: list[tuple[float, tuple[_Crossing, Interval]]] = []
    while rest := [f for f in rest if f.walls]:
        low, high = min(w[0] for _, w in chosen), max(w[1] for _, w in chosen)
        away, i, wall = min(
            (max(w[0] - high, low - w[1], 0.0), i, w) for i, f in enumerate(rest) for w in f.walls
        )
        one = rest.pop(i)
        whole = one.name.partition("/")[0]
        behind = one.name not in named and any(c.name.partition("/")[0] == whole for c, _ in chosen)
        if away <= GAP_IGNORED or not behind:
            chosen.append((one, wall))
        else:
            behind_a_gap.append((away, (one, wall)))
    if len(chosen) == 1 and behind_a_gap:
        chosen.append(min(behind_a_gap, key=lambda b: b[0])[1])
    return sorted(chosen, key=lambda c: c[1])


def _left_out(result: Fastening, plans: Iterable[tuple[_Plan, list[_Crossing]]]) -> list[str]:
    """Name what ``_nearest_walls`` found behind a gap, because nobody asked to leave it out."""
    names = {
        f.name
        for plan, found in plans
        for f in found
        if f is not plan.target and not any(f is c for c, _ in plan.clamped)
    }
    notes = [
        f"{n} is further on, across a gap, so it is not held. Fasten it by itself" for n in sorted(names)
    ]
    result.notes += [n for n in notes if n not in result.notes]
    return notes


def _tell(assembly: Assembly, pattern: Ref, notes: Iterable[str]) -> None:
    """Put notes about a joint with the design's own, so that its report has them too."""
    for text in notes:
        if (line := f"{pattern.node.name}: {text}.") not in assembly.notes:
            assembly.notes.append(line)


def _head_side(chosen: list[tuple[_Crossing, Interval]], found: list[_Crossing], want: _Request) -> int:
    """+1 or -1. A head never goes inside a hollow part unless the caller insists with ``head_on``."""
    low, high = chosen[0], chosen[-1]
    if want.head_on is not None:
        ends = [side for side, c in ((1, high), (-1, low)) if _belongs(c[0], want.head_on)]
        if not ends:
            raise FastenError(
                f"the head cannot sit on {want.head_on.name}: it is not at either end of the stack, which "
                f"runs {' - '.join(c[0].name for c in chosen)}"
            )
        if len(ends) == 1:
            return ends[0]
    used = {(id(c), w) for c, w in chosen}
    spare = [w for f in found for w in f.walls if (id(f), w) not in used]
    inside_high = any(w[0] > high[1][1] for w in spare)
    inside_low = any(w[1] < low[1][0] for w in spare)
    if inside_high and inside_low and (want.near_wall or want.into in {"auto", "nut"}):
        raise FastenError(
            f"both ends of the stack {' - '.join(c[0].name for c in chosen)} are inside a hollow part, so no "
            f"tool can reach the fastener. Drop near_wall, or fasten from the outside"
        )
    if inside_high != inside_low:
        return -1 if inside_high else 1
    # Existing holes are clearance holes, so that part takes the head. So does a part whose outside face the
    # caller points at. A face that lies between the parts belongs to the part that gets the thread.
    own_at_high = _belongs(high[0], want.own)
    own_at_low = _belongs(low[0], want.own)
    if own_at_high == own_at_low:
        return 1
    outside = abs(high[1][1] if own_at_high else low[1][0]) < SQUARE
    head_with_own = want.own_has_holes or outside or want.into in {"auto", "nut", "rivet"}
    return 1 if own_at_high == head_with_own else -1


def _plan(index: int, axis: Frame, found: list[_Crossing], want: _Request) -> _Plan:
    own = next(f for f in found if _belongs(f, want.own))
    nearest = _nearest_walls(found, own, want.named) if want.near_wall else None
    held = found if nearest is None else [c for c, _ in nearest]
    threaded = [f for f in held if f.threaded]
    if len(threaded) > 1:
        names = " and ".join(f.name for f in threaded)
        raise FastenError(f"{names} are both threaded here; one screw cannot hold two threads together")
    if threaded:
        return _plan_threaded(index, axis, held, threaded[0], want)
    if want.head == "shaft_end":
        raise FastenError("a shaft end screw needs a tapped shaft end. Give the shaft an end_tap")
    if nearest is not None:
        chosen = nearest
    elif want.into not in {"auto", "nut"}:
        chosen = _nearest_walls(found, own, frozenset(f.name for f in found))
    else:
        chosen = sorted(((f, w) for f in found for w in f.walls), key=lambda c: c[1])
    side = _head_side(chosen, held, want)
    if want.into in {"tapped", "rivet_nut", "insert"}:
        target, wall = chosen[0] if side > 0 else chosen[-1]
        start = wall[1] if side > 0 else wall[0]
        clamped = [c for c in chosen if c[0] is not target]
        if (
            not want.near_wall
        ):  # the head goes on the outside, so the screw passes every wall up to the thread
            clamped = [(f, w) for f in found if f is not target for w in _outside(f, start, side)]
            clamped.sort(key=lambda c: c[1])
        if not clamped:
            raise FastenError(f"a {want.into} hole needs a second part for the head to clamp")
        return _layered(index, axis, side, clamped, start, target, wall[1] - wall[0], blind=False)
    end = chosen[0][1][0] if side > 0 else chosen[-1][1][1]
    return _layered(index, axis, side, chosen, end, None, 0.0, blind=False)


def _outside(crossing: _Crossing, start: float, side: int) -> list[Interval]:
    """The walls of a part on the head's side of where a thread starts."""
    return [w for w in crossing.walls if (w[0] - start if side > 0 else start - w[1]) > -0.1]


def _plan_threaded(
    index: int, axis: Frame, found: list[_Crossing], target: _Crossing, want: _Request
) -> _Plan:
    """A screw into a thread that already exists, such as a gearbox face."""
    hole = target.hole
    assert hole is not None
    if want.into not in {"auto", "tapped"}:
        raise FastenError(
            f"{target.name} is already threaded {hole.thread} here, so into={want.into!r} is wrong"
        )
    others = [f for f in found if f is not target]
    side = target.opens
    if (
        hole.depth is None and not target.depth_unknown
    ):  # open at both ends, so the head goes where the other parts are
        middle = sum(sum(w) / 2 for w in target.walls) / len(target.walls)
        above = [f for f in others if any(sum(w) / 2 > middle for w in f.walls)]
        side = 1 if above else -1
    wall = target.walls[-1] if side > 0 else target.walls[0]
    start = wall[1] if side > 0 else wall[0]
    clamped = []
    for f in others:
        reach = _outside(f, start, side)
        if want.head == "shaft_end":
            reach = _on_shaft_end(f, start, side)
        elif not reach:
            raise FastenError(
                f"{f.name} is not on the open side of the threaded hole in {target.name}. Mount it against "
                f"that face"
            )
        if want.near_wall and reach:
            reach = [min(reach, key=lambda w: abs(sum(w) / 2 - start))]
        clamped += [(f, w) for w in reach]
    if want.head == "shaft_end" and not clamped:
        if others:
            names = " and ".join(f.name for f in others)
            raise FastenError(
                f"the end of {target.name} stands out past {names}, so the head of the screw would hold only "
                f"the shaft. Move the hub outwards, shorten the shaft, or name a spacer that stands on the "
                f"hub in through"
            )
        clamped = [(target, (start, start))]  # the head sits on the shaft itself
    plan = _layered(index, axis, side, sorted(clamped, key=lambda c: c[1]), start, target,
                    wall[1] - wall[0], blind=hole.depth is not None)  # fmt: skip
    if want.head_on is not None and not _belongs(plan.clamped[0][0], want.head_on):
        raise FastenError(
            f"the thread is in {target.name}, so the head has to sit on {plan.clamped[0][0].name}, not on "
            f"{want.head_on.name}"
        )
    return plan


def _on_shaft_end(hub: _Crossing, start: float, side: int) -> list[Interval]:
    """What a part round a shaft puts between the shaft's end, at ``start``, and a head that covers both."""
    if side > 0:
        return [(max(a, start), max(b, start)) for a, b in hub.walls if b > start - SQUARE]
    return [(min(a, start), min(b, start)) for a, b in hub.walls if a < start + SQUARE]


def _layered(
    index: int, axis: Frame, side: int, clamped: list[tuple[_Crossing, Interval]], end: float,
    target: _Crossing | None, thread_length: float, *, blind: bool,
) -> _Plan:  # fmt: skip
    """Order the layers from the head and find the air between them."""
    layers = list(reversed(clamped)) if side > 0 else clamped
    top = layers[0][1][1] if side > 0 else layers[0][1][0]
    gaps: list[Gap] = []
    reach = 0.0
    before: _Crossing | None = None
    stops = [(c, *_from_head(w, top, side)) for c, w in layers]
    if target is not None:
        stops.append((target, abs(end - top), abs(end - top)))
    for crossing, a, b in stops:
        if before is not None and a - reach > GAP_IGNORED:
            gaps.append(Gap(reach, a - reach, crossing.name if crossing is before else ""))
        if before is not None and a - reach < -SQUARE:
            raise FastenError(
                f"{before.name} and {crossing.name} overlap by {reach - a:.2f} mm where hole {index} goes "
                f"through them. Fix their positions first"
            )
        reach, before = max(reach, b), crossing
    return _Plan(index, axis, side, top, layers, gaps, abs(end - top), target, thread_length, blind)


def _room_behind(plan: _Plan, found: list[_Crossing], width: float) -> float:
    """How far below the bearing surface the screw first meets a wall that has no hole for it."""
    used = {(id(c), w) for c, w in plan.clamped}
    end = plan.grip + plan.thread_length
    out = math.inf
    for crossing in found:
        for wall in crossing.walls:
            near, _ = _from_head(wall, plan.top, plan.side)
            behind = (id(crossing), wall) not in used and near > max(end - SQUARE, plan.grip + SQUARE)
            if behind and _solid(crossing, [wall], plan, width):
                out = min(out, near)
    return out


def _from_head(wall: Interval, top: float, side: int) -> Interval:
    a, b = (top - wall[1], top - wall[0]) if side > 0 else (wall[0] - top, wall[1] - top)
    return a, b


# Drilling ----------------------------------------------------------------------------------------------


@dataclass(slots=True)
class _Cut:
    """A hole to add to a made part once every hole of the pattern is known to work."""

    leaf: Placed
    face: str
    x: float
    y: float
    hole: Hole
    through: Through
    reason: str

    def apply(self) -> DrilledHole:
        made = _made(self.leaf.part)
        assert made is not None
        return made.drill(self.face, self.x, self.y, self.hole, through=self.through, reason=self.reason)


def _cuts(plan: _Plan, crossing: _Crossing, walls: list[Interval], hole: Hole, reason: str) -> list[_Cut]:
    """The holes to drill in one made part, each on the flat face where a drill would start."""
    leaf = crossing.leaf
    made = _made(leaf.part)
    assert made is not None
    inverse = leaf.frame.inverse()
    point, direction = inverse.point(plan.axis.origin), inverse.direction(plan.axis.z_axis)
    if isinstance(leaf.part, Mirrored):
        point, direction = _flip_y(point), _flip_y(direction)
    square = {}
    for name, face in made.faces().items():
        facing = _dot(face.z_axis, direction)
        if abs(facing) > 0.9999:
            local = face.inverse().point(point)
            # ``level`` is where the face lies along the hole axis.
            square[name] = (local, -local[2] / facing, 1 if facing > 0 else -1)
    if not square:
        raise FastenError(
            f"{leaf.path} has no flat face square to hole {plan.index}, so it cannot be drilled there. "
            f"Its faces are {', '.join(made.faces())}"
        )
    if len(walls) == len(crossing.walls):
        name = _entry_face(square, plan.side)
        (x, y, _), _, _ = square[name]
        return [_Cut(leaf, name, x, y, hole, "all" if hole.depth is None else "wall", reason)]
    out = []
    for low, high in walls:
        for name, ((x, y, _), level, facing) in square.items():
            if abs(level - (high if facing > 0 else low)) < SQUARE:
                out.append(_Cut(leaf, name, x, y, hole, "wall", reason))
                break
        else:
            raise FastenError(
                f"the wall of {leaf.path} at hole {plan.index} cannot be drilled from outside without "
                f"going through the other walls. Fasten through all of it, or from another side"
            )
    return out


def _entry_face(square: dict[str, tuple[Vec3, float, int]], side: int) -> str:
    """The face on the head's side, so that the drill starts where the screw does."""
    return max(square, key=lambda name: (square[name][2] == side, name == "top"))


def _clearance_for(leaf: Placed, screw_thread: str, fit: str) -> Hole:
    """A clearance hole for this part. Printed holes come out small, so they get the printer's allowance."""
    size = thread(screw_thread)
    hole = size.hole("free" if fit == "free" else "close")
    if leaf.part.origin is Origin.PRINTED:
        return replace(hole, diameter=round(hole.diameter + printed_slip(), 3))
    return roomy_hole(screw_thread) if fit == "roomy" else hole


def roomy_hole(screw_thread: str) -> Hole:
    """The clearance hole for a group of screws whose threads somebody else has cut: 7/32 in for a #10.

    A close hole suits one screw, or parts that are drilled through each other. Nothing can be drilled through
    the threads of a gearbox or a tube plug, and then ASME B18.3 gives the larger "normal fit": Unbrako
    Engineering Guide page 82. For a #10 that is 0.221 in, and 7/32 in is the drill that everybody has beside
    it. Each hole may be 0.37 mm off, against 0.08 mm in a #9 hole, and a printed guide is good to 0.30 mm.
    The head of the screw still covers the hole all round. Metric threads get the medium series of ISO 273, or
    the coarse one where medium forgives less than a guide needs: #25 for M3.

    A larger hole is worth nothing when no guide can place it. So only sizes count that have a drill bushing
    in the catalog, or a pilot. A thread that has no such size keeps its close hole.
    """
    from frccad.team.profile import Accuracy, load_profile

    size, needed = thread(screw_thread), load_profile().accuracy[Accuracy.GUIDE].value
    guided = [d for low, high in _wide_holes(size.name) if (d := _guided_drill(low, high))]
    if not guided:
        return size.hole("close")
    enough = [d for d in guided if (d - size.major) / 2 >= needed]
    return Hole(min(enough, default=max(guided)), for_fastener=size.name)


def _wide_holes(name: str) -> list[tuple[float, float]]:
    """The standard's sizes above a close hole, each with the largest that it still allows."""
    for row in component("generic.thread-and-hole-table-inch").record.options:
        if row["thread"] == name:
            normal = inch(row["clearance_asme_normal_in"])
            return [(normal, normal)]
    for row in component("generic.thread-and-hole-table-metric").record.options:
        if row["thread"] == name:
            medium, coarse = row["clearance_normal_mm"], row["clearance_loose_mm"]
            return [(medium, medium), (coarse, coarse + (0.30 if coarse <= 6 else 0.36))]  # H14
    return []


def _guided_drill(low: float, high: float) -> float | None:
    """A drill for a hole between these sizes that a printed guide can place, or None.

    It has a bushing of its own, or one for a pilot of at most 80 % of its size, as ``fab.shop`` picks them.
    """
    bores = [inch(r["bore_in"]) for r in component("mcmaster.press-fit-drill-bushing").record.options]
    if own := [b for b in bores if low - SAME_DRILL <= b <= high + SAME_DRILL]:
        return min(own)
    drill = drill_for(low).diameter
    return drill if min(bores) <= 0.8 * drill else None


def _is_threaded_by_a_maker(plan: _Plan) -> bool:
    return plan.target is not None and plan.target.threaded and _made(plan.target.leaf.part) is None


# Finding the parts -------------------------------------------------------------------------------------


def _leaves(assembly: Assembly, node: Node) -> list[Placed]:
    """The real parts of a node, in the assembly's coordinates with its joints at home."""
    pose = assembly.pose()
    frame, moves = assembly._locate(node, pose, "", {})
    if isinstance(node.item, Assembly):
        return list(node.item._walk(pose, frame, f"{node.name}/", moves, node.tags))
    return [Placed(node.name, node.item, frame, node, moves, node.tags)]


def _way_down(ref: Ref) -> list[Ref]:
    """From an interface that an assembly exposes to the same one on the part that owns it."""
    out = [ref]
    while isinstance(ref.node.item, Assembly):
        ref = ref.node.item.exposed[ref.name]
        out.append(ref)
    return out


def _leaf_path(ref: Ref) -> str:
    """The path of the part that owns an interface, following exposed interfaces down."""
    return "/".join(r.node.name for r in _way_down(ref))


def _named(through: Sequence[Node | Ref]) -> frozenset[str]:
    return frozenset(_leaf_path(item) for item in through if isinstance(item, Ref))


def _by_its_face(assembly: Assembly, node: Node) -> str:
    """How to name one part of an assembly in ``through``, with an example when it has an exposed face."""
    for top in assembly.nodes.values():
        for name in top.item.exposed if isinstance(top.item, Assembly) else ():
            ref = Ref(top, name)
            if not ref.interface.is_axial and any(r.node is node for r in _way_down(ref)):
                return f'name it by an exposed face: {top.name}["{name}"]'
    return "expose() a face of it, and name it by that face"


def _gather(assembly: Assembly, pattern: Ref, through: Sequence[Node | Ref]) -> list[Placed]:
    """The pattern's own part first, then every part of the other nodes, or the one part that a ref is on."""
    if pattern.node.parent is not assembly:
        raise FastenError(
            f"{pattern} is inside {pattern.node.parent.name}, not {assembly.name}. Expose it there and use "
            f"the exposed name here"
        )
    own_path = _leaf_path(pattern)
    own = next(p for p in _leaves(assembly, pattern.node) if p.path == own_path)
    out = [own]
    for item in through:
        node = item.node if isinstance(item, Ref) else item
        if node.parent is not assembly:
            raise FastenError(
                f"{node.name} is inside {node.parent.name}, not {assembly.name}. In through, "
                f"{_by_its_face(assembly, node)}"
            )
        out += [
            p
            for p in _leaves(assembly, node)
            if p.path != own_path
            and not isinstance(p.part, HARDWARE)
            and not (isinstance(item, Ref) and p.path != _leaf_path(item))
        ]
    return out


def _or_name_another(
    assembly: Assembly, leaf: Placed, problem: FastenError, named: frozenset[str]
) -> FastenError:
    """The same error. When the part came with a whole assembly, it also says how to name another part."""
    if "/" not in leaf.path or leaf.path in named:
        return problem
    way = _by_its_face(assembly, leaf.node)
    return type(problem)(f"{problem}. If {leaf.path} is not the part you mean, {way}")


def _uses(assembly: Assembly, part: Part, prefix: str = "") -> list[tuple[str, Node]]:
    """Every place in the tree that uses this very part object, or its mirror image, with its node."""
    target = _made(part)
    out = []
    for node in assembly.nodes.values():
        if isinstance(node.item, Assembly):
            out += _uses(node.item, part, f"{prefix}{node.name}/")
        elif _made(node.item) is target:
            out.append((prefix + node.name, node))
    return out


def _split_off(assembly: Assembly, leaf: Placed) -> None:
    """Give this one place its own part, so new holes do not appear anywhere else."""
    made = _made(leaf.part)
    if made is None:
        return
    uses = _uses(assembly, leaf.part)
    if twice := [path for path, node in uses if node is leaf.node and path != leaf.path]:
        raise FastenError(
            f"only_here cannot separate {leaf.path} from {', '.join(twice)}: they are one assembly used more "
            f"than once. Build a second assembly for the odd one"
        )
    if len(uses) < 2:
        return
    twin = copy.copy(made)
    twin.holes = list(made.holes)
    twin.part_id = ""  # it is a different part now, so it needs its own number
    leaf.node.item = Mirrored(base=twin) if isinstance(leaf.part, Mirrored) else twin


def _points(pattern: Ref, points: Sequence[tuple[float, float]] | HolePattern | None) -> HolePattern:
    spec = pattern.interface.spec
    if isinstance(points, HolePattern):
        return points
    if points is not None:
        return HolePattern(tuple((float(x), float(y)) for x, y in points), Hole(1.0))
    if isinstance(spec, HolePattern):
        return spec
    if pattern.interface.is_axial:
        raise FastenError(f"{pattern} is a shaft or bore. Fasten from a face or a hole pattern")
    return HolePattern(((0.0, 0.0),), Hole(1.0))  # one hole where the ref points; the size is not used


def _pick_thread(pattern: HolePattern, asked: str | None, found: list[list[_Crossing]]) -> tuple[str, str]:
    """(thread, reason). A thread the maker already cut wins, then what the pattern is made for."""
    for hole in found:
        for f in hole:
            if f.threaded:
                assert f.hole is not None
                own = thread(f.hole.thread or "").name
                if asked is not None and thread(asked).name != own:
                    raise FastenError(
                        f"{f.name} is threaded {own} here, so thread={asked!r} does not fit. Leave thread out"
                    )
                return own, f"threaded hole in {f.name}"
    if asked is not None:
        return thread(asked).name, ""
    if pattern.hole.for_fastener:
        try:
            return thread(pattern.hole.for_fastener).name, "the size its holes are made for"
        except MissingDataError:
            pass
    return _primary_thread(), ""


def _primary_thread() -> str:
    from frccad.team.profile import load_profile

    return load_profile().fasteners.primary_thread


# Building ----------------------------------------------------------------------------------------------


class _Builder:
    """Adds hardware to the assembly with names and joins that describe the joint."""

    def __init__(self, assembly: Assembly, pattern: Ref, name: str | None, result: Fastening) -> None:
        self.assembly, self.pattern, self.result = assembly, pattern, result
        self.base = name or f"{pattern.node.name}_{pattern.name}"

    def add(self, item: Part, kind: str, index: int) -> Node:
        name = unique = f"{self.base}_{kind}_{index + 1}"
        n = 2
        while unique in self.assembly.nodes:
            unique, n = f"{name}_{n}", n + 1
        return self.assembly.add(item, unique)

    def ref(self, leaf: Placed, seat: Frame) -> Ref | None:
        """A point on a clamped part, as a ref to any flat interface it has."""
        node = self.assembly.nodes[leaf.path.partition("/")[0]]
        names = node.item.exposed if isinstance(node.item, Assembly) else node.item.interfaces()
        for name in names:
            ref = Ref(node, name)
            if not ref.interface.is_axial and _leaf_path(ref) == leaf.path:
                return self.on(ref, seat)
        return None

    def slide(
        self, item: Part, kind: str, index: int, screw: Node, at: float, contact: Contact = "touch"
    ) -> Node:
        """Put a nut, washer or sleeve on a screw, ``at`` mm below its head."""
        node = self.add(item, kind, index)
        self.assembly.on_shaft(node["bore"], screw["axis"], at=at, contact=contact)
        return node

    def on(self, ref: Ref, seat: Frame) -> Ref:
        """The same interface, moved so that it lies at ``seat`` in assembly coordinates."""
        world = self.assembly.locate(ref.node) @ ref.interface.frame
        return replace(ref, local=world.inverse() @ seat)

    def seat_on_stack(
        self, node: Node, plan: _Plan, seat: Frame, threaded: Placed | None, *, touching: bool = True
    ) -> None:
        """Place a screw or rivet from the pattern, and claim its place on every other part it holds."""
        own = _leaf_path(self.pattern)
        in_own = threaded is not None and threaded.path == own
        # Only the part under the head touches it. The others are held at a known distance: "clear".
        under = plan.clamped[0][0].name if touching else ""
        contact: Contact = "thread" if in_own else "touch" if under == own else "clear"
        self.assembly.mount(node["mount"], self.on(self.pattern, seat), contact=contact)
        seen = {own}
        leaves = [c.leaf for c, _ in plan.clamped] + ([threaded] if threaded else [])
        for leaf in leaves:
            if leaf.path in seen:
                continue
            seen.add(leaf.path)
            is_thread = leaf is threaded
            ref = self.ref(leaf, seat)
            if ref is not None:
                contact = "thread" if is_thread else "touch" if leaf.path == under else "clear"
                self.assembly.mount(node["mount"], ref, contact=contact)
            elif is_thread:
                raise FastenError(
                    f"the screw threads into {leaf.path}, but {leaf.path.partition('/')[0]} exposes no face "
                    f"of it. expose() one so that the thread can be declared"
                )


def _washer(
    crossing: _Crossing, screw_thread: str, room: float, bearing: float, washers: Washers, side: str
) -> Washer | None:
    """The washer between a part and a head or nut whose own bearing face is ``bearing`` wide.

    Soft parts and oversized holes get one, wider than the hole and no wider than ``room``. None when the
    part can take the head or nut directly.
    """
    size, part = thread(screw_thread), crossing.leaf.part
    hole = crossing.hole.diameter if crossing.hole else 0.0
    small = bearing < hole + OVERLAP
    if washers == "auto" or washers in {side, "both"}:
        kind = kind_of(part)
        wide = None if kind in {"metal", ""} else choose_washer(screw_thread, kind or "unknown")
        if wide is None and washers == "auto" and not small and hole <= size.major + 0.9:
            return None
        options = [wide] if wide else []
        for style in ("standard", "small", "large"):
            try:
                options.append(Washer(thread=screw_thread, style=style))
            except MissingDataError:
                continue
        fits = [w for w in options if hole + OVERLAP <= w.outer_diameter <= room]
        if fits or (washers == "auto" and not small):
            return fits[0] if fits else None
        advice = (
            "No listed washer covers it and leaves room for the next one. Make the hole smaller, use a "
            "bigger screw, move the holes apart, or name a plate that covers it in through"
        )
    elif not small:
        return None
    else:
        advice = "Pass washers='auto'"
    why = "pulls through" if small else "gets a washer over"
    raise FastenError(
        f"the {side} for {screw_thread} is {bearing:.1f} mm wide and {why} the {hole:.1f} mm hole in "
        f"{crossing.name}. {advice}"
    )


def washer_reach(screw_thread: str) -> float:
    """How far from its hole's middle a screw on a printed part needs a flat face, in mm.

    Soft parts get a wide washer, which may lie off the middle by the play in its own hole and the part's.
    """
    size, wide = thread(screw_thread), choose_washer(screw_thread, "plastic")
    assert wide is not None
    play = (size.hole("close").diameter + wide.inner_diameter) / 2 - size.major
    return wide.outer_diameter / 2 + play


def _head_width(screw_thread: str, head: Head) -> float:
    lengths = Screw.lengths(screw_thread, head) or (inch(1),)
    return Screw(thread=screw_thread, length=lengths[0], head=head).bearing_diameter


def _material(part: Part) -> str:
    base = part.base if isinstance(part, Mirrored) else part
    return str(getattr(base, "material", ""))


# The public functions ----------------------------------------------------------------------------------


def fasten(
    assembly: Assembly,
    pattern: Ref,
    through: Sequence[Node | Ref],
    *,
    points: Sequence[tuple[float, float]] | HolePattern | None = None,
    only: Iterable[int] | None = None,
    thread: str | None = None,
    head: Head = "socket",
    into: Into = "auto",
    head_on: Node | None = None,
    near_wall: bool = False,
    fit: Literal["auto", "close", "free", "roomy"] = "auto",
    washers: Washers = "auto",
    nut: NutStyle = "nylon",
    crush: Literal["sleeve", "block"] | None = None,
    length: float | None = None,
    threadlocker: bool | None = None,
    only_here: bool = False,
    reason: str = "",
    name: str | None = None,
) -> Fastening:
    """Screw parts together through a hole pattern.

    ``pattern`` is a hole pattern (``gearbox["mount"]``) or a face with ``points`` in the face's own x and y.
    A face without ``points`` gives one hole at the ref. ``through`` names every **other** part in the stack.
    An exposed face, such as ``stage["left"]``, names one part of an assembly, and not what lies behind it.
    With ``head="shaft_end"`` the pattern is a tapped shaft end, and ``through`` names the hubs and spacers
    that the wide head holds on, if any.

    ``into`` says what holds the thread. "auto" uses a threaded hole when one of the parts has it, and
    otherwise a locknut. "tapped", "rivet_nut" and "insert" prepare the part at the far end from the head.
    ``head_on`` names the part the head sits on. Without it the head stays out of hollow parts, and goes on
    the pattern's part when that already has holes or ``pattern`` is an outside face of the stack. Point at
    a face between the parts, such as ``tube["top"]`` under a plate, and that part gets the thread.

    A screw goes through every wall between its head and its thread. ``near_wall=True`` takes only the closest
    wall of a tube. ``crush`` fills the hollow of a tube that
    is bolted right through: "sleeve" adds a metal spacer on each screw, "block" a printed block. Without it
    the result lists the holes in ``needs_crush_support``.

    ``fit`` is how much room a screw gets. "roomy" is :func:`roomy_hole`, for threads that a maker has cut.
    "auto" takes that where several screws go into such threads, and a close hole everywhere else.

    ``only`` picks holes by index, from 0. ``length`` forces a screw length. ``thread`` defaults to the
    maker's thread, then to the team's 10-32. ``reason`` explains any other thread on the drawing.

    Either everything is added or, if any hole fails, nothing is.
    """
    if head == "flat":
        raise FastenError(
            "flat head screws need a countersink, which hole features cannot describe yet. Use head='button'"
        )
    if head == "shaft_end" and into not in {"auto", "tapped"}:
        raise FastenError("the shaft end screw is only for the tapped end of a shaft")
    if not through and head != "shaft_end":
        raise FastenError(NOTHING_ELSE)
    with _all_or_nothing(assembly, [pattern.node, *through]):
        return _fasten(
            assembly, pattern, list(through), _points(pattern, points), only, thread, head, into, head_on,
            near_wall, fit, washers, nut, crush, length, threadlocker, only_here, reason, name,
        )  # fmt: skip


@contextmanager
def _all_or_nothing(assembly: Assembly, used: Sequence[Node | Ref]) -> Iterator[None]:
    """Put the assembly, the parts and their holes back as they were when anything inside fails."""
    nodes = [item.node if isinstance(item, Ref) else item for item in used]
    kept, joins = dict(assembly.nodes), list(assembly.joins)
    placed = [(node, node.placed_by) for node in nodes]
    leaves = [leaf for node in nodes for leaf in _part_nodes(node)]
    items = [(leaf, leaf.item, _made(leaf.item)) for leaf in leaves if isinstance(leaf.item, Part)]
    holes = [(made, list(made.holes)) for _, _, made in items if made is not None]
    try:
        yield
    except Exception:
        assembly.nodes, assembly.joins = kept, joins
        for node, join in placed:
            node.placed_by = join
        for leaf, item, _ in items:
            leaf.item = item
        for made, before in holes:
            made.holes = before
        raise


def _part_nodes(node: Node) -> Iterator[Node]:
    if isinstance(node.item, Assembly):
        for inner in node.item.nodes.values():
            yield from _part_nodes(inner)
    else:
        yield node


def _on_axis(
    assembly: Assembly, parts: list[Placed], axis: Frame, label: str, widths: tuple[float, float | None],
    named: frozenset[str], near_wall: bool,
) -> tuple[list[_Crossing], list[_Crossing]]:  # fmt: skip
    """Every part on the axis of one hole, the pattern's own first, and those that are in the joint."""
    clearance, rim = widths
    own = _look(parts[0], axis, clearance, label)
    if own is None:
        raise FastenError(f"{label} is not on {parts[0].path}. Check the sign and the origin of the points")
    found, trouble = [own], []
    for leaf in parts[1:]:
        try:
            seen = _look(leaf, axis, rim - OVERLAP - 2 * PROBE_OUTSIDE, label) if rim else None
            seen = seen or _look(leaf, axis, clearance, label)
        except FastenError as problem:
            seen = _Crossing(leaf, _any_walls(leaf, axis, clearance))
            trouble.append((seen, _or_name_another(assembly, leaf, problem, named)))
        if seen is not None:
            found.append(seen)
    held = [c for c, _ in _nearest_walls(found, own, named)] if near_wall else found
    for seen, problem in trouble:
        if any(c is seen for c in held):
            raise problem
    return found, held


def _survey(
    assembly: Assembly, pattern: Ref, through: list[Node | Ref], holes: HolePattern,
    only: Iterable[int] | None, clearance: float, notes: list[str], rim: float | None = None,
    named: frozenset[str] = frozenset(), near_wall: bool = False,
) -> list[tuple[int, Frame, list[_Crossing]]]:  # fmt: skip
    """What lies on the axis of each hole. Only a gusset may have holes that nothing uses.

    ``rim`` is the width of a shaft end screw's head, which reaches parts that the shaft goes through.
    With ``near_wall`` only the nearest walls are in the joint, and the parts that were ``named`` one by one.
    What is behind a gap then needs no hole, and may even move.
    """
    parts = _gather(assembly, pattern, through)
    base = assembly.locate(pattern.node) @ pattern.frame
    count = len(holes.points)
    wanted = list(range(count)) if only is None else sorted(set(only))
    if wrong := [i for i in wanted if not 0 <= i < count]:
        raise FastenError(f"only={wrong} is outside the pattern, which has holes 0 to {count - 1}")
    out, empty, hit = [], [], set()
    spare_allowed = only is None and isinstance(parts[0].part, Gusset)
    for i in wanted:
        x, y = holes.points[i]
        axis = base.shifted(x, y)
        label = f"hole {i} of {pattern} at ({x:.1f}, {y:.1f})"
        try:
            found, held = _on_axis(assembly, parts, axis, label, (clearance, rim), named, near_wall)
        except _EdgeError:
            if not spare_allowed:
                raise
            empty.append(i)
            continue
        if len(found) == 1 and parts[1:]:
            empty.append(i)
            continue
        hit |= {f.name for f in found}
        for f in held:
            own = found[0]
            if f.leaf.moves_with != own.leaf.moves_with:
                moving = ", ".join(sorted(set(f.leaf.moves_with) ^ set(own.leaf.moves_with)))
                raise FastenError(
                    f"{f.name} moves relative to {own.name} (joint {moving}), so a screw cannot join them"
                )
        out.append((i, axis, found))
    for item in through:
        path = _leaf_path(item) if isinstance(item, Ref) else item.name
        if not any(h == path or h.startswith(path + "/") for h in hit):
            raise FastenError(
                f"no hole of {pattern} passes through {path}. Check where it is mounted, or drop it "
                f"from through"
            )
    if empty and not spare_allowed:
        used = [i for i, _, _ in out]
        raise FastenError(
            f"holes {empty} of {pattern} meet no other part. Name what they go into in through, or fasten "
            f"the rest with only={used}"
        )
    if empty:
        notes.append(f"holes {empty} of {pattern} are at an edge or over nothing, so they stay empty")
    return out


def _fasten(
    assembly: Assembly, pattern: Ref, through: list[Node | Ref], holes: HolePattern,
    only: Iterable[int] | None, asked_thread: str | None, head: Head, into: Into, head_on: Node | None,
    near_wall: bool, fit: str, washers: Washers, nut_style: NutStyle, crush: str | None, length: float | None,
    threadlocker: bool | None, only_here: bool, reason: str, name: str | None,
) -> Fastening:  # fmt: skip
    result = Fastening()
    only = None if only is None else list(only)
    own_has_holes = isinstance(pattern.interface.spec, HolePattern)
    want = _Request(into, head_on, near_wall, pattern.node, own_has_holes, head, _named(through))
    rim = _head_width("10-32", head) if head == "shaft_end" else None
    guess = thread(asked_thread or _primary_thread()).hole("close").diameter

    left_out: list[str] = []

    def survey() -> list[tuple[int, Frame, list[_Crossing]]]:
        result.notes.clear()
        return _survey(
            assembly, pattern, through, holes, only, guess, result.notes, rim, want.named, near_wall
        )

    def planned() -> list[_Plan]:
        plans = [(_plan(i, axis, found, want), found) for i, axis, found in surveyed]
        for plan, found in plans:
            plan.room = _room_behind(plan, found, size.major)
        if near_wall:
            left_out[:] = _left_out(result, plans)
        return [plan for plan, _ in plans]

    if only_here:
        for leaf in _gather(assembly, pattern, through):
            _split_off(assembly, leaf)
    surveyed = survey()
    chosen, why = _pick_thread(holes, asked_thread, [f for _, _, f in surveyed])
    size = thread(chosen)
    if size.hole("close").diameter > guess + 0.1:  # look again, further out, for a bigger screw
        guess = size.hole("close").diameter
        surveyed = survey()
    plans = planned()
    if crush == "block":
        margin = BLOCK_MARGIN * size.major
        blocks = _add_blocks(assembly, plans, name or f"{pattern.node.name}_{pattern.name}", margin)
        if blocks:
            through += blocks
            result.supports += blocks
            surveyed = survey()
            plans = planned()
    room = _room(holes)
    cuts: list[_Cut] = []
    jobs = []
    for plan in plans:
        job = _choose(plan, want, chosen, nut_style, washers, length, room, reason or why)
        jobs.append(job)
        roomy = fit == "auto" and len(plans) > 1 and _is_threaded_by_a_maker(plan)
        cuts += _screw_cuts(plan, job, chosen, "roomy" if roomy else fit)
    _merge(cuts)
    _refuse_clashes(cuts)
    _apply(assembly, cuts, result)
    builder = _Builder(assembly, pattern, name, result)
    for plan, job in zip(plans, jobs, strict=True):
        _build_screw(builder, plan, job, crush == "sleeve", threadlocker)
    _explain(result, plans)
    _tell(assembly, pattern, left_out)
    return result


def _room(holes: HolePattern) -> float:
    """The smallest distance between two holes: washers may not be wider than this."""
    pts = holes.points
    gaps = [math.dist(a, b) for i, a in enumerate(pts) for b in pts[i + 1 :]]
    return min(gaps, default=math.inf)


@dataclass(slots=True)
class _Job:
    screw: Screw
    head_washer: Washer | None
    nut_washer: Washer | None
    nut: Nut | None
    insert: RivetNut | HeatSetInsert | None
    engagement: float


def _choose(
    plan: _Plan, want: _Request, screw_thread: str, nut_style: NutStyle, washers: Washers,
    length: float | None, room: float, reason: str,
) -> _Job:  # fmt: skip
    """The hardware for one hole."""
    top = None
    if want.head != "shaft_end":
        width = _head_width(screw_thread, want.head)
        top = _washer(plan.clamped[0][0], screw_thread, room, width, washers, "head")
    given = (
        None if length is None else Screw(thread=screw_thread, length=length, head=want.head, reason=reason)
    )
    if plan.target is None:
        job = _choose_nut(
            plan, want, Nut(thread=screw_thread, style=nut_style), washers, top, given, room, reason
        )
    else:
        job = _choose_threaded(plan, want, screw_thread, washers, top, given, room, reason)
    raised = job.head_washer.thickness if job.head_washer else 0.0
    if job.screw.length - raised > plan.room - GAP_IGNORED:
        raise FastenError(
            f"a {to_inch(job.screw.length):g} in screw at hole {plan.index} runs into the wall "
            f"{to_inch(plan.room):.3f} in below its head. Use a shorter screw, or drop near_wall and go "
            f"through both walls"
        )
    return job


def _choose_nut(
    plan: _Plan, want: _Request, nut: Nut, washers: Washers, top: Washer | None, given: Screw | None,
    room: float, reason: str,
) -> _Job:  # fmt: skip
    under = _washer(plan.clamped[-1][0], nut.thread, room, nut.bearing_diameter, washers, "nut")
    grip = plan.grip + (top.thickness if top else 0) + (under.thickness if under else 0)
    try:
        screw = given or screw_for_nut(grip, thread=nut.thread, head=want.head, nut=nut, reason=reason)
    except MissingDataError as missing:
        raise _no_list(nut.thread, want.head, grip + nut.height + 2 * nut.info.pitch) from missing
    if screw.length < grip + nut.height:
        raise FastenError(
            f"a {to_inch(screw.length):g} in screw does not reach through the nut; hole {plan.index} "
            f"needs at least {to_inch(grip + nut.height):.3f} in"
        )
    _thread_start(plan, screw, grip)
    return _Job(screw, top, under, nut, None, nut.height)


def _choose_threaded(
    plan: _Plan, want: _Request, screw_thread: str, washers: Washers, top: Washer | None,
    given: Screw | None, room: float, reason: str,
) -> _Job:  # fmt: skip
    assert plan.target is not None
    grip = plan.grip + (top.thickness if top else 0)
    insert = _insert_for(plan, want.into, screw_thread)
    available = insert.length if insert else plan.thread_length
    bottom = _bottom(plan, insert, screw_thread)
    five = THREADS_WANTED * thread(screw_thread).pitch
    engagement = min(five, available) if plan.target.depth_unknown else None

    def pick(under_head: float) -> Screw | NoFastenerError:
        def best(deepest: float | None) -> Screw:
            return screw_for_thread(
                under_head, available, thread=screw_thread, head=want.head, bottom=deepest,
                engagement=engagement, reason=reason,
            )  # fmt: skip

        try:
            found = best(bottom)
            spare = plan.room - plan.grip - GAP_IGNORED  # behind the start of the thread
            return found if found.length - under_head <= spare else best(min(spare, bottom or spare))
        except NoFastenerError as nothing:
            return nothing
        except MissingDataError as missing:
            raise _no_list(screw_thread, want.head, under_head + min(five, available)) from missing

    screw = given
    if screw is None:
        found = pick(grip)
        short = isinstance(found, NoFastenerError) or found.length - grip < five - 0.05
        if short and top is None and want.head != "shaft_end" and washers == "auto" and available >= five:
            # Listed lengths come in steps. A washer often lets the next one up fit without bottoming.
            extra = Washer(thread=screw_thread)
            longer = pick(grip + extra.thickness)
            if extra.outer_diameter <= room and isinstance(longer, Screw):
                gain = longer.length - extra.thickness
                if isinstance(found, NoFastenerError) or gain > found.length + 0.1:
                    found, top, grip = longer, extra, grip + extra.thickness
        if isinstance(found, NoFastenerError) and top is not None and washers == "auto":
            # A wide washer is thinner than a standard one, and that may be all that is missing.
            hole = plan.clamped[0][0].hole
            other = Washer(thread=screw_thread)
            longer = pick(plan.grip + other.thickness)
            covers = (hole.diameter if hole else 0.0) + OVERLAP <= other.outer_diameter <= room
            if covers and isinstance(longer, Screw):
                found, top, grip = longer, other, plan.grip + other.thickness
        if isinstance(found, NoFastenerError):
            raise found
        screw = found
    if bottom is not None and screw.length > grip + bottom + 1e-6:
        raise FastenError(
            f"a {to_inch(screw.length):g} in screw hits the bottom of hole {plan.index}; "
            f"the longest that fits is {to_inch(grip + bottom):.3f} in"
        )
    start = _thread_start(plan, screw, grip)
    engaged = min(screw.length, grip + available) - max(grip, start)
    return _Job(screw, top, None, None, insert, engaged)


def _no_list(screw_thread: str, head: str, needed: float) -> FastenError:
    return FastenError(
        f"no source lists the lengths of {screw_thread} {head} head screws, so none can be chosen. This hole "
        f"needs at least {to_inch(needed):.3f} in ({needed:.1f} mm). Find one your supplier sells and pass "
        f"length=, or use head='socket'"
    )


def _thread_start(plan: _Plan, screw: Screw, grip: float) -> float:
    """Where the thread starts. A plain shank must not reach the nut or thread, or the joint stays loose."""
    try:
        start, shank = screw.thread_start, screw.shank_end
    except MissingDataError:
        return 0.0  # the engagement check reports it
    if shank > grip + screw.info.pitch:
        raise FastenError(
            f"a {to_inch(screw.length):.3f} in ({screw.length:g} mm) screw is not threaded for the first "
            f"{shank:.1f} mm, but at hole {plan.index} the thread starts {grip:.1f} mm below the head. Use a "
            f"shorter screw"
        )
    return start


def _bottom(plan: _Plan, insert: RivetNut | HeatSetInsert | None, screw_thread: str) -> float | None:
    """How far past the start of the thread the tip may go, or None when the hole is open."""
    spare = thread(screw_thread).pitch
    if isinstance(insert, HeatSetInsert):
        depth = insert.hole.depth
        assert depth is not None
        return None if depth >= plan.thread_length else depth - spare / 2
    return plan.thread_length - spare if plan.blind else None


def _insert_for(plan: _Plan, into: str, screw_thread: str) -> RivetNut | HeatSetInsert | None:
    target = plan.target
    assert target is not None
    if target.threaded:
        return None
    material, kind = _material(target.leaf.part), kind_of(target.leaf.part)
    if into == "tapped":
        four = THREADS_MINIMUM * thread(screw_thread).pitch
        if kind in {"plastic", "wood", "composite"}:
            other = "into='insert' or into='nut'" if kind == "plastic" else "into='nut'"
            raise FastenError(f"threads cut in {material or kind} strip; use {other}")
        if kind is None:
            raise FastenError(
                f"nothing says what {material!r}, the material of {target.name}, is, and threads cut in "
                f"plastic strip. Name it as the catalog does, such as '6061-T6', or use into='nut'"
            )
        if plan.thread_length < four - 0.05:
            raise FastenError(
                f"{target.name} is only {plan.thread_length:.1f} mm thick at hole {plan.index}, which gives "
                f"{plan.thread_length / thread(screw_thread).pitch:.1f} threads; four are the least. Use "
                f"into='rivet_nut' or into='nut'"
            )
        return None
    if into == "insert":
        if kind != "plastic":
            what = f"is {material}" if kind else f"is of {material!r}, which nothing says is plastic"
            raise FastenError(f"heat-set inserts need plastic, and {target.name} {what}")
        return choose_insert(plan.thread_length, thread=screw_thread)
    fitted = choose_rivet_nut(plan.thread_length, thread=screw_thread)
    last = _from_head(plan.clamped[-1][1], plan.top, plan.side)[1]
    gap = plan.grip - last
    if gap < fitted.flange_thickness - 0.05:
        raise FastenError(
            f"the flange of a rivet nut stands out from {target.name}, so {plan.clamped[-1][0].name} cannot "
            f"sit flat on it. Mount the parts with gap={fitted.flange_thickness:.1f} (an estimate: the maker "
            f"does not publish the flange thickness), or use into='nut'"
        )
    return fitted


def _screw_cuts(plan: _Plan, job: _Job, screw_thread: str, fit: str) -> list[_Cut]:
    """Holes for one screw: clearance in everything it clamps, and the thread in the last part."""
    size = thread(screw_thread)
    out: list[_Cut] = []
    crossings_ = list({id(c): c for c, _ in plan.clamped if c is not plan.target}.values())
    for crossing in crossings_:
        if crossing.hole is not None:
            _accept(crossing, size.major, screw_thread, plan.index)
            missing = _undrilled_walls(crossing, [w for c, w in plan.clamped if c is crossing], plan)
            if not missing:
                continue
            walls = missing
            hole = crossing.hole
        else:
            walls = [w for c, w in plan.clamped if c is crossing]
            hole = _clearance_for(crossing.leaf, screw_thread, fit)
        out += _cuts(plan, crossing, walls, hole, f"{screw_thread} screw")
    target = plan.target
    if target is not None and not target.threaded:
        if target.hole is not None:
            raise FastenError(
                f"{target.name} already has a {target.hole.diameter:.2f} mm hole here, so it cannot be "
                f"tapped {screw_thread}. Use into='nut', or move the hole"
            )
        hole = job.insert.hole if job.insert else size.hole("tapped")
        wall = min(target.walls, key=lambda w: abs((w[1] if plan.side > 0 else w[0]) - _end(plan)))
        if hole.depth is not None and hole.depth >= wall[1] - wall[0]:
            hole = replace(hole, depth=None)
        what = job.insert.description if job.insert else f"{screw_thread} thread"
        out += _cuts(plan, target, [wall], hole, what)
    return out


def _end(plan: _Plan) -> float:
    return plan.top - plan.side * plan.grip


def _undrilled_walls(crossing: _Crossing, walls: list[Interval], plan: _Plan) -> list[Interval]:
    """Walls that an earlier near-wall hole did not go through."""
    made = _made(crossing.leaf.part)
    if made is None or crossing.hole is None or len(crossing.walls) == 1:
        return []
    return _solid(crossing, walls, plan)


def _solid(crossing: _Crossing, walls: list[Interval], plan: _Plan, width: float = 0.0) -> list[Interval]:
    """The walls with material in the way of something ``width`` wide on the axis of the hole."""
    inverse = crossing.leaf.frame.inverse()
    point, direction = inverse.point(plan.axis.origin), inverse.direction(plan.axis.z_axis)
    part = crossing.leaf.part
    rays = crossings(_mesh(part), np.array([point]), direction)
    if width:
        rays += walls_around(part, point, direction, 0.48 * width)
    return [w for w in walls if any(a < sum(w) / 2 < b for ray in rays for a, b in ray)]


def _accept(crossing: _Crossing, major: float, screw_thread: str, index: int) -> None:
    hole = crossing.hole
    assert hole is not None
    if hole.diameter < major:
        raise FastenError(
            f"{crossing.name} already has a {hole.diameter:.2f} mm hole at hole {index}, too small for "
            f"{screw_thread} ({major:.2f} mm). "
            + (f"It is made for {hole.for_fastener}" if hole.for_fastener else "Use a smaller screw")
        )


def _line(made: MadePart, face: str, x: float, y: float) -> Frame:
    seat = made.faces()[face]
    return Frame.looking(seat.point((x, y, 0.0)), seat.z_axis)


def _merge(cuts: list[_Cut]) -> None:
    """Measure holes right through a part from one side of it, so that copies facing both ways share them."""
    sides: dict[int, str] = {}
    for i, cut in enumerate(cuts):
        made = _made(cut.leaf.part)
        assert made is not None
        if cut.through != "all":
            continue
        side = sides.setdefault(id(made), cut.face)
        line, face = _line(made, cut.face, cut.x, cut.y), made.faces()[side]
        if side != cut.face and abs(_dot(face.z_axis, line.z_axis)) > 0.9999:
            cut.face, (cut.x, cut.y, _) = side, face.inverse().point(line.origin)
        for other in cuts[:i]:
            here = _made(other.leaf.part) is made and (other.face, other.hole) == (cut.face, cut.hole)
            if here and math.hypot(other.x - cut.x, other.y - cut.y) < SAME_HOLE:
                cut.x, cut.y = other.x, other.y


def _refuse_clashes(cuts: list[_Cut]) -> None:
    """Two new holes, or a new and an old one, may not run into each other."""
    planned: dict[int, list[tuple[str, float, float, Hole, Through]]] = {}
    for cut in cuts:
        made = _made(cut.leaf.part)
        assert made is not None
        line = _line(made, cut.face, cut.x, cut.y)
        there = planned.setdefault(id(made), [(h.face, h.x, h.y, h.hole, h.through) for h in made.holes])
        for face, x, y, hole, through in there:
            if face != cut.face and "all" not in {through, cut.through}:
                continue  # each goes through its own wall
            offset, tilt = line.axis_offset(_line(made, face, x, y))
            same = (hole.diameter, hole.thread) == (cut.hole.diameter, cut.hole.thread)
            if tilt > 1 or offset >= (hole.diameter + cut.hole.diameter) / 2 or (same and offset < SAME_HOLE):
                continue
            new, old = (
                f"{h.diameter:.2f} mm {'threaded ' if h.thread else ''}hole" for h in (cut.hole, hole)
            )
            raise FastenError(
                f"a {new} at x={cut.x:.1f}, y={cut.y:.1f} on the {cut.face} of {cut.leaf.path} would run "
                f"into the {old} on its {face} at x={x:.1f}, y={y:.1f}, {offset:.1f} mm away. Move one of "
                f"them. If they are for two places that use the same part, pass only_here=True"
            )
        there.append((cut.face, cut.x, cut.y, cut.hole, cut.through))


def _apply(assembly: Assembly, cuts: list[_Cut], result: Fastening) -> None:
    touched: dict[int, Placed] = {}
    for cut in cuts:
        cut.apply()
        touched[id(_made(cut.leaf.part))] = cut.leaf
    drilled = {cut.leaf.path for cut in cuts}
    places: dict[int, dict[str, set[tuple[str, float, float]]]] = {}
    for cut in cuts:
        spot = (cut.face, round(cut.x, 2), round(cut.y, 2))
        places.setdefault(id(_made(cut.leaf.part)), {}).setdefault(cut.leaf.path, set()).add(spot)
    for copies in places.values():
        first, *rest = copies.values()
        if any(spots != first for spots in rest):
            result.notes.append(
                f"{' and '.join(copies)} are one part drilled in different places, so each copy gets the "
                f"other's holes. Pass only_here=True to make them separate parts"
            )
    for leaf in touched.values():
        uses = _uses(assembly, leaf.part)
        others = [path for path, _ in uses if path not in drilled]
        same_node = any(node is leaf.node and path in others for path, node in uses)
        if others:
            result.also_drilled += others
            result.notes.append(
                f"{leaf.path} is the same part as {', '.join(others)}, so the new holes are in all of them. "
                + ("" if same_node else "Pass only_here=True to make it a separate part")
            )


def _build_screw(builder: _Builder, plan: _Plan, job: _Job, sleeve: bool, threadlocker: bool | None) -> None:
    result, target = builder.result, plan.target
    _lock(plan, job, threadlocker, result)
    last, wall = plan.clamped[-1]
    if job.nut and any((w[1] < wall[0]) if plan.side > 0 else (w[0] > wall[1]) for w in last.walls):
        _note(
            result,
            f"the nuts are inside {last.name}, so only a hole near its open end can be reached. Use "
            f"into='rivet_nut' or into='tapped' elsewhere",
        )
    raised = job.head_washer.thickness if job.head_washer else 0.0
    end = raised + plan.grip
    screw = builder.add(job.screw, "screw", plan.index)
    held = target.leaf if target and not job.insert else None
    first, _ = plan.clamped[0]
    flush = any(abs((w[1] if plan.side > 0 else w[0]) - plan.top) < 0.05 for w in first.walls)
    builder.seat_on_stack(screw, plan, plan.seat(raised), held, touching=flush and job.head_washer is None)
    result.fasteners.append(screw)
    if job.head_washer:
        result.washers.append(builder.slide(job.head_washer, "washer", plan.index, screw, 0.0))
    if job.nut_washer:
        result.washers.append(builder.slide(job.nut_washer, "nutwasher", plan.index, screw, end))
        end += job.nut_washer.thickness
    if job.nut:
        result.nuts.append(builder.slide(job.nut, "nut", plan.index, screw, end, "thread"))
    if job.insert and target:
        result.nuts.append(_build_insert(builder, plan, job.insert, target.leaf))
        builder.assembly.on_shaft(result.nuts[-1]["bore"], screw["axis"], at=end, contact="thread")
    gaps = plan.gaps
    if isinstance(job.insert, RivetNut):  # its flange fills part of the gap in front of it
        rest = [g.length - job.insert.flange_thickness for g in gaps]
        gaps = [
            g if abs(g.start + g.length - plan.grip) > 0.01
            else replace(g, filled=True) if left <= GAP_IGNORED
            else replace(g, length=left)
            for g, left in zip(gaps, rest, strict=True)
        ]  # fmt: skip
    if sleeve:
        for gap in (g for g in gaps if not g.filled):
            tube = spacer(gap.length, job.screw.thread)
            result.supports.append(builder.slide(tube, "sleeve", plan.index, screw, raised + gap.start))
        gaps = [replace(g, filled=True) for g in gaps]
    for crossing, _ in plan.clamped:
        _claim_block(builder, plan, crossing.leaf, screw)
    holder = "nut" if job.nut else (job.insert.description if job.insert else target.name if target else "")
    result.stacks.append(_stack(plan, gaps, job.engagement, holder))


def _claim_block(builder: _Builder, plan: _Plan, leaf: Placed, screw: Node) -> None:
    """Say that a crush block hangs on this screw. It slides in its tube, so nothing else holds it."""
    if not isinstance(leaf.part, CrushBlock) or "/" in leaf.path:
        return
    for name, i in leaf.part.interfaces().items():
        if name.startswith("bore_") and plan.axis.axis_offset(leaf.frame @ i.frame)[0] < ALIGNED:
            node = builder.assembly.nodes[leaf.path]
            builder.assembly.on_shaft(
                node[name], screw["axis"], contact="compress", note="squeezed by the bolt"
            )
            return


def _build_insert(builder: _Builder, plan: _Plan, insert: RivetNut | HeatSetInsert, leaf: Placed) -> Node:
    """Seat a rivet nut or insert in the mouth of its hole, facing the head."""
    mouth = plan.axis.shifted(z=_end(plan))
    ref = builder.ref(leaf, mouth if plan.side > 0 else mouth.flipped())
    if ref is None:
        raise FastenError(f"{leaf.path} exposes no flat face to seat an insert on")
    melted = isinstance(insert, HeatSetInsert)
    node = builder.add(insert, "insert" if melted else "rivetnut", plan.index)
    builder.assembly.mount(node["mount"], ref, contact="press" if melted else "touch")
    return node


def _lock(plan: _Plan, job: _Job, asked: bool | None, result: Fastening) -> None:
    """Decide on threadlocker. A nylon locknut locks itself; a thread in metal needs help."""
    parts = [c.leaf for c, _ in plan.clamped] + ([plan.target.leaf] if plan.target else [])
    near_pc = any(is_polycarbonate(_material(leaf.part)) for leaf in parts)
    unknown = [leaf for leaf in parts if kind_of(leaf.part) is None]
    held = kind_of(plan.target.leaf.part) if plan.target else ""
    if asked is None:
        job.screw.threadlocker = job.nut is None and not near_pc and not unknown and held in {"metal", ""}
    else:
        job.screw.threadlocker = asked
    if near_pc and (job.nut is None or asked):
        _note(result, f"polycarbonate is in this joint and threadlocker cracks it. {_without_locker(plan)}")
    for leaf in unknown:
        _note(
            result,
            f"nothing says what {_material(leaf.part)!r}, the material of {leaf.path}, is. It is treated as "
            f"plastic: a wide washer and no threadlocker. Name it as the catalog does, such as '6061-T6'",
        )
    if job.nut and job.nut.style == "plain" and not job.screw.threadlocker:
        _note(result, "a plain nut shakes loose on a robot; use nut='nylon', or add a second jam nut")


def _without_locker(plan: _Plan) -> str:
    if plan.target is None or not plan.target.threaded:
        return "Use a nylon locknut instead"
    return (
        f"The thread is in {plan.target.name}, so no locknut fits: make the polycarbonate part from "
        f"aluminium, or paint a line across each head and look at the lines before every match"
    )


def _note(result: Fastening, text: str) -> None:
    if text not in result.notes:
        result.notes.append(text)


def _stack(plan: _Plan, gaps: list[Gap], engagement: float, into: str) -> HoleStack:
    layers = []
    for crossing, wall in plan.clamped:
        a, b = _from_head(wall, plan.top, plan.side)
        layers.append(Layer(crossing.name, round(a, 3), round(b - a, 3)))
    return HoleStack(
        plan.index, plan.seat().origin, tuple(layers), tuple(gaps), round(plan.grip, 3), engagement, into
    )


def _explain(result: Fastening, plans: list[_Plan]) -> None:
    hollow = sorted({g.inside for s in result.needs_crush_support for g in s.gaps if g.inside})
    if hollow:
        result.notes.append(
            f"these bolts squeeze the hollow of {', '.join(hollow)}. Pass crush='sleeve' (metal, stays "
            f"tight) or crush='block' (printed)"
        )
    loose = sorted(
        {round(g.length, 1) for s in result.stacks for g in s.gaps if not g.inside and not g.filled}
    )
    if loose:
        result.notes.append(
            f"there is a gap of {', '.join(f'{v:g}' for v in loose)} mm between separate parts in the stack. "
            f"Close it, put a spacer in through=[...], or pass crush='sleeve'"
        )
    if unsure := sorted({p.target.name for p in plans if p.target and p.target.depth_unknown}):
        result.notes.append(
            f"no source gives the depth of the threaded holes in {', '.join(unsure)}. The screws are chosen "
            f"for five threads; measure the hole, then record the depth in the catalog or pass length="
        )
    if any(isinstance(n.item, RivetNut) for n in result.nuts):
        result.notes.append("a rivet nut can spin in its hole when over-tightened; tighten gently")


def _add_blocks(assembly: Assembly, plans: list[_Plan], base: str, margin: float) -> list[Node]:
    """Printed blocks for every tube that a bolt squeezes. Holes close together share one block."""
    wanted: dict[str, tuple[Placed, list[float]]] = {}
    for plan in plans:
        for gap in plan.gaps:
            leaf = next((c.leaf for c, _ in plan.clamped if c.name == gap.inside), None)
            if leaf is None:
                continue
            if not isinstance(leaf.part, RectTube) or "/" in leaf.path:
                raise FastenError(
                    f"a crush block needs a rectangular tube directly in {assembly.name}; {leaf.path} is not "
                    f"one. Use crush='sleeve'"
                )
            along = leaf.frame.inverse().point(plan.axis.origin)[0]
            wanted.setdefault(leaf.path, (leaf, []))[1].append(along)
    out = []
    for path, (leaf, places) in wanted.items():
        tube = leaf.part
        assert isinstance(tube, RectTube)
        for group in _clusters(sorted(places), 3 * margin):
            start = max(0.0, group[0] - margin)
            stop = min(tube.length, group[-1] + margin)
            block = CrushBlock.inside(tube, length=round(stop - start, 2))
            node = assembly.add(block, _free_name(assembly, f"{base}_block"))
            # The tube's start face looks out along -X, so going into the tube is a negative shift.
            inwards = assembly.nodes[path]["start"].shifted(z=-(start + block.length))
            assembly.mount(node["end"], inwards, contact="clear")
            out.append(node)
    return out


def _free_name(assembly: Assembly, base: str) -> str:
    n = 1
    while f"{base}_{n}" in assembly.nodes:
        n += 1
    return f"{base}_{n}"


def _clusters(places: list[float], gap: float) -> list[list[float]]:
    out = [[places[0]]]
    for p in places[1:]:
        if p - out[-1][-1] <= gap:
            out[-1].append(p)
        else:
            out.append([p])
    return out


def rivet(
    assembly: Assembly,
    pattern: Ref,
    through: Sequence[Node | Ref],
    *,
    points: Sequence[tuple[float, float]] | HolePattern | None = None,
    only: Iterable[int] | None = None,
    diameter: str = "3/16",
    body: Literal["aluminum", "all_aluminum", "steel"] = "aluminum",
    head_on: Node | None = None,
    only_here: bool = False,
    name: str | None = None,
) -> Fastening:
    """Rivet parts together through a hole pattern, one wall of each part.

    Works like :func:`fasten`, with blind rivets chosen by grip range. The formed end goes inside the tube.
    Made parts are drilled for the rivet; bought gussets must have a hole the rivet fits.
    """
    if not through:
        raise FastenError(NOTHING_ELSE)
    with _all_or_nothing(assembly, [pattern.node, *through]):
        nodes, chosen = list(through), _points(pattern, points)
        result = Fastening()
        own_has_holes = isinstance(pattern.interface.spec, HolePattern)
        want = _Request("rivet", head_on, True, pattern.node, own_has_holes, named=_named(nodes))
        if only_here:
            for leaf in _gather(assembly, pattern, nodes):
                _split_off(assembly, leaf)
        size = choose_rivet(inch(0.25), diameter=diameter, body=body).hole_range[1]
        surveyed = _survey(
            assembly, pattern, nodes, chosen, only, size, result.notes, named=want.named, near_wall=True
        )
        plans = [_plan(i, axis, found, want) for i, axis, found in surveyed]
        left_out = _left_out(result, zip(plans, (found for _, _, found in surveyed), strict=True))
        rivets, cuts = [], []
        for plan in plans:
            if plan.gaps:
                raise FastenError(_no_gap(assembly, plan))
            item = choose_rivet(plan.grip, diameter=diameter, body=body)
            rivets.append(item)
            for crossing, wall in plan.clamped:
                if crossing.hole is None or _undrilled_walls(crossing, [wall], plan):
                    cuts += _cuts(plan, crossing, [wall], _rivet_hole(item), f"{diameter} rivet")
                else:
                    _accept_rivet(crossing, item, plan.index)
        _merge(cuts)
        _refuse_clashes(cuts)
        _apply(assembly, cuts, result)
        builder = _Builder(assembly, pattern, name, result)
        for plan, item in zip(plans, rivets, strict=True):
            node = builder.add(item, "rivet", plan.index)
            builder.seat_on_stack(node, plan, plan.seat(), None)
            result.fasteners.append(node)
            result.stacks.append(_stack(plan, [], 0.0, ""))
        _tell(assembly, pattern, left_out)
        return result


def _no_gap(assembly: Assembly, plan: _Plan) -> str:
    """Which parts a rivet cannot pull together, and what to do."""
    gap = plan.gaps[0]
    ends = [(c, *_from_head(w, plan.top, plan.side)) for c, w in plan.clamped]
    above = max((e for e in ends if e[2] <= gap.start + SQUARE), key=lambda e: e[2])[0]
    below = min((e for e in ends if e[1] >= gap.start + gap.length - SQUARE), key=lambda e: e[1])[0]
    text = (
        f"there is a {gap.length:.1f} mm gap between {above.name} and {below.name} at hole {plan.index}. A "
        f"rivet cannot pull parts together. Close the gap, or use a screw with a sleeve"
    )
    if inside := next((c for c in (below, above) if "/" in c.name), None):
        text += f". If {inside.name} is not the part you mean, {_by_its_face(assembly, inside.leaf.node)}"
    return text


def _rivet_hole(item: BlindRivet) -> Hole:
    """The team's #9 drill when the rivet allows it, so one drill does screws and rivets."""
    low, high = item.hole_range
    close = thread("10-32").close
    size = close if close is not None and low - 0.01 <= close <= high + 0.01 else low
    return Hole(size, for_fastener=f"{to_inch(item.diameter):.4g} in rivet")


def _accept_rivet(crossing: _Crossing, item: BlindRivet, index: int) -> None:
    hole, (low, high) = crossing.hole, item.hole_range
    assert hole is not None
    if hole.thread or hole.diameter < item.diameter:
        raise FastenError(
            f"{crossing.name} has a {hole.diameter:.2f} mm {'threaded ' if hole.thread else ''}hole at hole "
            f"{index}; this rivet needs {low:.2f} to {high:.2f} mm"
        )
    if hole.diameter > high + 0.05:  # a commercial gusset's 5 mm hole is 0.02 mm over the maker's range
        raise FastenError(
            f"the {hole.diameter:.2f} mm hole in {crossing.name} is too big for this rivet, which needs "
            f"{low:.2f} to {high:.2f} mm. The rivet would sit loose; use a screw and nut"
        )


def mount_and_fasten(
    assembly: Assembly,
    moving: Ref,
    onto: Ref,
    *,
    also_through: Sequence[Node | Ref] = (),
    gap: float = 0.0,
    turn: float = 0.0,
    **options: Any,
) -> Fastening:
    """``assembly.mount(moving, onto)``, then ``fasten`` the two together.

    The hole pattern may be on either face; a threaded pattern is preferred. ``points``, when given, are on
    ``moving``. ``also_through`` names further parts in the stack. Other keywords go to :func:`fasten`.
    """
    with _all_or_nothing(assembly, [moving.node, onto.node, *also_through]):
        assembly.mount(moving, onto, gap=gap, turn=turn)
        specs = [r.interface.spec for r in (moving, onto)]
        first, second = moving, onto
        if options.get("points") is None and isinstance(specs[1], HolePattern):
            threaded = specs[1].hole.thread and not (
                isinstance(specs[0], HolePattern) and specs[0].hole.thread
            )
            if not isinstance(specs[0], HolePattern) or threaded:
                first, second = onto, moving
        return fasten(assembly, first, [second.node, *also_through], **options)
