"""Carry a game piece of any shape through a mechanism, and see what it touches on the way.

    from frccad.rules.carry import Stop, carry, story, touched

    steps = carry(robot, game_piece(2026, "FUEL"), [
        Stop("pickup", at=Frame.at(inch(29), 0, inch(5))),         # on the floor, in front of the robot
        Stop("pickup", at=Frame.at(inch(23), 0, inch(5))),         # straight in to here
        Stop("high_shelf", held_by="lift/claw/back_plate"),        # up, wherever that part takes it
    ])
    print(story(steps))                                            # one line for each change
    assert set(touched(steps)) <= {"lift/claw/left_wheel", "lift/claw/right_wheel"}

It moves shapes and nothing else. It does not know whether the wheels grip, or whether the piece would fall:
for that see ``docs/guides/simulation.md``, or try it with a real one.

To carry the piece past the field, put the robot and the field element in one assembly, with the robot on a
:class:`~frccad.core.assembly.Joint` if it has to drive. Everything in the assembly counts, apart from game
pieces that are drawn in it. The carpet is not a part, so nothing here notices a piece that is below it.
"""

from __future__ import annotations

import math
from collections.abc import Iterator, Mapping, Sequence
from dataclasses import dataclass
from functools import cached_property
from itertools import groupby, pairwise
from typing import Any

import numpy as np
from numpy.typing import NDArray
from scipy.spatial import KDTree
from scipy.spatial.transform import Rotation

from frccad.checks.interference import MESH_TOLERANCE, find_overlaps
from frccad.core.assembly import Assembly, Placed
from frccad.core.frames import Frame
from frccad.core.geometry import mesh
from frccad.core.part import LOD, Part
from frccad.rules.field import GamePiece
from frccad.units import to_inch

TOUCH = 2 * MESH_TOLERANCE  # mm: two meshes this close may be touching, because each is a little off
LOOKS = 16  # rough looks at each leg, to see how far things move in it


@dataclass(frozen=True, slots=True)
class Stop:
    """Where the piece is at one moment, and the pose of the mechanism then.

    Between two stops the joints turn evenly. The piece goes straight to ``at``, or it goes along with the
    part ``held_by``, such as a plate of the claw. Without a ``pose`` the mechanism stays as it was.
    """

    pose: str | Mapping[str, float] | None = None
    at: Frame | None = None
    held_by: str = ""


@dataclass(frozen=True, slots=True)
class Step:
    """One small step of the way. ``leg`` is 1 on the way from the first stop to the second.

    ``touches`` maps the path of each part to how deep it is inside the piece at the deepest place, in mm, and
    0 when they only touch. A real piece gives way there, or it stops.
    """

    leg: int
    at: Frame
    pose: Mapping[str, float]
    touches: Mapping[str, float]


def carry(robot: Assembly, piece: Part, stops: Sequence[Stop], *, step: float = 5.0) -> list[Step]:
    """Move a piece from stop to stop, and look at everything it touches after each ``step`` mm.

    Neither the piece nor a part of the robot moves more than about ``step`` mm between two looks, so the
    deepest place may be missed by that much. A part that cannot be compared raises ``UncheckedPairError``.
    """
    if len(stops) < 2 or stops[0].at is None or stops[0].held_by:
        raise ValueError("give two stops or more, and say with at=Frame.at(x, y, z) where the piece starts")
    look = _Look(piece)
    pose, here = robot.pose(stops[0].pose), stops[0].at
    steps: list[Step] = []
    for leg, stop in enumerate(stops[1:], 1):
        way = _Way(robot, pose, robot.pose(stop.pose) if stop.pose is not None else pose, here, stop)
        moments = np.linspace(0, 1, look.steps_needed(way, step) + 1)
        for t in map(float, moments[0 if leg == 1 else 1 :]):
            parts = robot.parts(way.pose(t))
            place = way.at(t, parts)
            found = sorted(look.touching(place, parts), key=lambda item: -item[1])
            steps.append(Step(leg, place, way.pose(t), dict(found)))
        pose, here = way.pose(1.0), way.at(1.0)
    return steps


def touched(steps: Sequence[Step]) -> dict[str, float]:
    """Every part that was touched on the way, with the deepest that it ever was in the piece, in mm."""
    out: dict[str, float] = {}
    for s in steps:
        for path, deep in s.touches.items():
            out[path] = max(out.get(path, 0.0), deep)
    return dict(sorted(out.items(), key=lambda item: -item[1]))


def story(steps: Sequence[Step]) -> str:
    """What happens on the way, in inches: a line for each stretch where the piece touches the same parts."""
    lines = []
    for (leg, _), group in groupby(steps, key=lambda s: (s.leg, frozenset(s.touches))):
        same = list(group)
        parts = ", ".join(
            f"{path} ({f'{to_inch(deep):.2f} in deep' if deep else 'only touching'})"
            for path, deep in touched(same).items()
        )
        first, last = _in_inches(same[0].at), _in_inches(same[-1].at)
        lines.append(f"leg {leg}, {first} to {last}: {parts or 'nothing'}")
    return "\n".join(lines)


def _in_inches(place: Frame) -> str:
    return f"({', '.join(f'{round(to_inch(v), 1) + 0.0:.1f}' for v in place.origin)})"


class _Way:
    """One leg: the pose and the place of the piece at every moment from 0 to 1."""

    def __init__(
        self,
        robot: Assembly,
        start: Mapping[str, float],
        end: Mapping[str, float],
        here: Frame,
        stop: Stop,
    ) -> None:
        if (stop.at is None) == (not stop.held_by):
            raise ValueError("every stop after the first needs either at= or held_by=")
        self.robot, self.start, self.end, self.stop, self.here = robot, start, end, stop, here
        self.leaders = [name for name, joint in robot.joints().items() if joint.follows is None]
        self.held = here
        if stop.held_by:
            self.held = self._holder(robot.parts(start)).inverse() @ here

    def _holder(self, parts: Sequence[Placed]) -> Frame:
        found = next((p.frame for p in parts if p.path == self.stop.held_by), None)
        if found is None:
            inside = [p.path for p in parts if p.path.startswith(f"{self.stop.held_by}/")]
            some = ", ".join(inside[:6] or [p.path for p in parts][:6])
            raise KeyError(
                f"held_by must be the path of one part, not {self.stop.held_by!r}, such as: {some}"
            )
        return found

    def pose(self, t: float) -> dict[str, float]:
        return self.robot.pose({n: self.start[n] + t * (self.end[n] - self.start[n]) for n in self.leaders})

    def at(self, t: float, parts: Sequence[Placed] | None = None) -> Frame:
        if self.stop.at is None:
            return self._holder(parts or self.robot.parts(self.pose(t))) @ self.held
        return _between(self.here, self.stop.at, t)


def _between(a: Frame, b: Frame, t: float) -> Frame:
    """Straight from one place to another, turning evenly about one axis."""
    turn = Rotation.from_matrix((a.inverse() @ b).matrix[:3, :3]).as_rotvec()
    matrix = np.eye(4)
    matrix[:3, :3] = a.matrix[:3, :3] @ Rotation.from_rotvec(t * turn).as_matrix()
    matrix[:3, 3] = (1 - t) * np.array(a.origin) + t * np.array(b.origin)
    return Frame(matrix)


class _Shape:
    """One part in its own coordinates: the corners of its box, and a closed solid made from its mesh."""

    def __init__(self, part: Part) -> None:
        import manifold3d

        low, high = part.bounds()
        self.corners = np.array([[(low, high)[k >> axis & 1][axis] for axis in range(3)] for k in range(8)])
        self.mesh = mesh(part, LOD.MECHANICAL, MESH_TOLERANCE)
        data = manifold3d.Mesh64(self.mesh.vertices, self.mesh.faces.astype(np.uint64)).merge(1e-4)
        try:
            solid = manifold3d.Manifold(data)
        except manifold3d.ManifoldError:
            solid = None
        self.solid: Any = None if solid is None or solid.is_empty() else solid  # None: the mesh has gaps


class _Look:
    """The piece, and every part that it was compared with."""

    def __init__(self, piece: Part) -> None:
        self.piece = piece
        self._shapes: dict[int, _Shape] = {}  # by the part object, which an assembly keeps
        self.body = self.shape(piece)
        self.width = float(np.ptp(self.body.corners, axis=0).max())

    def shape(self, part: Part) -> _Shape:
        if id(part) not in self._shapes:
            self._shapes[id(part)] = _Shape(part)
        return self._shapes[id(part)]

    def steps_needed(self, way: _Way, step: float) -> int:
        """How many steps a leg needs, so that nothing moves further than ``step`` in one of them."""
        where = []
        for t in np.linspace(0, 1, LOOKS + 1):
            parts = way.robot.parts(way.pose(float(t)))
            moving = [p for p in parts if p.moves_with]
            places = [p.frame.points(self.shape(p.part).corners) for p in moving]
            where.append(np.array([*places, way.at(float(t), parts).points(self.body.corners)]))
        far = sum(np.linalg.norm(b - a, axis=2) for a, b in pairwise(where))
        return max(1, math.ceil(float(np.max(far)) / step - 1e-9))

    def touching(self, at: Frame, parts: Sequence[Placed]) -> Iterator[tuple[str, float]]:
        box = at.points(self.body.corners)
        low, high = box.min(axis=0) - TOUCH, box.max(axis=0) + TOUCH
        for p in parts:
            if isinstance(p.part, GamePiece):
                continue
            corners = p.frame.points(self.shape(p.part).corners)
            if (corners.min(axis=0) > high).any() or (corners.max(axis=0) < low).any():
                continue
            if (deep := self._depth(at, p)) is not None:
                yield p.path, deep

    def _depth(self, at: Frame, other: Placed) -> float | None:
        """How deep another part is in the piece. None when they do not touch."""
        mine, theirs = self.body.solid, self.shape(other.part).solid
        if mine is None or theirs is None:  # the exact solids decide, or this raises UncheckedPairError
            me = Placed("the piece", self.piece, at, other.node, (), frozenset())
            return next((o.depth for o in find_overlaps([me, other], pairs=[(0, 1)])), None)
        theirs = theirs.transform((at.inverse() @ other.frame).matrix[:3, :])
        both = mine ^ theirs
        if both.volume() <= 0 or both.surface_area() <= 0:
            return 0.0 if mine.min_gap(theirs, 2 * TOUCH) <= TOUCH else None
        points = both.refine_to_length(max(2.0, self.width / 40)).to_mesh64().vert_properties
        # A piece that is wholly inside a part has all these points on its own surface: use the mean then.
        mean = 2 * both.volume() / both.surface_area()
        deepest = max(mean, float(self._below(np.asarray(points)[:, :3]).max()))
        return deepest if deepest > TOUCH else 0.0

    def _below(self, points: NDArray[np.float64]) -> NDArray[np.float64]:
        """How far below the piece's surface each of some points in it is."""
        if self._planes is None:
            return self._surface.query(points)[0]
        normal, offset = self._planes
        return (offset - points @ normal.T).min(axis=1)

    @cached_property
    def _planes(self) -> tuple[NDArray[np.float64], NDArray[np.float64]] | None:
        """The planes of its faces. None for a piece with a hollow, where they are not all of its surface."""
        solid = self.body.solid
        if solid.hull().volume() > solid.volume() * (1 + 1e-6):
            return None
        a, b, c = np.moveaxis(self.body.mesh.vertices[self.body.mesh.faces], 1, 0)
        normal = np.cross(b - a, c - a)
        size = np.linalg.norm(normal, axis=1)
        normal, a = normal[size > 1e-9] / size[size > 1e-9, None], a[size > 1e-9]
        planes = np.unique(np.column_stack([normal, np.einsum("ij,ij->i", normal, a)]).round(6), axis=0)
        return planes[:, :3], planes[:, 3]

    @cached_property
    def _surface(self) -> KDTree:
        """Points all over the piece, about 1 mm apart. A depth from them is right to about 0.5 mm."""
        fine = self.body.solid.refine_to_length(max(1.0, self.width / 300)).to_mesh64()
        return KDTree(np.asarray(fine.vert_properties)[:, :3])
