"""The robot perimeter: a taut string round the frame at bumper height, and what counts as beyond it.

Everything here is flat geometry in the robot's X and Y, in mm.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass, field
from functools import cached_property
from itertools import pairwise

import numpy as np
from numpy.typing import NDArray

Points = NDArray[np.float64]

FLAT = 0.05  # mm: hull corners that bend the outline by less than this are meshing noise
_COMPASS = ("front", "front left", "left", "back left", "back", "back right", "right", "front right")


@dataclass(frozen=True, slots=True)
class Side:
    """One straight side, with the robot on its left when walked from ``start`` to ``end``."""

    start: tuple[float, float]
    end: tuple[float, float]
    round: bool = False  # one facet of a rounded section, which the rules treat as endless tiny sides

    @property
    def length(self) -> float:
        return math.dist(self.start, self.end)

    @property
    def along(self) -> Points:
        return (np.array(self.end) - np.array(self.start)) / self.length

    @property
    def normal(self) -> Points:
        """Unit vector pointing away from the robot."""
        x, y = self.along
        return np.array((y, -x))

    @property
    def name(self) -> str:
        """``"front"``, ``"back left"`` and so on, by the way the side faces."""
        x, y = self.normal
        return _COMPASS[round(math.degrees(math.atan2(y, x)) / 45) % 8]

    def local(self, xy: Points) -> Points:
        """Points as (distance along the side from its start, distance outwards)."""
        offset = np.asarray(xy, dtype=float) - np.array(self.start)
        return np.column_stack((offset @ self.along, offset @ self.normal))

    def point(self, along: float, out: float = 0.0) -> tuple[float, float]:
        x, y = np.array(self.start) + along * self.along + out * self.normal
        return float(x), float(y)


@dataclass(frozen=True)
class Perimeter:
    """A closed convex outline, counter-clockwise from above."""

    corners: Points
    square_off: float = 6.35  # mm: a rounded or chipped corner closer than this to its sharp corner is sharp
    left_out: tuple[tuple[str, float], ...] = ()  # small protrusions ignored, with how far they stick out
    defined_by: tuple[str, ...] = field(default=())  # the parts the string touches

    @property
    def length(self) -> float:
        """The length of the string. This is what a perimeter limit applies to."""
        return float(np.linalg.norm(np.roll(self.corners, -1, axis=0) - self.corners, axis=1).sum())

    @cached_property
    def sides(self) -> tuple[Side, ...]:
        """The straight sides. Tiny facets at a corner, such as a tube's edge radius, are squared off."""
        return _sides(self.corners, self.square_off)

    def out(self, xy: Points) -> Points:
        """Distance of each point beyond the outline, measured to the nearest place on it. 0 inside.

        This is how an extension is measured: the manual's figure rounds the limit at the corners.
        """
        gaps = [
            _to_segment(xy, a, b)
            for a, b in zip(self.corners, np.roll(self.corners, -1, axis=0), strict=True)
        ]
        nearest = np.min(gaps, axis=0)
        return np.where(self.square_out(xy) <= 0, 0.0, nearest)

    def square_out(self, xy: Points) -> Points:
        """Distance beyond the outline measured square to the sides. Negative inside.

        This is how bumpers are measured: 4 in on both faces may meet in a square corner.
        """
        points = np.asarray(xy, dtype=float)
        return np.max([s.local(points)[:, 1] for s in self._hull_sides], axis=0)

    def over(self, xy: Points) -> NDArray[np.int64]:
        """Which side each point is straight out from: its index, -1 past a corner, -2 inside."""
        points = np.asarray(xy, dtype=float)
        result = np.full(len(points), -1, dtype=np.int64)
        inside = np.ones(len(points), dtype=bool)
        for i, side in enumerate(self.sides):
            along, out = side.local(points).T
            inside &= out <= FLAT
            result[(out > FLAT) & (along >= -FLAT) & (along <= side.length + FLAT)] = i
        result[inside] = -2
        return result

    @cached_property
    def _hull_sides(self) -> tuple[Side, ...]:
        return tuple(
            Side(_pair(a), _pair(b))
            for a, b in zip(self.corners, np.roll(self.corners, -1, axis=0), strict=True)
        )


def _pair(p: Points) -> tuple[float, float]:
    return float(p[0]), float(p[1])


def _to_segment(xy: Points, a: Points, b: Points) -> Points:
    points, ab = np.asarray(xy, dtype=float), b - a
    t = np.clip((points - a) @ ab / float(ab @ ab), 0, 1)
    return np.linalg.norm(points - a - t[:, None] * ab, axis=1)


def convex_outline(xy: Points) -> Points:
    """Corners of the smallest convex outline round some points, counter-clockwise."""
    from scipy.spatial import ConvexHull, QhullError

    points = np.unique(np.round(np.asarray(xy, dtype=float), 6), axis=0)
    try:
        corners = points[ConvexHull(points).vertices]
    except (QhullError, ValueError) as problem:
        raise ValueError("these points lie on one line, so they have no outline") from problem
    keep = list(range(len(corners)))
    while len(keep) > 3:  # drop corners that barely bend the outline
        bend = [
            _to_segment(corners[[keep[i]]], corners[keep[i - 1]], corners[keep[(i + 1) % len(keep)]])[0]
            for i in range(len(keep))
        ]
        flattest = int(np.argmin(bend))
        if bend[flattest] > FLAT:
            break
        keep.pop(flattest)
    return corners[keep]


def _sides(corners: Points, square_off: float) -> tuple[Side, ...]:
    """Join tiny facets into sharp corners, and mark the facets of real curves."""
    n = len(corners)
    edges = [Side(_pair(corners[i]), _pair(corners[(i + 1) % n])) for i in range(n)]
    short = [e.length <= 4 * square_off for e in edges]
    if all(short) or not any(short):
        return tuple(Side(e.start, e.end, round=all(short) and n > 8) for e in edges)
    first = next(i for i in range(n) if not short[i])
    order = [(first + i) % n for i in range(n)]
    out: list[list] = []  # [start, end, round]
    i = 0
    while i < n:
        e = edges[order[i]]
        if not short[order[i]]:
            out.append([np.array(e.start), np.array(e.end), False])
            i += 1
            continue
        run = []
        while i < n and short[order[i]]:
            run.append(edges[order[i]])
            i += 1
        following = edges[order[i % n]]
        corner = _meet(out[-1][0], out[-1][1], np.array(following.start), np.array(following.end))
        chain = np.array([run[0].start, *[r.end for r in run]])
        if corner is not None and _chain_distance(corner, chain) <= square_off:
            out[-1][1] = corner
            if i < n:
                edges[order[i]] = Side(_pair(corner), following.end)
            else:
                out[0][0] = corner
        else:
            curved = len(run) > 2
            out.extend([np.array(r.start), np.array(r.end), curved] for r in run)
    return tuple(Side(_pair(a), _pair(b), round=c) for a, b, c in out)


def _meet(a: Points, b: Points, c: Points, d: Points) -> Points | None:
    """Where line a-b meets line c-d."""
    u, v = b - a, d - c
    cross = float(u[0] * v[1] - u[1] * v[0])
    if abs(cross) < 1e-9 * float(np.linalg.norm(u) * np.linalg.norm(v)):
        return None
    w = c - a
    return a + u * float(w[0] * v[1] - w[1] * v[0]) / cross


def _chain_distance(point: Points, chain: Points) -> float:
    return min(float(_to_segment(point[None], a, b)[0]) for a, b in pairwise(chain))


def merge(intervals: Sequence[tuple[float, float]], tol: float = 1e-3) -> list[tuple[float, float]]:
    """Overlapping or touching intervals joined together, in order."""
    out: list[tuple[float, float]] = []
    for low, high in sorted(intervals):
        if out and low <= out[-1][1] + tol:
            out[-1] = (out[-1][0], max(out[-1][1], high))
        else:
            out.append((low, high))
    return out
