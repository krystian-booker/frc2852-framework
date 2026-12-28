"""Measuring bumpers: how much of the perimeter they cover, and what a cut through them shows.

Each side of the perimeter is walked from end to end. Along it, ``t`` is the distance from the side's start,
``n`` the distance outwards from the perimeter, and ``z`` the height above the floor.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass
from functools import cached_property
from itertools import pairwise
from typing import Literal

import numpy as np

from frccad.core import geometry
from frccad.core.assembly import Placed
from frccad.rules.perimeter import Perimeter, Points, Side, merge
from frccad.rules.robot import CannotJudgeError, RobotView, paths, points

SAMPLE = 25.0  # mm between the cuts used to measure a bumper's section
CORNER_STEP = 3.5  # mm: the most between two heights at which a corner is measured
JOINT_GAP = 1.0  # mm: foam pieces closer than this count as touching
BEHIND = 0.5  # mm: material no further out than this belongs to the far side of the robot
INSIDE = 0.005  # mm: how close to a change in the outline the depth is read


Stretch = tuple[float, float]  # the lower and upper height of something


class Section:
    """What an upright plane cuts from some parts, measured outwards from ``origin``.

    ``bridge`` is the widest break that still leaves two pieces counted as one. A break is never counted as
    material.
    """

    def __init__(self, cuts: list[Points], origin: Points, outwards: Points, bridge: float) -> None:
        ends = [(c, (c - origin) @ outwards) for c in cuts]
        near = [(c[keep], out[keep]) for c, out in ends if (keep := out.max(axis=1) > BEHIND).any()]
        out = np.concatenate([out.ravel() for _, out in near])
        z = np.concatenate([c[:, :, 2].ravel() for c, _ in near])
        self.inner, self.outer = float(out.min()), float(out.max())
        self.bottom, self.top = float(z.min()), float(z.max())
        self.bridge = bridge
        # The outline is made of straight lines, so between two of these heights the depth changes evenly.
        steps = [(a + INSIDE, b - INSIDE) for a, b in pairwise(np.unique(z)) if b - a > 4 * INSIDE]
        self._profile = [
            (float(a), float(b), *(self._deepest(_spans(cuts, origin, outwards, h)) for h in (a, b)))
            for a, b in steps
        ]
        self.voids = self.thin(JOINT_GAP, self.bottom, self.top)  # heights that hold nothing

    def _deepest(self, spans: list[Stretch]) -> float:
        """The deepest piece at one height."""
        deepest = depth = 0.0
        end = -math.inf
        for a, b in spans:
            if b > BEHIND:
                depth = b - a + (depth if a - end <= self.bridge else 0.0)
                deepest, end = max(deepest, depth), b
        return deepest

    @property
    def depth(self) -> float:
        """The depth where it is deepest."""
        return max((d for *_, a, b in self._profile for d in (a, b)), default=0.0)

    @property
    def height(self) -> float:
        """The height of the tallest piece."""
        tallest = height = 0.0
        at = self.bottom
        for low, high in [*self.voids, (self.top, self.top)]:
            height += low - at
            tallest, at = max(tallest, height), high
            if high - low > self.bridge:
                height = 0.0
        return tallest

    def thin(self, least: float, low: float, high: float) -> list[Stretch]:
        """The stretches between two heights where the material is less than ``least`` deep."""
        found = [(low, self.bottom), (self.top, high)]
        for a, b, deep_a, deep_b in self._profile:
            if min(deep_a, deep_b) >= least:
                continue
            part = min(1.0, (least - min(deep_a, deep_b)) / max(abs(deep_b - deep_a), 1e-9)) * (b - a)
            found.append((a, a + part) if deep_a <= deep_b else (b - part, b))
        inside = [(max(a, low), min(b, high)) for a, b in found if min(b, high) > max(a, low)]
        return [(a, b) for a, b in merge(inside, tol=6 * INSIDE) if b - a > JOINT_GAP]

    def shallow(self, least: float, low: float, high: float) -> list[Stretch]:
        """Stretches that are too thin, and too tall to be the hollow where two round pieces touch.

        Two circles of diameter D that touch are less than d deep over a height of D - sqrt(D^2 - d^2).
        """
        across = max(self.depth, least)
        hollow = across - math.sqrt(across**2 - least**2)
        found = self.thin(least, max(low, self.bottom), min(high, self.top))
        return [(a, b) for a, b in found if b - a > hollow + JOINT_GAP]


@dataclass(frozen=True, slots=True)
class Cut:
    """What one vertical cut, square to a side, passes through."""

    side: int
    t: float
    padding: Section | None
    backing: Section | None


@dataclass(frozen=True, slots=True)
class Gap:
    """A stretch of one side with no padding in front of it."""

    side: int
    start: float
    end: float

    @property
    def length(self) -> float:
        return self.end - self.start


@dataclass(frozen=True, slots=True)
class Corner:
    """The foam met when walking out from a corner of the perimeter, halfway between its two sides."""

    at: tuple[float, float]
    name: str
    padding: float  # unbroken foam beyond the backing, at the height where there is most
    sections: tuple[Section, ...]  # just to the left and to the right of the corner's line


class _Triangles:
    """The surface of some parts in world coordinates."""

    def __init__(self, parts: Sequence[Placed]) -> None:
        import trimesh

        meshes = []
        for p in parts:
            m = geometry.mesh(p.part)
            meshes.append(trimesh.Trimesh(p.frame.points(m.vertices), m.faces, process=False))
        self.meshes = meshes

    def cut(self, origin: Points, normal: Points) -> list[Points]:
        """Line segments, one array of shape (n, 2, 3) per part, where a plane cuts the surface."""
        import trimesh

        cuts = [trimesh.intersections.mesh_plane(m, normal, origin) for m in self.meshes]
        return [np.asarray(c) for c in cuts if len(c)]

    def kept(self, planes: Sequence[tuple[Points, Points]]) -> list[Points]:
        """Triangles (n, 3, 3) of the surface on the positive side of every (origin, normal) plane."""
        import trimesh

        out = []
        for m in self.meshes:
            v, f = m.vertices, m.faces
            for origin, normal in planes:
                if len(f):
                    v, f = trimesh.intersections.slice_faces_plane(v, f, normal, origin)[:2]
            if len(f):
                out.append(np.asarray(v)[np.asarray(f)])
        return out


class BumperMap:
    """All bumper measurements of one robot. Each is made once, when first asked for."""

    def __init__(self, robot: RobotView) -> None:
        self.robot = robot
        self.outline: Perimeter = robot.perimeter
        self.sides: tuple[Side, ...] = self.outline.sides
        self.padding = robot.tagged("bumper_padding")
        self.backing = robot.tagged("bumper_backing")
        self.hard = [p for p in robot.bumpers if p not in self.padding and "bumper_cover" not in p.tags]
        if not robot.bumpers:
            raise CannotJudgeError(
                "this robot has no bumpers in the model",
                "add them, tagged bumper_padding, bumper_backing, bumper_cover, and bumper for other "
                "hard parts",
            )
        if not self.padding:
            raise CannotJudgeError(
                "no part is tagged as bumper padding", "add tags={'bumper_padding'} to the foam parts"
            )
        self._padding = _Triangles(self.padding)
        self._backing = _Triangles(self.backing)
        self._hard = _Triangles(self.hard)
        # The inspection tolerance on bumper sizes, for a break between two pieces.
        self.bridge = max(JOINT_GAP, robot.zone_at_inspection[0] - robot.zone[0])

    @cached_property
    def covered(self) -> list[list[tuple[float, float]]]:
        """For each side, the stretches that have padding in the bumper zone."""
        bottom, top = self.robot.zone
        up = np.array((0.0, 0.0, 1.0))
        out = []
        for side in self.sides:
            outwards = np.array((*side.normal, 0.0))
            planes = [
                (up * (bottom + 0.05), up),
                (up * (top - 0.05), -up),
                (np.array((*side.start, 0.0)), outwards),
            ]
            stretches = []
            for triangles in self._padding.kept(planes):
                t = side.local(triangles.reshape(-1, 3)[:, :2])[:, 0].reshape(-1, 3)
                stretches += [(float(a), float(b)) for a, b in zip(t.min(axis=1), t.max(axis=1), strict=True)]
            inside = [(max(a, 0.0), min(b, side.length)) for a, b in stretches if b > 0 and a < side.length]
            out.append(merge(inside, tol=0.05))
        return out

    @cached_property
    def gaps(self) -> list[Gap]:
        """Every stretch of the perimeter without padding, by side."""
        out = []
        for i, side in enumerate(self.sides):
            at = 0.0
            for start, end in [*self.covered[i], (side.length, side.length)]:
                if start - at > 0.1:
                    out.append(Gap(i, at, start))
                at = max(at, end)
        return out

    @cached_property
    def cuts(self) -> list[Cut]:
        """Vertical cuts about every 25 mm along all covered stretches."""
        out: list[Cut] = []
        for i, side in enumerate(self.sides):
            for start, end in self.covered[i]:
                if end - start < 4:
                    continue
                count = max(3, math.ceil((end - start) / SAMPLE))
                # The odd offset keeps cuts off part ends, where a plane would lie in a face.
                along, outwards = (np.array((*v, 0.0)) for v in (side.along, side.normal))
                row = []
                for t in np.linspace(start + 1.37, end - 1.41, count):
                    origin = np.array((*side.point(float(t)), 0.0))
                    found = [
                        self._section(m, origin, along, outwards) for m in (self._padding, self._backing)
                    ]
                    row.append(Cut(i, float(t), *found))
                _forget_holes([c.backing for c in row])
                out += row
        return out

    def _section(self, parts: _Triangles, origin: Points, normal: Points, outwards: Points) -> Section | None:
        lines = parts.cut(origin, normal)
        if not any((((c - origin) @ outwards) > BEHIND).any() for c in lines):
            return None
        return Section(lines, origin, outwards, self.bridge)

    def sections(self, material: Literal["padding", "backing"]) -> list[tuple[Cut, Section]]:
        """Every cut that passes through the material, with what it shows there."""
        return [(c, e) for c in self.cuts if (e := getattr(c, material)) is not None]

    def reach(self, parts: Sequence[Placed]) -> tuple[float, Placed]:
        """The furthest any of these parts gets from the perimeter, measured square to it, and which part."""
        far = {p.path: float(self.outline.square_out(points(p)[:, :2]).max()) for p in parts}
        worst = max(parts, key=lambda p: far[p.path])
        return far[worst.path], worst

    @cached_property
    def corners(self) -> list[Corner]:
        """The foam at every real corner of the perimeter. Rounded sections have none."""
        out = []
        for i, side in enumerate(self.sides):
            following = self.sides[(i + 1) % len(self.sides)]
            straight = float(side.normal @ following.normal) > math.cos(math.radians(10))
            if straight or (side.round and following.round):
                continue
            out.append(self._corner(side, following))
        return out

    def _corner(self, side: Side, following: Side) -> Corner:
        outwards = side.normal + following.normal
        outwards = np.array((*(outwards / np.linalg.norm(outwards)), 0.0))
        across = np.array((-outwards[1], outwards[0], 0.0))
        corner = np.array((*side.end, 0.0))
        low, high = self.robot.zone[0] + 1.03, self.robot.zone[1] - 1.07
        heights = np.linspace(low, high, math.ceil((high - low) / CORNER_STEP) + 1)
        runs = np.full((2, len(heights)), 0.0)
        sections = []
        # Two cuts, just either side of the corner line, because mitred foam meets exactly on it.
        for k, shift in enumerate((-0.5, 0.5)):
            origin = corner + shift * across
            foam, hard = (m.cut(origin, across) for m in (self._padding, self._hard))
            sections.append(self._section(self._padding, origin, across, outwards))
            for j, z in enumerate(heights):
                solid = [i for i in _spans(hard, origin, outwards, z) if i[1] > 0 and i[0] < 100]
                start = max([0.0, *(end for _, end in solid)])
                run = [end for low, end in _spans(foam, origin, outwards, z) if low <= start + JOINT_GAP]
                runs[k, j] = max([0.0, *(end - start for end in run)])
        return Corner(
            (float(corner[0]), float(corner[1])),
            f"{side.name}/{following.name}",
            float(runs.min(axis=0).max()),
            tuple(s for s in sections if s),
        )

    def names(self) -> tuple[str, ...]:
        return paths(self.robot.bumpers)


def _forget_holes(row: list[Section | None]) -> None:
    """Drop the voids that only one cut of a row shows: a bolt hole is not a missing strip of backing."""
    voids = [s.voids if s else [] for s in row]
    for i, section in enumerate(row):
        if section:
            beside = [v for near in voids[max(i - 1, 0) : i] + voids[i + 1 : i + 2] for v in near]
            section.voids = [(a, b) for a, b in voids[i] if any(a < d and c < b for c, d in beside)]


def _spans(cuts: list[Points], origin: Points, outwards: Points, z: float) -> list[tuple[float, float]]:
    """Where a level line at height ``z`` is inside the cut material, as distances from ``origin``."""
    spans = []
    for lines in cuts:
        s = (lines - origin) @ outwards
        h = lines[:, :, 2]
        crosses = (h[:, 0] - z) * (h[:, 1] - z) < 0
        if not crosses.any():
            continue
        s, h = s[crosses], h[crosses]
        at = np.sort(s[:, 0] + (z - h[:, 0]) / (h[:, 1] - h[:, 0]) * (s[:, 1] - s[:, 0]))
        spans += [(float(a), float(b)) for a, b in zip(at[::2], at[1::2], strict=False)]
    return merge(spans, tol=JOINT_GAP)
