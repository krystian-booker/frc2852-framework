"""Checks on moving parts: joint limits, collisions between poses, clearance and hard stops.

Travel is searched, not just sampled. For each pair of parts that move relative to each other, the gap at
the middle of a stretch of travel is compared with the furthest any point can move before the stretch ends.
If the gap is larger, nothing can touch in that stretch and it is done. If not, the stretch is halved and
looked at again. Steps are therefore large in open space and small near a problem, and the report states the
largest overlap that could still hide between the last samples::

    from frccad.checks.suite import summary, validate

    print(summary(validate(robot, only=["motion"])))
"""

from __future__ import annotations

import math
from collections import defaultdict
from collections.abc import Iterator, Mapping, Sequence
from dataclasses import dataclass, field, replace
from itertools import combinations, product
from typing import Any
from weakref import WeakKeyDictionary

import numpy as np
from numpy.typing import NDArray

from frccad.checks.context import Context
from frccad.checks.findings import Finding, Method, check, error, info, unresolved, warning
from frccad.checks.geometry import (
    SAME_AXIS,
    Model,
    category_of,
    counted,
    end_of,
    listed,
    mesh_tree,
    model_of,
    parts_at,
)
from frccad.checks.interference import UncheckedPairError, intended_contacts, near_pairs
from frccad.core.assembly import Assembly, Joint, Placed
from frccad.core.frames import Frame
from frccad.core.part import Origin
from frccad.team.profile import Accuracy, TeamProfile

SIMPLIFY = 0.25  # mm by which the meshes used for measuring gaps may differ from the real surface
REAL_CLASH = 0.5  # mm of mean depth at which a mesh overlap is certain enough to stop searching a stretch
FINEST = 0.5  # mm of movement either side of the last samples, for one joint
FINEST_TWO = 5.0  # the same for two joints at once, where the number of samples grows with the square
FIRST_STEP = 40.0  # mm of movement either side of the first samples
PAIR_EFFORT = 240  # gap measurements spent on one pair of parts before its remaining steps are accepted
SLIDING_EFFORT = 60  # the same for parts that are close together from the start and slide past each other
JOINT_EFFORT = 20_000  # measurements spent on one joint before the rest is reported as not checked
MOST_JOINT_PAIRS = 12
FULL_TURN = 360.0
ROUND = (
    2.5  # mm: a part this close to round about its axis is the same at every angle, for two joints at once
)
SWEPT_STEPS = 8  # positions of each joint used to bound the space that a part sweeps
STOP_GAP = 0.5  # mm: a stop this close at the end of travel counts as touching
OVERTRAVEL = {"revolute": 10.0, "prismatic": 25.0}  # how far past its limit a stop is looked for. Estimated.
# Catalog categories of things that break, or jam, when an arm lands on them. They are never the hard stop.
NO_STOP = frozenset(
    {
        "motor", "motor_controller", "gearbox", "gear_stage", "swerve_module", "electrical", "sensor",
        "encoder", "battery", "belt", "chain",
    }
)  # fmt: skip


# Where parts are at any joint value -------------------------------------------------------------------------


class Kinematics:
    """Positions and speeds at any joint value, without walking the assembly tree again.

    ``pose = home + sum(slope x change)`` for the joints, and one matrix for each chain of joints. The
    result is compared with the real assembly once, so an error here cannot pass unnoticed.
    """

    def __init__(self, model: Model) -> None:
        self.model = model
        self.assembly: Assembly = model.assembly
        self.joints: dict[str, Joint] = self.assembly.joints()
        self.home = self.assembly.pose()
        self.free = [name for name, j in self.joints.items() if j.follows is None]
        self.parts = model.at("home")
        frames = {p.path: p.frame for p in parts_at(self.assembly, self.home)}
        self.axes: dict[str, Frame] = {}
        for prefix, join in self.assembly.all_joins():
            if join.joint is not None:
                base = end_of(prefix, join.fixed)
                self.axes[prefix + join.joint.name] = frames[base.path] @ base.frame
        self.slopes: dict[str, dict[str, float]] = {}
        base = {f: self.home[f] for f in self.free}
        for f in self.free:
            moved = self.assembly.pose({**base, f: base[f] + 1.0})
            self.slopes[f] = {j: moved[j] - self.home[j] for j in self.joints}
        self._verify()

    def values(self, change: Mapping[str, float]) -> dict[str, float]:
        """The full pose after moving some free joints to new values. The rest stay at home."""
        out = dict(self.home)
        for f, value in change.items():
            for j, slope in self.slopes[f].items():
                out[j] += slope * (value - self.home[f])
        return out

    def carry(self, chain: tuple[str, ...], pose: Mapping[str, float]) -> Frame:
        """How far a chain of joints has moved its parts from home."""
        out = Frame.identity()
        for j in chain:
            axis = self.axes[j]
            out = out @ axis @ self.joints[j].motion(pose[j] - self.home[j]) @ axis.inverse()
        return out

    def place(self, part: Placed, pose: Mapping[str, float]) -> Placed:
        return replace(part, frame=self.carry(part.moves_with, pose) @ part.frame)

    def reach(self, part: Placed, joint: str, pose: Mapping[str, float] | None = None) -> float:
        """The furthest any point of a part is from a joint's axis, in mm."""
        values = pose or self.home
        points = self.place(part, values).frame.points(self.model.outline(part.part))
        axis = self._axis_at(part.moves_with, joint, values)
        return float(np.hypot(*axis.inverse().points(points)[:, :2].T).max())

    def _axis_at(self, chain: tuple[str, ...], joint: str, pose: Mapping[str, float]) -> Frame:
        before = chain[: chain.index(joint)] if joint in chain else ()
        return self.carry(before, pose) @ self.axes[joint]

    def _verify(self) -> None:
        change = {}
        for f in self.free:
            j = self.joints[f]
            low, high = (max(j.lower, -1000.0), min(j.upper, 1000.0))
            change[f] = low + 0.37 * (high - low)
        pose = self.values(change)
        real = {p.path: p.frame for p in parts_at(self.assembly, pose)}
        for p in self.parts:
            if not self.place(p, pose).frame.is_close(real[p.path], 1e-3, 1e-3):
                raise RuntimeError(f"the motion model puts {p.path} in the wrong place; report this as a bug")


def _travel(joint: Joint) -> tuple[float, float]:
    """The range to search. A joint that turns a full circle or more is searched for one turn."""
    if is_continuous(joint):
        start = joint.lower if math.isfinite(joint.lower) else joint.home
        return start, start + FULL_TURN
    return joint.lower, joint.upper


def is_continuous(joint: Joint) -> bool:
    """It turns a full circle or more: a roller, a wheel, a swerve module's steering or a turret."""
    return joint.kind == "revolute" and joint.upper - joint.lower >= FULL_TURN


# Searching travel -------------------------------------------------------------------------------------------


@dataclass
class Clash:
    """One pair of parts that collide during travel."""

    a: str
    b: str
    values: list[tuple[float, ...]] = field(default_factory=list)  # joint values where they overlap
    depth: float = 0.0
    worst: tuple[float, ...] = ()
    at: tuple[float, float, float] = (0.0, 0.0, 0.0)


@dataclass
class Search:
    """What a search over one joint, or two joints together, found."""

    joints: tuple[str, ...]
    pairs: int = 0
    measured: int = 0
    clashes: dict[tuple[str, str], Clash] = field(default_factory=dict)
    nearest: dict[tuple[str, str], tuple[float, tuple[float, ...]]] = field(default_factory=dict)
    farthest: dict[tuple[str, str], float] = field(default_factory=dict)
    blind: float = 0.0  # the deepest overlap that could hide between samples, in mm
    blind_sliding: float = 0.0  # the same for parts that run close together the whole way
    unfinished: list[tuple[str, str]] = field(default_factory=list)
    unknown: list[str] = field(default_factory=list)


@dataclass(frozen=True, slots=True)
class Stop:
    """What a joint runs into at one end of its travel, or just past it."""

    value: float  # of the joint
    pairs: tuple[tuple[str, str], ...]  # (moving part, other part), all that meet at that value


@dataclass(frozen=True, slots=True)
class Group:
    """Pairs of parts separated by the same joints: those that move only the first, and only the second."""

    own_a: tuple[str, ...]
    own_b: tuple[str, ...]
    rows: NDArray[np.int64]


class Searcher:
    """Finds where parts collide while one or two joints move and the others stay at home."""

    def __init__(self, model: Model, clearance: float) -> None:
        self.model = model
        self.moves = Kinematics(model)
        self.clearance = clearance
        self.parts = self.moves.parts
        self.intended = intended_contacts(model.assembly)
        self._light: dict[str, Any] = {}
        self._reaches: dict[str, NDArray[np.float64]] = {}
        self._singles: dict[str, Search] = {}
        self._stops: dict[str, dict[str, Stop | None]] = {}
        self._home_clashes: set[tuple[str, str]] | None = None
        self._index = {p.path: i for i, p in enumerate(self.parts)}
        self._home_gap: dict[tuple[int, int], float] = {}
        self._swept: dict[tuple[int, tuple[str, ...]], NDArray[np.float64]] = {}
        self.home_boxes = model.boxes(self.parts)

    def _collider(self, part: Placed, frame: Frame) -> Any:
        """The part's simplified mesh, at a position."""
        import fcl

        key = self.model.key(part.part)
        if key not in self._light:
            m, solid = self.model.mesh(part.part), self.model.solid(part.part)
            if solid is not None:
                light = solid.simplify(SIMPLIFY).to_mesh64()
                self._light[key] = mesh_tree(
                    np.asarray(light.vert_properties)[:, :3], np.asarray(light.tri_verts)
                )
            else:
                self._light[key] = mesh_tree(m.vertices, m.faces)
        return fcl.CollisionObject(self._light[key], fcl.Transform(frame.matrix[:3, :3], frame.matrix[:3, 3]))

    def gap(self, a: Placed, b: Placed) -> float:
        import fcl

        first, second = self._collider(a, a.frame), self._collider(b, b.frame)
        return max(0.0, float(fcl.distance(first, second, fcl.DistanceRequest(False), fcl.DistanceResult())))

    def moving_pairs(self, driven: set[str]) -> NDArray[np.int64]:
        """Index pairs of parts that these joints move relative to each other."""
        groups: dict[tuple[str, ...], list[int]] = defaultdict(list)
        for i, p in enumerate(self.parts):
            if p.part.origin is not Origin.REFERENCE:
                groups[p.moves_with].append(i)
        out = []
        for one, two in combinations(groups, 2):
            own_a, own_b = _apart(one, two)
            if driven & {*own_a, *own_b}:
                out += list(product(groups[one], groups[two]))
        keep = [
            (i, j)
            for i, j in out
            if frozenset((self.parts[i].path, self.parts[j].path)) not in self.intended
            and not self._runs_in(self.parts[i], self.parts[j])
        ]
        return np.array(keep, dtype=np.int64).reshape(-1, 2)

    def _runs_in(self, a: Placed, b: Placed) -> bool:
        """Whether one part only turns in the other's bearing or socket. What it runs in turns with it."""
        spin = self.model.spin(a, b)
        if spin is None or not spin.centred:
            return False
        return all(
            self.moves.joints[k].kind == "revolute" and _one_line(spin.axis, self.moves.axes[k])
            for k in _apart_flat(a.moves_with, b.moves_with)
        )

    def jams(self, a: str, b: str) -> bool:
        """Whether two parts are a hex or splined shaft and its bore, which cannot turn in each other."""
        one, two = (self.parts[self._index[path]] for path in (a, b))
        return self.model.interlocked(one, two)

    def _group(self, pairs: NDArray[np.int64]) -> list[Group]:
        """Sort pairs by the joints that separate them, so that speeds are worked out once for each kind."""
        rows: dict[tuple[tuple[str, ...], tuple[str, ...]], list[int]] = defaultdict(list)
        for n, (i, j) in enumerate(pairs):
            rows[_apart(self.parts[i].moves_with, self.parts[j].moves_with)].append(n)
        return [Group(a, b, np.array(r, dtype=np.int64)) for (a, b), r in rows.items()]

    def _speeds(
        self,
        pairs: NDArray[np.int64],
        groups: Sequence[Group],
        joints: tuple[str, ...],
        pose: Mapping[str, float],
        half: Sequence[float],
    ) -> NDArray[np.float64]:
        """For each pair, the most the gap can change within ``half`` of these joint values, in mm."""
        size = {
            j: sum(abs(self.moves.slopes[f][j]) * h for f, h in zip(joints, half, strict=True))
            for j in self.moves.joints
        }
        size = {j: s for j, s in size.items() if s > 0}
        out = np.zeros(len(pairs))
        for g in groups:
            one, two = pairs[g.rows, 0], pairs[g.rows, 1]
            moving = [k for k in (*g.own_a, *g.own_b) if k in size]
            if len(moving) == 1 and self.moves.joints[moving[0]].kind == "revolute":
                # Points further from the axis than the other part ever is can never meet it.
                r = np.minimum(self._reach(one, moving[0]), self._reach(two, moving[0]))
                out[g.rows] = r * math.radians(size[moving[0]])
            else:
                out[g.rows] = self._drift(one, g.own_a, size, pose) + self._drift(two, g.own_b, size, pose)
        return out

    def _reach(
        self, indices: NDArray[np.int64], joint: str, pose: Mapping[str, float] | None = None
    ) -> NDArray[np.float64]:
        """How far each part extends from a joint's axis. Cached unless it depends on other joints."""
        if pose is not None:
            different = {int(i): self.moves.reach(self.parts[i], joint, pose) for i in np.unique(indices)}
            return np.array([different[int(i)] for i in indices])
        table = self._reaches.setdefault(joint, np.full(len(self.parts), np.nan))
        for i in np.unique(indices):
            if math.isnan(table[i]):
                table[i] = self.moves.reach(self.parts[i], joint)
        return table[indices]

    def _drift(
        self,
        indices: NDArray[np.int64],
        own: tuple[str, ...],
        size: Mapping[str, float],
        pose: Mapping[str, float],
    ) -> NDArray[np.float64]:
        """The furthest any point of each part can move while its own joints change by up to ``size``."""
        moved = np.zeros(len(indices))
        moving = [k for k in own if k in size]
        for k in reversed(moving):  # from the part back towards the frame
            if self.moves.joints[k].kind == "prismatic":
                moved += size[k]
            else:
                reach = self._reach(indices, k, pose if len(moving) > 1 else None)
                moved += (reach + moved) * math.radians(size[k])
        return moved

    def driven(self, *joints: str) -> set[str]:
        """These joints and those that follow them."""
        return {j for f in joints for j, s in self.moves.slopes[f].items() if s}

    def is_round(self, joint: str) -> bool:
        """Whether everything a joint turns is round about its axis, so that turning it changes nothing."""
        driven = self.driven(joint)
        around = np.radians(np.arange(0, 360, 15))
        for p in self.parts:
            own = driven & {*p.moves_with}
            if not own:
                continue
            last = p.moves_with[-1]
            if own != {last} or self.moves.joints[last].kind != "revolute":
                return False
            points = self.moves.axes[last].inverse().points(p.frame.points(self.model.outline(p.part)))
            for tilt in np.radians((0, 30, 60, -30, -60)):  # how far it reaches in each direction
                flat = np.cos(tilt) * np.array((np.cos(around), np.sin(around)))
                reach = (points[:, :2] @ flat + np.sin(tilt) * points[:, 2:]).max(axis=0)
                if np.ptp(reach) > ROUND:
                    return False
        return True

    def meeting(self, joints: tuple[str, ...]) -> NDArray[np.int64]:
        """Pairs of parts whose distance depends on every one of two joints, and that can reach each other."""
        found = self._both_matter(self.moving_pairs(self.driven(*joints)), joints)
        boxes = np.array([self._sweep_box(i, joints) for i in range(len(self.parts))])
        one, two = boxes[found[:, 0]], boxes[found[:, 1]]
        return found[((one[:, :3] <= two[:, 3:]) & (two[:, :3] <= one[:, 3:])).all(axis=1)]

    def _sweep_box(self, i: int, joints: tuple[str, ...]) -> NDArray[np.float64]:
        """A box around everywhere a part can be while these joints move."""
        chain = self.parts[i].moves_with
        used = tuple(f for f in joints if self.driven(f) & {*chain})
        if not used:
            return self.home_boxes[i]
        if (i, used) not in self._swept:
            ranges = [_travel(self.moves.joints[f]) for f in used]
            half = [(high - low) / 2 / SWEPT_STEPS for low, high in ranges]
            size = {
                j: sum(abs(self.moves.slopes[f][j]) * h for f, h in zip(used, half, strict=True))
                for j in self.driven(*used)
            }
            low, high = np.full(3, np.inf), np.full(3, -np.inf)
            for at in product(range(SWEPT_STEPS), repeat=len(used)):
                values = [r[0] + (2 * n + 1) * h for r, n, h in zip(ranges, at, half, strict=True)]
                pose = self.moves.values(dict(zip(used, values, strict=True)))
                points = self.moves.place(self.parts[i], pose).frame.points(
                    self.model.outline(self.parts[i].part)
                )
                extra = self._drift(np.array([i]), chain, size, pose)[0]
                low, high = (
                    np.minimum(low, points.min(axis=0) - extra),
                    np.maximum(high, points.max(axis=0) + extra),
                )
            self._swept[i, used] = np.concatenate((low, high))
        return self._swept[i, used]

    def search(self, joints: tuple[str, ...], finest: float, skip: set[tuple[str, str]]) -> Search:
        """Look for clashes over the whole travel of one joint, or of two joints together."""
        driven = self.driven(*joints)
        found = self.meeting(joints) if len(joints) > 1 else self.moving_pairs(driven)
        keep = [n for n, (i, j) in enumerate(found) if (self.parts[i].path, self.parts[j].path) not in skip]
        pairs = found[keep]
        result = Search(joints, pairs=len(pairs))
        if not len(pairs):
            return result
        groups = self._group(pairs)
        crowded = any(len(driven & {*own}) > 1 for g in groups for own in (g.own_a, g.own_b))
        ranges = [_travel(self.moves.joints[f]) for f in joints]
        middle = self.moves.values({f: (r[0] + r[1]) / 2 for f, r in zip(joints, ranges, strict=True)})
        whole, counts = [(high - low) / 2 for low, high in ranges], []
        for k in range(len(joints)):
            only = [w if n == k else 0.0 for n, w in enumerate(whole)]
            most = float(self._speeds(pairs, groups, joints, middle, only).max())
            counts.append(int(np.clip(math.ceil(most / FIRST_STEP), 5, 65 if len(joints) == 1 else 13)))
        half = [w / c for w, c in zip(whole, counts, strict=True)]
        everything, effort = np.arange(len(pairs)), np.zeros(len(pairs), dtype=np.int64)

        def visit(
            centre: tuple[float, ...],
            active: NDArray[np.int64],
            drift: NDArray[np.float64] | None,
            last: float,
        ) -> NDArray[np.int64]:
            """Judge some pairs over one stretch of travel. Returns those that need smaller steps."""
            pose = self.moves.values(dict(zip(joints, centre, strict=True)))
            if drift is None:
                drift = self._speeds(pairs, groups, joints, pose, half)
            return self._judge(result, pairs, active, centre, pose, drift, last, effort)

        # The ends of travel matter most, and the middle of a stretch never lands on them.
        for corner in product(*ranges):
            visit(corner, everything, np.zeros(len(pairs)), finest)
        steps = [
            np.linspace(low + h, high - h, c) for (low, high), h, c in zip(ranges, half, counts, strict=True)
        ]
        cells = {tuple(float(v) for v in at): everything for at in product(*steps)}
        while cells:
            # Speeds depend on the pose only when two moving joints carry the same part.
            drift = None if crowded else self._speeds(pairs, groups, joints, middle, half)
            left = {c: again for c, active in cells.items() if len(again := visit(c, active, drift, finest))}
            busy = np.bincount(np.concatenate([*left.values(), np.empty(0, int)]), minlength=len(pairs))
            if result.measured > JOINT_EFFORT:
                result.unfinished = [
                    (self.parts[i].path, self.parts[j].path) for i, j in pairs[np.flatnonzero(busy)]
                ]
                break
            limit = np.array([SLIDING_EFFORT if self._close_at_home(i, j) else PAIR_EFFORT for i, j in pairs])
            tired = effort + busy * 2 ** len(joints) > limit
            for centre, again in left.items():  # accept these at the present step, and note how coarse it was
                if tired[again].any():
                    visit(centre, again[tired[again]], drift, math.inf)
            half, cells = [h / 2 for h in half], {}
            for centre, again in left.items():
                rest = again[~tired[again]]
                if len(rest):
                    for signs in product((-1, 1), repeat=len(joints)):
                        cells[tuple(c + s * h for c, s, h in zip(centre, signs, half, strict=True))] = rest
        if len(joints) == 1:
            self._find_edges(result, joints[0], ranges[0])
        return result

    def _both_matter(self, pairs: NDArray[np.int64], joints: tuple[str, ...]) -> NDArray[np.int64]:
        """Keep the pairs whose relative position depends on both joints."""
        drives = [{j for j, s in self.moves.slopes[f].items() if s} for f in joints]
        keep = []
        for g in self._group(pairs):
            if all({*g.own_a, *g.own_b} & d for d in drives):
                keep += g.rows.tolist()
        return pairs[sorted(keep)]

    def _judge(
        self,
        result: Search,
        pairs: NDArray[np.int64],
        active: NDArray[np.int64],
        centre: tuple[float, ...],
        pose: Mapping[str, float],
        drift: NDArray[np.float64],
        finest: float,
        effort: NDArray[np.int64],
    ) -> NDArray[np.int64]:
        chosen, drift = pairs[active], drift[active]
        frames, room = self._apart_at(chosen, pose)
        again = []
        for k in np.flatnonzero(room <= drift + self.clearance):
            i, j = int(chosen[k, 0]), int(chosen[k, 1])
            a, b = replace(self.parts[i], frame=frames[i]), replace(self.parts[j], frame=frames[j])
            name, gap, sliding = (a.path, b.path), self.gap(a, b), self._close_at_home(i, j)
            result.measured += 1
            effort[active[k]] += 1
            if gap < result.nearest.get(name, (math.inf, ()))[0]:
                result.nearest[name] = (gap, centre)
            result.farthest[name] = max(gap, result.farthest.get(name, 0.0))
            if gap - 2 * SIMPLIFY > drift[k] + (0.0 if sliding else self.clearance):
                continue
            last = bool(drift[k] <= finest)
            if gap <= 2 * SIMPLIFY and self._clash(result, name, a, b, centre, last):
                continue
            if not last:
                again.append(active[k])
            elif sliding:
                result.blind_sliding = max(result.blind_sliding, float(drift[k]))
            else:
                result.blind = max(result.blind, float(drift[k]))
        return np.array(again, dtype=np.int64)

    def _apart_at(
        self, pairs: NDArray[np.int64], pose: Mapping[str, float]
    ) -> tuple[dict[int, Frame], NDArray[np.float64]]:
        """Where the parts of these pairs are, and how far apart the boxes of each pair are."""
        moved = {c: self.moves.carry(c, pose) for c in {p.moves_with for p in self.parts}}
        boxes, frames = self.home_boxes.copy(), {}
        for i in np.unique(pairs).tolist():
            p = self.parts[i]
            frames[i] = moved[p.moves_with] @ p.frame
            if p.moves_with:
                v = frames[i].points(self.model.outline(p.part))
                boxes[i, :3], boxes[i, 3:] = v.min(axis=0), v.max(axis=0)
        one, two = boxes[pairs[:, 0]], boxes[pairs[:, 1]]
        room = np.maximum(two[:, :3] - one[:, 3:], one[:, :3] - two[:, 3:]).clip(0)
        return frames, np.linalg.norm(room, axis=1)

    def _close_at_home(self, i: int, j: int) -> bool:
        """Whether two parts run close together from the start, such as a carriage and its rail."""
        return self._gap_at_home(int(i), int(j)) < 2 * self.clearance + 2 * SIMPLIFY

    def _gap_at_home(self, i: int, j: int) -> float:
        if (i, j) not in self._home_gap:
            one, two = self.home_boxes[i], self.home_boxes[j]
            room = float(np.linalg.norm(np.maximum(two[:3] - one[3:], one[:3] - two[3:]).clip(0)))
            near = room < 2 * self.clearance + 2 * SIMPLIFY
            self._home_gap[i, j] = self.gap(self.parts[i], self.parts[j]) if near else room
        return self._home_gap[i, j]

    def _clash(
        self,
        result: Search,
        name: tuple[str, str],
        a: Placed,
        b: Placed,
        centre: tuple[float, ...],
        last: bool,
    ) -> bool:
        """Record an overlap. On a long stretch only a deep one counts; smaller ones are looked at again."""
        try:
            hit = self.model.overlap(a, b, exact=False)
            if hit is None or (hit.depth < REAL_CLASH and not last):
                return False
            if hit.depth < REAL_CLASH:  # shallow: only the exact solids can tell a clash from contact
                hit = self.model.overlap(a, b)
                if hit is None:
                    return False
        except UncheckedPairError as problem:
            if str(problem) not in result.unknown:
                result.unknown.append(str(problem))
            return False
        clash = result.clashes.setdefault(name, Clash(*name))
        clash.values.append(centre)
        if hit.depth > clash.depth:
            clash.depth, clash.worst, clash.at = hit.depth, centre, hit.at
        return True

    def _find_edges(self, result: Search, joint: str, span: tuple[float, float]) -> None:
        """Find where each clash starts and ends."""
        for name, clash in result.clashes.items():
            a, b = (self.parts[self._index[n]] for n in name)

            def hits(value: float, a: Placed = a, b: Placed = b) -> bool:
                pose = self.moves.values({joint: value})
                first, second = self.moves.place(a, pose), self.moves.place(b, pose)
                return self.model.overlap(first, second, exact=False) is not None

            values = sorted(v[0] for v in clash.values)
            step = (span[1] - span[0]) / 64
            for edge, way, stop in ((values[0], -1, span[0]), (values[-1], 1, span[1])):
                inside, outside = edge, edge
                while outside != stop:
                    outside = max(stop, outside - step) if way < 0 else min(stop, outside + step)
                    if not hits(outside):
                        break
                    inside = outside
                if inside != outside:
                    for _ in range(7):
                        middle = (inside + outside) / 2
                        inside, outside = (middle, outside) if hits(middle) else (inside, middle)
                clash.values.append((inside,))

    def single(self, name: str) -> Search:
        """The search over one joint, done once and shared by the checks that need it."""
        if name not in self._singles:
            self._singles[name] = self.search((name,), FINEST, self.home_clashes())
        return self._singles[name]

    def home_clashes(self) -> set[tuple[str, str]]:
        """Pairs that already overlap at home. The interference check reports those."""
        if self._home_clashes is None:
            self._home_clashes = set()
            for i, j in near_pairs(self.home_boxes):
                a, b = self.parts[i], self.parts[j]
                if a.moves_with != b.moves_with:
                    try:
                        clash = self.model.overlap(a, b)
                    except UncheckedPairError:
                        clash = None
                    if clash:
                        self._home_clashes |= {(a.path, b.path), (b.path, a.path)}
        return self._home_clashes

    def stops(self, name: str) -> dict[str, Stop | None]:
        """What stops a joint at its "lower" and "upper" end. Worked out once."""
        if name not in self._stops:
            j = self.moves.joints[name]
            self._stops[name] = {
                "lower": _first_contact(self, name, j.lower, -1.0),
                "upper": _first_contact(self, name, j.upper, 1.0),
            }
        return self._stops[name]

    def can_stop(self, pair: tuple[str, str]) -> bool:
        """Whether these two parts may meet at the end of travel, or one of them would break."""
        return not NO_STOP & {category_of(self.parts[self._index[path]].part) for path in pair}

    def _hard_stops(self, name: str) -> dict[float, set[tuple[str, str]]]:
        """By joint limit, the pairs that are its hard stop there, each both ways round."""
        j = self.moves.joints[name]
        if is_continuous(j):
            return {}
        out = {}
        for which, stop in self.stops(name).items():
            good = [pair for pair in stop.pairs if self.can_stop(pair)] if stop else []
            out[j.lower if which == "lower" else j.upper] = {p for a, b in good for p in ((a, b), (b, a))}
        return out

    def near_misses(self, result: Search) -> list[tuple[float, str, str, float]]:
        """Every approach closer than the clearance: (gap, part, part, joint value), on the full meshes.

        Pairs that stay close through the whole travel, such as an arm beside its spacer, are left out.
        Their gap is set by the parts between them, not by where the arm is. So is a hard stop that comes
        close only at the end of travel, because it is there to be met.
        """
        [name] = result.joints
        stops, out = self._hard_stops(name), []
        for (a, b), (gap, at) in result.nearest.items():
            i, j = self._index[a], self._index[b]
            if (a, b) in result.clashes or (a, b) in stops.get(at[0], ()):
                continue
            farthest = max(result.farthest[a, b], self._gap_at_home(i, j))
            if gap >= self.clearance + 2 * SIMPLIFY or farthest - gap <= self.clearance:
                continue
            pose = self.moves.values({name: at[0]})
            one, two = self.moves.place(self.parts[i], pose), self.moves.place(self.parts[j], pose)
            if (real := self.model.distance(one, two)) < self.clearance:
                out.append((real, a, b, at[0]))
        return sorted(out)

    def closest(self, result: Search) -> tuple[float, str, str, float] | None:
        """The nearest approach over the travel of one joint: (gap, part, part, joint value).

        Stretches that could hold a smaller gap than the best one so far are halved until they cannot. Left
        out are pairs that collide, hard stops, and pairs whose gap stays the same, as in ``near_misses``.
        """
        [joint] = result.joints
        low, high = _travel(self.moves.joints[joint])
        out = {*result.clashes, *self.home_clashes()}.union(*self._hard_stops(joint).values())
        pairs = self.moving_pairs(self.driven(joint))
        pairs = pairs[
            [(self.parts[i].path, self.parts[j].path) not in out for i, j in pairs]
            if len(pairs)
            else np.zeros(0, dtype=bool)
        ]
        groups, everything = self._group(pairs), np.arange(len(pairs))
        best: tuple[float, int, float] = (math.inf, 0, 0.0)
        usable = np.ones(len(pairs), dtype=bool)

        def gap_at(k: int, value: float) -> float:
            pose = self.moves.values({joint: value})
            a, b = (self.moves.place(self.parts[i], pose) for i in pairs[k])
            return self.gap(a, b)

        half = (high - low) / 2 / 8
        middles = (low + half * np.arange(1, 16, 2)).tolist()

        def changes(k: int) -> bool:
            gaps = [gap_at(k, v) for v in (low, high, *middles)]
            return min(gaps[:2]) > STOP_GAP and max(gaps) - min(gaps) > self.clearance

        stretches = [
            (low, 0.0, everything),
            (high, 0.0, everything),
            *((v, half, everything) for v in middles),
        ]
        while stretches:
            left = []
            for value, wide, active in stretches:
                pose = self.moves.values({joint: value})
                drift = self._speeds(pairs, groups, (joint,), pose, (wide,))[active]
                frames, room = self._apart_at(pairs[active], pose)
                for n in np.argsort(room - drift):
                    k = int(active[n])
                    if room[n] - drift[n] >= best[0]:
                        break
                    if not usable[k]:
                        continue
                    a, b = (replace(self.parts[i], frame=frames[i]) for i in pairs[k].tolist())
                    gap = self.gap(a, b)
                    if gap < best[0]:
                        usable[k] = changes(k)
                        best = (gap, k, value) if usable[k] else best
                    if usable[k]:
                        left.append((value, wide, k, gap - drift[n], drift[n]))
            stretches, again = [], defaultdict(list)
            for value, wide, k, least, drift in left:
                if usable[k] and least < best[0] - FINEST and drift > FINEST:
                    again[value, wide / 2].append(k)
            for (value, wide), active in again.items():
                stretches += [(value + way * wide, wide, np.array(active)) for way in (-1, 1)]
        if math.isinf(best[0]):
            return None
        pose = self.moves.values({joint: best[2]})
        a, b = (self.moves.place(self.parts[i], pose) for i in pairs[best[1]])
        return self.model.distance(a, b), a.path, b.path, best[2]


def _apart(one: tuple[str, ...], two: tuple[str, ...]) -> tuple[tuple[str, ...], tuple[str, ...]]:
    """The joints of each chain after the part they have in common, which moves both alike."""
    n = 0
    while n < min(len(one), len(two)) and one[n] == two[n]:
        n += 1
    return one[n:], two[n:]


def _one_line(a: Frame, b: Frame) -> bool:
    off, tilt = a.axis_offset(b)
    return off <= SAME_AXIS and tilt <= 0.1


def _apart_flat(one: tuple[str, ...], two: tuple[str, ...]) -> tuple[str, ...]:
    own_a, own_b = _apart(one, two)
    return own_a + own_b


def placement_error(team: TeamProfile | None) -> float | None:
    """How far two parts can be from their drawn places: two hand-marked holes and one saw cut, in mm."""
    if team is None:
        return None
    return 2 * team.accuracy[Accuracy.HAND].value + team.accuracy[Accuracy.SAW].value


_searchers: WeakKeyDictionary[Model, Searcher] = WeakKeyDictionary()


def _searcher(ctx: Context) -> Searcher:
    model = model_of(ctx)
    if model not in _searchers:
        _searchers[model] = Searcher(model, placement_error(ctx.team) or 2.5)
    return _searchers[model]


def _movable(ctx: Context) -> tuple[list[str], list[str]]:
    """Free joints with a finite range to search, and those without one."""
    joints = ctx.assembly.joints()
    good, endless = [], []
    for name, j in joints.items():
        if j.follows is None and j.upper > j.lower:
            low, high = _travel(j)
            (good if math.isfinite(low) and math.isfinite(high) else endless).append(name)
    return good, endless


def _unit(joint: Joint) -> str:
    return "deg" if joint.kind == "revolute" else "mm"


# The checks -------------------------------------------------------------------------------------------------


@check(
    "motion.limits",
    "Every pose stays within the joint limits",
    Method.EXACT,
    limits=["checks the numbers only; a limit that no hardware enforces is a matter for motion.hard-stops"],
)
def limits(ctx: Context) -> Iterator[Finding]:
    joints = ctx.assembly.joints()
    for name, j in ctx.examine(joints.items()):
        for pose, values in ctx.poses.items():
            value = values[name]
            if not j.lower - 1e-6 <= value <= j.upper + 1e-6:
                yield error(
                    f"pose {pose} puts joint {name} at {value:g} {_unit(j)}, outside its limits of "
                    f"{j.lower:g} to {j.upper:g}",
                    fix="correct the pose, or the joint's limits",
                    measured=value,
                    limit=j.upper if value > j.upper else j.lower,
                    unit=_unit(j),
                    pose=values,
                )
    for name, j in joints.items():
        leader = name
        while (follows := joints[leader].follows) is not None:
            leader = leader[: len(leader) - len(joints[leader].name)] + follows
        if leader == name or not all(math.isfinite(v) for v in _travel(joints[leader])):
            continue
        base = {k: v for k, v in ctx.assembly.pose().items() if joints[k].follows is None}
        for end in (joints[leader].lower, joints[leader].upper):
            value = ctx.assembly.pose({**base, leader: end})[name]
            if not j.lower - 1e-6 <= value <= j.upper + 1e-6:
                yield error(
                    f"joint {name} follows {leader} and reaches {value:g} {_unit(j)} when {leader} is at "
                    f"{end:g}, outside its limits of {j.lower:g} to {j.upper:g}",
                    fix="correct the ratio or offset, or widen or narrow one of the two ranges",
                    measured=value,
                    limit=j.upper if value > j.upper else j.lower,
                    unit=_unit(j),
                )


def _clash_findings(searcher: Searcher, result: Search) -> Iterator[Finding]:
    ordered = sorted(result.clashes.values(), key=lambda c: -c.depth)
    single = len(result.joints) == 1
    report = error if single else warning
    joints = [searcher.moves.joints[j] for j in result.joints]
    for clash in ordered[:5]:
        pose = searcher.moves.values(dict(zip(result.joints, clash.worst, strict=True)))
        spans = []
        for k, (name, j) in enumerate(zip(result.joints, joints, strict=True)):
            values = [v[k] for v in clash.values]
            spans.append(f"{name} {min(values):.1f} to {max(values):.1f} {_unit(j)}")
        where = " and ".join(spans)
        worst = ", ".join(f"{name}={v:.1f}" for name, v in zip(result.joints, clash.worst, strict=True))
        fix = "keep these joints apart with a rule in the robot's code, or move one part"
        if searcher.jams(clash.a, clash.b):
            fix = (
                "a hex or splined shaft cannot turn in this bore. Put the joint between the shaft and its "
                "bearing, and join this part to the shaft so that they turn together"
            )
        elif single:
            fix = (
                "shorten the travel, move or trim one part, or, if another joint must move first, say so in "
                "the robot's code and check that order"
            )
        yield report(
            f"{clash.a} hits {clash.b} during travel ({where}); worst at {worst}, "
            f"{clash.depth:.1f} mm deep on average",
            clash.a,
            clash.b,
            fix=fix,
            measured=clash.depth,
            limit=0.0,
            unit="mm",
            at=clash.at,
            pose=pose,
            data={"joints": list(result.joints), "overlaps_at": sorted(set(clash.values))},
        )
    if len(ordered) > 5:
        rest = ordered[5:]
        yield report(
            f"{len(rest)} more pairs also collide while {' and '.join(result.joints)} moves: "
            f"{listed([f'{c.a} with {c.b}' for c in rest])}",
            *sorted({p for c in rest for p in (c.a, c.b)}),
            fix="fix the collisions above first; they are deeper",
        )


def _doubt_findings(searcher: Searcher, result: Search) -> Iterator[Finding]:
    joint = " and ".join(result.joints)
    if result.unfinished:
        yield unresolved(
            f"the search of {joint} stopped at its effort limit with {len(result.unfinished)} pairs "
            f"undecided: {listed([f'{a} with {b}' for a, b in result.unfinished])}",
            *sorted({p for pair in result.unfinished for p in pair}),
            fix="check this mechanism on its own, or simplify the parts that run close together",
        )
    if result.unknown:
        yield unresolved(
            f"some pairs could not be compared while {joint} moves: {'; '.join(result.unknown[:3])}",
            fix="fix the parts whose mesh has gaps",
        )


@check(
    "motion.travel",
    "Nothing collides while one joint moves",
    Method.MESH,
    assumes=[
        "the other joints stay at home",
        "parts are rigid; belts, wires and soft parts do not move out of the way",
        "a joint that turns 360 degrees or more is searched for one turn",
    ],
    limits=[
        "a very shallow or brief touch between the last samples can be missed; the finding states how deep",
        "pairs whose join declares an overlap, and reference parts such as game pieces, are not followed",
        "wires, hoses and game piece paths are not followed unless they are modelled as parts",
        "a hard stop that is nearest at its own end of travel is not named, even if it is close before that",
    ],
)
def travel(ctx: Context) -> Iterator[Finding]:
    movable, endless = _movable(ctx)
    for name in endless:
        yield unresolved(
            f"joint {name} has no end to its range, so its travel cannot be searched",
            fix="give the joint finite lower and upper limits",
        )
    if not movable:
        return
    searcher = _searcher(ctx)
    needed = placement_error(ctx.team)
    ranges, nearest = [], []
    hidden = sliding = 0.0
    for name in ctx.examine(movable):
        j = searcher.moves.joints[name]
        result = searcher.single(name)
        yield from _clash_findings(searcher, result)
        yield from _doubt_findings(searcher, result)
        low, high = _travel(j)
        ranges.append(f"{name} from {low:g} to {high:g} {_unit(j)} ({counted(result.pairs, 'pair')})")
        hidden, sliding = max(hidden, result.blind), max(sliding, result.blind_sliding)
        if closest := searcher.closest(result):
            nearest.append((*closest[:3], f"{name}={closest[3]:.1f}"))
        if needed is not None and (tight := searcher.near_misses(result)):
            gap, a, b, value = tight[0]
            rest = [f"{one} from {two} ({d:.1f} mm at {v:.1f})" for d, one, two, v in tight[1:]]
            yield warning(
                f"{a} passes {gap:.1f} mm from {b} when {name} is at {value:.1f}, closer than the "
                f"{needed:.1f} mm that hand-made parts can be out of place (team profile)"
                + (f". So does {listed(rest, 6)}" if rest else ""),
                *dict.fromkeys(path for _, one, two, _ in tight for path in (one, two)),
                fix="leave more room, or make both parts with a drill guide and measure the gap",
                measured=gap,
                limit=needed,
                unit="mm",
                pose=searcher.moves.values({name: value}),
                data={"near_misses": [[one, two, round(d, 2), v] for d, one, two, v in tight]},
            )
    text = f"searched {listed(ranges, 12)}. An overlap up to {hidden:.2f} mm deep could hide between samples"
    if sliding > hidden:
        text += f", or {sliding:.1f} mm for parts that run close together the whole way"
    if nearest:
        gap, a, b, where = min(nearest)
        text += f". The closest approach is {gap:.1f} mm, {a} to {b} at {where}"
    yield info(text, data={"hidden_depth_mm": hidden, "hidden_depth_sliding_mm": sliding})


@check(
    "motion.two-joints",
    "Nothing collides when two joints move at once",
    Method.MESH,
    assumes=["any combination of two joint values can happen", "every other joint stays at home"],
    limits=[
        f"steps are coarser than for one joint: an overlap up to about {FINEST_TWO:g} mm deep can be missed",
        "three or more joints moving at once are looked at only in the named poses",
        f"what turns full circles and is round to within {ROUND:g} mm is left out: its angle changes nothing",
    ],
)
def two_joints(ctx: Context) -> Iterator[Finding]:
    joints, names = ctx.assembly.joints(), _movable(ctx)[0]
    if len(names) < 2:
        return
    searcher = _searcher(ctx)
    plain = [n for n in names if is_continuous(joints[n]) and searcher.is_round(n)]
    movable = [n for n in names if n not in plain]
    chains = {p.moves_with for p in searcher.parts}
    related = [
        (f, g)
        for f, g in ctx.examine(combinations(movable, 2))
        if any(
            searcher.driven(f) & {*_apart_flat(a, b)} and searcher.driven(g) & {*_apart_flat(a, b)}
            for a, b in combinations(chains, 2)
        )
        and len(searcher.meeting((f, g)))
    ]
    alone = searcher.home_clashes() | {
        pair for f in movable for a, b in searcher.single(f).clashes for pair in ((a, b), (b, a))
    }
    for pair in related[:MOST_JOINT_PAIRS]:
        result = searcher.search(pair, FINEST_TWO, alone)
        yield from _clash_findings(searcher, result)
        yield from _doubt_findings(searcher, result)
        if result.pairs:
            yield info(
                f"{pair[0]} and {pair[1]} were searched together over {result.pairs} pairs of parts. "
                f"An overlap up to {result.blind:.1f} mm deep could hide between samples",
                data={"hidden_depth_mm": result.blind, "measurements": result.measured},
            )
    if len(related) > MOST_JOINT_PAIRS:
        yield unresolved(
            f"{len(related) - MOST_JOINT_PAIRS} joint pairs were not searched: "
            f"{listed([f'{f} with {g}' for f, g in related[MOST_JOINT_PAIRS:]])}",
            fix="validate each mechanism on its own as well as the whole robot",
        )
    if plain and movable:
        yield info(
            f"left out, because what they turn is round about its own axis: {listed(plain, 12)}",
            data={"round": plain},
        )


@check(
    "motion.hard-stops",
    "Something solid stops every joint at both ends of its travel",
    Method.MESH,
    assumes=[
        "whatever the moving side meets first at, or just past, the limit is the hard stop",
        "a stop may sit up to 10 degrees or 25 mm past the limit used by the software (estimated)",
        "a joint that turns 360 degrees and no more is taken to turn for ever, and needs no stop",
    ],
    limits=[
        "does not check that the stop is strong enough, or that it loads the frame instead of a shaft",
        "stops inside a cylinder, gas spring or gearbox are not seen",
        "looks with the other joints at home",
    ],
)
def hard_stops(ctx: Context) -> Iterator[Finding]:
    joints = ctx.assembly.joints()
    movable = _movable(ctx)[0]
    if not movable:
        return
    searcher = _searcher(ctx)
    turning = [n for n in movable if is_continuous(joints[n])]
    yield from _endless(searcher, [n for n in turning if not searcher.is_round(n)])
    for name in ctx.examine(n for n in movable if n not in turning):
        j, good = joints[name], {}
        for which, stop in searcher.stops(name).items():
            limit = j.lower if which == "lower" else j.upper
            if stop is None:
                yield error(
                    f"nothing stops {name} at its {which} limit of {limit:g} {_unit(j)}, or in the next "
                    f"{OVERTRAVEL[j.kind]:g} {_unit(j)}. A motor that overruns will break the mechanism",
                    fix="add a hard stop on the frame that the moving part meets just past the limit",
                    limit=limit,
                    unit=_unit(j),
                    pose=searcher.moves.values({name: limit}),
                )
            elif any(searcher.can_stop(pair) for pair in stop.pairs):
                good[which] = stop
            else:
                a, b = stop.pairs[0]
                yield warning(
                    f"the first thing that stops {name} at its {which} end is {a} against {b}, at "
                    f"{stop.value:g} {_unit(j)}. That is no hard stop, and one of them will break",
                    *stop.pairs[0],
                    fix="move it out of the way, or add a hard stop that the moving part meets first",
                    measured=stop.value,
                    limit=limit,
                    unit=_unit(j),
                    pose=searcher.moves.values({name: stop.value}),
                )
        if good:
            words = [
                f"{listed([f'{a} meets {b}' for a, b in stop.pairs])} at {stop.value:g} ({which} end)"
                for which, stop in good.items()
            ]
            yield info(
                f"{name} is stopped by contact: {'; '.join(words)}. Check that these are meant to do it, and "
                "set the software's limits from where the real stops turn out to be",
                *dict.fromkeys(path for stop in good.values() for pair in stop.pairs for path in pair),
            )


def _endless(searcher: Searcher, names: list[str]) -> Iterator[Finding]:
    """What to say about joints that turn a full circle or more and carry something that is not round."""
    endless = []
    for name in names:
        turn = searcher.moves.joints[name].upper - searcher.moves.joints[name].lower
        if turn <= FULL_TURN + 1e-6 or math.isinf(turn):
            endless.append(name)
            continue
        yield unresolved(
            f"{name} turns {turn:g} degrees, which is more than a full circle but has an end. Whether "
            "something stops it there cannot be seen from contact between parts",
            fix="if it may turn for ever, give it limits of -180 and 180. If not, check its stop by hand, or "
            "keep its travel under 360 degrees and add a hard stop",
            measured=turn,
            limit=FULL_TURN,
            unit="deg",
        )
    if endless:
        yield info(
            f"taken to turn for ever, so no stop was looked for: {listed(endless, 12)}. If a wire or hose "
            "runs through one of these, limit its travel and add a stop",
            data={"endless": endless},
        )


def _first_contact(searcher: Searcher, name: str, limit: float, way: float) -> Stop | None:
    """The first new contact at a limit or past it."""
    moves, model = searcher.moves, searcher.model
    j = moves.joints[name]
    driven = {k for k, s in moves.slopes[name].items() if s}
    relative = {(int(i), int(k)) for i, k in searcher.moving_pairs(driven)}

    def contacts(value: float) -> tuple[list[Placed], set[tuple[int, int]]]:
        pose = moves.values({name: value})
        parts = [moves.place(p, pose) for p in searcher.parts]
        out = set()
        for i, k in near_pairs(model.boxes(parts), margin=STOP_GAP):
            pair = (i, k) if (i, k) in relative else (k, i)
            if pair in relative and model.touching(parts[i], parts[k], STOP_GAP):
                out.add(pair)
        return parts, out

    def collides(parts: list[Placed], pair: tuple[int, int]) -> bool:
        try:
            return model.overlap(parts[pair[0]], parts[pair[1]], exact=False) is not None
        except UncheckedPairError:
            return False

    before, always = contacts(limit - way * min((j.upper - j.lower) * 0.1, OVERTRAVEL[j.kind]))
    clear = {pair for pair in always if not collides(before, pair)}
    for step in np.linspace(0, OVERTRAVEL[j.kind], 21):
        value = float(limit + way * step)
        parts, now = contacts(value)
        # A stop is a new contact, or two parts that always touch (at the pivot) running into each other.
        new = (now - always) or {pair for pair in now & clear if collides(parts, pair)}
        if new:
            ordered = [(i, k) if driven & {*searcher.parts[i].moves_with} else (k, i) for i, k in sorted(new)]
            return Stop(value, tuple((searcher.parts[i].path, searcher.parts[k].path) for i, k in ordered))
    return None
