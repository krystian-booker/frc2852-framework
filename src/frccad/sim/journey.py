"""How long each piece needed to get on by its own size, at every place on its way.

    from frccad.sim.journey import journeys

    for one in journeys(run):
        print(one.piece, one.steps())      # its slowest place, and every other one that took it 1 s or more

The next piece in a row can come only when the one before it has got on by its own size. So that time is the
least between two pieces at a place, whether the piece stands there or goes slowly all the time.

Only the time in which its way was free counts. A piece in a hopper, or behind a full channel, waits for the
one before it, and that says nothing about the place where it is. Its way is where it went next, or for a
piece that never went on, where others went from there. The way is free when the piece could get on by a
quarter of its size and run into no other. Of two that lie in the way of each other, only the one that goes
out later waits.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass, field, replace

import numpy as np
from numpy.typing import NDArray

from frccad.core.frames import Vec3
from frccad.core.part import Part
from frccad.sim.run import Run, Series, size_of, spot
from frccad.sim.scene import RECORD
from frccad.sim.shapes import shapes_of

Flags = NDArray[np.bool_]
TICK = 0.05  # s between the moments that are looked at
LONG = 1.0  # s: a place where a piece needs longer than this for its own size is slow. Our choice
ALIKE = 0.75  # a slow place goes on as far as a piece needs this much of its longest time there
SPOT, STOOD = 0.2, 0.6  # of its size, and of its time: a piece that spent so much of its time so close to one
# point stood there. One that keeps its speed spends 0.4 of its time there. Our choice
AHEAD = 0.25  # of its size: the piece of way that must be free
OVERLAP = 0.95  # pieces that are squeezed come a little closer to each other than their size
MOMENT = 0.2  # s: another piece that is in the way for less than this only passes by
SHOWN = 3  # places, pieces, and things that a piece touches: more than this many are only counted


@dataclass(frozen=True, eq=False, slots=True)
class Step:
    """One piece at one place, where it needed ``needed_s`` with its way free to get on by its own size.

    It ``stood`` when it spent :data:`STOOD` of that time within :data:`SPOT` of its size round ``at``. Then
    ``start_s`` to ``end_s`` is the time that it was so close, and otherwise the time of the whole step. It
    moved by ``moved_mm`` in between. ``way`` are the points where it was as slow as here. ``touching`` gives
    the newtons on each thing that it touched, the hardest first, ``moving`` names the driven parts among
    them, and ``stalled`` those whose motor could not turn them. ``brushed`` says that parts that move touched
    it although none is in ``moving``. ``returns`` counts how often it was its own size away and came back.
    """

    piece: int
    needed_s: float
    stood: bool
    at: Vec3
    start_s: float
    end_s: float
    moved_mm: float = 0.0
    way: Series = field(default_factory=lambda: np.zeros((0, 3)), repr=False)
    touching: dict[str, float] = field(default_factory=dict)
    moving: tuple[str, ...] = ()
    stalled: tuple[str, ...] = ()
    brushed: bool = False
    returns: int = 0

    def __str__(self) -> str:
        what = "stood still for" if self.stood else f"got only {self.moved_mm:.0f} mm on in"
        where = f"with its middle at {spot(self.at)}"
        return f"piece {self.piece} {what} {self.end_s - self.start_s:.1f} s, {where}. {self.pressed}"

    @property
    def pressed(self) -> str:
        """What it touched, in words."""
        if not self.touching:
            return "It touched nothing for long"
        said = ["No moving part touched it"]
        if self.moving:
            said = [f"{self._forces(self.moving)} moved against it"]
        elif self.brushed:
            said = ["Moving parts touched it only lightly or now and then"]
        if self.stalled:
            said.append(f"the motor could not turn {self._forces(self.stalled)}")
        if rest := [n for n in self.touching if n not in {*self.moving, *self.stalled}]:
            said.append(f"it pressed on {self._forces(rest)}")
        return "; ".join(said)

    def _forces(self, names: Sequence[str]) -> str:
        own = [f"{n} ({f:.0f} N)" if (f := self.touching[n]) >= 1 else f"{n} (under 1 N)" for n in names]
        return ", ".join(own[:SHOWN]) + (f" and {len(own) - SHOWN} more" if len(own) > SHOWN else "")


@dataclass(frozen=True, eq=False, slots=True)
class Journey:
    """One piece, at every :data:`TICK` while it was inside.

    ``where`` is its middle in mm, and ``waits`` says when another piece was right before it. ``left`` pieces
    were still inside when the run ended.
    """

    piece: int
    size: float
    times: Series
    where: Series
    waits: Flags
    left: bool = False

    def steps(self) -> list[Step]:
        """Its slowest place, and every other one at which it needed :data:`LONG` or more, slowest first."""
        away = self._away()
        moved = np.linalg.norm(np.gradient(self.where, axis=0), axis=1) if len(away) > 1 else np.zeros(1)
        inside = np.clip((1 - away) * self.size / np.maximum(moved, 1e-6) + 0.5, 0, 1)  # of each tick
        inside = np.triu(inside) - np.eye(len(away)) / 2
        needed = TICK * inside[:, ~self.waits].sum(axis=1)  # from each row until it was its own size away
        if self.left:
            needed[away[-1] < 1 + AHEAD] = 0  # it is not done with the steps from there
        out = list[Step]()
        while (free := np.where(self.waits, 0, needed)).max() >= (LONG if out else TICK):
            top = int(np.argmax(free))
            a, b = next(s for s in _stretches(needed >= ALIKE * free[top]) if s[0] <= top < s[1])
            slowest = a + np.flatnonzero(free[a:b] >= 0.95 * free[top])  # all equal where it kept its speed
            middle = int(slowest[len(slowest) // 2])
            step = self._step(middle + np.flatnonzero((away[middle] < 1)[middle:] & ~self.waits[middle:]))
            step = replace(step, returns=len(_stretches(away[middle, middle:] < 1)) - 1)
            # A quarter of the first step may lie before the slow stretch, and one of the last step after it.
            first = a and a + int(np.argmax(away[a, a:] >= 0.25))
            last = b - 2 + int(np.argmax(np.append(away[b - 1, b - 1 :], 1) >= 0.75))
            way = step.way if step.stood else self.where[first : max(first, last) + 1]
            out.append(replace(step, needed_s=float(free[top]), way=way))
            needed[away[a:b].min(axis=0) < 1 + AHEAD] = 0  # a step from there has a part of this one in it
        return out

    def last_step(self) -> Step:
        """What it has done since it came within its own size of its last place, for a piece that is left.

        For one that still waits behind another piece, or did until just now, ``start_s`` and ``end_s`` hold
        that time as well.
        """
        # In a queue they stand their size apart, so a little more than that is far.
        far = np.flatnonzero(np.linalg.norm(self.where - self.where[-1], axis=1) >= 1.05 * self.size)
        rows = np.arange(far[-1] + 1 if len(far) else 0, len(self.where))
        free = rows[~self.waits[rows]]
        needed = TICK * len(free)
        return replace(self._step(rows if self.waits[-1] or needed < LONG else free), needed_s=needed)

    def _away(self) -> Series:
        """How far it was in each row from where it was in each other one, in its own size."""
        return np.linalg.norm(self.where[:, None] - self.where, axis=2) / self.size

    def _step(self, own: NDArray[np.intp]) -> Step:
        """What it did in these rows."""
        at = np.median(self.where[own], axis=0)
        close = own[np.linalg.norm(self.where[own] - at, axis=1) < SPOT * self.size]
        stood = len(close) >= STOOD * len(own)
        a, b = (close if stood else own)[[0, -1]]
        x, y, z = map(float, at)
        return Step(
            self.piece, TICK * len(own), stood, (x, y, z), float(self.times[a]), float(self.times[b]),
            float(np.linalg.norm(self.where[b] - self.where[a])), at[None],
        )  # fmt: skip

    def got_nowhere(self, seconds: float) -> bool:
        """Whether it got on by less than a quarter of its size in so many seconds at the end.

        One that goes to and fro is at one end of its swing or at the other when the run ends. So when it kept
        within its own size for twice that time, the middle of its places in each half is compared.
        """
        rows = max(1, round(seconds / TICK))
        if len(self.where) < rows:
            return False
        off = np.linalg.norm(self.where[-rows:] - self.where[-1], axis=1)
        if off.max() < AHEAD * self.size:
            return True
        last = self.where[-2 * rows :]
        if len(last) < 2 * rows or np.linalg.norm(np.ptp(last, axis=0)) >= self.size:
            return False
        return bool(np.linalg.norm(last[rows:].mean(axis=0) - last[:rows].mean(axis=0)) < AHEAD * self.size)

    def got_past(self, at: Vec3) -> bool:
        """Whether it was at this point, and is not there any more."""
        close = np.linalg.norm(self.where - np.array(at), axis=1) < self.size / 2
        return bool(close.any()) and not close[-1]


def journeys(run: Run) -> list[Journey]:
    """Every piece that was let go: first those that are gone, in that order, then the others.

    Of those that are left, the one with the least way to go is the first.
    """
    each = round(TICK / RECORD)
    where = run.where[::each]
    sizes = np.array([across(p.part) for p in run.scene.pieces])
    ahead, inside, went = np.full_like(where, math.nan), np.isfinite(where[:, :, 0]), gone(run)
    order = [i for i in _order(run, where) if inside[:, i].any()]  # another was gone before the first look
    for i in order:
        own = np.flatnonzero(inside[:, i])
        ahead[own, i] = _ahead(run, where, own, i, sizes)
    out = list[Journey]()
    for turn, i in enumerate(order):
        span = (sizes + sizes[i]) / 2
        away = np.linalg.norm(where - ahead[:, i, None], axis=2) / span
        # Of two that are in the way of each other, only the one that goes later waits.
        both = np.linalg.norm(where[:, i, None] - ahead, axis=2) / span < OVERLAP
        both[:, order[:turn]] = False
        near = np.where(both | np.isnan(away), math.inf, away).min(axis=1)[inside[:, i]]
        waits = np.zeros(len(near), dtype=bool)
        for a, b in _stretches(near < OVERLAP):
            if (b - a) * TICK < MOMENT - 1e-9:
                continue
            last = b
            while last - a > 1 and near[last - 1] > near[last - 2]:
                last -= 1  # it waited only until the one before it began to move off
            waits[a:last] = True
        own = inside[:, i]
        left = bool(np.isnan(went[i]))
        out.append(Journey(i, float(sizes[i]), run.times[::each][own], where[own, i], waits, left))
    return out


def gone(run: Run) -> Series:
    """The s at which each piece went out through the exit or was lost, NaN for one that is left."""
    at = run.left.copy()
    for one in run.lost:
        at[one.piece] = one.at_s
    return at


def _order(run: Run, where: Series) -> list[int]:
    """The pieces as they went, then those that did not, the one with the least way to go first.

    How far each still had to go is read from the way that others took to the exit. When none has come out
    yet, it is the straight distance to the exit.
    """
    ways, to_go = list[Series](), list[Series]()
    for k in np.flatnonzero(np.isfinite(run.left)):
        way = where[np.isfinite(where[:, k, 0]), k]
        steps = np.linalg.norm(np.diff(way, axis=0), axis=1)
        ways.append(way)
        to_go.append(np.append(np.cumsum(steps[::-1])[::-1], 0.0)[: len(way)])
    if not sum(map(len, ways)):
        assert run.scene.exit is not None
        ways, to_go = [np.array([run.scene.exit.origin])], [np.zeros(1)]
    points, rest, far = np.concatenate(ways), np.concatenate(to_go), dict[int, float]()
    went = gone(run)
    for i in np.flatnonzero(np.isnan(went)):
        there = where[np.isfinite(where[:, i, 0]), i]
        if len(there):
            away = np.linalg.norm(points - there[-1], axis=1)
            far[int(i)] = float(rest[np.argmin(away)] + away.min())
    out = [int(i) for i in np.argsort(went) if np.isfinite(went[i])]
    return [*out, *sorted(far, key=far.__getitem__)]


def _ahead(run: Run, where: Series, own: NDArray[np.intp], i: int, sizes: Series) -> Series:
    """For each moment, the point a little further on the way of piece ``i``."""
    x, far = where[own, i], AHEAD * sizes[i]
    later = np.triu(np.linalg.norm(x[None] - x[:, None], axis=2) >= far)
    out = x[np.argmax(later, axis=1)]
    for k in np.flatnonzero(~later.any(axis=1)):
        out[k] = x[k] + far * _onward(run, where, x[k], i, sizes)
    return out


def _onward(run: Run, where: Series, here: Series, i: int, sizes: Series) -> Series:
    """Which way a piece at this place would go: as the nearest of those that came out went on from there."""
    gate = run.scene.exit
    assert gate is not None
    best, way = math.inf, np.array(gate.z_axis)
    if np.isfinite(run.left[i]):
        return way  # it is at the exit
    for k in np.flatnonzero(np.isfinite(run.left)):
        path = where[np.isfinite(where[:, k, 0]), k]
        if not len(path):
            continue
        away = np.linalg.norm(path - here, axis=1)
        near = int(np.argmin(away))
        if away[near] < best:
            steps = path[near:] - path[near]
            size = np.linalg.norm(steps, axis=1)
            on = np.flatnonzero(size >= AHEAD * sizes[k])
            best, way = away[near], steps[on[0]] / size[on[0]] if len(on) else np.array(gate.z_axis)
    if math.isinf(best) and np.linalg.norm(to := np.array(gate.origin) - here) > 0:
        return to / np.linalg.norm(to)
    return way


def _stretches(flags: Flags) -> list[tuple[int, int]]:
    """The first row of each unbroken stretch of true ones, and the first row after it."""
    edges = np.flatnonzero(np.diff(np.concatenate(([0], flags.astype(int), [0]))))
    return [(int(a), int(b)) for a, b in zip(edges[::2], edges[1::2], strict=True)]


def across(part: Part) -> float:
    """The largest distance across a piece, in mm: the diameter of a ball."""
    return size_of(shapes_of(part))
