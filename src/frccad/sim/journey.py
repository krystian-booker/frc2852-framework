"""What each piece did on its way through: where it stood still, and whether its way was free.

    from frccad.sim.journey import journeys

    for one in journeys(run):
        print(one.piece, one.stood_s, one.open_m_s)       # s that it stood still, and m/s when it did not

A piece that stands still is not always held up. In a hopper, or behind a full channel, it waits for the
one before it. So this asks two things of every piece, at every moment:

* **Does it get on?** It stands still while it moves less than a fifth of its own size in a second. In a flow
  that is as slow as that everywhere, the limit is half of the usual speed.
* **Is its way free?** Its way is where it went next. A piece that never went on would go the way that others
  took from there. The way is free when the piece could get on by a quarter of its size and run into no other.

What counts for the flow is what a piece did since it last waited behind another one. If it stood still
before that, it has caught up again, so nobody behind it lost any time.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np
from numpy.typing import NDArray

from frccad.core.part import Part
from frccad.sim.run import Run, Series, size_of
from frccad.sim.scene import RECORD
from frccad.sim.shapes import shapes_of

Flags = NDArray[np.bool_]
TICK = 0.05  # s between the moments that are looked at
LOOK = 0.5  # s over which a piece must get on
CREEP, STILL = 0.2, 0.1  # of its size in a second: slower than the first is standing still, unless all the
# pieces go like that. Slower than the second always is, so an even flow of one piece in 10 s. Our choice
AHEAD = 0.25  # of its size: the piece of way that must be free
OVERLAP = 0.95  # pieces that are squeezed come a little closer to each other than their size
MOMENT = 0.2  # s: another piece that is in the way for less than this only passes by


@dataclass(frozen=True, eq=False, slots=True)
class Journey:
    """One piece, at every :data:`TICK` while it was inside.

    ``waits`` says when another piece was right before it, ``still`` when it stood still, and ``where`` is its
    middle in mm. ``open`` is the first row after it last waited behind another piece, and ``open_m_s`` its
    usual speed from there on, without the time that it stood still.
    """

    piece: int
    size: float
    times: Series
    where: Series
    waits: Flags
    still: Flags
    open: int
    open_m_s: float | None

    @property
    def stood_s(self) -> float:
        """How long it has stood still in all since it last waited behind another piece."""
        return TICK * int(self.still[self.open :].sum())

    @property
    def moved_s(self) -> float:
        """How long it has got on since then."""
        return TICK * int((~self.still[self.open :]).sum())

    @property
    def step_s(self) -> float:
        """The time that it needed to get on by its own size. The next piece in its row cannot be quicker."""
        return self.size / 1000 / self.open_m_s if self.open_m_s else 0.0

    @property
    def still_since(self) -> int:
        """The first row of the time at the end in which it stood still. After the last row if it did not."""
        moving = np.flatnonzero(~self.still)
        return int(moving[-1]) + 1 if len(moving) else 0

    def stands(self, first: int, last: int) -> list[tuple[int, int]]:
        """From which row to which it stood still with its way free, between two rows."""
        return [(first + a, first + b) for a, b in _stretches((self.still & ~self.waits)[first:last])]

    @property
    def caught_up(self) -> list[tuple[int, int]]:
        """The longest stand of each time that its way was free, before it waited behind another one again."""
        free = [(a, b) for a, b in _stretches(~self.waits) if b <= self.open]
        return [max(own, key=lambda s: s[1] - s[0]) for a, b in free if (own := self.stands(a, b))]


def journeys(run: Run) -> list[Journey]:
    """What every piece did that was let go: first those that came out, in that order, then the others.

    Of those that are left, the one with the least way to go is the first.
    """
    each = round(TICK / RECORD)
    where, speed = run.where[::each], np.linalg.norm(run.speed_m_s[::each], axis=2)
    sizes = np.array([across(p.part) for p in run.scene.pieces])
    came_out = np.isfinite(run.left)
    rows = {i: r for i in range(len(sizes)) if len(r := np.flatnonzero(np.isfinite(where[:, i, 0])))}
    rows = {i: rows[i] for i in _order(run, where) if i in rows}
    waits, opens = dict[int, Flags](), dict[int, int]()
    for turn, (i, own) in enumerate(rows.items()):
        first = list(rows)[:turn]  # a piece can only wait for those that go before it
        waits[i], opens[i] = np.zeros(len(own), dtype=bool), 0
        if not first:
            continue
        away = np.linalg.norm(where[own][:, first] - _ahead(run, where, own, i, sizes)[:, None], axis=2)
        away = np.nan_to_num(away / (sizes[first] + sizes[i]) * 2, nan=math.inf).min(axis=1)
        for a, b in _stretches(away < OVERLAP):
            if (b - a) * TICK < MOMENT - 1e-9:
                continue
            last = b
            while last - a > 1 and away[last - 1] > away[last - 2]:
                last -= 1  # it waited only until the one before it began to move off
            waits[i][a:last], opens[i] = True, last
    # What is usual here: of the pieces that came out, or of all of them when none did.
    usual = list[float]()
    for i, own in rows.items():
        speeds = 1000 / sizes[i] * speed[own[opens[i] :], i]  # of its size in a second
        if (came_out[i] or not came_out.any()) and (speeds > STILL).any():
            usual.append(float(np.median(speeds[speeds > STILL])))
    limit = min(CREEP, max(STILL, float(np.median(usual)) / 2)) if usual else CREEP
    out = []
    for i, own in rows.items():
        still = _still(where[own, i], limit * sizes[i], AHEAD * sizes[i])
        going = speed[own, i][opens[i] :][~still[opens[i] :]]
        out.append(
            Journey(
                i, float(sizes[i]), run.times[::each][own], where[own, i], waits[i], still, opens[i],
                float(np.median(going)) if len(going) else None,
            )
        )  # fmt: skip
    return out


def _order(run: Run, where: Series) -> list[int]:
    """The pieces as they came out, then those that did not, the one with the least way to go first.

    How far each still had to go is read from the way that others took. When none has come out yet, it is the
    straight distance to the exit.
    """
    out = [int(i) for i in np.argsort(run.left) if np.isfinite(run.left[i])]
    ways, to_go = list[Series](), list[Series]()
    for k in out:
        way = where[np.isfinite(where[:, k, 0]), k]
        steps = np.linalg.norm(np.diff(way, axis=0), axis=1)
        ways.append(way)
        to_go.append(np.append(np.cumsum(steps[::-1])[::-1], 0.0)[: len(way)])
    if not sum(map(len, ways)):
        assert run.scene.exit is not None
        ways, to_go = [np.array([run.scene.exit.origin])], [np.zeros(1)]
    points, rest, far = np.concatenate(ways), np.concatenate(to_go), dict[int, float]()
    for i in set(range(where.shape[1])) - set(out):
        there = where[np.isfinite(where[:, i, 0]), i]
        if len(there):
            away = np.linalg.norm(points - there[-1], axis=1)
            far[i] = float(rest[np.argmin(away)] + away.min())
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


def _still(at: Series, limit: float, on: float) -> Flags:
    """For each moment, whether it is in a :data:`LOOK` in which the piece moved less than ``limit`` mm/s.

    A piece that rocks on the spot stands still as well: a shorter move ends that only when it goes further
    than ``on`` mm.
    """
    look = round(LOOK / TICK)
    if len(at) <= look:
        return np.zeros(len(at), dtype=bool)
    short = np.linalg.norm(at[look:] - at[:-look], axis=1) < limit * LOOK
    still = np.convolve(short, np.ones(look + 1)) > 0.5
    for a, b in _stretches(~still):
        if a and b - a < look and (np.linalg.norm(at[a:b] - at[a - 1], axis=1) < on).all():
            still[a:b] = True
    return still


def _stretches(flags: Flags) -> list[tuple[int, int]]:
    """The first row of each unbroken stretch of true ones, and the first row after it."""
    edges = np.flatnonzero(np.diff(np.concatenate(([0], flags.astype(int), [0]))))
    return [(int(a), int(b)) for a, b in zip(edges[::2], edges[1::2], strict=True)]


def across(part: Part) -> float:
    """The largest distance across a piece, in mm: the diameter of a ball."""
    return size_of(shapes_of(part))
