"""How many pieces came out of a run, how fast, and what held up the others.

    from frccad.sim.flow import count

    found = count(simulate(scene, 6))
    print(found)                      # it starts with JAMMED, STOPS AND STARTS or SLOW BUT STEADY if it is so
    found.stops[0].touching           # what the first piece that stood still pressed on, in newtons

**Slow, stopping and jammed are three different faults**, and each needs another repair. So whenever nothing
came out for :data:`JAM` or longer, this looks at the piece that was next. It either kept moving, or it stood
still somewhere, and then the text says where, for how long, and what it touched there.

The newtons hold for the grip and squash that went in. With numbers that nobody measured, only the place and
the order of the parts mean something.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np
from numpy.typing import NDArray

from frccad.core.frames import Vec3
from frccad.core.part import Part
from frccad.sim.run import Lost, Run, size_of, spot
from frccad.sim.scene import RECORD, Measured
from frccad.sim.shapes import shapes_of

JAM = 1.0  # s: when nothing comes out for this long although a piece is there, look why. Our choice
SAME_MOMENT = 0.05  # s: pieces that come out this close together came side by side
FEW = 5  # pieces: fewer than this say nothing about a rate
LOOK = 0.5  # s: a piece stands still while it moves less than STILL of its size in this time
STILL = 0.05  # so an even flow of less than one piece in 10 s counts as standing still. Our choice
AGAIN = 1.5  # a stop up to this many times as long as one that cleared before may clear as well
LIGHT = 0.02  # of the hardest push on a piece: anything lighter only brushes it
SHOWN = 3  # stops, lost pieces and things that a piece touches: more than this many are only counted


@dataclass(frozen=True, slots=True)
class Stop:
    """A time in which nothing came out, because the next piece got nowhere.

    ``stood_s`` is how long that piece stood still in one place, with its middle ``at`` a point in robot
    coordinates. It is 0 when the piece moved, but got only ``moved_mm`` further. ``touching`` gives the
    newtons on each thing that it touched then, the hardest first. ``moving`` names the driven parts among
    them, and ``stalled`` those whose motor could not turn them.
    """

    start_s: float
    end_s: float
    piece: int
    stood_s: float
    moved_mm: float
    at: Vec3
    touching: dict[str, float]
    moving: tuple[str, ...] = ()
    stalled: tuple[str, ...] = ()

    @property
    def seconds(self) -> float:
        return self.end_s - self.start_s

    def __str__(self) -> str:
        what = (
            f"stood still for {self.stood_s:.1f} s" if self.stood_s else f"got only {self.moved_mm:.0f} mm on"
        )
        text = f"piece {self.piece} {what}, with its middle at {spot(self.at)}. "
        if not self.touching:
            return text + "It touched nothing for long"
        said = [
            f"{self._forces(self.moving)} moved against it" if self.moving else "No moving part touched it"
        ]
        if self.stalled:
            said.append(f"the motor could not turn {self._forces(self.stalled)}")
        if rest := [n for n in self.touching if n not in {*self.moving, *self.stalled}]:
            said.append(f"it pressed on {self._forces(rest)}")
        return text + "; ".join(said)

    def _forces(self, names: Sequence[str]) -> str:
        own = [f"{n} ({f:.0f} N)" if (f := self.touching[n]) >= 1 else f"{n} (under 1 N)" for n in names]
        return ", ".join(own[:SHOWN]) + (f" and {len(own) - SHOWN} more" if len(own) > SHOWN else "")


@dataclass(frozen=True, slots=True, kw_only=True)
class Count:
    """Pieces that came out, and what became of the others.

    ``fed`` counts every piece that was asked for and due before the end. ``per_second`` is a rate of flow
    only when all of them came through: those after the first moment, over the time from the first to the
    last. While any is left it is ``passed / seconds``, so that a layout that jams can never look fast. It is
    None when none came, and when none is left but fewer than :data:`FEW` came through.

    ``verdict`` is ``"JAMMED"``, ``"STOPS AND STARTS"``, ``"SLOW BUT STEADY"``, ``"NOT FINISHED"``, or nothing
    when all of them came through without a stop. ``stops`` are the times in which nothing came out for
    :data:`JAM` or longer because the next piece got nowhere. ``stuck`` are the pieces that got nowhere when
    the run ended in such a stop, the one with the least way to go first. ``arch`` is the hardest row of them
    that press on each other between two parts that stand still, and ``arch_n`` the least push in it.

    ``longest_wait_s`` is the longest time in which nothing came out although a piece was inside or waiting to
    come in, whether that piece moved or not. ``every_s`` is the usual time between two that came out.
    """

    fed: int
    passed: int
    per_second: float | None
    measured_by: Measured | None
    seconds: float  # length of the run
    verdict: str = ""
    longest_wait_s: float = 0.0
    wait_from_s: float = 0.0  # when the longest wait began
    every_s: float | None = None
    stopped_s: float = 0.0  # from the last piece out to the end, while others were left
    waiting: int = 0  # never found a free place to start
    lost: tuple[Lost, ...] = ()  # fell or flew out somewhere else
    stops: tuple[Stop, ...] = ()
    stuck: tuple[Stop, ...] = ()
    arch: tuple[str, ...] = ()
    arch_n: float = 0.0
    next_m_s: float | None = None  # usual speed of the next piece while nothing came out
    feeder_set_pace: bool = False  # the mechanism may be able to take more
    notes: tuple[str, ...] = ()

    @property
    def is_measured(self) -> bool:
        return self.measured_by is not None

    @property
    def left(self) -> int:
        """Pieces that were still inside, or waiting to come in, when the run ended."""
        return self.fed - self.passed - len(self.lost)

    @property
    def jammed(self) -> bool:
        """The run ended with pieces left and the next one getting nowhere, and it had not cleared before."""
        return self.verdict == "JAMMED"

    def __str__(self) -> str:
        return self.report(
            f'contact_sheet(run.picture(robot, at={self.look_at_s:g}), Path("out/jam.png"), section="y")'
        )

    @property
    def look_at_s(self) -> float:
        """The best moment for a picture: the end of the run or, when it went on, of the longest stop."""
        if self.stuck or not self.stops:
            return self.seconds
        return round(max(self.stops, key=lambda s: s.seconds).end_s - 0.1, 1)

    def report(self, look: str = "") -> str:
        """The result in words. ``look`` is what to do to see a picture of a stop."""
        lines = [self._headline()]
        if self.left:
            behind = f"left behind: {self.left - self.waiting} inside"
            if self.stuck:
                behind += f" ({len(self.stuck)} of them got nowhere)"
            lines.append(behind + (f", and {self.waiting} never found room to start" if self.waiting else ""))
        lines += self._why()
        if look and (self.stuck or self.stops):
            lines.append(f"look where they stopped: {look}")
        for what in self.lost[:SHOWN]:
            lines.append(f"fell or flew out somewhere else: {what}")
        if len(self.lost) > SHOWN:
            lines.append(f"{len(self.lost) - SHOWN} more fell or flew out: print(*run.lost)")
        if self.feeder_set_pace and not self.jammed:
            lines.append(
                "THE FEEDER SET THIS PACE: no piece had to wait for the one before it, so the mechanism may "
                "be able to take more. Start with a heap(...) to find its limit"
            )
        if self.is_measured:
            lines.append(f"grip and squash: {self.measured_by}. Check the rate against the real mechanism")
        else:
            lines.append(
                "TRIAL: grip and squash were not measured, so this says nothing about a real robot. "
                "Use it only to compare layouts"
            )
        return "\n".join([*lines, *self.notes])

    def _headline(self) -> str:
        came, first = f"{self.passed} of {self.fed} pieces came through", self.verdict and f"{self.verdict}: "
        every = (
            f", one every {self.every_s:.1f} s," if self.every_s and self.verdict == "SLOW BUT STEADY" else ""
        )
        if not self.left:
            if self.per_second is None:
                return f"{first}{came}: too few to give a rate" if self.passed else f"{first}{came}"
            return f"{first}{came}{every or ','} {self.per_second:.1f} a second in this simulation"
        if not self.passed:
            return f"{first}{came} in {self.seconds:g} s"
        rate = f"{self.passed} in {self.seconds:g} s is {self.passed / self.seconds:.1f} a second"
        if self.jammed:
            return f"{first}{came}, and then nothing for the last {self.stopped_s:.1f} s. {rate}"
        return f"{first}{came}{every} when the {self.seconds:g} s were over. {rate}. Run it for longer"

    def _why(self) -> list[str]:
        """What the next piece did while nothing came out."""
        arch = []
        if self.arch:
            arch.append(
                f"the hardest row: {' > '.join(self.arch)}, each pressing with {self.arch_n:.0f} N or more. "
                "Its two ends stand still. Where it lies across the way it is an arch: make one end move, or "
                "the way wider"
            )
        if self.jammed:
            return [*(str(s) for s in self.stuck[:SHOWN]), *arch]
        if self.stops:
            times = "once" if len(self.stops) == 1 else f"{len(self.stops)} times"
            worst = sorted(self.stops, key=lambda s: -s.seconds)[:SHOWN]
            return [
                f"nothing came out {times} for {JAM:g} s or longer, because the next piece got nowhere"
                + (". The longest:" if len(self.stops) > SHOWN else ":"),
                *(f"  from {s.start_s:.1f} to {s.end_s:.1f} s, {s}" for s in worst),
                *arch,
            ]
        speed = f"kept moving, at {self.next_m_s:.2f} m/s" if self.next_m_s else "was not inside yet"
        if self.verdict == "SLOW BUT STEADY":
            return [
                f"nothing stopped: whenever nothing came out, the next piece {speed}. So look at the speed "
                "and the grip of the rollers, not for an arch"
            ]
        if self.stopped_s >= JAM:
            return [f"nothing came out for the last {self.stopped_s:.1f} s, but the next piece {speed}"]
        if self.passed < 2:
            return []
        wait = f"longest wait for the next one: {self.longest_wait_s:.2f} s"
        if self.longest_wait_s >= JAM:
            until = self.wait_from_s + self.longest_wait_s
            wait += f", from {self.wait_from_s:.1f} to {until:.1f} s. It {speed}"
        return [wait]


def count(run: Run) -> Count:
    """How many pieces went out through the scene's ``exit``, how fast they came, and what held them up."""
    if run.scene.exit is None or run.scene.feel is None:
        raise ValueError("the scene needs an exit=Frame(...) for its pieces to leave by")
    end = round(float(run.times[-1]), 3)
    came = np.array([p.when for p in run.scene.pieces])  # when each wanted to start
    due = came <= end
    order = [int(i) for i in np.argsort(run.left) if np.isfinite(run.left[i])]
    left = due & np.isnan(run.left)
    left[[g.piece for g in run.lost]] = False
    # Time in which nothing came out counts from when there was a piece to come out.
    waits, before = list[tuple[float, float, int]](), 0.0  # from, to, and the piece that was next
    for i in order:
        there = came[(due & (run.left >= run.left[i])) | left]
        waits.append((max(before, float(there.min())), float(run.left[i]), i))
        before = float(run.left[i])
    later = waits[1:]  # without the way of the very first piece
    apart = [b - a for a, b, _ in later if b - a > SAME_MOMENT]
    usual = float(np.median(apart)) if len(apart) > 1 else math.inf
    stops = [s for a, b, i in waits if b - a >= JAM and (s := _stop(run, i, a, b, usual))]
    stopped, stuck, calm = 0.0, list[Stop](), [w for w in waits if w[1] - w[0] >= JAM]
    if left.any():
        start = max(before, float(came[left].min()))
        stopped, inside = end - start, _least_to_go_first(run)
        later.append((start, end, inside[0] if inside else -1))
        if inside and stopped >= JAM:
            calm.append(later[-1])
            stuck = [s for i in inside if (s := _stop(run, i, start, end, usual, now=True))]
            if stuck and stuck[0].piece != inside[0]:
                stuck = []  # the next one still moves
    cleared = max((s.seconds for s in stops), default=0.0)
    feeder = _feeder_set_pace(run)
    if stuck:
        verdict = "JAMMED" if stopped > AGAIN * cleared else "STOPS AND STARTS"
        stops.append(stuck[0])
    elif stops:
        verdict = "STOPS AND STARTS"
    elif JAM <= usual < math.inf and not feeder:
        verdict = "SLOW BUT STEADY"
    else:
        verdict = "NOT FINISHED" if left.any() else ""
    speeds = [np.linalg.norm(run.speed_m_s[run.rows(a, b), i], axis=1) for a, b, i in calm]
    times, passed, rate = run.left[order], len(order), None
    if left.any():
        rate = passed / end if passed else None
    elif passed >= FEW and times[-1] - times[0] > SAME_MOMENT:
        rate = float((times > times[0] + SAME_MOMENT).sum() / (times[-1] - times[0]))
    arch_n, arch = _hardest_row(run, [s.piece for s in stuck]) if stuck else (0.0, ())
    longest = max(((b - a, a) for a, b, _ in later), default=(0.0, 0.0))
    pauses = np.diff(times)
    return Count(
        fed=int(due.sum()), passed=passed, per_second=rate, measured_by=run.scene.feel.measured_by,
        seconds=end, verdict=verdict, longest_wait_s=longest[0], wait_from_s=longest[1], stopped_s=stopped,
        every_s=float(np.median(pauses[pauses > SAME_MOMENT])) if (pauses > SAME_MOMENT).any() else None,
        waiting=int((due & np.isnan(run.released)).sum()), lost=run.lost, stops=tuple(stops),
        stuck=tuple(stuck), arch=arch, arch_n=arch_n,
        next_m_s=float(np.nanmedian(np.concatenate(speeds))) if speeds else None, feeder_set_pace=feeder,
        notes=run.notes,
    )  # fmt: skip


def _stop(run: Run, piece: int, start: float, end: float, usual: float, *, now: bool = False) -> Stop | None:
    """What held a piece up in that time, or None when it got on. ``now``: only if it does so at the end.

    In a queue each piece gets one place further for each one that comes out. So one that got less far,
    although the wait was longer than the ``usual`` one, is held up as well, even if it creeps on.
    """
    began = max(start, float(run.released[piece]))
    rows = run.rows(began, end)
    still, at = _still(run, piece)[rows], run.where[rows, piece]
    at = at[np.isfinite(at[:, 0])]
    if not len(at):
        return None
    moved = float(np.linalg.norm(at[-1] - at[0]))
    edges = np.flatnonzero(np.diff([0, *still, 0]))
    first, last = max(zip(edges[::2], edges[1::2], strict=True), key=lambda e: e[1] - e[0], default=(0, 0))
    if now and last < len(still) - 1:
        first = last = 0
    stood = (last - first) * RECORD
    if stood >= min(JAM, (end - start) / 2):
        a, b = (float(run.times[rows][k]) for k in (first, last - 1))
    else:
        coarse = at[:: round(0.1 / RECORD)]
        way = float(np.linalg.norm(np.diff(coarse, axis=0), axis=1).sum())
        slow = end - start > AGAIN * usual and moved < across(run.scene.pieces[piece].part)
        if moved >= way / 2 and not slow:
            return None  # it was on its way
        stood, a, b = 0.0, began, end
    x, y, z = map(float, np.nanmean(run.where[run.rows(a, b), piece], axis=0))
    touching = run.touching(piece, a, b)
    touching = {n: f for n, f in touching.items() if f > LIGHT * max(touching.values())}
    link = {c.part: k.name for k in run.scene.mechanism.links for c in k.colliders}
    driven = {n: float(np.abs(run.rates[link[n]][run.rows(a, b)]).mean()) for n in touching
              if link.get(n) in run.rates}  # fmt: skip
    return Stop(
        start, end, piece, stood, moved, (x, y, z), touching,
        tuple(n for n, speed in driven.items() if speed > 1),
        tuple(n for n, speed in driven.items() if speed <= 1 and run.scene.moves(link[n]) == "volts"),
    )  # fmt: skip


def _hardest_row(run: Run, pieces: Sequence[int]) -> tuple[float, tuple[str, ...]]:
    """The least push in a row of two pieces or more between two parts that stand still, and the row.

    Of all such rows at the end of the run it is the one in which that push is the hardest: pushes are added
    from the hardest down, until they join two parts.
    """
    end = float(run.times[-1])
    push = {f"piece {i}": run.touching(i, end - LOOK, end) for i in pieces}
    link = {c.part: k.name for k in run.scene.mechanism.links for c in k.colliders}
    near: dict[str, list[str]] = {name: [] for name in push}
    feet: dict[str, list[str]] = {name: [] for name in push}
    pushes = [(newtons, one, other) for one, on in push.items() for other, newtons in on.items()]
    for newtons, one, other in sorted(pushes, reverse=True):
        if other in push:
            near[one].append(other)
        elif not other.startswith("piece ") and link.get(other) not in run.rates:
            feet[one].append(other)
        for first in push:
            for foot in feet[first]:
                rows, seen = [[first]], {first}
                for row in rows:  # it grows while it is read, so the shortest rows come first
                    ends = [f for f in feet[row[-1]] if f != foot]
                    if len(row) > 1 and ends:
                        return newtons, (foot, *row, ends[0])
                    rows += [[*row, name] for name in near[row[-1]] if name not in seen]
                    seen.update(near[row[-1]])
    return 0.0, ()


def _still(run: Run, piece: int) -> NDArray[np.bool_]:
    """For each recorded moment, whether the piece stood still: it is in a :data:`LOOK` in which it did."""
    at, look = run.where[:, piece], round(LOOK / RECORD)
    if len(at) <= look:
        return np.zeros(len(at), dtype=bool)
    short = np.linalg.norm(at[look:] - at[:-look], axis=1) < STILL * across(run.scene.pieces[piece].part)
    return np.convolve(short, np.ones(look + 1)) > 0.5


def _least_to_go_first(run: Run) -> list[int]:
    """The pieces inside at the end. How far each still had to go is read from the way that others took.

    When none has come out yet, it is the straight distance to the exit.
    """
    here = run.where[-1]
    inside = np.flatnonzero(np.isfinite(here[:, 0]))
    ways, to_go = [], []
    for k in np.flatnonzero(np.isfinite(run.left)):
        way = run.where[np.isfinite(run.where[:, k, 0]), k]
        steps = np.linalg.norm(np.diff(way, axis=0), axis=1)
        ways.append(way)
        to_go.append(np.append(np.cumsum(steps[::-1])[::-1], 0.0)[: len(way)])
    if not ways:
        assert run.scene.exit is not None
        ways, to_go = [np.array([run.scene.exit.origin])], [np.zeros(1)]
    points, rest = np.concatenate(ways), np.concatenate(to_go)
    far = {}
    for i in map(int, inside):
        away = np.linalg.norm(points - here[i], axis=1)
        far[i] = float(rest[np.argmin(away)] + away.min())
    return sorted(far, key=far.__getitem__)


def _feeder_set_pace(run: Run) -> bool:
    """Whether the pieces came out as fast as they were let go one by one, and never had to queue.

    The first one had an empty mechanism before it. If a queue had reached the start, the later ones would
    have had to wait there for longer. If one had grown inside, they would have come out more slowly. When
    they come out touching each other, the mechanism is full and can take no more.
    """
    pieces, places = run.scene.pieces, dict[int, list[int]]()
    for i, piece in enumerate(pieces):
        same = (k for k in places if math.dist(pieces[k].at, piece.at) < across(piece.part) / 2)
        if piece.when <= run.times[-1]:
            places.setdefault(next(same, i), []).append(i)
    found = False
    for queue in places.values():
        if np.isnan(run.released[queue]).any():
            return False  # it reached the start
        own = np.array([i for i in sorted(queue, key=run.released.__getitem__) if np.isfinite(run.left[i])])
        if len(own) < FEW:
            continue
        out, there = run.released[own], np.array([pieces[i].when for i in own])
        held = out[1:] - np.maximum(out[:-1], there[1:])
        if (held > 1.2 * held[0] + 0.01).any() or np.ptp(run.left[own]) > 1.1 * np.ptp(out):
            return False
        row = np.searchsorted(run.times, run.left[own[:-1]]) - 1  # just before each of them went out
        apart = np.linalg.norm(run.where[row, own[:-1]] - run.where[row, own[1:]], axis=1)
        apart = apart[np.isfinite(apart)]  # the next one may not have been there yet
        if len(apart) and np.median(apart) <= 1.1 * across(pieces[own[0]].part):
            return False
        found = True
    return found


def across(part: Part) -> float:
    """The largest distance across a piece, in mm: the diameter of a ball."""
    return size_of(shapes_of(part))
