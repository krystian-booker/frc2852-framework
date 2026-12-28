"""How many pieces came out of a run, how fast, and where they needed the most time.

    from frccad.sim.flow import count

    found = count(simulate(scene, 6))
    print(found)                      # starts with JAMMED or SLOW IN PLACES if it is so
    found.places[0].steps[0].touching  # what the slowest piece touched at the slowest place, in newtons

**One number for each piece and place**: the seconds that the piece needed there to get on by its own size,
with its way free (:mod:`frccad.sim.journey`). It is the same number for a piece that stands still and for one
between slow rollers, so they stand in one list. The next piece in the row cannot come sooner.

* ``JAMMED``: a piece stood still to the end, and nothing else got on.
* ``SLOW IN PLACES``: a piece needed :data:`~frccad.sim.journey.LONG` or more at some place.
* Without a word, no piece did. The slowest place is given all the same.

The newtons hold for the grip and squash that went in. With numbers that nobody measured, only the place and
the order of the parts mean something.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass, replace
from statistics import median_low

import numpy as np

from frccad.core.frames import Vec3
from frccad.sim.journey import AHEAD, ALIKE, LONG, SHOWN, TICK, Journey, Step, across, gone, journeys
from frccad.sim.run import Lost, Run, spot
from frccad.sim.scene import Measured

SAME_MOMENT = 0.05  # s: pieces that come out this close together came side by side
FEW = 5  # pieces: fewer than this say nothing about a rate
AGAIN = 1.5  # a stand up to this many times as long as one that cleared at the same place may clear as well
SAME_PLACE = 75.0  # mm: two pieces that were closer than this were at the same place
CREEP, STILL = 0.2, 0.1  # of its size in a second: at the end, a piece that goes slower than the first got
# nowhere. In a slow flow the limit is half of the usual speed, but never less than the second. Our choice
LIGHT = 0.02  # of the hardest push on a piece: anything lighter only brushes it
PASSED = 0.1  # of the time: a piece that kept moving was driven by each roller that touched it for so long
END = 0.5  # s at the end over which the pushes in an arch are taken


@dataclass(frozen=True, eq=False, slots=True)
class Place:
    """A place where pieces stood, or a stretch of the way on which they were slow.

    ``steps`` is what each of them did there, the slowest first. ``came`` counts these pieces and all others
    that have come this far, by this way or another.
    """

    steps: tuple[Step, ...]
    came: int

    @property
    def usual_s(self) -> float:
        """What the piece in the middle needed for its own size. A row gives no more than one in that time."""
        return median_low(s.needed_s for s in self.steps)

    @property
    def share_s(self) -> float:
        """What they needed in all, for each piece that has come this far."""
        return sum(s.needed_s for s in self.steps) / self.came

    @property
    def ends(self) -> tuple[Vec3, Vec3]:
        """The two ends of the longest stretch on which one of them was slow, as slow as is usual here."""
        if self.steps[0].stood:
            return self.steps[0].at, self.steps[0].at
        ways = [s.way for s in self.steps if s.needed_s >= ALIKE * self.usual_s]
        way = max(ways, key=lambda w: float(np.linalg.norm(w[-1] - w[0])))
        first, last = way[[0, -1]].tolist()
        return (first[0], first[1], first[2]), (last[0], last[1], last[2])

    def __str__(self) -> str:
        first, many, (start, end) = self.steps[0], len(self.steps), map(spot, self.ends)
        how = "stood" if first.stood else "crept" if self.usual_s >= LONG else "went"
        text = f"{_s(self.share_s)} s a piece: {many} of {self.came} {how} "
        if first.returns and not first.stood:
            text = text.removesuffix(f"{how} ") + f"kept coming back to {spot(first.at)}"
        else:
            text += f"at {start}" if start == end else f"from {start} to {end}"
        if first.needed_s > 1.2 * self.usual_s + TICK:
            text += f". Half of them needed {_s(self.usual_s)} s or less, and one {_s(first.needed_s)} s"
        else:
            text += f" and needed {_s(self.usual_s)} s{' each' if many > 1 else ''}"
        text += f". Piece {first.piece}, from {first.start_s:.1f} to {first.end_s:.1f} s"
        return f"{text}{'' if first.stood else f' at {spot(first.at)}'}: {first.pressed}"


@dataclass(frozen=True, slots=True, kw_only=True)
class Count:
    """Pieces that came out, and what became of the others.

    ``fed`` counts every piece that was asked for and due before the end. ``per_second`` is a rate of flow
    only when all of them came through: those after the first moment, over the time from the first to the
    last. While any is left it is ``passed / seconds``, so that a layout that jams can never look fast. It is
    None when none came, and when none is left but fewer than :data:`FEW` came through.

    ``verdict`` is ``"JAMMED"``, ``"SLOW IN PLACES"``, ``"NOT FINISHED"``, or nothing. ``places`` holds the
    slowest place of every piece, and every other one where it needed :data:`~frccad.sim.journey.LONG` or
    more. The first is the one with the largest :attr:`Place.share_s`. ``stuck`` are the pieces that got
    nowhere when the run ended, the one with the least way to go first. ``arch`` is the hardest row of them
    that press on each other between two parts that stand still, and ``arch_n`` the least push in it.

    ``longest_wait_s`` is the longest time in which nothing came out although a piece was inside or waiting to
    come in, for whatever reason.
    """

    fed: int
    passed: int
    per_second: float | None
    measured_by: Measured | None
    seconds: float  # length of the run
    verdict: str = ""
    longest_wait_s: float = 0.0
    wait_from_s: float = 0.0  # when the longest wait began
    stopped_s: float = 0.0  # from the last piece out to the end, while others were left
    waiting: int = 0  # never found a free place to start
    lost: tuple[Lost, ...] = ()  # fell or flew out somewhere else
    places: tuple[Place, ...] = ()
    stuck: tuple[Step, ...] = ()
    arch: tuple[str, ...] = ()
    arch_n: float = 0.0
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
        """The run ended with pieces left, none got on, and no stand as long had cleared there before."""
        return self.verdict == "JAMMED"

    @property
    def slow(self) -> tuple[Place, ...]:
        """The places where a piece needed :data:`~frccad.sim.journey.LONG` or more for its own size."""
        return tuple(p for p in self.places if p.steps[0].needed_s >= LONG)

    def __str__(self) -> str:
        return self.report(
            f'contact_sheet(run.picture(robot, at={self.look_at_s:g}), Path("out/jam.png"), section="y")'
        )

    @property
    def look_at_s(self) -> float:
        """The best moment for a picture: the end, or when the slowest piece was at the first place."""
        return self.seconds if self.stuck or not self.slow else round(self.places[0].steps[0].end_s - 0.1, 1)

    def report(self, look: str = "") -> str:
        """The result in words. ``look`` is what to do to see a picture of the first place."""
        lines = [self._headline()]
        if self.left:
            behind = f"left behind: {self.left - self.waiting} inside"
            if self.stuck:
                behind += f" ({len(self.stuck)} of them got nowhere)"
            lines.append(behind + (f", and {self.waiting} never found room to start" if self.waiting else ""))
        if not self.passed and (self.jammed or any(p.steps[0].stood for p in self.slow)):
            lines.append("nothing ever came out: look at the direction of the rollers and of the exit first")
        for step in self.stuck[:SHOWN]:
            lines.append(
                str(step) + ("" if self.jammed else ". That was at the end, while others still got on")
            )
        if self.arch:
            lines.append(
                f"the hardest row: {' > '.join(self.arch)}, each pressing with {self.arch_n:.0f} N or more. "
                "Its two ends stand still. Where it lies across the way it is an arch: make one end move, or "
                "the way wider"
            )
        lines += self._slowest()
        if look and (self.stuck or self.slow):
            lines.append(f"look {'where they stopped' if self.stuck else 'at the first place'}: {look}")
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
        if not self.left:
            if self.per_second is None:
                return f"{first}{came}: too few to give a rate" if self.passed else f"{first}{came}"
            return f"{first}{came}, {self.per_second:.1f} a second in this simulation"
        if not self.passed:
            return f"{first}{came} in {self.seconds:g} s"
        rate = f"{self.passed} in {self.seconds:g} s is {self.passed / self.seconds:.1f} a second"
        if self.jammed:
            return f"{first}{came}, and then nothing for the last {self.stopped_s:.1f} s. {rate}"
        return f"{first}{came} when the {self.seconds:g} s were over. {rate}. Run it for longer"

    def _slowest(self) -> list[str]:
        """The slowest places, and the longest wait at the exit to compare them with."""
        # The first place is given even when it is quick: it took the most time all the same.
        shown = [p for p in self.places if p in self.slow or (p is self.places[0] and not self.jammed)]
        if not self.places and self.left > self.waiting and not self.jammed:
            return ["no piece has got on by its own size yet, so nothing is known of the time that they need"]
        lines = [f"  {p}" for p in shown[:SHOWN]]
        if len(shown) > SHOWN:
            lines.append(f"  and {len(shown) - SHOWN} more: print(*found.places)")
        if lines:
            before = "before that, " if self.jammed else ""
            lines.insert(
                0,
                f"{before}where pieces needed the longest to get on by their own size with nothing before "
                "them. First all that time, shared by the pieces that came so far:",
            )
        if self.jammed:
            return lines
        if self.passed > 1:
            until = self.wait_from_s + self.longest_wait_s
            lines.append(
                f"longest wait for the next one: {self.longest_wait_s:.2f} s, from {self.wait_from_s:.1f} to "
                f"{until:.1f} s"
            )
        if self.stopped_s >= LONG and self.verdict == "NOT FINISHED":
            lines.append(
                f"nothing came out for the last {self.stopped_s:.1f} s, but the pieces still moved. If they "
                "only go round and round, a longer run does not help"
            )
        return lines


def _s(seconds: float) -> str:
    return f"{seconds:.1f}" if seconds >= 1 else f"{seconds:.2f}"


def count(run: Run) -> Count:
    """How many pieces went out through the scene's ``exit``, how fast they came, and what held them up."""
    if run.scene.exit is None or run.scene.feel is None:
        raise ValueError("the scene needs an exit=Frame(...) for its pieces to leave by")
    end = round(float(run.times[-1]), 3)
    came = np.array([p.when for p in run.scene.pieces])  # when each wanted to start
    due = came <= end
    left = due & np.isnan(gone(run))
    # Time in which nothing came out counts from when there was a piece to come out.
    times = np.sort(run.left[np.isfinite(run.left)])
    waits, before = list[tuple[float, float]](), 0.0  # from, and for how long
    for at in times:
        start = max(before, float(came[(due & (run.left >= at)) | left].min()))
        waits.append((start, float(at) - start))
        before = float(at)
    waits, stopped = waits[1:], 0.0  # without the way of the very first piece
    if left.any():
        start = max(before, float(came[left].min()))
        stopped = end - start
        waits.append((start, stopped))

    each = journeys(run)
    steps = [s for j in each for s in j.steps()]
    stuck, jammed = _stuck(run, each, steps, stopped)
    places = _places(run, each, steps)
    passed, rate, word = len(times), None, "NOT FINISHED" if left.any() else ""
    if left.any():
        rate = passed / end if passed else None
    elif passed >= FEW and times[-1] - times[0] > SAME_MOMENT:
        rate = float((times > times[0] + SAME_MOMENT).sum() / (times[-1] - times[0]))
    if stuck or any(p.steps[0].needed_s >= LONG for p in places):
        word = "JAMMED" if jammed else "SLOW IN PLACES"
    arch_n, arch = _hardest_row(run, [s.piece for s in stuck]) if stuck else (0.0, ())
    longest = max(waits, key=lambda w: w[1], default=(0.0, 0.0))
    return Count(
        fed=int(due.sum()), passed=passed, per_second=rate, measured_by=run.scene.feel.measured_by,
        seconds=end, verdict=word, longest_wait_s=longest[1], wait_from_s=longest[0], stopped_s=stopped,
        waiting=int((due & np.isnan(run.released)).sum()), lost=run.lost, places=places, stuck=stuck,
        arch=arch, arch_n=arch_n, feeder_set_pace=_feeder_set_pace(run), notes=run.notes,
    )  # fmt: skip


def _stuck(
    run: Run, each: Sequence[Journey], steps: Sequence[Step], stopped: float
) -> tuple[tuple[Step, ...], bool]:
    """The pieces that got nowhere at the end, and whether that is a jam."""
    came_out = np.isfinite(run.left)
    sizes = np.array([across(p.part) for p in run.scene.pieces])
    pace = np.linalg.norm(run.speed_m_s, axis=2) * 1000 / sizes
    pace = pace[:, came_out] if came_out.any() else pace
    usual = float(np.median(own)) if len(own := pace[pace > STILL]) else math.inf
    long = AHEAD / min(CREEP, max(STILL, usual / 2))
    still, held, going = list[Step](), list[Step](), False
    for j in (j for j in each if j.left):  # the one with the least way to go first
        if not j.got_nowhere(long):
            going |= not j.waits[-1]
            continue
        still.append(step := j.last_step())
        # One that has not needed much longer than others did at the same place may come loose as they did.
        others = (s for s in steps if s.piece != j.piece and _together(s, step))
        before = max((s.needed_s for s in others), default=0.0)
        if not j.waits[-1] and step.needed_s >= max(LONG, AGAIN * before):
            held.append(step)
    jammed = bool(held) and not going and stopped >= LONG
    return tuple(_touched(run, s) for s in (still if jammed else held)), jammed


def _together(one: Step, other: Step) -> bool:
    """Whether the one was slow within :data:`SAME_PLACE` of where the other was the slowest."""
    return any(
        (np.linalg.norm(a.way - np.array(b.at), axis=1) < SAME_PLACE).any()
        for a, b in ((one, other), (other, one))
    )


def _alike(one: Step, other: Step) -> bool:
    """Whether two steps belong in one line: at one place, and not a quick one beside a slow one."""
    less, more = sorted((one.needed_s, other.needed_s))
    return one.stood == other.stood and less >= min(LONG, more / 2) and _together(one, other)


def _places(run: Run, each: Sequence[Journey], steps: Sequence[Step]) -> tuple[Place, ...]:
    """The steps by place, the place that took the most time for each piece first."""
    found = list[list[Step]]()
    for step in steps:
        near = [any(_alike(step, s) for s in own) for own in found]
        joined = [s for own, is_near in zip(found, near, strict=True) if is_near for s in own]
        found = [own for own, is_near in zip(found, near, strict=True) if not is_near] + [[step, *joined]]
    out = list[Place]()
    for own in found:
        slowest = dict[int, Step]()  # of each piece
        for step in sorted(own, key=lambda s: -s.needed_s):
            slowest.setdefault(step.piece, step)
        first, *rest = slowest.values()
        place = Place((_touched(run, first), *rest), len(slowest))
        others = (j for j in each if j.piece not in slowest)
        past = sum(bool(np.isfinite(run.left[j.piece])) or j.got_past(place.ends[1]) for j in others)
        out.append(replace(place, came=place.came + past))
    return tuple(sorted(out, key=lambda p: -p.share_s))


def _touched(run: Run, step: Step) -> Step:
    """The step with what the piece touched at that time.

    A piece that kept moving passes from one roller to the next, so each of them may touch it only shortly.
    """
    found = run.contacts(step.piece, step.start_s, step.end_s)
    link = {c.part: k.name for k in run.scene.mechanism.links for c in k.colliders}
    rows = run.rows(step.start_s, step.end_s)
    driven = {n: float(np.abs(run.rates[link[n]][rows]).mean()) for n in found if link.get(n) in run.rates}
    turning = {n for n, speed in driven.items() if speed > 1}
    touching = run.touching(step.piece, step.start_s, step.end_s)
    if not step.stood:
        touching |= {n: found[n][1] for n in turning if found[n][0] >= PASSED}
    touching = {n: f for n, f in touching.items() if f > LIGHT * max(touching.values())}
    touching = dict(sorted(touching.items(), key=lambda item: -item[1]))
    return replace(
        step, touching=touching, moving=tuple(n for n in touching if n in turning), brushed=bool(turning),
        stalled=tuple(
            n for n in touching
            if n in driven and n not in turning and run.scene.moves(link[n]) == "volts"
        ),
    )  # fmt: skip


def _hardest_row(run: Run, pieces: Sequence[int]) -> tuple[float, tuple[str, ...]]:
    """The least push in a row of two pieces or more between two parts that stand still, and the row.

    Of all such rows at the end of the run it is the one in which that push is the hardest: pushes are added
    from the hardest down, until they join two parts.
    """
    end = float(run.times[-1])
    push = {f"piece {i}": run.touching(i, end - END, end) for i in pieces}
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
