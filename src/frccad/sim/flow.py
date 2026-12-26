"""How many pieces came out of a run, how fast, and what held up the others.

    from frccad.sim.flow import count

    found = count(simulate(scene, 6))
    print(found)                      # JAMMED, STOPS AND STARTS, SLOW BUT STEADY or NOT CLEAR, if it is so
    found.stops[0].touching           # what the first piece that stood still pressed on, in newtons

**Slow, stopping and jammed are three different faults**, and each needs another repair. The verdict comes
from what each piece did on its way (:mod:`frccad.sim.journey`), and not from how long the exit had to wait:
an exit can wait as long for a slow piece as for one that stood still far behind it.

* A piece **stood** when it did not get on for :data:`JAM` or longer although its way was free, and did not
  catch up again. It is **slow** when it needed longer than that to get on by its own size.
* The verdict is ``STOPS AND STARTS`` or ``SLOW BUT STEADY`` when only the one or the other cost time.
  ``JAMMED`` is a stand that lasted to the end while nothing else got on.
* ``NOT CLEAR`` is said when both cost time, when one piece stood to the end while others passed, or when
  the exit waited for something that is neither. Then the text lists what it saw.

The newtons hold for the grip and squash that went in. With numbers that nobody measured, only the place and
the order of the parts mean something.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np

from frccad.core.frames import Vec3
from frccad.sim.journey import LOOK, TICK, Journey, across, journeys
from frccad.sim.run import Lost, Run, spot
from frccad.sim.scene import Measured

JAM = 1.0  # s: to stand still longer, or to need longer for its own size, costs a piece time. Our choice
SAME_MOMENT = 0.05  # s: pieces that come out this close together came side by side
FEW = 5  # pieces: fewer than this say nothing about a rate
AGAIN = 1.5  # a stand up to this many times as long as one that cleared at the same place may clear as well
MOST = 3.0  # stops are still the verdict when they cost this many times as much as all the rest. Our choice
SAME_PLACE = 75.0  # mm: two pieces that stood closer than this stood at the same place
CREPT = 20.0  # mm: a piece that moved further than this while it "stood" crept on
LIGHT = 0.02  # of the hardest push on a piece: anything lighter only brushes it
SHOWN = 3  # stops, lost pieces and things that a piece touches: more than this many are only counted


@dataclass(frozen=True, slots=True)
class Stop:
    """A time in which a piece got nowhere, although no other piece was right before it.

    Its middle was ``at`` a point in robot coordinates, and it moved by ``moved_mm`` in all. ``touching``
    gives the newtons on each thing that it touched then, the hardest first. ``moving`` names the driven parts
    among them, and ``stalled`` those whose motor could not turn them.
    """

    start_s: float
    end_s: float
    piece: int
    moved_mm: float
    at: Vec3
    touching: dict[str, float]
    moving: tuple[str, ...] = ()
    stalled: tuple[str, ...] = ()

    @property
    def stood_s(self) -> float:
        return self.end_s - self.start_s

    def __str__(self) -> str:
        what = f"got only {self.moved_mm:.0f} mm on in" if self.moved_mm > CREPT else "stood still for"
        text = f"piece {self.piece} {what} {self.stood_s:.1f} s, with its middle at {spot(self.at)}. "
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


@dataclass(frozen=True, slots=True)
class Wait:
    """A time in which nothing came out, and which the next piece does not explain by itself.

    A piece comes out later than the one before it by the ``stood_s`` that it stood still, the ``step_s`` that
    it needed for its own size, and the ``late_s`` that it started later. This one needed at least
    :data:`JAM` more.
    """

    start_s: float
    end_s: float
    piece: int
    stood_s: float
    step_s: float
    late_s: float = 0.0

    @property
    def rest_s(self) -> float:
        """The part of it that has no reason."""
        return self.end_s - self.start_s - self.stood_s - self.step_s - self.late_s

    def __str__(self) -> str:
        return (
            f"from {self.start_s:.1f} to {self.end_s:.1f} s nothing came out, and the next one, piece "
            f"{self.piece}, does not show why: with nothing before it, it stood still for only "
            f"{self.stood_s:.1f} s and needed {self.step_s:.1f} s for its own size. Look at the way behind "
            "it at that time"
        )


@dataclass(frozen=True, slots=True, kw_only=True)
class Count:
    """Pieces that came out, and what became of the others.

    ``fed`` counts every piece that was asked for and due before the end. ``per_second`` is a rate of flow
    only when all of them came through: those after the first moment, over the time from the first to the
    last. While any is left it is ``passed / seconds``, so that a layout that jams can never look fast. It is
    None when none came, and when none is left but fewer than :data:`FEW` came through.

    ``verdict`` is ``"JAMMED"``, ``"STOPS AND STARTS"``, ``"SLOW BUT STEADY"``, ``"NOT CLEAR"``, ``"NOT
    FINISHED"``, or nothing when all of them came through and none stood or was slow. ``stops`` are the times
    in which a piece stood still and went on again without catching up, and ``caught_up`` those after which it
    did catch up. ``brief_s`` is what pieces lost that stood still for less than :data:`JAM` each, in all.
    ``stuck`` are the pieces that stood still when the run ended, the one with the least way to
    go first. ``arch`` is the hardest row of them that press on each other between two parts that stand still,
    and ``arch_n`` the least push in it. ``slow`` are the numbers of the slow pieces.

    ``longest_wait_s`` is the longest time in which nothing came out although a piece was inside or waiting to
    come in, for whatever reason. ``unexplained`` are the waits of which no piece shows the reason.
    ``open_m_s`` is the usual speed of a piece with nothing before it: of the slow ones, if there are any.
    ``step_s`` is the time that these needed for their own size, and so the least between two in one row.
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
    stops: tuple[Stop, ...] = ()
    caught_up: tuple[Stop, ...] = ()
    brief_s: float = 0.0
    stuck: tuple[Stop, ...] = ()
    arch: tuple[str, ...] = ()
    arch_n: float = 0.0
    slow: tuple[int, ...] = ()
    step_s: float | None = None
    open_m_s: float | None = None
    unexplained: tuple[Wait, ...] = ()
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

    def __str__(self) -> str:
        return self.report(
            f'contact_sheet(run.picture(robot, at={self.look_at_s:g}), Path("out/jam.png"), section="y")'
        )

    @property
    def look_at_s(self) -> float:
        """The best moment for a picture: the end, the longest stop, or a wait that nothing explains."""
        if self.stuck or not (self.stops or self.unexplained):
            return self.seconds
        if self.stops:
            return round(max(self.stops, key=lambda s: s.stood_s).end_s - 0.1, 1)
        longest = max(self.unexplained, key=lambda w: w.end_s - w.start_s)
        return round((longest.start_s + longest.end_s) / 2, 1)

    def report(self, look: str = "") -> str:
        """The result in words. ``look`` is what to do to see a picture of a stop."""
        lines = [self._headline()]
        if self.left:
            behind = f"left behind: {self.left - self.waiting} inside"
            if self.stuck:
                behind += f" ({len(self.stuck)} of them got nowhere)"
            lines.append(behind + (f", and {self.waiting} never found room to start" if self.waiting else ""))
        lines += self._why()
        if look and (self.stuck or self.stops or self.unexplained):
            lines.append(f"look where they stopped: {look}")
        for what in self.lost[:SHOWN]:
            lines.append(f"fell or flew out somewhere else: {what}")
        if len(self.lost) > SHOWN:
            lines.append(f"{len(self.lost) - SHOWN} more fell or flew out: print(*run.lost)")
        if self.feeder_set_pace and self.verdict in ("", "NOT FINISHED", "SLOW BUT STEADY"):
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

    def _slow(self) -> str:
        who = "1 piece was" if len(self.slow) == 1 else f"{len(self.slow)} pieces were"
        text = (
            f"{who} slow with nothing before them, at {self.open_m_s:.2f} m/s. So each row of them gives at "
            f"most one every {self.step_s:.1f} s. Look at the speed and the grip of the rollers"
        )
        if self.verdict == "STOPS AND STARTS":
            return text + ". But the stops cost far more time, so start there"
        if self.verdict != "SLOW BUT STEADY":
            return text
        none = "" if self.caught_up else f": none stood still for {JAM:g} s with nothing before it"
        return text + ", not for an arch" + none

    def _why(self) -> list[str]:
        """What the pieces did that cost time."""
        lines = list[str]()
        if self.verdict in ("JAMMED", "NOT CLEAR") and not self.passed:
            lines.append("nothing ever came out: look at the direction of the rollers and of the exit first")
        if self.verdict == "NOT CLEAR":
            lines.append("no one word fits. This is all that cost time, so look at each of them:")
        for stop in self.stuck[:SHOWN]:
            lines.append(
                str(stop) + ("" if self.jammed else ". That was at the end, while others still got on")
            )
        if self.arch:
            lines.append(
                f"the hardest row: {' > '.join(self.arch)}, each pressing with {self.arch_n:.0f} N or more. "
                "Its two ends stand still. Where it lies across the way it is an arch: make one end move, or "
                "the way wider"
            )
        if self.stops:
            lines.append(
                f"{'before that, ' if self.jammed else ''}{len({s.piece for s in self.stops})} of the "
                f"{self.fed} pieces stood still with nothing before them, for "
                f"{sum(s.stood_s for s in self.stops):.1f} s in all. Where, the longest first:"
            )
            lines += _by_place(self.stops)
        if self.slow:
            lines.append(self._slow())
        if self.brief_s >= JAM:
            lines.append(
                f"other pieces stood still for less than {JAM:g} s each with nothing before them, but for "
                f"{self.brief_s:.1f} s in all"
            )
        lines += map(str, self.unexplained[:SHOWN])
        if self.caught_up:
            longest = max(self.caught_up, key=lambda s: s.stood_s)
            lines.append(
                f"{_times(len(self.caught_up))} a piece stood still for {JAM:g} s or longer, but caught up "
                f"with those before it, so that cost no time at the exit. The longest: from "
                f"{longest.start_s:.1f} to {longest.end_s:.1f} s, {longest}"
            )
        if not self.verdict or self.verdict == "NOT FINISHED":
            if self.stopped_s >= JAM:
                lines.append(
                    f"nothing came out for the last {self.stopped_s:.1f} s, but the pieces still moved. If "
                    "they only go round and round, a longer run does not help"
                )
            elif self.passed > 1:
                until = self.wait_from_s + self.longest_wait_s
                lines.append(
                    f"longest wait for the next one: {self.longest_wait_s:.2f} s, from "
                    f"{self.wait_from_s:.1f} to {until:.1f} s"
                )
        return lines


def _times(number: int) -> str:
    return "once" if number == 1 else f"{number} times"


def _together(one: Stop, other: Stop) -> bool:
    return math.dist(one.at, other.at) < SAME_PLACE


def _by_place(stops: Sequence[Stop]) -> list[str]:
    """The longest stop at each place, and how many more there were."""
    places = list[list[Stop]]()
    for stop in sorted(stops, key=lambda s: -s.stood_s):
        near = (p for p in places if _together(p[0], stop))
        if (place := next(near, None)) is None:
            places.append(place := [])
        place.append(stop)
    lines = list[str]()
    for first, *more in places[:SHOWN]:
        lines.append(f"  from {first.start_s:.1f} to {first.end_s:.1f} s, {first}")
        if more:
            lines[-1] += f". And {_times(len(more))} more within {SAME_PLACE:g} mm of there"
    if len(places) > SHOWN:
        lines.append(f"  and at {len(places) - SHOWN} other places: print(*found.stops)")
    return lines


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
    waits, stopped = waits[1:], 0.0  # without the way of the very first piece
    each = {j.piece: j for j in journeys(run) if j.piece in order or left[j.piece]}
    inside = [i for i in each if left[i]]  # the one with the least way to go first
    if left.any():
        start = max(before, float(came[left].min()))
        stopped = end - start
        waits.append((start, end, inside[0] if inside else -1))

    stops, stuck, jammed = _stands(run, each, inside, stopped)
    slow = [j for j in each.values() if j.step_s >= JAM and j.moved_s >= JAM / 2]
    feeder = _feeder_set_pace(run)
    unexplained = list[Wait]()
    for (a, b, i), last in zip(waits, order, strict=False):  # and the piece that came out before it
        if i in each:
            late = max(0.0, float(run.released[i] - run.released[last]))
            unexplained.append(Wait(a, b, i, each[i].stood_s, each[i].step_s, late))
    unexplained = [w for w in unexplained if w.rest_s >= JAM and not stuck]
    seen = [j for j in each.values() if j.piece in order or j.moved_s >= JAM / 2]  # the others still wait
    verdict = _verdict(stops, stuck, jammed, slow, unexplained, 2 * len(slow) >= len(seen))
    times, passed, rate = run.left[order], len(order), None
    if left.any():
        rate = passed / end if passed else None
    elif passed >= FEW and times[-1] - times[0] > SAME_MOMENT:
        rate = float((times > times[0] + SAME_MOMENT).sum() / (times[-1] - times[0]))
    arch_n, arch = _hardest_row(run, [s.piece for s in stuck]) if stuck else (0.0, ())
    longest = max(((b - a, a) for a, b, _ in waits), default=(0.0, 0.0))
    speeds = [j.open_m_s for j in slow or each.values() if j.open_m_s]
    return Count(
        fed=int(due.sum()), passed=passed, per_second=rate, measured_by=run.scene.feel.measured_by,
        seconds=end, verdict=verdict or ("NOT FINISHED" if left.any() else ""), longest_wait_s=longest[0],
        wait_from_s=longest[1], stopped_s=stopped,
        waiting=int((due & np.isnan(run.released)).sum()), lost=run.lost, stops=tuple(stops),
        caught_up=tuple(_stop(run, j, a, b) for j in each.values() for a, b in j.caught_up
                        if (b - a) * TICK >= JAM),
        brief_s=sum(j.stood_s for j in each.values() if j.stood_s < JAM),
        stuck=tuple(stuck), arch=arch, arch_n=arch_n, slow=tuple(j.piece for j in slow),
        step_s=float(np.median([j.step_s for j in slow])) if slow else None,
        open_m_s=float(np.median(speeds)) if speeds else None, unexplained=tuple(unexplained),
        feeder_set_pace=feeder, notes=run.notes,
    )  # fmt: skip


def _stands(
    run: Run, each: dict[int, Journey], inside: Sequence[int], stopped: float
) -> tuple[list[Stop], list[Stop], bool]:
    """The stops that cleared, the pieces that stood still at the end, and whether that is a jam."""
    stops, still, held, going = list[Stop](), list[Stop](), list[Stop](), False
    for i, j in each.items():
        last = j.still_since if i in inside else len(j.times)
        own = j.stands(j.open, last)
        if sum(b - a for a, b in own) * TICK >= JAM:
            stops += [_stop(run, j, a, b) for a, b in own]
    for i in inside:
        j = each[i]
        if (len(j.times) - j.still_since) * TICK < JAM:
            going |= not j.waits[-1]
            continue
        free = max(j.still_since, j.open)  # what it waited behind others before that is not its own
        if (len(j.times) - free) * TICK >= JAM:
            held.append(_stop(run, j, free, len(j.times)))
            still.append(held[-1])
        else:
            still.append(_stop(run, j, j.still_since, len(j.times)))
    # One that has not stood much longer than others did at the same place may come loose as they did.
    new = [
        s for s in held
        if s.stood_s > AGAIN * max((o.stood_s for o in stops if _together(o, s)), default=0.0)
    ]  # fmt: skip
    if new and not going and stopped >= JAM:
        return stops, still, True
    return [*stops, *(s for s in held if s not in new)], new, False


def _verdict(
    stops: Sequence[Stop], stuck: Sequence[Stop], jammed: bool, slow: Sequence[Journey],
    unexplained: Sequence[Wait], most_are_slow: bool,
) -> str:  # fmt: skip
    """The one thing that cost nearly all of the lost time, or that there is no such thing."""
    if jammed:
        return "JAMMED"
    if stuck:
        return "NOT CLEAR"  # one piece is held, and others get past it
    rest = sum(j.step_s - JAM for j in slow)
    rest += sum(w.rest_s for w in unexplained)
    if stops:
        return "STOPS AND STARTS" if sum(s.stood_s for s in stops) >= MOST * rest else "NOT CLEAR"
    if unexplained:
        return "NOT CLEAR"
    return "SLOW BUT STEADY" if slow and most_are_slow else ""


def _stop(run: Run, j: Journey, first: int, last: int) -> Stop:
    """What a piece did, and what it touched, from one row of its journey to the one before another."""
    a, b = float(j.times[first]), float(j.times[last - 1])
    x, y, z = map(float, j.where[first:last].mean(axis=0))
    touching = run.touching(j.piece, a, b)
    touching = {n: f for n, f in touching.items() if f > LIGHT * max(touching.values())}
    link = {c.part: k.name for k in run.scene.mechanism.links for c in k.colliders}
    driven = {n: float(np.abs(run.rates[link[n]][run.rows(a, b)]).mean()) for n in touching
              if link.get(n) in run.rates}  # fmt: skip
    return Stop(
        a, b, j.piece, float(np.linalg.norm(j.where[last - 1] - j.where[first])), (x, y, z), touching,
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
