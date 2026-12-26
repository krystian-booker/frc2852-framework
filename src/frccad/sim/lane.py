"""Rollers that push balls along a wall, and a count of the balls that come out each second.

    uv run --extra sim python -m frccad.sim.lane --rpm 900 --gap 140 --squash <N> <mm> --bounce <..> \\
        --roller-friction <..> --wall-friction <..> --ball-friction <..> --measured-by "<who, how, when>"

It is the simplest indexer or conveyor. Use it to compare layouts before drawing one, and use its parts on a
real design: :func:`heap` fills a hopper, :func:`feed` puts balls in one by one, and :func:`count` counts
them::

    balls = heap(game_piece(2026, "FUEL"), low=(-600, -150, 300), high=(-200, 150, 700), count=16)
    scene = Scene(mechanism=mechanism(indexer), feel=feel, speeds={"roller/shaft": 900}, pieces=balls,
                  exit=Frame.looking((-200, 0, 76), "-X"), exit_radius=100)
    print(count(simulate(scene, 6)))

**A rate from this is only as good as the grip and squash that went in.** With numbers that nobody measured
it finds places where a ball loses touch or jams, and it can compare two layouts. It cannot tell how many
balls a second the real robot moves, and the printed result says so.
"""

from __future__ import annotations

import math
import random
from collections.abc import Sequence
from dataclasses import dataclass
from itertools import pairwise, product
from typing import Any

import numpy as np

from frccad.calc.rollers import piece_speed_m_s, surface_speed_m_s
from frccad.core.frames import Frame, Vec3
from frccad.core.part import Part
from frccad.sim.mechanism import FIXED, Collider, Link, Mechanism, Motion
from frccad.sim.run import Run
from frccad.sim.scene import NOT_MEASURED, Piece, is_measured
from frccad.sim.shapes import Ball, Box, Cylinder, corners, shapes_of

SHEET = 6.0  # mm: thickness of the walls, which changes nothing
JAM = 1.0  # s: a mechanism with pieces in it that lets none out for this long is stuck. Our choice
SAME_MOMENT = 0.05  # s: pieces that come out this close together came side by side
FEW = 5  # pieces: fewer than this say nothing about a rate


@dataclass(frozen=True, kw_only=True)
class Lane:
    """A straight lane between a wall and a row of rollers, going up at ``climb_deg`` from level.

    In the lane's own coordinates balls move along +X, the wall's surface is y = 0 and the rollers are on the
    +Y side. The first roller's axis is at x = 0. ``gap`` is from the wall to the rollers' surface, so a ball
    is squeezed by its diameter less the gap. ``width`` is between the two side plates.
    """

    rollers: int = 5
    pitch: float = 90.0
    diameter: float = 50.8
    gap: float = 138.0
    width: float = 160.0
    climb_deg: float = 90.0

    def __post_init__(self) -> None:
        if self.rollers < 1 or min(self.pitch, self.diameter, self.gap, self.width) <= 0:
            raise ValueError("a lane needs at least one roller, and sizes of more than zero")
        if self.rollers > 1 and self.pitch <= self.diameter:
            raise ValueError(
                f"rollers {self.pitch:g} mm apart would touch: they are {self.diameter:g} mm wide"
            )

    @property
    def frame(self) -> Frame:
        """The lane in robot coordinates. A level one runs along +X with its rollers on top."""
        a = math.radians(self.climb_deg)
        return Frame.looking((0, 0, 0), "-Y", (math.cos(a), 0.0, math.sin(a)))

    def touch(self, ball: float) -> float:
        """How far a ball travels while one roller touches it. Rollers further apart than this let go."""
        up, apart = self.gap + self.diameter / 2 - ball / 2, (ball + self.diameter) / 2
        return 2 * math.sqrt(max(apart**2 - up**2, 0.0))

    @property
    def names(self) -> list[str]:
        return [f"roller{i}" for i in range(1, self.rollers + 1)]

    def mechanism(self) -> Mechanism:
        before, after = 2 * self.gap, 2 * self.gap
        length = before + (self.rollers - 1) * self.pitch + after
        middle = length / 2 - before
        wall = Box(self.frame.shifted(middle, -SHEET / 2), (length, SHEET, self.width))
        sides = [
            Box(
                self.frame.shifted(middle, self.gap / 2, s * (self.width + SHEET) / 2),
                (length, self.gap + self.diameter, SHEET),
            )
            for s in (-1, 1)
        ]
        fixed = [Collider("wall", wall), *(Collider("side", s) for s in sides)]
        links = [Link(FIXED, colliders=tuple(fixed))]
        for i, name in enumerate(self.names):
            at = self.frame.shifted(i * self.pitch, self.gap + self.diameter / 2)
            shape = Cylinder(Frame.identity(), self.diameter, self.width)
            links.append(Link(name, FIXED, Motion("revolute", at), colliders=(Collider(name, shape),)))
        return Mechanism("lane", tuple(links))

    def entry(self, ball: float) -> Vec3:
        """Where the middle of a ball of this diameter just touches the first roller and the wall."""
        return self.frame.point((-self.touch(ball) / 2, ball / 2, 0.0))

    @property
    def exit(self) -> Frame:
        """A plane across the lane, just past the last roller, looking the way the balls go."""
        past = (self.rollers - 1) * self.pitch + self.gap / 2
        return Frame.looking(self.frame.point((past, self.gap / 2, 0)), self.frame.x_axis)


def feed(
    part: Part,
    *,
    at: Vec3,
    speed_m_s: Vec3 = (0.0, 0.0, 0.0),
    count: int = 10,
    every_s: float = 0.0,
    wander: float = 2.0,
    seed: int = 1,
) -> list[Piece]:
    """Pieces that arrive one after another at ``at``.

    ``every_s`` is the time between arrivals. With 0 each arrives as soon as the one before it has moved out
    of the way. **That does not find the most that a mechanism can take**: pieces that must first roll away
    from ``at`` arrive slowly, whatever the rollers do. :func:`count` says when the feeder set the pace. Use
    :func:`heap` to keep pieces pressed against the entrance.

    Real balls never arrive exactly alike, so each starts up to ``wander`` mm off to a side. Another ``seed``
    gives other places: use a few and compare.
    """
    chance = random.Random(seed)
    away = [[chance.uniform(-wander, wander) for _ in range(3)] for _ in range(count)]
    return [
        Piece(part, (at[0] + dx, at[1] + dy, at[2] + dz), speed_m_s, when=max(i * every_s, 1e-6 * i))
        for i, (dx, dy, dz) in enumerate(away)
    ]


def heap(part: Part, *, low: Vec3, high: Vec3, count: int, wander: float = 4.0, seed: int = 1) -> list[Piece]:
    """A pile of pieces that all start at once, for example in a hopper. They fall and settle by themselves.

    ``low`` and ``high`` are two opposite corners of a box in robot coordinates that is free of parts. The
    pieces start in layers in it, the lowest first, up to ``wander`` mm from an even grid. This is how to find
    the most that a mechanism can take, and whether pieces jam above its entrance.
    """
    shapes = shapes_of(part)
    points = np.concatenate([corners(s) for s in shapes])
    size = points.max(axis=0) - points.min(axis=0)
    # Pieces in even rows are the most unlikely heap, so every second layer is moved by half a piece.
    step = size + 2 * wander + 1
    room = np.array(high) - np.array(low)
    n = np.floor((room - size - 2 * wander) / step + 1e-9).astype(int) + 1
    if (n < 1).any() or n.prod() < count:
        raise ValueError(
            f"{count} pieces do not fit loosely between {low} and {high}: there is room for "
            f"{int(n.clip(0).prod())}. Make the box higher. If that is above the hopper's own walls, pass "
            "obstacles=fence(low, high) to the Scene"
        )
    chance = random.Random(seed)
    spare = room - size - 2 * wander - (n - 1) * step
    out = []
    for z, y, x in list(product(*(range(k) for k in n[::-1])))[:count]:
        aside = spare * (z % 2, z % 2, 0) + [chance.uniform(0, 2 * wander) for _ in range(3)]
        a, b, c = map(float, np.array(low) + size / 2 + np.array((x, y, z)) * step + aside)
        out.append(Piece(part, (a, b, c)))
    return out


def fence(low: Vec3, high: Vec3) -> dict[str, Box]:
    """Four walls round the box of a :func:`heap`, for ``Scene(obstacles=...)``.

    They keep the pieces together while they fall, when the heap starts higher than the hopper's own walls.
    """
    (x0, y0, z0), (x1, y1, z1) = low, high
    x, y, z = (x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2
    long, wide, tall, t = x1 - x0, y1 - y0, z1 - z0, SHEET
    return {
        "fence1": Box(Frame.at(x0 - t / 2, y, z), (t, wide, tall)),
        "fence2": Box(Frame.at(x1 + t / 2, y, z), (t, wide, tall)),
        "fence3": Box(Frame.at(x, y0 - t / 2, z), (long, t, tall)),
        "fence4": Box(Frame.at(x, y1 + t / 2, z), (long, t, tall)),
    }


@dataclass(frozen=True, slots=True)
class Count:
    """Pieces that came out, and what became of the others.

    ``fed`` counts every piece that was asked for and due before the end. ``per_second`` is a rate of flow
    only when all of them came through: those after the first moment, over the time from the first to the
    last. While any is left it is ``passed / seconds``, so that a layout that jams can never look fast. It is
    None when none came, and when none is left but fewer than :data:`FEW` came through.

    ``longest_wait_s`` is the longest time in which nothing came out although a piece was inside or waiting to
    come in. It counts the time from the last piece to the end of the run when any is left.
    """

    fed: int
    passed: int
    per_second: float | None
    longest_wait_s: float
    measured_by: str
    notes: tuple[str, ...] = ()
    seconds: float = 0.0  # length of the run
    waiting: int = 0  # never found a free place to start
    lost: int = 0  # fell or flew out somewhere else
    wait_from_s: float = 0.0  # when the longest wait began
    stopped_s: float = 0.0  # from the last piece out to the end, while others were left
    feeder_set_pace: bool = False  # the mechanism may be able to take more

    @property
    def is_measured(self) -> bool:
        return is_measured(self.measured_by)

    @property
    def left(self) -> int:
        """Pieces that were still inside, or waiting to come in, when the run ended."""
        return self.fed - self.passed - self.lost

    @property
    def jammed(self) -> bool:
        """Nothing came out for the last second or more, although pieces were left."""
        return self.left > 0 and self.stopped_s >= JAM

    def __str__(self) -> str:
        lines = [self._headline()]
        if self.left:
            inside = self.left - self.waiting
            lines.append(f"left behind: {inside} inside" + (f", {self.waiting} never found room to start"
                                                             if self.waiting else ""))  # fmt: skip
        if self.jammed:
            lines.append(
                f"look where they stopped: contact_sheet(run.picture(robot, at={self.seconds:g}), "
                'Path("out/jam.png"), section="y")'
            )
        elif self.passed > 1:
            lines.append(self._wait())
        if self.lost:
            lines.append(f"{self.lost} fell or flew out somewhere else: see run.lost and look at the picture")
        if self.feeder_set_pace and not self.jammed:
            lines.append(
                "THE FEEDER SET THIS PACE: no piece had to wait for the one before it, so the mechanism may "
                "be able to take more. Start with a heap(...) to find its limit"
            )
        if self.is_measured:
            lines.append(f"grip and squash: {self.measured_by}. Check the rate against the real mechanism")
        else:
            said = "" if self.measured_by == NOT_MEASURED else f" ({self.measured_by!r} is no record)"
            lines.append(
                f"TRIAL: grip and squash were not measured{said}, so this says nothing about a real robot. "
                "Use it only to compare layouts"
            )
        return "\n".join([*lines, *self.notes])

    def _headline(self) -> str:
        came = f"{self.passed} of {self.fed} pieces came through"
        if not self.left:
            if self.per_second is None:
                return f"{came}: too few to give a rate" if self.passed else came
            return f"{came}, {self.per_second:.1f} a second in this simulation"
        so_far = f"{self.passed} in {self.seconds:g} s is {self.passed / self.seconds:.1f} a second"
        if self.jammed:
            if not self.passed:
                return f"JAMMED: {came} in {self.seconds:g} s"
            return f"JAMMED: {came}, and then nothing for the last {self.stopped_s:.1f} s. {so_far}"
        return f"NOT FINISHED: {came} when the {self.seconds:g} s were over. {so_far}. Run it for longer"

    def _wait(self) -> str:
        start, end = self.wait_from_s, self.wait_from_s + self.longest_wait_s
        text = f"longest wait for the next one: {self.longest_wait_s:.2f} s"
        if self.longest_wait_s < JAM:
            return text
        return f"STUCK FOR A WHILE: {text}, from {start:.1f} to {end:.1f} s. Then it cleared by itself"


def count(run: Run) -> Count:
    """How many pieces went out through the scene's ``exit``, how fast they came, and whether it jammed."""
    if run.scene.exit is None or run.scene.feel is None:
        raise ValueError("the scene needs an exit=Frame(...) for its pieces to leave by")
    end = round(float(run.times[-1]), 3)
    came = np.array([p.when for p in run.scene.pieces])  # when each wanted to start
    due = came <= end
    times = np.sort(run.left[np.isfinite(run.left)])
    left = due & np.isnan(run.left)
    left[list(run.lost)] = False
    # Time in which nothing came out counts from when there was a piece to come out.
    marks, waits = [*times, *([end] if left.any() else [])], [(0.0, 0.0)]
    for before, after in pairwise(marks):
        there = came[(due & (run.left >= after)) | left]
        start = max(before, float(there.min()))
        waits.append((after - start, start))
    if left.any() and not len(times):
        waits.append((end - float(came[left].min()), float(came[left].min())))
    stopped = waits[-1][0] if left.any() else 0.0
    longest, since = max(waits)
    passed, fed, rate = len(times), int(due.sum()), None
    if left.any():
        rate = passed / end if passed else None
    elif passed >= FEW and times[-1] - times[0] > SAME_MOMENT:
        rate = float((times > times[0] + SAME_MOMENT).sum() / (times[-1] - times[0]))
    return Count(
        fed, passed, rate, longest, run.scene.feel.measured_by, run.notes, end,
        int((due & np.isnan(run.released)).sum()), len(run.lost), since, stopped, _feeder_set_pace(run),
    )  # fmt: skip


def _feeder_set_pace(run: Run) -> bool:
    """Whether the pieces came out as fast as they were let go one by one, and never had to queue.

    The first one had an empty mechanism before it. If a queue had reached the start, the later ones would
    have had to wait there for longer. If one had grown inside, they would have come out more slowly. When
    they come out touching each other, the mechanism is full and can take no more.
    """
    pieces, places = run.scene.pieces, dict[int, list[int]]()
    for i, piece in enumerate(pieces):
        same = (k for k in places if math.dist(pieces[k].at, piece.at) < _across(piece.part) / 2)
        places.setdefault(next(same, i), []).append(i)
    fed = [np.array(own)[np.argsort(run.released[own])] for own in places.values() if len(own) >= FEW]
    for own in fed:
        out, there = run.released[own], np.array([pieces[i].when for i in own])
        held = out[1:] - np.maximum(out[:-1], there[1:])
        if not (held <= 1.2 * held[0] + 0.01).all() or not np.ptp(run.left[own]) <= 1.1 * np.ptp(out):
            return False  # also when a time is NaN, for a piece that never started or never came out
        row = np.searchsorted(run.times, run.left[own[:-1]]) - 1  # just before each of them went out
        apart = np.linalg.norm(run.where[row, own[:-1]] - run.where[row, own[1:]], axis=1)
        if np.nanmedian(apart) <= 1.1 * _across(pieces[own[0]].part):
            return False
    return bool(fed)


def _across(part: Part) -> float:
    (shape, *more) = shapes_of(part)
    return shape.diameter if isinstance(shape, Ball) and not more else 0.0


def most_per_second(*, ball: float, diameter: float, rpm: float) -> float:
    """The most a lane can pass: balls that touch each other, rolling along the wall at half surface speed."""
    return 1000 * piece_speed_m_s(surface_speed_m_s(diameter=diameter, rpm=rpm)) / ball


def _main(words: Sequence[str] | None = None) -> None:
    from argparse import SUPPRESS, ArgumentDefaultsHelpFormatter, ArgumentParser

    from frccad.rules.field import game_piece
    from frccad.sim.run import simulate
    from frccad.sim.scene import Feel, Scene, Squash, Surface

    p = ArgumentParser("frccad.sim.lane", description="Rollers push 2026 FUEL along a wall.",
                       formatter_class=ArgumentDefaultsHelpFormatter)  # fmt: skip
    p.add_argument("--rpm", type=float, default=900)
    p.add_argument("--rollers", type=int, default=Lane.rollers)
    for name in ("pitch", "diameter", "gap", "width"):
        p.add_argument(f"--{name}", type=float, default=getattr(Lane, name), help="mm")
    p.add_argument("--climb", type=float, default=Lane.climb_deg, help="degrees from level")
    p.add_argument("--every", type=float, default=0.0, help="s between balls; 0 for as fast as they fit")
    p.add_argument("--balls", type=int, default=12)
    p.add_argument("--seconds", type=float, default=6.0)
    # No defaults: the answer depends on these, and nobody but the team can measure them.
    measured = p.add_argument_group("measured by you, with a luggage scale", "See docs/guides/simulation.md.")
    needed: dict[str, Any] = {"type": float, "required": True, "default": SUPPRESS}
    measured.add_argument("--roller-friction", help="pull over push, on a roller", **needed)
    measured.add_argument("--wall-friction", help="on the wall and the sides", **needed)
    measured.add_argument("--ball-friction", help="on another ball", **needed)
    measured.add_argument("--squash", nargs=2, metavar=("N", "MM"), help="between two boards", **needed)
    measured.add_argument("--bounce", help="height after a drop, over the height before", **needed)
    measured.add_argument("--measured-by", required=True, default=SUPPRESS,
                          help=f'who, how and when; or "{NOT_MEASURED}" for a trial')  # fmt: skip
    a = p.parse_args(words)
    rpm: float = a.rpm

    lane = Lane(rollers=a.rollers, pitch=a.pitch, diameter=a.diameter, gap=a.gap, width=a.width,
                climb_deg=a.climb)  # fmt: skip
    feel = Feel(
        squash=Squash(*a.squash), bounce=a.bounce, friction=a.ball_friction, measured_by=a.measured_by,
        surfaces={"roller*": Surface(a.roller_friction), "*": Surface(a.wall_friction)},
    )  # fmt: skip
    fuel = game_piece(2026, "FUEL")
    ball = fuel.value("diameter").require("diameter", "FUEL")
    most = most_per_second(ball=ball, diameter=a.diameter, rpm=rpm)
    way, speed = lane.frame.x_axis, most * ball / 1000
    push = (way[0] * speed, way[1] * speed, way[2] * speed)
    if a.pitch > (reach := lane.touch(ball)) or reach == 0:
        print(f"one roller holds a ball for {reach:.0f} mm, and the next is {a.pitch:g} mm on: nothing "
              "drives the ball in between")  # fmt: skip
    print(f"balls that touch each other and never slip would pass at {most:.1f} a second")
    for seed in (1, 2, 3):
        pieces = feed(fuel, at=lane.entry(ball), speed_m_s=push, count=a.balls, every_s=a.every, seed=seed)
        scene = Scene(mechanism=lane.mechanism(), feel=feel, pieces=pieces, exit=lane.exit,
                      speeds=dict.fromkeys(lane.names, rpm))  # fmt: skip
        print(f"\nstart {seed}: {count(simulate(scene, a.seconds))}")


if __name__ == "__main__":
    _main()
