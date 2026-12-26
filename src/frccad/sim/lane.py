"""Rollers that push balls along a wall, and a count of the balls that come out each second.

    uv run --extra sim python -m frccad.sim.lane --rpm 900 --gap 140 --squash <N> <mm> --bounce <..> \\
        --roller-friction <..> --wall-friction <..> --ball-friction <..> --measured-by "<who, how, when>"

It is the simplest indexer or conveyor. Use it to compare layouts before drawing one, and use its two halves
on a real design: :func:`feed` puts balls in, and :func:`count` counts them::

    balls = feed(game_piece(2026, "FUEL"), at=(300, 0, 76), speed_m_s=(-1, 0, 0), count=12)
    scene = Scene(mechanism=mechanism(indexer), feel=feel, speeds={"roller/shaft": 900}, pieces=balls,
                  exit=Frame.looking((-200, 0, 76), "-X"))
    print(count(simulate(scene, 4)))

**A rate from this is only as good as the grip and squash that went in.** With numbers that nobody measured
it finds places where a ball loses touch or jams, and it can compare two layouts. It cannot tell how many
balls a second the real robot moves, and the printed result says so.
"""

from __future__ import annotations

import math
import random
from collections.abc import Sequence
from dataclasses import dataclass
from itertools import pairwise
from typing import Any

from frccad.calc.rollers import piece_speed_m_s, surface_speed_m_s
from frccad.core.frames import Frame, Vec3
from frccad.core.part import Part
from frccad.sim.mechanism import FIXED, Collider, Link, Mechanism, Motion
from frccad.sim.run import Run
from frccad.sim.scene import NOT_MEASURED, Piece
from frccad.sim.shapes import Box, Cylinder

SHEET = 6.0  # mm: thickness of the walls, which changes nothing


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
    of the way, which finds the most that a mechanism can take. Real balls never arrive exactly alike, so
    each starts up to ``wander`` mm off to a side. Another ``seed`` gives other places: use a few and compare.
    """
    chance = random.Random(seed)
    away = [[chance.uniform(-wander, wander) for _ in range(3)] for _ in range(count)]
    return [
        Piece(part, (at[0] + dx, at[1] + dy, at[2] + dz), speed_m_s, when=max(i * every_s, 1e-6 * i))
        for i, (dx, dy, dz) in enumerate(away)
    ]


@dataclass(frozen=True, slots=True)
class Count:
    """Pieces that came out. ``per_second`` is None for fewer than two."""

    fed: int
    passed: int
    per_second: float | None
    longest_wait_s: float  # between two pieces; a jam that clears shows up here
    measured_by: str
    notes: tuple[str, ...] = ()

    @property
    def is_measured(self) -> bool:
        return self.measured_by != NOT_MEASURED

    def __str__(self) -> str:
        rate = "" if self.per_second is None else f", {self.per_second:.1f} a second in this simulation"
        lines = [f"{self.passed} of {self.fed} pieces came through{rate}"]
        if self.passed > 1:
            lines.append(f"longest wait between two: {self.longest_wait_s:.2f} s")
        if self.is_measured:
            lines.append(f"grip and squash: {self.measured_by}. Check the rate against the real mechanism")
        else:
            lines.append(
                "TRIAL: grip and squash were not measured, so this rate says nothing about a real robot. "
                "Use it only to compare layouts"
            )
        return "\n".join([*lines, *self.notes])


def count(run: Run) -> Count:
    """How many pieces went out through the scene's ``exit``, and how fast they came."""
    if run.scene.exit is None or run.scene.feel is None:
        raise ValueError("the scene needs an exit=Frame(...) for its pieces to leave by")
    times = sorted(float(t) for t in run.left if math.isfinite(t))
    waits = [b - a for a, b in pairwise(times)]
    rate = len(waits) / sum(waits) if sum(waits) > 0 else None
    fed = sum(math.isfinite(t) for t in run.released)
    return Count(fed, len(times), rate, max(waits, default=0.0), run.scene.feel.measured_by, run.notes)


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
