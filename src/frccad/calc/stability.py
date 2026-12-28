"""Centre of mass and tipping.

::

    from frccad.calc.stability import centre_of_mass, tipping

    robot_mass = centre_of_mass(robot.parts("raised"))
    print(robot_mass.mass, robot_mass.missing)
    print(tipping(robot_mass.centre, contacts=[(260, 260), (260, -260), (-260, -260), (-260, 260)]).limit_g)

Static and rigid: no bounce, no contact with other robots, no slope. Wheel grip limits how hard a robot can
accelerate, so tipping only matters when ``limit_g`` is below the wheels' grip coefficient.
"""

from __future__ import annotations

import math
from collections.abc import Iterable, Sequence
from dataclasses import dataclass

from frccad.calc.beams import derived
from frccad.core.assembly import Placed
from frccad.core.frames import Vec3
from frccad.core.part import Origin
from frccad.values import MissingDataError, Sourced


@dataclass(frozen=True, slots=True)
class CentreOfMass:
    """``mass`` is unknown when any part's mass is. ``centre`` then covers only the parts that are known."""

    mass: Sourced
    known_kg: float
    centre: Vec3 | None
    missing: tuple[str, ...]  # paths of parts with no mass


def centre_of_mass(parts: Iterable[Placed]) -> CentreOfMass:
    """Mass and centre of a posed assembly. Reference items, such as game pieces, do not count."""
    masses: list[Sourced] = []
    missing: list[str] = []
    total, moment = 0.0, [0.0, 0.0, 0.0]
    for p in parts:
        if p.part.origin is Origin.REFERENCE:
            continue
        try:
            m = p.part.mass_properties()
        except MissingDataError:  # its shape needs a dimension that nobody publishes
            missing.append(p.path)
            continue
        if m.mass.value is None:
            missing.append(p.path)
            continue
        masses.append(m.mass)
        total += m.mass.value
        for i, v in enumerate(p.frame.point(m.center)):
            moment[i] += m.mass.value * v
    centre = (moment[0] / total, moment[1] / total, moment[2] / total) if total > 0 else None
    whole = (
        Sourced.unknown(f"{len(missing)} parts have no mass")
        if missing or not masses
        else derived(total, f"sum of {len(masses)} parts", *masses)
    )
    return CentreOfMass(whole, total, centre, tuple(missing))


@dataclass(frozen=True, slots=True)
class Tipping:
    """``limit_g`` is the acceleration, as a fraction of gravity, that lifts wheels off the floor.

    0 or less means that it falls over standing still. ``over`` is the pair of contacts it tips across.
    """

    limit_g: float
    slope_deg: float  # the slope on which it falls over, facing the worst way
    margin: float  # mm from the centre of mass to the tipping line, seen from above
    over: tuple[tuple[float, float], tuple[float, float]]


def tipping(centre: Vec3 | None, *, contacts: Sequence[tuple[float, float]]) -> Tipping:
    """The easiest way to tip over. ``contacts`` are (x, y) where wheels meet the floor, which is z = 0."""
    if centre is None:
        raise MissingDataError("the centre of mass: no part has a known mass; its value")
    if centre[2] <= 0:
        raise ValueError("the centre of mass must be above the floor (z = 0)")
    outline = _outline(contacts)
    best: Tipping | None = None
    for a, b in zip(outline, [*outline[1:], outline[0]], strict=True):
        length = math.hypot(b[0] - a[0], b[1] - a[1])
        # Counter-clockwise outline: a point inside is to the left of every side.
        inside = ((b[0] - a[0]) * (centre[1] - a[1]) - (b[1] - a[1]) * (centre[0] - a[0])) / length
        if best is None or inside < best.margin:
            g = inside / centre[2]
            best = Tipping(g, math.degrees(math.atan(g)), inside, (a, b))
    assert best is not None
    return best


def max_centre_height(*, margin: float, grip: float) -> float:
    """The highest centre of mass that cannot be tipped by its own wheels: margin / grip.

    ``margin`` is the shortest distance, seen from above, from the centre of mass to a side of the wheel
    outline. ``grip`` is the peak traction as a fraction of weight.
    """
    if grip <= 0:
        raise ValueError("grip must be positive")
    return margin / grip


def _outline(points: Sequence[tuple[float, float]]) -> list[tuple[float, float]]:
    """Convex hull, counter-clockwise (monotone chain)."""
    p = sorted({(float(x), float(y)) for x, y in points})

    def half(items: Iterable[tuple[float, float]]) -> list[tuple[float, float]]:
        out: list[tuple[float, float]] = []
        for q in items:
            while len(out) > 1 and (
                (out[-1][0] - out[-2][0]) * (q[1] - out[-2][1])
                - (out[-1][1] - out[-2][1]) * (q[0] - out[-2][0])
                <= 1e-9
            ):
                out.pop()
            out.append(q)
        return out[:-1]

    hull = half(p) + half(reversed(p))
    if len(hull) < 3:
        raise ValueError("a robot needs at least three floor contacts that are not in one line")
    return hull


@dataclass(frozen=True, slots=True)
class Stance:
    """Where the robot stands and how well it grips, declared so that validation can check tipping::

        declare(robot, Stance.rectangle(length=520, width=520, grip=1.1))

    ``contacts`` are (x, y) in the robot's frame, whose floor is z = 0. ``grip`` is peak traction as a
    fraction of weight; docs/research/07 quotes 1.1 to 1.3 for good tread on carpet. ``poses`` limits the
    check to the named configurations in which the robot drives; leave it empty to check them all, and the
    worst place that the joints can reach.
    """

    contacts: tuple[tuple[float, float], ...]
    grip: float
    poses: tuple[str, ...] = ()

    @classmethod
    def rectangle(cls, *, length: float, width: float, grip: float, poses: tuple[str, ...] = ()) -> Stance:
        """Four wheels centred on the origin: ``length`` apart along X and ``width`` apart along Y."""
        x, y = length / 2, width / 2
        return cls(((x, y), (x, -y), (-x, -y), (-x, y)), grip, poses)
