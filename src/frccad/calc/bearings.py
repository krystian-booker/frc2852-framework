"""Rolling bearing life, static load and speed.

::

    from frccad.calc.bearings import Rating, life_hours

    rating = Rating.of("andymark.fr8zz-hexhd")
    print(life_hours(radial_n=400, dynamic_rating_n=rating.dynamic_n, speed_rpm=2000).value)

REV publishes no load or speed rating for its bearings, so asking for those gives an unknown value.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from frccad.calc.beams import Number, derived, known, missing
from frccad.catalog.registry import component
from frccad.values import Sourced


@dataclass(frozen=True, slots=True)
class Rating:
    """A bearing's published limits. Any of them may be unknown."""

    name: str
    dynamic_n: Sourced
    static_n: Sourced
    max_speed_rpm: Sourced

    @classmethod
    def of(cls, component_id: str) -> Rating:
        c = component(component_id)
        return cls(
            component_id,
            c.value("dynamic_radial_load"),
            c.value("static_radial_load"),
            c.value("maximum_speed"),
        )


def life_hours(*, radial_n: Number, dynamic_rating_n: Number, speed_rpm: Number) -> Sourced:
    """Hours that 90 % of ball bearings survive: L10 = (C / P)^3 million turns (ISO 281, NSK).

    For a clean, aligned bearing under a steady, purely radial load. Robots take impacts, so read the result
    as a comparison and not a promise. Static load decides at low speed: see :func:`static_margin`.
    """
    if gap := missing(radial_n, dynamic_rating_n, speed_rpm):
        return Sourced.unknown(gap.note)
    load, speed = abs(known(radial_n, "load")), abs(known(speed_rpm, "speed"))
    if load == 0 or speed == 0:
        return derived(math.inf, "no load or no motion", radial_n, speed_rpm)
    turns = (known(dynamic_rating_n, "dynamic rating") / load) ** 3 * 1e6
    return derived(turns / (60 * speed), "L10, ball bearing", radial_n, dynamic_rating_n, speed_rpm)


def static_margin(*, radial_n: Number, static_rating_n: Number) -> Sourced:
    """Static rating over load. Below 1 the balls dent the races, even without turning."""
    if gap := missing(radial_n, static_rating_n):
        return Sourced.unknown(gap.note)
    load = abs(known(radial_n, "load"))
    ratio = known(static_rating_n, "static rating") / load if load else math.inf
    return derived(ratio, "static rating / load", radial_n, static_rating_n)


def overhung_loads(newtons: float, *, overhang: float, spacing: float) -> tuple[float, float]:
    """(near, far) bearing loads from a force ``overhang`` mm outside a pair ``spacing`` mm apart.

    The near bearing carries more than the force itself, and the far one is pulled the other way (negative).
    """
    if spacing <= 0:
        raise ValueError("the two bearings must be apart")
    return newtons * (1 + overhang / spacing), -newtons * overhang / spacing


def moment_loads(moment_nm: float, *, spacing: float) -> float:
    """The equal and opposite force on each of two bearings that resist a tipping moment.

    This is what loads elevator blocks: a carriage with its weight out in front pushes harder as the spacing
    gets smaller.
    """
    if spacing <= 0:
        raise ValueError("the two bearings must be apart")
    return abs(moment_nm) * 1000 / spacing
