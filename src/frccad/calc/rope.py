"""Rope, winch drums, pulleys and mechanical advantage.

How hard a knotted 3 mm cord may be pulled over a 25 mm drum, and how much of it fits::

    from frccad.calc.rope import Drum, Rope

    cord = Rope.of("rev.uhmwpe-cord", "REV-29-1244")
    print(cord.working_load_n(end="knot", bend_diameter=25, safety_factor=3))
    print(Drum(barrel=25, flange=50, width=40, rope=3).capacity)

A drum pulls hardest on its first layer and moves fastest on its last. Keep to one layer when the position
matters. These functions do not include stretch, and polyethylene cord also creeps under a steady load.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass
from itertools import pairwise
from typing import Literal

from frccad.calc.beams import derived
from frccad.catalog.registry import component
from frccad.values import MissingDataError, Sourced

RULES = "generic.hmpe-rope-rules"


@dataclass(frozen=True, slots=True)
class Rope:
    name: str
    diameter: float
    breaking_n: Sourced

    @classmethod
    def of(cls, component_id: str, part_number: str | None = None) -> Rope:
        """A rope from the catalog. Give ``part_number`` when one entry lists several sizes."""
        c = component(component_id)
        if part_number is None:
            return cls(component_id, c.get("diameter"), c.value("breaking_strength"))
        from frccad.parts.wheels import option_value

        row = c.option(part_number=part_number)
        return cls(
            part_number,
            option_value(c, row, "diameter").require("diameter", part_number),
            option_value(c, row, "breaking_strength"),
        )

    def working_load_n(
        self, *, end: Literal["knot", "splice"], bend_diameter: float | None, safety_factor: float
    ) -> Sourced:
        """The most it should carry, after the losses at its ends and where it bends.

        ``bend_diameter`` is the smallest pulley or drum it runs on, or None when it runs straight. The worse
        of the two losses counts, because they are at different places; keep knots off pulleys. The fractions
        are sailing guidance for polyethylene (Dyneema, Spectra) rope, read from the catalog.
        """
        if safety_factor < 1:
            raise ValueError("a safety factor below 1 plans for the rope to break")
        if self.breaking_n.value is None:
            return Sourced.unknown(f"the breaking strength of {self.name} is not published")
        rules = component(RULES)
        kept = min(rules.table(f"{end}_strength_fraction"))
        if bend_diameter is not None:
            kept = min(kept, _bend_fraction(bend_diameter / self.diameter))
        guidance = Sourced.estimated(kept, f"{end} and bend losses from {RULES}")
        return derived(
            self.breaking_n.value * kept / safety_factor,
            f"{kept:.0%} of breaking strength, over {safety_factor:g}",
            self.breaking_n,
            guidance,
            rules.value("bend_ratio_full_strength"),
        )


def _bend_fraction(ratio: float) -> float:
    """Strength left on a pulley ``ratio`` times the rope's diameter: straight lines between known points."""
    rules = component(RULES)
    points = [
        (1.0, rules.get("strength_fraction_at_bend_ratio_1")),
        (2.0, rules.get("strength_fraction_at_bend_ratio_2")),
        (rules.get("bend_ratio_full_strength"), 1.0),
    ]
    if ratio < 1:
        raise MissingDataError(f"rope strength when bent round something {ratio:.1f} times its own diameter")
    for (x0, y0), (x1, y1) in pairwise(points):
        if ratio <= x1:
            return y0 + (y1 - y0) * (ratio - x0) / (x1 - x0)
    return 1.0


@dataclass(frozen=True, slots=True)
class Drum:
    """A winch drum in mm. ``barrel``, ``flange`` and ``rope`` are diameters; ``width`` is between flanges."""

    barrel: float
    flange: float
    width: float
    rope: float

    def __post_init__(self) -> None:
        if not (0 < self.rope <= self.width and 0 < self.barrel < self.flange):
            raise ValueError("a drum needs flanges wider than its barrel, and room for one turn of rope")

    @property
    def turns_per_layer(self) -> int:
        return math.floor(self.width / self.rope + 1e-9)

    @property
    def layers(self) -> int:
        """Whole layers that fit inside the flanges."""
        return math.floor((self.flange - self.barrel) / 2 / self.rope + 1e-9)

    def diameter_at(self, layer: int) -> float:
        """Diameter of the rope's centre on a layer; the first is 1. Use it for pull, speed and position."""
        if not 1 <= layer <= max(self.layers, 1):
            raise ValueError(f"this drum holds {self.layers} layers")
        return self.barrel + self.rope * (2 * layer - 1)

    def length_on(self, layers: int) -> float:
        """Rope held by the first ``layers`` layers, wound evenly without gaps."""
        return sum(math.pi * self.diameter_at(i) * self.turns_per_layer for i in range(1, layers + 1))

    @property
    def capacity(self) -> float:
        """Rope that fits level with the flanges. Plan for 80 % of it, and keep a few turns on the drum."""
        return self.length_on(self.layers)


def line_pull_n(torque_nm: float, diameter: float) -> float:
    """Rope force from a torque on a drum or pulley of this diameter, measured at the rope's centre."""
    return torque_nm * 2000 / diameter


def line_speed_m_s(rpm: float, diameter: float) -> float:
    return math.pi * diameter / 1000 * rpm / 60


# Tackle ---------------------------------------------------------------------------------------------


@dataclass(frozen=True, slots=True)
class Tackle:
    """A block and tackle. ``parts`` is how many runs of rope hold up the load.

    ``pulley_efficiency`` is for one pulley. Each one loses some to friction, so extra parts help less.
    """

    parts: int
    pulley_efficiency: float

    def __post_init__(self) -> None:
        if self.parts < 1 or not 0 < self.pulley_efficiency <= 1:
            raise ValueError("parts must be at least 1 and pulley_efficiency a fraction, such as 0.95")

    @property
    def advantage(self) -> float:
        """Load over pull when lifting, with the rope leaving over a fixed pulley."""
        return sum(self.pulley_efficiency**i for i in range(1, self.parts + 1))

    def pull_n(self, load_n: float) -> float:
        return load_n / self.advantage

    def rope_travel(self, load_travel: float) -> float:
        return self.parts * load_travel


# Routing --------------------------------------------------------------------------------------------


@dataclass(frozen=True, slots=True)
class Pulley:
    """A pulley in the plane of the rope. ``diameter`` is at the rope's centre; use 0 for a tie-off point.

    ``turns`` is the way the rope goes round it, travelling from the first pulley to the last.
    """

    x: float
    y: float
    diameter: float = 0.0
    turns: Literal["ccw", "cw"] = "ccw"


@dataclass(frozen=True, slots=True)
class RopePath:
    length: float
    straights: tuple[float, ...]
    wraps_deg: tuple[float, ...]  # one per pulley; 0 at both ends

    def pulley_loads_n(self, tension_n: float) -> tuple[float, ...]:
        """Force on each pulley's axle from a steady tension. Half a turn doubles the tension."""
        ends = {0, len(self.wraps_deg) - 1}
        return tuple(
            tension_n if i in ends else 2 * tension_n * math.sin(math.radians(min(w, 180.0)) / 2)
            for i, w in enumerate(self.wraps_deg)
        )


def route(pulleys: Sequence[Pulley]) -> RopePath:
    """Length and wrap of a rope that runs round pulleys in order.

    Check the wraps in the result. One near 360 means the rope is listed as turning the wrong way there.
    """
    if len(pulleys) < 2:
        raise ValueError("a rope needs two ends")
    # Travelling counter-clockwise, the pulley's centre is on the left, so the rope is offset to the right.
    side = [(p.diameter / 2) * (1 if p.turns == "ccw" else -1) for p in pulleys]
    straights, headings = [], []
    for a, b, sa, sb in zip(pulleys, pulleys[1:], side, side[1:], strict=False):
        apart = math.hypot(b.x - a.x, b.y - a.y)
        if apart <= abs(sa - sb):
            raise ValueError(f"the pulleys at ({a.x:g}, {a.y:g}) and ({b.x:g}, {b.y:g}) overlap")
        straights.append(math.sqrt(apart**2 - (sa - sb) ** 2))
        headings.append(math.atan2(b.y - a.y, b.x - a.x) + math.asin((sa - sb) / apart))
    wraps = [0.0]
    for p, before, after in zip(pulleys[1:-1], headings, headings[1:], strict=False):
        turn = (after - before) if p.turns == "ccw" else (before - after)
        turn %= 2 * math.pi
        wraps.append(0.0 if turn > 2 * math.pi - 1e-9 else turn)
    wraps.append(0.0)
    arcs = sum(w * p.diameter / 2 for w, p in zip(wraps, pulleys, strict=True))
    return RopePath(sum(straights) + arcs, tuple(straights), tuple(math.degrees(w) for w in wraps))
