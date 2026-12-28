"""Springs: force, stored energy, and the limits that wreck them.

::

    from frccad.calc.springs import ConstantForceSpring, ExtensionSpring

    pull = ConstantForceSpring.of("ttb.cf-spring-5p94")
    print(pull.force_n, pull.problems(longest=700))
    hook = ExtensionSpring(rate=1.5, free_length=100, initial_tension_n=8, max_length=230)
    print(hook.force_at(180), hook.energy_j(180), hook.problems(longest=240))

Lengths are in mm and rates in N/mm. Every spring has ``force_at(length)``, positive when it pulls its ends
together and negative when it pushes them apart, so any of them can assist an :class:`~frccad.calc.arm.Arm`.
Asking for the force past a known limit is an error. ``problems(...)`` lists what is wrong with a planned
travel, and says so when a limit is not known.

A stretched or squashed spring is dangerous. Plan how the mechanism is locked and unloaded before anyone works
on it, and keep fingers and eyes out of the path. Fatigue life is not estimated: FRC suppliers do not publish
it.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from frccad.calc.beams import Number, derived, known, missing
from frccad.catalog.registry import component
from frccad.values import Sourced


@dataclass(frozen=True, slots=True)
class CompressionSpring:
    """``solid_length`` is the length with every coil touching. ``max_load_n`` is the maker's limit."""

    rate: float
    free_length: float
    solid_length: float
    max_load_n: float | None = None

    def force_at(self, length: float, /) -> float:
        """Negative: it pushes. Zero when it is loose. Past the solid length or the load limit is an error."""
        if length < self.solid_length:
            raise ValueError(
                f"{length:.1f} mm is shorter than the solid length {self.solid_length:.1f}: the coils bind"
            )
        load = self.rate * max(self.free_length - length, 0.0)
        if self.max_load_n is not None and load > self.max_load_n:
            raise ValueError(f"at {length:.1f} mm this spring is {_over_load(load, self.max_load_n)[0]}")
        return -load

    def energy_j(self, length: float) -> float:
        return -self.force_at(length) * max(self.free_length - length, 0.0) / 2000

    def problems(self, *, shortest: float, longest: float, bind_clearance: float) -> tuple[str, ...]:
        """``bind_clearance`` is the gap you want left at the shortest length before the coils touch."""
        out = []
        gap = shortest - self.solid_length
        if gap < bind_clearance:
            out.append(f"{gap:.1f} mm is left before the coils bind; {bind_clearance:.1f} mm was asked for")
        if longest > self.free_length:
            out.append(
                f"it goes loose: the travel opens to {longest:.1f} mm, past the free length "
                f"{self.free_length:.1f}"
            )
        load = self.rate * (self.free_length - shortest)
        out += _over_load(load, self.max_load_n)
        return tuple(out)


@dataclass(frozen=True, slots=True)
class ExtensionSpring:
    """``initial_tension_n`` is the pull needed before the coils open; ``max_length`` is the maker's limit."""

    rate: float
    free_length: float
    initial_tension_n: float
    max_length: float | None = None

    def force_at(self, length: float, /) -> float:
        """Zero when it is loose. Past ``max_length`` is an error."""
        _in_reach(length, self.max_length)
        stretch = length - self.free_length
        return self.initial_tension_n + self.rate * stretch if stretch > 0 else 0.0

    def energy_j(self, length: float) -> float:
        """Energy released if it lets go at this length."""
        stretch = max(length - self.free_length, 0.0)
        return (self.initial_tension_n + self.force_at(length)) / 2 * stretch / 1000

    def length_for(self, preload_n: float) -> float:
        """The length that gives a wanted preload."""
        if preload_n < self.initial_tension_n:
            raise ValueError(f"this spring does not open below {self.initial_tension_n:.1f} N")
        length = self.free_length + (preload_n - self.initial_tension_n) / self.rate
        _in_reach(length, self.max_length)
        return length

    def problems(self, *, longest: float, shortest: float | None = None) -> tuple[str, ...]:
        out = []
        if self.max_length is None:
            out.append("the maker's longest safe length is not known")
        elif longest > self.max_length:
            out.append(f"stretched to {longest:.1f} mm, past its limit of {self.max_length:.1f} mm")
        if shortest is not None and shortest < self.free_length:
            out.append(f"it goes slack below {self.free_length:.1f} mm and can fall off its hooks")
        return tuple(out)


@dataclass(frozen=True, slots=True)
class ConstantForceSpring:
    """A coiled strip that pulls equally hard at any extension. ``length`` means extension here.

    The force builds up over about the first turn of the strip, so mount it slightly extended.
    """

    force_n: Sourced
    max_extension: Sourced

    @classmethod
    def of(cls, component_id: str) -> ConstantForceSpring:
        c = component(component_id)
        return cls(c.value("force"), c.value("travel"))

    def force_at(self, length: float, /) -> float:
        """The same at any extension. Past ``max_extension`` is an error."""
        _in_reach(length, self.max_extension.value)
        return known(self.force_n, "spring force") if length > 0 else 0.0

    def energy_j(self, length: float) -> Sourced:
        _in_reach(length, self.max_extension.value)
        if self.force_n.value is None:
            return self.force_n
        return derived(self.force_n.value * max(length, 0.0) / 1000, "force x extension", self.force_n)

    def problems(self, *, longest: float) -> tuple[str, ...]:
        limit = self.max_extension.value
        if limit is None:
            return ("the maker's longest safe extension is not known",)
        if longest > limit:
            return (f"pulled out {longest:.1f} mm, past its limit of {limit:.1f} mm",)
        return ()


@dataclass(frozen=True, slots=True)
class GasSpring:
    """A gas strut that pushes. Makers print the force near full extension and near full compression.

    The force is taken as a straight line between the two. It changes with temperature.
    """

    extended_length: float
    stroke: float
    force_extended_n: float
    force_compressed_n: float

    def force_at(self, length: float, /) -> float:
        used = (self.extended_length - length) / self.stroke
        if not -1e-9 <= used <= 1 + 1e-9:
            low = self.extended_length - self.stroke
            raise ValueError(
                f"{length:.1f} mm is outside this strut's range, {low:.1f} to {self.extended_length:.1f}"
            )
        return -(self.force_extended_n + (self.force_compressed_n - self.force_extended_n) * used)

    def energy_j(self, length: float) -> float:
        """Energy released as it pushes out from this length to full extension."""
        return -(self.force_at(length) - self.force_extended_n) / 2 * (self.extended_length - length) / 1000

    def problems(self, *, shortest: float, longest: float) -> tuple[str, ...]:
        out = []
        if shortest < self.extended_length - self.stroke:
            out.append(f"it bottoms out at {self.extended_length - self.stroke:.1f} mm")
        if longest > self.extended_length:
            out.append(f"it is pulled past full extension, {self.extended_length:.1f} mm, and becomes a stop")
        return tuple(out)


def _in_reach(length: float, limit: float | None) -> None:
    if limit is not None and length > limit + 1e-6:
        raise ValueError(
            f"the spring is pulled out to {length:.1f} mm, past its limit of {limit:.1f} mm; use a longer "
            "spring, or move its ends closer"
        )


def _over_load(load: float, limit: float | None) -> list[str]:
    if limit is None:
        return ["the maker's load limit is not known"]
    return [f"loaded to {load:.1f} N, past its limit of {limit:.1f} N"] if load > limit else []


# From wire ------------------------------------------------------------------------------------------


def coil_rate(
    *, wire_diameter: float, mean_diameter: float, active_coils: float, shear_modulus_mpa: Number
) -> Sourced:
    """Rate of a round-wire coil spring in N/mm: G d^4 / (8 D^3 n).

    ``mean_diameter`` is outside diameter minus one wire. Measure the real spring when it matters: wire size
    is raised to the fourth power here.
    """
    if gap := missing(shear_modulus_mpa):
        return Sourced.unknown(gap.note)
    g = known(shear_modulus_mpa, "shear modulus")
    rate = g * wire_diameter**4 / (8 * mean_diameter**3 * active_coils)
    return derived(rate, "G d^4 / (8 D^3 n)", shear_modulus_mpa)


def coil_stress_mpa(*, force_n: float, wire_diameter: float, mean_diameter: float) -> float:
    """Peak shear stress in a coil, with the Wahl factor for curvature.

    Hooks of an extension spring are stressed more than its coils, and the initial tension adds to the force.
    """
    c = mean_diameter / wire_diameter
    if c <= 1:
        raise ValueError("the mean coil diameter must be bigger than the wire")
    wahl = (4 * c - 1) / (4 * c - 4) + 0.615 / c
    return wahl * 8 * abs(force_n) * mean_diameter / (math.pi * wire_diameter**3)
