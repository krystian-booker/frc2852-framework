"""Shafts in combined bending and twist, on two or more bearings.

A 1/2 in hex shaft with a chain pulling it sideways at one end and a roller load in the middle::

    from frccad.calc.shafts import ShaftLoad, analyse_shaft, pull, spans_of
    from frccad.parts.stock import HexShaft

    shaft = HexShaft(length=300)
    result = analyse_shaft(
        spans_of(shaft),
        material=shaft.material,
        bearings=[20, 260],
        loads=[ShaftLoad(285, *pull(8.0, diameter=60, toward=(0, 1)), torque_nm=8.0),
               ShaftLoad(140, fy=-90, torque_nm=-8.0)],
    )
    print(result.safety_factor.value, result.bearing_loads)

To have validation do this for a real assembly, *declare* what loads the shaft. See :class:`ShaftDuty`.

The method is static: von Mises stress from bending at the corners plus twist at mid-flat, which is slightly
pessimistic for hex. It ignores shock, fatigue, keyways and the stress peak at grooves and shoulders, and it
treats bearings as knife edges. Hitting a hard stop can load a shaft far beyond any steady torque.
"""

from __future__ import annotations

import math
from collections.abc import Iterator, Sequence
from dataclasses import dataclass
from itertools import pairwise
from typing import Any
from weakref import WeakKeyDictionary

import numpy as np

from frccad.calc.beams import (
    PointLoad,
    Section,
    Strength,
    derived,
    hex_bar,
    round_bar,
    safety_factor,
    solve_line,
)
from frccad.core.assembly import Assembly
from frccad.core.frames import Vec3
from frccad.core.part import Part
from frccad.parts.stock import HexShaft
from frccad.values import MissingDataError, Sourced


@dataclass(frozen=True, slots=True)
class Span:
    """A length of shaft with one cross-section, in mm from the shaft's start end."""

    start: float
    end: float
    section: Section


@dataclass(frozen=True, slots=True)
class ShaftLoad:
    """What acts on the shaft at one place, ``at`` mm from its start.

    ``fx`` and ``fy`` are newtons across the shaft, in the shaft's own X and Y. ``torque_nm`` turns it about
    +Z by the right-hand rule. Driving and driven torques have opposite signs and must add up to zero.
    """

    at: float
    fx: float = 0.0
    fy: float = 0.0
    torque_nm: float = 0.0


@dataclass(frozen=True, slots=True)
class BearingLoad:
    at: float
    newtons: float  # radial load on the bearing
    fx: float
    fy: float
    tilt_deg: Sourced  # how far the shaft leans inside the bearing


@dataclass(frozen=True, slots=True)
class ShaftResult:
    stress_mpa: Sourced  # von Mises
    stress_at: float
    safety_factor: Sourced  # yield over stress
    deflection_mm: Sourced
    deflection_at: float
    twist_deg: Sourced  # between the two most twisted points
    torque_nm: float  # the most torque carried by any piece
    moment_nm: float
    bearing_loads: tuple[BearingLoad, ...]


def pull(
    torque_nm: float, *, diameter: float, toward: tuple[float, float], slack: float = 0.0
) -> tuple[float, float]:
    """The sideways force on a shaft from a chain, belt or gear carrying ``torque_nm``.

    ``diameter`` is the pitch diameter and ``toward`` the direction of the pull. ``slack`` is the slack side
    tension divided by the tight side tension: 0 for a chain, more for a tensioned belt. For a gear, turn
    ``toward`` by the pressure angle and divide the torque by its cosine. Both runs are taken as parallel,
    which slightly overstates the pull.
    """
    if diameter <= 0 or not 0 <= slack < 1:
        raise ValueError("diameter must be positive, and slack must be from 0 up to, not including, 1")
    size = math.hypot(*toward)
    if size == 0:
        raise ValueError("toward needs a direction, such as (0, 1)")
    force = 2000 * abs(torque_nm) / diameter * (1 + slack) / (1 - slack)
    return force * toward[0] / size, force * toward[1] / size


def spans_of(part: Part) -> tuple[Span, ...]:
    """The cross-sections along a shaft part, including turned ends, grooves and tapped holes."""
    if isinstance(part, HexShaft):
        return tuple(_hex_spans(part))
    from frccad.parts.rollers import RollerTube

    if isinstance(part, RollerTube):
        section = round_bar(part.outside_diameter, bore=part.inside_diameter)
        return (Span(0.0, part.length, section),)
    raise MissingDataError(
        "the cross-section of this shaft (give the duty a section, such as round_bar(12.7))", part.description
    )


def _hex_spans(shaft: HexShaft) -> Iterator[Span]:
    a = shaft.start_turn.length if shaft.start_turn else 0.0
    b = shaft.length - (shaft.end_turn.length if shaft.end_turn else 0.0)
    bored_to = shaft.start_tap.depth if shaft.start_tap else 0.0
    bored_from = shaft.length - (shaft.end_tap.depth if shaft.end_tap else 0.0)
    marks = {0.0, shaft.length, a, b, min(bored_to, shaft.length), max(bored_from, 0.0)}
    for g in shaft.grooves:
        marks |= {g.at, g.at + g.width}
    cuts = sorted(m for m in marks if 0 <= m <= shaft.length)
    for start, end in pairwise(cuts):
        middle = (start + end) / 2
        round_to = [g.diameter for g in shaft.grooves if g.at < middle < g.at + g.width]
        if shaft.start_turn and middle < a:
            round_to.append(shaft.start_turn.diameter)
        if shaft.end_turn and middle > b:
            round_to.append(shaft.end_turn.diameter)
        bore = max(
            shaft.start_tap.diameter if shaft.start_tap and middle < bored_to else 0.0,
            shaft.end_tap.diameter if shaft.end_tap and middle > bored_from else 0.0,
        )
        # A cut that is shallower than the flats only trims the corners.
        if round_to and min(round_to) <= shaft.across_flats:
            section = round_bar(min(round_to), bore=bore)
        else:
            corners = [*round_to, *([shaft.corner_diameter] if shaft.corner_diameter else [])]
            corner = min(corners, default=None)
            section = hex_bar(shaft.across_flats, corner_diameter=corner, bore=bore)
        yield Span(start, end, section)


def analyse_shaft(
    spans: Sequence[Span],
    *,
    material: str | Strength,
    bearings: Sequence[float],
    loads: Sequence[ShaftLoad],
) -> ShaftResult:
    """Stress, deflection, twist and bearing loads. ``bearings`` are positions in mm from the start."""
    if len(bearings) < 2:
        raise ValueError(f"a shaft needs two bearings to hold it straight; this one has {len(bearings)}")
    total = sum(load.torque_nm for load in loads)
    biggest = max((abs(load.torque_nm) for load in loads), default=0.0)
    if abs(total) > max(0.01, 0.01 * biggest):
        raise ValueError(
            f"the torques on this shaft add up to {total:.2f} N-m, not zero; add the drive or the load that "
            "balances them, with the opposite sign"
        )
    strength = Strength.of(material) if isinstance(material, str) else material
    e, g = strength.modulus.value, strength.shear_modulus.value
    length = max(s.end for s in spans)
    stiffness = [(s.start, s.end, (e or 1.0) * s.section.i_height) for s in spans]
    x, y = (
        solve_line(length, stiffness, bearings, [PointLoad(p.at, getattr(p, axis)) for p in loads])
        for axis in ("fx", "fy")
    )
    z = x.z
    moment = np.hypot(x.moment, y.moment)
    stress = np.empty_like(moment)
    twist, turned, torque_peak = [0.0], 0.0, 0.0
    for i in range(len(z) - 1):
        middle = (z[i] + z[i + 1]) / 2
        section = next(s.section for s in spans if s.start - 1e-3 <= middle <= s.end + 1e-3)
        torque = 1000 * sum(p.torque_nm for p in loads if p.at < middle)  # balances the rest of the shaft
        torque_peak = max(torque_peak, abs(torque))
        turned += torque * (z[i + 1] - z[i]) / ((g or 1.0) * section.j)
        twist.append(turned)
        bending = moment[2 * i : 2 * i + 2] * section.c_height / section.i_height
        stress[2 * i : 2 * i + 2] = np.sqrt(bending**2 + 3 * (torque / section.torsion_modulus) ** 2)
    worst = int(stress.argmax())
    sag = np.hypot(x.deflection, y.deflection)
    lean = np.degrees(np.hypot(x.slope, y.slope))
    note = f"bending and twist of {strength.name}, bearings as pins"
    no_e = Sourced.unknown(f"no modulus for {strength.name} in the catalog")
    peak = derived(float(stress[worst]), note)

    def with_e(value: float) -> Sourced:
        return no_e if e is None else derived(value, note, strength.modulus)

    return ShaftResult(
        stress_mpa=peak,
        stress_at=float(z[(worst + 1) // 2]),
        safety_factor=safety_factor(strength.yield_strength, peak),
        deflection_mm=with_e(float(sag.max())),
        deflection_at=float(z[int(sag.argmax())]),
        twist_deg=derived(math.degrees(max(twist) - min(twist)), note, strength.shear_modulus)
        if g is not None
        else Sourced.unknown(f"no shear modulus for {strength.name} in the catalog"),
        torque_nm=torque_peak / 1000,
        moment_nm=float(moment.max()) / 1000,
        bearing_loads=tuple(
            BearingLoad(at, math.hypot(rx, ry), rx, ry, with_e(float(lean[int(np.abs(z - at).argmin())])))
            for at, rx, ry in zip(bearings, x.reactions, y.reactions, strict=True)
        ),
    )


def yield_torque_nm(section: Section, material: str | Strength) -> Sourced:
    """The pure torque at which a shaft starts to twist for good (von Mises: shear yield is 0.577 x yield)."""
    strength = Strength.of(material) if isinstance(material, str) else material
    y = strength.yield_strength
    if y.value is None:
        return y
    return derived(section.torsion_modulus * y.value / math.sqrt(3) / 1000, "first yield in pure twist", y)


# Declaring loads ------------------------------------------------------------------------------------


@dataclass(frozen=True, slots=True)
class PartLoad:
    """What one part does to the shaft it sits on. ``part`` is its node name, such as ``"pulley"``.

    ``force`` is in newtons along the X, Y and Z of the assembly that declares it. ``torque_nm`` turns the
    shaft about its own +Z. The load acts at the middle of the part's bore, so no position is needed.
    """

    part: str
    force: Vec3 = (0.0, 0.0, 0.0)
    torque_nm: float = 0.0


@dataclass(frozen=True, slots=True)
class ShaftDuty:
    """The worst steady load on one shaft, declared by the design so that validation can check it::

        declare(roller, ShaftDuty(
            shaft="shaft", speed_rpm=1800,
            loads=(PartLoad("pulley", force=(0, 0, 210), torque_nm=4.0),
                   PartLoad("roller", force=(-60, 0, 0), torque_nm=-4.0)),
        ))

    Use the torque at the motor's current limit, not the usual running torque. Bearings are found from the
    joins: every catalog bearing, and every gearbox output, joined to the shaft with ``on_shaft``. List
    ``supports`` when something else carries the shaft, such as the two plates that hold a dead axle.

    ``safety_factor`` is the least allowed yield / stress. 1.5 is rule SHF-02 in docs/research/07; use 3 where
    a failure drops a mechanism. ``bearing_ratings_from`` names a catalog bearing of the same size whose
    ratings stand in when the real one publishes none. ``section`` is needed only for unusual shafts.
    """

    shaft: str
    loads: tuple[PartLoad, ...]
    speed_rpm: float
    safety_factor: float = 1.5
    max_deflection_mm: float | None = None
    life_hours: float | None = None
    supports: tuple[str, ...] = ()
    bearing_ratings_from: str | None = None
    section: Section | None = None
    material: str | None = None


_declared: WeakKeyDictionary[Assembly, list[Any]] = WeakKeyDictionary()


def declare(assembly: Assembly, *duties: Any) -> None:
    """Record how part of an assembly is loaded or used, for validation to check.

    Accepts :class:`ShaftDuty`, :class:`~frccad.calc.flywheel.SpinDuty` and
    :class:`~frccad.calc.stability.Stance`. A generator declares duties on the assembly it returns, and they
    are still found when that assembly is placed inside a robot.
    """
    _declared.setdefault(assembly, []).extend(duties)


def declared[T](assembly: Assembly, kind: type[T], prefix: str = "") -> Iterator[tuple[str, Assembly, T]]:
    """(path prefix, owning assembly, duty) for every duty of one kind in the tree."""
    for duty in _declared.get(assembly, []):
        if isinstance(duty, kind):
            yield prefix, assembly, duty
    for node in assembly.nodes.values():
        if isinstance(node.item, Assembly):
            yield from declared(node.item, kind, f"{prefix}{node.name}/")
