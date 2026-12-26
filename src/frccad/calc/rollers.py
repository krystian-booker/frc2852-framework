"""Rollers and game pieces: surface speed, squeeze, spacing and theoretical shot speed.

An intake with two opposed 3 in rollers for a 9.5 in ball::

    from frccad.calc.rollers import centre_distance, surface_speed_m_s
    from frccad.units import inch

    print(surface_speed_m_s(diameter=inch(3), rpm=1500))
    print(centre_distance(piece=inch(9.5), squeeze=inch(0.5), diameters=(inch(3), inch(3))))

``squeeze`` (compression) is how much smaller the gap is than the game piece. No supplier publishes how hard a
compliant wheel must be pressed to give a squeeze, so there is no force formula here. Test it with the real
game piece and record the result.

Everything called *theoretical* assumes full grip and no loss. Real shots are slower and vary.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Literal

from frccad.units import rad_s_to_rpm, rpm_to_rad_s


def surface_speed_m_s(*, diameter: float, rpm: float) -> float:
    """Speed of a roller's surface. Under load a roller runs slower than its free speed."""
    return math.pi * diameter / 1000 * rpm / 60


def rpm_for_surface_speed(*, diameter: float, speed_m_s: float) -> float:
    return speed_m_s * 60 * 1000 / (math.pi * diameter)


def piece_speed_m_s(surface_1_m_s: float, surface_2_m_s: float = 0.0) -> float:
    """Speed of a piece gripped between two surfaces: the mean of the two.

    Use 0 for the second when it stands still: the carpet, a hood or a guide. The piece then rolls at half of
    the roller's speed. That is where the "roller at twice the drive speed" rule comes from, and why it does
    not hold for two opposed rollers or for pieces that slide.
    """
    return (surface_1_m_s + surface_2_m_s) / 2


def piece_spin_rpm(surface_1_m_s: float, surface_2_m_s: float, *, piece_diameter: float) -> float:
    """Spin of a round piece between surfaces at different speeds. Zero when they match."""
    return rad_s_to_rpm((surface_1_m_s - surface_2_m_s) / (piece_diameter / 1000))


# Geometry -------------------------------------------------------------------------------------------


def centre_distance(*, piece: float, squeeze: float, diameters: tuple[float, float]) -> float:
    """Distance between the axes of two opposed rollers that squeeze a piece by ``squeeze`` in total."""
    if squeeze < 0 or squeeze >= piece:
        raise ValueError("squeeze must be from 0 up to the size of the piece")
    return piece - squeeze + sum(diameters) / 2


def axis_height(*, piece: float, squeeze: float, diameter: float) -> float:
    """Height of a roller's axis above the floor, plate or hood that the piece is pressed against."""
    return centre_distance(piece=piece, squeeze=squeeze, diameters=(diameter, 0.0))


def squeeze(*, piece: float, centre_distance: float, diameters: tuple[float, float]) -> float:
    """How much two rollers squeeze a piece. Negative means that they do not touch it."""
    return piece - (centre_distance - sum(diameters) / 2)


def bite_angle_deg(*, piece: float, squeeze: float, diameter: float, opposed: bool = True) -> float:
    """How far round the roller, before the tightest point, a round piece first touches it.

    Friction can draw a piece in only when tan(this angle) is less than the friction coefficient. Bigger
    rollers and less squeeze make the angle smaller. ``opposed`` is False when one roller presses the piece
    against a flat surface; drag on that surface then makes it harder still.
    """
    reach = (diameter + piece) / 2
    drop = squeeze / 2 if opposed else squeeze
    if not 0 <= drop < reach:
        raise ValueError("squeeze must be positive and smaller than the piece")
    return math.degrees(math.acos((reach - drop) / reach))


def contact_length(*, piece: float, indent: float, diameter: float) -> float:
    """Straight-line length of the patch where a round piece and a roller overlap by ``indent``.

    Purely geometric: it shares out the squeeze as if neither shape bulged. A real patch is somewhat longer.
    """
    r1, r2 = piece / 2, diameter / 2
    d = r1 + r2 - indent
    if not 0 <= indent < min(piece, diameter):
        raise ValueError("indent must be from 0 up to the smaller diameter")
    a = (d * d + r1 * r1 - r2 * r2) / (2 * d)
    return 2 * math.sqrt(max(r1 * r1 - a * a, 0.0))


def rollers_touching(*, piece_length: float, pitch: float) -> int:
    """The fewest rollers in a row that a piece rests on, whatever its position. Below 2 it can stall or tip.

    ``piece_length`` is the length in contact with the row. A ball touches a flat row at one point, so for a
    ball use :func:`contact_length`, or keep ``pitch`` under its diameter and drive it from both sides.
    """
    if pitch <= 0:
        raise ValueError("pitch must be positive")
    return math.floor(piece_length / pitch + 1e-9)


# Shots ----------------------------------------------------------------------------------------------


@dataclass(frozen=True, slots=True)
class TheoreticalShot:
    """An ideal shot. None of these numbers has been measured."""

    theoretical_exit_speed_m_s: float
    theoretical_spin_rpm: float  # positive is backspin for a wheel under the piece
    rpm_after_shot: float
    energy_to_piece_j: float
    energy_lost_to_slip_j: float


def theoretical_shot(
    *,
    wheel_rpm: float,
    wheel_diameter: float,
    inertia_kg_m2: float,
    piece_mass_kg: float,
    piece_diameter: float,
    style: Literal["hooded", "opposed"],
    piece_inertia_factor: float = 0.4,
) -> TheoreticalShot:
    """Exit speed and speed drop when a wheel grips a resting ball until they no longer slip.

    ``hooded`` rolls the ball along a fixed hood, so it leaves at half the surface speed with full spin.
    ``opposed`` uses a wheel on each side at the same speed, so it leaves at the surface speed without spin.
    ``inertia_kg_m2`` is everything that slows down: one side's worth for ``hooded``, both sides together for
    ``opposed``. ``piece_inertia_factor`` is 2/5 for a solid ball and 2/3 for a thin-walled one.

    Derived from momentum, not from energy. While the ball is slipping, about half of what the wheel gives up
    becomes heat. A calculation that only balances energy predicts about half of the real speed drop. It
    ignores the motor's help during contact, energy stored in the squeezed ball, and air.
    """
    r = wheel_diameter / 2000
    w0 = rpm_to_rad_s(wheel_rpm)
    if style == "hooded":
        # Friction F at the wheel and the hood's reaction give m v + I v / R^2 = 2 (impulse of F), as the ball
        # rolls on the hood at v = w R and its top moves at 2 v.
        effective = piece_mass_kg * (1 + piece_inertia_factor) / 4
    elif style == "opposed":
        effective = piece_mass_kg
    else:
        raise ValueError("style is 'hooded' or 'opposed'")
    # Impulse on the wheels = effective mass x final surface speed, so J (w0 - w1) = r (effective r w1).
    w1 = w0 / (1 + effective * r * r / inertia_kg_m2)
    surface = w1 * r
    speed = surface / 2 if style == "hooded" else surface
    spin = speed / (piece_diameter / 2000) if style == "hooded" else 0.0
    gained = piece_mass_kg * speed**2 / 2
    if style == "hooded":
        gained *= 1 + piece_inertia_factor
    given = inertia_kg_m2 * (w0**2 - w1**2) / 2
    return TheoreticalShot(speed, rad_s_to_rpm(spin), rad_s_to_rpm(w1), gained, given - gained)
