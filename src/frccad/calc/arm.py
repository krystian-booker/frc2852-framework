"""Arms and pivots: holding torque, spring assistance, swing time and hitting a stop.

A 4 kg arm with its mass 0.5 m out, on one motor at 100:1::

    from frccad.calc.arm import Arm, ArmMass
    from frccad.calc.flywheel import Drive
    from frccad.calc.motors import MotorCurve

    arm = Arm(masses=(ArmMass(4, x=500),))
    drive = Drive(MotorCurve.from_catalog("rev.neo-v1-1"), ratio=100, efficiency=0.8, current_limit_a=40)
    angle, torque = arm.worst_torque_nm(-20, 90)
    print(torque, drive.amps_each(torque), arm.swing_time(drive, -20, 90).seconds)

Angles are in degrees: 0 is level and pointing forward (+X), and positive is up. Every position is in the
arm's own X (out along the arm) and Z (up) at angle 0, measured from the pivot in mm.

The arm is rigid here. Backlash and flexible chain make a real arm much less stiff than its plates suggest,
and hitting a hard stop can load the shaft more than any holding torque. To see how much, give the ``Drive``
its ``rotor_inertia_kg_m2`` and pass :meth:`Arm.energy_j` to :func:`stop_force_n`. Count on full speed, in case
the code fails: ``6 * drive.top_rpm()`` degrees a second.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Protocol

import numpy as np

from frccad.calc.beams import Number, known
from frccad.calc.elevator import fastest
from frccad.calc.flywheel import Drive
from frccad.calc.motors import Motion
from frccad.units import STANDARD_GRAVITY, rad_s_to_rpm
from frccad.values import Sourced


class Spring(Protocol):
    """Anything in :mod:`frccad.calc.springs`: ``force_at(length)`` pulls its ends together when positive."""

    def force_at(self, length: float, /) -> float: ...


@dataclass(frozen=True, slots=True)
class ArmMass:
    """A mass at (x, z) from the pivot. ``own_inertia_kg_m2`` is about its own centre, for something big."""

    mass_kg: float
    x: float
    z: float = 0.0
    own_inertia_kg_m2: float = 0.0


@dataclass(frozen=True, slots=True)
class Assist:
    """A spring from ``anchor``, fixed on the robot, to ``hook``, which moves with the arm.

    ``anchor`` does not turn: it is given in the robot's X and Z from the pivot. ``wrapped`` is the length of
    spring or cord beyond the straight line between the two points. An angle that takes the spring past a
    known limit is an error. Its ``problems()`` also says which limits are not known: give it the lengths from
    :meth:`Arm.spring_lengths`.
    """

    spring: Spring
    anchor: tuple[float, float]
    hook: tuple[float, float]
    wrapped: float = 0.0

    def line(self, angle: float) -> tuple[float, float]:
        """(length of the spring, lever arm in mm) with the arm at ``angle``. A positive lever lifts."""
        c, s = math.cos(math.radians(angle)), math.sin(math.radians(angle))
        x, z = self.hook[0] * c - self.hook[1] * s, self.hook[0] * s + self.hook[1] * c
        dx, dz = self.anchor[0] - x, self.anchor[1] - z
        straight = math.hypot(dx, dz)
        lever = (x * dz - z * dx) / straight if straight > 1e-6 else 0.0  # hook on anchor: no direction
        return straight + self.wrapped, lever


@dataclass(frozen=True, slots=True)
class Arm:
    masses: tuple[ArmMass, ...]
    assists: tuple[Assist, ...] = ()

    def gravity_torque_nm(self, angle: float) -> float:
        """Torque needed to hold the arm up without help. Negative past straight up."""
        c, s = math.cos(math.radians(angle)), math.sin(math.radians(angle))
        return sum(m.mass_kg * STANDARD_GRAVITY * (m.x * c - m.z * s) for m in self.masses) / 1000

    def assist_torque_nm(self, angle: float) -> float:
        """Torque from the springs. Positive lifts the arm."""
        lines = [(a.spring, *a.line(angle)) for a in self.assists]
        return sum(spring.force_at(length) * lever for spring, length, lever in lines) / 1000

    def spring_lengths(self, lower: float, upper: float) -> tuple[tuple[float, float], ...]:
        """(shortest, longest) length of each spring between two angles."""
        angles = np.linspace(lower, upper, 721)
        lengths = [[a.line(float(angle))[0] for angle in angles] for a in self.assists]
        return tuple((min(row), max(row)) for row in lengths)

    def torque_nm(self, angle: float) -> float:
        """What the drive must supply to hold still. Negative means that the arm wants to rise."""
        return self.gravity_torque_nm(angle) - self.assist_torque_nm(angle)

    def worst_torque_nm(self, lower: float, upper: float) -> tuple[float, float]:
        """(angle, torque) where holding is hardest, in either direction."""
        angles = np.linspace(lower, upper, 721)
        torques = [self.torque_nm(float(a)) for a in angles]
        i = int(np.abs(torques).argmax())
        return float(angles[i]), torques[i]

    def inertia_kg_m2(self) -> float:
        """About the pivot. Point masses, plus any inertia of their own."""
        return sum(m.mass_kg * (m.x**2 + m.z**2) * 1e-6 + m.own_inertia_kg_m2 for m in self.masses)

    def swing_time(
        self, drive: Drive, start: float, end: float, *, top_speed_deg_s: float = math.inf
    ) -> Motion:
        """The shortest time from rest to rest, at the current limit both ways. The drive turns the pivot."""
        way = 1 if end > start else -1
        rotors, notes = drive.rotor_at_output()
        inertia = self.inertia_kg_m2() + rotors

        def load(turned: float) -> float:
            return way * self.torque_nm(start + way * math.degrees(turned))

        def speed_up(turned: float, speed: float) -> float:
            return (drive.torque_nm(rad_s_to_rpm(speed)) - load(turned)) / inertia

        def slow_down(turned: float) -> float:
            return (drive.torque_nm() + load(turned)) / inertia

        travel = math.radians(abs(end - start))
        seconds, peak = fastest(travel, speed_up, slow_down, math.radians(top_speed_deg_s))
        return Motion(seconds, rad_s_to_rpm(peak), notes)

    def energy_j(self, drive: Drive, speed_deg_s: float) -> Sourced:
        """Energy of motion while swinging, of the arm and the motors' rotors. A hard stop has to absorb it.

        At a high ratio the rotors can hold more than the arm, so this is unknown when their inertia is.
        """
        rotors, notes = drive.rotor_at_output()
        if notes:
            return Sourced.unknown(notes[0])
        energy = (self.inertia_kg_m2() + rotors) * math.radians(speed_deg_s) ** 2 / 2
        return Sourced.calculated(energy, "J w^2 / 2 of the arm and the rotors")


def stop_force_n(energy_j: Number, *, stop_distance: float) -> float:
    """Peak force on a springy stop that gives by ``stop_distance`` mm: twice the average, 2 E / d.

    A motor that pushes on into the stop adds more. A stop that hardly gives makes a very large force.
    """
    if stop_distance <= 0:
        raise ValueError("a stop that does not give at all sees an endless force; add rubber or a spring")
    energy = known(energy_j, "the energy to stop (give the Drive its rotor_inertia_kg_m2)")
    return 2 * energy / (stop_distance / 1000)
