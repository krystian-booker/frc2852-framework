"""Flywheels and anything else that spins: inertia, energy, spin-up and recovery.

How long two brass flywheels on one NEO take to reach 4000 rpm, and to recover from a shot::

    from frccad.calc.flywheel import Drive, inertia_of, rpm_after_energy
    from frccad.calc.motors import MotorCurve
    from frccad.parts.wheels import Wheel

    drive = Drive(MotorCurve.from_catalog("rev.neo-v1-1"), ratio=1, efficiency=0.9, current_limit_a=40)
    inertia = 2 * inertia_of(Wheel(component_id="sds.4in-brass-flywheel")).require("inertia")
    print(drive.spin_up(inertia_kg_m2=inertia, to_rpm=4000).seconds)
    slowed = rpm_after_energy(inertia_kg_m2=inertia, rpm=4000, energy_j=24)
    print(drive.spin_up(inertia_kg_m2=inertia, from_rpm=slowed, to_rpm=4000).seconds)

Inertia is in kg-m^2 about the axis of rotation. Losses to air and to slipping contact are not included, so
measure the real speed drop and correct the model.
"""

from __future__ import annotations

import math
from collections.abc import Iterable
from dataclasses import dataclass

import numpy as np

from frccad.calc.beams import Number, derived, known, missing
from frccad.calc.motors import Motion, MotorCurve, OverloadError, time_to_speed
from frccad.catalog.registry import component
from frccad.core.part import LOD, Part, Representation
from frccad.units import rad_s_to_rpm, rpm_to_rad_s
from frccad.values import Sourced


@dataclass(frozen=True, slots=True)
class Drive:
    """Motors turning a mechanism through a reduction. Shared by flywheels, elevators and arms.

    ``ratio`` is motor turns per output turn: 5 for a 5:1 gearbox. ``motor`` holds how many motors there are.
    ``efficiency`` is your estimate for the whole train. It has no default, because it changes every answer
    and REV publishes none. ``rotor_inertia_kg_m2`` is for one motor. When it is left out and the catalog does
    not have it, times are too short and say so in their ``notes``, and impact energies are unknown.
    """

    motor: MotorCurve
    ratio: float
    efficiency: float
    current_limit_a: float
    rotor_inertia_kg_m2: float | None = None

    def __post_init__(self) -> None:
        if self.ratio <= 0 or self.current_limit_a <= 0:
            raise ValueError("ratio and current limit must be positive")
        if not 0 < self.efficiency <= 1:
            raise ValueError("efficiency is a fraction, such as 0.85")

    def torque_nm(self, output_rpm: float = 0.0) -> float:
        """The most torque available at the output while it turns at ``output_rpm``.

        Negative above the no-load speed: a load that turns the motor faster than that is braked, along the
        same straight line that the motor drives on, and friction helps.
        """
        over = output_rpm * self.ratio - self.motor.top_speed_rpm
        if over > 0:
            return -over / self._rpm_per_nm * self.ratio / self.efficiency
        at_motor = self.motor.torque_at(output_rpm * self.ratio, self.current_limit_a)
        return at_motor * self.ratio * self.efficiency

    @property
    def _rpm_per_nm(self) -> float:
        """Speed that all motors together lose for each N-m, at full voltage."""
        return self.motor.free_speed_rpm / (self.motor.stall_torque_nm * self.motor.count)

    def amps_each(self, output_torque_nm: float) -> float:
        """Current in each motor to give a torque at the output, with friction working against the motor.

        More than the current limit means that this drive cannot do it. ``OverloadError`` means that no limit
        would be enough.
        """
        return self.motor.current_at(abs(output_torque_nm) / (self.ratio * self.efficiency))

    def top_rpm(self, load_torque_nm: float = 0.0) -> float:
        """The steady output speed where the motors just balance a load. 0 when they cannot move it.

        A negative load pushes the way the drive turns, so it settles a little above the no-load speed.
        """
        if self.torque_nm() <= load_torque_nm:
            return 0.0
        if load_torque_nm < 0:
            braked = -load_torque_nm * self.efficiency / self.ratio
            return (self.motor.top_speed_rpm + braked * self._rpm_per_nm) / self.ratio
        needed = load_torque_nm / (self.ratio * self.efficiency)
        return self.motor.speed_at(needed, self.current_limit_a) / self.ratio

    def spin_up(
        self, *, inertia_kg_m2: float, to_rpm: float, from_rpm: float = 0.0, load_torque_nm: float = 0.0
    ) -> Motion:
        """Time for a load to speed up, pushing at the current limit. Speeds and torque are at the output.

        Use it for recovery too, with ``from_rpm`` the speed just after a shot.
        """
        if load_torque_nm < 0 and to_rpm > (top := self.top_rpm(load_torque_nm)):
            raise OverloadError(
                f"the load helps, but the motors brake it at {top:.0f} rpm, so it never reaches "
                f"{to_rpm:.0f} rpm. Use a lower ratio"
            )
        return time_to_speed(
            self.motor,
            inertia_kg_m2=inertia_kg_m2,
            ratio=self.ratio,
            speed_rpm=to_rpm,
            efficiency=self.efficiency,
            load_torque_nm=load_torque_nm,
            current_limit_a=self.current_limit_a,
            start_rpm=from_rpm,
            rotor_inertia_kg_m2=self.rotor_inertia_kg_m2,
        )

    def rotor_at_output(self) -> tuple[float, tuple[str, ...]]:
        """(the rotors' inertia as felt at the output, notes). It grows with the square of the ratio."""
        rotor = self.rotor_inertia_kg_m2
        if rotor is None:
            rotor = component(self.motor.motor).value("rotor_inertia").value
        if rotor is None:
            return 0.0, (
                f"the rotor inertia of {self.motor.motor} is not published, so it is left out and the real "
                f"move is slower. At {self.ratio:g}:1 it counts {self.ratio**2:.0f} times. Measure it, or "
                "pass rotor_inertia_kg_m2",
            )
        return self.motor.count * rotor * self.ratio**2, ()


# Inertia --------------------------------------------------------------------------------------------


def ring_inertia(*, mass_kg: Number, outer_diameter: float, inner_diameter: float = 0.0) -> Sourced:
    """A uniform disc, tube or ring about its own axis: m (R^2 + r^2) / 2, in kg-m^2."""
    if not 0 <= inner_diameter < outer_diameter:
        raise ValueError("the inner diameter must be smaller than the outer one")
    if gap := missing(mass_kg):
        return Sourced.unknown(f"mass is unknown: {gap.note}" if gap.note else "mass is unknown")
    squares = ((outer_diameter / 2000) ** 2 + (inner_diameter / 2000) ** 2) / 2
    return derived(known(mass_kg, "mass") * squares, "uniform disc or ring", mass_kg)


def inertia_of(part: Part) -> Sourced:
    """A part's inertia about its own ``axis`` or ``bore``, in kg-m^2.

    Wheels and rollers give their own value. Any other part is taken as its mass spread evenly through its
    modelled shape, which is only an estimate when that shape is simplified.
    """
    own = getattr(part, "inertia", None)
    if own is not None:
        return own()
    table = part.interfaces()
    line = table.get("axis") or table.get("bore")
    if line is None:
        return Sourced.unknown(f"{part.description} has no 'axis' or 'bore' to turn about")
    mass = part.mass_properties().mass
    if mass.value is None:
        return Sourced.unknown(f"the mass of {part.description} is unknown")
    body = part.shape()
    c = body.center()
    axis = np.array(line.frame.z_axis)
    arm = np.array([c.X, c.Y, c.Z]) - np.array(line.frame.origin)
    away = float(arm @ arm - (arm @ axis) ** 2)
    per_volume = float(axis @ np.array(body.matrix_of_inertia) @ axis) / body.volume + away
    value = mass.value * per_volume * 1e-6
    if part.representation(LOD.MECHANICAL) is Representation.EXACT:
        return derived(value, "mass spread through the exact shape", mass)
    note = f"{part.description}: mass spread through a simplified shape"
    return derived(value, note, mass, Sourced.estimated(value, note))


def total_inertia(inertias: Iterable[Number]) -> Sourced:
    """The sum for everything on one shaft. Unknown when any of them is unknown."""
    items = list(inertias)
    if gap := missing(*items):
        return Sourced.unknown(gap.note)
    return derived(sum(known(i, "inertia") for i in items), f"sum of {len(items)} parts", *items)


def reflected_inertia(inertia_kg_m2: Number, *, speed_ratio: float) -> Sourced:
    """Inertia as felt at another shaft: J x ratio^2, where ratio is this part's speed over that shaft's.

    A rotor behind a 5:1 gearbox feels 25 times heavier at the output.
    """
    if gap := missing(inertia_kg_m2):
        return Sourced.unknown(gap.note)
    return derived(
        known(inertia_kg_m2, "inertia") * speed_ratio**2, "scaled by speed ratio squared", inertia_kg_m2
    )


# Energy and time ------------------------------------------------------------------------------------


def energy_j(*, inertia_kg_m2: float, rpm: float) -> float:
    """Energy stored in a spinning mass: J w^2 / 2."""
    return inertia_kg_m2 * rpm_to_rad_s(rpm) ** 2 / 2


def rpm_after_energy(*, inertia_kg_m2: float, rpm: float, energy_j: float) -> float:
    """Speed after giving away some energy. For a shot this is the best case.

    A wheel that slips on the piece gives up about twice as much: see ``rollers.theoretical_shot``.
    """
    left = rpm_to_rad_s(rpm) ** 2 - 2 * energy_j / inertia_kg_m2
    if left < 0:
        raise ValueError(f"{energy_j:.1f} J is more than this flywheel stores at {rpm:.0f} rpm")
    return rad_s_to_rpm(math.sqrt(left))


# Speed limits ---------------------------------------------------------------------------------------


def rim_speed_m_s(*, diameter: float, rpm: float) -> float:
    """Speed of the outside surface."""
    return math.pi * diameter / 1000 * rpm / 60


def spin_stress_mpa(*, diameter: float, rpm: float, density_kg_m3: Number) -> Sourced:
    """Upper bound on the stress that spinning puts in a wheel made of one material: density x rim speed^2.

    Exact for a thin rim, and more than a uniform disc of any bore sees. It says nothing about spokes, a
    bonded tread, printed layers pulling apart or a loose bolt, so it does not replace a maker's speed limit.
    """
    if gap := missing(density_kg_m3):
        return Sourced.unknown(gap.note)
    v = rim_speed_m_s(diameter=diameter, rpm=rpm)
    return derived(
        known(density_kg_m3, "density") * v * v * 1e-6, "thin rim, density x speed^2", density_kg_m3
    )


@dataclass(frozen=True, slots=True)
class SpinDuty:
    """How fast a shaft with wheels turns, declared so that validation can check wheel speed limits::

        declare(shooter, SpinDuty(shaft="shaft", speed_rpm=4500))

    ``speed_rpm`` is the fastest it can ever go, so use free speed if software alone holds it back. Give
    ``tested_rpm`` only after the team has really spun the finished assembly that fast behind a guard: it
    stands in for a speed limit the maker does not publish. ``flywheel`` is False for intakes and conveyors.
    """

    shaft: str
    speed_rpm: float
    tested_rpm: float | None = None
    flywheel: bool = True
