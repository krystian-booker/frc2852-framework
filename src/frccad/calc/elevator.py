"""Elevator lifting force, holding current and travel time, for cascade and continuous rigging.

A two-stage cascade on two motors, with a constant-force spring helping each stage::

    from frccad.calc.elevator import Elevator, Stage, lift, travel_time
    from frccad.calc.flywheel import Drive
    from frccad.calc.motors import MotorCurve

    elevator = Elevator(
        stages=(Stage(mass_kg=2.5, travel=600, spring_n=26), Stage(mass_kg=6, travel=600, spring_n=26)),
        rigging="cascade", drum_diameter=38.1,
    )
    motors = MotorCurve.from_catalog("rev.neo-vortex", count=2)
    drive = Drive(motors, ratio=6, efficiency=0.85, current_limit_a=40)
    print(lift(elevator, drive).hold_amps_each, travel_time(elevator, drive).seconds)

List the moving stages from the lowest up. The last one is the carriage, with everything that rides on it.

* **Cascade**: every stage moves at once. With two moving stages the carriage goes twice as fast and as far as
  the rope, so its weight counts twice at the drum.
* **Continuous**: one rope runs through every stage. The carriage moves as fast as the rope, and the stages
  move one after another, lightest load first.

Rope stretch, bearing friction beyond ``efficiency`` and battery sag are ignored.
"""

from __future__ import annotations

import math
from collections.abc import Callable, Iterator
from dataclasses import dataclass
from typing import Literal

import numpy as np

from frccad.calc.flywheel import Drive
from frccad.calc.motors import Motion
from frccad.units import STANDARD_GRAVITY, rad_s_to_rpm, rpm_to_rad_s


@dataclass(frozen=True, slots=True)
class Stage:
    """One moving stage. ``travel`` (mm) is measured against the stage below it.

    ``spring_n`` is the lift from constant-force springs that act between it and the stage below, all added
    together.
    """

    mass_kg: float
    travel: float
    spring_n: float = 0.0


@dataclass(frozen=True, slots=True)
class Phase:
    """One part of the travel. Cascade elevators have a single phase; continuous ones have one per stage."""

    moves: str
    carriage_travel: float  # mm
    carriage_per_rope: float  # carriage speed divided by rope speed
    rope_force_n: float  # to hold still; negative means the springs lift it on their own
    rope_mass_kg: float  # inertia as felt by the rope
    slack_braking_m_s2: float  # how hard the rope may slow down before a stage floats up off its own rope


@dataclass(frozen=True, slots=True)
class Elevator:
    """``drum_diameter`` is where the rope, belt or chain pulls: barrel plus rope, or a pitch diameter.

    ``pulls_down`` is True for a closed belt or chain loop, or when a second rope pulls the carriage down. A
    single lifting rope cannot push, so only gravity slows the carriage on the way up. In a cascade each stage
    hangs on its own rope, and the highest one is the first to float.
    """

    stages: tuple[Stage, ...]
    rigging: Literal["cascade", "continuous"]
    drum_diameter: float
    pulls_down: bool = False

    def __post_init__(self) -> None:
        if not self.stages or self.drum_diameter <= 0:
            raise ValueError("an elevator needs at least one moving stage and a drum diameter")
        if self.rigging not in {"cascade", "continuous"}:
            raise ValueError("rigging is 'cascade' or 'continuous'")
        travels = [s.travel for s in self.stages]
        if min(travels) <= 0 or min(s.mass_kg for s in self.stages) <= 0:
            raise ValueError("every stage needs a positive mass and travel")
        if self.rigging == "cascade" and max(travels) - min(travels) > 1:
            raise ValueError(
                f"cascade stages all travel the same distance, but these differ: {travels}; "
                "use the shortest for all of them"
            )

    @property
    def travel(self) -> float:
        """Full carriage travel in mm."""
        return sum(s.travel for s in self.stages)

    @property
    def rope_travel(self) -> float:
        """How much rope the drum takes in from bottom to top."""
        return self.stages[0].travel if self.rigging == "cascade" else self.travel

    def phases(self) -> tuple[Phase, ...]:
        """What the drum feels, in the order that the stages move going up."""
        g = STANDARD_GRAVITY
        if self.rigging == "cascade":
            steps = list(enumerate(self.stages, start=1))
            force = sum(k * s.mass_kg * g - s.spring_n for k, s in steps)
            mass = sum(k * k * s.mass_kg for k, s in steps)
            # Stage k slows at k times the rope's rate, which takes load off its rope and those below it.
            relief = [sum((k - i) * k * s.mass_kg for k, s in steps[i:]) for i in range(len(steps))]
            braking = min(n / r for n, r in zip(self.cascade_rope_loads_n(), relief, strict=True))
            return (Phase("all stages", self.travel, float(len(steps)), force, mass, braking),)
        out = []
        for i, stage in enumerate(self.stages):
            lifted = sum(s.mass_kg for s in self.stages[i:])
            name = "carriage" if i == len(self.stages) - 1 else f"stage {i + 1} and all above it"
            force = lifted * g - stage.spring_n
            out.append(Phase(name, stage.travel, 1.0, force, lifted, force / lifted))
        return tuple(sorted(out, key=lambda p: p.rope_force_n))

    def cascade_rope_loads_n(self) -> tuple[float, ...]:
        """Steady tension in each stage's own lifting rope. The first is the one on the drum.

        Rope k lifts stage k from the stage below, so it carries that stage once, the next one twice, and so
        on. Speeding up, and hitting a stop, add to this.
        """
        if self.rigging != "cascade":
            raise ValueError("continuous rigging has one rope; read rope_force_n from phases()")
        g = STANDARD_GRAVITY
        return tuple(
            sum(k * s.mass_kg * g - s.spring_n for k, s in enumerate(self.stages[i:], start=1))
            for i in range(len(self.stages))
        )


@dataclass(frozen=True, slots=True)
class Lift:
    """How a drive copes with an elevator, at the heaviest phase of the travel."""

    hold_amps_each: float
    drum_torque_nm: float  # to hold still, negative to hold down. A brake on the motor needs this / ratio
    stall_rope_force_n: float  # at the current limit
    force_margin: float  # stall force over holding force
    accel_m_s2: float  # of the carriage, from rest, at the current limit
    top_speed_m_s: float  # of the carriage, steady, going up
    notes: tuple[str, ...] = ()  # what was left out, and what rises by itself. Read them first


def lift(elevator: Elevator, drive: Drive) -> Lift:
    """Holding current, spare force and top speed. The drum turns with the drive's output."""
    r = elevator.drum_diameter / 2000
    phases = elevator.phases()
    worst = max(phases, key=lambda p: abs(p.rope_force_n))
    stall = drive.torque_nm() / r
    rotor, notes = drive.rotor_at_output()
    rotors = rotor / r**2  # as a mass on the rope
    return Lift(
        hold_amps_each=drive.amps_each(worst.rope_force_n * r),
        drum_torque_nm=worst.rope_force_n * r,
        stall_rope_force_n=stall,
        force_margin=stall / abs(worst.rope_force_n) if worst.rope_force_n else math.inf,
        accel_m_s2=min(
            (stall - p.rope_force_n) / (p.rope_mass_kg + rotors) * p.carriage_per_rope for p in phases
        ),
        top_speed_m_s=min(
            rpm_to_rad_s(drive.top_rpm(p.rope_force_n * r)) * r * p.carriage_per_rope for p in phases
        ),
        notes=(*notes, *_rising(elevator)),
    )


def _rising(elevator: Elevator) -> Iterator[str]:
    """A warning for everything that the springs push up when the motors are off."""
    down = [(p.moves, p.rope_force_n) for p in elevator.phases()]
    if elevator.rigging == "cascade" and not elevator.pulls_down:
        names = [f"stage {i}" for i in range(2, len(elevator.stages))] + ["carriage"]
        down += zip(names, elevator.cascade_rope_loads_n()[1:], strict=False)
    held = "the drive must hold it down" if elevator.pulls_down else "a lifting rope cannot hold it down"
    for name, force in down:
        if force < 0:
            yield (
                f"the springs beat the weight by {-force:.0f} N ({name}), so it rises when the motors are "
                f"off, and {held}. Use weaker springs, or lock it"
            )


def travel_time(elevator: Elevator, drive: Drive, *, top_speed_m_s: float = math.inf) -> Motion:
    """The shortest time from the bottom to a stop at the top, at the current limit throughout.

    ``top_speed_m_s`` caps the carriage speed, as software would. The real move is slower than this.
    """
    r = elevator.drum_diameter / 2000
    phases = elevator.phases()
    rotor, notes = drive.rotor_at_output()
    rotors = rotor / r**2
    ends, total = [], 0.0
    for p in phases:
        total += p.carriage_travel / 1000 / p.carriage_per_rope
        ends.append(total)

    def at(s: float) -> Phase:
        return next((p for p, end in zip(phases, ends, strict=True) if s <= end), phases[-1])

    def speed_up(s: float, v: float) -> float:
        p = at(s)
        return (drive.torque_nm(rad_s_to_rpm(v / r)) / r - p.rope_force_n) / (p.rope_mass_kg + rotors)

    def slow_down(s: float) -> float:
        p = at(s)
        if elevator.pulls_down:
            return (p.rope_force_n + drive.torque_nm() / r) / (p.rope_mass_kg + rotors)
        return p.slack_braking_m_s2  # the rope is slack, so the motors play no part

    seconds, peak = fastest(total, speed_up, slow_down, top_speed_m_s / phases[0].carriage_per_rope)
    return Motion(seconds, rad_s_to_rpm(peak / r), notes)


def trapezoid_seconds(*, distance: float, top_speed_m_s: float, accel_m_s2: float) -> float:
    """Time for a move of ``distance`` mm that speeds up and slows down at the same rate."""
    d, v, a = distance / 1000, top_speed_m_s, accel_m_s2
    if min(d, v, a) <= 0:
        raise ValueError("distance, speed and acceleration must be positive")
    return d / v + v / a if d >= v * v / a else 2 * math.sqrt(d / a)


def fastest(
    distance: float,
    speed_up: Callable[[float, float], float],
    slow_down: Callable[[float], float],
    top_speed: float = math.inf,
    steps: int = 2000,
) -> tuple[float, float]:
    """(shortest time, highest speed) to cover ``distance``, starting and ending at rest.

    Any units will do, as long as they agree.

    ``speed_up(position, speed)`` and ``slow_down(position)`` give the acceleration available. The speed is
    found going forwards at full power, then cut back so that it can stop in time.
    """
    if not distance >= 0:
        raise ValueError(f"the distance must be zero or more, not {distance:g}")
    if distance == 0:
        return 0.0, 0.0
    s = np.linspace(0.0, distance, steps + 1)
    ds = distance / steps
    v2 = np.zeros(steps + 1)
    for i in range(steps):
        now = math.sqrt(v2[i])
        a = speed_up(float(s[i]), now)
        then = math.sqrt(max(v2[i] + 2 * a * ds, 0.0))
        if a * speed_up(float(s[i]), then) < 0:  # the step jumps over the steady speed, so end it there
            for _ in range(30):
                middle = (now + then) / 2
                now, then = (middle, then) if a * speed_up(float(s[i]), middle) > 0 else (now, middle)
        v2[i + 1] = min(then, top_speed) ** 2
        if v2[i + 1] <= 0:
            raise ValueError(
                f"the drive stalls {s[i] / distance:.0%} of the way; add ratio, motors, current or springs"
            )
    v2[-1] = 0.0
    for i in range(steps, 0, -1):
        b = slow_down(float(s[i]))
        if b <= 0:
            raise ValueError(
                "nothing can slow this down before the end; add ratio, motors or current, or a rope or loop "
                "that pulls back"
            )
        v2[i - 1] = min(v2[i - 1], v2[i] + 2 * b * ds)
    v = np.sqrt(v2)
    return float((2 * ds / (v[:-1] + v[1:])).sum()), float(v.max())
