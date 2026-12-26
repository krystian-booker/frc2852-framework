"""What each motor turns, how fast, and which parts turn together. Found from the power model.

The framework's joints cover arms and slides. A roller has none: that its shaft turns follows from its
bearings and its belt. This module finds those shafts, and follows each motor through its gearbox, belts,
chains and gears to what it moves. :func:`frccad.sim.mechanism.mechanism` uses it.
"""

from __future__ import annotations

import math
from collections.abc import Iterator, Mapping
from dataclasses import dataclass, field

import numpy as np

from frccad.catalog.registry import component
from frccad.checks.context import Context
from frccad.checks.gearbox import gearboxes
from frccad.checks.power import (
    ON_LINE,
    ON_LINE_TILT,
    End,
    Line,
    PowerModel,
    is_bearing,
    power_model,
)
from frccad.core.assembly import Joint, Placed
from frccad.core.frames import Frame, Vec3
from frccad.parts.collars import ToothedWheel
from frccad.parts.fasteners import HARDWARE
from frccad.parts.planetary import PlanetaryGearbox
from frccad.select.gearbox import team_stage_efficiency, train_efficiency
from frccad.values import MissingDataError


@dataclass(eq=False)
class Turning:
    """Parts that turn as one on bearings. ``axis`` has Z along the shaft, in robot coordinates at home."""

    name: str
    parts: frozenset[str]
    axis: Frame
    moves_with: tuple[str, ...]
    is_load: bool


@dataclass(frozen=True, slots=True)
class Reach:
    """One thing that a motor moves: a design joint, or a :class:`Turning` by name."""

    name: str
    turns: float  # of the motor, for each turn of this. Negative when it turns the other way about its Z axis


@dataclass(eq=False)
class Train:
    """One motor and everything it turns, nearest first."""

    motor: str
    efficiency: float
    reaches: list[Reach] = field(default_factory=list)
    between: list[tuple[Turning, float]] = field(default_factory=list)  # drive shafts, with motor turns each


@dataclass(eq=False)
class Trains:
    turning: dict[str, Turning] = field(default_factory=dict)  # wheels and rollers, by name
    motors: list[Train] = field(default_factory=list)
    problems: list[str] = field(default_factory=list)


def find_trains(ctx: Context, axes: Mapping[str, Frame]) -> Trains:
    """``axes`` holds the frame of each design joint, in robot coordinates at home."""
    return _Finder(ctx, axes).find()


class _Finder:
    def __init__(self, ctx: Context, axes: Mapping[str, Frame]) -> None:
        self.model: PowerModel = power_model(ctx)
        self.axes = axes
        self.joints: dict[str, Joint] = ctx.assembly.joints()
        self.boxes: dict[str, PlanetaryGearbox] = dict(gearboxes(ctx.assembly))
        self.parts: dict[str, Placed] = self.model.parts
        self.units: dict[str, frozenset[str]] = {}
        for motor in (p for p in self.parts if self.model.categories[p] == "motor"):
            inside = [set(u) for u in self.model._power_units() if motor in u]
            self.units[motor] = frozenset({motor}.union(*inside))
        self.solid = self._solid_links()
        self.groups: dict[str, frozenset[str]] = {}
        self.out = Trains()

    def _solid_links(self) -> dict[str, set[str]]:
        """Which parts turn as one: the torque links without belts, gear meshes and insides of gearboxes."""
        cut = {frozenset((k.a.path, k.b.path)) for k in self.model.meshes}
        loops = {run.path for run in self.model.loops}
        inside = frozenset().union(*self.units.values())
        out: dict[str, set[str]] = {}
        for a, others in self.model.torque_links().items():
            out[a] = {
                b for b in others
                if not {a, b} & loops and not {a, b} & inside and frozenset((a, b)) not in cut
            }  # fmt: skip
        return out

    def group(self, path: str) -> frozenset[str]:
        if path not in self.groups:
            seen, todo = {path}, [path]
            while todo:
                new = self.solid.get(todo.pop(), set()) - seen
                seen |= new
                todo.extend(new)
            whole = frozenset(seen)
            self.groups |= dict.fromkeys(whole, whole)
        return self.groups[path]

    def find(self) -> Trains:
        for motor in self.units:
            self._follow(motor)
        reached = {p for t in self.out.turning.values() for p in t.parts}
        for line in self.model.lines:  # rollers that nothing drives still turn on their bearings
            if line.path in reached or line.fixed or "dead-axle" in line.tags:
                continue
            group = self.group(line.path)
            bearings = any(is_bearing(r.part) for r in line.riders)
            if bearings and not self._not_round(group, line.frame) and self._is_load(group):
                self._turning(group, line.frame)
        return self.out

    # From one motor outward ---------------------------------------------------------------------------------

    def _follow(self, motor: str) -> None:
        unit = self.units[motor]
        found = self._gearing(motor)
        if found is None:
            return
        turns, efficiency = found
        train = Train(motor, efficiency)
        # The direction in which each group turns is kept as a vector, because two shafts of one belt may
        # point opposite ways. Motor turns are counted along the gearbox's output shaft.
        todo: list[tuple[frozenset[str], Frame, Vec3, float]] = []
        for path in sorted(unit):
            line = next((k for k in self.model.lines if k.path == path), None)
            for other in sorted(self.model.torque_links()[path] - unit):
                if self.model.categories[other] == "swerve_module":
                    self.out.problems.append(f"{motor} is in {other}: swerve modules are not modelled yet")
                    return
                axis = line.frame if line else self._axis(self.group(other), other)
                if axis is None:
                    continue
                todo.append((self.group(other), axis, axis.z_axis, turns))
        seen: dict[frozenset[str], float] = {}
        while todo:
            group, axis, way, n = todo.pop(0)
            if group in seen:
                if abs(abs(seen[group]) - abs(n)) > 1e-6 * abs(n):
                    self.out.problems.append(
                        f"{motor} reaches {min(group)} by two paths with different ratios, "
                        f"{abs(seen[group]):.4g} and {abs(n):.4g}: the drive would lock. Change a pulley, "
                        "sprocket or gear"
                    )
                continue
            seen[group] = n
            self._arrive(train, motor, group, axis, way, n)
            todo += self._onward(group, way, n)
        if not train.reaches:
            self.out.problems.append(
                f"{motor} moves nothing that the model knows of. Give what it moves a Joint, or tag it 'load'"
            )
            return
        self.out.motors.append(train)

    def _gearing(self, motor: str) -> tuple[float, float] | None:
        """(motor turns for each output turn, efficiency), negative when the output turns the other way."""
        for path, box in self.boxes.items():
            if motor.startswith(f"{path}/"):
                stage = team_stage_efficiency().require("stage efficiency")
                same = box.spec.turns_same_way
                return box.spec.ratio * (1 if same else -1), train_efficiency(box.spec, stage)
        geared = [p for p in self.units[motor] if self.model.categories[p] in ("gearbox", "gear_stage")]
        if geared:
            self.out.problems.append(
                f"the ratio of {geared[0]} is unknown, so what {motor} moves has no motor. Use MaxPlanetary"
            )
            return None
        return 1.0, 1.0

    def _arrive(
        self, train: Train, motor: str, group: frozenset[str], axis: Frame, way: Vec3, n: float
    ) -> None:
        joint = self._joint_of(group, axis, self.parts[motor].moves_with)
        if joint is not None:
            train.reaches.append(Reach(joint, n * _sign(way, self.axes[joint].z_axis)))
            return
        if odd := self._not_round(group, axis):
            self.out.problems.append(
                f"{motor} turns {min(group)}, which is fixed to {odd}. Nothing says that {odd} may turn: "
                "give the join it turns on a joint=Joint(...)"
            )
            return
        turning = self._turning(group, axis)
        signed = n * _sign(way, turning.axis.z_axis)
        if turning.is_load:
            train.reaches.append(Reach(turning.name, signed))
        else:
            train.between.append((turning, signed))

    def _onward(
        self, group: frozenset[str], way: Vec3, n: float
    ) -> Iterator[tuple[frozenset[str], Frame, Vec3, float]]:
        """The groups that this one drives through its belts, chains and gears."""
        for run in self.model.loops:
            for i in (i for i, e in enumerate(run.ends) if e.path in group):
                mine = run.teeth(i)
                for j, end in enumerate(run.ends):
                    teeth = run.teeth(j)
                    if end.path in group or mine is None or teeth is None:
                        continue
                    back = -1 if run.wheels[i].outside != run.wheels[j].outside else 1
                    yield self.group(end.path), end.own_frame, _times(way, back), n * teeth / mine
        for link in self.model.meshes:
            for near, far in ((link.a, link.b), (link.b, link.a)):
                if near.path in group and far.path not in group:
                    yield self.group(far.path), far.own_frame, _times(way, -1), n * _teeth(far) / _teeth(near)

    # What a group is ----------------------------------------------------------------------------------------

    def _axis(self, group: frozenset[str], entry: str) -> Frame | None:
        """The line a group turns about: its shaft, or else the bore or pitch circle of the part driven."""
        for line in self.model.lines:
            if line.path in group and not line.fixed:
                return line.frame
        ends = (i.frame for i in self.parts[entry].part.interfaces().values() if i.is_axial)
        return next((self.parts[entry].frame @ f for f in ends), None)

    def _joint_of(self, group: frozenset[str], axis: Frame, stator: tuple[str, ...]) -> str | None:
        """The design joint, between the motor and this group, that the group turns about."""
        for path in group:
            for joint in self.parts[path].moves_with:
                if joint not in stator and self.joints[joint].kind == "revolute":
                    off, tilt = self.axes[joint].axis_offset(axis)
                    if off <= ON_LINE and tilt <= ON_LINE_TILT:
                        return joint
        return None

    def _not_round(self, group: frozenset[str], axis: Frame) -> str:
        """A part in the group with no shaft or bore on the axis, or nothing."""
        for path in sorted(group):
            p = self.parts[path]
            lines = (p.frame @ i.frame for i in p.part.interfaces().values() if i.is_axial)
            if not any(off <= ON_LINE and tilt <= ON_LINE_TILT for off, tilt in map(axis.axis_offset, lines)):
                return path
        return ""

    def _is_load(self, group: frozenset[str]) -> bool:
        return any(
            self.model.is_load(self.parts[p]) or self.model.categories[p] in ("wheel", "roller", "flywheel")
            for p in group
        )

    def _turning(self, group: frozenset[str], axis: Frame) -> Turning:
        """The group with everything loose that turns with it: spacers, collars and screws."""
        lines = [k for k in self.model.lines if k.path in group]
        name = lines[0].path if lines else min(group)
        if name not in self.out.turning:
            whole = set(group)
            for line in lines:
                whole |= {r.path for r in line.riders if self._goes_along(line, r.path, r.part)}
                axis = line.frame
            for path, p in self.parts.items():
                if isinstance(p.part, HARDWARE):
                    held = {k.other(path).path for k in self.model.by_part[path]}
                    if held and held <= whole:
                        whole.add(path)
            chain = self.parts[min(group)].moves_with
            self.out.turning[name] = Turning(name, frozenset(whole), axis, chain, self._is_load(group))
        return self.out.turning[name]

    def _goes_along(self, line: Line, path: str, part: object) -> bool:
        rider = next(r for r in line.riders if r.path == path)
        loose = not is_bearing(rider.part) and not self.model.is_powered(path)
        return loose and line.engaged(rider) > 0 and len(self.group(path)) == 1


def _sign(a: Vec3, b: Vec3) -> int:
    return 1 if float(np.dot(a, b)) >= 0 else -1


def _times(way: Vec3, sign: int) -> Vec3:
    return way[0] * sign, way[1] * sign, way[2] * sign


def _teeth(end: End) -> int:
    if not isinstance(end.part, ToothedWheel):
        raise MissingDataError("number of teeth", end.path)
    return end.part.count


def rotor_inertia(motor: str) -> float | None:
    """Of one motor, in kg-m^2. None when nobody publishes it."""
    value = component(motor).value("rotor_inertia").value
    return None if value is None or not math.isfinite(value) else value
