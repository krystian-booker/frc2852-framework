"""Checks on loads and speed: shaft strength, bearings, wheel speed and tipping.

They can only judge what the design declares, because nothing in the geometry says how hard a chain pulls.
Declare the loads on the assembly that owns the shaft, once, where the mechanism is generated::

    from frccad.calc.flywheel import SpinDuty
    from frccad.calc.shafts import PartLoad, ShaftDuty, declare, pull
    from frccad.calc.stability import Stance

    fy, fz = pull(4.0, diameter=60, toward=(0, 1))
    declare(roller, ShaftDuty(
        shaft="shaft", speed_rpm=1800, max_deflection_mm=0.5,
        loads=(PartLoad("pulley", force=(0, fy, fz), torque_nm=4.0),
               PartLoad("wheel", force=(0, -60, 0), torque_nm=-4.0)),
    ))
    declare(shooter, SpinDuty(shaft="shaft", speed_rpm=4500))
    declare(robot, Stance.rectangle(length=520, width=520, grip=1.1))

Then ``validate(robot, only=["performance"])``. The declarations are found inside subassemblies too. Shafts
and roller tubes without declared loads are named in the report, so nobody mistakes silence for a pass.
"""

from __future__ import annotations

import math
from collections.abc import Iterator, Mapping
from dataclasses import dataclass
from typing import Any

import numpy as np

from frccad.calc.bearings import Rating, life_hours, static_margin
from frccad.calc.flywheel import SpinDuty, rim_speed_m_s
from frccad.calc.shafts import (
    PartLoad,
    ShaftDuty,
    ShaftLoad,
    ShaftResult,
    Span,
    analyse_shaft,
    declared,
    spans_of,
)
from frccad.calc.stability import Stance, centre_of_mass, tipping
from frccad.catalog.registry import catalog
from frccad.checks.context import Context
from frccad.checks.findings import Finding, Method, check, error, info, unresolved, warning
from frccad.checks.geometry import End, listed
from frccad.checks.structure import joins_of
from frccad.core.assembly import Assembly, Joint, Placed
from frccad.core.frames import Frame, Vec3
from frccad.core.interfaces import Bore, Shaft
from frccad.core.part import Mirrored, Part
from frccad.parts.bearings import Bearing
from frccad.parts.rollers import RollerTube, TubeSpacer
from frccad.parts.stock import HexShaft, Plate, RectTube
from frccad.parts.wheels import Wheel
from frccad.values import MissingDataError, Sourced

SECOND_BEARING = "a second bearing"
THRUST = 1.0  # N along the shaft before the report mentions it
HOLDS_SHAFTS = {"bearing", "gearbox", "motor"}  # a gearbox socket holds a shaft as a bearing does
STOPS_TURNING = {
    "bearing",
    "belt",
    "chain",
    "motor",
    "gearbox",
}  # what is past these may turn at another speed


class SetupError(ValueError):
    """The declaration does not fit the assembly. The message says what to change."""


# Finding what is on a shaft ---------------------------------------------------------------------------------


@dataclass(frozen=True, slots=True)
class Seat:
    """A part on a shaft. ``at`` is the middle of the part, in mm from the shaft's start."""

    path: str
    part: Part
    at: float


@dataclass
class Mounted:
    """One shaft in the finished assembly, with the line it turns about."""

    ctx: Context
    prefix: str
    path: str
    part: Part
    frame: Frame  # the shaft's axis in the coordinates of the whole assembly
    owner: Frame  # the declaring assembly in the same coordinates
    length: float

    @classmethod
    def find(cls, ctx: Context, prefix: str, name: str) -> Mounted:
        path = prefix + name
        try:
            part = ctx.assembly.find(path).item
        except KeyError as wrong:
            raise SetupError(f"the declaration names shaft {path!r}: {wrong.args[0]}") from wrong
        if isinstance(part, Assembly):
            raise SetupError(f"{path} is an assembly; name the shaft inside it, such as '{name}/shaft'")
        axes = [i for i in part.interfaces().values() if isinstance(i.spec, Shaft)]
        axis = next((i for i in axes if i.name == "axis"), axes[0] if axes else None)
        if axis is None or not isinstance(axis.spec, Shaft):
            raise SetupError(f"{path} is a {part.description}, which has no shaft interface")
        placed = next(p for p in ctx.parts if p.path == path)
        return cls(ctx, prefix, path, part, placed.frame @ axis.frame, _owner(ctx, prefix), axis.spec.length)

    def along(self, frame: Frame) -> float:
        return self.frame.inverse().point(frame.origin)[2]

    def seat(self, end: End) -> Seat:
        """Where a joined part sits: the middle of its bore, or the plane of its face."""
        placed = next(p for p in self.ctx.parts if p.path == end.path)
        spec = end.interface.spec
        depth = spec.length / 2 if isinstance(spec, (Bore, Shaft)) else 0.0
        return Seat(end.path, end.part, self.along(placed.frame @ end.interface.frame @ Frame.at(z=depth)))

    def neighbours(self) -> Iterator[End]:
        for _, _, moving, fixed in joins_of(self.ctx.assembly):
            if moving.path == self.path:
                yield fixed
            elif fixed.path == self.path:
                yield moving

    def bearings(self) -> list[Seat]:
        """Every bearing and gearbox output joined to the shaft, from start to end."""
        ends = (e for e in self.neighbours() if isinstance(e.interface.spec, Bore))
        found = {e.path: self.seat(e) for e in ends if _category(e.part) in HOLDS_SHAFTS}
        return sorted(found.values(), key=lambda s: s.at)

    def supports(self, duty: ShaftDuty) -> list[Seat]:
        """The named supports, or whatever bearings hold it when none are named."""
        if not duty.supports:
            return self.bearings()
        joined = {e.path: e for e in self.neighbours()}
        out = []
        for name in duty.supports:
            if self.prefix + name not in joined:
                raise SetupError(f"support {self.prefix + name} is not joined to {self.path}; add the join")
            out.append(self.seat(joined[self.prefix + name]))
        return sorted(out, key=lambda s: s.at)

    def load(self, load: PartLoad) -> tuple[ShaftLoad, float]:
        """The load in the shaft's own axes, and the part of it that pushes along the shaft."""
        path = self.prefix + load.part
        placed = next((p for p in self.ctx.parts if p.path == path), None)
        if placed is None:
            raise SetupError(f"the loads on {self.path} name {path!r}, which is not a part of this assembly")
        bores = [i for i in placed.part.interfaces().values() if isinstance(i.spec, Bore)]
        bore = next((i for i in bores if i.name == "bore"), bores[0] if bores else None)
        if bore is None or not isinstance(bore.spec, Bore):
            raise SetupError(f"{path} has no bore, so there is no telling where it loads {self.path}")
        middle = placed.frame @ bore.frame @ Frame.at(z=bore.spec.length / 2)
        x, y, z = self.frame.inverse().point(middle.origin)
        if math.hypot(x, y) > 1.0:
            raise SetupError(f"{path} is {math.hypot(x, y):.0f} mm to the side of {self.path}, not on it")
        world = self.owner.matrix[:3, :3] @ np.array(load.force)
        fx, fy, fz = (float(v) for v in self.frame.matrix[:3, :3].T @ world)
        # Torque is about the shaft's own +Z, so it needs no turning.
        return ShaftLoad(z, fx, fy, load.torque_nm), fz

    def on_it(self, seats: list[Seat], loads: list[ShaftLoad]) -> None:
        for name, at in [*((s.path, s.at) for s in seats), *(("a load", p.at) for p in loads)]:
            if not -0.01 <= at <= self.length + 0.01:
                raise SetupError(
                    f"{name} is at {at:.1f} mm along {self.path}, which is only {self.length:.1f} mm long; "
                    "move it or lengthen the shaft"
                )

    def wheels(self) -> list[tuple[str, Wheel]]:
        """Every catalog wheel that turns with this shaft, straight on it or on a hub, tube or spacer."""
        links: dict[str, list[tuple[str, Part]]] = {}
        for _, join, moving, fixed in joins_of(self.ctx.assembly):
            if join.style == "axis" or isinstance(moving.part, Wheel) or isinstance(fixed.part, Wheel):
                links.setdefault(moving.path, []).append((fixed.path, fixed.part))
                links.setdefault(fixed.path, []).append((moving.path, moving.part))
        found, seen, todo = [], {self.path}, [self.path]
        while todo:
            for path, part in links.get(todo.pop(), ()):
                stops = _category(part) in STOPS_TURNING or isinstance(part, (Plate, RectTube))
                if path in seen or stops:
                    continue
                seen.add(path)
                todo.append(path)
                if isinstance(part, Wheel):
                    found.append((path, part))
        return sorted(found, key=lambda f: f[0])


def _frame_at(ctx: Context, path: str, pose: Mapping[str, float]) -> Frame:
    """Where the node at a path sits in the whole assembly. An empty path is the assembly itself."""
    frame, here, done = Frame.identity(), ctx.assembly, ""
    for name in path.split("/") if path else ():
        node = here.nodes[name]
        frame = frame @ here.locate(node, pose, done)
        if isinstance(node.item, Assembly):
            here, done = node.item, f"{done}{name}/"
    return frame


def _owner(ctx: Context, prefix: str) -> Frame:
    """Where the assembly at a path prefix sits, with every joint at home."""
    return _frame_at(ctx, prefix.rstrip("/"), ctx.poses["home"])


def _category(part: Part) -> str:
    found = catalog().get(part.catalog_id or "")
    return found.category if found else ""


# Solving one declared shaft ---------------------------------------------------------------------------------


@dataclass(frozen=True, slots=True)
class Solved:
    material: str
    supports: list[Seat]
    result: ShaftResult
    thrust_n: float


def _solve(shaft: Mounted, duty: ShaftDuty) -> Solved:
    """Raises ``SetupError`` for a wrong declaration and ``MissingDataError`` for an unknown number."""
    supports = shaft.supports(duty)
    if len(supports) < 2:
        raise MissingDataError(SECOND_BEARING, shaft.path)
    pairs = [shaft.load(p) for p in duty.loads]
    loads = [p for p, _ in pairs]
    shaft.on_it(supports, loads)
    material = duty.material or getattr(shaft.part, "material", None)
    if not material:
        raise MissingDataError("the material (give the duty material=)", shaft.path)
    try:
        spans = spans_of(shaft.part) if duty.section is None else (Span(0.0, shaft.length, duty.section),)
        result = analyse_shaft(spans, material=material, bearings=[s.at for s in supports], loads=loads)
    except ValueError as wrong:
        raise SetupError(f"{shaft.path}: {wrong}") from wrong
    return Solved(material, supports, result, sum(t for _, t in pairs))


def _loaded(duty: ShaftDuty) -> bool:
    return any(any(p.force) or p.torque_nm for p in duty.loads)


def _duties(ctx: Context) -> Iterator[tuple[str, ShaftDuty]]:
    for prefix, _, duty in ctx.examine(list(declared(ctx.assembly, ShaftDuty))):
        yield prefix, duty


def _about(text: Sourced) -> str:
    """Says when a number is not firm."""
    return "" if text.status.is_firm else f" ({text.status.value.replace('_', ' ')} data)"


@check(
    "performance.shaft-strength",
    "Shafts are strong and stiff enough for their declared loads",
    Method.CALCULATION,
    assumes=[
        "the declared loads are the worst steady loads",
        "the shaft really is the alloy named in the design; suppliers do not always say, so ask",
        "bearings are knife edges at the middle of their width, and hold no moment",
        "the output socket of a gearbox holds a shaft as one bearing would",
    ],
    limits=[
        "fatigue, shock, hard stops, keyways and set screw dents are not included",
        "stress peaks at the edges of grooves and drilled holes are not included; the lost material is",
        "a shaft with no declared loads is named, not judged",
        "does not judge how far a shaft may lean in a bearing; the angle is in the finding's data",
    ],
)
def shaft_strength(ctx: Context) -> Iterator[Finding]:
    judged = set()
    for prefix, duty in _duties(ctx):
        judged.add(prefix + duty.shaft)
        try:
            shaft = Mounted.find(ctx, prefix, duty.shaft)
            solved = _solve(shaft, duty)
        except SetupError as wrong:
            yield error(str(wrong), prefix + duty.shaft, fix="correct the ShaftDuty or the assembly")
            continue
        except MissingDataError as gap:
            path = prefix + duty.shaft
            # A shaft in one bearing is not solved, and it is power.shaft-support that reports the bearing.
            alone = gap.what == SECOND_BEARING
            yield unresolved(
                f"the strength of {path} is unknown: {gap}",
                path,
                repeats=("power.shaft-support", path) if alone else (),
            )
            continue
        if _loaded(duty):
            yield from _judge(shaft, duty, solved)
        else:
            yield unresolved(
                f"{shaft.path} has a ShaftDuty without any load, so its strength is unchecked",
                shaft.path,
                fix="add a PartLoad for each part that pushes or turns it",
            )
    silent = [p.path for p in ctx.parts if _is_shaft(p.part) and p.path not in judged]
    if silent:
        yield info(
            f"{len(silent)} shafts or tubes have no declared loads, so their strength is unchecked: "
            f"{listed(silent)}",
            *silent,
            fix="declare a ShaftDuty for each one that carries load",
        )


def _is_shaft(part: Part) -> bool:
    part = part.base if isinstance(part, Mirrored) else part
    return isinstance(part, (HexShaft, RollerTube)) and not isinstance(part, TubeSpacer)


def _judge(shaft: Mounted, duty: ShaftDuty, solved: Solved) -> Iterator[Finding]:
    r = solved.result
    data: dict[str, Any] = {
        "stress_mpa": r.stress_mpa.value,
        "deflection_mm": r.deflection_mm.value,
        "twist_deg": r.twist_deg.value,
        "supports": {
            s.path: {"at_mm": round(b.at, 2), "load_n": round(b.newtons, 1), "lean_deg": b.tilt_deg.value}
            for s, b in zip(solved.supports, r.bearing_loads, strict=True)
        },
    }
    where = shaft.frame.point((0.0, 0.0, r.stress_at))
    stress = f"{r.stress_mpa.require('stress'):.0f} MPa at {r.stress_at:.0f} mm from its start"
    drilled = duty.section is None and any(
        abs(h.x - r.stress_at) <= h.hole.diameter / 2 + 0.5 for h in getattr(shaft.part, "holes", ())
    )
    if drilled:
        stress += ", where a hole is drilled across it,"
    alloy = f"in {solved.material}{_about(r.safety_factor)}"
    factor = r.safety_factor.value
    if factor is None:
        yield unresolved(
            f"{shaft.path} sees {stress}, but {r.safety_factor.note}",
            shaft.path,
            fix="find the real alloy of this shaft from its supplier and add its strength to the catalog",
            at=where,
            data=data,
        )
    elif factor < duty.safety_factor:
        result = "bends for good" if factor < 1 else "has too little margin"
        yield error(
            f"{shaft.path} {result}: {stress} is a safety factor of {factor:.2f} {alloy}",
            shaft.path,
            fix=("move the hole away from the load, or make it smaller; or " if drilled else "")
            + "move the bearings closer to the load, use a stronger shaft, or lower the current limit",
            measured=factor,
            limit=duty.safety_factor,
            at=where,
            data=data,
        )
    else:
        bend = r.deflection_mm.value
        yield info(
            f"{shaft.path} sees {stress}, a safety factor of {factor:.1f} {alloy}"
            + ("" if bend is None else f", and bends {bend:.2f} mm at {r.deflection_at:.0f} mm"),
            shaft.path,
            data=data,
        )
    yield from _judge_bend(shaft, duty, r, data)
    if abs(solved.thrust_n) > THRUST:
        yield unresolved(
            f"the loads push {abs(solved.thrust_n):.0f} N along {shaft.path}, and nothing here checks that",
            shaft.path,
            fix="check by hand that a shoulder, collar or bearing flange takes this force",
        )


def _judge_bend(shaft: Mounted, duty: ShaftDuty, r: ShaftResult, data: dict[str, Any]) -> Iterator[Finding]:
    bend, most = r.deflection_mm.value, duty.max_deflection_mm
    if bend is None:
        yield unresolved(f"how far {shaft.path} bends is unknown: {r.deflection_mm.note}", shaft.path)
        return
    says = f"{shaft.path} bends {bend:.2f} mm at {r.deflection_at:.0f} mm from its start"
    where = shaft.frame.point((0.0, 0.0, r.deflection_at))
    if most is None:
        yield unresolved(
            f"{says}, and its ShaftDuty does not say how much is too much",
            shaft.path,
            fix="give max_deflection_mm: how far it may move before wheels lose their grip or a gap closes",
            measured=bend,
            unit="mm",
            at=where,
            data=data,
        )
    elif bend > most:
        yield error(
            says,
            shaft.path,
            fix="shorten the span between bearings, add support near the load, or use a bigger shaft",
            measured=bend,
            limit=most,
            unit="mm",
            at=where,
            data=data,
        )


# Bearings ---------------------------------------------------------------------------------------------------


@check(
    "performance.shaft-support",
    "Loaded shafts run on exactly two bearings, close to the load",
    Method.EXACT,
    assumes=[
        "every bearing is joined to its shaft with on_shaft, or the supports are named in the duty",
        "the output socket of a gearbox holds a shaft as one bearing would",
    ],
    limits=[
        "looks only at shafts with a declared ShaftDuty",
        "does not know whether the plates that hold the bearings are stiff",
        "power.shaft-support counts bearings too, and is listed instead when both find the same fault",
        "does not check that the shaft cannot slide out endways",
    ],
)
def shaft_support(ctx: Context) -> Iterator[Finding]:
    for prefix, duty in _duties(ctx):
        try:
            shaft = Mounted.find(ctx, prefix, duty.shaft)
            seats = shaft.supports(duty)
            loads = [shaft.load(p)[0] for p in duty.loads]
        except SetupError:
            continue  # performance.shaft-strength reports these
        paths = [s.path for s in seats]
        if len(seats) < 2:
            yield error(
                f"{shaft.path} has {len(seats)} bearings, so it can swing about",
                shaft.path,
                *paths,
                fix="join a second bearing to it with on_shaft, or name what holds it in supports=",
                measured=float(len(seats)),
                limit=2.0,
                repeats=("power.shaft-support", shaft.path),
            )
            continue
        if len(seats) > 2:
            yield warning(
                f"{shaft.path} runs in {len(seats)} bearings. Drilled holes seldom line up well enough for a "
                "third, so the bearings fight each other and the shaft binds",
                shaft.path,
                *paths,
                fix="keep the two bearings nearest the loads, or split the shaft with a coupling",
                measured=float(len(seats)),
                limit=2.0,
                repeats=("power.shaft-support", shaft.path, *paths),
            )
        first, last = seats[0].at, seats[-1].at
        sideways = [p.at for p in loads if math.hypot(p.fx, p.fy) > 0]
        out = max((max(first - at, at - last, 0.0) for at in sideways), default=0.0)
        if out > last - first:
            carried = f"{1 + out / (last - first):.1f} times" if last > first else "many times"
            yield warning(
                f"a load hangs {out:.0f} mm outside the bearings of {shaft.path}, which are only "
                f"{last - first:.0f} mm apart, so the nearer one carries {carried} that load",
                shaft.path,
                *paths,
                fix="spread the bearings further apart, or move one to the far side of the load",
                measured=out,
                limit=last - first,
                unit="mm",
            )


def _rating(seat: Seat, stand_in: str | None) -> Rating:
    """The bearing's own ratings, with each gap filled from the stand-in that the design names."""
    part = seat.part
    if isinstance(part, Bearing):
        own = Rating(part.label, part.dynamic_load(), part.static_load(), part.maximum_speed())
    else:
        own = Rating.of(part.catalog_id or "")
    if stand_in is None:
        return own
    other = Rating.of(stand_in)
    return Rating(
        own.name,
        own.dynamic_n if own.dynamic_n.known else other.dynamic_n,
        own.static_n if own.static_n.known else other.static_n,
        own.max_speed_rpm if own.max_speed_rpm.known else other.max_speed_rpm,
    )


@check(
    "performance.bearing-life",
    "Bearings can take their declared load and speed",
    Method.CALCULATION,
    assumes=["ball bearings, clean and in line, under a steady radial load (ISO 281)"],
    limits=[
        "shock, side thrust, dirt and a bearing pressed crooked shorten life and are not included",
        "life is judged only when the duty gives life_hours, and load only when it gives loads",
        "looks only at separate bearings, not at those inside a gearbox or the supports= of a dead axle",
    ],
)
def bearing_life(ctx: Context) -> Iterator[Finding]:
    silent: dict[tuple[str, str], list[tuple[str, float, float]]] = {}
    for prefix, duty in _duties(ctx):
        if duty.supports:
            continue
        try:
            solved = _solve(Mounted.find(ctx, prefix, duty.shaft), duty)
        except (SetupError, MissingDataError):
            continue  # performance.shaft-strength reports these
        for seat, load in zip(solved.supports, solved.result.bearing_loads, strict=True):
            if _category(seat.part) != "bearing":
                continue
            rating = _rating(seat, duty.bearing_ratings_from)
            yield from _judge_bearing(seat, load.newtons, duty, rating)
            gaps = [w for w, v in (("load", rating.static_n), ("speed", rating.max_speed_rpm)) if not v.known]
            if gaps:
                key = rating.name, " or ".join(gaps)
                silent.setdefault(key, []).append((seat.path, load.newtons, abs(duty.speed_rpm)))
    for (name, gap), rows in silent.items():
        most = max(rows, key=lambda r: r[1])
        yield unresolved(
            f"no {gap} rating is published for {name}. The most loaded of {len(rows)}, {most[0]}, "
            f"carries {most[1]:.0f} N at {most[2]:.0f} rpm",
            *(r[0] for r in rows),
            fix="ask the supplier, or name a catalog bearing of the same size in bearing_ratings_from=",
            measured=most[1],
            unit="N",
        )


def _judge_bearing(seat: Seat, newtons: float, duty: ShaftDuty, rating: Rating) -> Iterator[Finding]:
    margin = static_margin(radial_n=newtons, static_rating_n=rating.static_n)
    if margin.value is not None and margin.value < 1:
        yield error(
            f"{seat.path} is dented by its load: {newtons:.0f} N{_about(margin)}",
            seat.path,
            fix="spread the bearings, move them closer to the load, or use a bigger bearing",
            measured=newtons,
            limit=rating.static_n.value,
            unit="N",
        )
    top = rating.max_speed_rpm.value
    if top is not None and abs(duty.speed_rpm) > top:
        yield error(
            f"{seat.path} turns faster than it is made for",
            seat.path,
            fix="use a bearing with a higher speed rating",
            measured=abs(duty.speed_rpm),
            limit=top,
            unit="rpm",
        )
    if duty.life_hours is None or not _loaded(duty):
        return  # performance.shaft-strength reports a duty without loads
    life = life_hours(radial_n=newtons, dynamic_rating_n=rating.dynamic_n, speed_rpm=duty.speed_rpm)
    if life.value is None:
        yield unresolved(
            f"the life of {seat.path} is unknown: no dynamic load rating is published", seat.path
        )
    elif life.value < duty.life_hours:
        yield error(
            f"{seat.path} lasts about {life.value:.0f} hours at {newtons:.0f} N{_about(life)}",
            seat.path,
            fix="lower the load on it, or use a bearing with a higher dynamic rating",
            measured=life.value,
            limit=duty.life_hours,
            unit="h",
        )


# Speed ------------------------------------------------------------------------------------------------------


@check(
    "performance.wheel-speed",
    "Wheels do not spin faster than their makers allow",
    Method.CALCULATION,
    assumes=["the declared speed is the fastest the shaft can turn, whatever the software does"],
    limits=[
        "finds catalog wheels only; printed and turned flywheels are not judged",
        "does not check balance, guards, or how a soft wheel grows as it spins",
    ],
)
def wheel_speed(ctx: Context) -> Iterator[Finding]:
    spins = [(p, d.shaft, d.speed_rpm, d) for p, _, d in declared(ctx.assembly, SpinDuty)]
    named = {p + shaft for p, shaft, _, _ in spins}
    spins += [
        (p, d.shaft, d.speed_rpm, None)
        for p, _, d in declared(ctx.assembly, ShaftDuty)
        if p + d.shaft not in named
    ]
    for prefix, name, speed, duty in spins:
        rpm = abs(speed)
        try:
            wheels = Mounted.find(ctx, prefix, name).wheels()
        except SetupError as wrong:
            yield error(str(wrong), prefix + name, fix="correct the declaration or the assembly")
            continue
        groups: dict[str, list[tuple[str, Wheel]]] = {}
        for path, wheel in ctx.examine(wheels):
            groups.setdefault(wheel.key, []).append((path, wheel))
        for group in groups.values():
            yield from _judge_wheels([p for p, _ in group], group[0][1], rpm, duty)
        if not wheels and duty is not None:
            yield unresolved(
                f"{prefix}{name} is declared to spin at {rpm:.0f} rpm, but no catalog wheel was found on it",
                prefix + name,
                fix="join the wheels to the shaft or its hub with on_shaft; judge a made flywheel by hand",
            )


def _judge_wheels(paths: list[str], wheel: Wheel, rpm: float, duty: SpinDuty | None) -> Iterator[Finding]:
    limit = wheel.max_speed()
    try:
        rim = f", {rim_speed_m_s(diameter=wheel.diameter, rpm=rpm):.0f} m/s at the surface"
    except MissingDataError:
        rim = ""
    if limit.value is not None:
        if rpm > limit.value:
            yield error(
                f"{listed(paths)} spins at {rpm:.0f} rpm{rim}, over the maker's limit{_about(limit)}",
                *paths,
                fix="slow it down with a ratio or a lower voltage limit, or choose another wheel",
                measured=rpm,
                limit=limit.value,
                unit="rpm",
            )
        return
    message = f"no speed limit is published for {wheel.label}; {listed(paths)} spins at {rpm:.0f} rpm{rim}"
    if duty is None or not duty.flywheel:
        yield info(message, *paths)
    elif duty.tested_rpm is None or duty.tested_rpm < rpm:
        tested = f"only tested to {duty.tested_rpm:.0f} rpm" if duty.tested_rpm else "not tested"
        if wheel.kind == "compliant":
            tested += ". Thrifty Bot says that its soft wheels change shape at shooter speed"
        yield unresolved(
            f"{message}, and it is {tested}",
            *paths,
            fix="ask the maker; or spin the finished assembly to full speed behind a guard, with nobody in "
            "line with the wheel, and record it as tested_rpm=",
            measured=rpm,
            unit="rpm",
        )
    else:
        yield info(f"{message}. The team has tested it to {duty.tested_rpm:.0f} rpm", *paths)


# Tipping ----------------------------------------------------------------------------------------------------


@check(
    "performance.tipping",
    "The robot stays on its wheels at full grip, in the poses it drives in",
    Method.CALCULATION,
    assumes=["the declared Stance is right about the wheel positions and the grip", "the robot is rigid"],
    limits=[
        "runs only when a Stance is declared; robot.tipping judges every pose with a standard grip instead",
        "bounce, slopes, contact with other robots and a mechanism in motion are not included",
        "unless the Stance lists poses, the joints are moved through their travel to find the worst place, "
        "one joint at a time and in steps of 15 degrees; that can miss a place that is slightly worse",
    ],
)
def robot_tipping(ctx: Context) -> Iterator[Finding]:
    for prefix, _, stance in declared(ctx.assembly, Stance):
        wrong = [p for p in stance.poses if p not in ctx.poses]
        if wrong:
            yield error(
                f"the Stance names poses that do not exist: {', '.join(wrong)}",
                fix=f"use names given to configure(): {', '.join(ctx.poses)}",
            )
        names = list(ctx.examine([p for p in stance.poses or ctx.poses if p in ctx.poses]))
        whole = centre_of_mass(ctx.parts)
        if whole.missing or whole.centre is None:
            yield unresolved(
                f"tipping is unknown: {len(whole.missing)} parts have no mass, such as "
                f"{listed(list(whole.missing))}",
                *whole.missing,
                fix="weigh them, or find their mass, and add it to the catalog",
                repeats=("robot.mass", *whole.missing),
            )
            continue
        balance = Balance(ctx, stance, _owner(ctx, prefix).inverse())
        said, worst = ([], []) if stance.poses else _worst_travel(ctx, balance)
        yield from said
        yield from _judge_stance(balance, [*((name, ctx.poses[name]) for name in names), *worst])


class Balance:
    """The centre of mass at any pose. Parts that move as one body are weighed once, so a pose is quick."""

    def __init__(self, ctx: Context, stance: Stance, floor: Frame) -> None:
        self.ctx, self.stance, self.floor = ctx, stance, floor
        bodies: dict[tuple[str, ...], list[Placed]] = {}
        for p in ctx.parts:
            bodies.setdefault(p.moves_with, []).append(p)
        self.bodies: list[tuple[str, float, Vec3]] = []  # one part's path, kg, centre in that part's frame
        for parts in bodies.values():
            c = centre_of_mass(parts)
            if c.centre is not None:
                self.bodies.append((parts[0].path, c.known_kg, parts[0].frame.inverse().point(c.centre)))

    def centre(self, pose: Mapping[str, float]) -> Vec3:
        """In the coordinates of the whole assembly."""
        points = [_frame_at(self.ctx, path, pose).point(c) for path, _, c in self.bodies]
        x, y, z = np.average(points, axis=0, weights=[kg for _, kg, _ in self.bodies])
        return float(x), float(y), float(z)

    def limit_g(self, pose: Mapping[str, float]) -> float:
        centre = self.floor.point(self.centre(pose))
        return tipping(centre, contacts=self.stance.contacts).limit_g if centre[2] > 0 else math.inf

    def worst(self, joints: Mapping[str, Joint]) -> dict[str, float]:
        """The pose that tips most easily. Starts at the worst named one and moves joint by joint."""
        poses, pose_of = self.ctx.poses.values(), self.ctx.assembly.pose
        now = min(poses, key=self.limit_g)
        lowest, before = self.limit_g(now), math.inf
        while lowest < before:
            before = lowest
            for name, joint in joints.items():
                free = {k: v for k, v in now.items() if k in joints}
                for value in _travel(joint):
                    pose = pose_of({**free, name: value})
                    if (limit := self.limit_g(pose)) < lowest - 0.01:
                        now, lowest = pose, limit
        return now


def _travel(joint: Joint) -> list[float]:
    """Both ends of a joint and steps between them, because an arm reaches furthest part of the way round."""
    lower, upper = joint.lower, joint.upper
    if joint.kind == "revolute" and math.isinf(upper - lower):
        lower, upper = -180.0, 180.0
    if not math.isfinite(upper - lower):
        return []
    steps = max(4, math.ceil((upper - lower) / 15)) if joint.kind == "revolute" else 4
    return [float(v) for v in np.linspace(lower, upper, steps + 1)]


Place = tuple[str, Mapping[str, float]]  # a pose, and what to call it


def _worst_travel(ctx: Context, balance: Balance) -> tuple[list[Finding], list[Place]]:
    """The worst place that the joints can reach, when it is worse than every named pose, and what to say."""
    said: list[Finding] = []
    joints = {name: j for name, j in ctx.assembly.joints().items() if j.follows is None}
    endless = [name for name, j in joints.items() if not _travel(j)]
    if endless:
        said.append(
            unresolved(
                "tipping with these joints fully out is unknown, as their travel has no end: "
                f"{listed(endless)}",
                fix="give the Joint its real lower and upper limits",
            )
        )
    pose = balance.worst(joints)
    if pose in ctx.poses.values():
        if joints and not endless:
            said.append(info("no other position of its joints makes the robot tip more easily"))
        return said, []
    home = ctx.poses["home"]
    return said, [(", ".join(f"{k}={pose[k]:g}" for k in joints if abs(pose[k] - home[k]) > 1e-6), pose)]


def _judge_stance(balance: Balance, places: list[Place]) -> Iterator[Finding]:
    """One finding each for where it falls over, where it tips too easily and where it is steady."""
    stance = balance.stance
    falls, tips, steady = [], [], []
    for name, values in places:
        centre = balance.floor.point(balance.centre(values))
        if centre[2] <= 0:
            yield error(
                f"the centre of mass is {centre[2]:.0f} mm above the floor plane z = 0",
                fix="place the robot so that its wheels touch z = 0 and everything else is above",
                at=balance.centre(values),
            )
            return
        r = tipping(centre, contacts=stance.contacts)
        group = falls if r.limit_g <= 0 else tips if r.limit_g < stance.grip else steady
        group.append((r.limit_g, name, values, centre[2], r.margin))
    for group in (falls, tips, steady):
        if not group:
            continue
        limit_g, name, values, height, margin = min(group, key=lambda g: g[0])
        rest = [f"{other} ({g:.2f} g)" for g, other, *_ in sorted(group, key=lambda g: g[0]) if other != name]
        more = f". The same goes for {listed(rest, 8)}" if rest else ""
        place = f"centre of mass {height:.0f} mm up and {margin:.0f} mm inside the wheels{more}"
        if group is steady:
            yield info(f"at {name} the wheels slip before the robot tips at {limit_g:.2f} g; {place}")
            continue
        choose = ". Or list the poses it drives in, with Stance(poses=...)"
        choose = "" if values in balance.ctx.poses.values() else choose
        facts: dict[str, Any] = {
            "measured": limit_g, "at": balance.centre(values), "pose": dict(values), "unit": "g",
            "data": {"tips_at_g": {other: round(g, 3) for g, other, *_ in group}},
        }  # fmt: skip
        if group is falls:
            yield error(
                f"the robot falls over at {name}: its centre of mass is {-margin:.0f} mm outside its wheels"
                f"{more}",
                fix=f"move weight inward, reach less far, or widen the wheel base{choose}",
                limit=0.0,
                **facts,
            )
        else:
            yield warning(
                f"at {name} the robot tips at {limit_g:.2f} g, before its wheels slip at {stance.grip:g} g; "
                f"{place}",
                fix=f"bring the centre of mass below {margin / stance.grip:.0f} mm, widen the wheel base, or "
                f"limit acceleration in this pose{choose}",
                limit=stance.grip,
                **facts,
            )
