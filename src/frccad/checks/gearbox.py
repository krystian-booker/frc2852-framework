"""Checks on motors and MAXPlanetary gearboxes: allowed stacks, torque, brakes, support and current limits.

They read what the design says about itself, so say it when you create the gearbox::

    gearbox = MaxPlanetary(motor="rev.neo-v1-1", stages=(5, 4), current_limit_a=40, use="roller")
    robot.add(gearbox.assembly(), "intake_gearbox")
    print(summary(validate(robot, only=["power"])))
"""

from __future__ import annotations

from collections.abc import Iterator
from typing import Any

from frccad.calc.motors import MotorCurve, stall_tests, stall_time, suggested_current_limit
from frccad.calc.shafts import spans_of, yield_torque_nm
from frccad.catalog.registry import component
from frccad.checks.context import Context
from frccad.checks.drives import gearboxes
from frccad.checks.findings import Finding, Method, check, error, info, unresolved, warning
from frccad.checks.geometry import end_of
from frccad.checks.loads import loads_of
from frccad.checks.power import power_model
from frccad.core.interfaces import Shaft
from frccad.core.part import Mirrored, Part
from frccad.parts.bought import BoughtPart
from frccad.parts.collars import ToothedWheel
from frccad.parts.motors import Motor, VortexMotor
from frccad.parts.planetary import PlanetaryGearbox, PlanetaryShaft
from frccad.parts.rollers import TubeSpacer
from frccad.parts.spacers import TurnedSpacer
from frccad.select.gearbox import (
    SAFETY_FACTOR,
    SHAFT_SAFETY_FACTOR,
    STAGE_EFFICIENCY,
    assumed,
    jam_torque_nm,
    shaft_limit,
    train_efficiency,
)
from frccad.values import MissingDataError, Sourced

NO_STEADY_LOAD = ("roller", "flywheel")  # they may leave load_torque_nm out
QUICK_FAILURE = 10.0  # s: a motor that burns out sooner than this at stall will be lost in one jam. Estimated

BESIDE = (
    "collar",
    "spacer",
    "washer",
    "nut",
    "fastener",
    "misc",
)  # may share a shaft without loading it


def _inside(path: str, part: str) -> str:
    return f"{path}/{part}" if path else part


REPORT = {"error": error, "warning": warning, "unresolved": unresolved}


@check(
    "power.planetary-stack",
    "MAXPlanetary cartridges are in an order and combination REV allows",
    Method.EXACT,
    assumes=["the chart applies at the default SPARK current limit, as REV says"],
    limits=[
        "REV has no chart for stacks with a 2:1 cartridge, so those are never passed as allowed",
        "a NEO 2.0 is judged by the NEO column, because REV's chart was drawn before that motor",
    ],
)
def stack(ctx: Context) -> Iterator[Finding]:
    for path, box in ctx.examine(list(gearboxes(ctx.assembly))):
        for p in box.spec.problems():
            if p.about == "stack":
                yield REPORT[p.severity](p.message, _inside(path, "base_kit"), fix=p.fix)


@check(
    "power.planetary-torque",
    "The motor can move the load, and gears and output shaft survive a jam at its current limit",
    Method.CALCULATION,
    assumes=[
        "a jam lets the motor push at its full current limit, and friction in the gearbox takes none of it",
        f"safety factor {SAFETY_FACTOR.value:g} on REV's breaking loads, unless team/profile.yaml sets "
        "limits.planetary_safety_factor (estimated)",
        f"safety factor {SHAFT_SAFETY_FACTOR.value:g} on permanent twist of the output shaft (estimated)",
        f"when it moves a load, each gear set passes on {STAGE_EFFICIENCY.value:.0%} of the torque, unless "
        "team/profile.yaml sets limits.planetary_stage_efficiency (estimated)",
    ],
    limits=[
        "shows only that the load can be moved, not how fast; frccad.select.gearbox works that out",
        "a roller or flywheel may leave out load_torque_nm, and is then not compared with its motor",
        "looks at the load that the design was planned for; power.motor-strength weighs what is drawn",
        "steady torque only: shock from hitting a hard stop at speed, and side load, can break it sooner",
        "a shaft is checked in twist only where it joins the gearbox directly; bending is a separate check",
    ],
)
def torque(ctx: Context) -> Iterator[Finding]:
    factor = assumed("planetary_safety_factor", SAFETY_FACTOR, team=ctx.team).require("safety factor")
    for path, box in ctx.examine(list(gearboxes(ctx.assembly))):
        spec, name = box.spec, _inside(path, "base_kit")
        if spec.current_limit_a is None:
            yield unresolved(
                f"cannot check the torque in {spec.title}: no current limit is given",
                name,
                fix="pass current_limit_a, the same number the robot code will set",
            )
            continue
        push = MotorCurve.from_catalog(spec.motor).torque_at(0, spec.current_limit_a)
        safe = spec.motor_torque_limit(safety_factor=factor)
        for load in spec.loads(push, safety_factor=factor):
            if not load.ok:
                yield error(
                    f"a jam at {spec.current_limit_a:g} A puts {load.torque_nm:.0f} N-m on {load.name}; "
                    f"it may carry {load.limit_nm:.0f} N-m",
                    name,
                    fix=f"{_lower(spec.motor, safe)}, or use a lower ratio",
                    measured=load.torque_nm,
                    limit=load.limit_nm,
                    unit="N-m",
                )
        yield from _shafts(ctx, path, box, jam_torque_nm(spec, spec.current_limit_a))
        yield from _moves_load(ctx, name, box, push)


def _moves_load(ctx: Context, name: str, box: PlanetaryGearbox, push: float) -> Iterator[Finding]:
    """Compare the load with what the motor gives at its current limit."""
    spec = box.spec
    if spec.load_torque_nm is None:
        if spec.use not in NO_STEADY_LOAD and loads_of(ctx).on_gearbox(box) is None:
            yield unresolved(
                "cannot tell whether the motor can move the load: the load is not given, and no joint that "
                "it moves is drawn",
                name,
                fix="pass load_torque_nm, the largest torque the load puts on the gearbox output, or "
                'use="roller" if it only turns freely',
            )
        return
    each = assumed("planetary_stage_efficiency", STAGE_EFFICIENCY, team=ctx.team).require("efficiency")
    most = push * spec.ratio * train_efficiency(spec, each)
    if spec.load_torque_nm > most:
        yield error(
            f"the motor cannot move the load: it gives {most:.1f} N-m at the output on "
            f"{spec.current_limit_a:g} A, and the load is {spec.load_torque_nm:.1f} N-m",
            name,
            fix="use a higher ratio or a stronger motor, or balance the load with a spring",
            measured=most,
            limit=spec.load_torque_nm,
            unit="N-m",
        )


def _lower(motor: str, torque_nm: float) -> str:
    """Advice on the current limit that gives this motor torque."""
    curve = MotorCurve.from_catalog(motor)
    amps = curve.free_current_a + torque_nm / curve.torque_per_amp
    return f"set the current limit to {int(amps)} A or less"


def _shafts(ctx: Context, path: str, box: PlanetaryGearbox, load: float) -> Iterator[Finding]:
    """Compare a jam with the twist each output shaft may take."""
    for part_path, twist in _twists(ctx, path, box):
        if twist.value is None:
            yield _unknown_twist(part_path, twist)
            continue
        most = twist.value / SHAFT_SAFETY_FACTOR.require("safety factor")
        if load > most:
            yield error(
                f"a jam puts {load:.0f} N-m on the output shaft; it may carry {most:.0f} N-m "
                f"before it stays twisted (yields at {twist.value:.0f} N-m)",
                part_path,
                fix=f"{_lower(box.spec.motor, most / box.spec.ratio)}, or make the last "
                "reduction a chain or belt after the gearbox",
                measured=load,
                limit=most,
                unit="N-m",
            )


def _unknown_twist(path: str, twist: Sourced) -> Finding:
    return unresolved(
        f"cannot check the twist of the output shaft: {twist.note}",
        path,
        fix="pass output_shaft with a length REV sells, or join your own hex shaft to the gearbox's output",
    )


def _twists(ctx: Context, path: str, box: PlanetaryGearbox) -> Iterator[tuple[str, Sourced]]:
    """Torque at which each output shaft stays twisted. Unknown, with the reason, when it cannot be said."""
    shafts = _output_shafts(ctx, path, box)
    if not shafts:
        yield _inside(path, "base_kit"), Sourced.unknown("no shaft is joined to the gearbox")
    for part_path, part in shafts:
        if isinstance(part, PlanetaryShaft):
            yield part_path, shaft_limit()
            continue
        try:
            sections = [s.section for s in spans_of(part)]
        except MissingDataError as problem:
            yield part_path, Sourced.unknown(str(problem))
            continue
        limits = [yield_torque_nm(s, getattr(part, "material", "")) for s in sections]
        yield part_path, min(limits, key=lambda t: -1.0 if t.value is None else t.value)


@check(
    "power.planetary-brake",
    "A MAXPlanetary brake is used where REV allows it, and holds the load",
    Method.CALCULATION,
    assumes=[
        "REV's 150 in-lb is a working limit, so no more safety factor is put on the brake itself",
        f"safety factor {SHAFT_SAFETY_FACTOR.value:g} on permanent twist of the output shaft (estimated)",
    ],
    limits=[
        "knows the load from the masses that are drawn on a joint, and from load_torque_nm if that is more; "
        "a rope with nothing declared on it has only load_torque_nm",
        "sudden loads on a stopped mechanism are not included; REV gives no figure for them",
    ],
)
def brake(ctx: Context) -> Iterator[Finding]:
    factor = assumed("planetary_safety_factor", SAFETY_FACTOR, team=ctx.team).require("safety factor")
    found = [(p, g) for p, g in gearboxes(ctx.assembly) if g.spec.brake != "none"]
    for path, box in ctx.examine(found):
        spec, name = box.spec, _inside(path, next(n for n in box.nodes if n.endswith("_brake")))
        for p in spec.problems():
            if p.about == "brake":
                yield REPORT[p.severity](p.message, name, fix=p.fix)
        drawn = loads_of(ctx).on_gearbox(box)
        if spec.load_torque_nm is None and drawn is None:
            yield unresolved(
                "cannot tell whether the brake holds: the load is not given",
                name,
                fix="pass load_torque_nm, the torque the stopped load puts on the gearbox output",
            )
            continue
        load, could = max(spec.load_torque_nm or 0.0, drawn[0] if drawn else 0.0), drawn[1] if drawn else 0.0
        most = spec.holding_limit(safety_factor=factor)
        if load <= most < could:
            yield unresolved(
                f"cannot tell whether the brake holds: it may hold {most:.1f} N-m, the parts whose mass is "
                f"known put {load:.1f} N-m on it, and some parts have no mass",
                name,
                fix="weigh the parts that power.motor-strength or robot.mass names",
            )
        if load > most:
            better = (
                "" if spec.brake == "motor_end" else 'put the brake at the motor end (brake="motor_end"), '
            )
            yield error(
                f"the load puts {load:.1f} N-m on the output; the brake and the gears after "
                f"it may hold {most:.1f} N-m",
                name,
                fix=f"{better}raise the ratio, or lock the mechanism another way",
                measured=load,
                limit=most,
                unit="N-m",
            )
        yield from _shaft_holds(ctx, path, box, load)
        yield from _releases(name, box, load)


def _shaft_holds(ctx: Context, path: str, box: PlanetaryGearbox, load: float) -> Iterator[Finding]:
    """The stopped load goes through the output shaft before it reaches the brake."""
    for part_path, twist in _twists(ctx, path, box):
        if twist.value is None:
            yield _unknown_twist(part_path, twist)
            continue
        most = twist.value / SHAFT_SAFETY_FACTOR.require("safety factor")
        if load > most:
            yield error(
                f"the stopped load puts {load:.0f} N-m on the output shaft; it may carry {most:.0f} N-m "
                f"before it stays twisted (yields at {twist.value:.0f} N-m)",
                part_path,
                fix="add a chain or belt reduction after the gearbox, so the shaft carries less",
                measured=load,
                limit=most,
                unit="N-m",
            )


def _releases(name: str, box: PlanetaryGearbox, load: float) -> Iterator[Finding]:
    """The motor must overcome the brake, even to lower the load."""
    spec = box.spec
    if spec.current_limit_a is None:
        yield unresolved(
            "cannot tell whether the motor can release the brake: no current limit is given",
            name,
            fix="pass current_limit_a, the same number the robot code will set",
        )
        return
    push = MotorCurve.from_catalog(spec.motor).torque_at(0, spec.current_limit_a)
    needed = spec.release_torque(load)
    if needed > push:
        yield error(
            f"the motor needs {needed:.2f} N-m to release the brake under this load, and gives "
            f"{push:.2f} N-m at {spec.current_limit_a:g} A",
            name,
            fix="raise the ratio, use a stronger motor, or lock the mechanism another way",
            measured=push,
            limit=needed,
            unit="N-m",
        )


@check(
    "power.arm-on-gearbox",
    "An arm does not hang on a gearbox's output shaft",
    Method.EXACT,
    assumes=["two bearings outside the gearbox are enough to carry an arm's shaft"],
    limits=[
        'looks only at gearboxes whose use is "arm" or is not given',
        "a hub on the same shaft as a sprocket, pulley or gear is taken to belong to it",
        "power.shaft-support covers every other output shaft that has no second bearing",
    ],
)
def arm_on_gearbox(ctx: Context) -> Iterator[Finding]:
    arms = {_inside(p, "base_kit"): g for p, g in gearboxes(ctx.assembly) if g.spec.use in ("arm", None)}
    lines = power_model(ctx).lines if arms else []
    for name in ctx.examine(arms):
        for line in lines:
            if not any(r.path == name and r.interface.name == "output" for r in line.riders):
                continue
            others = [r for r in line.riders if r.path != name]
            bearings = [r for r in others if _category(r.part) == "bearing"]
            wheels = any(isinstance(r.part, ToothedWheel) for r in others)
            passive = {"bearing", *BESIDE, *(("hub",) if wheels else ())}
            carried = [
                r.path
                for r in others
                if not isinstance(r.part, ToothedWheel | TurnedSpacer | TubeSpacer)
                and _category(r.part) not in passive
            ]
            if not carried or len(bearings) >= 2:
                continue
            if arms[name].spec.use is None:
                yield unresolved(
                    f"{', '.join(carried)} hangs on the gearbox's own output shaft, and use is not given; an "
                    "arm there often breaks the shaft",
                    line.path,
                    name,
                    *carried,
                    fix='say what the gearbox moves, such as use="arm" or use="roller"',
                )
            else:
                yield error(
                    f"{', '.join(carried)} hangs on the gearbox's own output shaft, which arms often break",
                    line.path,
                    name,
                    *carried,
                    fix="give the arm its own pivot and drive it from the gearbox by chain or belt",
                    measured=len(bearings),
                    limit=2,
                    unit="bearings outside the gearbox",
                )


def _category(part: Any) -> str:
    return part.component.category if isinstance(part, BoughtPart) else ""


def _output_shafts(ctx: Context, path: str, box: PlanetaryGearbox) -> list[tuple[str, Any]]:
    """The REV shaft in the socket, or whatever shaft the design joined there."""
    if "output_shaft" in box.nodes:
        return [(_inside(path, "output_shaft"), box.nodes["output_shaft"].item)]
    socket = _inside(path, "base_kit")
    out = []
    for prefix, join in ctx.assembly.all_joins():
        a, b = end_of(prefix, join.moving), end_of(prefix, join.fixed)
        for near, far in ((a, b), (b, a)):
            seated = near.path == socket and near.interface.name == "output"
            if seated and isinstance(far.interface.spec, Shaft):
                out.append((far.path, far.part))
    return out


@check(
    "power.motor-current-limit",
    "Every motor has a current limit it can survive",
    Method.EXACT,
    assumes=[
        "with no limit given, the SPARK runs at its default, taken from the catalog",
        f"failing REV's stall test in under {QUICK_FAILURE:g} s makes it an error, not a warning (estimated)",
    ],
    limits=[
        "reads the limit written in the design; it cannot see what the robot code sets",
        "a limit within REV's range does not prove that the motor stays cool in long use",
        "power.planetary-torque and power.belt-load say what each limit protects",
    ],
)
def current_limit(ctx: Context) -> Iterator[Finding]:
    default = component("rev.spark-max").value("default_current_limit").value
    motors = [(p, motor) for p in ctx.parts if (motor := _motor(p.part))]
    for placed, part in ctx.examine(motors):
        limit, said = part.current_limit_a, "is set to"
        if limit is None:
            limit, said = default, "has no current limit, so it runs at the SPARK default of"
        if limit is None:
            yield unresolved(
                f"{part.component.name} has no current limit", placed.path, fix="pass current_limit_a"
            )
            continue
        free = part.component.value("free_current").value
        stopped = part.component.value("stall_current").value
        if free is not None and not limit > free:
            yield error(
                f"{part.component.name} cannot turn on {limit:g} A: it takes {free:g} A with no load",
                placed.path,
                fix="pass a current_limit_a in the range REV suggests for this motor",
                measured=limit,
                limit=free,
                unit="A",
            )
            continue
        if stopped is not None and limit >= stopped:
            yield error(
                f"{part.component.name} {said} {limit:g} A, which protects nothing: stopped, it draws "
                f"{stopped:g} A at 12 V",
                placed.path,
                fix="pass a current_limit_a in the range REV suggests for this motor",
                measured=limit,
                limit=stopped,
                unit="A",
            )
            continue
        try:
            _, high = suggested_current_limit(part.component_id)
        except MissingDataError:
            yield unresolved(
                f"{part.component.name} {said} {limit:g} A, and REV suggests no limit to compare it with",
                placed.path,
                fix="watch the motor's temperature in testing, and start low",
            )
            continue
        if limit > high:
            yield _too_much(placed.path, part, limit, high, said)
        elif part.current_limit_a is None:
            yield info(
                f"{part.component.name} {said} {limit:g} A, which REV accepts",
                placed.path,
                fix="pass current_limit_a so torque can be checked",
            )


def _too_much(path: str, part: Motor | VortexMotor, limit: float, high: float, said: str) -> Finding:
    lasts, about = stall_time(part.component_id, limit).value, "about"
    tested = stall_tests(part.component_id)
    if lasts is None and tested:  # beyond every test, so it fails sooner than in the hardest one
        lasts, about = tested[max(tested)].value, "less than"
    detail = "" if lasts is None else f"; stalled at that current it fails in {about} {lasts:g} s"
    burns = lasts is not None and lasts < QUICK_FAILURE
    return (error if burns else warning)(
        f"{part.component.name} {said} {limit:g} A, above REV's maximum of {high:g} A{detail}",
        path,
        fix=f"pass current_limit_a={high:g} or less, and set the same limit in the robot code",
        measured=limit,
        limit=high,
        unit="A",
    )


def _motor(part: Part) -> Motor | VortexMotor | None:
    """The motor that a part is, or is the mirror image of."""
    base = part.base if isinstance(part, Mirrored) else part
    return base if isinstance(base, (Motor, VortexMotor)) else None


@check(
    "power.limits-to-set",
    "Someone sets each motor's current limit in the robot code",
    Method.EXACT,
    limits=["nothing here can read the robot code: a person has to compare it with this list"],
)
def limits_to_set(ctx: Context) -> Iterator[Finding]:
    """The limits that the design counts on. A gearbox or a chain is safe only while the code sets them."""
    given: dict[str, float] = {}
    by_amps: dict[float, list[str]] = {}
    motors = [(p, motor) for p in ctx.parts if (motor := _motor(p.part))]
    for p, motor in ctx.examine(motors):
        if (amps := motor.current_limit_a) is not None:
            given[p.path] = amps
            by_amps.setdefault(amps, []).append(p.path)
    if given:
        says = "; ".join(f"{amps:g} A on {', '.join(paths)}" for amps, paths in sorted(by_amps.items()))
        yield info(
            f"the robot code has to set these current limits, because the design counts on them: {says}",
            *given, data={"limits_a": given},
        )  # fmt: skip
