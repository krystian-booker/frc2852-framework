"""Motors, controllers, breakers, wire and the battery.

Motors, controllers and the battery come from the model. Which breaker feeds what is not geometry, so it is
given as a list of ``Circuit``. Without that list the wiring rules are unresolved, never passed. A wire that
is drawn is judged by its own gauge, whatever its ``Circuit`` says.
"""

from __future__ import annotations

from collections.abc import Iterator

from frccad.catalog.registry import component
from frccad.checks.findings import Finding, Method, Severity, error, info, unresolved
from frccad.core.assembly import Placed
from frccad.generators.electronics import circuit_wires
from frccad.rules.limits import Items, Limit, at_most
from frccad.rules.registry import evaluator
from frccad.rules.robot import CannotJudgeError, Circuit, RobotView, mass_of, order_number, paths
from frccad.units import to_inch, to_lb
from frccad.values import MissingDataError

WIRING = "It judges the circuits as described, not as wired. Check the real robot against the same list."
JOIN_IT = (
    "draw it with generators.electronics.cable(), from a port of the power hub, or from the end of the wire "
    "that it makes longer, such as node['end']"
)
LISTED = "It compares catalog ids and order numbers. A motor or device with neither is unresolved."


def _listed(placed: Placed, items: Items) -> bool | None:
    """Whether a part is on a list. None when it has no identity to compare."""
    names = (placed.part.catalog_id, order_number(placed.part))
    return items.match(*names) if any(names) else None


def _need_motors(robot: RobotView) -> list[Placed]:
    if not robot.motors:
        raise CannotJudgeError(
            "there is no motor in the model", "add the motors from frccad.parts, at least the drive motors"
        )
    return robot.motors


def _need_circuits(robot: RobotView) -> tuple[Circuit, ...]:
    if not robot.circuits:
        raise CannotJudgeError(
            "nobody has described the wiring of this robot",
            "pass circuits=[Circuit(breaker_a=40, wire_awg=12, "
            "feeds={'controller path': ['motor path']}), ...]",
        )
    if robot.not_here:
        raise CannotJudgeError(
            f"a circuit names {', '.join(robot.not_here)}, which is not in the design",
            "correct the path: electrical.motor-controller says what it could be",
        )
    return robot.circuits


def _drivers(robot: RobotView) -> dict[str, str]:
    """Motor path to the path of what drives it. A motor that is itself on a breaker drives itself."""
    motors = {p.path for p in robot.motors}
    return {
        m: path
        for c in _need_circuits(robot)
        for path, group in c.feeds.items()
        for m in (group or ({path} & motors))
    }


def _unwired(robot: RobotView) -> Iterator[Finding]:
    """A circuit list that leaves out a motor cannot pass a wiring rule."""
    driven = _drivers(robot)
    if bare := [p.path for p in robot.motors if p.path not in driven]:
        yield unresolved(
            f"{len(bare)} motors are on no circuit: {', '.join(bare[:6])}", *bare, fix="add their circuits"
        )


@evaluator(
    "motor_count",
    Method.EXACT,
    limits=["It counts the motors in this model. Mechanisms modelled elsewhere are missing."],
)
def motor_count(robot: RobotView, *, limit: Limit) -> Iterator[Finding]:
    """The total number of motors."""
    motors = _need_motors(robot)
    doubtful = [p for p in robot.parts if "actuator" in p.tags and p not in motors]
    judged = at_most(
        "the number of motors", len(motors), limit, *paths(motors), fix="combine or remove mechanisms"
    )
    if doubtful and judged.severity is Severity.INFO and not limit.none and not limit.unknown:
        most = len(motors) + len(doubtful)
        if most > limit.value:
            yield unresolved(
                f"there are {len(motors)} motors, and {most} if servos and other actuators count too; the "
                f"maximum is {limit.value:.0f}, and it is not known whether they count",
                *paths(doubtful),
                fix="read what the manual counts as a motor",
                measured=most,
                limit=limit.value,
            )
            return
        yield info(f"{len(doubtful)} servos and other actuators are not counted; with them there are {most}")
    yield judged


@evaluator(
    "propulsion_count",
    Method.EXACT,
    limits=["It trusts the 'propulsion' tags. A drive motor without the tag is not counted."],
)
def propulsion_count(robot: RobotView, *, limit: Limit) -> Iterator[Finding]:
    """The number of motors that drive the robot across the carpet."""
    motors = _need_motors(robot)
    driving = [p for p in motors if "propulsion" in p.tags]
    if not driving:
        yield unresolved(
            f"none of the {len(motors)} motors is tagged as a drive motor",
            fix="add tags={'propulsion'} to them",
        )
        return
    yield at_most(
        "the number of drive motors", len(driving), limit, *paths(driving), fix="drive with fewer motors"
    )
    if others := [p for p in motors if p not in driving]:
        yield info(f"not counted as drive motors: {', '.join(paths(others)[:8])}", *paths(others))


@evaluator("allowed_motors", Method.EXACT, limits=[LISTED])
def allowed_motors(
    robot: RobotView, *, allowed: Items, brushed_breaker_max: Limit | None = None
) -> Iterator[Finding]:
    """Every motor is on the season's list."""
    motors = _need_motors(robot)
    feeding = {m: c for c in robot.circuits or () for group in c.feeds.values() for m in group}
    good = 0
    for p in motors:
        listed = _listed(p, allowed)
        if listed:
            good += 1
        elif listed is None:
            yield unresolved(f"{p.path} has no part number to look up", p.path, fix="use a catalog motor")
        else:
            breaker = feeding[p.path].breaker_a if p.path in feeding else None
            if breaker is not None and brushed_breaker_max and breaker <= brushed_breaker_max.value:
                yield unresolved(
                    f"{p.path} ({_label(p)}) is not on the motor list. On its {breaker:g} A breaker it "
                    "is legal only if it is a purchased brushed motor",
                    p.path,
                    fix="look at the motor's data sheet",
                )
            else:
                yield error(
                    f"{p.path} ({_label(p)}) is not on this season's motor list",
                    p.path,
                    fix="choose a motor on the list",
                    data={"part_number": order_number(p.part)},
                )
    if good:
        yield info(f"{good} of {len(motors)} motors are on the list")


def _label(p: Placed) -> str:
    return order_number(p.part) or p.part.catalog_id or type(p.part).__name__


@evaluator("controllers", Method.EXACT, limits=[LISTED, WIRING])
def controllers(robot: RobotView, *, allowed: Items) -> Iterator[Finding]:
    """Every motor is driven by an approved motor controller."""
    motors, driver = _need_motors(robot), _drivers(robot)
    yield from _unwired(robot)
    good = 0
    for path in sorted({driver[p.path] for p in motors if p.path in driver}):
        listed = _listed(robot.by_path[path], allowed)
        if listed:
            good += 1
        elif listed is None:
            yield unresolved(
                f"{path} drives a motor and has no part number", path, fix="use a catalog controller"
            )
        else:
            yield error(
                f"{path} ({_label(robot.by_path[path])}) drives a motor but is not an approved controller",
                path,
                fix="use a controller on the list",
            )
    if good:
        yield info(f"{good} motor controllers are on the list")


@evaluator(
    "one_load",
    Method.EXACT,
    limits=[WIRING, "The table of small brushed motors that may share one controller is not modelled."],
)
def one_load(robot: RobotView, *, limit: Limit) -> Iterator[Finding]:
    """Each motor controller drives only so many motors, and each motor has one controller."""
    circuits, clean = _need_circuits(robot), True
    yield from _unwired(robot)
    seen: dict[str, str] = {}
    for c in circuits:
        for path, group in c.feeds.items():
            if len(group) > limit.value:
                clean = False
                yield error(
                    f"{path} drives {len(group)} motors: {', '.join(group)}; the maximum is "
                    f"{limit.value:.0f}",
                    path,
                    *group,
                    fix="give each motor its own controller",
                    measured=len(group),
                    limit=limit.value,
                )
            for m in group:
                if m in seen:
                    clean = False
                    yield error(f"{m} is driven by both {seen[m]} and {path}", m, fix="keep one of them")
                seen[m] = path
    if clean:
        yield info(f"{len(seen)} motors on the circuits each have their own controller")


@evaluator("breakers", Method.EXACT, limits=[WIRING])
def breakers(
    robot: RobotView,
    *,
    devices: Items,
    breaker_max: Limit,
    per_breaker: Limit,
    adapter_boards: Items | None = None,
) -> Iterator[Finding]:
    """The devices on a list have a small enough breaker, shared only through an adapter board."""
    judged, circuits = 0, _need_circuits(robot)
    on_a_breaker = {path for c in circuits for path in c.feeds}
    if left := [p.path for p in robot.parts if _listed(p, devices) and p.path not in on_a_breaker]:
        yield unresolved(f"{', '.join(left[:6])}: no breaker is given", *left, fix="add their circuits")
    for c in circuits:
        mine = [path for path in c.feeds if _listed(robot.by_path[path], devices)]
        if not mine:
            continue
        judged += 1
        board = adapter_boards is not None and adapter_boards.match(c.adapter_board)
        if c.adapter_board and adapter_boards is not None and not board:
            yield error(
                f"the adapter board {c.adapter_board} of {', '.join(c.feeds)} is not on the rule's list",
                *c.feeds,
                fix=f"use one of: {adapter_boards}",
            )
        elif board and len(mine) > per_breaker.value:
            yield unresolved(
                f"{', '.join(mine)} share one breaker behind the adapter board {c.adapter_board}. The rule "
                "lets other devices do that, but it also asks for one breaker for each of these",
                *mine,
                fix="give each its own breaker, or ask FIRST in the Q&A whether this is legal",
            )
        elif not board and len(c.feeds) > per_breaker.value:
            hint = f", or name the adapter board they share: {adapter_boards}" if adapter_boards else ""
            yield error(
                f"one breaker feeds {len(c.feeds)} devices: {', '.join(c.feeds)}; at most "
                f"{per_breaker.value:.0f} is "
                "allowed",
                *c.feeds,
                fix=f"give each device its own breaker{hint}",
                measured=len(c.feeds),
                limit=per_breaker.value,
            )
        if c.breaker_a is None:
            yield unresolved(f"the breaker for {', '.join(mine)} is not given", *mine, fix="set breaker_a")
        elif c.breaker_a > breaker_max.value:
            yield error(
                f"{', '.join(mine)} is on a {c.breaker_a:g} A breaker; the maximum is "
                f"{breaker_max.value:g} A",
                *mine,
                fix="fit a smaller breaker",
                measured=c.breaker_a,
                limit=breaker_max.value,
                unit="A",
            )
    yield info(f"{judged or 'no'} circuits feed one of: {devices}")


@evaluator(
    "wire_size",
    Method.EXACT,
    limits=[
        WIRING,
        "It does not check wire length, voltage drop, or wires that come fitted to a device.",
        "It checks the wire from the distribution device, not the wire that goes on from an adapter board.",
        "It follows a wire that ends on another wire, but not one that ends on a splice or a connector.",
        "It takes a wire between two devices that only use power for a signal wire.",
        "A wire that is not drawn is judged by the wire_awg of its Circuit alone.",
    ],
)
def wire_size(
    robot: RobotView,
    *,
    breakers: Limit,
    wires: Limit,
    fuses: Limit | None = None,
    fuse_wires: Limit | None = None,
) -> Iterator[Finding]:
    """Each circuit's wire is thick enough for its breaker or fuse."""
    tables = {"breaker": sorted(zip(breakers.values, wires.values, strict=True)), "fuse": []}
    if fuses and fuse_wires:
        tables["fuse"] = sorted(zip(fuses.values, fuse_wires.values, strict=True))
    clean, circuits = True, _need_circuits(robot)
    drawn, _ = circuit_wires(robot.assembly, [c.feeds for c in circuits])
    on_paper = 0
    yield from _unwired(robot)
    for c, wires_of in zip(circuits, drawn, strict=True):
        what = f"the circuit of {', '.join(c.feeds)}"
        mine = wires_of.power
        on_paper += not mine
        if unclear := [run.path for run in wires_of.unclear]:
            clean = False
            yield unresolved(
                f"{what} has {', '.join(unclear)} drawn on it, and nothing says where that comes from, so "
                "its size was not judged", *unclear, fix=JOIN_IT,
            )  # fmt: skip
        if unsized := [run.path for run in mine if run.wire.gauge_awg is None]:
            clean = False
            yield unresolved(
                f"{what} has a ready-made cable, {', '.join(unsized)}, and the catalog does not say how "
                "thick its wire is", *unsized, fix="read the size on the cable, and draw it with gauge_awg",
            )  # fmt: skip
        gauges = {run.path: run.wire.gauge_awg for run in mine if run.wire.gauge_awg is not None}
        if c.wire_awg is not None and c.wire_awg >= max(gauges.values(), default=0):
            thinnest, users = c.wire_awg, list(c.feeds)
        else:
            thinnest = max(gauges.values(), default=None)
            users = [*(path for path, awg in gauges.items() if awg == thinnest), *c.feeds]
            what += f", as drawn in {users[0]}," if gauges else ""
        if c.breaker_a is None or thinnest is None:
            clean = False
            yield unresolved(
                f"{what} has no breaker or wire size given", *c.feeds, fix="set breaker_a and wire_awg"
            )
            continue
        kind = "fuse" if c.fuse else "breaker"
        needed, if_fused = (
            next((awg for largest, awg in tables[table] if c.breaker_a <= largest), None)
            for table in (kind, "fuse")
        )
        if needed is None:
            clean = False
            yield unresolved(
                f"{what} has a {c.breaker_a:g} A {kind}, which is not in the rule's table of wire sizes",
                *c.feeds,
                fix=f"use a {kind} from the table, or add its row to the season package",
            )
        elif thinnest > needed:  # a larger AWG number is a thinner wire
            clean = False
            fused = if_fused is not None and thinnest <= if_fused
            yield error(
                f"{what} uses {thinnest:g} AWG wire on a {c.breaker_a:g} A {kind}, which needs "
                f"{needed:g} AWG or "
                "thicker",
                *users,
                fix=f"use {needed:g} AWG wire"
                + (", or write fuse=True in the Circuit if this is a fuse" if fused else ""),
                measured=thinnest,
                limit=needed,
                unit="AWG",
            )
    if clean:
        only = (
            f". For {on_paper} of them no wire is drawn that comes from the power hub, so only what the "
            "Circuit says was judged"
        )
        yield info(f"all {len(circuits)} circuits have thick enough wire{only if on_paper else ''}")


CHANNELS = ("channels", "high_current_channels", "low_current_channels", "switched_channels")


@evaluator(
    "channels", Method.EXACT, limits=[WIRING, "It does not tell high-current channels from low-current ones."]
)
def channels(robot: RobotView, *, distribution: Items) -> Iterator[Finding]:
    """There is a channel on the power distribution device for every circuit."""
    circuits = _need_circuits(robot)
    yield from _unwired(robot)
    found = [p for p in robot.parts if _listed(p, distribution)]
    if len(found) != 1:
        yield unresolved(
            f"there are {len(found)} power distribution devices in the model, not 1", *paths(found)
        )
        return
    entry = component(found[0].part.catalog_id or "")
    known = [v for name in CHANNELS if (v := entry.value(name).value) is not None]
    if not known:
        raise MissingDataError("the number of channels", entry.id)
    total = int(sum(known))
    make = error if len(circuits) > total else info
    yield make(
        f"{len(circuits)} circuits use the {total} channels of {found[0].path}",
        found[0].path,
        measured=len(circuits),
        limit=total,
    )


@evaluator(
    "battery",
    Method.EXACT,
    limits=[
        "It cannot check chemistry, capacity, terminals or damage; it compares published size and weight."
    ],
)
def battery(
    robot: RobotView, *, count: Limit, size: Limit, size_tolerance: Limit, weight: Limit
) -> Iterator[Finding]:
    """One battery of the right size and weight."""
    found = robot.batteries
    if not found:
        raise CannotJudgeError("there is no battery in the model", "add frccad.parts.battery")
    if len(found) > count.value:
        yield error(f"there are {len(found)} batteries; the rule allows {count.value:.0f}", *paths(found))
    low, high = weight.values
    for p in found:
        if p.part.catalog_id is None:
            yield unresolved(f"{p.path} is not a catalog battery, so its size is not known", p.path)
            continue
        entry = component(p.part.catalog_id)
        have = sorted(entry.get(name) for name in ("length", "width", "height"))
        want = sorted(size.values)
        slack = size_tolerance.value * (1 + 1e-6)
        shown = " x ".join(f"{to_inch(v):.2f}" for v in reversed(have))
        if any(abs(a - b) > slack for a, b in zip(have, want, strict=True)):
            yield error(f"{p.path} is {shown} in, which is not the size the rule gives", p.path)
        else:
            yield info(f"{p.path} is {shown} in, the size the rule gives", p.path)
        mass = mass_of(p.part)
        if mass.value is None:
            yield unresolved(f"the weight of {p.path} is not known", p.path)
        elif not low <= mass.value <= high:
            yield error(
                f"{p.path} weighs {to_lb(mass.value):.1f} lb; the rule gives {to_lb(low):g} to "
                f"{to_lb(high):g} lb",
                p.path,
            )
        else:
            yield info(f"{p.path} weighs {to_lb(mass.value):.1f} lb", p.path)
