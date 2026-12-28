"""Electrical checks: who drives each motor, circuits, connectors, sensor beams, the battery and wire bends.

    from frccad.checks import load_all
    from frccad.checks.context import Context
    from frccad.checks.findings import run_checks
    from frccad.rules import load_season
    from frccad.team.profile import load_profile

    load_all()
    report = run_checks(Context(robot, team=load_profile(), season=load_season(2026)), only=["electrical"])

Two optional entries in ``Context(options={...})`` make the answers better:

* ``circuits``: a list of :class:`frccad.rules.Circuit`, which says what each breaker feeds. Without it, each
  motor is matched with the nearest suitable controller and each controller counts as one circuit.
* ``motor_limit``: the most motors allowed. Without it, the season package's motor rule is used.
"""

from __future__ import annotations

import math
import re
from collections import Counter, defaultdict
from collections.abc import Callable, Iterator
from difflib import get_close_matches
from typing import Any

from frccad.catalog.registry import component
from frccad.checks.context import Context
from frccad.checks.findings import Finding, Method, check, error, info, unresolved, warning
from frccad.checks.geometry import counted, listed, model_of
from frccad.core.assembly import Placed
from frccad.core.frames import Frame, Vec3
from frccad.core.interfaces import HolePattern, Interface, Port, Zone
from frccad.core.part import Mirrored, Origin
from frccad.generators.electronics import circuit_wires, main_wires, wire_runs
from frccad.parts.battery import Battery
from frccad.parts.controllers import how_to_drive
from frccad.parts.electrical import Connector, Device, PowerDistribution, Wire, bend_radius_min
from frccad.parts.sensors import SENSING
from frccad.parts.swerve import KIT_16T, MODULE, VORTEX, MK4iBody, Support, support
from frccad.values import MissingDataError

PROBE = 8.0  # mm: side of the square column tested in front of a single wire, and the least for a plug
SKIN = 0.5  # mm: a zone is made this much smaller all round, so that touching it does not count
REMOVAL, REMOVABLE = "removal", "removable"
NAME_SEASON = "name the season whose rules hold: Design(..., season=2026), or --season on the command line"
COPY_TABLE = (
    "read what this season's manual says about wire sizes. Then copy the rule that has the table from last "
    "year's package (R622 in seasons/2026/rules.yaml), and put in this manual's numbers. Do not name another "
    "season instead, because all its other rules would then count too"
)


# Finding parts --------------------------------------------------------------------------------------------


def _category(p: Placed) -> str:
    id = p.part.catalog_id
    return component(id).category if id else ""


def _motors(ctx: Context) -> list[Placed]:
    return [p for p in ctx.parts if _category(p) == "motor"]


def _controllers(ctx: Context) -> list[Placed]:
    """Things that drive a motor. A Flex Dock or Solo Adapter only joins two parts, so it is left out."""
    return [p for p in ctx.parts if _category(p) == "motor_controller" and _drives(p)]


def _drives(p: Placed) -> bool:
    record = component(_id(p))
    return any(record.value(name).known for name in ("continuous_current", "current_continuous"))


def _id(p: Placed) -> str:
    return p.part.catalog_id or ""


def _shared_path(a: str, b: str) -> int:
    """How many levels two parts have in common: a motor and its docked controller share the most."""
    one, two = a.split("/")[:-1], b.split("/")[:-1]
    return next(
        (i for i, (x, y) in enumerate(zip(one, two, strict=False)) if x != y), min(len(one), len(two))
    )


# Motors and controllers -----------------------------------------------------------------------------------


@check(
    "electrical.motor-controller",
    "Every motor has a controller that can drive it",
    Method.EXACT,
    assumes=["one controller drives one motor, as REV's controllers do"],
    limits=[
        "without declared circuits it proves that a pairing exists, not that the wires follow it",
        "it does not compare current limits",
    ],
)
def motor_controller(ctx: Context) -> Iterator[Finding]:
    motors, controllers = _motors(ctx), _controllers(ctx)
    yield from _team_list(ctx, motors, controllers)
    declared = _declared(ctx, motors)
    if isinstance(declared, Finding):
        yield declared
        return
    yield from _wrong_wiring(declared, controllers)
    left = [m for m in ctx.examine(motors) if m.path not in declared]
    used = {source for sources in declared.values() for source in sources}
    here = {_id(p) for p in ctx.parts}
    matched = _match(left, [c for c in controllers if c.path not in used], here)
    by_path = {p.path: p for p in (*motors, *controllers)}
    wired = [(m, source) for m, sources in declared.items() for source in sources if source in by_path]
    pairs = sorted({*wired, *matched.items()})
    for motor, controller in pairs:
        how = how_to_drive(_id(by_path[motor]), _id(by_path[controller]))
        if not how.ok:
            yield error(
                f"{controller} cannot drive {motor}: {how.reason}",
                motor,
                controller,
                fix="wire this motor to a controller that REV documents for it",
            )
        elif how.adapter and how.adapter not in here:
            yield error(
                f"{motor} on {controller} needs a {component(how.adapter).name}, which is not in the design",
                motor,
                controller,
                fix=f"add {how.adapter}, or use another controller",
            )
    alone = [m for m in left if m.path not in matched]
    if alone and not controllers:
        yield unresolved(
            f"the design has {counted(len(alone), 'motor')} and no motor controllers",
            *(m.path for m in alone),
            fix="add the controllers: parts.controllers.SparkMax for a NEO, on an electronics tray",
        )
    elif alone:
        kinds = Counter(component(_id(m)).name for m in alone)
        yield error(
            f"no controller is left for {', '.join(f'{n} x {k}' for k, n in kinds.items())}",
            *(m.path for m in alone),
            measured=len(controllers),
            limit=len(motors),
            fix="add a controller that can drive each of them",
        )
    driving = {controller for _, controller in pairs}
    if spare := [c.path for c in controllers if c.path not in driving]:
        yield info(f"{counted(len(spare), 'controller')} without a motor", *spare)


def _team_list(ctx: Context, motors: list[Placed], controllers: list[Placed]) -> Iterator[Finding]:
    if ctx.team is None:
        return
    for what, parts, allowed in (
        ("motor", motors, ctx.team.motors.allowed),
        ("controller", controllers, ctx.team.controllers.allowed),
    ):
        found: dict[str, list[str]] = defaultdict(list)
        for p in parts:
            if _id(p) not in allowed:
                found[_id(p)].append(p.path)
        for id, paths in found.items():
            yield error(
                f"the team does not use {component(id).name}",
                *paths,
                fix=f"use one of {', '.join(allowed)}, or change the {what} list in team/profile.yaml",
            )


def _declared(ctx: Context, motors: list[Placed]) -> dict[str, list[str]] | Finding:
    """Motor path to the paths of whatever feeds it, from the declared circuits."""
    known = {p.path for p in ctx.parts}
    turning = {m.path for m in motors}
    out: dict[str, list[str]] = {}
    for circuit in ctx.options.get("circuits") or ():
        for source, loads in circuit.feeds.items():
            if missing := [path for path in (source, *loads) if path not in known]:
                like = [m for path in missing for m in get_close_matches(path, known, 1)]
                return error(
                    f"a circuit names {', '.join(missing)}, which is not in the design",
                    fix="use full part paths, as the report prints them"
                    + (f". Did you mean {', '.join(dict.fromkeys(like))}?" if like else ""),
                )
            for load in loads:
                if load in turning and source not in out.setdefault(load, []):
                    out[load].append(source)
    return out


def _wrong_wiring(feeds: dict[str, list[str]], controllers: list[Placed]) -> Iterator[Finding]:
    """Declared circuits that do not give each motor one controller of its own."""
    loads: dict[str, list[str]] = {c.path: [] for c in controllers}
    for motor, sources in feeds.items():
        for source in sources:
            if source in loads:
                loads[source].append(motor)
            else:
                yield error(
                    f"a circuit feeds {motor} from {source}, which is not a motor controller",
                    motor,
                    source,
                    fix="name the motor's controller in the circuit's feeds, and add one if there is none",
                )
        if len(sources) > 1:
            yield error(
                f"{motor} is fed by {len(sources)} parts ({listed(sources)}), and a motor takes one",
                motor,
                *sources,
                measured=len(sources),
                limit=1,
                fix="keep the motor in the feeds of one controller only",
            )
    for controller, motors in loads.items():
        if len(motors) > 1:
            yield error(
                f"{controller} feeds {len(motors)} motors ({listed(motors)}), and a controller drives one",
                controller,
                *motors,
                measured=len(motors),
                limit=1,
                fix="give each motor its own controller, with a Circuit for each",
            )


def _match(motors: list[Placed], controllers: list[Placed], here: set[str]) -> dict[str, str]:
    """Give as many motors as possible a controller, nearest in the tree first (Kuhn's algorithm).

    Pairs that need an adapter missing from the design are only tried for motors that are left over.
    """
    direct: dict[str, list[str]] = {}
    any_way: dict[str, list[str]] = {}
    for m in motors:
        near = sorted(controllers, key=lambda c, m=m: (-_shared_path(m.path, c.path), c.path))
        how = {c.path: how_to_drive(_id(m), _id(c)) for c in near}
        any_way[m.path] = [c for c, h in how.items() if h.ok]
        direct[m.path] = [c for c, h in how.items() if h.ok and (h.adapter is None or h.adapter in here)]
    owner: dict[str, str] = {}

    def place(motor: str, options: dict[str, list[str]], tried: set[str]) -> bool:
        for c in options[motor]:
            if c not in tried:
                tried.add(c)
                if c not in owner or place(owner[c], options, tried):
                    owner[c] = motor
                    return True
        return False

    for m in motors:
        place(m.path, direct, set())
    for m in motors:
        if m.path not in owner.values():
            place(m.path, any_way, set())
    return {motor: c for c, motor in owner.items()}


@check(
    "electrical.motor-count",
    "No more motors than the season allows",
    Method.EXACT,
    limits=["counts catalog motors only, not servos, fans or other small actuators"],
)
def motor_count(ctx: Context) -> Iterator[Finding]:
    motors = list(ctx.examine(_motors(ctx)))
    if not motors:
        return
    have = f"the design has {counted(len(motors), 'motor')}"
    limit, rule = ctx.options.get("motor_limit"), ""
    if limit is None:
        rule, found = _season_motor_limit(ctx.season)
        if found is None:
            yield unresolved(
                f"{have}, and no season limit was given", fix="pass season=..., or motor_limit=n"
            )
            return
        if found.unknown:
            yield unresolved(
                f"{have}, and the season's limit is not known yet",
                fix="enter it in the season package when the manual is out",
            )
            return
        if _is_last_years(ctx.season, rule):
            yield unresolved(
                f"{have}, and the season's limit is not known yet, because {rule} is still last year's rule",
                fix=f"compare {rule} with this year's manual, as docs/guides/season-updates.md shows",
            )
            return
        if found.none:
            yield info(f"{have}; this season sets no limit (rule {rule})", measured=len(motors))
            return
        limit, rule = found.value, f" by rule {rule}"
    if len(motors) > limit:
        yield error(
            f"{have}, but only {limit:g} are allowed{rule}",
            *(m.path for m in motors),
            measured=len(motors),
            limit=limit,
            fix="drive two mechanisms from one motor, or remove one",
        )


def _season_motor_limit(season: Any) -> tuple[str, Any]:
    """The season's motor rule and its limit."""
    rule, bound = _season_rule(season, "motor_count")
    return rule, None if bound is None else bound.arguments["limit"]


def _season_rule(season: Any, evaluator: str) -> tuple[str, Any]:
    """The season's rule that uses an evaluator, whatever its number is that year, or "" and None."""
    if season is None:
        return "", None
    from frccad.rules import Season, load_season

    package = season if isinstance(season, Season) else load_season(season)
    for id in package.rules:
        for bound in package.checks(id):
            if bound.evaluator.name == evaluator:
                return id, bound
    return "", None


@check(
    "electrical.channels",
    "The power hub has a channel for every circuit",
    Method.EXACT,
    assumes=["each motor controller uses one high-current channel"],
    limits=[
        "without declared circuits it counts motor controllers only, not the radio, sensors or controller",
        "it does not check total current or battery voltage",
    ],
)
def channels(ctx: Context) -> Iterator[Finding]:
    controllers = _controllers(ctx)
    circuits: list[Any] = list(ctx.options.get("circuits") or ())
    if not controllers and not circuits:
        return
    hubs = [p for p in ctx.parts if isinstance(p.part, PowerDistribution)]
    for _ in ctx.examine(hubs):
        pass
    if not hubs:
        yield unresolved(
            f"there is no power distribution hub for {counted(len(controllers), 'motor controller')}",
            *(c.path for c in controllers),
            fix="add parts.electrical.PDH()",
        )
        return
    if len(hubs) > 1:
        yield error(
            "the design has more than one power distribution hub",
            *(h.path for h in hubs),
            fix="a robot has one; use a Mini Power Module for extra small circuits",
        )
        return
    hub = hubs[0]
    assert isinstance(hub.part, PowerDistribution)
    have = hub.part.channels
    small = hub.part.component.value("low_current_channel_continuous").value
    if circuits:
        unknown = [c for c in circuits if c.breaker_a is None]
        if unknown:
            yield unresolved(
                f"{counted(len(unknown), 'circuit')} without a breaker size",
                *(path for c in unknown for path in c.feeds),
                fix="give each Circuit its breaker_a",
            )
        big = [c for c in circuits if c.breaker_a is not None and (small is None or c.breaker_a > small)]
        light = [c for c in circuits if c.breaker_a is not None and c not in big]
        fed = {path for c in circuits for path in c.feeds}
        if unfed := [c.path for c in controllers if c.path not in fed]:
            yield error(f"no circuit feeds {listed(unfed)}", *unfed, fix="add a Circuit for each of them")
        room = have["low"] + have["switched"]
        need, spill = len(big), max(0, len(light) - room)
        text = f"{len(big)} large and {len(light)} small circuits"
        need += spill  # a small breaker also fits a large channel
    else:
        need, text = len(controllers), counted(len(controllers), "motor controller")
        yield info(
            f"only motor controllers were counted: {need} of {have['high']} high-current channels",
            hub.path,
            fix="give circuits=[...] to Design(...) or validate(...) to count every load",
        )
    if need > have["high"]:
        yield error(
            f"{text} need {need} high-current channels, but {hub.part.description} has {have['high']}",
            hub.path,
            measured=need,
            limit=have["high"],
            fix="remove a motor, or move small loads to a Mini Power Module",
        )


def _is_last_years(season: Any, rule: str) -> bool:
    from frccad.rules import Season, load_season

    return rule in (season if isinstance(season, Season) else load_season(season)).copied


def _main_wire(season: Any) -> tuple[str, Any]:
    """The season's rule for the wires between battery and hub, and its limit, or "" and None."""
    if season is None:
        return "", None
    from frccad.rules import Season, load_season

    package = season if isinstance(season, Season) else load_season(season)
    id = next((id for id, rule in package.rules.items() if "main_wire" in rule.parameters), "")
    limit = package.limit(f"{id}.main_wire") if id else None
    if limit is None or limit.unknown or limit.none or _is_last_years(package, id):
        return id, None
    return id, limit


@check(
    "electrical.wire-sizes",
    "The wires that are drawn are as thick as their circuits and the season say",
    Method.EXACT,
    limits=[
        "rules.power judges the wire of each circuit by its breaker; this only looks whether it can",
        "wires that are not drawn between battery, breaker and hub are not judged at all",
        "a wire between two devices that only use power is taken for a signal wire",
    ],
)
def wire_sizes(ctx: Context) -> Iterator[Finding]:
    circuits: list[Any] = list(ctx.examine(ctx.options.get("circuits") or ()))
    yield from _as_described(ctx, circuits)
    yield from _main_path(ctx)
    if circuits and _season_rule(ctx.season, "wire_size")[1] is None:
        why = (
            "no season is named" if ctx.season is None else "this season's package has no table of wire sizes"
        )
        yield unresolved(
            f"wire and breaker sizes were not checked for {counted(len(circuits), 'circuit')}, because {why}",
            *dict.fromkeys(path for circuit in circuits for path in circuit.feeds),
            fix=NAME_SEASON if ctx.season is None else COPY_TABLE,
        )


def _as_described(ctx: Context, circuits: list[Any]) -> Iterator[Finding]:
    """A wire is bought as it is drawn, so its circuit may not say something else."""
    drawn, others = circuit_wires(ctx.assembly, [c.feeds for c in circuits])
    nobody = [run.path for run in ctx.examine(others)]
    for circuit, wires in zip(circuits, drawn, strict=True):
        for run in wires.power:
            awg = run.wire.gauge_awg
            if awg is None or circuit.wire_awg is None or awg == circuit.wire_awg:
                continue
            thin = awg > circuit.wire_awg  # a larger number is a thinner wire
            yield (error if thin else warning)(
                f"{run.path} is drawn, and will be bought, as {awg} AWG, but its circuit says "
                f"{circuit.wire_awg:g} AWG",
                run.path, *circuit.feeds, measured=awg, limit=circuit.wire_awg, unit="AWG",
                fix="draw the wire that you will use, and write the same size in its Circuit",
            )  # fmt: skip
        if wrong := [run.path for run in wires.on_data]:
            yield warning(
                f"{listed(wrong)} {'brings' if len(wrong) == 1 else 'bring'} power from the hub to a port of "
                f"{listed(list(circuit.feeds))} that is for data",
                *wrong, *circuit.feeds, fix="end it on the port for power, such as power_in",
            )  # fmt: skip
    if nobody and circuits:
        yield unresolved(
            f"no Circuit names what is at the other end of {listed(nobody)}, so the size of "
            f"{'this wire' if len(nobody) == 1 else 'these wires'} from the power hub was not checked",
            *nobody, fix="add a Circuit for each, with its breaker and wire",
        )  # fmt: skip
    if loose := [run.path for run in wire_runs(ctx.assembly) if len(run.ends) < 2 and circuits]:
        yield unresolved(
            f"nobody says what {listed(loose)} {'joins' if len(loose) == 1 else 'join'}, so "
            f"{'its' if len(loose) == 1 else 'their'} size was not checked",
            *loose, fix="draw it with generators.electronics.cable(), from one port to another",
        )  # fmt: skip


def _main_path(ctx: Context) -> Iterator[Finding]:
    """Battery to plug, breaker and hub: no circuit names these wires."""
    runs = list(ctx.examine(main_wires(ctx.assembly)))
    if not runs:
        return
    rule, limit = _main_wire(ctx.season)
    paths = [run.path for run in runs]
    if limit is None:
        yield unresolved(
            f"the size of {counted(len(runs), 'main wire')} was not checked ({listed(paths)}), because "
            f"{'no season is named' if ctx.season is None else 'this season gives no size for them yet'}",
            *paths, fix="name the season whose rules hold" if ctx.season is None else "read the size in this "
            "season's manual, and add main_wire to its rule for the main power, as R609 of 2026 has it",
        )  # fmt: skip
        return
    for run in runs:
        awg = run.wire.gauge_awg
        if awg is None:
            yield unresolved(
                f"the wire size of {run.path} is not known. {rule} asks for {limit.value:g} AWG or thicker",
                run.path, fix="read the size on the cable, and draw it with gauge_awg",
            )  # fmt: skip
        elif awg > limit.value:
            yield error(
                f"{run.path} carries the current of the whole robot in {awg} AWG wire. {rule} asks for "
                f"{limit.value:g} AWG or thicker",
                run.path, measured=awg, limit=limit.value, unit="AWG", fix=f"use {limit.value:g} AWG wire",
            )  # fmt: skip
    if all((run.wire.gauge_awg or 99) <= limit.value for run in runs):
        yield info(f"{counted(len(runs), 'main wire')} of {limit.value:g} AWG or thicker, as {rule} asks")


# Space ----------------------------------------------------------------------------------------------------


def _blockers(
    ctx: Context, pose: str, frame: Frame, size: Vec3, ignore: Callable[[Placed], bool]
) -> list[tuple[Placed, Vec3]]:
    """Parts inside a box that stands on ``frame`` and extends along its +Z, with a point in each overlap."""
    import manifold3d

    x, y, z = (max(s - 2 * SKIN, 0.2) for s in size)
    box = manifold3d.Manifold.cube((x, y, z)).translate((-x / 2, -y / 2, SKIN)).transform(frame.matrix[:3, :])
    x0, y0, z0, x1, y1, z1 = box.bounding_box()
    model = model_of(ctx)
    out = []
    parts = [p for p in model.at(pose) if not ignore(p)]
    for p, b in zip(parts, model.boxes(parts), strict=True):
        if b[0] > x1 or b[1] > y1 or b[2] > z1 or b[3] < x0 or b[4] < y0 or b[5] < z0:
            continue
        solid = model.solid(p.part)
        if solid is None:
            raise MissingDataError(f"a closed mesh for {p.path}, which may block {frame.origin}")
        both = box ^ solid.transform(p.frame.matrix[:3, :])
        if both.volume() > 1.0:
            a, b_, c, d, e, f = both.bounding_box()
            out.append((p, ((a + d) / 2, (b_ + e) / 2, (c + f) / 2)))
    return out


class _Unknown:
    """Parts that cannot be judged because a number is missing. One of them must not hide the others."""

    def __init__(self) -> None:
        self.parts: dict[str, list[str]] = defaultdict(list)

    def add(self, problem: MissingDataError, path: str) -> None:
        if path not in self.parts[str(problem)]:
            self.parts[str(problem)].append(path)

    def findings(self) -> Iterator[Finding]:
        for problem, paths in self.parts.items():
            yield unresolved(f"cannot judge {listed(paths)}: {problem}", *paths)


def _with_interfaces(
    ctx: Context, pose: str, unknown: _Unknown
) -> Iterator[tuple[Placed, dict[str, Interface]]]:
    """Every part whose interfaces can be read."""
    for p in model_of(ctx).at(pose):
        try:
            table = dict(p.part.interfaces())
        except MissingDataError as problem:
            unknown.add(problem, p.path)
            continue
        yield p, table


def _wire_room(port: Port) -> float | None:
    """The room a connector needs. Bare wire of a named gauge needs only its bend."""
    if port.clearance is not None:
        return port.clearance
    gauge = re.search(r"(\d+)\s*AWG", port.connector)
    return bend_radius_min(int(gauge[1])).value if gauge and int(gauge[1]) in _GAUGES else None


_GAUGES = (22, 18, 14, 12, 10, 6)


@check(
    "electrical.ports",
    "Nothing blocks a connector",
    Method.MESH,
    assumes=[
        "a column as wide as the connector and as deep as its plug and bend stands for each connector, "
        f"and one {PROBE:g} mm square for a single wire"
    ],
    limits=[
        "connectors are drawn at the middle of a side when the maker does not publish their position",
        "a plug wider than its socket is not seen",
        "it does not prove that a hand or a screwdriver can reach them",
        "only the home pose is checked",
    ],
)
def ports(ctx: Context) -> Iterator[Finding]:
    silent: dict[str, list[str]] = defaultdict(list)
    shapeless: dict[str, list[str]] = defaultdict(list)
    placeless: dict[str, list[str]] = defaultdict(list)
    unknown = _Unknown()
    for p, table in _with_interfaces(ctx, "home", unknown):
        if isinstance(p.part, Wire):
            continue
        real = p.part.base if isinstance(p.part, Mirrored) else p.part
        if isinstance(real, Device) and not real.ports_known:
            placeless[p.part.description].append(p.path)
        for name, i in table.items():
            if not isinstance(i.spec, Port):
                continue
            room = _wire_room(i.spec)
            if room is None:
                silent[p.part.description].append(f"{p.path}[{name}]")
                continue
            for _ in ctx.examine([i]):
                pass
            across = i.spec.size if isinstance(i.spec, Connector) else (0.0, 0.0)
            if across is None:
                shapeless[p.part.description].append(f"{p.path}[{name}]")
                across = (0.0, 0.0)
            size = (max(across[0], PROBE), max(across[1], PROBE), room)
            try:
                hits = _blockers(
                    ctx, "home", p.frame @ i.frame, size, lambda q, p=p: q.path == p.path or _is_wire(q)
                )
            except MissingDataError as problem:
                unknown.add(problem, p.path)
                continue
            for q, at in hits:
                yield error(
                    f"{q.path} is in the way of {p.path}[{name}], which needs {room:.0f} mm "
                    "for its plug and wire",
                    p.path,
                    q.path,
                    at=at,
                    limit=room,
                    unit="mm",
                    fix="turn or move the device, or route the wire where there is room",
                )
    yield from _unmeasured(silent, shapeless, placeless)
    yield from unknown.findings()


def _unmeasured(
    silent: dict[str, list[str]], shapeless: dict[str, list[str]], placeless: dict[str, list[str]]
) -> Iterator[Finding]:
    """Connectors whose room, width or place nobody has recorded, by the part they belong to."""
    for what, names in silent.items():
        yield unresolved(
            f"nobody has recorded how much room the connectors of {what} need: {listed(names)}",
            *dict.fromkeys(n.partition("[")[0] for n in names),
            fix="measure a real plug with its wire, and pass it as port_room=...",
        )
    for what, names in shapeless.items():
        yield unresolved(
            f"nobody has recorded how wide the connectors of {what} are, so only the middle of each was "
            f"tested: {listed(names)}",
            *dict.fromkeys(n.partition("[")[0] for n in names),
            fix="measure them, and add socket_width and socket_height to that interface in the catalog",
        )
    if placeless:
        yield unresolved(
            f"nobody has recorded where the connectors of {listed(list(placeless))} are",
            *(path for paths in placeless.values() for path in paths),
            fix="check by eye that its plugs can go in",
        )


def _is_wire(p: Placed) -> bool:
    return isinstance(p.part, Wire)


@check(
    "electrical.beams",
    "Nothing blocks a sensor's view",
    Method.MESH,
    assumes=["game pieces are REFERENCE parts, and a sensor is meant to see them"],
    limits=[
        "the view is a box round the real cone, so a part near the sensor's edge can be reported wrongly",
        "only named poses are checked, not the travel between them",
        "sunlight, reflections and clear polycarbonate are not considered",
    ],
)
def beams(ctx: Context) -> Iterator[Finding]:
    hits: dict[tuple[str, str], tuple[list[str], Vec3, Zone]] = {}
    unknown = _Unknown()
    for pose in ctx.poses:
        for p, table in _with_interfaces(ctx, pose, unknown):
            view = table.get(SENSING)
            if view is None or not isinstance(view.spec, Zone):
                continue
            if pose == "home":
                for _ in ctx.examine([view]):
                    pass

            def ignore(q: Placed, p: Placed = p) -> bool:
                return q.path == p.path or q.part.origin is Origin.REFERENCE

            try:
                found = _blockers(ctx, pose, p.frame @ view.frame, view.spec.size, ignore)
            except MissingDataError as problem:
                unknown.add(problem, p.path)
                continue
            for q, at in found:
                hits.setdefault((p.path, q.path), ([], at, view.spec))[0].append(pose)
    for (sensor, blocker), (poses, at, zone) in hits.items():
        always = len(poses) == len(ctx.poses)
        make = error if always else warning
        when = "" if always else f" in {listed(poses)}"
        yield make(
            f"{blocker} is in the {zone.why} of {sensor}{when}",
            sensor,
            blocker,
            at=at,
            fix="move the sensor, or shorten what it looks through"
            if always
            else "check that the code ignores the sensor there, or move it",
        )
    yield from unknown.findings()


@check(
    "electrical.battery-removal",
    "The battery comes straight out",
    Method.MESH,
    assumes=[
        f"parts tagged {REMOVABLE!r}, such as the strap, come off first",
        "one named pose with a clear path is enough, because an arm can be moved away",
    ],
    limits=["only a straight pull is tried", "the cables and the hands that lift it are not modelled"],
)
def battery_removal(ctx: Context) -> Iterator[Finding]:
    batteries = [p for p in ctx.parts if isinstance(p.part, Battery)]
    others = [p.path for p in ctx.parts if _category(p) == "battery" and not isinstance(p.part, Battery)]
    if others:
        yield unresolved(
            f"no removal path is known for {listed(others)}",
            *others,
            fix="use parts.battery.Battery, which declares one",
        )
    for first in ctx.examine(batteries):
        best: tuple[int, str, list[tuple[Placed, Vec3]]] | None = None
        for pose in ctx.poses:
            p = next(q for q in model_of(ctx).at(pose) if q.path == first.path)
            path = p.part.interface(REMOVAL)
            assert isinstance(path.spec, Zone)

            def ignore(q: Placed, own: str = p.path) -> bool:
                return q.path == own or bool(q.tags & {REMOVABLE, "battery_lead"}) or _is_wire(q)

            found = _blockers(ctx, pose, p.frame @ path.frame, path.spec.size, ignore)
            if best is None or len(found) < best[0]:
                best = (len(found), pose, found)
        assert best is not None
        count, pose, found = best
        if count:
            names = [q.path for q, _ in found]
            yield error(
                f"{listed(names)} {'is' if count == 1 else 'are'} above {first.path}, so it "
                "cannot be lifted out" + (f" (best pose: {pose})" if len(ctx.poses) > 1 else ""),
                first.path,
                *names,
                at=found[0][1],
                fix=f"move them, add a pose that clears the battery, or tag quick-release parts "
                f"{REMOVABLE!r}",
            )
        elif pose != "home":
            yield info(f"{first.path} comes out in the pose {pose!r}", first.path)


# Wires and swerve modules ---------------------------------------------------------------------------------


@check(
    "electrical.bend-radius",
    "Declared wires bend gently enough",
    Method.CALCULATION,
    assumes=["the smallest bend is the catalog's: 6 x the outside diameter, a maker's typical figure"],
    limits=[
        "only wires added as parts.electrical.Wire are seen",
        "wires on moving joints need more than this",
    ],
)
def bend_radius(ctx: Context) -> Iterator[Finding]:
    for p in ctx.examine([p for p in ctx.parts if isinstance(p.part, Wire)]):
        assert isinstance(p.part, Wire)
        bend = p.part.tightest_bend()
        limit = p.part.smallest_bend
        if bend is None:
            continue
        if limit.value is None:
            yield unresolved(f"no smallest bend is known for {p.part.description}", p.path)
        elif bend[1] < limit.value - 1e-6:
            yield error(
                f"{p.part.description} bends to {bend[1]:.0f} mm, tighter than the {limit.value:.0f} mm "
                "its size allows",
                p.path,
                measured=bend[1],
                limit=limit.value,
                unit="mm",
                at=p.frame.point(bend[0]),
                fix="move the corners further apart, or use a larger bend_radius",
            )


@check(
    "electrical.swerve-build",
    "Each swerve module is a build that SDS documents",
    Method.EXACT,
    limits=["it cannot see how a real module was built: measure every Vortex screw with the depth gauge"],
)
def swerve_build(ctx: Context) -> Iterator[Finding]:
    modules = [p for p in ctx.parts if p.part.catalog_id == MODULE]
    heights: dict[str, float] = {}
    deep: list[tuple[str, float, float]] = []
    for p in ctx.examine(modules):
        if isinstance(p.part, Mirrored):
            yield error(
                f"{p.path} is a mirrored MK4i, which SDS does not make",
                p.path,
                fix="turn the module for each corner instead: 0, 90, 180 and -90 degrees",
            )
            continue
        if not isinstance(p.part, MK4iBody):
            yield unresolved(f"{p.path} is an MK4i that was not made with parts.swerve.mk4i()", p.path)
            continue
        body = p.part
        level, why = support(body.drive_motor, body.steer_motor)
        if level is Support.INFERRED:
            yield warning(f"{p.path}: {why}", p.path, fix="ask SDS, or use one motor type for both jobs")
        elif level is not Support.DOCUMENTED:
            yield unresolved(f"{p.path}: {why}", p.path, fix="ask SDS, or use a documented motor")
        for guess in body.guesses():
            yield unresolved(
                f"{p.path}: {guess}", p.path, fix=f"add the measured values to {KIT_16T} in the catalog"
            )
        yield from _motor_screws(ctx, p, body, deep)
        heights[p.path] = p.frame.origin[2]
    if deep:
        paths = list(dict.fromkeys(path for path, _, _ in deep))
        _, reach, most = max(deep, key=lambda d: d[1] - d[2])
        yield warning(
            f"the Vortex motor screws of {listed(paths)} go {reach:.2f} mm into the SPARK Flex, and "
            f"more than {most:.2f} mm destroys it", *paths, measured=reach, limit=most, unit="mm",
            fix="check each screw with the depth gauge on the controller, or add a thin washer",
        )  # fmt: skip
    if heights and max(heights.values()) - min(heights.values()) > 0.5:
        yield error(
            "the swerve modules are not all at the same height",
            *heights,
            measured=max(heights.values()) - min(heights.values()),
            limit=0.5,
            unit="mm",
            fix="clamp every module to the same frame height",
        )


def _motor_screws(
    ctx: Context, p: Placed, body: MK4iBody, deep: list[tuple[str, float, float]]
) -> Iterator[Finding]:
    """Do the module's motor holes meet tapped holes? Screws that go in too far are added to ``deep``."""
    prefix = p.path.rpartition("/")[0]
    near = [q for q in ctx.parts if q.path.startswith(f"{prefix}/" if prefix else "")]
    tapped = [
        (q, q.frame.point(q.part.interface("mount").frame.point((x, y, 0))), spec.hole)
        for q in near
        if _category(q) in {"motor", "motor_controller"}
        and "mount" in q.part.interfaces()
        and isinstance(spec := q.part.interface("mount").spec, HolePattern)
        for x, y in spec.points
    ]
    for role in ("drive", "steer"):
        seat = body.interface(f"{role}_motor")
        assert isinstance(seat.spec, HolePattern)
        motors = body.drive_motor if role == "drive" else body.steer_motor
        for x, y in seat.spec.points:
            at = p.frame.point(seat.frame.point((x, y, 0)))
            gap = min((math.dist(at, there) for _, there, _ in tapped), default=math.inf)
            if gap > 0.3:
                yield error(
                    f"a {role} motor screw of {p.path} meets no tapped hole in the motor",
                    p.path,
                    at=at,
                    fix="add the module with mk4i(), which turns the motor to suit",
                )
        if motors == VORTEX:
            plate, name = (body.component, "motor_screw_engagement_vortex")
            if body.on_adapter(role):
                plate, name = (component(KIT_16T), "motor_screw_engagement")
            reach = plate.value(name).value
            most = min(
                (h.depth for q, _, h in tapped if h.depth is not None and _id(q) != VORTEX), default=None
            )
            if reach is None or most is None:
                yield unresolved(f"{p.path}: the {role} motor's screw depth is not known", p.path)
            elif reach > most:
                deep.append((p.path, reach, most))
