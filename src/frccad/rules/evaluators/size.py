"""Perimeter, height, extension and weight."""

from __future__ import annotations

import math
from collections.abc import Callable, Iterator, Sequence
from dataclasses import replace

import numpy as np

from frccad.checks.findings import Finding, Method, Severity, error, info, unresolved, warning
from frccad.checks.motion import placement_error
from frccad.core.assembly import Placed
from frccad.generators.drivetrain import perimeter_margin
from frccad.rules.limits import Limit, at_most
from frccad.rules.registry import evaluator
from frccad.rules.robot import Reach, RobotView, hull_points, is_fastener, mass_of, points, turns_for_ever
from frccad.team.profile import load_profile
from frccad.units import to_inch
from frccad.values import Status

NOISE = 0.1  # mm: the mesh error of a curved part
SHOWN = 6  # part names listed in one message
WAY_STEPS = 361  # places looked at between named poses: a degree apart or less, which misses 0.04 mm at 1 m

SWEEP = (
    "Joint travel is searched on a grid and then refined, one moving body at a time. A robot whose software "
    "keeps joints apart is judged on its named configurations; anything else its joints allow is a warning, "
    "unless one joint has to pass it on the way from one configuration to another. With two joints moving a "
    "part, the way is not known, so it stays a warning."
)


JOINS = 2  # from the frame to what sticks out: the least that a mechanism has
BY_HAND = (
    "The margin for building errors counts two joins: the mechanism on the frame, and the part on the "
    "mechanism. Each has two holes marked by hand and a saw cut, from the team profile. More joins add more."
)


def _several(names: Sequence[str]) -> str:
    more = f" and {len(names) - SHOWN} more" if len(names) > SHOWN else ""
    return ", ".join(names[:SHOWN]) + more


@evaluator(
    "fixed_perimeter",
    Method.MESH,
    limits=[
        "It takes every part that no joint moves as structure. It cannot tell a rigid frame rail from a "
        "flexible sheet, and a flexible part may not define the perimeter."
    ],
)
def fixed_perimeter(robot: RobotView) -> Iterator[Finding]:
    """The perimeter is made of fixed parts in the bumper zone, and nothing that moves is outside it."""
    outline = robot.perimeter
    corners = len(outline.sides)
    yield info(
        f"the robot perimeter is {to_inch(outline.length):.2f} in long with {corners} sides, set by "
        f"{_several(outline.defined_by)}",
        *outline.defined_by,
    )
    if outline.left_out:
        names = [f"{path} ({to_inch(d):.2f} in)" for path, d in outline.left_out]
        yield info(f"left out as minor protrusions: {_several(names)}")


@evaluator(
    "overhang",
    Method.MESH,
    limits=[
        "A part between flush and the protrusion limit is reported for a person to look at, "
        "unless it is a fastener."
    ],
)
def overhang(robot: RobotView, *, protrusion: Limit) -> Iterator[Finding]:
    """Nothing but bumpers and minor protrusions sticks out of the perimeter at the start."""
    robot.require_starting()
    outline, clean = robot.perimeter, True
    for p in robot.body:
        xyz = points(p)
        out = outline.out(xyz[:, :2])
        far = int(np.argmax(out))
        if out[far] <= NOISE:
            continue
        small = out[far] <= protrusion.value
        if small and (is_fastener(p.part) or "protrusion" in p.tags):
            continue
        clean = False
        side = _side_name(robot, xyz[far : far + 1, :2])
        beyond = f"{to_inch(float(out[far])):.2f} in"
        text = f"{p.path} sticks out {beyond} over the {side} in the starting configuration"
        spot = {"at": _spot(xyz[far]), "pose": robot.starting_pose, "measured": float(out[far]), "unit": "mm"}
        if small:
            yield warning(
                f"{text}. That is allowed only for minor protrusions such as bolt heads",
                p.path,
                fix="pull the part in, or tag it 'protrusion' if it really is one",
                limit=protrusion.value,
                **spot,
            )
        else:
            yield error(
                text,
                p.path,
                fix="fold or move it inside the frame before the match starts",
                limit=0.0,
                **spot,
            )
    if clean:
        yield info("nothing but bumpers and minor protrusions is outside the perimeter at the start")


@evaluator(
    "perimeter",
    Method.MESH,
    limits=["The margin for building errors is for a swerve frame of four rails, from the team profile."],
)
def perimeter(robot: RobotView, *, limit: Limit) -> Iterator[Finding]:
    """The length of the robot perimeter."""
    outline = robot.perimeter
    yield at_most(
        "the robot perimeter",
        outline.length,
        limit,
        *outline.defined_by,
        fix="shorten the frame's length or width",
    )
    margin = perimeter_margin()
    if not (limit.none or limit.unknown) and 0 <= (left := limit.value - outline.length) < margin:
        yield warning(
            f"saw cuts and drill guides may add {limit.show(margin)} to the string round a frame, and only "
            f"{limit.show(left)} is left",
            *outline.defined_by,
            fix=f"make the frame {limit.show((margin - left) / 2)} shorter or narrower",
        )


@evaluator(
    "height",
    Method.MESH,
    limits=[SWEEP, BY_HAND, "Cables, hoses and antennas count too, if they are not in the model."],
)
def height(robot: RobotView, *, limit: Limit, pose: str) -> Iterator[Finding]:
    """The robot's height above the floor, at the start or in every configuration of a match."""
    robot.require_floor()
    if pose == "starting":
        robot.require_starting()
        yield _by_hand(_height_at(robot, "starting", robot.starting_pose, robot.parts, limit), limit)
        return
    if pose != "match":
        raise ValueError(f"height knows the poses 'starting' and 'match', not {pose!r}")
    found = [_height_at(robot, n, p, robot.parts_at(p), limit) for n, p in robot.match_poses.items()]
    yield from _worst(found, limit)
    yield from _travel(robot, found, limit, lambda r: (r.top, r.top_pose), "to a height that")


def _height_at(
    robot: RobotView, name: str, pose: dict[str, float], parts: Sequence[Placed], limit: Limit
) -> Finding:
    tops = [float(points(p)[:, 2].max()) for p in parts]
    i = int(np.argmax(tops))
    peak = points(parts[i])
    return at_most(
        f"the height in the {name!r} configuration",
        tops[i],
        limit,
        parts[i].path,
        fix="lower the tallest part",
        at=_spot(peak[int(np.argmax(peak[:, 2]))]),
        pose=pose,
    )


@evaluator(
    "extension",
    Method.MESH,
    limits=[SWEEP, BY_HAND, "Game pieces held by the robot are not part of it and do not count."],
)
def extension(robot: RobotView, *, limit: Limit) -> Iterator[Finding]:
    """How far the robot reaches beyond its perimeter, measured level, in every configuration of a match."""
    outline = robot.perimeter
    found = []
    for name, pose in robot.match_poses.items():
        far, worst, spot = 0.0, None, None
        for p in robot.parts_at(pose):
            if robot.is_bumper(p):
                continue
            xyz = points(p)
            out = outline.out(xyz[:, :2])
            if out.max() > far:
                far, worst, spot = float(out.max()), p, xyz[int(np.argmax(out))]
        names = [worst.path] if worst else []
        where = f" over the {_side_name(robot, spot[None, :2])}" if spot is not None and far > NOISE else ""
        found.append(
            at_most(
                f"the extension{where} in the {name!r} configuration",
                far,
                limit,
                *names,
                fix="shorten the mechanism or limit its travel",
                at=None if spot is None else _spot(spot),
                pose=pose,
            )
        )
    yield from _worst(found, limit)
    yield from _travel(
        robot, found, limit, lambda r: (r.out, r.out_pose), "past the perimeter by a distance that"
    )


@evaluator(
    "one_direction",
    Method.MESH,
    limits=[
        SWEEP,
        "Parts that stick out no further than a minor protrusion are ignored. The allowance for parts that "
        "flex during a match is not modelled.",
    ],
)
def one_direction(robot: RobotView, *, limit: Limit) -> Iterator[Finding]:
    """The robot extends over only so many sides at once, and stays straight out from the side it is over."""
    if limit.none:
        yield info("this season does not limit how many sides the robot extends over at once")
        return
    if limit.unknown:
        note = f" ({limit.record.note})" if limit.record.note else ""
        yield unresolved(
            f"it is not known whether the robot may extend over more than one side at once{note}"
        )
        return
    named = [f for name, pose in robot.match_poses.items() for f in _sides_in_pose(robot, name, pose, limit)]
    if named:
        yield from named
        return
    reachable = list(_sides_in_reach(robot, limit))
    yield from reachable or [info("no configuration extends over more sides than allowed")]


def _sides_in_pose(robot: RobotView, name: str, pose: dict[str, float], limit: Limit) -> Iterator[Finding]:
    sides = robot.perimeter.sides
    over: dict[int, list[str]] = {}
    for p in robot.parts_at(pose):
        if not robot.is_bumper(p):
            for i in robot.sides_over(points(p)[:, :2]):
                over.setdefault(i, []).append(p.path)
    past_corner = over.pop(-1, [])
    if past_corner:
        yield error(
            f"in the {name!r} configuration {_several(past_corner)} reaches past a corner, outside the "
            "straight projection of any side",
            *past_corner,
            fix="keep the mechanism narrower than the side it extends over",
            pose=pose,
        )
    where = " and ".join(f"the {sides[i].name} ({_several(paths)})" for i, paths in over.items())
    names = tuple(dict.fromkeys(n for group in over.values() for n in group))
    if len(over) > limit.value:
        yield error(
            f"in the {name!r} configuration the robot extends over {len(over)} sides at once: {where}; "
            f"the maximum is {limit.value:.0f}",
            *names,
            fix="retract one mechanism before the other goes out",
            measured=len(over),
            limit=limit.value,
            pose=pose,
        )
    elif any(sides[i].round for i in over):
        yield error(
            f"in the {name!r} configuration the robot extends over a rounded part of the perimeter: {where}. "
            "A curve counts as endless sides",
            *names,
            fix="extend over a straight side",
            pose=pose,
        )


def _sides_in_reach(robot: RobotView, limit: Limit) -> Iterator[Finding]:
    """What the joints allow, beyond the poses that somebody named."""
    reaching = [r for r in robot.reaches if r.sides]
    crossing = list(_breaking(robot, lambda r: r.crossing is not None))
    for r, forced in crossing:
        names = [p.path for p in r.parts]
        text = f"the travel of {_several(names)} takes it over more than one side, or past a corner"
        yield _reachable(robot, r, error(text, *names), r.crossing or {}, forced)
    over = {i for r in reaching for i in r.sides if i >= 0}
    if len(over) > limit.value and not crossing:
        names = [p.path for r in reaching for p in r.parts]
        listed = ", ".join(sorted({robot.perimeter.sides[i].name for i in over}))
        yield warning(
            f"different mechanisms can extend over the {listed} at the same time",
            *names,
            fix="stop that in software or with a mechanical interlock, and show it at inspection",
        )


@evaluator(
    "floor_contact",
    Method.MESH,
    limits=[
        SWEEP,
        "It only checks a flat floor. Field elements that a mechanism could push against are not in it.",
    ],
)
def floor_contact(robot: RobotView) -> Iterator[Finding]:
    """No mechanism can push against the floor and lift the bumpers out of their zone."""
    robot.require_floor()
    clean = True
    for name, pose in robot.match_poses.items():
        for p in robot.parts_at(pose):
            low = float(points(p)[:, 2].min())
            if p.moves_with and low < -1.0:
                clean = False
                yield error(
                    f"in the {name!r} configuration {p.path} is {to_inch(-low):.2f} in below the floor, so "
                    "it "
                    "would lift the robot",
                    p.path,
                    fix="limit the travel of the joint",
                    measured=low,
                    limit=0.0,
                    unit="mm",
                    pose=pose,
                )
    for reach, forced in _breaking(robot, lambda r: r.bottom < -1.0) if clean else ():
        clean = False
        names = [p.path for p in reach.parts]
        text = f"the travel of {_several(names)} goes {to_inch(-reach.bottom):.2f} in below the floor"
        yield _reachable(robot, reach, error(text, *names), reach.bottom_pose, forced)
    if clean:
        yield info("no mechanism reaches below the floor")


def _travel(
    robot: RobotView, found: list[Finding], limit: Limit,
    far: Callable[[Reach], tuple[float, dict[str, float]]], where: str,
) -> Iterator[Finding]:  # fmt: skip
    """The places that the joints go to beside the named poses: past the limit, or else close to it."""
    if limit.none or limit.unknown or any(f.severity is Severity.ERROR for f in found):
        return

    def judged(reach: Reach) -> Finding:
        names = [p.path for p in reach.parts]
        return at_most(f"the travel of {_several(names)} takes it {where}", far(reach)[0], limit, *names)

    past = list(_breaking(robot, lambda r: far(r)[0] > limit.at_inspection + NOISE))
    for reach, forced in past:
        yield _reachable(robot, reach, judged(reach), far(reach)[1], forced)
    if past or any(_by_hand(f, limit) is not f for f in found):
        return
    for reach, forced in _breaking(robot, lambda r: _by_hand(judged(r), limit).severity is Severity.WARNING):
        if forced or not robot.names_an_extended_pose:  # or software can keep the robot away from there
            yield _reachable(robot, reach, _by_hand(judged(reach), limit), far(reach)[1], forced)


def _breaking(robot: RobotView, breaks: Callable[[Reach], bool]) -> Iterator[tuple[Reach, bool]]:
    """Each moving body that breaks a rule somewhere in its travel, and whether it has to pass that place."""
    for reach in filter(breaks, robot.reaches):
        way = _on_the_way(robot, reach)
        forced = way is not None and breaks(way)
        yield (way if way is not None and forced else reach), forced


def _on_the_way(robot: RobotView, reach: Reach) -> Reach | None:
    """How far a body gets between its named poses, or None when it need not go that way.

    One joint passes every value between its lowest and its highest named one. Two joints can go round, and so
    can a joint that turns for ever.
    """
    name, *others = reach.joints
    joint, named = robot.assembly.joints()[name], [pose[name] for pose in robot.match_poses.values()]
    if others or min(named) == max(named) or turns_for_ever(joint):
        return None
    lead = reach.parts[0]
    cloud = hull_points(np.vstack([lead.frame.inverse().points(points(p)) for p in reach.parts]))
    way = []
    for value in np.linspace(min(named), max(named), max(WAY_STEPS, math.ceil(max(named) - min(named)) + 1)):
        pose = robot.assembly.pose({name: float(value)})
        xyz = robot.frame_of(lead.path, pose).points(cloud)
        out = float(robot.perimeter.out(xyz[:, :2]).max())
        way.append((out, float(xyz[:, 2].max()), float(xyz[:, 2].min()), robot.sides_over(xyz[:, :2]), pose))
    far, high, low = max(way, key=lambda w: w[0]), max(way, key=lambda w: w[1]), min(way, key=lambda w: w[2])
    return replace(
        reach,
        out=far[0], out_pose=far[-1], top=high[1], top_pose=high[-1], bottom=low[2], bottom_pose=low[-1],
        sides=frozenset().union(*(w[3] for w in way)),
        crossing=next((w[-1] for w in way if len(w[3]) > 1 or -1 in w[3]), None),
    )  # fmt: skip


def _reachable(
    robot: RobotView, reach: Reach, finding: Finding, pose: dict[str, float], forced: bool
) -> Finding:
    """A pose the joints allow but no configuration names. ``forced`` when the way to one goes through it.

    With named poses, software may prevent the others.
    """
    values = ", ".join(f"{k}={v:.0f}" for k, v in pose.items() if any(k in p.moves_with for p in reach.parts))
    if forced:
        joint = reach.joints[0]
        order = sorted((p[joint], name) for name, p in robot.match_poses.items())
        before = [name for value, name in order if value <= pose[joint]][-1]
        after = next(name for value, name in order if value >= pose[joint])
        return replace(
            finding,
            message=f"{finding.message} (at {values}). It has to pass here between {before!r} and {after!r}",
            fix="shorten the mechanism or move its pivot. Software cannot go round a place that the joint "
            "has to pass",
            pose=pose,
        )
    if not robot.names_an_extended_pose:
        fix = "reduce the joint's limits, or name the poses used in a match with configure()"
        return replace(finding, message=f"{finding.message} (at {values})", fix=fix, pose=pose)
    return replace(
        finding,
        severity=Severity.WARNING,
        pose=pose,
        message=(
            f"{finding.message} (at {values}). No named configuration goes there, so only software "
            "prevents it"
        ),
        fix=(
            "tighten the joint limits with a hard stop, or be ready to demonstrate the software "
            "limit at inspection"
        ),
    )


def _by_hand(finding: Finding, limit: Limit) -> Finding:
    """The same finding, but a warning when hand-made parts could take the robot past the limit."""
    margin = JOINS * (placement_error(load_profile()) or 0.0)
    if limit.none or limit.unknown or finding.severity is not Severity.INFO or not finding.measured:
        return finding
    left = limit.value - finding.measured
    if left >= margin:
        return finding
    return replace(
        finding,
        severity=Severity.WARNING,
        message=f"{finding.message}. Holes and cuts made by hand can add {limit.show(margin)}, so the real "
        "robot may fail inspection",
        fix=f"take {limit.show(margin - left)} or more off, and measure the finished robot before the event",
    )


def _worst(found: list[Finding], limit: Limit) -> Iterator[Finding]:
    """Every problem, or when there is none the finding closest to its limit."""
    bad = [f for f in found if f.severity in {Severity.ERROR, Severity.WARNING}]
    if bad:
        yield from bad
    elif found:
        yield _by_hand(max(found, key=lambda f: f.measured or 0.0), limit)


def _side_name(robot: RobotView, xy: np.ndarray) -> str:
    i = int(robot.perimeter.over(xy)[0])
    return f"{robot.perimeter.sides[i].name} side" if i >= 0 else "corner"


def _spot(xyz: np.ndarray) -> tuple[float, float, float]:
    x, y, z = (float(v) for v in xyz)
    return x, y, z


_LEAVE_OUT = {
    "bumper": "bumpers",
    "battery": "battery",
    "battery_lead": "battery lead",
    "event_tag": "event tags",
}


@evaluator(
    "weight",
    Method.CALCULATION,
    limits=[
        "It adds up the parts in this model. Wire, tape, paint, adhesive and anything else not modelled is "
        "missing, so a real robot is heavier.",
        "It weighs the mechanisms in this one model. Swappable mechanisms modelled elsewhere "
        "are not included.",
    ],
)
def weight(robot: RobotView, *, limit: Limit, leave_out: list[str]) -> Iterator[Finding]:
    """The weight of the robot, with the exclusions the rule lists."""
    if unknown := set(leave_out) - set(_LEAVE_OUT):
        raise ValueError(f"cannot leave out {', '.join(sorted(unknown))}; known: {', '.join(_LEAVE_OUT)}")
    if "bumper" not in leave_out and not robot.bumpers:
        yield unresolved(
            "this limit includes the bumpers, and there are none in the model", fix="add the bumpers, tagged"
        )
        return
    total, count, estimated, missing = 0.0, 0, 0, []
    skip = {p.path for p in robot.batteries} if "battery" in leave_out else set()
    for p in robot.parts:
        if p.path in skip or ("bumper" in leave_out and robot.is_bumper(p)):
            continue
        if any(tag in p.tags for tag in ("battery_lead", "event_tag") if tag in leave_out):
            continue
        mass = mass_of(p.part)
        count += 1
        if mass.value is None:
            missing.append(p.path)
            continue
        total += mass.value
        estimated += mass.status.rank > Status.CALCULATED.rank
    without = ", ".join(_LEAVE_OUT[name] for name in leave_out)
    of = f"{count} parts" if not missing else f"only the {count - len(missing)} parts whose mass is known"
    what = f"the weight of {of}, without {without},"
    judged = at_most(what, total, limit, fix="remove material, or choose lighter parts")
    yield judged
    if missing:
        n = len(missing)
        yield unresolved(
            f"{n} part{' has' if n == 1 else 's have'} no known mass, so the weight is at least "
            f"{limit.show(total)}: {_several(missing)}",
            *missing,
            fix="weigh them, and enter the mass in the catalog with its source",
            measured=total,
            repeats=("robot.mass", *missing),
        )
    if estimated:
        yield info(f"{estimated} of the {count} masses are estimates, not measured or published values")
