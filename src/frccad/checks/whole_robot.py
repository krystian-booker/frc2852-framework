"""Checks on the robot as a whole: mass, balance, ground clearance, service access and honest geometry.

A robot stands on the floor at z = 0, as the robot frame says. When three or more parts touch that plane the
checks treat the assembly as a robot and work out tipping and ground clearance. For a mechanism on its own
those two do not apply, and the report says so::

    from frccad.checks.suite import summary, validate

    print(summary(validate(robot, only=["robot"])))
"""

from __future__ import annotations

import math
from collections import defaultdict
from collections.abc import Iterator, Mapping, Sequence
from dataclasses import dataclass, field
from typing import Any

import numpy as np
from numpy.typing import NDArray

from frccad.calc.shafts import declared
from frccad.calc.stability import Stance as DeclaredStance
from frccad.catalog.registry import catalog
from frccad.checks.context import Context
from frccad.checks.findings import Finding, Method, check, error, info, unresolved, warning
from frccad.checks.geometry import Model, counted, listed, model_of
from frccad.checks.interference import CONTACT_DEPTH, MESH_TOLERANCE
from frccad.checks.motion import Kinematics
from frccad.checks.structure import joins_of
from frccad.core.assembly import Assembly, Placed
from frccad.core.frames import Vec3
from frccad.core.interfaces import Zone
from frccad.core.part import LOD, MassProperties, Origin, Representation
from frccad.units import to_inch, to_lb
from frccad.values import MissingDataError

ON_FLOOR = 1.0  # mm: a part whose lowest point is this close to z = 0 stands on the floor

# Peak traction as a fraction of weight. Team 971 gives 1.1 to 1.3 (docs/research/07, section 11); the upper
# end is used because more grip makes tipping easier. Status: provisional.
GRIP = 1.3
TURN_STEP = 45  # degrees between the angles tried: at worst 8 % of the reach is missed, 1 - cos(22.5)
SAME_CENTRE = 1.0  # mm: a pose that moves the centre of gravity less than this is not worth a line
REMOVABLE = "removable"  # tag for a part that comes off without tools, such as a battery strap


# Mass -------------------------------------------------------------------------------------------------------


@dataclass
class Masses:
    """What is known about the mass of every part that is on the robot."""

    known: list[tuple[Placed, float, Vec3]] = field(default_factory=list)  # part, kg, centre in part frame
    unknown: list[tuple[Placed, str]] = field(default_factory=list)
    soft: float = 0.0  # kg that comes from an estimate or an unconfirmed source

    @property
    def total(self) -> float:
        return sum(m for _, m, _ in self.known)

    def centre(self, frames: Mapping[str, Any]) -> Vec3:
        """Centre of gravity of the parts whose mass is known, with the parts at ``frames``."""
        points = np.array([frames[p.path].point(c) for p, _, c in self.known])
        weights = np.array([m for _, m, _ in self.known])
        x, y, z = (points * weights[:, None]).sum(axis=0) / weights.sum()
        return float(x), float(y), float(z)


def masses_of(ctx: Context) -> Masses:
    """The mass of every part except reference parts. Unknown masses are listed, never guessed."""
    model, out = model_of(ctx), Masses()
    table: dict[str, tuple[MassProperties | None, str]] = {}
    for p in ctx.parts:
        if p.part.origin is Origin.REFERENCE:
            continue
        key = model.key(p.part)
        if key not in table:
            try:
                found = p.part.mass_properties()
                table[key] = (found, found.mass.note or "no mass recorded")
            except MissingDataError as problem:
                table[key] = (None, str(problem))
            except Exception as problem:
                table[key] = (None, f"its shape could not be built: {problem}")
        properties, why = table[key]
        if properties is None or properties.mass.value is None:
            out.unknown.append((p, why))
        else:
            out.known.append((p, properties.mass.value, properties.center))
            if not properties.mass.status.is_firm:
                out.soft += properties.mass.value
    return out


def subsystem_of(ctx: Context, path: str) -> str:
    """The direct child of the robot that a part belongs to."""
    head = path.partition("/")[0]
    return head if isinstance(ctx.assembly.nodes[head].item, Assembly) else "(parts at the top level)"


@check(
    "robot.mass",
    "The mass of the robot is known",
    Method.CALCULATION,
    assumes=["catalog masses are for the part as sold", "made parts are solid stock of one material"],
    limits=[
        "wire, tape, zip ties, paint and any screws that are not modelled are not included",
        "does not compare the mass with a limit; the season rules and the subsystem contracts do",
    ],
)
def mass(ctx: Context) -> Iterator[Finding]:
    masses = masses_of(ctx)
    for _ in ctx.examine([*masses.known, *masses.unknown]):
        pass
    if masses.unknown:
        kinds: dict[str, list[Placed]] = defaultdict(list)
        reasons = {}
        for p, why in masses.unknown:
            kinds[p.part.description].append(p)
            reasons[p.part.description] = why
        rows = sorted(kinds.items(), key=lambda k: -len(k[1]))
        yield unresolved(
            f"the mass of {counted(len(masses.unknown), 'part')} is not known, so the total is too low: "
            f"{listed([f'{len(ps)} x {name} ({reasons[name]})' for name, ps in rows], 6)}",
            *(p.path for p, _ in masses.unknown),
            fix="add each mass to the catalog with its source, or weigh the part",
            measured=len(masses.unknown),
            limit=0,
        )
    if not masses.known:
        return
    by_subsystem: dict[str, float] = defaultdict(float)
    for p, m, _ in masses.known:
        by_subsystem[subsystem_of(ctx, p.path)] += m
    rows = sorted(by_subsystem.items(), key=lambda r: -r[1])
    soft = f". {masses.soft:.2f} kg of it is estimated or unconfirmed" if masses.soft else ""
    least = "at least " if masses.unknown else ""
    yield info(
        f"mass is {least}{masses.total:.2f} kg ({to_lb(masses.total):.1f} lb){soft}. By subsystem: "
        f"{listed([f'{name} {m:.2f} kg' for name, m in rows], 12)}",
        measured=masses.total,
        unit="kg",
        data={
            "by_subsystem_kg": dict(rows),
            "unknown_parts": [p.path for p, _ in masses.unknown],
            "estimated_kg": masses.soft,
        },
    )


# Balance ----------------------------------------------------------------------------------------------------


def _poses_to_try(ctx: Context) -> dict[str, Mapping[str, float]]:
    """The named poses, and from each of them every joint at both ends of its travel and at angles between."""
    joints = ctx.assembly.joints()
    out: dict[str, Mapping[str, float]] = dict(ctx.poses)
    for name, pose in ctx.poses.items():
        free = {k: v for k, v in pose.items() if joints[k].follows is None}
        for k in free:
            j = joints[k]
            values = [v for v in (j.lower, j.upper) if math.isfinite(v)]
            if j.kind == "revolute":
                start = j.lower if math.isfinite(j.lower) else -180.0
                span = min(j.upper - start, 360.0)
                values += [start + TURN_STEP * n for n in range(math.ceil(span / TURN_STEP))]
            for value in dict.fromkeys(values):
                out[f"{name} with {k}={value:g}"] = ctx.assembly.pose({**free, k: value})
    return out


@dataclass(frozen=True, slots=True)
class Stance:
    """The robot on its wheels: the outline of its contact with the floor, counter-clockwise."""

    outline: NDArray[np.float64]
    feet: frozenset[str]

    def edge(self, x: float, y: float) -> tuple[float, str]:
        """Distance from a point to the nearest side of the outline, negative outside, and which side."""
        best = (math.inf, "")
        corners = self.outline
        for a, b in zip(corners, np.roll(corners, -1, axis=0), strict=True):
            along = (b - a) / np.linalg.norm(b - a)
            outward = np.array((along[1], -along[0]))
            side = {0: "front", 1: "left", 2: "back", 3: "right"}[
                round(math.degrees(math.atan2(outward[1], outward[0])) / 90) % 4
            ]
            best = min(best, (float((a - (x, y)) @ outward), side))
        return best


def stance_of(ctx: Context) -> Stance | None:
    """What the robot stands on, or None when fewer than three points touch the floor.

    Only parts that touch the floor in every pose count, so an intake that comes down to the floor does not
    hold the robot up.
    """
    from scipy.spatial import ConvexHull, QhullError

    model = model_of(ctx)
    feet: set[str] | None = None
    for pose in model.poses:
        low = {
            p.path
            for p in model.at(pose)
            if p.part.origin is not Origin.REFERENCE and abs(_lowest(model, p)) <= ON_FLOOR
        }
        feet = low if feet is None else feet & low
    points = []
    for p in model.at("home"):
        if p.path in (feet or set()):
            v = p.frame.points(model.outline(p.part))
            points.append(v[v[:, 2] <= v[:, 2].min() + MESH_TOLERANCE][:, :2])
    try:
        flat = np.vstack(points)
        return Stance(flat[ConvexHull(flat).vertices], frozenset(feet or ()))
    except (ValueError, QhullError):  # no points, or all of them in one line
        return None


def _lowest(model: Model, p: Placed) -> float:
    return float(p.frame.points(model.outline(p.part))[:, 2].min())


@check(
    "robot.centre-of-gravity",
    "Where the centre of gravity is, and how far it moves",
    Method.CALCULATION,
    assumes=["game pieces are not carried"],
    limits=[
        "parts with no known mass are left out, which moves the result by an unknown amount",
        f"moves one joint at a time from each named pose, to both ends and every {TURN_STEP} degrees",
    ],
)
def centre_of_gravity(ctx: Context) -> Iterator[Finding]:
    masses = masses_of(ctx)
    if masses.total <= 0:
        return
    centres = _centres(ctx, masses)
    for _ in ctx.examine(centres):
        pass
    if masses.unknown:
        yield unresolved(
            f"the centre of gravity leaves out {counted(len(masses.unknown), 'part')} with no known mass, so "
            "it is not reliable",
            *(p.path for p, _ in masses.unknown),
            fix="supply the masses listed by robot.mass",
            repeats=("robot.mass", *(p.path for p, _ in masses.unknown)),
        )
    named = [
        f"{name} ({x:.0f}, {y:.0f}, {z:.0f})" for name, (x, y, z) in centres.items() if name in ctx.poses
    ]
    high = max(centres, key=lambda n: centres[n][2])
    home = centres["home"]
    far = max(centres, key=lambda n: math.dist(centres[n], home))
    text = f"centre of gravity in mm (X, Y, Z): {listed(named, 8)}"
    if len(centres) > 1:
        text += (
            f". Highest: {centres[high][2]:.0f} mm ({to_inch(centres[high][2]):.1f} in) at {high}. "
            f"It moves up to {math.dist(centres[far], home):.0f} mm from home, at {far}"
        )
    yield info(text, at=home, measured=centres[high][2], unit="mm", data={"by_pose_mm": centres})


def _centres(ctx: Context, masses: Masses) -> dict[str, Vec3]:
    out, moves = {}, Kinematics(model_of(ctx))
    for name, pose in _poses_to_try(ctx).items():
        moved = {chain: moves.carry(chain, pose) for chain in {p.moves_with for p, _, _ in masses.known}}
        centre = masses.centre({p.path: moved[p.moves_with] @ p.frame for p, _, _ in masses.known})
        if name in ctx.poses or math.dist(centre, out["home"]) > SAME_CENTRE:
            out[name] = centre
    return out


@check(
    "robot.tipping",
    "The robot does not tip itself over",
    Method.CALCULATION,
    assumes=[
        f"wheels grip up to {GRIP:g} times the robot's weight (provisional, from team 971's range), unless a "
        "Stance declares their grip",
        "in poses that a Stance does not list the robot stands still",
        "the floor is level carpet and the robot is rigid",
        "parts that touch z = 0 in every pose are its feet",
    ],
    limits=[
        "contact with other robots, ramps, bumps and moving a mechanism quickly are not included",
        f"moves one joint at a time from each named pose, to both ends and every {TURN_STEP} degrees",
        "needs every mass; missing ones are reported by robot.centre-of-gravity",
        "wheel contact points are read from the mesh, to within about 3 mm",
    ],
)
def tipping(ctx: Context) -> Iterator[Finding]:
    stance, masses = stance_of(ctx), masses_of(ctx)
    if stance is None:
        if modules := _of_category(ctx, "swerve_module"):
            low = min(_lowest(model_of(ctx), p) for p in modules)
            yield unresolved(
                "the robot has swerve modules, but fewer than three points touch the floor at z = 0, so "
                f"tipping and ground clearance were not checked. The lowest module is at z = {low:.1f} mm",
                *(p.path for p in modules),
                fix="place the drivetrain so that its wheels touch z = 0",
            )
        return
    if masses.total <= 0:
        return
    rows, under = [], {}
    for name, (x, y, z) in _centres(ctx, masses).items():
        for _ in ctx.examine([name]):
            pass
        edge, side = stance.edge(x, y)
        if z > 0:
            rows.append((edge / z, edge, side, name, (x, y, z)))
        else:
            under[name] = (x, y, z)
    if under:
        yield _under_the_floor(ctx, under)
    if not rows:
        return
    stances = [s for _, _, s in declared(ctx.assembly, DeclaredStance)]
    grip = max((s.grip for s in stances), default=GRIP)
    listed_poses = {p for s in stances for p in s.poses} & {*ctx.poses}
    drives_in = (listed_poses or None) if all(s.poses for s in stances) else None  # None is any pose
    moving = [r for r in rows if r[1] <= 0 or drives_in is None or r[3] in drives_in]
    limit, edge, side, name, centre = min(moving or rows)
    data: dict[str, Any] = {"tips_at_g": {row[3]: round(row[0], 3) for row in rows}}
    pose = _poses_to_try(ctx)[name]
    # With every mass known, performance.tipping judges the poses the robot drives in by the declared Stance.
    judged = stances and not masses.unknown and (drives_in is None or name in drives_in)
    again = ("performance.tipping",) if judged else ()
    if edge <= 0:
        yield error(
            f"the robot falls over at {name}: its centre of gravity is {-edge:.0f} mm outside its wheels, "
            f"towards the {side}",
            fix="move weight inward, reduce how far the mechanism reaches, or widen the wheelbase",
            measured=edge, limit=0.0, unit="mm", at=centre, pose=dict(pose), data=data, repeats=again,
        )  # fmt: skip
    elif limit < grip and moving:
        others = sum(r[0] < grip for r in moving) - 1
        tilt = math.degrees(math.atan(limit))
        yield warning(
            f"at {name} the robot tips towards the {side} at {limit:.2f} g ({tilt:.0f} degrees of tilt), but "
            f"its wheels can brake at up to {grip:g} g. The centre of gravity is {centre[2]:.0f} mm high and "
            f"{edge:.0f} mm from the wheel line" + (f". {others} more poses also tip" if others else ""),
            fix=f"lower the centre of gravity below {edge / grip:.0f} mm, widen the wheelbase, or limit "
            "acceleration in this pose",
            measured=limit, limit=grip, unit="g", at=centre, pose=dict(pose), data=data, repeats=again,
        )  # fmt: skip
    else:
        yield info(
            f"the robot tips at {limit:.2f} g in {'its' if drives_in is None else 'the'} worst pose"
            f"{'' if drives_in is None else ' it drives in'}, {name}, towards the {side}",
            data=data,
            repeats=again,
        )


def _under_the_floor(ctx: Context, under: dict[str, tuple[float, float, float]]) -> Finding:
    name = min(under, key=lambda n: under[n][2])
    more = f", and so it is in {counted(len(under) - 1, 'more pose')}" if len(under) > 1 else ""
    return unresolved(
        f"the centre of gravity is {-under[name][2]:.0f} mm below the floor (z = 0) at {name}{more}, so "
        "nobody can tell whether the robot tips there",
        fix="place the robot so that its wheels touch z = 0 and everything else is above it",
        measured=under[name][2], limit=0.0, unit="mm", at=under[name], pose=dict(_poses_to_try(ctx)[name]),
    )  # fmt: skip


def _of_category(ctx: Context, category: str) -> list[Placed]:
    table = catalog()
    return [p for p in ctx.parts if (c := table.get(p.part.catalog_id or "")) and c.category == category]


# Ground clearance -------------------------------------------------------------------------------------------


@check(
    "robot.ground-clearance",
    "Nothing drags on the floor or goes through it",
    Method.MESH,
    assumes=["the floor is flat at z = 0", "parts that touch the floor in every pose are wheels"],
    limits=[
        "ramps, bumps and carpet seams are not considered; the season decides how much clearance they need",
        "wheel wear, frame sag and carpet compression are not included",
        "runs only when three or more parts touch z = 0",
    ],
)
def ground_clearance(ctx: Context) -> Iterator[Finding]:
    model, stance = model_of(ctx), stance_of(ctx)
    if stance is None:
        return
    lowest: dict[str, tuple[float, str, Placed]] = {}
    for pose in model.poses:
        for p in model.at(pose):
            if p.path in stance.feet or p.part.origin is Origin.REFERENCE:
                continue
            z = _lowest(model, p)
            if p.path not in lowest or z < lowest[p.path][0]:
                lowest[p.path] = (z, pose, p)
    for _ in ctx.examine(lowest):
        pass
    through: dict[tuple[str, ...], list[str]] = defaultdict(list)  # what moves as one body, lowest first
    for path, (z, _, p) in sorted(lowest.items(), key=lambda r: r[1][0]):
        if z < -0.5:
            through[p.moves_with].append(path)
    for paths in through.values():
        z, pose, p = lowest[paths[0]]
        more = f". {_rest([(q, -lowest[q][0]) for q in paths[1:]], 'deep')}" if len(paths) > 1 else ""
        yield error(
            f"{paths[0]} goes {-z:.1f} mm through the floor at pose {pose}{more}",
            *paths,
            fix="raise it, or stop the joint earlier",
            measured=z, limit=0.0, unit="mm", at=p.frame.origin, pose=model.poses[pose],
            data={"lowest_mm": {q: round(lowest[q][0], 2) for q in paths}},
        )  # fmt: skip
    fixed = sorted((z, path) for path, (z, _, p) in lowest.items() if not p.moves_with and z >= -0.5)
    if fixed:
        z, path = fixed[0]
        normal = catalog()["sds.chassis-lowering-kit"].value("ground_clearance")
        if normal.value is not None and z < normal.value:
            low = [(q, h) for h, q in fixed if h < normal.value]
            more = f". {_rest(low[1:], 'up')}" if len(low) > 1 else ""
            yield warning(
                f"{path} is only {z:.1f} mm above the floor, lower than the {normal.value:.1f} mm that SDS's "
                f"chassis lowering kit leaves{more}",
                *(q for q, _ in low),
                fix="raise the frame or the part",
                measured=z, limit=normal.value, unit="mm", data={"lowest_mm": dict(low)},
            )  # fmt: skip
        yield info(
            f"the lowest fixed part above the floor is {path}, {z:.1f} mm ({to_inch(z):.2f} in) up",
            path,
            measured=z,
            unit="mm",
        )


def _rest(parts: list[tuple[str, float]], where: str) -> str:
    """The parts after the worst one, each with its height or depth in mm."""
    names = listed([f"{path} ({mm:.1f} mm {where})" for path, mm in parts], 6)
    return f"The same goes for {counted(len(parts), 'more part')}: {names}"


# Representation ---------------------------------------------------------------------------------------------


@check(
    "robot.representation",
    "How true the shapes are",
    Method.EXACT,
    limits=["reports what each part says about its own shape"],
)
def representation(ctx: Context) -> Iterator[Finding]:
    kinds: dict[Representation, dict[str, list[Placed]]] = defaultdict(lambda: defaultdict(list))
    for p in ctx.examine(ctx.parts):
        kinds[p.part.representation(LOD.MECHANICAL)][p.part.description].append(p)
    if unsure := kinds[Representation.INCOMPLETE]:
        guesses = {name: list(getattr(same[0].part, "guesses", list)()) for name, same in unsure.items()}
        rows = [
            f"{name} ({len(same)} used" + (f": {guesses[name][0]})" if guesses[name] else ")")
            for name, same in unsure.items()
        ]
        yield unresolved(
            f"{counted(len(unsure), 'kind')} of part {'has a shape' if len(unsure) == 1 else 'have shapes'} "
            f"that rel{'ies' if len(unsure) == 1 else 'y'} on dimensions nobody publishes: "
            f"{'; '.join(rows)}",
            *(p.path for same in unsure.values() for p in same),
            fix="measure the real parts and add the dimensions to the catalog. The finding's data lists each "
            "guess, and so does guesses() on the part",
            data={"guesses": guesses},
        )
    for name, same in kinds[Representation.ENVELOPE].items():
        yield warning(
            f"{name} ({len(same)} used) is only a box, so nothing about its holes or shafts was checked",
            *(p.path for p in same),
            fix="write its mechanical shape before relying on its mounting",
        )
    if kinds[Representation.SIMPLIFIED]:
        simple = kinds[Representation.SIMPLIFIED]
        total = sum(len(same) for same in simple.values())
        exact = len(ctx.parts) - total
        yield info(
            f"{counted(total, 'part')} of {counted(len(simple), 'kind')} with a simplified shape: real "
            f"interfaces and outside size, but not every detail. {exact} more are exact or listed separately",
            data={"simplified": {name: len(same) for name, same in simple.items()}},
        )


# Access -----------------------------------------------------------------------------------------------------


@check(
    "robot.access",
    "Space kept for service is really clear",
    Method.MESH,
    assumes=[
        "a Zone interface marks space that must stay clear, such as the way a battery comes out",
        f"a part tagged {REMOVABLE!r} comes off first, so it does not block",
        "a part joined to the zone itself belongs there",
    ],
    limits=[
        "only checks zones that parts declare; a missing zone is noticed only for a battery",
        "does not follow a hand, a tool or a part along a bent path",
    ],
)
def access(ctx: Context) -> Iterator[Finding]:
    model = model_of(ctx)
    zones = [(p, i) for p in ctx.parts for i in p.part.interfaces().values() if isinstance(i.spec, Zone)]
    guests: dict[tuple[str, str], set[str]] = defaultdict(set)
    for _, _, a, b in joins_of(ctx.assembly):
        guests[a.path, a.interface.name].add(b.path)
        guests[b.path, b.interface.name].add(a.path)
    for owner, zone in ctx.examine(zones):
        assert isinstance(zone.spec, Zone)
        blocked: dict[str, list[tuple[str, float]]] = {}
        removable: set[str] = set()
        allowed = guests[owner.path, zone.name] | {owner.path}
        for pose in model.poses:
            parts = model.at(pose)
            host = next((p for p in parts if p.path == owner.path), None)
            frame = (host or owner).frame @ zone.frame
            found = _blocking(model, parts, frame, zone.spec, allowed)
            removable |= {p.path for p, _ in found if REMOVABLE in p.tags}
            blocked[pose] = [(p.path, d) for p, d in found if REMOVABLE not in p.tags]
        bad = {pose: found for pose, found in blocked.items() if found}
        label = f"{owner.path} needs clear space for {zone.spec.why}"
        if bad:
            names = sorted({path for found in bad.values() for path, _ in found})
            deepest = max(d for found in bad.values() for _, d in found)
            open_poses = [pose for pose in blocked if pose not in bad]
            when = (
                f"at pose {', '.join(bad)}. It is clear at {', '.join(open_poses)}"
                if open_poses
                else "at every pose"
            )
            report = warning if open_poses else error
            yield report(
                f"{label}, but {listed(names)} is in the way {when}",
                owner.path,
                *names,
                fix="move what is in the way, or make it quick to remove and tag it 'removable'",
                measured=deepest,
                limit=0.0,
                unit="mm",
                at=(owner.frame @ zone.frame).point((0, 0, zone.spec.size[2] / 2)),
                pose=model.poses[next(iter(bad))],
            )
        elif removable:
            yield info(f"{label}. Take off {listed(sorted(removable))} first", owner.path, *sorted(removable))
    for battery in _of_category(ctx, "battery"):
        own = [i for p, i in zones if p.path == battery.path]
        near = [i for _, i in zones if isinstance(i.spec, Zone) and "battery" in i.spec.why.lower()]
        if not own and not near:
            yield unresolved(
                f"nothing says how {battery.path} comes out, so battery access was not checked",
                battery.path,
                fix='give the battery or its holder a Zone interface with why="battery removal"',
            )


def _blocking(
    model: Model, parts: Sequence[Placed], frame: Any, zone: Zone, allowed: set[str]
) -> list[tuple[Placed, float]]:
    """Parts inside a zone, with the mean thickness of the material that is in it."""
    import manifold3d

    x, y, z = zone.size
    cube = manifold3d.Manifold.cube((x, y, z)).translate((-x / 2, -y / 2, 0.0))
    space = cube.transform(frame.matrix[:3, :])
    low, high = np.array(space.bounding_box()[:3]), np.array(space.bounding_box()[3:])
    out = []
    for p in parts:
        if p.path in allowed or p.part.origin is Origin.REFERENCE:
            continue
        points = p.frame.points(model.outline(p.part))
        if (points.min(axis=0) >= high).any() or (points.max(axis=0) <= low).any():
            continue
        solid = model.solid(p.part)
        if solid is None:
            out.append((p, 0.0))  # its box is in the way, and only the box is known
            continue
        both = solid.transform(p.frame.matrix[:3, :]) ^ space
        area = both.surface_area()
        if area > 0 and 2 * both.volume() / area >= CONTACT_DEPTH:
            out.append((p, 2 * both.volume() / area))
    return out
