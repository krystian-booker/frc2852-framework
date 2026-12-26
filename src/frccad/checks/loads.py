"""Checks on strength: whether each motor can move, and each brake can hold, what is really drawn.

A design is planned with a mass that somebody typed. By the time it is drawn it weighs something else, so
these checks weigh the drawing. Say what the mechanism carries besides its own parts::

    declare(robot, Carries(claw["front"].shifted(z=inch(5)), mass_kg=4.1, what="CRATE"))
    print(summary(validate(robot, only=["power.motor-strength"])))

The method is virtual work. Turn a joint a little. Every mass on it rises a little, which costs energy, and
the motor turns by an amount that its chains, gears and gearbox fix. The energy for each radian of the motor
is the torque that it needs. That covers joints that follow others, and linkages, with nothing added.
"""

from __future__ import annotations

import math
from collections import defaultdict
from collections.abc import Callable, Iterable, Iterator, Mapping
from dataclasses import dataclass, field
from functools import cached_property
from weakref import WeakKeyDictionary

import numpy as np
from numpy.typing import NDArray

from frccad.calc.loads import Carries
from frccad.calc.shafts import declared
from frccad.catalog.materials import density
from frccad.checks.context import Context
from frccad.checks.drives import Band, Body, Clamp, Drive, Drives, Step, drives_of
from frccad.checks.findings import Finding, Method, check, error, info, unresolved, warning
from frccad.checks.geometry import counted, end_of, listed, model_of
from frccad.checks.whole_robot import masses_of
from frccad.core.assembly import Placed
from frccad.core.part import Origin
from frccad.generators.winch import WoundRope
from frccad.parts.planetary import PlanetaryGearbox
from frccad.select.gearbox import COMFORTABLE_MARGIN, STAGE_EFFICIENCY
from frccad.units import STANDARD_GRAVITY

NOTHING = {"revolute": 0.02, "prismatic": 0.5}  # N-m or N: less than this is not a load
PER_DEGREE = 180 / math.pi / 1000  # from N-mm for each degree to N-m
PLACES = 13  # values of a joint that are tried, before the search closes in on the worst
CLOSER = 5  # times that the search halves its step after that


@dataclass
class Pieces:
    """Point masses on one body, at home."""

    kg: NDArray[np.float64]
    at: NDArray[np.float64]


@dataclass(frozen=True, slots=True)
class Need:
    """What one joint, or one rope, asks of its motors in one pose. Shares are of what the motor can give.

    ``least`` and ``most`` are for the parts whose mass nobody knows: weighing nothing or as much as they can,
    whichever helps and whichever hurts.
    """

    pose: dict[str, float]  # free joints
    load: float  # N-mm on the joint, or N on a slide or rope
    share: float
    least: float
    most: float
    turns: dict[str, float]  # radians of each motor for each degree or mm
    each: dict[str, float] = field(default_factory=dict)  # the most that each unknown part adds to ``share``
    limited: bool = True  # False when a motor has no current limit: then the shares only compare parts


@dataclass
class Lifted:
    """A joint or a rope that motors hold up, and the worst that it asks of them."""

    name: str
    unit: str  # of the load: "N-m" or "N"
    motors: list[Drive]
    worst: Need
    unknown: list[Placed] = field(default_factory=list)  # parts of it that nobody weighed
    carries: list[str] = field(default_factory=list)
    said: bool = False  # the design says what it carries
    room_kg: float = 0.0  # what it could still carry, at ``room_at``, with the margin kept
    room_at: str = ""


class Loads:
    """Every mass that a joint moves, and what holds it up."""

    def __init__(self, ctx: Context) -> None:
        self.ctx = ctx
        self.drives: Drives = drives_of(ctx)
        self.moves = self.drives.moves
        self.steel = density("generic.steel-alloy").require("density of steel") * 1e-9  # kg/mm^3
        known: dict[Body, list[tuple[float, tuple[float, float, float]]]] = defaultdict(list)
        self.unknown: list[tuple[Placed, float]] = []  # and the most that it can weigh, in kg
        self.carried: list[tuple[Body, str]] = []
        self.hung: dict[str, tuple[float, str]] = {}  # ropes: the mass on the end, and what it is
        self.unweighed: list[Placed] = []  # things carried whose mass is not known
        self.dropped: list[tuple[str, str]] = []  # loads that nothing here lifts, and the part they are on
        masses = masses_of(ctx)
        for p, kg, centre in masses.known:
            known[p.moves_with].append((kg, p.frame.point(centre)))
        self.unknown = [(p, self._heaviest(p)) for p, _ in masses.unknown if p.moves_with]
        for p in ctx.parts:
            if p.part.origin is Origin.REFERENCE and p.moves_with:
                found = p.part.mass_properties()
                if found.mass.value is None:
                    self.unweighed.append(p)
                else:
                    known[p.moves_with].append((found.mass.value, p.frame.point(found.center)))
                    self.carried.append((p.moves_with, f"{p.path}, {found.mass.value:.2g} kg"))
        parts = {p.path: p for p in ctx.parts}
        said = declared(ctx.assembly, Carries)
        for prefix, _, duty in sorted(said, key=lambda d: d[2].planned):  # so that what was said comes first
            end = end_of(prefix, duty.at)
            on = parts[end.path]
            says = f"{duty.what}, {duty.mass_kg:g} kg" if duty.mass_kg else ""
            body, at = on.moves_with, (on.frame @ end.frame).origin
            if isinstance(on.part, WoundRope):
                held = self._pulled_by(on.path)
                if duty.planned and (held or on.path in self.hung):
                    continue
                if held is None:
                    kg, others = self.hung.get(on.path, (0.0, ""))
                    self.hung[on.path] = kg + duty.mass_kg, " and ".join(filter(None, (others, says)))
                    continue
                body, at = held.body, held.point  # what the rope pulls is drawn, and this is on it
            if says and not self._travels(body):
                self.dropped.append((says, on.path))
            known[body].append((duty.mass_kg, at))
            self.carried.append((body, says))
        self.known = {
            b: Pieces(np.array([m for m, _ in rows]), np.array([c for _, c in rows]))
            for b, rows in known.items() if b
        }  # fmt: skip
        self._bodies = set(self.known) | {p.moves_with for p, _ in self.unknown}
        self._still = all(j.curve() is None for j in self.moves.joints.values()) and not self.drives.ropes
        self._ratios: dict[str, dict[str, float]] = {}

    def _pulled_by(self, rope: str) -> Clamp | None:
        """What a rope pulls, when that is drawn and a joint lets it move."""
        clamps = (c for r in self.drives.ropes if r.path == rope for c in r.clamps)
        return next((c for c in clamps if self._travels(c.body)), None)

    def _travels(self, body: Body) -> bool:
        """Whether some joint with room to move moves this body."""
        return any(self.drives.can_move(j) for j in self._leads(body))

    def _heaviest(self, p: Placed) -> float:
        """What the part would weigh in solid steel: more than anything it could be made of here."""
        model = model_of(self.ctx)
        solid = model.solid(p.part) if model.usable(p.part) else None
        return math.inf if solid is None else abs(solid.volume()) * self.steel

    def _middle(self, p: Placed) -> tuple[float, float, float]:
        """Where a part that nobody weighed is, as near as can be told when its shape cannot be built."""
        return p.frame.point(p.part.bounds_center()) if model_of(self.ctx).usable(p.part) else p.frame.origin

    # One pose -------------------------------------------------------------------------------------------

    def turns(self, joint: str, step: Step) -> dict[str, float]:
        """Radians of each motor for each unit of a joint: the same at every pose, but for linkages."""
        if not self._still:
            return self.drives.spread(step).motors
        if joint not in self._ratios:
            self._ratios[joint] = self.drives.spread(step).motors
        return self._ratios[joint]

    def climb(self, step: Step) -> tuple[float, NDArray[np.float64]]:
        """N-mm that one unit of this step lifts, and the same for a kg of each part that nobody weighed."""
        total = sum(float(m.kg @ step.climbs(b, m.at)) for b, m in self.known.items())
        each = [float(step.climbs(p.moves_with, np.array([self._middle(p)]))[0]) for p, _ in self.unknown]
        return total * STANDARD_GRAVITY, np.array(each) * STANDARD_GRAVITY

    def need(self, joint: str, group: list[str], pose: Mapping[str, float]) -> Need | None:
        """What ``joint`` asks of its motors here. ``group`` is every joint that shares a motor with it."""
        rows, load, extra = [], [], []
        for j in group:
            step = self.drives.step(pose, j)
            turned = self.turns(j, step)
            lifts, each = self.climb(step)
            rows.append(turned)
            load.append(lifts)
            extra.append(each)
        motors = [d for d in self.drives.motors if any(abs(r.get(d.motor, 0.0)) > 1e-9 for r in rows)]
        if not motors:
            return None
        limited = all(d.push for d in motors)
        able = np.array([(d.push if limited and d.push else 1.0) * d.efficiency for d in motors])
        ways = np.array([[r.get(d.motor, 0.0) for d in motors] for r in rows]) * able
        # Each motor gives the same share of what it can, so that a weak one does not hold a strong one back.
        # Where joints share motors this is one way to hold them all, and perhaps not the easiest.
        even = np.sqrt(np.abs(ways).sum(axis=0))
        solve = np.linalg.pinv(ways / even) / even[:, None]
        shares = solve @ np.array(load)
        mine = [i for i, d in enumerate(motors) if abs(rows[group.index(joint)].get(d.motor, 0.0)) > 1e-9]
        i = max(mine, key=lambda k: abs(shares[k]))
        way = 1.0 if shares[i] >= 0 else -1.0
        share, each = abs(float(shares[i])), {}
        if self.unknown:
            arms = way * (solve[i] @ np.array(extra))
            each = {
                p.path: float(a) * kg for a, (p, kg) in zip(arms, self.unknown, strict=True) if abs(a) > 1e-9
            }
        least = share + sum(v for v in each.values() if v < 0)
        most = share + sum(v for v in each.values() if v > 0)
        turns = {motors[k].motor: abs(rows[group.index(joint)][motors[k].motor]) for k in mine}
        return Need(dict(pose), load[group.index(joint)], share, least, most, turns, each, limited)

    # The worst pose ---------------------------------------------------------------------------------------

    def worst(self, joint: str, group: list[str]) -> Need | None:
        """The pose that asks the most of the motors of a joint."""
        found: dict[tuple[float, ...], Need | None] = {}

        def asks(pose: Mapping[str, float]) -> float:
            key = tuple(pose.values())
            if key not in found:
                found[key] = self.need(joint, group, pose)
            here = found[key]
            return -1.0 if here is None else here.share

        pose = self.search(group, asks)
        asks(pose)
        return found[tuple(pose.values())]

    def search(self, joints: Iterable[str], asks: Callable[[Mapping[str, float]], float]) -> dict[str, float]:
        """The pose where ``asks`` is most, found one joint at a time from every pose that has a name.

        Only the joints that move something together with ``joints`` are tried.
        """
        near = {j for body in self._bodies if self._leads(body) & {*joints} for j in self._leads(body)}
        moving = [j for j in self.moves.free if j in near and self.drives.can_move(j)]
        best: dict[str, float] = {}
        for start in self.ctx.poses.values():
            pose = self._free(start)
            for _ in range(2 if len(moving) > 1 else 1):
                for j in moving:
                    pose = self._along(asks, pose, j)
            if not best or asks(pose) > asks(best):
                best = pose
        return best

    def _along(
        self, asks: Callable[[Mapping[str, float]], float], pose: dict[str, float], joint: str
    ) -> dict[str, float]:
        """The same pose with one joint where it asks the most."""
        j = self.moves.joints[joint]
        step = (j.upper - j.lower) / (PLACES - 1)
        tries = [pose[joint], *(j.lower + i * step for i in range(PLACES))]
        value = max(tries, key=lambda v: asks({**pose, joint: v}))
        for _ in range(CLOSER):
            step /= 2
            near = [v for v in (value, value - step, value + step) if j.lower <= v <= j.upper]
            value = max(near, key=lambda v: asks({**pose, joint: v}))
        return {**pose, joint: value}

    def leads_with(self, one: str, two: str) -> bool:
        """Whether two free joints move one body between them, so that each changes what the other lifts."""
        return any({one, two} <= self._leads(body) for body in self._bodies)

    def _leads(self, body: Body) -> set[str]:
        """The free joints that move a body, directly or because one of its joints follows them."""
        return {f for f, slopes in self.moves.slopes.items() if any(abs(slopes[j]) > 1e-12 for j in body)}

    # Everything -------------------------------------------------------------------------------------------

    @cached_property
    def lifted(self) -> tuple[list[Lifted], list[tuple[str, float]]]:
        """What motors hold up, and the joints with a load that no motor was found for."""
        free = [j for j in self.moves.free if self.drives.can_move(j)]
        tied = {
            j: {m for m, t in self.turns(j, self.drives.step({}, j)).items() if abs(t) > 1e-9} for j in free
        }
        out, loose = [], []
        for j in free:
            if not tied[j]:
                load = max(abs(self.climb(self.drives.step(self._free(p), j))[0]) for p in self._looks(j))
                if load > self._least(j):
                    loose.append((j, load))
                continue
            group = [k for k in free if tied[k] & tied[j]]
            motors = [d for d in self.drives.motors if d.motor in tied[j]]
            worst = self.worst(j, group)
            slides = self.moves.joints[j].kind == "prismatic"
            if worst is None:
                continue  # in no pose does a motor turn with it
            on = [b for b in self._bodies if j in self._leads(b)]
            found = Lifted(j, "N" if slides else "N-m", motors, worst)
            found.unknown = [p for p, _ in self.unknown if p.moves_with in on]
            here = [(b, says) for b, says in self.carried if j in self._leads(b)]
            found.carries, found.said = [s for _, s in here if s], bool(here)
            if abs(worst.load) > self._least(j) or found.unknown:
                self._room(found, on)
                out.append(found)
        out += [r for r in map(self._roped, self.drives.ropes) if r is not None]
        return out, loose

    def _least(self, joint: str) -> float:
        kind = self.moves.joints[joint].kind
        # A load on a hinge is counted in N-mm for each degree until it is shown.
        return NOTHING[kind] / (PER_DEGREE if kind == "revolute" else 1)

    def _free(self, pose: Mapping[str, float]) -> dict[str, float]:
        return {j: pose[j] for j in self.moves.free}

    def _looks(self, joint: str) -> list[dict[str, float]]:
        """The poses with a name, and this joint along its travel."""
        j = self.moves.joints[joint]
        some = [j.lower + i * (j.upper - j.lower) / (PLACES - 1) for i in range(PLACES)]
        return [*self.ctx.poses.values(), *({**self.ctx.poses["home"], joint: v} for v in some)]

    def _room(self, found: Lifted, on: list[Body]) -> None:
        """How much more it could carry in its worst pose, on the part of it that is hardest to lift."""
        worst = found.worst
        if not worst.share or not worst.limited:
            return
        step = self.drives.step(worst.pose, found.name)
        arms = [(abs(float(step.climbs(p.moves_with, np.array([p.frame.origin]))[0])), p.path)
                for p in self.ctx.parts if p.moves_with in on and not p.part.is_hardware]  # fmt: skip
        arm, found.room_at = max(arms, default=(0.0, ""))
        spare = abs(worst.load) * (1 / COMFORTABLE_MARGIN - worst.most) / worst.share
        found.room_kg = max(0.0, spare / arm / STANDARD_GRAVITY) if arm > 0 else 0.0

    def _roped(self, rope: Band) -> Lifted | None:
        """A winch whose rope goes to something that no joint moves."""
        if self._pulled_by(rope.path):
            return None
        turned = self.drives.spread(None, rope=rope.path).motors
        motors = [d for d in self.drives.motors if abs(turned.get(d.motor, 0.0)) > 1e-9]
        kg, says = self.hung.get(rope.path, (0.0, ""))
        if not motors:
            if says:
                self.dropped.append((says, rope.path))
            return None
        load, limited = kg * STANDARD_GRAVITY, all(d.push for d in motors)
        able = sum((d.push or 1.0) * d.efficiency * abs(turned[d.motor]) for d in motors)
        share, turns = load / able, {d.motor: abs(turned[d.motor]) for d in motors}
        need = Need({}, load, share, share, share, turns, limited=limited)
        room = able / COMFORTABLE_MARGIN / STANDARD_GRAVITY - kg if limited else 0.0
        return Lifted(rope.path, "N", motors, need, [], [says] if says else [], rope.path in self.hung,
                      max(0.0, room), f"the end of {rope.path}")  # fmt: skip

    def on_gearbox(self, box: PlanetaryGearbox) -> tuple[float, float] | None:
        """N-m that the drawn parts put on a gearbox's output at rest, and the most that they could.

        The two differ when nobody weighed some part. With the power off, only the gearboxes that have a brake
        hold anything, so these share the load when this is one of them. None when it lifts nothing.
        """
        out = None
        for item in self.lifted[0]:
            mine = next((d for d in item.motors if d.box is box), None)
            if mine is None or not (item.worst.load or item.unknown):
                continue
            braked = box.spec.brake != "none"
            share = [d for d in item.motors if not braked or (d.box and d.box.spec.brake != "none")]
            turns = sum(item.worst.turns.get(d.motor, 0.0) for d in share)
            if turns > 0:
                known = abs(item.worst.load) / turns / 1000 * abs(mine.ratio)
                most = known * item.worst.most / item.worst.share if item.worst.share else math.inf
                out = max(out or (0.0, 0.0), (known, most))
        return out


_loads: WeakKeyDictionary[Context, Loads] = WeakKeyDictionary()


def loads_of(ctx: Context) -> Loads:
    """The one model of what this design lifts, shared by every check."""
    if ctx not in _loads:
        _loads[ctx] = Loads(ctx)
    return _loads[ctx]


# The checks ------------------------------------------------------------------------------------------------


@check(
    "power.motor-strength",
    "Each motor can move what is really drawn, at its current limit",
    Method.CALCULATION,
    assumes=[
        "each part weighs what its catalog entry or its material says, and a part that nobody weighed weighs "
        "at most what it would in solid steel",
        f"under {COMFORTABLE_MARGIN:g} times the load is tight. That is our own number, the same one that "
        "frccad.select.gearbox uses: it has to cover friction, a low battery, wear, and getting up to speed",
        f"each gear set of a MAXPlanetary passes on {STAGE_EFFICIENCY.value:.0%} of the torque, unless "
        "team/profile.yaml sets limits.planetary_stage_efficiency (estimated)",
        "belts, chains, single gears and bearings lose nothing",
    ],
    limits=[
        "looks at weight only: a push from a game piece, a wall or another robot is not in it",
        "does not say how fast it moves; the generators and frccad.sim do",
        "knows no springs or counterweights that are not drawn as a weight",
        "knows only the load that is drawn on a moving part or declared with frccad.calc.loads.Carries",
        "a rope pulls on the layer that it is drawn on",
    ],
)
def motor_strength(ctx: Context) -> Iterator[Finding]:
    loads = loads_of(ctx)
    for path, why, fix in loads.drives.problems:
        yield unresolved(f"cannot follow {path}: {why}", path, fix=fix)
    lifted, loose = loads.lifted
    for item in ctx.examine(lifted):
        yield from _judge(item, loads)
    for joint, load in loose:
        slides = loads.moves.joints[joint].kind == "prismatic"
        size = f"{load:.0f} N" if slides else f"{load * PER_DEGREE:.1f} N-m"
        yield unresolved(
            f"no motor was found that moves {joint}, and its parts pull on it with {size}: nobody knows what "
            "holds them up",
            fix="join its chain, belt, gear or rope to a motor. If it is moved by hand or by a spring, check "
            "by hand that it stays where it should",
            measured=load if slides else load * PER_DEGREE, unit="N" if slides else "N-m",
            data={"joint": joint},
        )  # fmt: skip
    for says, path in loads.dropped:
        yield unresolved(
            f"{says}, is declared on {path}, which nothing moves, so no motor was asked to lift it", path,
            fix="declare it on the part that lifts it. If this is that part, draw the joint that it moves on "
            "and join it to its motor",
        )  # fmt: skip
    for p in loads.unweighed:
        yield unresolved(
            f"nobody knows what {p.path} weighs, and it is carried", p.path,
            fix="find its mass in the game manual and add it to the season's file",
        )  # fmt: skip
    if silent := [i for i in lifted if not i.said]:
        yield _nothing_said(silent)


def _judge(item: Lifted, loads: Loads) -> Iterator[Finding]:
    """Compare what one joint or rope needs with what its motors give."""
    worst, names = item.worst, [d.motor for d in item.motors]
    per = PER_DEGREE if item.unit == "N-m" else 1.0
    load = abs(worst.load) * per
    if not worst.limited:
        which = [d.motor for d in item.motors if d.push is None] or names
        yield unresolved(
            f"cannot tell whether {listed(which)} can move {item.name}: no current limit is given",
            *which, fix="pass current_limit_a, the same number that the robot code will set",
        )  # fmt: skip
        return
    if not item.said and not load:
        return  # an empty rope: what hangs on it is asked for below
    amps = " and ".join(dict.fromkeys(f"{d.amps:g} A" for d in item.motors))
    what = f"{names[0]} gives" if len(names) == 1 else f"its {len(names)} motors give"
    gives = load / worst.share if worst.share else 0.0
    unit = item.unit
    carried = f", with {' and '.join(item.carries)}," if item.carries else ""
    where = _where(worst.pose, item.name, loads)
    needs = f"{item.name}{carried} needs {load:.{1 if unit == 'N-m' else 0}f} {unit}{where}"
    has = f"{what} {gives:.{1 if unit == 'N-m' else 0}f} {unit} there at {amps}"
    boxes = [d.box for d in item.motors if d.box is not None]
    on_box = loads.on_gearbox(boxes[0]) if boxes else None
    data = {
        "joint": item.name, "load": load, "gives": gives, "margin": 1 / worst.share if worst.share else None,
        "margin_wanted": COMFORTABLE_MARGIN, "motors": names, "room_kg": round(item.room_kg, 3),
        "carries": item.carries, "not_weighed": [p.path for p in item.unknown],
    }  # fmt: skip
    more = {
        "measured": gives, "limit": load, "unit": unit, "data": data,
        "pose": loads.moves.values(worst.pose) if worst.pose else None,
    }  # fmt: skip
    planned = ""
    if boxes and boxes[0].spec.load_torque_nm is not None and on_box is not None:
        told = boxes[0].spec.load_torque_nm
        if told < 0.95 * on_box[0]:
            planned = (
                f". The gearbox was chosen for {told:.1f} N-m on its output, and what is drawn puts "
                f"{on_box[0]:.1f} there"
            )
    if not load:
        yield info(f"{item.name}{carried} carries nothing, so its motor has nothing to lift", *names, **more)
    elif worst.least > 1:
        also = f", without {counted(len(worst.each), 'part')} that nobody weighed" if worst.each else ""
        yield error(
            f"the motor cannot lift this: {needs}{also}, and {has}{planned}", *names,
            fix=f"it needs {worst.share * COMFORTABLE_MARGIN:.1f} times as much. Choose the gearbox again "
            "for the mass that is drawn, take weight off, or use more motors",
            **more,
        )  # fmt: skip
    elif worst.most > 1:
        heavy = sorted((p for p, v in worst.each.items() if v > 0), key=lambda p: -worst.each[p])
        yield unresolved(
            f"nobody can tell whether the motor lifts this: {needs} for the parts whose mass is known, and "
            f"{has}. That leaves too little to be sure of {listed(heavy)}, whose mass is not known",
            *names, *heavy,
            fix="weigh them, the first ones first, and add the mass to the catalog",
            **more,
        )  # fmt: skip
    elif worst.share * COMFORTABLE_MARGIN > 1:
        yield warning(
            f"the motor has little to spare: {needs}, and {has}, {1 / worst.share:.2f} times that{planned}",
            *names,
            fix=f"aim for {COMFORTABLE_MARGIN:g} times: a higher ratio, less weight or more motors. "
            "Friction, a low battery and getting up to speed all take from it",
            **more,
        )  # fmt: skip
    else:
        yield info(
            f"the motor can lift this: {needs}, and {has}, {1 / worst.share:.1f} times that. {_held(item)}",
            *names, **more,
        )  # fmt: skip


def _held(item: Lifted) -> str:
    """What happens when the power goes off, and what it takes to stand still."""
    if any(d.box is not None and d.box.spec.brake != "none" for d in item.motors):
        return "A brake holds it with the power off; see power.planetary-brake"
    d = item.motors[0]
    turns = sum(item.worst.turns.values())
    amps = d.curve.current_at(abs(item.worst.load) / turns / 1000) if turns else 0.0
    return f"Holding it there takes up to {amps:.0f} A, and with no power it comes down"


def _where(pose: Mapping[str, float], joint: str, loads: Loads) -> str:
    """The pose in words: this joint, and any other that matters to it."""
    if not pose:
        return ""
    matter = [j for j in pose if j == joint or loads.leads_with(j, joint)]
    units = {j: loads.moves.joints[j].unit for j in matter}
    return " at " + ", ".join(f"{j} = {pose[j]:.0f} {units[j]}" for j in matter)


def _nothing_said(items: list[Lifted]) -> Finding:
    room = (
        f"room for about {i.room_kg:.1f} kg at {i.room_at}" if i.room_kg > 0
        else "nothing to spare" if i.worst.limited else "no current limit, so its room is not known"
        for i in items
    )  # fmt: skip
    says = [f"{i.name} ({r})" for i, r in zip(items, room, strict=True)]
    return unresolved(
        f"nothing says what {', '.join(says)} carries, so only its own parts were weighed"
        if len(items) == 1
        else f"nothing says what these carry, so only their own parts were weighed: {', '.join(says)}",
        *(d.motor for i in items for d in i.motors),
        fix="declare(robot, Carries(part['face'], mass_kg=..., what='...')) from frccad.calc.loads, with "
        "mass_kg=0 when it carries nothing. Or draw the game piece in the subassembly that moves",
        data={"room_kg": {i.name: round(i.room_kg, 3) for i in items}},
    )
