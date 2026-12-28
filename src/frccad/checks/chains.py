"""Checks on what belts and chains do: turn a joint as it says, carry their load, and stay tight.

``frccad.checks.power`` checks that a belt or chain fits its wheels. These checks look at the forces in it and
at the joints that it moves::

    print(summary(validate(robot, only=["power.follower-ratio", "power.belt-load", "power.chain-adjuster"])))
"""

from __future__ import annotations

import math
from collections.abc import Iterator, Mapping
from dataclasses import dataclass, field, replace
from itertools import pairwise

import numpy as np
from numpy.typing import NDArray

from frccad.calc.transmission import rate_belt, teeth_in_mesh
from frccad.checks.context import Context
from frccad.checks.drives import Band, Drive, Drives, On, Step, apart, drives_of
from frccad.checks.findings import Finding, Method, check, error, info, unresolved, warning
from frccad.checks.geometry import listed
from frccad.checks.loads import Loads, loads_of
from frccad.checks.power import LoopRun, power_model
from frccad.parts.belts import Belt
from frccad.parts.chain import Chain, ChainCam, roller_seat
from frccad.parts.collars import ToothedWheel
from frccad.parts.elevator import Turnbuckle
from frccad.parts.sprockets import chain_standard
from frccad.units import inch, to_inch

LONG = inch(18)  # mm: a chain with a longer straight run needs a tensioner (docs/research/07, section 7)
OFF_LEVEL = 0.5  # degrees: less than what holes that are drilled by hand give anyway. An estimate
SURE = 1e-6  # mm for each degree: a joint that moves a chain by less does not move it


# Ratios -----------------------------------------------------------------------------------------------------


@check(
    "power.follower-ratio",
    "Each joint that follows another is turned by its chain or gears as its ratio says",
    Method.EXACT,
    assumes=["a chain, toothed belt or gear never slips"],
    limits=[
        "looks at the pose at home, where a chain that is clamped to something runs as it is drawn",
        "a joint that follows through a linkage is not looked at: its bars are the reason that it follows",
        "does not know a rope or a rack that makes a joint follow",
    ],
)
def follower_ratio(ctx: Context) -> Iterator[Finding]:
    drives = drives_of(ctx)
    joints = drives.moves.joints
    leaders = [j for j in drives.moves.free if drives.can_move(j)]
    held: set[str] = set()  # joints that some chain or gear moves
    for leader in ctx.examine(leaders):
        rates = drives.spread(drives.step({}, leader))
        mine = [j for j in joints if joints[j].follows and abs(drives.moves.slopes[leader][j]) > 1e-12]
        alone = {j: drives.spread(drives.alone({}, j)) for j in mine if joints[j].curve() is None}
        held |= {j for j, r in alone.items() if r.clashes}
        for clash in rates.clashes:
            off = apart(rates, clash.path, clash.first, clash.second)
            each = {j: apart(r, clash.path, clash.first, clash.second) for j, r in alone.items()}
            follower = max(each, key=lambda j: abs(each[j]), default="")
            names = (clash.path, clash.first, clash.second)
            if not follower or abs(each[follower]) < SURE:
                yield error(
                    f"{clash.path} locks {leader}: {clash.first} and {clash.second} make it run at different "
                    "speeds",
                    *names,
                    fix="let one of them turn on a bearing, or give what it moves a joint that follows "
                    f"{leader}",
                    data={"joint": leader},
                )  # fmt: skip
                continue
            says = drives.moves.slopes[leader][follower]
            real = says - off / each[follower]
            own = f"ratio={joints[follower].ratio * real / says:.4g}"
            unit = {"revolute": "deg", "prismatic": "mm"}[joints[follower].kind]
            yield error(
                f"{clash.path} moves {follower} by {real:+.3f} {unit} for each {joints[leader].unit} of "
                f"{leader}, and the joint says {says:+.3f}: the drawing shows a motion that this drive does "
                "not make",
                *names,
                fix=f"choose the teeth for the motion that you want, or write {own} on the joint and look at "
                "every pose again",
                measured=real, limit=says, unit=f"{unit}/{joints[leader].unit}",
                data={"joint": follower, "follows": leader, "ratio": real, "said": says},
            )  # fmt: skip
    for j in (j for j in joints if joints[j].follows and joints[j].curve() is None):
        if j not in held:
            yield unresolved(
                f"nothing that is drawn makes {j} follow {joints[j].follows}, so nobody can check its ratio",
                fix="draw the chain, belt or gears and join them to both sides, or check it by hand",
                data={"joint": j},
            )  # fmt: skip


# Teeth ------------------------------------------------------------------------------------------------------


@check(
    "power.chain-teeth",
    "A chain between two sprockets that are both bolted down meets the teeth of both",
    Method.CALCULATION,
    assumes=[
        "whole links have to fit from a tooth of the one sprocket to a tooth of the other. A sprocket on a "
        "motor or on a bearing turns until they do, and one that is bolted to an arm, a claw or the frame "
        "cannot",
        f"under {OFF_LEVEL:g} degrees is less than what holes that are drilled by hand give anyway (our own "
        "estimate)",
        "a turnbuckle or a cam takes up what is left over in its own run, and not in the other one",
    ],
    limits=[
        "looks at the pose at home. With the right ratio, all other poses are the same",
        "looks at one chain at a time, and not at two that are tied to one shaft",
        "does not know which way round a sprocket is really bolted on: it can fit its holes in several ways",
        "chain that wears gets longer, and then what it holds sinks",
    ],
)
def chain_teeth(ctx: Context) -> Iterator[Finding]:
    drives = drives_of(ctx)
    held = [(b, [on for on in b.wheels if on.spinner.fixed and not on.spinner.round]) for b in drives.bands]
    for band, wheels in ctx.examine([(b, w) for b, w in held if len(w) > 1]):
        run = band.run
        assert run is not None
        assert run.route is not None
        names = [on.end.path for on in wheels]
        seats = _seats(run, wheels)
        if seats is None:
            yield unresolved(
                f"nobody can tell whether {band.path} meets the teeth of {listed(names)}. None of them can "
                "turn, and nothing says where their teeth are",
                band.path, *names,
                fix="measure in the maker's CAD where a roller sits, from the line through a screw hole, and "
                "add it to the catalog as roller_seat_angle. Or run the chain round them before you drill "
                "the holes of the last one",
            )  # fmt: skip
            continue
        # From each of them to the next. One run may be left slack: the one with the adjuster, if any.
        ways = list(pairwise([i for i in run.route.order if i in seats] * 2))[: len(wheels)]
        loose = _adjusted(band, drives)
        firm = [(i, j) for i, j in ways if not loose & {*_between(run.route.order, i, j)}]
        offs = {(i, j): run.route.teeth_off(i, j, (seats[i], seats[j]), run.part.pitch) for i, j in firm}
        judged = sorted(firm, key=lambda way: abs(offs[way]))[: len(wheels) - 1]
        if not judged:
            continue  # adjusters on both sides can turn the one against the other
        off, ends = abs(offs[judged[-1]]), [run.ends[i] for i in judged[-1]]
        stands = max(ends, key=lambda e: len(e.placed.moves_with))
        assert isinstance(stands.part, ToothedWheel)
        if (turn := off * 360 / stands.part.count) > OFF_LEVEL:
            yield error(
                f"{band.path} does not meet the teeth of both {ends[0].path} and {ends[1].path}: neither can "
                f"turn, and the links between them come out {off:.2f} of a tooth wrong. To fit the chain, "
                f"{stands.path} and all that is bolted to it has to stand {turn:.2f} degrees off",
                band.path, *(e.path for e in ends),
                fix=f"move one of the two axes by {off * run.part.pitch:.2f} mm, so that whole links fit "
                f"between them, or turn the holes of one sprocket by {turn:.2f} degrees. "
                "frccad.generators.level.keep_level does both",
                measured=turn, limit=OFF_LEVEL, unit="deg", data={"teeth_off": off},
            )  # fmt: skip


def _seats(run: LoopRun, wheels: list[On]) -> dict[int, float] | None:
    """Where a roller sits on each wheel, in degrees in the plane of the loop. None: nobody knows."""
    out = {}
    for on in wheels:
        part = on.end.part
        angle = roller_seat(part) if isinstance(part, ToothedWheel) else None
        if angle is None:
            return None
        x, y, _ = (run.placed.frame.inverse() @ on.end.placed.frame.turned(angle)).x_axis
        out[run.ends.index(on.end)] = math.degrees(math.atan2(y, x))
    return out


def _between(order: tuple[int, ...], start: int, end: int) -> list[int]:
    """The straight pieces of a loop from one wheel to another, each named by the wheel that it leaves."""
    out, k = [start], order.index(start)
    while (i := order[k := (k + 1) % len(order)]) != end:
        out.append(i)
    return out


def _adjusted(band: Band, drives: Drives) -> set[int]:
    """The same names, for the pieces that a turnbuckle or a cam makes longer or shorter."""
    assert band.run is not None
    out = {i for i, end in enumerate(band.run.ends) if isinstance(end.part, ChainCam)}
    for link in drives.model.by_part[band.path]:
        if isinstance(link.other(band.path).part, Turnbuckle):
            out.add(int(link.end(band.path).interface.name.removeprefix("strand")) - 1)
    return out


# Loads ------------------------------------------------------------------------------------------------------


@dataclass
class Pull:
    """The hardest that a belt or chain is pulled, in N. ``most`` counts parts that nobody weighed."""

    newtons: float
    most: float
    why: str
    on: list[tuple[Drive, float]] = field(default_factory=list)  # motors, and mm of it for each radian
    silent: list[str] = field(default_factory=list)  # motors on it that have no current limit

    @property
    def motors(self) -> list[str]:
        return [d.motor for d, _ in self.on]


def pull_of(band: Band, loads: Loads, ties: _Ties) -> Pull | None:
    """What a jam at the current limits puts on it, or the weight that it carries. None: nobody knows."""
    drives = loads.drives
    on = [(d, abs(v)) for d in drives.motors if (v := _run(drives, d, band.path))]
    if silent := [d.motor for d, _ in on if d.push is None]:
        return Pull(math.nan, math.nan, "", silent=silent)
    # A chain bends round a sprocket in steps, so it moves a little less than the pitch circle does. Makers
    # work out the pull from the pitch circle, and so do the generators.
    round_ = min((abs(w.lever) / w.radius for w in band.wheels), default=1.0)
    by_motor = sum((d.push or 0.0) / v for d, v in on) * round_
    amps = " and ".join(dict.fromkeys(f"{d.amps:g} A" for d, _ in on))
    out = Pull(by_motor, by_motor, f"a jam at {amps}", on) if on else None
    tied = ties.pull(band)
    return tied if tied is not None and tied.silent else _harder(out, tied)


def _harder(one: Pull | None, other: Pull | None) -> Pull | None:
    """The harder of two pulls. What nobody weighed counts whichever that is."""
    if one is None or other is None:
        return one or other
    first, second = (one, other) if one.newtons >= other.newtons else (other, one)
    return replace(first, most=max(first.most, second.most))


def _run(drives: Drives, drive: Drive, path: str) -> float:
    """mm of this belt or chain that one radian of the motor moves."""
    return drives.spread(None, motor=drive.motor).bands.get(path, 0.0)


class _Ties:
    """The chains that make joints follow others, such as one that keeps a claw level.

    Let go of the followers and see what they do: the chains hold that. Moving one follower alone lifts its
    weight and drags on each chain, and the pulls in the chains have to balance the one with the other.
    """

    def __init__(self, loads: Loads) -> None:
        self.loads, self.drives = loads, loads.drives
        joints = loads.moves.joints
        some = [j for j in joints if joints[j].follows and joints[j].curve() is None]
        alone = {j: self.drives.spread(self.drives.alone({}, j)) for j in some}
        self.ends = {c.path: (c.first, c.second) for r in alone.values() for c in r.clashes}
        self.held = [j for j in some if alone[j].clashes]
        self.leads = [f for f in loads.moves.free if any(loads.moves.slopes[f][j] for j in self.held)]

    def pull(self, band: Band) -> Pull | None:
        """The harder of two: the weight at rest, and what holds the follower when it runs into something."""
        if band.path not in self.ends:
            return None
        turned = {m for lead in self.leads for m in self._turns(lead, {})}  # at home
        if silent := [d.motor for d in self.drives.motors if d.push is None and d.motor in turned]:
            return Pull(math.nan, math.nan, "", silent=silent)
        rest = self.loads.search(self.leads, lambda pose: self._weight(band, pose)[1])
        out: Pull | None = Pull(*self._weight(band, rest), "the weight behind it, at rest,")
        for lead in self.leads:
            jam = self.loads.search([lead], lambda pose, lead=lead: self._jam(band, lead, pose))
            newtons = self._jam(band, lead, jam)
            on = [(d, 0.0) for d in self.drives.motors if self._turns(lead, jam).get(d.motor)]
            amps = " and ".join(dict.fromkeys(f"{d.amps:g} A" for d, _ in on))
            hit = Pull(newtons, newtons, f"what it moves, when that runs into something at {amps},", on)
            out = _harder(out, hit)
        return out

    def _solve(self, band: Band, steps: list[Step]) -> NDArray[np.float64]:
        """N in this chain for each N-mm of work that a unit of each follower does."""
        drag = [[apart(self.drives.spread(s), p, *ends) for p, ends in self.ends.items()] for s in steps]
        return np.linalg.pinv(np.array(drag))[list(self.ends).index(band.path)]

    def _weight(self, band: Band, pose: Mapping[str, float]) -> tuple[float, float]:
        steps = [self.drives.alone(pose, j) for j in self.held]
        climbs, solve = [self.loads.climb(s) for s in steps], self._solve(band, steps)
        known = float(solve @ [c for c, _ in climbs])
        way = 1.0 if known >= 0 else -1.0
        arms = way * (solve @ np.array([e for _, e in climbs]))
        # Only what hangs on this chain: a part whose shape says nothing may weigh anything, even infinity.
        more = sum(float(a) * kg for a, (_, kg) in zip(arms, self.loads.unknown, strict=True) if a > 1e-9)
        return abs(known), abs(known) + more

    def _turns(self, lead: str, pose: Mapping[str, float]) -> dict[str, float]:
        return self.loads.turns(lead, self.drives.step(pose, lead))

    def _jam(self, band: Band, lead: str, pose: Mapping[str, float]) -> float:
        """The pull when the follower runs into something, straight against its way, at its worst corner."""
        turned = self._turns(lead, pose)
        push = sum((d.push or 0.0) * abs(turned.get(d.motor, 0.0)) for d in self.drives.motors)
        step, steps = self.drives.step(pose, lead), [self.drives.alone(pose, j) for j in self.held]
        solve, most = self._solve(band, steps), 0.0
        for body, points in self.drives.outline_of(self.held).items() if push else ():
            goes = step.flows(body, points)
            fast = (goes**2).sum(axis=1)
            moves = fast > 1e-9
            drags = [(s.flows(body, points) * goes).sum(axis=1) for s in steps]
            if moves.any():
                most = max(most, push * float(np.abs((solve @ drags)[moves] / fast[moves]).max()))
        return most


@check(
    "power.belt-load",
    "Each belt and chain can carry its pull",
    Method.CALCULATION,
    assumes=[
        "in a jam a motor pushes at its full current limit, and no friction helps",
        "a chain may carry its working load: the lowest that a maker of that size gives",
        "Gates' tables are for belts that run for years, so more than that wears a belt out and does not "
        "snap it",
        "a chain that makes one joint follow another carries the weight behind it, or holds what it moves "
        "when that runs into something head-on",
    ],
    limits=[
        "a shock, such as an arm that lands on its hard stop, can pull several times harder",
        "a connecting link, a turnbuckle and a chain tab may be weaker than the chain; nobody publishes "
        "what they carry",
        "does not count what the belt was tightened to",
    ],
)
def belt_load(ctx: Context) -> Iterator[Finding]:
    loads = loads_of(ctx)
    ties = _Ties(loads)
    for band in ctx.examine(loads.drives.bands):
        found = pull_of(band, loads, ties)
        if found is None:
            yield unresolved(
                f"nothing says what pulls on {band.path}: no motor and no weight that these checks know of",
                band.path,
                fix="join its wheels to the motor and to what it moves, or work out the pull by hand",
            )
        elif found.silent:
            yield unresolved(
                f"cannot tell what pulls on {band.path}: {listed(found.silent)} has no current limit",
                band.path, *found.silent, fix="pass current_limit_a, the number that the robot code will set",
            )  # fmt: skip
        elif isinstance(band.part, Chain):
            yield from _judge_chain(band, band.part, found)
        elif isinstance(band.part, Belt):
            yield from _judge_belt(band, band.part, found)


def _judge_chain(band: Band, chain: Chain, pull: Pull) -> Iterator[Finding]:
    standard = chain_standard(chain.size)
    makers = [standard.value(n).value for n in ("rated_working_load", "max_working_load_wcp")]
    rated = min((v for v in makers if v is not None), default=None)
    says = f"{pull.why} pulls on {band.path} with {pull.newtons:.0f} N"
    data = {"pull_n": pull.newtons, "rated_n": rated, "motors": pull.motors}
    if rated is None:
        yield unresolved(f"{says}, and no maker says what {standard.name} carries", band.path, data=data)
        return
    if pull.newtons > rated * (1 + 1e-6):
        yield error(
            f"{says}, and {standard.name} may work at {rated:.0f} N", band.path, *pull.motors,
            fix=_ease(pull, rated / pull.newtons), measured=pull.newtons, limit=rated, unit="N", data=data,
        )  # fmt: skip
    elif pull.most > rated:
        yield unresolved(
            f"{says} for the parts whose mass is known. {standard.name} may work at {rated:.0f} N, and the "
            "parts that nobody weighed could take it past that", band.path,
            fix="weigh the parts that power.motor-strength or robot.mass names", data=data,
        )  # fmt: skip
    else:
        yield info(
            f"{says}, {pull.newtons / rated:.0%} of what {standard.name} may work at", band.path,
            measured=pull.newtons, limit=rated, unit="N", data=data,
        )  # fmt: skip


def _ease(pull: Pull, share: float) -> str:
    """What to do about a pull that has to come down to this share."""
    if not pull.on:
        return "use larger sprockets, or #35 chain, or carry less"
    # A chain that no motor runs: it holds a follower, and its two sprockets set how far that turns.
    larger = "a larger sprocket on the motor's side" if any(v for _, v in pull.on) else (
        "larger sprockets at both ends, in the same ratio to each other,"
    )  # fmt: skip
    first = pull.on[0][0]
    push = share * (first.push or 0.0) / 1000
    amps = math.floor(first.curve.free_current_a + push / first.curve.torque_per_amp)
    return f"set the current limit of {listed(pull.motors)} to {amps} A or less, or use {larger} or #35 chain"


def _judge_belt(band: Band, belt: Belt, pull: Pull) -> Iterator[Finding]:
    run = band.run
    assert run is not None
    assert run.route is not None
    toothed = [(n, i) for i, w in enumerate(run.wheels) if (n := run.teeth(i)) is not None and not w.outside]
    small, _ = min(toothed)
    lever = small * belt.pitch / (2 * math.pi)
    speeds = [d.curve.corner_speed_rpm(d.amps) * v / lever for d, v in pull.on]  # the most at full torque
    rating = rate_belt(
        belt.profile, width=belt.band_width, belt_teeth=belt.count, small_teeth=small,
        teeth_meshed=min(teeth_in_mesh(n, run.route.wraps[k]) for n, k in toothed),
        torque_nm=pull.newtons * lever / 1000, speed_rpm=max(speeds, default=0.0),
    )  # fmt: skip
    share = rating.guide if rating.utilisation is None else rating.utilisation
    basis = rating.guide_basis if rating.utilisation is None else "what Gates allows"
    says = f"{pull.why} pulls on {band.path} with {pull.newtons:.0f} N"
    data = {"pull_n": pull.newtons, "share": share, "motors": pull.motors}
    if share is None or rating.overloaded is None:
        near = "" if share is None else f". It is {share:.1f} times {basis}, and that is too near to tell"
        yield unresolved(
            f"{says}, and {rating.problem or 'no table says what it carries'}{near}", band.path,
            fix="use a belt and pulleys that Gates rates, or test it on scrap", data=data,
        )  # fmt: skip
    elif rating.overloaded:
        yield warning(
            f"{says}, {share:.1f} times {basis}: it will not last", band.path,
            fix="use a wider belt or a larger pulley, or lower the motor's current limit",
            measured=share, limit=1.0, unit="x", data=data,
        )  # fmt: skip
    else:
        says = f"{says}, {share:.0%} of {basis}"
        yield info(says, band.path, measured=share, limit=1.0, unit="x", data=data)


# Adjusters --------------------------------------------------------------------------------------------------


@check(
    "power.chain-adjuster",
    "A long chain can be tightened",
    Method.HEURISTIC,
    assumes=[
        f"a chain with a straight run over {to_inch(LONG):.0f} in needs a tensioner: a rule of thumb from "
        "FRC teams, see docs/research/07. Chain wears in and gets longer",
        "a turnbuckle in the chain, or a third wheel that only guides it, can tighten it",
    ],
    limits=[
        "a slot or a cam that moves a shaft is not seen",
        "a shorter chain between holes that were drilled by hand needs a way to tighten it too",
        "does not look at belts, which hardly stretch, but whose shafts can still be too close",
    ],
)
def chain_adjuster(ctx: Context) -> Iterator[Finding]:
    model = power_model(ctx)
    chains = [r for r in model.loops if isinstance(r.part, Chain) and r.route is not None]
    for run in ctx.examine(chains):
        assert run.route is not None
        far = max(run.route.spans)
        joined = [k.other(run.path).part for k in model.by_part[run.path]]
        guided = len(run.ends) > 2 and any(model.is_idler(e) for e in run.ends)
        if far > LONG and not guided and not any(isinstance(p, Turnbuckle) for p in joined):
            yield warning(
                f"{run.path} runs {to_inch(far):.1f} in from wheel to wheel, and nothing drawn tightens it",
                run.path, *(e.path for e in run.ends),
                fix="put a turnbuckle (frccad.parts.elevator.Turnbuckle) in a run that never reaches a "
                "sprocket, or an idler on a slot. If a slot already moves a shaft, that will do: this check "
                "cannot see it",
                measured=far, limit=LONG, unit="mm",
            )  # fmt: skip
