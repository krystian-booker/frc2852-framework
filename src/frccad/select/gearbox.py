"""Choosing a MAXPlanetary gearbox and motor for a job, with the reasons.

A roller that needs 2 N-m at 900 rpm::

    choice = select_gearbox(torque_nm=2, speed_rpm=900)
    print(choice.report())
    robot.add(choice.best.gearbox.assembly(), "intake_gearbox")

An arm that must swing 100 degrees in half a second, and a climber that must stay up with the power off::

    select_gearbox(move=Move.arm(mass_kg=4, reach=450, travel_deg=100, seconds=0.5), use="arm")
    select_gearbox(move=Move.lift(mass_kg=55, drum_diameter=25, travel=500, seconds=3), use="climber",
                   hold_unpowered=True)

Every motor allowed by the team, and every stack of one to three cartridges that REV sells, is tried. Each one
is accepted or rejected **with a reason**: see ``choice.rejected`` or ``choice.why_not(stages=(9, 4))``.

Three numbers have no published source: efficiency of a stage, safety factor on REV's breaking loads, and what
counts as a comfortable margin. They are assumptions, shown in every report. Pass your own for the first two.
"""

from __future__ import annotations

import math
from collections import Counter
from collections.abc import Iterator, Mapping, Sequence
from dataclasses import dataclass, replace
from itertools import combinations_with_replacement

from frccad.calc.beams import hex_bar
from frccad.calc.motors import (
    ConstantSet,
    MotorCurve,
    OverloadError,
    suggested_current_limit,
    time_to_move,
)
from frccad.calc.shafts import yield_torque_nm
from frccad.catalog.registry import component
from frccad.parts.controllers import tap_drill
from frccad.parts.planetary import (
    MAX_REDUCTIONS,
    OUTPUT_SHAFT,
    BrakePlace,
    MaxPlanetary,
    Rating,
    Use,
    best_order,
    ratios_sold,
)
from frccad.team.profile import TeamProfile, load_profile
from frccad.units import STANDARD_GRAVITY
from frccad.values import MissingDataError, Sourced

STAGE_EFFICIENCY = Sourced.estimated(
    0.90,
    "REV publishes no efficiency. 90 % for each planetary gear set is a cautious guess, so measure yours",
)
SAFETY_FACTOR = Sourced.estimated(
    2.0, "REV publishes breaking loads only. A factor of 2 on them is a guess that leaves room for shock"
)
SHAFT_SAFETY_FACTOR = Sourced.estimated(
    1.5, "rule SHF-02 in docs/research/07: team practice is 1.5 to 3 against permanent twist"
)
COMFORTABLE_MARGIN = 1.25  # an assumption: below this an option is marked tight
SHAFT_MATERIAL = "aluminum-7075-t6"  # REV's 1/2 in hex shaft
AFTER = "chain, belt or rope after the gearbox"  # the name of the weakest part when it is one of these


class NoGearboxError(LookupError):
    """Nothing REV sells does the job as described. ``nearest`` came closest, when that can be said."""

    def __init__(self, says: str, nearest: Rejected | None = None) -> None:
        super().__init__(says)
        self.nearest = nearest


@dataclass(frozen=True, slots=True)
class Move:
    """A load to be turned through an angle in a given time, from rest to rest.

    ``load_torque_nm`` is the steady torque that opposes the move, such as gravity at its worst. Values are at
    the gearbox output, so allow for any belt or chain after it.
    """

    inertia_kg_m2: float
    travel_deg: float
    seconds: float
    load_torque_nm: float = 0.0

    def __post_init__(self) -> None:
        if not self.seconds > 0:
            raise ValueError("a move needs seconds above zero")

    @classmethod
    def arm(
        cls,
        *,
        mass_kg: float,
        reach: float,
        travel_deg: float,
        seconds: float,
        inertia_kg_m2: float | None = None,
    ) -> Move:
        """An arm turned directly by the gearbox, with its centre of mass ``reach`` mm from the pivot.

        Gravity is taken as if the arm were level all the way, which is its worst position. Inertia is that of
        a point mass at ``reach`` unless given; a long arm has more. No spring is assumed.
        """
        r = reach / 1000
        inertia = mass_kg * r**2 if inertia_kg_m2 is None else inertia_kg_m2
        return cls(inertia, travel_deg, seconds, mass_kg * STANDARD_GRAVITY * r)

    @classmethod
    def lift(cls, *, mass_kg: float, drum_diameter: float, travel: float, seconds: float) -> Move:
        """A weight raised ``travel`` mm on a drum or sprocket turned directly by the gearbox."""
        r = drum_diameter / 2000
        return cls(mass_kg * r**2, math.degrees(travel / 1000 / r), seconds, mass_kg * STANDARD_GRAVITY * r)


@dataclass(frozen=True, slots=True)
class GearboxOption:
    """One gearbox that does the job. ``gearbox`` already carries the current limit to use."""

    gearbox: MaxPlanetary
    margin: float  # the smaller of the margins below; 1.0 just does the job
    torque_margin: float | None  # torque available at the wanted speed / torque wanted
    speed_margin: float | None  # speed reached at the wanted torque / speed wanted
    move_seconds: float | None  # fastest possible, so a real profile takes longer
    running_current_a: float | None  # in the motor, at the wanted torque and speed
    holding_current_a: float | None  # in the motor, to hold the load still; 0 with a brake
    weakest_part: str
    strength_used: float  # torque in the weakest part at the current limit / what it may carry
    length: Sourced  # motor and gearbox, without the output shaft
    mass: Sourced
    reasons: tuple[str, ...]
    warnings: tuple[str, ...]

    @property
    def current_limit_a(self) -> float:
        """What to set in the motor controller."""
        limit = self.gearbox.current_limit_a
        assert limit is not None
        return limit

    @property
    def limit_note(self) -> str:
        """What to set in the motor controller, and why not more."""
        motor, limit = self.gearbox.motor, self.current_limit_a
        idle = MotorCurve.from_catalog(motor).free_current_a
        most = math.floor(idle + (limit - idle) / self.strength_used)
        says = f"set the current limit in the motor controller to {limit:g} A"
        try:
            low, high = suggested_current_limit(motor)
        except MissingDataError:
            return f"{says}: above {most} A a jam overloads the {self.weakest_part}"
        if low <= limit:
            says += ", as REV suggests"
        else:
            says += f", and not to the {low:g} A that REV suggests"
        if most < high:
            return f"{says}: above {most} A a jam overloads the {self.weakest_part}"
        return says if low <= limit else f"{says}: the design was sized for {limit:g} A"


@dataclass(frozen=True, slots=True)
class Rejected:
    """One gearbox that does not do the job. ``why`` is the kind of reason and ``detail`` the numbers."""

    gearbox: MaxPlanetary
    why: str
    detail: str
    margin: float | None = None  # how close it came, when that can be said

    @property
    def closeness(self) -> tuple[bool, float]:
        """To sort by. One that carries the load too slowly comes closer than one that cannot carry it."""
        return self.why not in ("cannot lift the load", "cannot hold the load"), self.margin or 0


@dataclass(frozen=True, slots=True)
class GearboxChoice:
    """Ranked options, best first, and everything that was turned down."""

    options: tuple[GearboxOption, ...]
    rejected: tuple[Rejected, ...]
    assumptions: tuple[str, ...]

    @property
    def best(self) -> GearboxOption:
        if self.options:
            return self.options[0]
        near, counted = self.nearest, Counter(r.why for r in self.rejected).most_common()
        says = f"no MAXPlanetary does this ({'; '.join(f'{n} {why}' for why, n in counted)})."
        if near is None:  # a smaller job would not help either, so say what rules them out
            details = Counter(r.detail for r in self.rejected).most_common(1)
            raise NoGearboxError(" ".join([says, *(why for why, _ in details)]))
        raise NoGearboxError(
            f"{says} Closest: {near.gearbox.title}: {near.detail}. Ask for less, raise the current limit, or "
            "add a belt or chain after the gearbox: N:1 there divides the torque asked of it by N and "
            "multiplies the speed by N",
            near,
        )

    @property
    def nearest(self) -> Rejected | None:
        """The gearbox that came closest to the job, out of those that were turned down for a number."""
        return max((r for r in self.rejected if r.margin), key=lambda r: r.closeness, default=None)

    def why_not(self, *, stages: tuple[int, ...], motor: str | None = None) -> list[Rejected]:
        """Why a particular stack was turned down, for each motor and brake position tried."""
        return [
            r
            for r in self.rejected
            if r.gearbox.stages == stages and (motor is None or r.gearbox.motor == motor)
        ]

    def report(self, top: int = 5) -> str:
        """The best options, the reasons, what was rejected, and what was assumed, as plain text."""
        lines = [f"{len(self.options)} gearboxes do the job; {len(self.rejected)} do not."]
        for i, o in enumerate(self.options[:top], 1):
            size = f"{o.length.value:.0f} mm" if o.length.known else "length unknown"
            weight = f"{o.mass.value:.2f} kg" if o.mass.known else "mass unknown"
            lines.append(f"{i}. {o.gearbox.title}: margin {o.margin:.2f}, {size}, {weight}")
            lines += [f"   + {r}" for r in o.reasons] + [f"   ! {w}" for w in o.warnings]
        if self.rejected:
            lines.append("Rejected:")
            for why, n in Counter(r.why for r in self.rejected).most_common():
                sample = max((r for r in self.rejected if r.why == why), key=lambda r: r.margin or 0)
                lines.append(f"   {n} x {why}. For example {sample.gearbox.title}: {sample.detail}")
        lines.append("Assumed:")
        lines += [f"   {a}" for a in self.assumptions]
        return "\n".join(lines)


def gear_sets(gearbox: MaxPlanetary) -> int:
    """How many gear meshes in a row lose power. REV's CAD shows that the 9:1 holds two planetary sets.

    The brake counts as one, because it drags too and nobody publishes by how much.
    """
    return sum(2 if s == 9 else 1 for s in gearbox.stack)


def team_stage_efficiency() -> Sourced:
    """The share of torque that a gear set passes on: the team's own number, or our estimate."""
    try:
        team = load_profile()
    except FileNotFoundError:
        team = None
    return assumed("planetary_stage_efficiency", STAGE_EFFICIENCY, team=team)


def train_efficiency(gearbox: MaxPlanetary, stage_efficiency: float) -> float:
    """Efficiency of the whole gearbox from an assumed efficiency for each gear set."""
    return stage_efficiency ** gear_sets(gearbox)


def shaft_limit(material: str = SHAFT_MATERIAL) -> Sourced:
    """Torque at which a 1/2 in rounded hex output shaft, tapped 10-32 at its end, twists for good."""
    c = component(OUTPUT_SHAFT)
    section = hex_bar(c.get("across_flats"), corner_diameter=c.get("round_diameter"), bore=tap_drill("10-32"))
    return yield_torque_nm(section, material)


def jam_torque_nm(gearbox: MaxPlanetary, current_limit_a: float) -> float:
    """Torque at the output when something jams and the motor pushes at its current limit.

    Friction in the gearbox takes none of it: nobody publishes how much there is, and counting on it would
    pass parts that may break. The check ``power.planetary-torque`` assumes the same.
    """
    return MotorCurve.from_catalog(gearbox.motor).torque_at(0, current_limit_a) * gearbox.ratio


def safe_motor_torque(
    gearbox: MaxPlanetary, *, safety_factor: float, shaft_material: str | None = SHAFT_MATERIAL,
    max_output_nm: float | None = None,
) -> tuple[float, str]:  # fmt: skip
    """The most motor torque that the gears, the shaft and what follows them can take, and which sets it."""
    rows = [(s.limit_nm / s.torque_nm, s.name) for s in gearbox.loads(1.0, safety_factor=safety_factor)]
    if shaft_material is not None:
        twist = shaft_limit(shaft_material)
        if twist.value is not None:
            factor = SHAFT_SAFETY_FACTOR.require("shaft safety factor")
            rows.append((twist.value / factor / gearbox.ratio, f"1/2 in hex shaft ({shaft_material})"))
    if max_output_nm is not None:
        rows.append((max_output_nm / gearbox.ratio, AFTER))
    return min(rows)


def candidates(
    motors: Sequence[str], *, brakes: Sequence[BrakePlace] = ("none",), use: Use | None = None
) -> Iterator[MaxPlanetary]:
    """Every stack of one to three cartridges on each motor, in REV's order."""
    for motor in motors:
        for count in range(1, MAX_REDUCTIONS + 1):
            for stages in combinations_with_replacement(ratios_sold(), count):
                for brake in brakes:
                    yield MaxPlanetary(motor=motor, stages=best_order(*stages), brake=brake, use=use)


@dataclass(frozen=True, slots=True)
class _Job:
    """The request, with every default filled in."""

    torque_nm: float | None
    speed_rpm: float | None
    move: Move | None
    hold_torque_nm: float | None  # None when nobody said
    hold_unpowered: bool
    max_length: float | None
    max_mass_kg: float | None
    same_direction: bool | None
    stage_efficiency: float
    safety_factor: float
    shaft_material: str | None
    max_output_nm: float | None


def select_gearbox(
    *,
    torque_nm: float | None = None,
    speed_rpm: float | None = None,
    move: Move | None = None,
    use: Use | None = None,
    motors: Sequence[str] | None = None,
    current_limit_a: float | Mapping[str, float] | None = None,
    hold_torque_nm: float | None = None,
    hold_unpowered: bool = False,
    max_output_nm: float | None = None,
    max_length: float | None = None,
    max_mass_kg: float | None = None,
    same_direction: bool | None = None,
    voltage: float = 12.0,
    stage_efficiency: float | None = None,
    safety_factor: float | None = None,
    shaft_material: str | None = SHAFT_MATERIAL,
    constants: ConstantSet = "design",
) -> GearboxChoice:
    """Find motor and gearbox combinations for a job, best first.

    Say what the output must do in **one** of two ways: ``torque_nm`` and ``speed_rpm`` together at the same
    moment, or a ``move`` (see :class:`Move`).

    ``use`` is what it drives, such as ``"arm"`` or ``"climber"``; it decides whether a brake is allowed.
    ``motors`` defaults to the team's allowed list. ``current_limit_a`` is one number or a number for each
    motor id; the default is the **lower** end of REV's suggestion. The limit is cut further when the gears or
    shaft could not stand the motor's push at that current, because a jam or hard stop always reaches it.

    ``hold_torque_nm`` is the load while stopped; a move's own load torque is used when you leave it out.
    ``hold_unpowered`` asks for a brake that holds it with the robot off. ``max_output_nm`` is the most torque
    that a jam may put on the output, such as what the chain after it carries: the current limit is cut to
    suit. ``max_length`` is in mm, for motor and gearbox without the output shaft. ``same_direction`` is True
    for an output that turns with the motor, False for one that turns against it. ``shaft_material`` names a
    catalog material, or ``None`` to leave the output shaft's twist out.

    Ranking: options without warnings first, then fewer cartridges, then the larger margin (nothing is gained
    above 2), then the lighter one.
    """
    if (move is None) == (torque_nm is None and speed_rpm is None):
        raise ValueError("give either torque_nm and speed_rpm together, or move=Move(...)")
    if move is None and (torque_nm is None or speed_rpm is None or min(torque_nm, speed_rpm) <= 0):
        raise ValueError("torque_nm and speed_rpm must both be given, and both be more than zero")
    if hold_torque_nm is not None and not 0 <= hold_torque_nm < math.inf:
        raise ValueError(
            f"hold_torque_nm={hold_torque_nm} must be zero or more: give its size, not its direction"
        )
    hold = abs(move.load_torque_nm) if hold_torque_nm is None and move else hold_torque_nm
    if hold_unpowered and not hold:
        raise ValueError(
            "hold_unpowered needs hold_torque_nm: the torque the stopped load puts on the output"
        )

    try:
        team = load_profile()
    except FileNotFoundError:
        if motors is None:
            raise
        team = None
    efficiency = assumed("planetary_stage_efficiency", STAGE_EFFICIENCY, given=stage_efficiency, team=team)
    factor = assumed("planetary_safety_factor", SAFETY_FACTOR, given=safety_factor, team=team)
    job = _Job(
        torque_nm, speed_rpm, move, hold, hold_unpowered, max_length, max_mass_kg, same_direction,
        efficiency.require("stage efficiency"), factor.require("safety factor"), shaft_material,
        max_output_nm,
    )  # fmt: skip
    allowed = tuple(motors) if motors is not None else tuple(team.motors.allowed if team else ())
    brakes: tuple[BrakePlace, ...] = ("motor_end", "output_end") if hold_unpowered else ("none",)

    options: list[GearboxOption] = []
    rejected: list[Rejected] = []
    notes: list[str] = []
    left_out: list[str] = []
    for motor in allowed:
        limit, remark = _starting_limit(motor, current_limit_a)
        notes += [remark] if remark else []
        if limit is None:
            rejected += [
                Rejected(g, "have no current limit", remark)
                for g in candidates((motor,), brakes=brakes, use=use)
            ]
            continue
        curve = MotorCurve.from_catalog(motor, voltage=voltage, constants=constants)
        notes.append(f"{curve.describe()}; current limit at most {limit:g} A")
        for gearbox in candidates((motor,), brakes=brakes, use=use):
            judge = _Judge(gearbox, curve, limit, job)
            result = judge.verdict()
            left_out += [n for n in judge.left_out if n not in left_out]
            if isinstance(result, GearboxOption):
                options.append(result)
            else:
                rejected.append(result)

    options.sort(
        key=lambda o: (
            bool(o.warnings), o.gearbox.cartridges, -round(min(o.margin, 2.0), 2),
            o.mass.value if o.mass.value is not None else math.inf,
        )
    )  # fmt: skip
    shaft = "not checked" if shaft_material is None else _shaft_words(shaft_material)
    notes += [
        f"efficiency {efficiency.value:.0%} for each gear set ({efficiency.status.value}): {efficiency.note}",
        f"safety factor {factor.value:g} on REV's breaking loads ({factor.status.value}): {factor.note}",
        f"output shaft: {shaft}",
        f"a margin under {COMFORTABLE_MARGIN:g} is called tight",
        f"{voltage:g} V at the motors. A loaded battery gives less: try voltage=10 to see the effect",
    ]
    return GearboxChoice(tuple(options), tuple(rejected), (*notes, *left_out))


def assumed(
    name: str, fallback: Sourced, *, given: float | None = None, team: TeamProfile | None = None
) -> Sourced:
    """A value passed in, else the team's own ``limits`` entry in ``team/profile.yaml``, else the fallback."""
    if given is not None:
        return Sourced.estimated(given, "given by the caller")
    mine = team.limits.get(name) if team else None
    if mine is None:
        return fallback
    said = "confirmed by the team" if mine.confirmed else "not confirmed by the team"
    return Sourced.estimated(mine.value, f"team/profile.yaml limits.{name}, {said}. {mine.note}".strip())


def _shaft_words(material: str) -> str:
    twist = shaft_limit(material)
    if twist.value is None:
        return f"NOT CHECKED, because {twist.note}"
    return (
        f"1/2 in rounded hex in {material} twists for good at {twist.value:.0f} N-m; "
        f"safety factor {SHAFT_SAFETY_FACTOR.value:g} ({SHAFT_SAFETY_FACTOR.note})"
    )


def _starting_limit(motor: str, given: float | Mapping[str, float] | None) -> tuple[float | None, str]:
    """The current limit to start from and anything to say about it. None when there is nothing to go on."""
    wanted = given.get(motor) if isinstance(given, Mapping) else given
    try:
        low, high = suggested_current_limit(motor)
    except MissingDataError:
        if wanted is None:
            return None, f"REV suggests no current limit for {motor}, so pass current_limit_a to include it"
        return wanted, ""
    if wanted is not None and wanted > high:
        return high, f"{motor}: {wanted:g} A was asked for, but REV suggests no more than {high:g} A"
    return (low if wanted is None else wanted), ""


class _Refused(Exception):  # noqa: N818 - a verdict, not a fault
    """Raised to turn a gearbox down: the kind of reason, the numbers, and how close it came."""

    def __init__(self, why: str, detail: str, margin: float | None = None) -> None:
        super().__init__(detail)
        self.why, self.detail, self.margin = why, detail, margin


class _Judge:
    """Tries one gearbox against the job, collecting reasons and warnings on the way."""

    def __init__(self, gearbox: MaxPlanetary, curve: MotorCurve, limit: float, job: _Job) -> None:
        self.gearbox, self.curve, self.given, self.job = gearbox, curve, limit, job
        self.efficiency = train_efficiency(gearbox, job.stage_efficiency)
        self.reasons: list[str] = []
        self.warnings: list[str] = []
        self.left_out: tuple[str, ...] = ()
        # A jam or a hard stop always reaches the current limit, so the limit must suit the gears and shaft.
        self.most, self.weakest = safe_motor_torque(
            gearbox, safety_factor=job.safety_factor, shaft_material=job.shaft_material,
            max_output_nm=job.max_output_nm,
        )  # fmt: skip
        amps = curve.free_current_a + self.most / curve.torque_per_amp
        self.limit = float(math.floor(amps)) if amps < limit else limit
        cut = f"with the limit cut to {self.limit:g} A to protect the {self.weakest}"
        self.at_limit = cut if amps < limit else f"at {limit:g} A"

    def verdict(self) -> GearboxOption | Rejected:
        try:
            return self._option()
        except _Refused as no:
            return Rejected(self.gearbox, no.why, no.detail, no.margin)

    def _option(self) -> GearboxOption:
        self._rules()
        torque_margin = speed_margin = seconds = running = None
        if self.job.move is None:
            torque_margin, speed_margin, running = self._steady()
            margin = min(torque_margin, speed_margin)
        else:
            seconds = self._move(self.job.move)
            margin = self.job.move.seconds / seconds
        if margin < COMFORTABLE_MARGIN:
            self.warnings.append(
                f"tight: only {margin - 1:.0%} in hand before friction, battery sag and wear"
            )
        used = self.curve.torque_at(0, self.limit) / self.most
        self.reasons.append(
            f"at the current limit the {self.weakest} carries {used:.0%} of its allowed torque"
        )
        load = self.job.hold_torque_nm
        holding = self._hold(load) if load else None
        built = replace(self.gearbox, current_limit_a=self.limit, load_torque_nm=load)
        length, mass = built.overall_length, built.mass()
        self._envelope(length, mass)
        return GearboxOption(
            built, margin, torque_margin, speed_margin, seconds, running, holding, self.weakest, used,
            length, mass, tuple(self.reasons), tuple(self.warnings),
        )  # fmt: skip

    def _rules(self) -> None:
        for p in self.gearbox.problems():
            if p.severity == "error":
                raise _Refused("are ruled out by REV", p.message)
            self.warnings.append(p.message)
        wanted = self.job.same_direction
        if wanted is not None and self.gearbox.turns_same_way != wanted:
            raise _Refused("turn the wrong way", _direction(self.gearbox))
        idle = self.curve.free_current_a
        if self.given <= idle:
            name = component(self.gearbox.motor).name
            detail = f"{self.given:g} A is less than the {name} takes with no load, which is {idle:g} A"
            raise _Refused("cannot be used", detail)
        if self.limit <= idle:
            raise _Refused("cannot be used", f"the {self.weakest} allows no useful current")
        if self.gearbox.rating()[0] is Rating.ALLOWED:
            self.reasons.append("REV's chart allows this stack")
        if not self.gearbox.turns_same_way:
            self.reasons.append(_direction(self.gearbox))

    def _steady(self) -> tuple[float, float, float]:
        """Torque margin, speed margin and motor current for a torque wanted at a speed."""
        torque, speed, curve = self.job.torque_nm, self.job.speed_rpm, self.curve
        assert torque is not None
        assert speed is not None
        ratio = self.gearbox.ratio
        fastest = curve.top_speed_rpm / ratio
        if fastest < speed:
            raise _Refused("are too slow", f"tops out at {fastest:.0f} rpm with no load", fastest / speed)
        there = curve.torque_at(speed * ratio, self.limit) * ratio * self.efficiency
        if there < torque:
            detail = f"gives {there:.3g} N-m at {speed:.0f} rpm {self.at_limit}"
            raise _Refused("are too weak at that speed", detail, there / torque)
        needed = torque / ratio / self.efficiency
        reach, amps = curve.speed_at(needed, self.limit) / ratio, curve.current_at(needed)
        self.reasons += [
            f"gives {there:.3g} N-m at {speed:.0f} rpm {self.at_limit}: {there / torque:.2f} x the need",
            f"reaches {reach:.0f} rpm under load, drawing {amps:.0f} A in the motor",
        ]
        return there / torque, reach / speed, amps

    def _move(self, move: Move) -> float:
        """Shortest time for the move."""
        try:
            motion = time_to_move(
                self.curve, inertia_kg_m2=move.inertia_kg_m2, ratio=self.gearbox.ratio,
                travel_deg=move.travel_deg, efficiency=self.efficiency, load_torque_nm=move.load_torque_nm,
                current_limit_a=self.limit,
            )  # fmt: skip
        except OverloadError:
            most = self.curve.torque_at(0, self.limit) * self.gearbox.ratio * self.efficiency
            detail = f"gives {most:.3g} N-m {self.at_limit}; the load alone is {move.load_torque_nm:.3g} N-m"
            raise _Refused("cannot lift the load", detail, most / move.load_torque_nm) from None
        self.left_out = motion.notes
        margin = move.seconds / motion.seconds
        if margin < 1:
            raise _Refused("are too slow", f"takes {motion.seconds:.2f} s {self.at_limit}", margin)
        self.reasons.append(
            f"makes the move in {motion.seconds:.2f} s at best {self.at_limit}: "
            f"{margin:.2f} x faster than asked"
        )
        return motion.seconds

    def _hold(self, load: float) -> float:
        """Current in the motor that keeps the stopped load where it is."""
        self._shaft_holds(load)
        if self.gearbox.brake != "none":
            most = self.gearbox.holding_limit(safety_factor=self.job.safety_factor)
            if load > most:
                detail = f"holds {most:.3g} N-m with the power off; the load is {load:.3g} N-m"
                raise _Refused("have too small a brake", detail, most / load)
            self._lifts(load)
            release = self.gearbox.release_torque(load)
            if release > self.curve.torque_at(0, self.limit):
                raise _Refused("cannot release the brake", f"needs {release:.3g} N-m from the motor")
            self.reasons += [
                f"the brake holds up to {most:.3g} N-m with the power off; the load is {load:.3g} N-m",
                f"the motor needs {release:.2g} N-m to release the brake, even when lowering",
            ]
            return 0.0
        try:
            amps = self.curve.current_at(load / self.gearbox.ratio)
        except OverloadError as problem:
            raise _Refused("cannot hold the load", str(problem)) from None
        if amps > self.limit:
            detail = f"holding still takes {amps:.0f} A, over the {self.limit:g} A limit"
            raise _Refused("cannot hold the load", detail, self.limit / amps)
        self._lifts(load)
        self.reasons.append(
            f"holding the load still takes {amps:.0f} A without help from friction; with no power it falls"
        )
        try:
            gentle = suggested_current_limit(self.gearbox.motor)[0]
        except MissingDataError:
            gentle = self.limit
        if amps > gentle / 2:
            self.warnings.append(
                f"{amps:.0f} A while standing still heats the motor: hold only briefly, or add a spring"
            )
        return amps

    def _lifts(self, load: float) -> None:
        most = self.curve.torque_at(0, self.limit) * self.gearbox.ratio * self.efficiency
        if load > most:
            detail = f"gives {most:.3g} N-m {self.at_limit}; the load is {load:.3g} N-m"
            raise _Refused("cannot lift the load", detail, most / load)
        if most < COMFORTABLE_MARGIN * load:  # power.motor-strength warns of the same
            self.warnings.append(
                f"tight: it gives {most:.3g} N-m, only {most / load:.2f} times what holds the load still"
            )

    def _shaft_holds(self, load: float) -> None:
        """The stopped load goes through the output shaft, whatever holds it."""
        if self.job.shaft_material is None:
            return
        twist = shaft_limit(self.job.shaft_material).value
        if twist is None:
            return
        most = twist / SHAFT_SAFETY_FACTOR.require("shaft safety factor")
        if load > most:
            detail = f"the shaft may carry {most:.3g} N-m; the load is {load:.3g} N-m"
            raise _Refused("have too weak an output shaft", detail, most / load)

    def _envelope(self, length: Sourced, mass: Sourced) -> None:
        room, budget = self.job.max_length, self.job.max_mass_kg
        if room is not None:
            if length.value is None:
                raise _Refused("have an unknown length", length.note)
            if length.value > room:
                raise _Refused("are too long", f"{length.value:.0f} mm with its motor", room / length.value)
        if budget is not None:
            if mass.value is None:
                raise _Refused("have an unknown mass", mass.note)
            if mass.value > budget:
                raise _Refused("are too heavy", f"{mass.value:.2f} kg with its motor", budget / mass.value)


def _direction(gearbox: MaxPlanetary) -> str:
    way = "the same way as" if gearbox.turns_same_way else "opposite to"
    return f"the output turns {way} the motor"
