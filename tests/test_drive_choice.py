"""Gearbox and chain chosen together, against every combination that is sold, tried one by one."""

import math
import random
import re
from dataclasses import replace
from functools import cache, partial
from itertools import combinations_with_replacement

import numpy as np
import pytest
from test_pivots import hung

from frccad.calc.motors import MotorCurve, suggested_current_limit
from frccad.calc.transmission import LoopError, chain_center_distance
from frccad.catalog.registry import CatalogError, component, of_category
from frccad.checks.context import Context
from frccad.checks.findings import Severity, run_checks
from frccad.checks.suite import validate
from frccad.core.assembly import Assembly
from frccad.core.frames import Frame
from frccad.generators import elevator as elevators
from frccad.generators import pivots
from frccad.generators.drives import efficiency, peak_torque_nm
from frccad.generators.elevator import Lift, elevator
from frccad.generators.pivots import plan_pivot_drive
from frccad.parts.collars import bore_texts, same_bore
from frccad.parts.planetary import MaxPlanetary, best_order, ratios_sold
from frccad.parts.sprockets import Sprocket
from frccad.select import gearbox as gearboxes
from frccad.select.gearbox import Move, NoGearboxError, gear_sets, select_gearbox, shaft_limit
from frccad.select.transmission import select_drive
from frccad.team.profile import load_profile
from frccad.units import inch
from frccad.values import MissingDataError

PITCH = 6.35
VORTEX, NEO, NEO550 = "rev.neo-vortex", "rev.neo-v1-1", "rev.neo-550"
SIX_KG = {"mass_kg": 6, "reach": 400, "travel_deg": 95, "seconds": 1.0, "motor_at": (-200, 40)}


# Trying everything ----------------------------------------------------------------------------------------


@cache
def sprockets() -> tuple[dict[int, float], dict[int, float]]:
    """#25 sprockets for a 1/2 in hex shaft, and those that bolt to an arm: teeth, and the room they need."""
    small, plates = {}, {}
    rows = [(owner, row) for owner in of_category("sprocket") for row in owner.record.options]
    for owner, row in rows:
        for bore in bore_texts(str(row.get("bore"))):
            try:
                part = Sprocket(
                    component_id=owner.id, part_number=row.get("part_number"), teeth=row["teeth"], bore=bore
                )
                wide, bolts_on = part.clearance_diameter, "mount" in part.interfaces()
            except (CatalogError, MissingDataError):
                continue
            if part.chain == "#25":
                if bolts_on:
                    plates[int(row["teeth"])] = wide
                elif same_bore(bore, "1/2 in hex"):
                    small[int(row["teeth"])] = wide
    assert (len(small), sorted(plates)) == (14, [48, 64])
    return small, plates


def across(teeth: int) -> float:
    return PITCH / math.sin(math.pi / teeth)


def chains(apart: float) -> list[tuple[int, int]]:
    """Every pair of sprockets that a chain of whole links joins within 6 mm of this distance."""
    small, plates = sprockets()
    out = []
    for a, b in ((a, b) for a in small for b in plates):
        for links in range(4, 400, 2):
            try:
                c = chain_center_distance(a, b, links, PITCH)
            except LoopError:
                continue
            wrap = 180 - 2 * math.degrees(math.asin((across(b) - across(a)) / 2 / c))
            if abs(c - apart) <= 6 and wrap >= 120 and (small[a] + plates[b]) / 2 <= c:
                out.append((a, b))
                break
    return out


@cache
def stacks(motor: str) -> list[tuple[int, int, float]]:
    """Every gearbox REV allows on this motor: its ratio, its gear sets, and the most the motor may give."""
    out = []
    for count in (1, 2, 3):
        for stages in combinations_with_replacement(ratios_sold(), count):
            box = MaxPlanetary(motor=motor, stages=best_order(*stages), use="arm")
            if any(p.severity == "error" for p in box.problems()):
                continue
            twist = shaft_limit().require("shaft") / 1.5 / box.ratio
            most = min(twist, *(s.limit_nm / s.torque_nm for s in box.loads(1.0, safety_factor=2.0)))
            out.append((box.ratio, gear_sets(box), most))
    return out


def fastest(move: Move, pairs: list[tuple[int, int]], motors: tuple[str, ...], given: float | None) -> float:
    """The least time in which any motor, gearbox, pair of sprockets and whole number of amps makes a move."""
    chain = component("ansi.25-chain")
    rated = min(chain.get("rated_working_load"), chain.get("max_working_load_wcp"))
    best = math.inf
    for motor in motors:
        curve = MotorCurve.from_catalog(motor)
        low, high = suggested_current_limit(motor)
        amps = np.arange(1, math.floor(min(given or low, high)) + 1)
        push = curve.torque_per_amp * np.maximum(amps - curve.free_current_a, 0)
        for ratio, sets, most in stacks(motor):
            for a, b in pairs:
                jam = 2000 * push * ratio / across(a)  # N in the chain, with no help from friction
                ok = (jam <= rated) & (push <= most)
                total = ratio * b / a
                give = push[ok] * total * 0.9**sets
                give = give[give > move.load_torque_nm * 1.0001]
                if not len(give):
                    continue
                strongest = curve.stall_torque_nm * total * 0.9**sets
                best = min(best, _time(move, give, strongest, curve.free_speed_rpm / total))
    return best


def _time(move: Move, give: np.ndarray, stall: float, free_rpm: float) -> float:
    """Speed up as hard as the limit and the motor's curve allow, then slow down as hard."""
    load, inertia = move.load_torque_nm, move.inertia_kg_m2
    speeds = np.linspace(0, (1 - load / stall) * 0.999, 400)[:, None] * free_rpm * math.pi / 30
    torque = np.minimum(give, stall * (1 - speeds / (free_rpm * math.pi / 30)))
    slow = inertia / (torque - load) + inertia / (torque + load)
    step = np.diff(speeds, axis=0)
    far = np.cumsum((speeds[1:] * slow[1:] + speeds[:-1] * slow[:-1]) / 2 * step, axis=0)
    long = np.cumsum((slow[1:] + slow[:-1]) / 2 * step, axis=0)
    travel, best = math.radians(move.travel_deg), math.inf
    for i in range(far.shape[1]):
        if travel >= far[-1, i]:
            time = long[-1, i] + (travel - far[-1, i]) / speeds[-1, 0]
        else:
            time = np.interp(travel, far[:, i], long[:, i])
        best = min(best, float(time))
    return best


def refuse_quickly(monkeypatch: pytest.MonkeyPatch) -> None:
    """Leave out the search for advice, which takes longer than the choice itself."""
    monkeypatch.setattr(pivots, "easier", lambda *_: [])
    monkeypatch.setattr(elevators, "easier", lambda *_: [])


@pytest.mark.slow
@pytest.mark.parametrize("seed", range(4))
def test_an_arm_is_refused_only_when_no_combination_moves_it(seed: int, monkeypatch) -> None:
    """Two calculations of the time differ by up to about 0.1 %, so requests closer than 1 % do not count."""
    refuse_quickly(monkeypatch)
    pick, answers = random.Random(seed), []
    for _ in range(12):
        job = {
            "mass_kg": pick.uniform(1, 9), "reach": pick.uniform(150, 500),
            "travel_deg": pick.uniform(40, 140), "seconds": pick.uniform(0.3, 2.5),
        }  # fmt: skip
        apart, way = pick.uniform(70, 300), pick.uniform(0, 2 * math.pi)
        more = {
            "ratio": pick.choice([None, None, 3, 4, 2.667, 5.333]),
            "current_limit_a": pick.choice([None, None, 10, 20, 40, 60]),
            "motors": pick.choice([(VORTEX, NEO, NEO550), (NEO550,), (NEO,)]),
        }
        wanted = more["ratio"]
        pairs = [(a, b) for a, b in chains(apart) if wanted is None or abs(b / a / wanted - 1) <= 0.05]
        best = fastest(Move.arm(**job), pairs, more["motors"], more["current_limit_a"])
        place = (apart * math.cos(way), apart * math.sin(way))
        plan = partial(plan_pivot_drive, **job, **more, motor_at=place)
        if best > 1.01 * job["seconds"]:
            with pytest.raises(LookupError):
                plan()
        elif best < 0.99 * job["seconds"]:
            drive = plan()
            assert drive.link.problems == ()
            assert drive.gearbox.margin >= 1
        answers.append(math.isfinite(best) and best <= job["seconds"])
    assert set(answers) == {True, False}


@pytest.mark.slow
def test_an_elevator_is_refused_only_when_no_combination_moves_it(monkeypatch) -> None:
    refuse_quickly(monkeypatch)

    def lift(**job) -> Lift:
        return elevator(Assembly("lift"), width=508, travel=800, **job)

    light = lift(carried_kg=1, seconds=20).model.phases()[0]
    radius, answers = across(16) / 2000, []
    for carried, seconds, limit in [
        (5, 0.55, 40), (5, 0.9, 40), (5, 0.6, 80), (12, 0.6, 60), (12, 1.6, 30), (20, 1.6, 60), (30, 3, 80),
    ]:  # fmt: skip
        # In a cascade the carriage goes twice as fast as the chain, so what it carries counts twice as a
        # weight and four times when it speeds up.
        mass = light.rope_mass_kg + 4 * (carried - 1)
        force = light.rope_force_n + 2 * (carried - 1) * 9.80665
        move = Move(mass * radius**2, math.degrees(0.4 / radius), seconds, force * radius)
        best = fastest(move, [(16, 16)], (VORTEX, NEO, NEO550), limit)
        assert abs(best / seconds - 1) > 0.01
        answers.append(best < seconds)
        if best < seconds:
            assert lift(carried_kg=carried, seconds=seconds, current_limit_a=limit).drive.link.problems == ()
        else:
            with pytest.raises(NoGearboxError):
                lift(carried_kg=carried, seconds=seconds, current_limit_a=limit)
    assert set(answers) == {True, False}


# What the reviewer found ----------------------------------------------------------------------------------


@pytest.mark.parametrize("limit", [None, 20, 40, 80])
def test_more_motors_to_choose_from_never_make_it_impossible(limit) -> None:
    """The NEO alone needs a big limit here, and pulls the chain apart. The Vortex does it at every one."""
    one = plan_pivot_drive(**SIX_KG, current_limit_a=limit, motors=[VORTEX])
    every = plan_pivot_drive(**SIX_KG, current_limit_a=limit)
    assert every.link.problems == one.link.problems == ()
    assert every.gearbox.margin >= min(one.gearbox.margin, 1.25)


def test_an_elevator_with_a_high_limit_is_built_with_a_lower_one() -> None:
    lift = elevator(Assembly("lift"), width=508, travel=1000, carried_kg=5, seconds=1.6, current_limit_a=60)
    assert lift.drive.link.utilisation is not None
    assert lift.drive.link.utilisation <= 1
    assert any("to protect the chain, belt or rope after the gearbox" in note for note in lift.notes)


def said(plan) -> str:
    with pytest.raises(LookupError) as refusal:
        plan()
    return str(refusal.value)


def test_a_refusal_names_changes_that_work() -> None:
    """Each one is tried here, and the first is not much more than what is needed."""
    hard = partial(plan_pivot_drive, **{**SIX_KG, "seconds": 0.4})
    text = said(hard)
    assert "takes 0.6" in text
    seconds = float(re.findall(r"This works: seconds=([\d.]+)", text)[0])
    share = int(re.findall(r"(\d+)% of the load", text)[0]) / 100
    assert plan_pivot_drive(**{**SIX_KG, "seconds": seconds}).link.problems == ()
    assert plan_pivot_drive(**{**SIX_KG, "seconds": 0.4, "mass_kg": 6 * share}).link.problems == ()
    assert "This works" in said(partial(plan_pivot_drive, **{**SIX_KG, "seconds": seconds / 1.1}))

    weak = said(partial(plan_pivot_drive, **SIX_KG, current_limit_a=5))
    amps = float(re.findall(r"current_limit_a=(\d+)", weak)[0])
    assert plan_pivot_drive(**SIX_KG, current_limit_a=amps).gearbox.current_limit_a <= amps

    odd = said(partial(plan_pivot_drive, **SIX_KG, ratio=7))
    ratio = float(re.findall(r"ratio=([\d.]+)", odd)[0])
    assert plan_pivot_drive(**SIX_KG, ratio=ratio).link.ratio == pytest.approx(ratio, abs=1e-3)

    close = said(partial(plan_pivot_drive, **{**SIX_KG, "motor_at": (-60, 30)}, ratio=4))
    x, y = map(float, re.findall(r"motor_at=\((.+?), (.+?)\)", close)[0])
    assert plan_pivot_drive(**{**SIX_KG, "motor_at": (x, y)}, ratio=4).link.problems == ()
    assert math.hypot(x, y) < 105


def test_a_motor_near_the_axis_gets_a_smaller_sprocket() -> None:
    """With no ratio given. A 64T sprocket and its chain need 97 mm to wrap round a 16T far enough."""
    near = {**SIX_KG, "mass_kg": 3, "motor_at": (-80, 0)}
    assert plan_pivot_drive(**near).link.driven.teeth == 48


# The inventory ---------------------------------------------------------------------------------------------


@pytest.mark.parametrize("counted", ["REV-21-2012", "every other sprocket"])
def test_another_sprocket_on_the_shelf_never_makes_a_lift_or_an_arm_impossible(counted: str) -> None:
    """REV-21-2012 also has 16 teeth, but two rows of them. The lift is laid out for REV-21-2016."""
    needed = {"REV-21-2016", "REV-21-1964", "REV-21-1972"}

    def stock(part: str, number: str | None) -> float:
        if counted.startswith("REV"):
            return 0.0 if number == counted else 3.0
        return 3.0 if number in needed else 0.0

    def lift(availability) -> Lift:
        return elevator(
            Assembly("x"), width=508, travel=1000, carried_kg=5, seconds=1.6, availability=availability
        )

    def bought(drive) -> list[tuple[str, str | None]]:
        return [(i.component_id, i.part_number) for i in (*drive.link.driver.items, *drive.link.driven.items)]

    assert bought(lift(stock).drive) == bought(lift(None).drive) == [("rev.25-sprocket", "REV-21-2016")] * 2
    arm = plan_pivot_drive(**SIX_KG, availability=stock).link
    assert arm.driver.adapter is None
    assert "mount" in arm.driven.part().interfaces()


def test_a_sprocket_with_two_rows_never_carries_one_chain() -> None:
    """The team may count only those. Their middle, where the chain is laid, has no teeth: 4.57 mm off."""

    def stock(part: str, number: str | None) -> float:
        return 0.0 if number == "REV-21-2012" else 3.0

    robot, turning, left = hung()
    drive = plan_pivot_drive(
        mass_kg=3, reach=200, travel_deg=90, seconds=0.6, motor_at=(-130, 40), availability=stock
    )
    drive.install(robot, turning, left["top"])
    report = validate(robot, only=["power.coplanar", "power.chain-length", "geometry"])
    assert [str(f) for f in report.findings(Severity.ERROR)] == []
    for bore in ("1/2 in hex", "MAXSpline"):
        found = select_drive(
            (0, 0), (200, 0), ratio=1, ratio_tolerance=4, torque_nm=2, speed_rpm=200, kinds=["chain"],
            driver_bore="1/2 in hex", driven_bore=bore, availability=stock, limit=2000,
        )  # fmt: skip
        wheels = [w.part() for o in found.options for w in (o.driver, o.driven)]
        assert wheels
        assert {w.rows for w in wheels if isinstance(w, Sprocket)} == {1}


# The current limit ------------------------------------------------------------------------------------------


def test_everybody_reads_which_current_limit_to_set_and_why() -> None:
    """``frc-cad validate`` and ``package`` print these notes."""
    drive = plan_pivot_drive(**SIX_KG)
    amps, curve = drive.gearbox.current_limit_a, MotorCurve.from_catalog(drive.gearbox.gearbox.motor)
    chain = component("ansi.25-chain").get("rated_working_load")
    push = chain * across(drive.link.driver.teeth) / 2000 / drive.gearbox.gearbox.ratio
    most = math.floor(curve.free_current_a + push / curve.torque_per_amp)  # worked out here once more
    assert amps <= most < 80
    says = f"to {amps:g} A, and not to the 80 A that REV suggests: above {most} A a jam overloads the chain"
    assert says in drive.limit_note
    assert says in drive.text()

    lift = Assembly("robot")
    made = elevator(lift, width=508, travel=1000, carried_kg=5, seconds=1.6)
    notes = {n.said_by: n.text for n in lift.all_notes() if "current limit in the motor controller" in n.text}
    assert notes == {("elevator_fixed/drive_gearbox",): made.drive.limit_note}


def test_a_limit_that_breaks_nothing_is_called_what_it_is() -> None:
    """At REV's own suggestion, or at what the designer asked for."""
    light = {**SIX_KG, "mass_kg": 1, "motors": [NEO]}
    usual, high = suggested_current_limit(NEO)
    asked = plan_pivot_drive(**light, current_limit_a=12).gearbox
    assert replace(asked, strength_used=0.1).limit_note.endswith(
        f"to 12 A, and not to the {usual:g} A that REV suggests: the design was sized for 12 A"
    )
    fine = select_gearbox(torque_nm=1, speed_rpm=300, motors=[NEO]).best
    assert usual <= fine.current_limit_a <= high
    assert fine.limit_note.endswith(f"to {fine.current_limit_a:g} A, as REV suggests")


# Requests that make no sense --------------------------------------------------------------------------------


@pytest.mark.parametrize("seconds", [0, -1, math.nan])
def test_a_move_in_no_time_is_refused_in_words(seconds: float) -> None:
    with pytest.raises(ValueError, match="needs seconds above zero"):
        plan_pivot_drive(**{**SIX_KG, "seconds": seconds})
    with pytest.raises(ValueError, match="needs seconds above zero"):
        elevator(Assembly("x"), width=508, travel=1000, carried_kg=5, seconds=seconds)


def test_a_limit_below_what_the_motor_takes_idling_is_not_blamed_on_the_chain() -> None:
    text = said(partial(plan_pivot_drive, **SIX_KG, current_limit_a=1))
    assert "1 A is less than the" in text
    assert "takes with no load" in text
    assert "chain" not in text


# One assumption about a jam -------------------------------------------------------------------------------


def test_the_chain_is_sized_for_the_jam_that_the_checks_assume() -> None:
    """The check reports a shaft that a jam would twist, with the torque that it counts on."""
    drive = plan_pivot_drive(mass_kg=4, reach=300, travel_deg=95, seconds=0.6, motor_at=(-150, 40))
    assert drive.link.pull == pytest.approx(2000 * drive.peak_torque_nm / across(drive.link.driver.teeth))
    curve = MotorCurve.from_catalog(drive.gearbox.gearbox.motor)
    push = curve.torque_at(0, drive.gearbox.current_limit_a)
    assert drive.peak_torque_nm == pytest.approx(push * drive.gearbox.gearbox.ratio)

    strong = MaxPlanetary(motor=NEO, stages=(9, 5), current_limit_a=80, use="other", output_shaft=inch(4))
    robot = Assembly("jam")
    robot.add(strong.assembly(), "gearbox", at=Frame.identity())
    report = run_checks(Context(robot), only=["power.planetary-torque"])
    twisted = next(f for f in report.findings() if "on the output shaft" in f.message)
    option = replace(drive.gearbox, gearbox=strong)
    assert peak_torque_nm(option) == pytest.approx(twisted.measured)


def test_the_speed_of_a_drive_uses_the_efficiency_that_the_team_measured(monkeypatch) -> None:
    """As the choice of the gearbox and the checks do."""
    drive = plan_pivot_drive(**SIX_KG)
    usual, sets = efficiency(drive.gearbox), gear_sets(drive.gearbox.gearbox)
    team = load_profile()
    worse = team.limits["planetary_stage_efficiency"].model_copy(update={"value": 0.8})
    limits = {**team.limits, "planetary_stage_efficiency": worse}
    monkeypatch.setattr(gearboxes, "load_profile", lambda: team.model_copy(update={"limits": limits}))
    assert usual == pytest.approx(0.9**sets)
    assert efficiency(drive.gearbox) == pytest.approx(0.8**sets)


def test_the_words_about_a_drive_say_when_it_is_tight_and_why_the_limit_is_low() -> None:
    drive = plan_pivot_drive(**{**SIX_KG, "seconds": 0.7})
    assert drive.gearbox.margin < 1.25
    text = drive.text()
    assert "in hand before friction, battery sag and wear" in text
    assert "to protect the chain, belt or rope after the gearbox" in text
    assert f"a jam puts {drive.peak_torque_nm:.1f} N-m on the gearbox's shaft" in text


def test_a_brake_is_not_offered_for_an_arm() -> None:
    with pytest.raises(TypeError, match="hold_unpowered"):
        plan_pivot_drive(**SIX_KG, hold_unpowered=True)  # type: ignore[call-arg]
    move = Move.arm(mass_kg=0.2, reach=50, travel_deg=30, seconds=5)
    with pytest.raises(NoGearboxError, match="does not recommend the brake cartridge for an arm") as refusal:
        _ = select_gearbox(move=move, use="arm", hold_unpowered=True).best
    assert "Ask for less" not in str(refusal.value)
