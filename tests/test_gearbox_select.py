"""Choosing gearboxes, and the checks on them. Each check meets a planted fault and a design it must pass."""

import math
from collections.abc import Mapping
from dataclasses import dataclass, replace
from functools import partial

import pytest
from test_planetary import rev_cad  # noqa: F401 - a fixture

from frccad.calc.motors import MotorCurve
from frccad.checks import gearbox as gearbox_checks  # noqa: F401 - registers the checks
from frccad.checks.context import Context
from frccad.checks.findings import Report, run_checks
from frccad.core.assembly import Assembly
from frccad.core.frames import Frame
from frccad.core.interfaces import Bore, Interface, Profile
from frccad.core.part import Part
from frccad.parts.bearings import half_hex_bearing
from frccad.parts.motors import motor
from frccad.parts.planetary import MaxPlanetary, Use
from frccad.parts.sprockets import Sprocket
from frccad.parts.stock import HexShaft
from frccad.select.gearbox import (
    Move,
    NoGearboxError,
    gear_sets,
    safe_motor_torque,
    select_gearbox,
    shaft_limit,
    train_efficiency,
)
from frccad.team.profile import load_profile
from frccad.units import inch

VORTEX, NEO, NEO2, NEO550 = "rev.neo-vortex", "rev.neo-v1-1", "rev.neo-2-0", "rev.neo-550"


# Choosing --------------------------------------------------------------------------------------------------


def test_best_choice_really_does_the_job():
    """Checked again here with the motor curve alone: torque x ratio x losses at the wanted speed."""
    choice = select_gearbox(torque_nm=4, speed_rpm=500, motors=[NEO])
    for option in choice.options:
        box = option.gearbox
        give = MotorCurve.from_catalog(NEO).torque_at(500 * box.ratio, option.current_limit_a)
        losses = 0.9 ** (len(box.stages) + box.stages.count(9))  # a 9:1 holds two gear sets
        assert give * box.ratio * losses >= 4
        assert option.margin >= 1
        assert option.torque_margin == pytest.approx(give * box.ratio * losses / 4)


def test_everything_is_accounted_for():
    """5 ratios taken 1, 2 or 3 at a time, in any mix: 5 + 15 + 35 = 55 stacks for each motor."""
    choice = select_gearbox(torque_nm=4, speed_rpm=500, motors=[NEO, NEO550])
    assert len(choice.options) + len(choice.rejected) == 2 * 55
    assert all(r.detail for r in choice.rejected)
    assert choice.options == tuple(sorted(choice.options, key=lambda o: bool(o.warnings)))


def test_rejections_say_why():
    choice = select_gearbox(torque_nm=4, speed_rpm=500, motors=[NEO])
    slow = choice.why_not(stages=(5, 5))[0]
    assert slow.why == "are too slow"  # 5676 / 25 = 227 rpm
    assert "227" in slow.detail
    assert choice.why_not(stages=(9, 9, 4))[0].why == "are ruled out by REV"
    weak = select_gearbox(torque_nm=30, speed_rpm=500, motors=[NEO]).why_not(stages=(4,))[0]
    assert weak.why == "are too weak at that speed"
    text = choice.report()
    for words in ("Rejected:", "Assumed:", "efficiency 90%", "safety factor 2", "estimated"):
        assert words in text


def test_impossible_job_says_what_to_do():
    with pytest.raises(NoGearboxError, match=r"Closest.*belt or chain"):
        _ = select_gearbox(torque_nm=300, speed_rpm=200).best


def test_current_is_cut_to_what_the_gears_can_take():
    """A 9:1 then 9:1 stack on a Vortex: REV's 180 N-m / 2 over 81 leaves 1.11 N-m for the motor."""
    box = MaxPlanetary(motor=VORTEX, stages=(9, 9))
    most, part = safe_motor_torque(box, safety_factor=2, shaft_material=None)
    assert (most, part) == (pytest.approx(90 / 81), "2: 9:1")
    choice = select_gearbox(torque_nm=30, speed_rpm=40, motors=[VORTEX], shaft_material=None)
    option = next(o for o in choice.options if o.gearbox.stages == (9, 9))
    push = MotorCurve.from_catalog(VORTEX).torque_at(0, option.current_limit_a)
    assert push * 81 <= 90
    assert option.current_limit_a < 80
    assert option.strength_used == pytest.approx(1, abs=0.03)


def test_the_shaft_is_usually_weaker_than_the_gears():
    """1/2 in hex in 7075-T6: about 95 to 107 N-m, from research 07. The last gear stage may carry 120."""
    assert 90 < (shaft_limit().value or 0) < 110
    box = MaxPlanetary(motor=NEO, stages=(5, 5))
    assert "shaft" in safe_motor_torque(box, safety_factor=2)[1]


def test_the_nine_to_one_counts_as_two_gear_sets():
    assert gear_sets(MaxPlanetary(motor=NEO, stages=(9,))) == 2
    assert train_efficiency(MaxPlanetary(motor=NEO, stages=(9, 5)), 0.9) == pytest.approx(0.729)


def test_arm():
    """4 kg at 0.45 m: 4 x 9.81 x 0.45 = 17.7 N-m to hold level, and 0.81 kg m2."""
    move = Move.arm(mass_kg=4, reach=450, travel_deg=100, seconds=0.5)
    assert move.load_torque_nm == pytest.approx(17.65, abs=0.02)
    assert move.inertia_kg_m2 == pytest.approx(0.81)
    choice = select_gearbox(move=move, use="arm")
    assert choice.best.move_seconds is not None
    assert choice.best.move_seconds < 0.5
    # The motor holds the arm up, and that current is what heats it: torque / ratio, back through the curve.
    held = MotorCurve.from_catalog(choice.best.gearbox.motor).current_at(17.65 / choice.best.gearbox.ratio)
    assert choice.best.holding_current_a == pytest.approx(held, rel=0.01)
    with pytest.raises(NoGearboxError, match="ruled out by REV"):  # an arm may not use REV's brake
        _ = select_gearbox(move=move, use="arm", hold_unpowered=True).best


def test_lift_and_brake():
    """55 kg on a 25 mm drum: 55 x 9.81 x 0.0125 = 6.74 N-m, and 500 mm is 6.37 turns."""
    move = Move.lift(mass_kg=55, drum_diameter=25, travel=500, seconds=3)
    assert move.load_torque_nm == pytest.approx(6.74, abs=0.01)
    assert move.travel_deg / 360 == pytest.approx(500 / (math.pi * 25))
    choice = select_gearbox(move=move, use="climber", hold_unpowered=True)
    assert all(o.gearbox.brake != "none" and o.holding_current_a == 0 for o in choice.options)
    heavy = select_gearbox(move=replace(move, load_torque_nm=20), use="climber", hold_unpowered=True)
    assert all(o.gearbox.brake == "motor_end" for o in heavy.options)  # over 16.95 N-m at the output
    behind = [r for r in heavy.rejected if r.gearbox.brake == "output_end"]
    assert any("protect the 3: brake; the load alone is 20" in r.detail for r in behind)
    parked = select_gearbox(torque_nm=5, speed_rpm=100, use="climber", hold_torque_nm=20, hold_unpowered=True)
    assert "have too small a brake" in {r.why for r in parked.rejected}
    assert all(o.gearbox.brake == "motor_end" for o in parked.options)


def test_the_output_shaft_and_the_motor_must_hold_the_load_too():
    """A 1/2 in 7075-T6 hex twists for good at about 106 N-m: with a factor of 1.5 it may carry about 71.

    A jam may not pass 71 either, so after three gear sets and the brake at 90 % each, the motor lifts at most
    71 x 0.66 = 47.
    """
    choose = partial(select_gearbox, torque_nm=5, speed_rpm=20, use="climber", hold_unpowered=True)
    assert choose(hold_torque_nm=44).options
    over = choose(hold_torque_nm=80)
    assert not over.options
    assert "have too weak an output shaft" in {r.why for r in over.rejected}
    # With a stronger shaft of your own, the gears set the limit: 250 / 2 = 125 N-m in the socket.
    assert choose(hold_torque_nm=80, shaft_material=None).options
    # Every option left can lift what it holds.
    for option in choose(hold_torque_nm=40).options:
        box = option.gearbox
        give = MotorCurve.from_catalog(box.motor).torque_at(0, option.current_limit_a)
        assert give * box.ratio * 0.9 ** gear_sets(box) >= 40


def test_options_pass_the_checks():
    """What the selector offers, the checks accept."""
    move = Move.lift(mass_kg=55, drum_diameter=25, travel=500, seconds=3)
    lifts = select_gearbox(move=move, use="lift", hold_unpowered=True)  # type: ignore[arg-type]
    rollers = select_gearbox(torque_nm=3, speed_rpm=500, use="roller")
    clean = [o.gearbox for o in (*lifts.options[:4], *rollers.options[:4]) if not o.warnings]
    assert len(clean) > 4
    for box in clean:
        report = check(drive(box))
        for name in ("stack", "torque", "brake"):
            assert found(report, f"power.planetary-{name}") == [], box.title


def test_the_load_is_a_size_without_a_direction():
    down = Move(0.01, 360, 1, load_torque_nm=-6.7)
    helped = select_gearbox(move=down, use="climber", hold_unpowered=True)
    assert helped.best.gearbox.load_torque_nm == 6.7
    assert select_gearbox(torque_nm=2, speed_rpm=600, hold_torque_nm=0).best.gearbox.load_torque_nm == 0
    assert select_gearbox(torque_nm=2, speed_rpm=600).best.gearbox.load_torque_nm is None
    for wrong in (-20, math.nan):
        with pytest.raises(ValueError, match="hold_torque_nm"):
            select_gearbox(torque_nm=2, speed_rpm=600, hold_torque_nm=wrong)


def test_unknown_use_is_refused():
    with pytest.raises(ValueError, match="'climber'"):
        select_gearbox(torque_nm=2, speed_rpm=600, use="turret")  # type: ignore[arg-type]


def test_limits_on_size_mass_and_direction(rev_cad):  # noqa: F811
    choose = partial(select_gearbox, torque_nm=4, speed_rpm=500)
    every = choose()
    longest = max(o.length.value or 0 for o in every.options)
    short = choose(max_length=longest - 1)
    assert 0 < len(short.options) < len(every.options)
    assert all((o.length.value or 1e9) < longest for o in short.options)
    light = choose(max_mass_kg=0.6)
    assert all((o.mass.value or 1e9) <= 0.6 for o in light.options)
    backwards = choose(same_direction=False)
    assert backwards.options
    assert all(o.gearbox.stages.count(2) % 2 for o in backwards.options)


def test_current_limit_rules():
    choose = partial(select_gearbox, torque_nm=2, speed_rpm=600)
    none = choose(motors=[NEO2])
    assert not none.options or all(o.current_limit_a <= 60 for o in none.options)
    given = choose(motors=[NEO2], current_limit_a=40)
    assert given.best.current_limit_a <= 40
    high = choose(motors=[NEO550], current_limit_a=80)
    assert all(o.current_limit_a <= 40 for o in high.options)
    assert any("80 A was asked for" in a for a in high.assumptions)


def test_bad_requests():
    move = Move(1, 90, 1)
    for wrong in (
        select_gearbox,
        partial(select_gearbox, torque_nm=3),
        partial(select_gearbox, torque_nm=3, speed_rpm=0),
        partial(select_gearbox, torque_nm=3, move=move),
    ):
        with pytest.raises(ValueError, match="torque_nm"):
            wrong()
    with pytest.raises(ValueError, match="hold_torque_nm"):
        select_gearbox(torque_nm=3, speed_rpm=100, hold_unpowered=True)


# Checks ----------------------------------------------------------------------------------------------------


def check(assembly: Assembly) -> Report:
    return run_checks(Context(assembly, team=load_profile()), only=["power"])


def drive(box: MaxPlanetary, *, supported: bool = True, shaft: HexShaft | None = None) -> Assembly:
    """A gearbox turning a hex shaft, with or without a bearing at its far end."""
    a = Assembly("drive")
    g = a.add(box.assembly(), "gearbox", at=Frame.identity())
    rod = a.add(shaft or HexShaft(length=150, corner_diameter=13.75, material="aluminum-7075-t6"), "shaft")
    a.on_shaft(rod["axis"], g["output"])
    if supported:
        b = a.add(half_hex_bearing(), "bearing")
        a.on_shaft(b["bore"], rod["axis"], at=120)
    return a


GOOD = MaxPlanetary(motor=NEO, stages=(5, 4), current_limit_a=40, use="roller")


def found(report: Report, check_id: str) -> list[tuple[str, str]]:
    result = next(r for r in report.results if r.id == check_id)
    return [(f.severity.value, f.message) for f in result.findings]


def test_a_good_drive_passes_every_check():
    report = check(drive(GOOD))
    mine = [r for r in report.results if r.id.startswith(("power.planetary", "power.motor-current"))]
    assert len(mine) == 4
    assert [f for r in mine for f in r.findings] == []
    assert {r.id: r.examined for r in mine}["power.planetary-torque"] == 1


@pytest.mark.parametrize(
    ("check_id", "changes", "severity", "words"),
    [
        ("power.planetary-stack", {"stages": (4, 5)}, "error", "wrong order"),
        ("power.planetary-stack", {"stages": (9, 9)}, "warning", "does not recommend"),
        ("power.planetary-stack", {"stages": (9, 5, 4)}, "error", "does not allow"),
        ("power.planetary-stack", {"stages": (2, 5)}, "unresolved", "not published"),
        ("power.planetary-torque", {"stages": (9, 4, 4)}, "error", "stays twisted"),
        ("power.planetary-torque", {"stages": (9, 4, 4), "current_limit_a": 60}, "error", "4:1"),
        ("power.planetary-torque", {"current_limit_a": None}, "unresolved", "no current limit"),
        ("power.planetary-brake", {"brake": "motor_end", "use": "arm", "load_torque_nm": 5}, "error", "arm"),
        ("power.planetary-brake", {"brake": "motor_end", "use": "climber"}, "unresolved", "not given"),
        (
            "power.planetary-brake",
            {"brake": "output_end", "use": "climber", "load_torque_nm": 20},
            "error",
            "may hold 16.9",
        ),
        ("power.motor-current-limit", {"current_limit_a": 75}, "warning", "above REV's maximum"),
        # A NEO at 40 A gives 2.6 x 38.2 / 103.2 = 0.962 N-m; x 20 with 0.9 lost twice is 15.6 N-m.
        ("power.planetary-torque", {"use": "arm", "load_torque_nm": 15.7}, "error", "gives 15.6 N-m"),
        ("power.planetary-torque", {"load_torque_nm": 15.7}, "error", "cannot move the load"),
        ("power.planetary-torque", {"use": "elevator"}, "unresolved", "load is not given"),
        ("power.planetary-torque", {"use": None}, "unresolved", "load is not given"),
        # The shaft yields at about 106 N-m and may carry 71; gears and brake alone would hold 120.
        (
            "power.planetary-brake",
            {"stages": (5, 5, 4), "brake": "motor_end", "use": "climber", "load_torque_nm": 80},
            "error",
            "may carry 71 N-m",
        ),
        # 80 % of 60 N-m through 5:1 is 9.6 N-m to unlock the brake.
        (
            "power.planetary-brake",
            {"stages": (5,), "brake": "motor_end", "use": "climber", "load_torque_nm": 60},
            "error",
            "needs 9.60 N-m to release",
        ),
        (
            "power.planetary-brake",
            {"brake": "motor_end", "use": "climber", "load_torque_nm": 5, "current_limit_a": None},
            "unresolved",
            "can release the brake",
        ),
    ],
)
def test_planted_faults(check_id, changes, severity, words):
    results = found(check(drive(replace(GOOD, **changes))), check_id)
    assert any(s == severity and words in message for s, message in results), results


def test_a_good_brake_passes():
    climber = replace(GOOD, brake="motor_end", use="climber", load_torque_nm=13)
    report = check(drive(climber))
    assert found(report, "power.planetary-brake") == []
    assert found(report, "power.planetary-torque") == []


def test_a_gearbox_without_its_shaft_is_unresolved():
    """Most often the shaft is the weakest part, so leaving it out may not look like a pass."""
    climber = replace(GOOD, brake="motor_end", use="climber", load_torque_nm=13)
    bare = Assembly("bench")
    bare.add(climber.assembly(), "gearbox", at=Frame.identity())
    for name in ("power.planetary-torque", "power.planetary-brake"):
        assert found(check(bare), name) == [
            ("unresolved", "cannot check the twist of the output shaft: no shaft is joined to the gearbox")
        ]
    own = Assembly("bench")
    own.add(replace(climber, output_shaft=inch(3)).assembly(), "gearbox", at=Frame.identity())
    assert found(check(own), "power.planetary-brake") == []


def arm_drive(*, by_chain: bool, bearings: int, use: Use | None = "arm") -> Assembly:
    """An arm hub, or a sprocket for a chain to the arm, on the gearbox's output shaft."""
    a = drive(replace(GOOD, use=use), supported=bearings > 0)
    if bearings > 1:
        a.on_shaft(a.add(half_hex_bearing(), "inner")["bore"], a.nodes["shaft"]["axis"], at=30)
    wheel = Sprocket(component_id="rev.25-sprocket", teeth=16, bore="1/2 in hex", part_number="REV-21-2016")
    rider = wheel if by_chain else ArmHub()
    a.on_shaft(a.add(rider, "rider")["bore"], a.nodes["shaft"]["axis"], at=60)
    return a


@dataclass(eq=False, kw_only=True)
class ArmHub(Part):
    """A made part with a hex bore, such as the root of an arm."""

    def interfaces(self) -> Mapping[str, Interface]:
        return {"bore": Interface("bore", Frame.identity(), Bore(Profile.HEX, 12.9, 20, drives=True))}

    def build(self, lod):
        from build123d import Cylinder, Pos

        return Pos(0, 0, 10) * (Cylinder(25, 20) - Cylinder(7.5, 20))


def test_an_arm_may_not_hang_on_the_gearbox():
    hung = found(check(arm_drive(by_chain=False, bearings=1)), "power.arm-on-gearbox")
    assert [s for s, _ in hung] == ["error"]
    assert "rider" in hung[0][1]
    assert found(check(arm_drive(by_chain=False, bearings=2)), "power.arm-on-gearbox") == []
    assert found(check(arm_drive(by_chain=True, bearings=1)), "power.arm-on-gearbox") == []
    unsaid = found(check(arm_drive(by_chain=False, bearings=1, use=None)), "power.arm-on-gearbox")
    assert [s for s, _ in unsaid] == ["unresolved"]
    assert found(check(arm_drive(by_chain=False, bearings=1, use="roller")), "power.arm-on-gearbox") == []


def test_a_shaft_of_unknown_strength_is_unresolved():
    odd = HexShaft(length=150, corner_diameter=13.75, material="unobtainium")
    results = found(check(drive(GOOD, shaft=odd)), "power.planetary-torque")
    assert [s for s, _ in results] == ["unresolved"]


def test_neo_550_left_at_the_default_limit_is_an_error():
    """80 A is what a SPARK does out of the box. In REV's locked rotor test it killed a NEO 550 in 2 s."""
    a = Assembly("bench")
    a.add(motor(NEO550), "small", at=Frame.identity())
    a.add(motor(VORTEX), "big", at=Frame.at(200, 0, 0))
    results = found(check(a), "power.motor-current-limit")
    assert sorted(s for s, _ in results) == ["error", "info"]
    assert "2 s" in next(m for s, m in results if s == "error")
    b = Assembly("bench")
    b.add(motor(NEO550, current_limit_a=30), "small", at=Frame.identity())
    assert found(check(b), "power.motor-current-limit") == []


@pytest.mark.parametrize(
    ("which", "amps", "severity", "words"),
    [  # REV's locked rotor test of the NEO 550: 27 s at 40 A, 5.5 s at 60 A, 2 s at 80 A
        (NEO550, 81, "error", "less than 2 s"),
        (NEO550, 99, "error", "less than 2 s"),
        (NEO550, 80, "error", "about 2 s"),
        # At or above the current of a stopped motor at 12 V, a limit does nothing.
        (NEO550, 100, "error", "protects nothing"),
        (NEO, 105, "error", "protects nothing"),
        (NEO2, 200, "error", "protects nothing"),
        (NEO, 61, "warning", "above REV's maximum"),
        (NEO2, 40, "unresolved", "suggests no limit"),
        # At or below free current nothing is left to push with.
        (NEO, 0, "error", "cannot turn"),
        (NEO, 1.8, "error", "cannot turn"),
        (NEO2, 1, "error", "cannot turn"),
        (NEO, math.nan, "error", "cannot turn"),
    ],
)
def test_every_wrong_limit_is_found(which, amps, severity, words):
    a = Assembly("bench")
    a.add(motor(which, current_limit_a=amps), "motor", at=Frame.identity())
    ((said, message),) = found(check(a), "power.motor-current-limit")
    assert said == severity
    assert words in message
