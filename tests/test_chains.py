"""What belts and chains do: turn a joint as it says, carry their load, and stay tight."""

import math

import pytest
import rig

from frccad.calc.loads import Carries
from frccad.calc.shafts import declare
from frccad.checks.findings import Finding, Severity
from frccad.checks.suite import validate
from frccad.core.assembly import Assembly, Joint
from frccad.core.frames import Frame
from frccad.core.part import Mirrored
from frccad.design import load_design
from frccad.parts.chain import chain_around
from frccad.parts.gears import Gear, mesh_gears
from frccad.parts.motors import Motor
from frccad.parts.stock import Plate
from frccad.units import STANDARD_GRAVITY as G

ERROR, WARNING, UNRESOLVED, INFO = Severity.ERROR, Severity.WARNING, Severity.UNRESOLVED, Severity.INFO
RATIO, LOAD, ADJUSTER = "power.follower-ratio", "power.belt-load", "power.chain-adjuster"
BIG = "REV-21-1972"  # 64 teeth, on the same bolt circle as the 48
WORKING = 140 * 4.4482216  # N: the lower of the two working loads in the catalog for #25


def look(a: Assembly, check: str) -> list[Finding]:
    return validate(a, only=[check]).findings()


def about(a: Assembly, check: str, name: str) -> Finding:
    (found,) = [f for f in look(a, check) if name in f.parts]
    return found


def level(**more) -> Assembly:
    a, bar = rig.arm()
    rig.claw(a, bar, **more)
    return a


# The ratio of a joint that follows --------------------------------------------------------------------------


def test_equal_sprockets_keep_a_claw_level() -> None:
    assert look(level(), RATIO) == []


def test_a_follower_whose_chain_has_another_ratio_is_found() -> None:
    """The rehearsal's fault: 64 teeth that stand still and 48 on the claw turn it back 4/3 as far."""
    (found,) = look(level(teeth=(BIG, rig.BOLTED)), RATIO)
    assert found.severity is ERROR
    assert (
        "level_chain moves level by -1.333 deg for each deg of swing, and the joint says -1.000"
        in found.message
    )
    assert "ratio=-1.333" in found.fix
    assert look(level(teeth=(BIG, rig.BOLTED), ratio=-4 / 3), RATIO) == []


def test_a_cascade_whose_carriage_says_the_wrong_speed_is_found() -> None:
    a = load_design("demo_elevator", {}).assembly
    assert look(a, RATIO) == []
    joint = next(j.joint for _, j in a.all_joins() if j.joint and j.joint.name == "elevator_carriage")
    object.__setattr__(joint, "ratio", 0.5)
    (found,) = look(a, RATIO)
    assert (
        "moves elevator_carriage by +1.000 mm for each mm of elevator, and the joint says +0.500"
        in found.message
    )


def test_a_chain_that_holds_both_ends_still_locks_the_joint() -> None:
    """A sprocket on the arm and one on the post, with no hinge for either."""
    a, bar = rig.arm()
    rig.claw(a, bar, chain=False)
    a.mount((stuck := a.add(rig.sprocket(rig.BOLTED), "stuck"))["mount"], bar["top"].shifted(x=0), gap=10)
    still = a.add(rig.sprocket(rig.BOLTED), "on_post")
    pitch = a.locate(stuck).origin
    spot = (a.locate(a.nodes["post"]) @ a.nodes["post"]["top"].frame).inverse().point(pitch)
    a.mount(still["mount"], a.nodes["post"]["top"].shifted(x=rig.FIRST + 300, y=spot[1]), gap=spot[2])
    chain_around(a, links=2 * 47 + 48, on=[still, stuck], name="lock")
    found = about(a, RATIO, "lock")
    assert found.severity is ERROR
    assert found.message.startswith("lock locks swing")


@pytest.mark.parametrize(("ratio", "right"), [(1.0, True), (-1.0, False)])
def test_a_gear_that_rolls_round_another_turns_what_it_carries_forward(ratio, right) -> None:
    """Equal gears, the first one fixed: for each degree of the arm the second turns a degree more."""
    a, hold = rig.post()
    bar = a.add(Plate(thickness=rig.THICK, size=(150, 50)), "arm")
    a.mount(bar["bottom"].shifted(x=-50), hold["top"], gap=40, joint=Joint("swing", "revolute", -30, 30))
    flap = a.add(Plate(thickness=rig.THICK, size=(40, 40)), "flap")
    joint = Joint("tip", "revolute", -30, 30, follows="swing", ratio=ratio)
    a.mount(flap["bottom"], bar["top"].shifted(x=-50 + 50.8), gap=40, joint=joint)
    still, turns = (
        a.add(Gear(component_id="rev.20dp-gear-half-hex", teeth=40, bore="1/2 in hex"), n)
        for n in ("still", "turns")
    )
    a.mount(still["start"], hold["top"], gap=60)
    a.mount(turns["start"], flap["bottom"], gap=40 + rig.THICK - 60 + 40 - 12.7)
    mesh_gears(a, still, turns)
    found = look(a, RATIO)
    assert [f.severity for f in found] == ([] if right else [ERROR]), found
    assert (
        right
        or "moves tip by +1.000 deg for each deg of swing, and the joint says -1.000" in found[0].message
    )


def test_a_follower_that_nothing_moves_is_not_passed() -> None:
    (found,) = look(level(chain=False), RATIO)
    assert found.severity is UNRESOLVED
    assert "nothing that is drawn makes level follow swing" in found.message


# Loads -----------------------------------------------------------------------------------------------------


def test_the_pull_of_a_chain_at_the_current_limit() -> None:
    """Twice the torque over the pitch diameter, as chain makers say. 1:1 loses nothing in a jam."""
    from test_loads import PUSH

    a, _ = rig.arm(stages=(5,))
    pitch_radius = 0.25 * 25.4 / math.sin(math.pi / 16) / 2
    found = about(a, LOAD, "drive_chain")
    assert found.severity is INFO
    assert found.data["pull_n"] == pytest.approx(PUSH * 5 * 1000 / pitch_radius, rel=1e-6)  # 296 N
    assert found.limit == pytest.approx(WORKING, rel=1e-4)


def test_a_current_limit_that_overloads_a_chain_is_found_and_the_right_one_is_named() -> None:
    heavy, _ = rig.arm(stages=(5, 5), amps=40)
    found = about(heavy, LOAD, "drive_chain")
    assert found.severity is ERROR
    assert "a jam at 40 A pulls on drive_chain with 1478 N, and #25 chain may work at 623 N" in found.message
    assert "set the current limit of drive_box/motor to 17 A or less" in found.fix
    for amps, severity in ((17, INFO), (18, ERROR)):
        assert about(rig.arm(amps=amps)[0], LOAD, "drive_chain").severity is severity


def test_a_chain_that_keeps_a_claw_level_carries_its_weight() -> None:
    """With no motor there is only weight: 4 kg, 170 mm out from the wrist, on a 48 tooth sprocket."""
    a, hold = rig.post()
    bar = a.add(Plate(thickness=rig.THICK, size=(rig.LONG, rig.WIDE), name="Bar"), "arm")
    joint = Joint("swing", "revolute", -60, 80)
    a.mount(bar["bottom"].shifted(x=rig.FIRST), hold["top"], gap=60, joint=joint)
    plate = rig.claw(a, bar)
    declare(a, Carries(plate["bottom"].shifted(x=90), mass_kg=4, what="CRATE"))
    own = plate.item.mass_properties().mass.require("mass")  # type: ignore[union-attr]
    turns = (4 * 170 + own * 80) / 1000 * G  # N-m about the wrist
    radius = 48 * 0.25 * 25.4 / (2 * math.pi)
    found = about(a, LOAD, "level_chain")
    assert found.data["pull_n"] == pytest.approx(turns * 1000 / radius, rel=1e-3)  # 170 N
    assert "the weight behind it, at rest" in found.message


def test_a_cascade_chain_holds_half_of_what_the_drive_pulls() -> None:
    """When the carriage runs into something, each run of its chain carries half, as the generator notes."""
    a = load_design("demo_elevator", {}).assembly
    drive = about(a, LOAD, "elevator_fixed/drive_chain").data["pull_n"]
    cascade = about(a, LOAD, "elevator_stage/cascade_chain").data["pull_n"]
    assert cascade == pytest.approx(drive / 2, rel=0.01)


def test_a_claw_that_runs_into_something_pulls_on_its_level_chain() -> None:
    """At the tip, 180 mm past the wrist and 560 mm from the axis, with the arm and the claw in line.

    The push there is torque / 560 mm, and that times 180 mm is what the claw's sprocket has to hold.
    """
    a, bar = rig.arm(amps=17)
    rig.claw(a, bar)
    found = about(a, LOAD, "level_chain")
    assert "when that runs into something at 17 A" in found.message
    from frccad.calc.motors import MotorCurve

    torque = MotorCurve.from_catalog(rig.NEO).torque_at(0, 17) * 25 * 3 * 1000
    corner = math.hypot(180, 100)  # the claw turns level while the arm swings, so some pose lines them up
    radius = 48 * 0.25 * 25.4 / (2 * math.pi)
    assert found.data["pull_n"] == pytest.approx(torque / 560 * corner / radius, rel=0.02)


def test_a_chain_that_nothing_loads_is_not_passed() -> None:
    a, hold = rig.post()
    first, second = (a.add(rig.sprocket(rig.BOLTED), n) for n in ("one", "two"))
    a.mount(first["mount"], hold["top"].shifted(y=-100), gap=20)
    a.mount(second["mount"], hold["top"].shifted(y=-100 + 40 * 6.35), gap=20)
    chain_around(a, links=2 * 40 + 48, on=[first, second])
    found = about(a, LOAD, "chain")
    assert found.severity is UNRESOLVED
    assert "nothing says what pulls on chain" in found.message


def test_a_motor_without_a_limit_leaves_its_chain_unjudged() -> None:
    found = about(rig.arm(amps=None)[0], LOAD, "drive_chain")
    assert found.severity is UNRESOLVED
    assert "drive_box/motor has no current limit" in found.message


def test_every_current_limit_is_named_in_one_place() -> None:
    a, _ = rig.arm(amps=17)
    (named,) = look(a, "power.limits-to-set")
    assert named.data["limits_a"] == {"drive_box/motor": 17}
    assert "17 A on drive_box/motor" in named.message


def test_a_mirrored_motor_needs_its_limit_too() -> None:
    """The motor on the other side of the robot is the mirror image of the first."""
    robot, motor = Assembly("robot"), Motor(component_id="rev.neo-v1-1", current_limit_a=17)
    robot.add(motor, "left", at=Frame.at())
    robot.add(Mirrored(base=motor), "right", at=Frame.at(y=-300))
    (named,) = look(robot, "power.limits-to-set")
    assert named.data["limits_a"] == {"left": 17, "right": 17}


# Adjusters --------------------------------------------------------------------------------------------------


@pytest.mark.parametrize(("pitches", "warned"), [(70, False), (74, True)])
def test_a_chain_longer_than_18_in_needs_a_way_to_tighten_it(pitches, warned) -> None:
    """Equal sprockets, so the straight run is the distance between them: 17.5 in and 18.5 in."""
    a, hold = rig.post()
    one, two = (a.add(rig.sprocket(rig.BOLTED), n) for n in ("one", "two"))
    a.mount(one["mount"], hold["top"].shifted(y=-300), gap=20)
    a.mount(two["mount"], hold["top"].shifted(y=-300 + pitches * 6.35), gap=20)
    chain_around(a, links=2 * pitches + 48, on=[one, two])
    found = look(a, ADJUSTER)
    assert [f.severity for f in found] == ([WARNING] if warned else [])
    assert not warned or "18.5 in from wheel to wheel, and nothing drawn tightens it" in found[0].message


def test_a_turnbuckle_answers_for_a_long_chain() -> None:
    a = load_design("demo_elevator", {}).assembly
    assert look(a, ADJUSTER) == []
    for node in (a.nodes["elevator_fixed"].item, a.nodes["elevator_stage"].item):
        assert isinstance(node, Assembly)
    a.joins = [j for j in a.joins if "turnbuckle" not in f"{j.moving}{j.fixed}"]
    assert len(look(a, ADJUSTER)) == 2


def test_a_level_chain_is_eased_at_both_ends() -> None:
    """One end is bolted to the frame and the other to the claw: neither is on a motor's side."""
    a, bar = rig.arm(amps=64)
    rig.claw(a, bar)
    fix = about(a, LOAD, "level_chain").fix
    assert "larger sprockets at both ends, in the same ratio to each other, or #35 chain" in fix
    assert "motor's side" not in fix
    assert "a larger sprocket on the motor's side" in about(a, LOAD, "drive_chain").fix


def test_a_level_chain_behind_a_motor_without_a_limit_is_not_passed() -> None:
    a, bar = rig.arm(amps=None)
    rig.claw(a, bar)
    found = about(a, LOAD, "level_chain")
    assert found.severity is UNRESOLVED
    assert "drive_box/motor has no current limit" in found.message


# Teeth -----------------------------------------------------------------------------------------------------

TEETH = "power.chain-teeth"


def test_a_level_chain_whose_links_do_not_reach_the_teeth_is_found() -> None:
    """The rig's claw is 560 mm from its arm's axis: 88.19 links, so 48 teeth stand 1.42 degrees off."""
    (found,) = look(level(), TEETH)
    assert found.severity is ERROR
    assert found.measured == pytest.approx((560 / 6.35 - 88) * 360 / 48, abs=1e-3)
    assert "turns and all that is bolted to it has to stand 1.42 degrees off" in found.message
    assert "move one of the two axes by 1.20 mm" in found.fix


def test_a_level_chain_of_whole_links_is_not_complained_about(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(rig, "LAST", rig.FIRST + 88 * 6.35)
    assert look(level(), TEETH) == []
    monkeypatch.setattr(rig, "LAST", rig.FIRST + 88.05 * 6.35)  # 0.4 degrees: no better by hand
    assert look(level(), TEETH) == []


def test_where_the_teeth_are_is_asked_for_when_nobody_measured_it(monkeypatch: pytest.MonkeyPatch) -> None:
    """Only REV's #25 sprockets were measured."""
    monkeypatch.setattr("frccad.checks.chains.roller_seat", lambda wheel: None if wheel.count == 64 else 0.0)
    (found,) = look(level(teeth=(BIG, rig.BOLTED), ratio=-4 / 3), TEETH)
    assert found.severity is UNRESOLVED
    assert "nothing says where their teeth are" in found.message


def test_a_chain_from_a_motor_turns_until_it_fits() -> None:
    a, _ = rig.arm()
    assert validate(a, only=[TEETH]).results[0].outcome == "not_applicable"
