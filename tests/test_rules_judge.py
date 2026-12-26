"""One design judged by different seasons, and one planted fault for each thing the rules measure."""

from __future__ import annotations

import math

import pytest
from test_rules_robots import Block, Pin, StandIn, build, circuits, provisional, put

from frccad.checks.findings import Severity
from frccad.checks.suite import validate
from frccad.core.assembly import Joint
from frccad.core.frames import Frame
from frccad.rules import Circuit, Outcome, judge, judge_rule, load_season, view_of
from frccad.units import inch, lb

FAIL, PASS, WARN, PARTLY = Outcome.FAIL, Outcome.PASS, Outcome.WARN, Outcome.PARTLY
UNRESOLVED, PERSON = Outcome.UNRESOLVED, Outcome.PERSON


def one(robot, season, rule, **more):
    """The result of a single rule."""
    return judge_rule(view_of(robot, season, **more), rule)


def errors(result):
    return [f for f in result.findings if f.severity is Severity.ERROR]


# Room for building errors ------------------------------------------------------------------------------


@pytest.mark.parametrize(("height", "warned"), [(29.85, True), (29.7, False)])
def test_a_height_that_hand_work_could_push_past_the_limit_is_a_warning(height, warned):
    """Four holes marked by hand and two saw cuts can add 0.19 in, and the 2026 limit is 30 in."""
    result = one(build(height=height), 2026, "R104")
    close = [f.message for f in result.findings if "may fail inspection" in f.message]
    assert (result.outcome is WARN) is warned
    assert len(close) == warned
    assert not warned or "0.15 in to spare. Holes and cuts made by hand can add 0.19 in" in close[0]


@pytest.mark.parametrize(("arm", "warned"), [(16.9, True), (16.7, False)])
def test_an_extension_that_hand_work_could_push_past_the_limit_is_a_warning(arm, warned):
    """The arm turns 5 in behind the front of the frame, so it reaches ``arm - 5`` of the 12 in."""
    result = one(build(arm=arm), 2026, "R105")
    assert (result.outcome is WARN) is warned


def test_a_place_that_an_arm_has_to_pass_counts_too():
    """It passes 11.9 in out on its way from 60 to 120 degrees, and both of those are 10 in or less."""
    robot = build(arm=16.9)
    joint = next(j.joint for j in robot.joins if j.joint)
    object.__setattr__(joint, "upper", 120)
    robot.configure("extended", arm=60)
    robot.configure("low", arm=120)
    (close,) = [f for f in one(robot, 2026, "R105").findings if "may fail inspection" in f.message]
    assert "It has to pass here between 'extended' and 'low'" in close.message


# The same design, two seasons -------------------------------------------------------------------------


def test_a_2025_robot_breaks_the_2026_limits_for_the_right_reasons():
    """30 x 28 in frame, 36 in tall, an arm that reaches 15 in out and 41 in up, and NEO 2.0 motors.

    2025: perimeter 116 of 120 in, 36 of 42 in tall, 15 of 18 in out, no height limit after the start.
    2026: 110 in, 30 in tall at any time, 12 in out. NEO 2.0 joined the motor list in 2026.
    """
    robot = build(length=30, width=28, height=36, arm=20, drive_motor="rev.neo-2-0")
    old, new = (judge(robot, y, circuits=circuits(robot)) for y in (2025, 2026))

    assert old.outcome("R104") is PASS
    assert new.outcome("R104") is FAIL
    size, tall = errors(new.rule("R104"))
    assert "116.00 in" in size.message
    assert "110.00 in" in size.message
    assert "6.00 in too much" in size.message
    assert tall.measured == pytest.approx(inch(36))
    assert tall.limit == pytest.approx(inch(30))

    assert old.outcome("R105") is PASS
    (far,) = errors(new.rule("R105"))
    assert far.measured == pytest.approx(inch(15), abs=0.1)
    assert far.parts == ("arm",)
    assert new.outcome("R107") is FAIL

    assert old.outcome("R501") is FAIL
    assert "REV-21-1653" in errors(old.rule("R501"))[0].message
    assert new.outcome("R501") is PARTLY


def test_a_rule_may_exist_in_one_season_only():
    old, new = load_season(2025), load_season(2026)
    assert "R107" in new.rules
    assert "R107" not in old.rules
    with pytest.raises(KeyError, match="the 2025 package has no rule R107"):
        judge(build(), 2025).outcome("R107")


def test_reaching_over_two_sides_at_once_is_judged_only_where_a_rule_says_so():
    robot = build(back_arm=15)
    robot.configure("both", arm=90, back_arm=90)
    assert one(robot, 2025, "R105").outcome is PASS
    (both,) = errors(one(robot, 2026, "R106"))
    assert "over 2 sides at once" in both.message
    assert "the front (arm)" in both.message
    assert "the back (back_arm)" in both.message
    # Without that pose the joints still allow it, so the design relies on software.
    apart = build(back_arm=15)
    result = one(apart, 2026, "R106")
    assert result.outcome is WARN
    assert "at the same time" in result.first(Severity.WARNING).message


def test_an_intake_gap_is_legal_in_2026_and_not_in_2025():
    robot = build(front_gap=12)  # leaves 7 in of bumper beside each front corner
    (gap,) = errors(one(robot, 2025, "R401"))
    assert gap.measured == pytest.approx(inch(12))
    assert "front side" in gap.message
    assert one(robot, 2026, "R401").outcome is PASS


def test_a_season_without_a_manual_is_never_reported_as_legal():
    season = provisional()
    report = judge(
        build(), season, circuits=circuits(build()), confirmed=dict.fromkeys(season.rules, "Ana, 2027-01-02")
    )
    text = report.text()
    assert not report.ok
    assert "PROVISIONAL" in text.splitlines()[0]
    words = " ".join(text.split())
    assert "cannot show that a robot is legal in 2027" in words
    # A subject with no announcement and no estimate must not look as if it had been judged.
    assert "nothing here judges these 2 subjects" in words
    assert "main breaker, power distribution device and main wires (2026 R609)" in words
    for line in text.splitlines():
        if line.startswith("  EST-"):
            assert "PLANNING ESTIMATE, NOT A RULE" in line
        if line.startswith("  2027-P"):
            assert "announced, not final" in line
    assert report.outcome("EST-R104") is Outcome.PLANNED


def test_breaking_an_estimate_is_a_warning_and_breaking_an_announcement_is_not():
    robot = build(length=32, width=28, drive_motors=19)  # perimeter 120 in
    size = one(robot, provisional(), "EST-R104")
    assert size.outcome is WARN
    assert "PLANNING ESTIMATE, NOT A RULE" in size.first(Severity.WARNING).message
    motors = one(robot, provisional(), "2027-P01")
    assert motors.outcome is FAIL
    assert "announced, not final" in motors.first(Severity.ERROR).message
    assert one(robot, 2026, "R501").outcome is PARTLY  # 2026 set no limit on the number


def test_an_unknown_limit_is_unresolved_and_a_missing_limit_is_not():
    robot = build()
    unknown = one(robot, provisional(), "EST-R107")
    assert unknown.outcome is UNRESOLVED
    assert "28.00 in, and the limit is not known" in unknown.findings[0].message
    free = one(robot, 2025, "R105")
    assert free.outcome is PASS
    assert any("this season sets no limit" in f.message for f in free.findings)


# People -----------------------------------------------------------------------------------------------


def test_a_manual_rule_never_passes_by_itself():
    report = judge(build(), 2026)
    assert report.outcome("R202") is PERSON
    assert "a person must check this" in report.rule("R202").person.message
    assert not report.ok
    for rule in report.season.rules.values():
        if rule.how == "manual":
            assert report.outcome(rule.id) is PERSON


def test_a_person_settles_what_the_program_cannot_but_never_a_failure():
    robot = build(height=36)
    note = "Ana, 2026-02-14: all edges filed"
    report = judge(
        robot, 2026, confirmed={"R202": note, "R301": "Ben: battery was 90 USD", "R104": "Ana: fine"}
    )
    assert report.outcome("R202") is Outcome.CONFIRMED
    assert note in report.text()
    assert report.outcome("R301") is Outcome.CONFIRMED
    assert report.outcome("R104") is FAIL
    with pytest.raises(KeyError, match="no rule R999"):
        judge(robot, 2026, confirmed={"R999": "Ana"})


def test_a_note_does_not_outlive_a_team_update_that_changed_the_rule():
    """In 2026, Team Update 11 of 2026-02-17 changed R402."""
    robot = build()
    for note, settled in (
        ("Ana, 2026-02-14: foam and cloth checked", False),
        ("Ana, 2026-02-18: foam and cloth checked", True),
        ("Ana: foam and cloth checked", False),
        ("Ana, 14 Feb: foam and cloth checked", False),
        ("Ana, 2026-02-31: foam and cloth checked", False),
    ):
        result = judge(robot, 2026, confirmed={"R402": note}).rule("R402")
        assert (result.outcome is Outcome.CONFIRMED) is settled, note
        if not settled:
            assert result.outcome is UNRESOLVED
            assert "TU11" in result.first(Severity.UNRESOLVED).message
            assert result.person  # the check is still to be done
    # No update touched R202, so its note needs no date.
    assert judge(robot, 2026, confirmed={"R202": "Ana"}).outcome("R202") is Outcome.CONFIRMED


# Size and reach ---------------------------------------------------------------------------------------


def test_a_part_outside_the_frame_at_the_start():
    robot = build()
    put(robot, "hook", (2, 2, 1), (14.5, 5, 12))  # 1.5 in out, above the bumpers
    result = one(robot, 2026, "R102")
    assert errors(result)[0].parts == ("hook",)
    assert errors(result)[0].measured == pytest.approx(inch(1.5))
    put(robot, "label", (0.2, 2, 1), (14, -5, 12))  # 0.1 in out
    assert one(robot, 2026, "R102").first(Severity.WARNING).parts == ("label",)


def test_an_arm_that_swings_out_diagonally_reaches_past_the_corner():
    robot = build(arm=0)
    pin = robot.add(Pin(), "pin", at=Frame.at(inch(10), inch(9), inch(8)).turned(45))
    arm = robot.add(Block(size=(1, 1, 12)), "arm")
    robot.on_shaft(arm["pivot"], pin["axis"], joint=Joint("arm", "revolute", 0, 90))
    robot.configure("starting", arm=0)
    robot.configure("extended", arm=90)
    assert "past a corner" in errors(one(robot, 2026, "R106"))[0].message
    assert one(robot, 2026, "R105").outcome is PASS  # it is only about 6 in out


def test_joint_limits_that_go_too_far_are_a_warning_when_poses_are_named():
    """The arm reaches 14 in when level, and the named pose stops at 45 degrees, 8.4 in out."""
    robot = build(arm=19)
    robot.configure("extended", arm=45)
    result = one(robot, 2026, "R105")
    assert result.outcome is WARN
    assert "only software prevents it" in result.first(Severity.WARNING).message
    del robot.configurations["extended"]
    assert one(robot, 2026, "R105").outcome is FAIL  # nothing says that the robot would stop earlier


def swinging(*named: float, limits: tuple[float, float] = (0, 130), sliding: bool = False):
    """An arm on a pin 20 in up and 5 in behind the front. Level (90) it is 13 in out, at 45 it is 7.7."""
    robot = build(arm=0)
    base = robot.add(Pin(), "pin", at=Frame.at(inch(9), 0, inch(20)))
    if sliding:  # the arm hangs on a second pin, which slides along the first
        tube = robot.add(Block(size=(1, 1, 1)), "slide")
        robot.on_shaft(tube["pivot"], base["axis"], joint=Joint("slide", "prismatic", 0, 200))
        base = tube
    arm = robot.add(Block(size=(1, 1, 18)), "arm")
    way = "pivot" if sliding else "axis"
    robot.on_shaft(arm["pivot"], base[way], joint=Joint("arm", "revolute", *limits))
    for name, angle in zip(("starting", "low", "high"), named, strict=False):
        robot.configure(name, arm=angle)
    return robot


def test_a_place_that_the_arm_must_pass_between_two_named_poses_is_an_error():
    """Both poses are inside the limit of 12 in. Level, between them, the arm is 13 in out."""
    result = one(swinging(45, 120), 2026, "R105")
    [found] = errors(result)
    assert result.outcome is FAIL
    assert found.measured == pytest.approx(inch(13), abs=1)
    assert found.pose["arm"] == pytest.approx(90, abs=3)
    assert "It has to pass here between 'starting' and 'low'" in found.message
    assert "Software cannot" in found.fix


@pytest.mark.parametrize("limits", [(-200, 200), (0, 400), (-1000, 130)])
def test_a_joint_with_more_than_a_turn_of_travel_still_has_ends(limits):
    """It cannot go round, so it passes the bad place, and the angle named is one that it can have."""
    [found] = errors(one(swinging(45, 120, limits=limits), 2026, "R105"))
    assert "It has to pass here between 'starting' and 'low'" in found.message
    result = one(swinging(45, 60, limits=limits), 2026, "R105")
    warned = result.first(Severity.WARNING)
    assert "only software prevents it" in warned.message
    assert limits[0] <= warned.pose["arm"] <= limits[1]


@pytest.mark.parametrize(
    "robot",
    [
        lambda: swinging(45, 60),  # no named pose is beyond the bad place
        lambda: swinging(45, 45),  # it never moves
        lambda: swinging(45, 120, limits=(-180, 180)),  # it can turn the other way round
        lambda: swinging(45, 120, sliding=True),  # a second joint moves it as well
    ],
    ids=["short of it", "one pose", "full circle", "two joints"],
)
def test_a_place_that_the_arm_need_not_pass_stays_a_warning(robot):
    result = one(robot(), 2026, "R105")
    assert result.outcome is WARN
    assert "only software prevents it" in result.first(Severity.WARNING).message


def test_an_arm_that_dips_into_the_floor_between_two_named_poses_is_an_error():
    robot = build(arm=0)
    pin = robot.add(Pin(), "pin", at=Frame.at(inch(12), 0, inch(8)))
    arm = robot.add(Block(size=(1, 1, 11)), "arm")
    robot.on_shaft(arm["pivot"], pin["axis"], joint=Joint("arm", "revolute", 0, 300))
    robot.configure("starting", arm=0)
    robot.configure("out", arm=110)
    assert one(robot, 2026, "R108").outcome is WARN
    robot.configure("back", arm=250)
    [found] = errors(one(robot, 2026, "R108"))
    assert "between 'out' and 'back'" in found.message


def test_an_arm_that_can_dig_into_the_floor():
    robot = build(arm=0)
    pin = robot.add(Pin(), "pin", at=Frame.at(inch(12), 0, inch(8)))
    arm = robot.add(Block(size=(1, 1, 11)), "arm")
    robot.on_shaft(arm["pivot"], pin["axis"], joint=Joint("arm", "revolute", 0, 170))
    robot.configure("extended", arm=100)
    result = one(robot, 2026, "R108")
    assert result.outcome is WARN
    assert "below the floor" in result.first(Severity.WARNING).message
    robot.configure("scoop", arm=160)
    assert one(robot, 2026, "R108").outcome is FAIL


def test_a_robot_with_joints_must_name_its_starting_pose():
    robot = build()
    del robot.configurations["starting"]
    result = one(robot, 2026, "R104")
    assert result.outcome is UNRESOLVED
    assert "configure('starting'" in result.first(Severity.UNRESOLVED).fix


# Weight -----------------------------------------------------------------------------------------------


def test_weight_leaves_out_exactly_what_the_rule_leaves_out():
    """Frame 4 rails x 4 lb, 4 wheels x 1 lb, mast 10 lb, arm 3 lb, pin 0.01 kg, and catalog parts."""
    from frccad.catalog.registry import component

    robot = build()
    made = lb(4 * 4 + 4 + 10 + 3) + 0.01
    bought = component("rev.pdh").get("mass") + 4 * sum(
        component(c).get("mass") for c in ("rev.neo-v1-1", "rev.spark-max")
    )
    bumpers = lb(8)  # 4 backings and 4 foams of 1 lb
    assert one(robot, 2026, "R103").findings[0].measured == pytest.approx(made + bought)
    assert one(robot, 2026, "R408").findings[0].measured == pytest.approx(made + bought + bumpers)
    put(robot, "ballast", (1, 1, 1), (0, 0, 5), pounds=80)
    assert one(robot, 2026, "R103").outcome is FAIL
    assert one(robot, 2026, "I103").outcome is PARTLY  # 150 lb for everything inspected together


def test_an_unknown_mass_is_unresolved_unless_the_rest_is_already_too_heavy():
    robot = build()
    put(robot, "mystery", (1, 1, 1), (0, 0, 5), pounds=None)
    result = one(robot, 2026, "R103")
    assert result.outcome is UNRESOLVED
    assert result.first(Severity.UNRESOLVED).parts == ("mystery",)
    put(robot, "anvil", (1, 1, 1), (0, 2, 5), pounds=100)
    assert one(robot, 2026, "R103").outcome is FAIL


def test_a_missing_mass_is_reported_once_and_still_leaves_every_weight_rule_open():
    robot = build()
    put(robot, "mystery", (1, 1, 1), (0, 0, 5), pounds=None)
    season = load_season(2026)
    whole = validate(robot, season=season, only=["robot.mass", "rules.weight"])
    [told] = [f for f in whole.findings(Severity.UNRESOLVED) if "mystery" in f.parts]
    assert told.check == "robot.mass"
    alone = validate(robot, season=season, only=["rules.weight"]).findings(Severity.UNRESOLVED)
    named = [f.data["rule"] for f in alone if f.parts == ("mystery",)]
    assert sorted(named) == ["I103", "R103", "R408"]
    for rule in named:
        assert one(robot, season, rule).outcome in (UNRESOLVED, PARTLY)
    assert all("only the" in f.message for f in whole.findings(Severity.INFO) if f.check == "rules.weight")


# Motors and wiring ------------------------------------------------------------------------------------


def test_five_drive_motors_are_too_many_and_untagged_ones_are_a_question():
    assert one(build(drive_motors=5), 2026, "R502").outcome is FAIL
    robot = build(drive_motors=0)
    robot.add(StandIn(component_id="rev.neo-v1-1"), "motor", at=Frame.at(0, 0, inch(6)))
    assert one(robot, 2026, "R502").outcome is UNRESOLVED


def test_wiring_rules_are_unresolved_until_somebody_describes_the_wiring():
    robot = build()
    for rule in ("R504", "R505", "R621", "R622", "R610"):
        result = one(robot, 2026, rule)
        assert result.outcome is UNRESOLVED, rule
        assert "circuits=[Circuit(" in result.first(Severity.UNRESOLVED).fix


@pytest.mark.parametrize(
    ("rule", "circuit", "says"),
    [
        ("R622", {"breaker_a": 40, "wire_awg": 14}, "needs 12 AWG"),
        ("R621", {"breaker_a": 60, "wire_awg": 6}, "maximum is 40 A"),
        ("R505", {"feeds": {"spark_1": ["drive_motor_1", "drive_motor_2"]}}, "drives 2 motors"),
        ("R621", {"feeds": {"spark_1": ["drive_motor_1"], "spark_2": ["drive_motor_2"]}}, "feeds 2 devices"),
        ("R504", {"feeds": {"pdh": ["drive_motor_1"]}}, "not an approved controller"),
    ],
)
def test_wiring_faults(rule, circuit, says):
    robot = build()
    bad = Circuit(**{"breaker_a": 40, "wire_awg": 12, "feeds": {"spark_1": ["drive_motor_1"]}, **circuit})
    found = errors(one(robot, 2026, rule, circuits=[bad]))
    assert len(found) == 1
    assert says in found[0].message
    assert not errors(one(robot, 2026, rule, circuits=circuits(robot)))


@pytest.mark.parametrize("season", [2025, 2026])
@pytest.mark.parametrize(
    ("amps", "awg", "breaker_ok", "fuse_ok"),
    [
        # Table 8-4: a breaker of up to 5 A needs 22 AWG, 6 to 20 A needs 18.
        # A fuse of up to 1 A needs 26 AWG, 2 A needs 24, 10 A needs 22, 11 to 20 A needs 18.
        (1, 26, False, True),
        (2, 26, False, False),
        (2, 24, False, True),
        (5, 22, True, True),
        (10, 22, False, True),
        (10, 24, False, False),
        (10, 18, True, True),
        (15, 22, False, False),
        (20, 18, True, True),
    ],
)
def test_a_fuse_allows_thinner_wire_than_a_breaker(season, amps, awg, breaker_ok, fuse_ok):
    robot = build(drive_motors=0)
    for fuse, legal in ((False, breaker_ok), (True, fuse_ok)):
        wiring = [Circuit(breaker_a=amps, fuse=fuse, wire_awg=awg, feeds={"mast": []})]
        result = one(robot, season, "R622", circuits=wiring)
        assert result.outcome is (PASS if legal else FAIL)
        if not fuse and fuse_ok and not legal:
            assert "fuse=True" in errors(result)[0].fix


def test_a_fuse_too_large_for_the_table_is_unresolved():
    wiring = [Circuit(breaker_a=30, fuse=True, wire_awg=12, feeds={"mast": []})]
    assert one(build(drive_motors=0), 2026, "R622", circuits=wiring).outcome is UNRESOLVED


@pytest.mark.parametrize(
    ("season", "board", "outcome"),
    [
        # Page 101 of the 2026 manual names six boards, page 100 of 2025 two.
        (2026, "WCP-1903", PARTLY),
        (2026, "RF-4005", PARTLY),
        (2026, "wcp-1380", PARTLY),
        (2026, "XYZ-1", FAIL),
        (2026, None, FAIL),
        (2025, "WCP-1380", PARTLY),
        (2025, "WCP-1903", FAIL),
    ],
)
def test_a_sensor_may_share_a_breaker_only_behind_a_listed_adapter_board(season, board, outcome):
    robot = build(drive_motors=1)
    robot.add(StandIn(component_id="ctre.cancoder"), "encoder", at=Frame.at(0, 0, inch(6)))
    feeds = {"spark_1": ["drive_motor_1"], "encoder": []}
    wiring = [Circuit(breaker_a=40, wire_awg=12, adapter_board=board, feeds=feeds)]
    assert one(robot, season, "R621", circuits=wiring).outcome is outcome


def test_two_motor_controllers_behind_one_adapter_board_are_a_question_for_first():
    """R621 excepts "devices downstream" of a board, and Table 8-3 still allows one controller per breaker."""
    robot = build(drive_motors=2)
    feeds = {"spark_1": ["drive_motor_1"], "spark_2": ["drive_motor_2"]}
    wiring = [Circuit(breaker_a=40, wire_awg=12, adapter_board="WCP-1903", feeds=feeds)]
    assert one(robot, 2026, "R621", circuits=wiring).outcome is UNRESOLVED


def test_a_circuit_that_names_no_real_part_stops_only_the_wiring_rules():
    """One wrong letter in a path once made every rule fail with a KeyError."""
    robot, wiring = build(), [Circuit(feeds={"spark_9": []}, breaker_a=40, wire_awg=12)]
    wires = one(robot, 2026, "R622", circuits=wiring)
    assert wires.outcome is UNRESOLVED
    assert "a circuit names spark_9, which is not in the design" in wires.findings[0].message
    usual = {r.rule.id: r.outcome for r in judge(robot, 2026).results}
    typo = {r.rule.id: r.outcome for r in judge(robot, 2026, circuits=wiring).results}
    assert typo == usual  # without any circuit the same rules cannot be judged


def test_the_wrong_main_controller():
    robot = build()
    robot.add(StandIn(component_id="limelight.systemcore"), "systemcore", at=Frame.at(0, 0, inch(6)))
    assert one(robot, 2026, "R701").outcome is FAIL
    assert one(robot, provisional(), "2027-P02").outcome is PASS


def test_two_batteries():
    robot = build()
    assert one(robot, 2026, "R601").outcome is PARTLY
    robot.add(StandIn(component_id="enersys.np18-12"), "spare", at=Frame.at(0, 0, inch(9)))
    assert "2 batteries" in errors(one(robot, 2026, "R601"))[0].message


# Bumpers ----------------------------------------------------------------------------------------------


def test_no_bumpers_is_unresolved_for_every_bumper_rule():
    report = judge(build(bumpers=False), 2026)
    for rule in ("R401", "R402", "R403", "R404", "R405", "R406", "R408", "R409"):
        assert report.outcome(rule) is UNRESOLVED, rule


@pytest.mark.parametrize(
    ("change", "rule", "outcome", "says"),
    [
        ({"foam_depth": 2.1}, "R402", WARN, "tolerance is for building errors"),  # 2.25, or 2.0 at inspection
        ({"foam_depth": 1.9}, "R402", FAIL, "foam depth"),
        ({"foam_depth": 3.4}, "R403", WARN, "4.15 in"),  # 0.75 + 3.4 = 4.15; 4.0, or 4.25 at inspection
        ({"foam_depth": 3.6}, "R403", FAIL, "4.35 in"),
        ({"foam_depth": 1.7}, "R404", FAIL, "beyond the furthest hard part"),
        ({"foam_bottom": 3.0}, "R405", FAIL, "bottom of the bumper foam"),
        ({"foam_bottom": 2.6}, "R405", WARN, "bottom of the bumper foam"),  # 2.5, or 2.75 at inspection
        (
            {"foam_height": 3.9},
            "R405",
            WARN,
            "top of the bumper foam is 5.65 in",
        ),  # 5.75, or 5.5 at inspection
        ({"foam_height": 4.0}, "R402", FAIL, "foam height"),
        ({"front_gap": 18}, "R401", FAIL, "4.00 in"),  # (26 - 18) / 2 = 4 in beside each corner, 5 needed
        ({"front_gap": 16.3}, "R401", WARN, "4.85 in"),  # 4.75 at inspection
    ],
)
def test_bumper_faults(change, rule, outcome, says):
    result = one(build(**change), 2026, rule)
    assert result.outcome is outcome
    text = " | ".join(f.message for f in result.findings if f.severity in {Severity.ERROR, Severity.WARNING})
    assert says in text


def test_only_one_large_gap():
    robot = build(front_gap=10)
    del robot.nodes["left_padding"]
    found = errors(one(robot, 2026, "R401"))
    assert "10.00 in of the front side" in found[0].message
    assert "apart from 1 larger one" in found[0].message


def test_a_bolt_head_through_the_backing_is_a_hard_part():
    """A bracket from 0 to 1.6 in out: past 1.25 in, past 1.5 in at inspection, and foam "
    "only 1.65 in beyond."""
    robot = build()
    put(robot, "bracket", (1.6, 1, 1), (14.8, 3, 4), tags={"bumper"})
    result = one(robot, 2026, "R404")
    assert [round(f.measured / 25.4, 2) for f in errors(result)] == [1.6, 1.65]


def test_an_empty_corner():
    """Foam that stops at the backing leaves a square hole at each corner."""
    robot = build()
    for side in ("left", "right"):
        del robot.nodes[f"{side}_padding"]
        y = (13 + 0.75 + 1.25) * (1 if side == "left" else -1)
        put(robot, f"{side}_padding", (28, 2.5, 4.75), (0, y, 1.75), tags={"bumper_padding"})
    for end in ("front", "back"):
        del robot.nodes[f"{end}_padding_0"]
        x = (14 + 0.75 + 1.25) * (1 if end == "front" else -1)
        put(robot, f"{end}_padding_0", (2.5, 26, 4.75), (x, 0, 1.75), tags={"bumper_padding"})
    result = one(robot, 2026, "R406")
    assert len(errors(result)) == 4
    assert one(robot, 2026, "R401").outcome is PASS  # the perimeter itself is covered


def test_a_motor_inside_a_bumper():
    robot = build()
    at = Frame.at(inch(15), 0, inch(4))
    robot.add(StandIn(component_id="rev.touch-sensor"), "bump_switch", at=at, tags={"bumper"})
    assert one(robot, 2025, "R409").outcome is PASS
    assert "electrical part" in errors(one(robot, 2026, "R409"))[0].message


def test_an_octagon_frame_with_bumpers():
    """Regular octagon, 28 in across flats. Its perimeter is 8 x 28 x tan(22.5 deg) = 92.79 in."""

    from frccad.core.assembly import Assembly

    robot = Assembly("octagon")
    edge = 28 * math.tan(math.radians(22.5))
    for i in range(8):
        turn = 45 * i
        name = f"side_{i}"

        def add(size, out, z, tags, label, turn=turn, name=name):
            at = Frame.identity().turned(turn).shifted(x=inch(out), z=inch(z))
            robot.add(Block(size=size), f"{name}_{label}", at=at, tags=tags)

        add((1, edge, 2), 13.5, 3, set(), "rail")
        t = 2 * math.tan(math.radians(22.5))
        add((0.75, edge + 0.75 * t, 4.75), 14.375, 1.75, {"bumper_backing"}, "backing")
        add((2.5, edge + 3.25 * t, 4.75), 16.0, 1.75, {"bumper_padding"}, "padding")
    put(robot, "wheel", (4, 4, 4), (0, 0, 0))
    view = view_of(robot, 2026)
    assert view.perimeter.length == pytest.approx(inch(8 * edge), rel=1e-4)
    report = judge(robot, 2026)
    assert {report.outcome(r) for r in ("R401", "R403", "R404", "R405")} == {PASS}
    assert {report.outcome(r) for r in ("R402", "R406")} == {PARTLY}


def test_a_motor_or_controller_left_out_of_the_circuits_stops_a_pass():
    robot = build()
    short = circuits(robot)[:3]  # the fourth motor and its SPARK MAX are on no breaker
    for rule in ("R504", "R505", "R610", "R621", "R622"):
        result = one(robot, 2026, rule, circuits=short)
        assert result.outcome is UNRESOLVED, rule
    missing = one(robot, 2026, "R621", circuits=short).first(Severity.UNRESOLVED)
    assert missing.message == "spark_4: no breaker is given"


def test_a_motor_with_its_controller_inside_drives_itself():
    robot = build(drive_motors=1)
    wiring = [Circuit(breaker_a=40, wire_awg=12, feeds={"drive_motor_1": []})]
    result = one(robot, 2026, "R505", circuits=wiring)
    assert result.outcome is PASS
    # A NEO has no controller inside, so naming it as its own device is an error.
    bad = errors(one(robot, 2026, "R504", circuits=wiring))
    assert "is not an approved controller" in bad[0].message
