"""Performance checks: each one finds a planted fault and leaves a good design alone."""

import math

import pytest

from frccad.calc.flywheel import SpinDuty
from frccad.calc.shafts import PartLoad, ShaftDuty, declare
from frccad.calc.stability import Stance
from frccad.checks import performance  # noqa: F401 - registers the checks
from frccad.checks.context import Context
from frccad.checks.findings import CheckResult, Severity, run_checks
from frccad.core.assembly import Assembly, AssemblyError, Joint
from frccad.core.features import MadePart
from frccad.core.frames import Frame
from frccad.core.part import Mirrored
from frccad.parts.bearings import Bearing
from frccad.parts.planetary import MaxPlanetary
from frccad.parts.rollers import RollerTube, TubeSpacer
from frccad.parts.stock import HexShaft, Plate, RectTube
from frccad.parts.wheels import Wheel, WheelHub
from frccad.units import inch

FR8 = "andymark.fr8zz-hexhd"
ALLOY = "aluminum-6061-t6"


def run(assembly: Assembly, check: str) -> CheckResult:
    (result,) = run_checks(Context(assembly), only=[f"performance.{check}"]).results
    return result


def said(result: CheckResult, severity: Severity) -> str:
    return " | ".join(f.message for f in result.findings if f.severity is severity)


def roller(
    bearings: tuple[float, ...] = (20, 180), wheel_at: float = 94, shaft: MadePart | None = None
) -> Assembly:
    """A 200 mm hex shaft along +Z with a 2 in wheel. The numbers are the middles of the parts."""
    a = Assembly("roller")
    s = a.add(shaft or HexShaft(length=200, material=ALLOY), "shaft", at=Frame.identity())
    part = Bearing(component_id="rev.bearing", part_number="REV-21-1915-PK4")
    for i, middle in enumerate(bearings):
        a.on_shaft(a.add(part, f"bearing_{i}")["bore"], s["axis"], at=middle - part.width / 2)
    wheel = Wheel(component_id="rev.compliant-wheels", part_number="REV-21-2029-PK4")
    a.on_shaft(a.add(wheel, "wheel")["bore"], s["axis"], at=wheel_at - wheel.length / 2)
    return a


def duty(force: float = 40, **more) -> ShaftDuty:
    settings = {
        "shaft": "shaft", "speed_rpm": 1000, "loads": (PartLoad("wheel", force=(force, 0, 0)),),
        "max_deflection_mm": 1.0,
    }  # fmt: skip
    return ShaftDuty(**{**settings, **more})


# Strength ---------------------------------------------------------------------------------------------


def test_a_lightly_loaded_shaft_passes_and_reports_its_margin():
    a = roller(wheel_at=100)
    declare(a, duty())
    r = run(a, "shaft-strength")
    assert r.outcome == "pass"
    assert r.examined == 1
    (note,) = r.findings
    # 40 N in the middle of a 160 mm span: 20 N on each bearing.
    loads = [s["load_n"] for s in note.data["supports"].values()]
    assert loads == pytest.approx([20, 20], abs=0.1)
    # M = 40 x 160 / 4 = 1600 N-mm on S = 0.10417 F^3 = 213.4 mm^3.
    assert note.data["stress_mpa"] == pytest.approx(1600 / 213.4, rel=0.01)


def test_an_overloaded_shaft_is_an_error():
    a = roller()
    declare(a, duty(force=3000))
    assert "MPa" in said(run(a, "shaft-strength"), Severity.ERROR)


def test_a_floppy_shaft_is_an_error_only_against_its_own_limit():
    a = roller()
    declare(a, duty(force=300, max_deflection_mm=0.01))
    assert "bends" in said(run(a, "shaft-strength"), Severity.ERROR)
    b = roller()
    declare(b, duty(force=300))
    assert run(b, "shaft-strength").outcome == "pass"


def test_a_shaft_without_a_bending_limit_is_not_called_stiff_enough():
    """250 N in the middle of 680 mm of 7075 hex: F L^3 / 48 E I = 14.6 mm."""
    a = roller((20, 700), wheel_at=360, shaft=HexShaft(length=720))
    declare(a, duty(force=250, max_deflection_mm=None))
    r = run(a, "shaft-strength")
    assert r.outcome == "unresolved"
    (gap,) = [f for f in r.findings if f.severity is Severity.UNRESOLVED]
    assert "bends 14.60 mm at 360 mm" in gap.message
    assert "max_deflection_mm" in gap.fix
    assert gap.measured == pytest.approx(250 * 680**3 / (48 * 71_705 * 1564.5), rel=1e-3)
    assert "bends 14.60 mm" in said(r, Severity.INFO)


def drilled(at: float, shaft: MadePart | None = None, face: str = "flat0") -> Assembly:
    shaft = shaft or HexShaft(length=200)
    shaft.drill(face, at, 0, inch(0.196), reason="cross bolt")
    return roller(wheel_at=100, shaft=shaft)


def test_a_hole_across_a_shaft_at_its_largest_load_is_an_error():
    """1500 N in the middle of 160 mm gives 281 MPa in the whole hex and 555 MPa beside a #10 hole.

    The sum is in test_calc_beams_shafts. 7075-T6 yields at 482.6 MPa.
    """
    whole = roller(wheel_at=100, shaft=HexShaft(length=200))
    declare(whole, duty(force=1500, max_deflection_mm=2))
    assert run(whole, "shaft-strength").outcome == "pass"
    a = drilled(100)
    declare(a, duty(force=1500, max_deflection_mm=2))
    r = run(a, "shaft-strength")
    (broken,) = [f for f in r.findings if f.severity is Severity.ERROR]
    assert broken.measured == pytest.approx(482.6 / 555, rel=0.005)
    assert "hole is drilled across it" in broken.message
    assert "move the hole" in broken.fix


def test_a_hole_near_the_end_of_a_shaft_is_fine():
    a = drilled(190)  # outside the bearings, where nothing bends
    declare(a, duty(force=1500, max_deflection_mm=2))
    r = run(a, "shaft-strength")
    assert r.outcome == "pass"
    assert "drilled" not in said(r, Severity.INFO)


def test_a_shaft_drilled_right_through_is_an_error():
    a = roller()
    a.nodes["shaft"].item.drill("flat0", 60, 0, 15)
    declare(a, duty())
    assert "leave almost nothing" in said(run(a, "shaft-strength"), Severity.ERROR)


@pytest.mark.parametrize("loads", [(), (PartLoad("wheel"),)])
def test_a_duty_without_loads_leaves_the_strength_unresolved(loads):
    a = roller()
    declare(a, duty(loads=loads, speed_rpm=90_000, bearing_ratings_from=FR8, life_hours=100))
    r = run(a, "shaft-strength")
    assert r.outcome == "unresolved"
    assert "without any load" in said(r, Severity.UNRESOLVED)
    assert "inf" not in " ".join(f.message for f in r.findings)
    assert "faster than" in said(run(a, "bearing-life"), Severity.ERROR)  # the speed is still judged


def test_unknown_alloy_is_unresolved():
    a = roller()
    declare(a, duty(material="mystery metal"))
    r = run(a, "shaft-strength")
    assert r.outcome == "unresolved"
    assert "mystery metal" in said(r, Severity.UNRESOLVED)


@pytest.mark.parametrize(
    ("change", "words"),
    [
        ({"loads": (PartLoad("wheel", torque_nm=3),)}, "add up to"),
        ({"loads": (PartLoad("whell"),)}, "not a part"),
        ({"shaft": "axle"}, "no node 'axle'"),
        ({"shaft": "wheel"}, "no shaft interface"),
        ({"supports": ("plate", "wheel")}, "not joined"),
    ],
)
def test_a_wrong_declaration_is_an_error_that_names_the_mistake(change, words):
    a = roller()
    declare(a, duty(**change))
    assert words in said(run(a, "shaft-strength"), Severity.ERROR)


def test_a_part_beside_the_shaft_cannot_load_it():
    a = roller()
    wheel = Wheel(component_id="rev.compliant-wheels", part_number="REV-21-2029-PK4")
    a.add(wheel, "elsewhere", at=Frame.at(x=100))
    declare(a, duty(loads=(PartLoad("elsewhere", force=(10, 0, 0)),)))
    assert "100 mm to the side" in said(run(a, "shaft-strength"), Severity.ERROR)


def test_a_tube_spacer_is_not_called_a_shaft_without_loads():
    a = roller()
    a.on_shaft(a.add(TubeSpacer(length=20), "spacer")["bore"], a.nodes["shaft"]["axis"], at=120)
    a.add(RollerTube(stock_id="rev.dead-axle-tube", length=100), "tube", at=Frame.at(x=300))
    (found,) = run(a, "shaft-strength").findings
    assert found.parts == ("shaft", "tube")


def test_shafts_without_declared_loads_are_named():
    a = roller()
    a.add(RollerTube(stock_id="rev.dead-axle-tube", length=600), "axle", at=Frame.at(x=100))
    a.add(Mirrored(base=HexShaft(length=100)), "other_hand", at=Frame.at(x=200))
    r = run(a, "shaft-strength")
    assert r.outcome == "not_applicable"
    (note,) = r.findings
    assert note.parts == ("shaft", "axle", "other_hand")


def test_duties_inside_a_turned_subassembly_keep_their_directions():
    """The force is in the roller's own axes, however the roller is turned on the robot."""
    inner = roller()
    declare(inner, duty(force=40))
    robot = Assembly("robot")
    robot.add(inner, "intake", at=Frame.looking((300, 0, 200), "+Y", "+Z"))
    r = run(robot, "shaft-strength")
    assert r.outcome == "pass"
    assert r.findings[0].parts == ("intake/shaft",)
    assert not said(r, Severity.UNRESOLVED)

    pushed = roller()
    declare(pushed, duty(loads=(PartLoad("wheel", force=(0, 0, 50)),)))
    robot = Assembly("robot")
    robot.add(pushed, "intake", at=Frame.looking((300, 0, 200), "+Y", "+Z"))
    assert "50 N along" in said(run(robot, "shaft-strength"), Severity.UNRESOLVED)


# Support ----------------------------------------------------------------------------------------------


@pytest.mark.parametrize(
    ("bearings", "outcome", "words"),
    [
        ((20, 180), "pass", ""),
        ((20,), "fail", "1 bearings"),
        ((20, 100, 180), "warn", "3 bearings"),
        ((20, 45), "warn", "outside the bearings"),
    ],
)
def test_bearing_count_and_overhang(bearings, outcome, words):
    a = roller(bearings, wheel_at=140)
    declare(a, duty())
    r = run(a, "shaft-support")
    assert r.outcome == outcome
    assert words in " ".join(f.message for f in r.findings)


def test_a_gearbox_output_holds_one_end_of_a_shaft():
    a = roller((180,))
    box = a.add(MaxPlanetary(motor="rev.neo-v1-1", stages=(5,)).assembly(), "gearbox")
    a.on_shaft(box["output"], a.nodes["shaft"]["axis"])
    declare(a, duty())
    assert run(a, "shaft-support").outcome == "pass"
    r = run(a, "shaft-strength")
    assert r.outcome == "pass"
    assert "gearbox/base_kit" in r.findings[0].data["supports"]


def test_a_short_overhang_is_fine():
    a = roller((20, 120), wheel_at=150)
    declare(a, duty())
    assert run(a, "shaft-support").outcome == "pass"


def test_supports_can_be_named_for_a_dead_axle():
    a = roller(bearings=())
    for name, at in (("near", 10), ("far", 190)):
        bush = Bearing(component_id="rev.bearing", part_number="REV-21-1915-PK4")
        a.on_shaft(a.add(bush, name)["bore"], a.nodes["shaft"]["axis"], at=at)
    declare(a, duty(speed_rpm=0, supports=("near", "far")))
    assert run(a, "shaft-support").outcome == "pass"
    assert run(a, "bearing-life").findings == ()


# Bearings ---------------------------------------------------------------------------------------------


def test_unpublished_bearing_ratings_are_unresolved_until_a_stand_in_is_named():
    a = roller()
    declare(a, duty())
    r = run(a, "bearing-life")
    assert r.outcome == "unresolved"
    assert len(r.findings) == 1  # both bearings are the same product
    b = roller()
    declare(b, duty(bearing_ratings_from=FR8, life_hours=100))
    assert run(b, "bearing-life").outcome == "pass"


@pytest.mark.parametrize(
    ("change", "words"),
    [
        ({"force": 20_000}, "dented"),
        ({"speed_rpm": 90_000}, "faster than"),
        ({"force": 2_000, "speed_rpm": 6_000, "life_hours": 1e6}, "lasts about"),
    ],
)
def test_overloaded_bearings_are_errors(change, words):
    a = roller()
    declare(a, duty(bearing_ratings_from=FR8, **change))
    assert words in said(run(a, "bearing-life"), Severity.ERROR)


# Speed ------------------------------------------------------------------------------------------------


def with_solid_wheel(speed: float) -> Assembly:
    a = Assembly("shooter")
    s = a.add(HexShaft(length=100, material=ALLOY), "shaft", at=Frame.identity())
    wheel = Wheel(component_id="ttb.solid-urethane-wheels", part_number="TTB-0334")
    a.on_shaft(a.add(wheel, "wheel")["bore"], s["axis"], at=30)
    declare(a, SpinDuty(shaft="shaft", speed_rpm=speed * wheel.max_speed().require("limit")))
    return a


def test_a_wheel_over_its_published_limit_is_an_error():
    assert run(with_solid_wheel(0.5), "wheel-speed").outcome == "pass"
    assert "over the maker's limit" in said(run(with_solid_wheel(1.2), "wheel-speed"), Severity.ERROR)
    assert run(with_solid_wheel(-1.2), "wheel-speed").outcome == "fail"  # direction does not matter


def test_a_flywheel_without_a_limit_is_unresolved_until_it_is_tested():
    def outcome(**more) -> str:
        a = roller()
        declare(a, SpinDuty(shaft="shaft", speed_rpm=4000, **more))
        return run(a, "wheel-speed").outcome

    assert outcome() == "unresolved"
    assert outcome(tested_rpm=3000) == "unresolved"
    assert outcome(tested_rpm=4000) == "pass"
    assert outcome(flywheel=False) == "pass"


def test_wheels_on_hubs_count_but_wheels_past_a_bearing_do_not():
    a = roller()
    s = a.nodes["shaft"]
    big = Wheel(component_id="rev.compliant-wheels", part_number="REV-21-2452")
    hub = a.add(WheelHub(part_number="REV-21-2037-PK2"), "hub")
    a.on_shaft(hub["bore"], s["axis"], at=130)
    a.on_shaft(a.add(big, "hubbed")["bore"], hub["spline"])
    other = a.add(HexShaft(length=100, material=ALLOY), "other_shaft")
    a.on_shaft(other["axis"], a.nodes["bearing_1"]["bore"], at=60)
    far = Wheel(component_id="ttb.solid-urethane-wheels", part_number="TTB-0334")
    a.on_shaft(a.add(far, "far")["bore"], other["axis"], at=20)
    declare(a, SpinDuty(shaft="shaft", speed_rpm=4000))
    r = run(a, "wheel-speed")
    assert r.examined == 2
    assert "hubbed" in said(r, Severity.UNRESOLVED)
    assert "far" not in " ".join(p for f in r.findings for p in f.parts)


def test_a_spinning_shaft_without_wheels_is_unresolved():
    a = Assembly("bare")
    a.add(HexShaft(length=100, material=ALLOY), "shaft", at=Frame.identity())
    declare(a, SpinDuty(shaft="shaft", speed_rpm=4000))
    assert run(a, "wheel-speed").outcome == "unresolved"


# Tipping ----------------------------------------------------------------------------------------------


def tower(grip: float = 1.1, **stance) -> Assembly:
    """A plate on a mast that goes up 900 mm, and a base that is just as heavy."""
    a = Assembly("tower")
    plate = Plate(size=(200, 200), thickness=10, material=ALLOY)
    base = a.add(plate, "base", at=Frame.at(z=40))
    top = Joint("lift", "prismatic", 0, 900)
    a.mount(a.add(plate, "top")["bottom"], base["top"], joint=top)
    a.configure("low", lift=0)
    a.configure("high", lift=900)
    declare(a, Stance.rectangle(length=400, width=400, grip=grip, **stance))
    return a


def test_tipping_depends_on_the_pose():
    r = run(tower(), "tipping")
    warned = [f for f in r.findings if f.severity is Severity.WARNING]
    assert [f.pose for f in warned] == [{"lift": 900}]
    # Centre: base middle 45, top middle 955, so 500 mm up; 200 / 500 = 0.4 g.
    assert warned[0].measured == pytest.approx(0.4, abs=0.001)
    assert run(tower(poses=("low",)), "tipping").outcome == "pass"
    assert run(tower(grip=0.3), "tipping").outcome == "pass"


def test_all_poses_that_tip_are_in_one_finding_with_the_worst_first():
    a = tower()
    for name, up in (("middle", 600), ("higher", 800)):
        a.configure(name, lift=up)
    findings = run(a, "tipping").findings
    (warned,) = [f for f in findings if f.severity is Severity.WARNING]
    assert "at high the robot tips at 0.40 g" in warned.message
    assert warned.data["tips_at_g"] == pytest.approx(
        {"high": 0.4, "higher": 0.444, "middle": 0.571}, abs=0.001
    )
    assert "higher (0.44 g), middle (0.57 g)" in warned.message
    assert "at home" in said(run(a, "tipping"), Severity.INFO)  # the poses that are fine are in the note


def test_a_pose_that_falls_over_is_not_put_with_those_that_only_tip():
    """Three equal plates. One slides 900 mm out, which takes the balance 300 mm out, past the wheels."""
    a = tower()
    rail = a.add(RectTube(length=20), "rail", at=Frame.at(z=60))
    out = a.add(Plate(size=(100, 100), thickness=40, material=ALLOY), "arm")
    a.mount(out["bottom"], rail["end"], joint=Joint("out", "prismatic", 0, 900))
    a.configure("reaching", out=900)
    r = run(a, "tipping")
    assert "falls over at reaching" in said(r, Severity.ERROR)
    assert "at high the robot tips" in said(r, Severity.WARNING)


def test_joints_are_moved_when_no_pose_is_named():
    """The same tower, 0.4 g with its lift up, whether or not anybody named that pose."""
    a = tower()
    a.configurations.clear()
    (warned,) = [f for f in run(a, "tipping").findings if f.severity is Severity.WARNING]
    assert warned.measured == pytest.approx(0.4, abs=0.001)
    assert warned.pose == {"lift": 900}
    assert "at lift=900" in warned.message
    assert "Stance(poses=" in warned.fix


def lifted_arm(lift: float = 900.0, low: float = -80, high: float = 80) -> Assembly:
    """A plate, a crossbar that slides up from it, and an arm that swings 80 degrees each way from level."""
    a = Assembly("arm")
    base = a.add(Plate(size=(200, 200), thickness=10, material=ALLOY), "base", at=Frame.at(z=190))
    bar = RectTube(length=600, width=50, height=20, wall=5, material=ALLOY)
    slide = Joint("lift", "prismatic", 0, lift)
    a.mount(a.add(bar, "crossbar")["bottom"].shifted(x=300), base["top"], joint=slide)
    swing = Joint("pivot", "revolute", low, high, home=high)
    a.mount(a.add(bar, "arm")["right"], a.nodes["crossbar"]["left"].shifted(x=300), joint=swing)
    declare(a, Stance.rectangle(length=500, width=700, grip=1.1))
    return a


def test_the_worst_place_is_found_part_way_round_and_with_two_joints_at_once():
    """Weighed by hand: 400 cm^3 of plate at z = 195, and two bars of 360 cm^3, one reaching 300 mm out."""

    def limit(up: float, swing: float) -> float:
        bar, out, over = 210 + up, 300 * math.cos(swing), 300 * math.sin(swing)
        x = 360 * out / 1120
        z = (400 * 195 + 360 * bar + 360 * (bar + over)) / 1120
        return (250 - x) / z

    angles = [math.radians(t) for t in range(-80, 81)]
    worst = min(limit(900, t) for t in angles)
    assert worst < 0.85 * min(limit(900, angles[0]), limit(900, angles[-1]))  # the ends are not enough
    assert worst < 0.85 * min(limit(0, t) for t in angles)  # nor is the arm alone
    (warned,) = [f for f in run(lifted_arm(), "tipping").findings if f.severity is Severity.WARNING]
    assert warned.measured == pytest.approx(worst, rel=0.02)
    assert warned.pose["lift"] == 900
    assert abs(warned.pose["pivot"]) < 30


def test_the_worst_place_lies_inside_the_limits_of_a_joint_with_more_than_a_turn():
    """The arm is level at 360 and 540 degrees here. The joint cannot be at 0 or 180, which look the same."""
    findings = run(lifted_arm(low=250, high=650), "tipping").findings
    (warned,) = [f for f in findings if f.severity is Severity.WARNING]
    assert min(abs(warned.pose["pivot"] - level) for level in (360, 540)) < 30


def test_a_joint_without_an_end_is_refused_before_anybody_asks_about_tipping():
    with pytest.raises(AssemblyError, match="joint lift: give finite limits"):
        lifted_arm(math.inf)


def test_a_stance_that_lists_poses_is_judged_in_those_only():
    a = lifted_arm()
    a.configure("tucked", lift=0, pivot=80)
    a.duties[:] = [Stance.rectangle(length=500, width=700, grip=0.9, poses=("tucked",))]
    r = run(a, "tipping")
    assert r.outcome == "pass"
    assert r.examined == len(r.findings) == 1


def test_a_robot_that_falls_over_is_an_error():
    a = tower(poses=("low",))
    a.add(Plate(size=(200, 200), thickness=50, material=ALLOY), "arm", at=Frame.at(x=700, z=100))
    assert "falls over at low" in said(run(a, "tipping"), Severity.ERROR)


def test_a_missing_mass_or_pose_is_reported():
    a = tower(poses=("low", "lwo"))
    a.add(Wheel(component_id="wcp.colson-wheels", size="4 in"), "wheel", at=Frame.at(z=50))
    r = run(a, "tipping")
    assert "lwo" in said(r, Severity.ERROR)
    assert "wheel" in said(r, Severity.UNRESOLVED)


def test_a_stance_declared_by_the_drivetrain_covers_the_whole_robot():
    """The drivetrain sits 100 mm up in robot coordinates here, and its own floor is still its z = 0."""
    base = Assembly("drivetrain")
    base.add(Plate(size=(200, 200), thickness=10, material=ALLOY), "pan", at=Frame.at(z=45))
    declare(base, Stance.rectangle(length=400, width=400, grip=1.1))
    robot = Assembly("robot")
    robot.add(base, "drive", at=Frame.at(z=100))
    robot.add(Plate(size=(200, 200), thickness=10, material=ALLOY), "roof", at=Frame.at(z=1045))
    (finding,) = run(robot, "tipping").findings
    assert finding.severity is Severity.WARNING
    assert finding.measured == pytest.approx(200 / 500, abs=0.001)


def test_nothing_declared_means_nothing_judged():
    a = roller()
    for name in ("shaft-support", "bearing-life", "wheel-speed", "tipping"):
        assert run(a, name).outcome == "not_applicable"
