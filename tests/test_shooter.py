"""Shooters: hood geometry, ideal shots, drives, and a ball sent through the finished demonstration."""

import math
from dataclasses import replace
from functools import cache
from typing import Any

import pytest

from frccad.calc.flywheel import Drive
from frccad.calc.motors import MotorCurve
from frccad.checks.interference import Scene, find_overlaps, near_pairs
from frccad.checks.suite import validate
from frccad.core.assembly import Assembly
from frccad.core.frames import Frame
from frccad.design import Design, load_design
from frccad.fab.shop import hole_table
from frccad.generators.rollers import Roller, hang, plan_drive, roller
from frccad.generators.shooter import (
    HoodPath,
    declare_speed,
    edge_at,
    fit_hood,
    forecast,
    geared_power,
    hood_room,
    hood_sheet,
    plan_belt,
    swinging_hood,
    whirl_rpm,
)
from frccad.generators.structure import brace
from frccad.parts.curved_sheet import CurvedSheet
from frccad.parts.stock import Plate
from frccad.parts.wheels import Wheel
from frccad.rules.field import game_piece
from frccad.units import inch, rpm_to_rad_s

BALL = 150.114  # mm: a 5.91 in FUEL
SOLID = "ttb.solid-urethane-wheels"
PATH = HoodPath(wheel_diameter=inch(4), piece_diameter=BALL, squeeze=inch(0.5), launch_deg=60)


def wheel() -> Wheel:
    return Wheel(component_id=SOLID, part_number="TTB-0106")


def brass() -> Wheel:
    return Wheel(component_id="sds.4in-brass-flywheel")


def errors(assembly: Assembly, *only: str) -> list[str]:
    found = validate(assembly, only=only).findings()
    return [f"{f.check}: {f.message}" for f in found if f.severity.value == "error"]


# The hood -------------------------------------------------------------------------------------------------


def test_the_gap_beside_the_wheel_is_the_ball_less_the_squeeze() -> None:
    assert PATH.radius - inch(2) == pytest.approx(BALL - inch(0.5))
    # The ball's middle is as deep in the wheel as in the hood: a quarter of an inch in each.
    x, y = PATH.piece_at(150)
    middle = math.hypot(x, y)
    assert middle - inch(2) == pytest.approx(BALL / 2 - inch(0.25))
    assert PATH.radius - middle == pytest.approx(BALL / 2 - inch(0.25))


def test_a_level_feed_and_a_60_degree_launch_leave_120_degrees_of_hood() -> None:
    assert (PATH.start_deg, PATH.end_deg, PATH.sweep) == (90, 210, 120)
    steep = HoodPath(wheel_diameter=inch(4), piece_diameter=BALL, squeeze=5, launch_deg=70, feed_deg=60)
    assert steep.sweep == 50
    with pytest.raises(ValueError, match="30 to 270"):
        HoodPath(wheel_diameter=inch(4), piece_diameter=BALL, squeeze=5, launch_deg=90, feed_deg=70)
    with pytest.raises(ValueError, match="do not touch the ball"):
        HoodPath(wheel_diameter=inch(4), piece_diameter=BALL, squeeze=0, launch_deg=60)


def test_holes_are_measured_on_the_flat_sheet() -> None:
    sheet = hood_sheet(PATH, width=160)
    sheet.drill("hollow3", 0, 40, 5)
    (row,) = hole_table(sheet)
    # By hand: 60 of lead-in, 10 flat, 40 degrees of bend, 2 x 10 flat, the same bend again, and 10 flat to
    # the row. The bends start 10 mm before and after a row, so they are 10 / tan(20 degrees) = 27.4748 mm
    # tighter than the hood's own radius of 188.214 mm. Half of the 1.5875 mm sheet is outside of that.
    middle = 188.214 - 27.4748 + 0.79375
    assert row.from_end == pytest.approx(60 + 40 + 2 * 0.6981317 * middle, abs=1e-3)


def test_sheet_that_would_crack_when_curved_is_refused() -> None:
    """The maker's limit for cold curving is a radius of 100 thicknesses: 12.5 in for 1/8 in sheet."""
    with pytest.raises(ValueError, match=r"to a 318 mm radius.*thinner sheet"):
        hood_sheet(PATH, width=160, thickness=inch(1 / 8))
    small = HoodPath(wheel_diameter=inch(2), piece_diameter=inch(4), squeeze=5, launch_deg=60)
    with pytest.raises(ValueError, match="bigger wheels"):
        hood_sheet(small, width=160)
    assert hood_sheet(PATH, width=160).radius >= 100 * inch(1 / 16)


def test_the_friction_that_draws_a_ball_in() -> None:
    """The ball first touches the wheel where their middles are one radius of each apart. There the wheel
    pushes back with sin and pulls with friction times cos."""
    down, apart = PATH.radius - BALL / 2, inch(2) + BALL / 2
    back = math.sqrt(apart**2 - down**2)
    assert PATH.friction_to_draw_in == pytest.approx(back / down)
    bigger = HoodPath(wheel_diameter=inch(6), piece_diameter=BALL, squeeze=inch(0.5), launch_deg=60)
    assert bigger.friction_to_draw_in < PATH.friction_to_draw_in


def test_a_flywheel_beside_the_ball_is_out_of_its_reach() -> None:
    """The ball lies against the hood. Beside its middle it is a smaller circle, which just meets the disc."""
    away, ball = PATH.clear_beyond(100), BALL / 2
    circle = math.sqrt(ball**2 - away**2)
    assert PATH.radius - ball - circle == pytest.approx(50)
    assert PATH.clear_beyond(20) == 0  # a plain spacer never meets it


# The shot -------------------------------------------------------------------------------------------------


def shaft(carries: list[Wheel], gap: float = 200.0) -> Roller:
    return roller(gap=gap, carries=carries)


VORTEX = Drive(MotorCurve.from_catalog("rev.neo-vortex"), ratio=1.5, efficiency=1.0, current_limit_a=80)


def test_a_hooded_ball_leaves_at_half_the_speed_of_the_wheels_and_an_opposed_one_at_all_of_it() -> None:
    unit = shaft([brass(), wheel(), brass()])
    hooded = forecast(unit, VORTEX, exit_speed_m_s=7, piece_mass_kg=0.216, path=PATH)
    opposed = forecast(
        unit, VORTEX, exit_speed_m_s=7, piece_mass_kg=0.216, piece_diameter=BALL, wheel_diameter=inch(4)
    )
    after = [math.pi * 0.1016 * f.ideal.rpm_after_shot / 60 for f in (hooded, opposed)]
    assert after == pytest.approx([14, 7])
    assert hooded.pull_needed_n is not None
    assert opposed.pull_needed_n is None
    assert "IDEAL" in hooded.text()
    assert "UNKNOWN: how hard the squeezed ball presses" in hooded.text()


def test_the_wheels_that_grip_the_ball_set_its_speed_and_not_a_bigger_flywheel_beside_them() -> None:
    small = Wheel(component_id="ttb.solid-urethane-wheels", part_number="TTB-0334")
    unit = shaft([brass(), small, small, brass()], gap=280)
    shot: dict[str, Any] = {"exit_speed_m_s": 7, "piece_mass_kg": 0.216}
    with pytest.raises(ValueError, match=r"76\.2 and 100\.33 mm\. Give wheel_diameter"):
        forecast(unit, VORTEX, piece_diameter=BALL, **shot)
    found = forecast(unit, VORTEX, piece_diameter=BALL, wheel_diameter=small.diameter, **shot)
    assert math.pi * small.diameter / 1000 * found.ideal.rpm_after_shot / 60 == pytest.approx(7)
    for wrong in (
        {"piece_diameter": BALL, "wheel_diameter": 90.0},
        {"path": PATH},
    ):  # PATH is for 4 in wheels
        with pytest.raises(ValueError, match=r"none of (90|101\.6) mm"):
            forecast(unit, VORTEX, **wrong, **shot)


def test_spin_up_and_recovery_follow_from_torque_and_inertia() -> None:
    """Below 4286 rpm of the motor the current limit sets the torque: 3.6 x (80 - 3.6) / (211 - 3.6) N-m."""
    unit = shaft([brass(), wheel(), brass()])
    inertia = unit.inertia().require("inertia")
    assert 2.6e-3 < inertia < 3.0e-3  # two brass wheels at 1.17e-3 and a urethane one at 0.32e-3
    shot = forecast(unit, VORTEX, exit_speed_m_s=6, piece_mass_kg=0.216, path=PATH)
    torque = 1.5 * 3.6 * (80 - 3.6) / (211 - 3.6)
    speed, after = rpm_to_rad_s(shot.wheel_rpm), rpm_to_rad_s(shot.ideal.rpm_after_shot)
    assert shot.spin_up_s == pytest.approx(inertia * speed / torque, rel=0.03)
    assert shot.recovery_s == pytest.approx(inertia * (speed - after) / torque, rel=0.03)
    assert shot.stored_j == pytest.approx(inertia * speed**2 / 2)
    assert any("rotor inertia" in u for u in shot.unknown)


def test_a_separate_flywheel_makes_one_ball_cost_less_speed() -> None:
    light, heavy = (
        forecast(shaft(c), VORTEX, exit_speed_m_s=7, piece_mass_kg=0.216, path=PATH)
        for c in ([wheel()], [brass(), wheel(), brass()])
    )
    assert light.speed_lost > 3 * heavy.speed_lost
    assert heavy.spin_up_s > 3 * light.spin_up_s


def test_the_pull_on_the_ball_gives_it_its_energy() -> None:
    """The top of a ball that rolls on the hood moves twice as far as its middle."""
    unit = shaft([brass(), wheel(), brass()])
    shot = forecast(unit, VORTEX, exit_speed_m_s=7, piece_mass_kg=0.216, path=PATH)
    assert shot.pull_needed_n is not None
    way = 2 * math.radians(120) * PATH.piece_radius / 1000
    assert shot.pull_needed_n * way == pytest.approx(shot.ideal.energy_to_piece_j)
    assert shot.ideal.energy_to_piece_j == pytest.approx(0.216 * 7**2 / 2 * 1.4)


def test_a_shot_that_the_drive_cannot_reach_is_refused() -> None:
    with pytest.raises(ValueError, match=r"needs \d+ rpm even with perfect grip.*smaller ratio"):
        forecast(shaft([wheel()]), VORTEX, exit_speed_m_s=15, piece_mass_kg=0.216, path=PATH)


def test_whirl_matches_the_formula_for_one_weight_in_the_middle() -> None:
    """w^2 = 48 E I / (L^3 (M + 17/35 m)) for a mass M in the middle of a uniform shaft of mass m."""
    unit = shaft([brass()], gap=300)
    span = 0.3 - 2 * 7.94e-3 / 2 + 2 * 6.35e-3  # between the middles of the bearings
    stiffness = 48 * 71.7e9 * 0.06014 * 0.0127**4 / span**3
    flats = 0.0127**2 * math.sqrt(3) / 2
    weight = 0.6985 + 17 / 35 * flats * span * 2810
    expected = math.sqrt(stiffness / weight) * 60 / (2 * math.pi)
    assert whirl_rpm(unit).require("whirl") == pytest.approx(expected, rel=0.05)


def test_a_long_shaft_is_warned_about() -> None:
    long = shaft([brass(), wheel(), brass()], gap=500)
    shot = forecast(long, VORTEX, exit_speed_m_s=7, piece_mass_kg=0.216, path=PATH)
    assert any("whirl" in w for w in shot.warnings())
    short = forecast(shaft([wheel()]), VORTEX, exit_speed_m_s=6, piece_mass_kg=0.216, path=PATH)
    assert short.warnings() == []


# Drives and limits ----------------------------------------------------------------------------------------


def test_a_belt_from_a_neo_or_a_vortex() -> None:
    fast = plan_belt(speed_rpm=4000, motor_at=(120, 0))
    assert fast.motor == "rev.neo-vortex"
    assert fast.link.problems == ()
    assert fast.power.top_rpm() == pytest.approx(6784 / fast.link.ratio)
    neo = plan_belt(speed_rpm=4000, motor_at=(120, 0), motors=["rev.neo-v1-1"])
    assert neo.power.top_rpm() == pytest.approx(5676 / neo.link.ratio)
    with pytest.raises(LookupError, match=r"needs 8000.*smaller ratio"):
        plan_belt(speed_rpm=4000, ratio=2, motor_at=(120, 0))
    with pytest.raises(ValueError, match="not from"):
        plan_belt(speed_rpm=4000, motor_at=(120, 0), motors=["rev.neo-550"])


def speed_findings(ratio: float, carries: list[Wheel]) -> list[tuple[str, str]]:
    robot = Assembly("fast")
    node = robot.add(shaft(carries), "wheels", at=Frame.identity())
    power = Drive(MotorCurve.from_catalog("rev.neo-vortex"), ratio=ratio, efficiency=1, current_limit_a=80)
    declare_speed(node, power)
    results = {r.id: r for r in validate(robot, only=["performance.wheel-speed"]).results}
    return [(f.severity.value, f.message) for f in results["performance.wheel-speed"].findings]


def test_wheels_past_the_makers_limit_are_found() -> None:
    """These wheels are good for 10,000 rpm. A Vortex geared up 1 to 0.6 can reach 11,307."""
    assert any(s == "error" and "11307" in m for s, m in speed_findings(0.6, [wheel()]))
    assert not any(s in ("error", "unresolved") for s, _ in speed_findings(1.0, [wheel()]))


def test_a_flywheel_without_a_published_limit_stays_unresolved() -> None:
    found = speed_findings(1.0, [brass(), wheel()])
    assert [s for s, m in found if "sds.4in-brass-flywheel" in m] == ["unresolved"]


# Shooters with a hood that stays still, and with two shafts -------------------------------------------------


def plates(gap: float, outline: tuple[tuple[float, float], ...]) -> Design:
    robot = Assembly("shooter")
    lie = Frame.looking((0, 0, 400), "+Y", "+X")
    for side, y in (("right", -gap / 2 - inch(0.25)), ("left", gap / 2)):
        plate = Plate(
            thickness=inch(0.25), outline=outline, material="polycarbonate", name=f"{side} side", part_id=side
        )
        robot.add(plate, side, at=lie.shifted(z=y))
    return Design(robot)


@pytest.mark.parametrize("geared", [False, True])
def test_a_fixed_hood_with_either_drive_has_no_errors(geared: bool) -> None:
    lane = inch(6.5)
    robot = plates(lane, ((-255, -120), (200, -120), (200, 240), (-255, 240))).assembly
    right, left = robot.nodes["right"], robot.nodes["left"]
    if geared:
        drive = plan_drive(speed_rpm=3000, torque_nm=0.3, ratio=0.6, motor_at=(120, -30), kinds=["belt"],
                           use="flywheel")  # fmt: skip
        power = geared_power(drive)
    else:
        drive = plan_belt(speed_rpm=3000, ratio=1.5, motor_at=(120, 0))
        power = drive.power
    unit = roller(gap=lane, carries=[brass(), wheel(), wheel(), brass()], outboard=drive.width,
                  at=[lane / 2 + z for z in (-57, -19.05, 19.05, 57)])  # fmt: skip
    wheels = robot.add(unit, "wheels")
    hang(robot, wheels, right["top"], left["bottom"])
    drive.install(robot, wheels, left["bottom"])
    if geared:
        declare_speed(wheels, power)
    fit_hood(robot, PATH, right["top"], left["bottom"])
    assert errors(robot) == []
    assert forecast(unit, power, exit_speed_m_s=7, piece_mass_kg=0.216, path=PATH).wheel_rpm < power.top_rpm()


def test_two_shafts_that_grip_the_ball_from_both_sides_have_no_errors() -> None:
    gap, apart = inch(7), BALL - inch(0.5) + inch(4)
    outline = ((-190, -apart / 2 - 60), (100, -apart / 2 - 60), (100, apart / 2 + 60), (-190, apart / 2 + 60))
    robot = plates(gap, outline).assembly
    right, left = robot.nodes["right"], robot.nodes["left"]
    for name, y in (("upper", -apart / 2), ("lower", apart / 2)):
        drive = plan_belt(speed_rpm=2500, ratio=1.5, motor_at=(-120, 0))
        unit = robot.add(roller(gap=gap, carries=[wheel(), wheel()], at=[gap / 2 - 19.05, gap / 2 + 19.05],
                                outboard=drive.width), name)  # fmt: skip
        hang(robot, unit, right["top"].shifted(y=y), left["bottom"])
        drive.install(robot, unit, left["bottom"], name=f"{name}_drive")
    for name, y in (("low_brace", apart / 2 + 40), ("high_brace", -apart / 2 - 40)):
        brace(robot, right["top"].shifted(x=70, y=y), left["bottom"], height=inch(1), name=name)
    assert errors(robot) == []


def test_a_hood_needs_the_right_room() -> None:
    robot = plates(150, ((-150, -150), (150, -150), (150, 300), (-150, 300))).assembly
    with pytest.raises(ValueError, match="hood_room"):
        swinging_hood(robot, PATH, robot.nodes["right"]["top"], robot.nodes["left"]["bottom"],
                      travel_deg=20, stops_at=120)  # fmt: skip


def test_where_the_stops_meet_the_side_plate() -> None:
    square = ((-50.0, -50.0), (50.0, -50.0), (50.0, 50.0), (-50.0, 50.0))
    reach = 60.0
    (x, y), facing = edge_at(((0, -10), (100, -10), (100, 10), (0, 10)), reach, 1)
    assert (y, facing) == (10, pytest.approx(90))
    assert math.hypot(x, y) == pytest.approx(reach)
    (_, y), facing = edge_at(((0, -10), (100, -10), (100, 10), (0, 10)), reach, -1)
    assert (y, facing) == (-10, pytest.approx(-90))
    with pytest.raises(ValueError, match="change stops_at"):
        edge_at(square, 80, 1)


# The demonstration ----------------------------------------------------------------------------------------

LANE, TRAVEL, STEEPEST = inch(6.5), 20.0, 65.0


@cache
def demo() -> Assembly:
    return load_design("demo_shooter", {}).assembly


@pytest.mark.parametrize(
    "settings",
    [{}, {"lane": "8in", "steepest_deg": "60", "travel_deg": "15", "flywheels": "false"}],
)
def test_the_demonstration_has_no_errors(settings) -> None:
    found = load_design("demo_shooter", settings).validate().findings()
    assert [f"{f.check}: {f.message}" for f in found if f.severity.value == "error"] == []
    # Every hole was really judged. A round flange has no edge that this check can find.
    assert not [f for f in found if f.check == "manufacturing.hole-edge" and f.severity.value == "unresolved"]


@pytest.mark.parametrize(("angle", "launch"), [(0.0, 65.0), (TRAVEL, 45.0)])
def test_the_end_of_the_hood_points_where_the_ball_should_go(angle: float, launch: float) -> None:
    robot = demo()
    (sheet,) = [p for p in robot.parts({"hood": angle}) if isinstance(p.part, CurvedSheet)]
    assert isinstance(sheet.part, CurvedSheet)
    x, y, z = (sheet.frame @ sheet.part.at(sheet.part.length)).x_axis
    assert y == pytest.approx(0, abs=1e-9)
    assert math.degrees(math.atan2(z, x)) == pytest.approx(launch)


@pytest.mark.parametrize("angle", [0.0, TRAVEL])
def test_a_ball_goes_in_round_and_out_and_touches_only_wheels_and_hood(angle: float) -> None:
    """It must meet nothing else, not even the brass flywheels or the heads of the hood's screws."""
    robot = demo()
    path = HoodPath(wheel_diameter=inch(4), piece_diameter=BALL, squeeze=inch(0.5), launch_deg=STEEPEST)
    parts = [p for p in robot.parts({"hood": angle}) if p.path != "fuel_going_in"]
    wheels = {"wheels/wheel2", "wheels/wheel3"}

    alone = Assembly("ball")
    alone.add(game_piece(2026, "FUEL"), "ball", at=Frame.identity())
    ball, scene = alone.parts()[0], Scene()

    def touched(x: float, y: float) -> set[str]:
        here = [*parts, replace(ball, frame=Frame.at(x, 0, 350 - y))]
        near = [pair for pair in near_pairs(scene.boxes(here)) if len(parts) in pair]
        return {n for o in find_overlaps(here, scene=scene, pairs=near) for n in (o.a, o.b)} - {"ball"}

    # The ball rolls on the hood, so its middle stays one radius away from it. The wheels dent it.
    rolls = path.radius - BALL / 2
    end, away = math.radians(path.end_deg + angle), math.radians(STEEPEST - angle)
    level = [(float(x), rolls) for x in range(330, 0, -30)]
    turning = [math.radians(a) for a in range(90, round(math.degrees(end)) + 1, 5)]
    out = [(rolls * math.cos(end) + s * math.cos(away), rolls * math.sin(end) - s * math.sin(away))
           for s in range(0, 420, 30)]  # fmt: skip
    way = [*level, *((rolls * math.cos(a), rolls * math.sin(a)) for a in turning), *out]
    hits = [touched(x, y) for x, y in way]
    assert set().union(*hits) == wheels
    assert not hits[0]
    assert not hits[-1]
    assert all(h == wheels for h in hits[len(level) : len(level) + len(turning)])

    # Halfway between wheel and hood it meets both, all the way round: there is nowhere that it falls free.
    for a in range(95 + round(angle), round(math.degrees(end)), 15):
        assert {*wheels, "hood/hood_sheet"} <= touched(*path.piece_at(a))


def test_a_hood_without_its_stop_is_found() -> None:
    robot = load_design("demo_shooter", {}).assembly
    gone = {n for n in robot.nodes if n.startswith("hood_low_stop")}
    assert gone
    robot.joins = [j for j in robot.joins if not {j.moving.node.name, j.fixed.node.name} & gone]
    for n in gone:
        del robot.nodes[n]
    assert any("nothing stops hood at its upper limit" in e for e in errors(robot, "motion.hard-stops"))


def test_the_builder_is_told_to_measure_the_sheet_flat() -> None:
    (sheet,) = {p.part for p in demo().parts() if isinstance(p.part, CurvedSheet)}
    assert any(f"flat, {sheet.length:.1f} mm long" in note.text for note in demo().all_notes())


def test_the_demonstrations_hood_leaves_the_wheels_on_two_bearings() -> None:
    results = {r.id: r for r in validate(demo(), only=["power.shaft-support"]).results}
    assert not [f for f in results["power.shaft-support"].findings if "wheels/shaft" in f.message]
    assert demo().nodes["wheels"].item.gap == pytest.approx(hood_room(LANE))  # type: ignore[union-attr]
