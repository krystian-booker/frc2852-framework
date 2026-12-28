"""Motor curves against published numbers, and motor geometry against REV's drawings and CAD.

Numbers in these tests come from REV's data sheets, from WPILib's formula worked by hand, or from REV's STEP
files, so they do not only repeat what the code computes.
"""

import math
from dataclasses import replace
from functools import partial

import pytest

from frccad.calc.motors import (
    MixedConstantsError,
    MotorCurve,
    OverloadError,
    require_same_constants,
    stall_tests,
    stall_time,
    suggested_current_limit,
    time_to_move,
    time_to_speed,
)
from frccad.catalog.registry import component
from frccad.checks.interference import find_overlaps, intended_contacts
from frccad.core.assembly import Assembly
from frccad.core.frames import Frame
from frccad.core.interfaces import Hole, HolePattern, Shaft, check_fit
from frccad.core.part import Part
from frccad.parts.controllers import SparkMax, controllers_for, how_to_drive
from frccad.parts.motors import Motor, mass_of, motor, vortex_shafts
from frccad.values import MissingDataError

VORTEX, NEO, NEO2, NEO550 = "rev.neo-vortex", "rev.neo-v1-1", "rev.neo-2-0", "rev.neo-550"


# Curves ----------------------------------------------------------------------------------------------------


@pytest.mark.parametrize(
    ("which", "stall_nm", "stall_a", "free_rpm", "corner_40a_rpm"),
    [(VORTEX, 3.6, 211, 6784, 5593), (NEO, 2.6, 105, 5676, 3575), (NEO550, 0.97, 100, 11000, 6694)],
)
def test_curve_passes_through_revs_published_points(which, stall_nm, stall_a, free_rpm, corner_40a_rpm):
    curve = MotorCurve.from_catalog(which)
    assert curve.torque_at(0) == pytest.approx(stall_nm)
    assert curve.current_at(stall_nm) == pytest.approx(stall_a)
    assert curve.torque_at(free_rpm) == pytest.approx(0, abs=1e-9)
    # The speed where a 40 A limit stops mattering, from Ohm's law: free x (stall - 40) / (stall - free amps).
    assert curve.corner_speed_rpm(40) == pytest.approx(corner_40a_rpm, abs=2)


@pytest.mark.parametrize(("which", "wpilib_nm"), [(NEO, 0.990476), (VORTEX, 0.682464), (NEO550, 0.388)])
def test_torque_at_40_amps_is_a_little_below_wpilibs(which, wpilib_nm):
    """WPILib uses torque = Kt x current, so it counts the no-load current as useful torque. This does not."""
    ours = MotorCurve.from_catalog(which).torque_at(0, 40)
    assert 0.92 * wpilib_nm < ours < wpilib_nm


def test_vortex_power_agrees_with_revs_data_sheet():
    curve = MotorCurve.from_catalog(VORTEX)
    assert curve.peak_power() == pytest.approx(640, rel=0.01)
    assert curve.peak_power(40) == pytest.approx(375, rel=0.02)


def test_supply_voltage_and_number_of_motors():
    one = MotorCurve.from_catalog(NEO)
    two = one.changed(count=2)
    assert two.torque_at(1000, 40) == pytest.approx(2 * one.torque_at(1000, 40))
    assert two.current_at(1.0) == pytest.approx(one.current_at(0.5))  # amps in each motor
    low = one.changed(voltage=6)
    assert low.top_speed_rpm == pytest.approx(5676 / 2, rel=0.02)
    assert low.torque_at(0) == pytest.approx(1.3, rel=0.02)
    assert low.torque_at(0, 40) == pytest.approx(
        one.torque_at(0, 40)
    )  # the controller limits amps, not volts


def test_power_in_is_never_less_than_power_out():
    curve = MotorCurve.from_catalog(VORTEX)
    for rpm in range(500, 6500, 500):
        torque = curve.torque_at(rpm, 60)
        volts_times_amps = 12 * curve.battery_current_at(torque, rpm)
        assert volts_times_amps > torque * rpm * 2 * math.pi / 60
        assert 0 < curve.efficiency_at(rpm, 60) < 1


def test_too_much_torque_says_what_to_do():
    curve = MotorCurve.from_catalog(NEO550)
    with pytest.raises(OverloadError):
        curve.speed_at(5)
    with pytest.raises(OverloadError):
        curve.speed_at(0.5, 20)  # possible at stall current, but not at 20 A


def test_constant_sets_do_not_mix():
    design = MotorCurve.from_catalog(VORTEX)
    for name in ("theoretical", "dyno"):
        try:
            other = MotorCurve.from_catalog(VORTEX, constants=name)
        except MissingDataError:
            continue
        with pytest.raises(MixedConstantsError):
            require_same_constants(design, other)


def test_current_limits_come_from_rev():
    assert suggested_current_limit(NEO550) == (20, 40)
    assert suggested_current_limit(NEO) == (40, 60)
    assert stall_time(NEO550, 80).value == pytest.approx(2)  # REV's locked rotor test
    assert not stall_time(VORTEX, 80).known  # never tested, so never claimed
    assert {amps: s.value for amps, s in stall_tests(NEO550).items()} == {40: 27, 60: 5.5, 80: 2}
    assert not stall_time(NEO550, 81).known
    assert stall_tests(VORTEX) == {}


# Moving a load ---------------------------------------------------------------------------------------------


def test_move_time_below_the_corner_speed_is_plain_newton():
    """0.962 N-m x 50 = 48.1 N-m on 1 kg m2, speeding up half the way: t = 2 sqrt(angle / a)."""
    move = time_to_move(
        MotorCurve.from_catalog(NEO),
        inertia_kg_m2=1,
        ratio=50,
        travel_deg=20,
        efficiency=1,
        current_limit_a=40,
    )
    assert move.seconds == pytest.approx(2 * math.sqrt(math.radians(20) / 48.1), rel=0.01)
    assert move.peak_speed_rpm * 50 < 3575
    assert move.notes  # rotor inertia is unknown, and it says so


def test_lifting_takes_longer_than_the_same_move_level():
    curve = MotorCurve.from_catalog(NEO)
    common = {"inertia_kg_m2": 1, "ratio": 50, "travel_deg": 90, "efficiency": 0.8, "current_limit_a": 40}
    assert time_to_move(curve, load_torque_nm=20, **common).seconds > time_to_move(curve, **common).seconds
    with pytest.raises(OverloadError):
        time_to_move(curve, load_torque_nm=50, **common)


def test_lowering_takes_as_long_as_lifting():
    """Lowering is lifting played backwards: the motors brake where they pushed."""
    curve = MotorCurve.from_catalog(NEO)
    common = {"inertia_kg_m2": 1, "ratio": 50, "travel_deg": 90, "efficiency": 0.8, "current_limit_a": 40}
    up, down = (time_to_move(curve, load_torque_nm=load, **common).seconds for load in (20, -20))
    assert down == pytest.approx(up)
    with pytest.raises(OverloadError, match="does not stop"):
        time_to_move(curve, load_torque_nm=-50, **common)


def test_a_load_that_helps_is_held_back_by_the_motor():
    """Past its no-load speed a motor brakes, by as much per rpm as it loses below it."""
    curve = MotorCurve.from_catalog(NEO)
    per_rpm = curve.stall_torque_nm / curve.free_speed_rpm
    settles = curve.top_speed_rpm + 1 / per_rpm
    common = {"inertia_kg_m2": 0.004, "ratio": 1, "efficiency": 1, "load_torque_nm": -1}
    with pytest.raises(OverloadError, match=f"levels off at {settles:.0f} rpm"):
        time_to_speed(curve, speed_rpm=9000, **common)
    target = curve.top_speed_rpm + 0.5 / per_rpm
    speed, elapsed, step = 0.0, 0.0, 1e-4
    while speed < target:
        torque = (
            curve.torque_at(speed) if speed < curve.top_speed_rpm else (curve.top_speed_rpm - speed) * per_rpm
        )
        speed += (torque + 1) / 0.004 * step * 60 / (2 * math.pi)
        elapsed += step
    assert time_to_speed(curve, speed_rpm=target, **common).seconds == pytest.approx(elapsed, rel=0.01)


def test_spin_up_matches_a_step_by_step_sum():
    curve = MotorCurve.from_catalog(VORTEX)
    want = time_to_speed(
        curve, inertia_kg_m2=0.004, ratio=1.5, speed_rpm=3500, efficiency=0.9, current_limit_a=60
    )
    speed, elapsed, step = 0.0, 0.0, 1e-4
    while speed < 3500:
        torque = curve.torque_at(speed * 1.5, 60) * 1.5 * 0.9
        speed += torque / 0.004 * step * 60 / (2 * math.pi)
        elapsed += step
    assert want.seconds == pytest.approx(elapsed, rel=0.01)


# Which controller ------------------------------------------------------------------------------------------


def test_controllers():
    assert how_to_drive(VORTEX, "rev.spark-flex").adapter is None
    assert how_to_drive(VORTEX, "rev.spark-max").adapter == "rev.vortex-solo-adapter"
    assert how_to_drive(NEO, "rev.spark-max").adapter is None
    assert how_to_drive(NEO, "rev.spark-flex").adapter == "rev.flex-dock"
    with pytest.raises(ValueError, match="not a motor controller"):
        how_to_drive(NEO, "rev.maxplanetary-base-kit")
    assert [d.controller for d in controllers_for(VORTEX)] == ["rev.spark-flex", "rev.spark-max"]
    for motor_id, adapter in ((VORTEX, "rev.vortex-solo-adapter"), (NEO, "rev.flex-dock")):
        alone = how_to_drive(motor_id, adapter)  # it only joins a motor to a controller
        assert not alone.ok
        assert "adapter, not a controller" in alone.reason
        assert adapter not in {d.controller for d in controllers_for(motor_id)}
    with pytest.raises(ValueError, match="solo-adapter"):
        motor(VORTEX, controller="rev.spark-max")


# Geometry --------------------------------------------------------------------------------------------------


def pattern(which) -> HolePattern:
    spec = motor(which).interface("mount").spec
    assert isinstance(spec, HolePattern)
    return spec


def polar(points):
    return sorted(
        (round(math.hypot(x, y), 1), round(math.degrees(math.atan2(y, x)) % 360)) for x, y in points
    )


def test_hole_patterns_match_revs_drawings():
    """On a 2 in circle, except the NEO 550. The gaps are real: a full circle of holes would be wrong."""
    assert polar(pattern(NEO).points) == [(25.4, a) for a in (0, 45, 90, 180, 225, 270, 315)]  # wires at 135
    assert polar(pattern(NEO550).points) == [(12.5, a) for a in (0, 90, 180, 270)]
    flex = polar(pattern(VORTEX).points)
    assert len(flex) == 6
    assert (25.4, 90) not in flex
    assert (25.4, 270) not in flex
    assert pattern(VORTEX).hole.depth == pytest.approx(0.25 * 25.4)  # deeper kills the controller


def test_a_plate_must_have_its_gap_where_the_motor_has_it():
    """Seen from the motor's side the plate is mirrored, so its missing hole is at -135, not 135."""
    face = motor(NEO).interface("mount")

    def fits(points) -> bool:
        holes = HolePattern(tuple(points), Hole(5.1, for_fastener="10-32"))
        return check_fit(replace(face, name="plate", spec=holes), face).ok

    points = pattern(NEO).points
    assert fits((x, -y) for x, y in points)
    assert not fits(points)


def test_shafts():
    neo, neo2 = motor(NEO).interface("output").spec, motor(NEO2).interface("output").spec
    assert isinstance(neo, Shaft)
    assert isinstance(neo2, Shaft)
    assert neo.size == pytest.approx(8)
    assert (neo.profile, neo2.profile) == ("keyed", "spline")  # the two are not interchangeable
    assert set(vortex_shafts()) >= {"8mm", "15t", "falcon", "7t"}
    with pytest.raises(ValueError, match="8mm"):
        motor(VORTEX, shaft="nine")
    with pytest.raises(MissingDataError):
        motor(VORTEX, shaft="maxswerve").interface("output")


def test_a_shaft_cut_shorter():
    """REV's drawing: the NEO's shaft ends 35 mm from its face, past a pilot 3.5 mm high or less."""
    whole, cut = motor(NEO), Motor(component_id=NEO, shaft_cut_to=22)
    assert isinstance(whole, Motor)
    shaft = cut.interface("output").spec
    assert isinstance(shaft, Shaft)
    assert shaft.length == 22
    assert (whole.bounds()[1][2], cut.bounds()[1][2]) == pytest.approx((35, 22), abs=0.05)
    assert cut.key != whole.key
    assert "cut to 22 mm" in cut.description
    for wrong in (36, 1, -5, math.nan):
        with pytest.raises(ValueError, match="can be cut to"):
            Motor(component_id=NEO, shaft_cut_to=wrong)


def test_a_bare_vortex_has_nothing_to_bolt_to():
    unit = motor(VORTEX)
    assert isinstance(unit, Assembly)
    bare = unit.nodes["motor"].item
    assert isinstance(bare, Part)
    assert "mount" not in bare.interfaces()
    size = unit.parts()
    assert {p.path for p in size} == {"controller", "motor", "shaft"}
    assert mass_of(unit).value == pytest.approx(0.64, abs=0.03)


def test_no_unplanned_overlap_and_right_size():
    a = Assembly("bench")
    for i, which in enumerate((NEO, NEO2, NEO550, VORTEX)):
        a.add(motor(which), f"m{i}", at=Frame.at(100 * i, 0, 0))
    a.add(SparkMax(), "max", at=Frame.at(0, 120, 0))
    assert find_overlaps(a.parts(), intended=intended_contacts(a)) == []
    neo = motor(NEO)
    assert isinstance(neo, Part)
    low, high = neo.bounds()
    assert low[2] == pytest.approx(-58.25, abs=0.1)  # REV's drawing
    assert high[2] == pytest.approx(35, abs=0.1)


def test_a_limit_is_kept_but_does_not_change_the_shape():
    a, b = motor(NEO, current_limit_a=40), motor(NEO)
    assert isinstance(a, Motor)
    assert isinstance(b, Motor)
    assert a.current_limit_a == 40
    assert a.key == b.key


def test_every_listed_motor_gives_a_mass():
    for which in (NEO, NEO2, NEO550):
        assert mass_of(motor(which)).value == pytest.approx(component(which).get("mass"))


def test_rotor_inertia_matters_more_at_a_high_ratio():
    """It is felt at the load ratio squared times: 1e-4 kg m2 is 0.01 at 10:1 and 1.0 at 100:1."""
    curve = MotorCurve.from_catalog(NEO)

    def slower(ratio: float) -> float:
        move = partial(
            time_to_move, curve, inertia_kg_m2=1, ratio=ratio, travel_deg=5, efficiency=1, current_limit_a=40
        )
        return move(rotor_inertia_kg_m2=1e-4).seconds / move(rotor_inertia_kg_m2=0).seconds

    assert slower(10) == pytest.approx(1.01**0.5, rel=0.002)
    assert slower(100) == pytest.approx(2**0.5, rel=0.03)
