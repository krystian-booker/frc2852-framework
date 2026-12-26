"""Flywheels, elevators, arms and rollers against docs/research/09 section 5 and hand sums."""

import math

import pytest

from frccad.calc.arm import Arm, ArmMass, Assist, stop_force_n
from frccad.calc.elevator import Elevator, Stage, lift, trapezoid_seconds, travel_time
from frccad.calc.flywheel import (
    Drive,
    energy_j,
    inertia_of,
    reflected_inertia,
    ring_inertia,
    rpm_after_energy,
    spin_stress_mpa,
    total_inertia,
)
from frccad.calc.motors import MotorCurve
from frccad.calc.rollers import (
    axis_height,
    bite_angle_deg,
    centre_distance,
    contact_length,
    piece_speed_m_s,
    piece_spin_rpm,
    rollers_touching,
    rpm_for_surface_speed,
    squeeze,
    surface_speed_m_s,
    theoretical_shot,
)
from frccad.calc.springs import ConstantForceSpring, ExtensionSpring
from frccad.parts.stock import HexShaft
from frccad.units import inch, rpm_to_rad_s
from frccad.values import Sourced, Status

G = 9.80665


def neo(count: int = 1) -> MotorCurve:
    """The NEO of docs/research/09, typed here so that the catalog cannot move the expected answers.

    Its sums use stall torque / stall current. This model also takes off the free current, 1.7 % of stall, so
    the tests allow for 3 %.
    """
    return MotorCurve("neo", "test", 5676, 1.8, 2.6, 105, count=count)


def test_spin_up_and_recovery_match_the_worked_example():
    drive = Drive(neo(), ratio=1, efficiency=1.0, current_limit_a=40, rotor_inertia_kg_m2=0.0)
    assert energy_j(inertia_kg_m2=0.004, rpm=4000) == pytest.approx(350.9, rel=1e-3)
    assert drive.spin_up(inertia_kg_m2=0.004, to_rpm=4000).seconds == pytest.approx(1.79, rel=0.05)
    slowed = rpm_after_energy(inertia_kg_m2=0.004, rpm=4000, energy_j=24.19)
    assert slowed == pytest.approx(3860, abs=1)
    again = drive.spin_up(inertia_kg_m2=0.004, from_rpm=slowed, to_rpm=4000).seconds
    assert again == pytest.approx(0.075, rel=0.2)


def test_a_flywheel_cannot_give_more_than_it_holds():
    with pytest.raises(ValueError, match="more than this flywheel stores"):
        rpm_after_energy(inertia_kg_m2=0.001, rpm=1000, energy_j=50)


def test_ring_disc_and_reflected_inertia():
    # 1 kg disc of 100 mm diameter: m r^2 / 2 = 0.00125.
    assert ring_inertia(mass_kg=1, outer_diameter=100).require("J") == pytest.approx(0.00125)
    assert ring_inertia(mass_kg=1, outer_diameter=100, inner_diameter=80).require("J") == pytest.approx(
        0.00205
    )
    assert reflected_inertia(1e-4, speed_ratio=5).require("J") == pytest.approx(25e-4)
    assert not total_inertia([1e-4, Sourced.unknown()]).known


def test_inertia_of_a_plain_part_comes_from_its_shape():
    shaft = HexShaft(length=100, material="aluminum-6061-t6")
    mass = shaft.mass_properties().mass.require("mass")
    # A hexagon has I = 5 sqrt(3)/144 F^4 each way and area sqrt(3)/2 F^2, so J / mass = 2 I / A = 5/36 F^2.
    assert inertia_of(shaft).require("J") == pytest.approx(mass * 5 / 36 * 0.0127**2, rel=1e-3)


def test_spinning_stress_of_a_thin_rim():
    # Aluminium rim at 100 m/s: 2700 x 100^2 = 27 MPa.
    rpm = 100 * 60 / (math.pi * 0.1)
    assert spin_stress_mpa(diameter=100, rpm=rpm, density_kg_m3=2700).require("s") == pytest.approx(27)


# Elevator ---------------------------------------------------------------------------------------------


def one_stage() -> Elevator:
    return Elevator(stages=(Stage(8, 1000),), rigging="continuous", drum_diameter=38.1)


def test_elevator_matches_the_worked_example():
    drive = Drive(neo(2), ratio=6, efficiency=0.85, current_limit_a=40, rotor_inertia_kg_m2=0.0)
    r = lift(one_stage(), drive)
    assert r.stall_rope_force_n == pytest.approx(530, rel=0.04)
    # The example holds with 5.03 A, before losses and free current.
    assert (r.hold_amps_each - 1.8) * 0.85 == pytest.approx(5.03, rel=0.03)
    assert r.top_speed_m_s < 1.887  # free speed
    assert trapezoid_seconds(distance=1000, top_speed_m_s=1.5, accel_m_s2=5) == pytest.approx(0.967, abs=1e-3)


def test_fastest_lift_of_a_single_rope_coasts_to_a_stop():
    """With endless torque a lift is limited by gravity slowing it: v = sqrt(2 g h), t = 2 h / v."""
    strong = MotorCurve("strong", "test", 1e6, 1, 1e5, 1e5)
    drive = Drive(strong, ratio=1, efficiency=1, current_limit_a=9e4, rotor_inertia_kg_m2=0.0)
    seconds = travel_time(one_stage(), drive).seconds
    assert seconds == pytest.approx(math.sqrt(2 * 1.0 / G), rel=0.02)


def test_cascade_doubles_travel_and_counts_the_carriage_twice():
    stages = (Stage(2, 500), Stage(5, 500))
    cascade = Elevator(stages, "cascade", 40)
    (phase,) = cascade.phases()
    assert cascade.travel == 1000
    assert cascade.rope_travel == 500
    assert phase.rope_force_n == pytest.approx((2 + 2 * 5) * G)
    assert phase.rope_mass_kg == pytest.approx(2 + 4 * 5)
    assert cascade.cascade_rope_loads_n() == pytest.approx((12 * G, 5 * G))
    # Energy check: drum work over the full lift equals the potential energy gained.
    assert phase.rope_force_n * 0.5 == pytest.approx((2 * 0.5 + 5 * 1.0) * G)


def test_continuous_rigging_lifts_the_carriage_first_then_everything():
    phases = Elevator((Stage(2, 500), Stage(5, 500)), "continuous", 40).phases()
    assert [p.moves for p in phases] == ["carriage", "stage 1 and all above it"]
    assert [p.rope_force_n for p in phases] == pytest.approx([5 * G, 7 * G])


def test_springs_take_load_off_the_motor():
    drive = Drive(neo(), ratio=10, efficiency=0.9, current_limit_a=40, rotor_inertia_kg_m2=0.0)
    plain = lift(Elevator((Stage(5, 500),), "continuous", 40), drive)
    helped = lift(Elevator((Stage(5, 500, spring_n=5 * G),), "continuous", 40), drive)
    assert helped.drum_torque_nm == pytest.approx(0, abs=1e-9)
    assert plain.drum_torque_nm == pytest.approx(5 * G * 0.02)


def test_a_drive_that_cannot_lift_says_so():
    weak = Drive(neo(), ratio=1, efficiency=0.8, current_limit_a=10, rotor_inertia_kg_m2=0.0)
    with pytest.raises(ValueError, match="stalls"):
        travel_time(one_stage(), weak)


def test_a_missing_rotor_inertia_is_reported():
    drive = Drive(MotorCurve.from_catalog("rev.neo-vortex"), ratio=9, efficiency=0.9, current_limit_a=40)
    given = Drive(drive.motor, 9, 0.9, 40, rotor_inertia_kg_m2=5e-5)
    assert given.rotor_at_output() == (pytest.approx(81 * 5e-5), ())
    inertia, notes = drive.rotor_at_output()
    assert bool(notes) is (inertia == 0)


# Arm --------------------------------------------------------------------------------------------------


def test_arm_matches_the_worked_example():
    arm = Arm((ArmMass(4, x=500),))
    drive = Drive(neo(), ratio=100, efficiency=0.8, current_limit_a=40)
    assert arm.gravity_torque_nm(0) == pytest.approx(19.61, abs=0.01)
    assert arm.gravity_torque_nm(60) == pytest.approx(19.61 / 2, abs=0.01)
    assert arm.gravity_torque_nm(90) == pytest.approx(0, abs=1e-9)
    assert drive.amps_each(19.61) - 1.8 == pytest.approx(9.90, rel=0.03)
    assert drive.torque_nm() == pytest.approx(79.2, rel=0.04)
    assert arm.inertia_kg_m2() == pytest.approx(1.0)


def test_worst_angle_is_level_when_the_travel_passes_through_it():
    angle, torque = Arm((ArmMass(4, x=500),)).worst_torque_nm(-30, 90)
    assert angle == pytest.approx(0, abs=0.2)
    assert torque == pytest.approx(19.61, abs=0.01)


def test_a_raised_mass_moves_the_worst_angle():
    # 45 degrees above the arm line, so it is level with the pivot when the arm points 45 degrees down.
    angle, _ = Arm((ArmMass(1, x=100, z=100),)).worst_torque_nm(-90, 90)
    assert angle == pytest.approx(-45, abs=0.3)


def test_spring_above_the_pivot_lifts_and_agrees_with_its_energy():
    spring = ExtensionSpring(rate=2.0, free_length=50, initial_tension_n=10)
    arm = Arm((ArmMass(1e-9, x=1),), (Assist(spring, anchor=(0, 200), hook=(150, 0)),))
    assert arm.assist_torque_nm(0) > 0

    def stored(angle: float) -> float:
        a = math.radians(angle)
        return spring.energy_j(math.hypot(150 * math.cos(a), 200 - 150 * math.sin(a)))

    # Virtual work: torque is minus the change in stored energy with angle.
    slope = (stored(20.01) - stored(19.99)) / math.radians(0.02)
    assert arm.assist_torque_nm(20) == pytest.approx(-slope, rel=1e-4)


def test_swing_time_of_a_balanced_arm_is_bang_bang():
    """With no gravity load and constant torque T: t = 2 sqrt(angle J / T)."""
    arm = Arm((ArmMass(2, x=300), ArmMass(2, x=-300)))
    strong = MotorCurve("strong", "test", 1e6, 1, 10, 1000)
    drive = Drive(strong, ratio=10, efficiency=1, current_limit_a=100, rotor_inertia_kg_m2=0.0)
    expected = 2 * math.sqrt(math.pi / 2 * arm.inertia_kg_m2() / drive.torque_nm())
    assert arm.swing_time(drive, 0, 90).seconds == pytest.approx(expected, rel=0.02)
    assert arm.swing_time(drive, 90, 0).seconds == pytest.approx(expected, rel=0.02)


def test_stop_force():
    # 10 J into a bumper that gives 10 mm: 1000 N on average, 2000 N at the peak of a spring.
    assert stop_force_n(10, stop_distance=10) == pytest.approx(2000)
    with pytest.raises(ValueError, match="does not give"):
        stop_force_n(10, stop_distance=0)


def test_constant_force_spring_from_the_catalog():
    spring = ConstantForceSpring.of("ttb.cf-spring-5p94")
    assert spring.force_at(100) == spring.force_n.require("force")
    assert spring.problems(longest=1e5)


# Rollers ----------------------------------------------------------------------------------------------


def test_surface_speed_and_its_inverse():
    # 4 in at 1000 rpm: 0.0254 x 4 x pi x 1000 / 60 = 5.32 m/s.
    assert surface_speed_m_s(diameter=inch(4), rpm=1000) == pytest.approx(5.32, abs=0.005)
    assert rpm_for_surface_speed(diameter=inch(4), speed_m_s=5.3198) == pytest.approx(1000, rel=1e-3)


def test_piece_rolls_at_half_speed_on_the_floor_and_spins_when_speeds_differ():
    assert piece_speed_m_s(6) == 3
    assert piece_speed_m_s(6, 6) == 6
    assert piece_spin_rpm(6, 6, piece_diameter=200) == 0
    # Rolling on the floor at 3 m/s with a 100 mm radius: 30 rad/s.
    assert rpm_to_rad_s(piece_spin_rpm(6, 0, piece_diameter=200)) == pytest.approx(30)


def test_squeeze_and_spacing_undo_each_other():
    d = centre_distance(piece=240, squeeze=12, diameters=(76, 50))
    assert d == pytest.approx(240 - 12 + 63)
    assert squeeze(piece=240, centre_distance=d, diameters=(76, 50)) == pytest.approx(12)
    assert axis_height(piece=240, squeeze=12, diameter=76) == pytest.approx(228 + 38)


def test_first_touch_of_an_opposed_pair():
    """At first touch the ball and roller centres are one full reach apart: check by placing them."""
    a = math.radians(bite_angle_deg(piece=200, squeeze=20, diameter=100))
    half_gap = centre_distance(piece=200, squeeze=20, diameters=(100, 100)) / 2
    assert half_gap / math.cos(a) == pytest.approx((200 + 100) / 2)


def test_contact_patch_of_two_equal_circles():
    # Radii 50 and 50, centres 96 apart: half chord = sqrt(50^2 - 48^2) = 14.
    assert contact_length(piece=100, indent=4, diameter=100) == pytest.approx(28)


def test_rollers_under_a_piece():
    assert rollers_touching(piece_length=300, pitch=100) == 3
    assert rollers_touching(piece_length=299, pitch=100) == 2


def test_opposed_shot_conserves_momentum():
    shot = theoretical_shot(
        wheel_rpm=4000, wheel_diameter=100, inertia_kg_m2=0.004, piece_mass_kg=0.215, piece_diameter=150,
        style="opposed",
    )  # fmt: skip
    lost = 0.004 * (rpm_to_rad_s(4000) - rpm_to_rad_s(shot.rpm_after_shot))
    assert lost == pytest.approx(0.05 * 0.215 * shot.theoretical_exit_speed_m_s)
    assert shot.theoretical_exit_speed_m_s == pytest.approx(
        surface_speed_m_s(diameter=100, rpm=shot.rpm_after_shot)
    )
    assert shot.theoretical_spin_rpm == 0


def test_hooded_shot_leaves_at_half_surface_speed_with_backspin():
    shot = theoretical_shot(
        wheel_rpm=3000, wheel_diameter=100, inertia_kg_m2=1.0, piece_mass_kg=0.2, piece_diameter=200,
        style="hooded",
    )  # fmt: skip
    surface = surface_speed_m_s(diameter=100, rpm=3000)
    assert shot.theoretical_exit_speed_m_s == pytest.approx(surface / 2, rel=1e-3)
    assert rpm_to_rad_s(shot.theoretical_spin_rpm) == pytest.approx(surface / 2 / 0.1, rel=1e-3)
    # A huge flywheel barely slows, and gives the ball and the slip equal shares.
    assert shot.energy_lost_to_slip_j == pytest.approx(shot.energy_to_piece_j, rel=1e-2)


def test_status_of_inertia_follows_the_mass():
    rough = Sourced(1.0, Status.PROVISIONAL)
    assert ring_inertia(mass_kg=rough, outer_diameter=100).status is Status.PROVISIONAL
