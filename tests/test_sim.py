"""Simulation: the neutral model against the design, and the physics against sums done by hand.

The numbers for grip and squash in here are made up. They only have to give the same answer as the formula.
"""

import json
import math
import re
import subprocess
import sys
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
import pytest
import trimesh
from scipy.special import ellipk

from frccad.calc.flywheel import Drive
from frccad.calc.motors import MotorCurve
from frccad.calc.rollers import piece_speed_m_s, surface_speed_m_s
from frccad.core.assembly import Assembly, Joint
from frccad.core.frames import Frame
from frccad.core.geometry import mesh
from frccad.design import load_design
from frccad.parts.stock import HexShaft, Plate, RectTube
from frccad.rules.field import game_piece
from frccad.sim.advantagescope import component_poses, write_robot
from frccad.sim.flow import count
from frccad.sim.lane import Lane, _main, feed, most_per_second
from frccad.sim.mechanism import (
    FIXED,
    Actuator,
    Collider,
    Link,
    Mass,
    Mechanism,
    Motion,
    combined,
    mass_of,
    mechanism,
)
from frccad.sim.mjcf import to_mjcf
from frccad.sim.scene import NOT_MEASURED, Feel, Piece, Scene, Squash, Surface, hold_speed
from frccad.sim.shapes import Ball, Box, Cylinder, corners, shapes_of
from frccad.values import MissingDataError

G = 9.80665
FUEL = game_piece(2026, "FUEL")
ACROSS = 5.91 * 25.4
RADIUS = ACROSS / 2
KG = (0.448 + 0.5) / 2 * 0.45359237  # the middle of the manual's range
NOTHING = Mechanism("nothing", (Link(FIXED),))
FLOOR = {"floor": Box(Frame.at(0, 0, -50), (20000, 20000, 100))}


def feel(friction: float = 0.5, bounce: float = 0.35, squash: tuple[float, float] = (20, 6), **more) -> Feel:
    given = {"surfaces": {"*": Surface(friction)}, "friction": 0.6, "measured_by": NOT_MEASURED, **more}
    return Feel(squash=Squash(*squash), bounce=bounce, **given)


def run(scene: Scene, seconds: float):
    pytest.importorskip("mujoco", reason="needs `uv sync --extra sim`")
    from frccad.sim.run import simulate

    return simulate(scene, seconds)


def ball_on(floor=FLOOR, at=(0, 0, RADIUS), robot=NOTHING, how=None, speed=(0, 0, 0), **more) -> Scene:
    return Scene(
        mechanism=robot, feel=how or feel(), pieces=[Piece(FUEL, at, speed)], obstacles=floor, **more
    )


# The physics, against sums done by hand ---------------------------------------------------------------------


def test_a_ball_falls_as_galileo_said() -> None:
    fall = run(ball_on({}, at=(0, 0, 5000)), 0.8)
    assert fall.times[-1] == pytest.approx(0.8)
    assert 5000 - fall.where[-1, 0, 2] == pytest.approx(1000 * G * 0.8**2 / 2, rel=1e-3)
    assert fall.speed_m_s[-1, 0, 2] == pytest.approx(-G * 0.8, rel=1e-6)


@pytest.mark.parametrize("swing", [2, 60])
def test_a_rod_swings_with_the_period_of_a_pendulum(swing) -> None:
    kg, long = 1.2, 0.6
    across = kg * long**2 / 12
    rod = Mass(kg, (300, 0, 0), np.diag([1e-6, across, across]))
    down = Motion("revolute", Frame.looking((0, 0, 1000), "+Y", "-Z"), -90, 90)
    robot = Mechanism("pendulum", (Link(FIXED), Link("rod", FIXED, down, mass=rod)))
    swung = run(Scene(mechanism=robot, pose={"rod": swing}, free=["rod"]), 6)
    v, t = swung.joint("rod"), swung.times
    ups = [
        t[i] - v[i] * (t[i + 1] - t[i]) / (v[i + 1] - v[i]) for i in range(len(v) - 1) if v[i] < 0 <= v[i + 1]
    ]
    small = 2 * math.pi * math.sqrt(kg * long**2 / 3 / (kg * G * long / 2))
    want = small * 2 / math.pi * ellipk(math.sin(math.radians(swing / 2)) ** 2)
    assert np.diff(ups).mean() == pytest.approx(want, rel=1e-4)
    assert v.min() == pytest.approx(-swing, rel=0.01)  # nothing is lost


@pytest.mark.parametrize(
    ("slope", "friction", "slides"), [(15, 0.5, False), (20, 0.5, False), (60, 0.3, True)]
)
def test_a_ball_on_a_slope_rolls_or_slides(slope, friction, slides) -> None:
    a = math.radians(slope)
    down = run(ball_on(how=feel(friction), gravity_m_s2=(G * math.sin(a), 0, -G * math.cos(a))), 1)
    rolls = G * math.sin(a) / 1.4  # a solid ball
    slips = G * (math.sin(a) - friction * math.cos(a))
    assert (slips > rolls) is slides
    assert down.speed_m_s[-1, 0, 0] == pytest.approx(slips if slides else rolls, rel=0.005)


@pytest.mark.parametrize(("mm", "soft"), [(6, None), (12, None), (6, 9)])
def test_a_resting_ball_is_squashed_by_its_own_weight(mm, soft) -> None:
    """Two hard boards squash both sides alike. What a soft floor adds to that is all on its own side."""
    floor = Surface(0.5, Squash(20, soft) if soft else None)
    rest = run(ball_on(how=feel(squash=(20, mm), surfaces={"*": floor})), 3)
    give = mm / 2 if soft is None else soft - mm / 2
    assert RADIUS - rest.where[-1, 0, 2] == pytest.approx(KG * G * give / 20, rel=1e-3)


def test_two_boards_squash_a_ball_as_measured() -> None:
    """The measurement itself: a heavy lid comes down by the measured squash."""
    force, mm = 20.0, 6.0
    lid = Mass(force / G, (0, 0, 0), np.eye(3) * 1e-3)
    board = Collider("lid", Box(Frame.at(z=5), (300, 300, 10)))
    slides = Motion("prismatic", Frame.at(z=ACROSS))
    robot = Mechanism("press", (Link(FIXED), Link("lid", FIXED, slides, mass=lid, colliders=(board,))))
    pressed = run(ball_on(robot=robot, how=feel(squash=(force, mm)), free=["lid"]), 8)
    own = KG * G * mm / 2 / force  # the ball's own weight squashes its lower side a little more
    assert pressed.joint("lid")[-1] == pytest.approx(-mm - own, rel=2e-3)


@pytest.mark.parametrize("bounce", [0.2, 0.35, 0.6])
def test_a_dropped_ball_bounces_as_high_as_measured(bounce) -> None:
    drop = run(ball_on(at=(0, 0, 1000 + RADIUS), how=feel(bounce=bounce)), 1.2)
    height = (drop.where[:, 0, 2] - RADIUS) / 1000
    low = int(np.argmin(height[:60]))
    assert height[low:].max() == pytest.approx(bounce, abs=0.01)


@pytest.mark.parametrize(("turns", "limit"), [(1, 40), (3, 40), (3, 80)])
def test_a_motor_spins_up_in_the_time_that_the_flywheel_sums_give(turns, limit) -> None:
    curve, inertia, rotor = MotorCurve.from_catalog("rev.neo-v1-1"), 0.002, 2e-5
    wheel = Link("wheel", FIXED, Motion("revolute", Frame.identity()),
                 mass=Mass(1, (0, 0, 0), np.eye(3) * inertia))  # fmt: skip
    motor = Actuator("motor", curve, "wheel", turns, 0.9, limit, rotor)
    up = run(Scene(mechanism=Mechanism("wheel", (Link(FIXED), wheel), (motor,)), volts={"wheel": 12}), 3)
    drive = Drive(curve, ratio=turns, efficiency=0.9, current_limit_a=limit, rotor_inertia_kg_m2=rotor)
    for share in (0.5, 0.9):
        rpm = share * curve.free_speed_rpm / turns
        want = drive.spin_up(inertia_kg_m2=inertia, to_rpm=rpm).seconds
        assert np.interp(rpm, up.rates["wheel"], up.times) == pytest.approx(want, rel=0.01)
    assert up.amps["motor"][0] == pytest.approx(limit)
    assert max(up.amps["motor"]) <= limit + 1e-6


def nip(rpm: float, squeeze: float, across: float = 100, friction: float = 0.8) -> Scene:
    """A ball that comes in between a wall at y = 0 and a roller, without gravity."""
    wall = Collider("wall", Box(Frame.at(0, 50, 0), (3000, 100, 400)))
    at = Frame.at(0, squeeze - ACROSS - across / 2, 0)
    turning = Link("roller", FIXED, Motion("revolute", at),
                   colliders=(Collider("roller", Cylinder(Frame.identity(), across, 300)),))  # fmt: skip
    robot = Mechanism("nip", (Link(FIXED, colliders=(wall,)), turning))
    half = piece_speed_m_s(surface_speed_m_s(diameter=across, rpm=rpm))
    return ball_on(
        {}, at=(0, squeeze / 2 - RADIUS, 0), speed=(-half, 0, 0), robot=robot, how=feel(friction),
        speeds={"roller": rpm}, gravity_m_s2=(0, 0, 0),
    )  # fmt: skip


@pytest.mark.parametrize("rpm", [50, 100, 300])
def test_a_ball_between_a_roller_and_a_wall_moves_at_half_the_surface_speed(rpm) -> None:
    through = run(nip(rpm, squeeze=2), 0.03)
    half = piece_speed_m_s(surface_speed_m_s(diameter=100, rpm=rpm))
    assert -through.speed_m_s[-1, 0, 0] == pytest.approx(half, rel=0.015)
    # The simulator puts the touching point halfway into the overlap, so a squeezed ball runs a little slow.
    deep = run(nip(rpm, squeeze=8), 0.01)
    assert -deep.speed_m_s[-1, 0, 0] == pytest.approx(half * 48 / 50, rel=0.005)


@pytest.mark.parametrize(("squeeze", "held"), [(4, True), (0.5, False)])
def test_two_still_walls_hold_a_ball_only_when_grip_beats_its_weight(squeeze, held) -> None:
    walls = {
        "left": Box(Frame.at(0, -RADIUS - 50 + squeeze / 2, 0), (900, 100, 3000)),
        "right": Box(Frame.at(0, RADIUS + 50 - squeeze / 2, 0), (900, 100, 3000)),
    }
    grip = 2 * 0.5 * squeeze * 20 / 6  # friction x push, on both sides
    assert (grip > KG * G) is held
    drop = run(ball_on(walls, at=(0, 0, 0)), 0.5)
    fell = -drop.where[-1, 0, 2]
    want = 0 if held else 1000 * (G - grip / KG) * 0.5**2 / 2
    assert fell == pytest.approx(want, abs=1 if held else 0.02 * want)


def test_a_roller_at_a_set_speed_keeps_it_with_a_ball_in_the_way() -> None:
    assert run(nip(300, squeeze=8), 0.1).rates["roller"] == pytest.approx(300, rel=1e-4)


def test_a_speed_loop_holds_the_speed_it_was_asked_for() -> None:
    curve = MotorCurve.from_catalog("rev.neo-v1-1")
    wheel = Link(
        "wheel", FIXED, Motion("revolute", Frame.identity()), mass=Mass(1, (0, 0, 0), np.eye(3) * 0.002)
    )
    motor = Actuator("motor", curve, "wheel", 3, 0.9, 40, 2e-5)
    robot = Mechanism("wheel", (Link(FIXED), wheel), (motor,))
    for rpm in (900, -900):
        held = run(Scene(mechanism=robot, volts={"wheel": hold_speed(motor, rpm)}), 1)
        assert held.rates["wheel"][-1] == pytest.approx(rpm, rel=0.02)


def test_a_follower_keeps_its_ratio_under_load() -> None:
    bar = Mass(1, (100, 0, 0), np.eye(3) * 0.003)
    flat = Frame.looking((0, 0, 0), "+Y", "+X")
    robot = Mechanism("two arms", (
        Link(FIXED), Link("one", FIXED, Motion("revolute", flat, -170, 170), mass=bar),
        Link("two", FIXED, Motion("revolute", flat.shifted(z=50), -170, 170, 5, "one", -0.5, 5), mass=bar),
    ))  # fmt: skip
    fall = run(Scene(mechanism=robot, free=["one"]), 1)
    assert np.ptp(fall.joint("one")) > 60
    assert fall.joint("two") == pytest.approx(-0.5 * fall.joint("one") + 5, abs=0.5)


# Shapes -----------------------------------------------------------------------------------------------------


def test_plain_parts_become_plain_shapes() -> None:
    (tube,), (ball,) = shapes_of(RectTube(length=300)), shapes_of(FUEL)
    assert isinstance(tube, Box)
    assert sorted(tube.size) == pytest.approx([25.4, 50.8, 300])
    assert isinstance(ball, Ball)
    assert ball.diameter == pytest.approx(ACROSS, rel=1e-3)


def ell() -> Plate:
    outline = ((0, 0), (300, 0), (300, 60), (60, 60), (60, 300), (0, 300))
    return Plate(thickness=150, outline=outline, part_id="T-1")


def test_a_notch_stays_open() -> None:
    pieces = shapes_of(ell())
    assert len(pieces) == 2
    for shape in pieces:
        low, high = corners(shape).min(axis=0), corners(shape).max(axis=0)
        assert min(high[0] - low[0], high[1] - low[1]) == pytest.approx(60, abs=0.1)
    # A ball drops into the corner of an L that stands on edge. A filled-in L would be where the ball starts.
    a = Assembly("notch")
    a.add(ell(), "plate", at=Frame.looking((0, 75, 0), "-Y", "+X"))
    drop = run(ball_on({}, at=(60 + RADIUS + 1, 0, 250), robot=mechanism(a)), 3)
    assert drop.where[-1, 0, 2] == pytest.approx(60 + RADIUS, abs=0.5)


# The neutral model ------------------------------------------------------------------------------------------


def test_masses_combine_as_for_a_longer_bar() -> None:
    short = mass_of(RectTube(length=200))
    long = mass_of(RectTube(length=400))
    assert isinstance(short, Mass)
    assert isinstance(long, Mass)
    axis = Frame.looking((0, 0, 0), "+Y")
    along = np.array(long.centre) - np.array(short.centre)
    moved = Mass(short.kg, tuple(np.array(short.centre) + 2 * along), short.inertia)
    both = combined([short, moved])
    assert both is not None
    assert both.kg == pytest.approx(long.kg)
    assert both.centre == pytest.approx(long.centre)
    assert both.inertia == pytest.approx(long.inertia, abs=1e-9)
    assert both.about(axis) == pytest.approx(long.about(axis))


@pytest.fixture(scope="module")
def intake() -> Assembly:
    return load_design("demo_intake", {}).assembly


def test_an_intake_becomes_an_arm_and_rollers_with_their_motors(intake) -> None:
    m = mechanism(intake)
    driven, others = "arm/roller/shaft", [f"arm/{n}_roller/shaft" for n in ("low", "front", "inner")]
    assert [k.name for k in m.links][:3] == [FIXED, "deploy", driven]
    assert {k.name for k in m.links[3:]} == set(others)
    assert {m[name].parent for name in (driven, *others)} == {"deploy"}
    for name in others:  # equal pulleys: they turn as fast as the one with the motor, and the same way
        assert (m[name].motion.follows, m[name].motion.ratio) == (driven, pytest.approx(1))
    motors = {a.joint: a for a in m.actuators}
    assert abs(motors[driven].turns) == pytest.approx(3)
    assert abs(motors["deploy"].turns) == pytest.approx(5 * 5 * 64 / 16)  # the gearbox, then the chain
    assert {j: a.current_limit_a for j, a in motors.items()} == {driven: 50, "deploy": 26}
    assert "fuel_on_floor" not in [p for k in m.links for p in k.parts]
    assert "arm/roller/drum1_sleeve" in m[driven].parts


def test_the_model_weighs_what_the_design_weighs(intake) -> None:
    m = mechanism(intake)
    parts = {p.path: p.part for p in intake.parts()}
    known = [parts[p].mass_properties().mass.value for k in m.links for p in k.parts]
    assert sum(k.mass.kg for k in m.links if k.mass) == pytest.approx(sum(kg for kg in known if kg))
    assert len(m.unweighed) == sum(kg is None for kg in known)


def test_a_part_that_was_weighed_fills_the_gap(intake) -> None:
    before = mechanism(intake)
    after = mechanism(intake, masses={"arm/belt1": 0.03, "no/such": 1})
    assert len(after.unweighed) == len(before.unweighed) - 1
    assert after["deploy"].mass.kg == pytest.approx(before["deploy"].mass.kg + 0.03)
    assert any("no/such" in p for p in after.problems)


def test_shafts_joined_by_a_joint_only_turn_when_something_carries_them() -> None:
    """A rod with no bearings is not a roller."""
    a = Assembly("loose")
    a.add(HexShaft(length=200), "rod", at=Frame.identity())
    assert mechanism(a).moving == ()


def test_the_rollers_run_on_their_own_motor_once_all_that_turns_is_weighed(intake) -> None:
    unknown = [p.path for p in intake.parts() if p.part.mass_properties().mass.value is None]
    m = mechanism(intake, masses=dict.fromkeys(unknown, 0.05))
    spun = run(Scene(mechanism=m, volts={"arm/roller/shaft": -12}), 1)
    free = MotorCurve.from_catalog("rev.neo-vortex").free_speed_rpm / 3
    assert spun.rates["arm/roller/shaft"][-1] == pytest.approx(-free, rel=0.01)
    assert any("rotor inertia" in n for n in spun.notes)  # it is not published, so the start is too quick


def test_swerve_modules_are_reported_and_not_driven() -> None:
    m = mechanism(load_design("drive_base", {}).assembly)
    assert len(m.moving) == 4
    assert not m.actuators
    assert sum("swerve modules are not modelled yet" in p for p in m.problems) == 8


# Unknown stays unknown --------------------------------------------------------------------------------------


def test_a_four_bar_linkage_is_refused_and_not_moved_wrongly() -> None:
    with pytest.raises(NotImplementedError, match="lift_rocker: this joint follows through a formula"):
        mechanism(load_design("demo_linkage").assembly)


def test_an_arm_with_unweighed_parts_will_not_swing(intake) -> None:
    scene = Scene(mechanism=mechanism(intake), volts={"deploy": 6}, speeds={"arm/roller/shaft": 0})
    with pytest.raises(MissingDataError, match="arm/belt1"):
        to_mjcf(scene)


def test_a_motor_with_no_current_limit_will_not_run() -> None:
    wheel = Link("wheel", FIXED, Motion("revolute", Frame.identity()), mass=Mass(1, (0, 0, 0), np.eye(3)))
    motor = Actuator("motor", MotorCurve.from_catalog("rev.neo-v1-1"), "wheel", 1, 1, None, None)
    robot = Mechanism("wheel", (Link(FIXED), wheel), (motor,))
    with pytest.raises(MissingDataError, match="current limit"):
        to_mjcf(Scene(mechanism=robot, volts={"wheel": 12}))


def test_grip_and_squash_have_no_defaults() -> None:
    with pytest.raises(TypeError):
        Feel()  # type: ignore[call-arg]
    with pytest.raises(MissingDataError, match="grip and squash"):
        Scene(mechanism=NOTHING, pieces=[Piece(FUEL, (0, 0, 0))])
    with pytest.raises(MissingDataError, match="floor"):
        to_mjcf(ball_on(how=feel(surfaces={"wall*": Surface(0.3)})))
    with pytest.raises(TypeError, match="measured_by"):
        feel(measured_by=" ")


def test_a_soft_surface_cannot_squash_less_than_a_hard_one() -> None:
    soft = {"wheel": Surface(1, Squash(20, 2)), "*": Surface(0.3)}
    with pytest.raises(ValueError, match="wheel"):
        feel(squash=(20, 6), surfaces=soft)


def test_a_driven_roller_must_be_told_what_to_do(intake) -> None:
    with pytest.raises(ValueError, match="arm/roller/shaft"):
        Scene(mechanism=mechanism(intake))
    with pytest.raises(KeyError, match="known: deploy"):
        Scene(mechanism=mechanism(intake), speeds={"roler": 900})


def test_a_ball_may_not_start_inside_a_part() -> None:
    from frccad.sim.run import SimulationError

    with pytest.raises(SimulationError, match="inside floor"):
        run(ball_on(at=(0, 0, 10)), 0.1)


def test_the_file_says_what_is_not_known(intake) -> None:
    text = to_mjcf(Scene(mechanism=mechanism(intake), speeds={"arm/roller/shaft": 900}))
    assert "not known: arm/belt1" in text
    names = {b.get("name") for b in ET.fromstring(text[text.index("<mujoco") :]).iter("body")}
    assert names == {"deploy", *(f"arm/{n}roller/shaft" for n in ("", "low_", "front_", "inner_"))}


def test_everything_but_the_run_works_without_mujoco() -> None:
    code = (
        "import sys; sys.modules['mujoco'] = None\n"
        "from frccad.sim.lane import *\nfrom frccad.sim.scene import *\n"
        "from frccad.sim.run import simulate, SimulationError\nfrom frccad.sim.mjcf import to_mjcf\n"
        "lane = Lane(); scene = Scene(mechanism=lane.mechanism(), speeds=dict.fromkeys(lane.names, 9.0))\n"
        "to_mjcf(scene)\n"
        "try: simulate(scene, 1)\nexcept SimulationError as e: print(e)\n"
    )
    done = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, check=True)
    assert "uv sync --extra sim" in done.stdout


# Game pieces ------------------------------------------------------------------------------------------------


@pytest.mark.parametrize("settings", [{}, {"frame_width": "30in"}])
@pytest.mark.parametrize("way", [1, -1])
def test_the_demonstration_intake_pulls_a_ball_under_its_rollers(settings, way) -> None:
    """Turning in, the rollers take a ball that rolls up to them. Turning out, they throw it away."""
    robot = load_design("demo_intake", settings).assembly
    m = mechanism(robot)
    drawn = next(p.frame.origin[0] for p in robot.parts("extended") if p.path == "fuel_on_floor")
    axis = m.place("extended")["arm/roller/shaft"]
    turn = way * math.copysign(1300, axis.z_axis[1])  # right-handed about +Y takes the ball in
    grip = feel(surfaces={"arm/*roller/*_sleeve": Surface(1.0, Squash(20, 9)), "*": Surface(0.4)})
    scene = Scene(
        mechanism=m, feel=grip, pose="extended", speeds={"arm/roller/shaft": turn},
        pieces=[Piece(FUEL, (drawn + 5, 30, RADIUS), (-0.5, 0, 0))], obstacles=FLOOR,
        exit=Frame.looking((axis.origin[0] - 60, 0, 0), "-X"),
    )  # fmt: skip
    pulled = run(scene, 0.6)
    if way > 0:
        assert pulled.left[0] < 0.4
    else:
        assert math.isnan(pulled.left[0])
        assert pulled.speed_m_s[-1, 0, 0] > 0.1
        assert pulled.where[-1, 0, 0] > pulled.where[0, 0, 0]


def lane_run(lane: Lane, *, rpm: float = 900, balls: int = 8, seconds: float = 3, every_s: float = 0.0):
    ways = {"roller*": Surface(0.9), "*": Surface(0.3)}
    speed = most_per_second(ball=ACROSS, diameter=lane.diameter, rpm=rpm) * ACROSS / 1000
    fed = feed(FUEL, at=lane.entry(ACROSS), speed_m_s=tuple(speed * v for v in lane.frame.x_axis),
               count=balls, every_s=every_s)  # fmt: skip
    return run(
        Scene(mechanism=lane.mechanism(), feel=feel(surfaces=ways, squash=(30, 12)), pieces=fed,
              speeds=dict.fromkeys(lane.names, rpm), exit=lane.exit), seconds,
    )  # fmt: skip


def test_a_full_lane_passes_nearly_the_most_that_half_speed_allows() -> None:
    for rpm in (600, 1200):
        found = count(lane_run(Lane(), rpm=rpm))
        most = most_per_second(ball=ACROSS, diameter=50.8, rpm=rpm)
        assert found.passed == found.fed == 8
        assert found.per_second is not None
        assert 0.8 * most < found.per_second <= most * 1.02


def test_a_lane_passes_balls_at_the_rate_they_arrive() -> None:
    found = count(lane_run(Lane(), every_s=0.4, balls=6))
    assert found.passed == 6
    assert found.per_second == pytest.approx(2.5, rel=0.02)


def test_a_lane_that_does_not_touch_the_ball_passes_nothing_uphill() -> None:
    lane = Lane(gap=ACROSS + 1)
    assert lane.touch(ACROSS) == 0
    found = count(lane_run(lane, balls=3))
    assert (found.passed, found.per_second) == (0, None)


def test_a_rate_without_measurements_is_called_a_trial() -> None:
    found = count(lane_run(Lane(rollers=2), balls=2))
    assert "TRIAL" in str(found)
    assert "says nothing about a real robot" in str(found)
    with pytest.raises(ValueError, match="exit"):
        count(run(ball_on(), 0.1))


def test_the_example_asks_for_the_measurements(capsys) -> None:
    with pytest.raises(SystemExit):
        _main(["--rpm", "900"])
    needed = capsys.readouterr().err
    assert all(
        f"--{n}" in needed for n in ("roller-friction", "wall-friction", "squash", "bounce", "measured-by")
    )


def test_the_code_in_the_guide_runs(tmp_path, monkeypatch, capsys) -> None:
    pytest.importorskip("mujoco", reason="needs `uv sync --extra sim`")
    guide = Path(__file__).parents[1] / "docs/guides/simulation.md"
    code = "\n".join(re.findall(r"```python\n(.*?)```", guide.read_text("utf-8"), re.DOTALL))
    monkeypatch.setattr("frccad.viewer.contact_sheet", lambda source, out, **look: out)
    exec(code.replace('Path("out', f'Path("{tmp_path.as_posix()}'), {})
    said = capsys.readouterr().out
    assert "3 of 3 pieces came through" in said
    assert said.count("16 of 16 pieces came through") >= 2  # with the floor rollers turning
    assert said.count("JAMMED") >= 2  # with them standing still
    assert "TRIAL" in said
    assert (tmp_path / "intake.xml").exists()
    assert (tmp_path / "Robot_Intake/config.json").exists()


def test_a_picture_shows_the_balls_where_they_were(intake) -> None:
    passed = lane_run(Lane(rollers=2), balls=2, seconds=0.2)
    parts = {p.path: p for p in passed.picture(every=0.1).parts()}
    assert {"roller1#3", "wall#0"} & set(parts)
    at = parts["piece0_at_0.10s"].frame.origin
    assert at == pytest.approx(tuple(passed.where[10, 0]))
    # The ball that the design holds to show where one goes is not one that was simulated.
    still = run(Scene(mechanism=mechanism(intake), speeds={"arm/roller/shaft": 0}), 0.02).picture(intake)
    assert not [p.path for p in still.parts() if "fuel" in p.path]


# AdvantageScope ---------------------------------------------------------------------------------------------


def lift() -> Assembly:
    """A slide that carries an arm, so that one component moves with another."""
    a = Assembly("lift")
    base = a.add(RectTube(length=300, part_id="L-1"), "base", at=Frame.at(50, 20, 10))
    one = a.add(RectTube(length=200, height=25.4, part_id="L-2"), "one")
    a.mount(
        one["bottom"].shifted(x=100),
        base["top"].shifted(x=150),
        joint=Joint("raise", "prismatic", 0, 400, home=20),
    )
    rod = a.add(HexShaft(length=250), "rod")
    a.mount(
        rod["axis"], one["left"].shifted(x=20).turned(20), joint=Joint("spin", "revolute", -30, 100, home=10)
    )
    return a


@pytest.mark.parametrize("pose", [None, {"raise": 350, "spin": 90}, {"raise": 0, "spin": -30}])
def test_advantagescope_puts_every_part_where_the_design_has_it(tmp_path, pose) -> None:
    robot = lift()
    folder = write_robot(robot, tmp_path, name="Lift")
    config = json.loads((folder / "config.json").read_text())
    assert config["name"] == "Lift"
    assert len(config["components"]) == 2
    poses = component_poses(robot, pose)
    want = {p.path: p for p in robot.parts(pose)}

    def turned(steps) -> np.ndarray:
        out = np.eye(4)
        for s in steps:  # each turn is about the robot's own axes, one after another
            way = {"x": (1, 0, 0), "y": (0, 1, 0), "z": (0, 0, 1)}[s["axis"]]
            out = trimesh.transformations.rotation_matrix(math.radians(s["degrees"]), way) @ out
        return out

    for file, part, i in (("model.glb", "base", None), ("model_0.glb", "one", 0), ("model_1.glb", "rod", 1)):
        place = turned(config["rotations"])
        if i is not None:
            c, p = config["components"][i], poses[i]
            place = turned(c["zeroedRotations"])
            place[:3, 3] = c["zeroedPosition"]
            move = trimesh.transformations.quaternion_matrix(p.quaternion)
            move[:3, 3] = (p.x, p.y, p.z)
            place = move @ place
        shown = trimesh.load(folder / file).to_geometry()
        shown.apply_transform(place)
        real = want[part].part.shape().center()
        assert shown.center_mass * 1000 == pytest.approx(
            np.array(want[part].frame.point((real.X, real.Y, real.Z))), abs=0.05
        )
        there = want[part].frame.points(mesh(want[part].part).vertices)
        assert shown.bounds[0] * 1000 == pytest.approx(there.min(axis=0), abs=0.2)
        assert shown.bounds[1] * 1000 == pytest.approx(there.max(axis=0), abs=0.2)


def test_advantagescope_is_told_which_component_is_which(tmp_path, intake) -> None:
    folder = write_robot(intake, tmp_path, name="Intake-1")
    assert "model_0.glb  deploy: turns about" in (folder / "components.txt").read_text()
    names = trimesh.load(folder / "model.glb").graph.nodes_geometry
    assert names
    assert not any("fuel" in n for n in names)  # game pieces are not part of the robot
    with pytest.raises(ValueError, match="folder name"):
        write_robot(intake, tmp_path, name="../x")
