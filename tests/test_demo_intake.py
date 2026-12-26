"""Demonstration C: a ball goes from the floor over the bumper into the robot, driven all the way.

First by geometry, in small steps, then in the simulator. How hard FUEL grips and squashes is not published
and nobody has measured it, so the simulator tries a wide range. It shows that the shape works, not how fast.
"""

import math
from dataclasses import replace
from itertools import product

import numpy as np
import pytest
from ball_path import RADIUS, bumper, drive_at_balls, solid, solids, trouble, without

from frccad.calc.transmission import fit_loop
from frccad.checks.context import Context
from frccad.checks.whole_robot import masses_of
from frccad.core.assembly import Assembly
from frccad.design import load_design
from frccad.parts.belts import Belt
from frccad.parts.fasteners import thread
from frccad.parts.stock import Plate
from frccad.sim.mechanism import Mechanism, mechanism
from frccad.team.profile import Accuracy, load_profile
from frccad.units import inch

WAYS = (-220, -120, 0, 75, 206)  # y of a ball: from one side plate to the other


@pytest.fixture(scope="module")
def intake() -> Assembly:
    return load_design("demo_intake", {}).assembly


@pytest.fixture(scope="module")
def shapes(intake: Assembly) -> dict:
    return solids(intake, "extended")


@pytest.fixture(scope="module")
def model(intake: Assembly) -> Mechanism:
    return mechanism(intake)


@pytest.mark.parametrize("y", WAYS)
def test_a_roller_drives_the_ball_at_every_step_and_nothing_is_in_its_way(shapes, y) -> None:
    assert trouble(shapes, y) == []


@pytest.mark.parametrize(
    ("gone", "says"),
    [
        ("arm/ramp", "nothing drives it at ("),  # the ball lies against the bumper, out of reach
        ("low_roller", "nothing takes it off the floor"),
        ("front_roller", "nothing drives it"),
        ("arm/roller/", "nothing drives it"),
        ("inner_roller", "nothing drives it"),
    ],
)
def test_every_roller_and_the_ramp_are_needed(shapes, gone, says) -> None:
    left = {name: shape for name, shape in shapes.items() if gone not in name}
    assert any(says in fault for fault in trouble(left, 0))


def test_it_allows_for_a_bumper_that_is_a_little_off(shapes) -> None:
    """Foam and boards are not exact, and bumpers wear. With one 8 mm lower the ball stops."""
    high = inch(6.625)
    assert trouble(shapes, 0, over=bumper(high - 4)) == []
    assert trouble(shapes, 0, over=bumper(high + 4)) == []
    assert "nothing drives it" in trouble(shapes, 0, over=bumper(high - 8))[0]


def test_it_folds_inside_the_frame_and_stays_inside_the_2026_limits(intake: Assembly) -> None:
    """On the way out as well: some part of an arm can reach further half-way than at either end."""
    folded = np.array([s.bounds for s in solids(intake, "starting").values()])
    assert folded[:, 1, 0].max() <= 0.5  # nothing in front of the frame
    assert folded[:, 1, 1].max() <= inch(13.75) + 0.1
    assert folded[:, 0, 1].min() >= -inch(13.75) - 0.1
    for angle in range(0, 99, 7):
        parts = [p for p in intake.parts({"deploy": angle}) if p.path != "fuel_on_floor"]
        box = np.array([solid(p).bounds for p in parts])
        assert box[:, 1, 0].max() <= inch(12)
        assert box[:, 1, 2].max() <= inch(30)
        assert box[:, 0, 2].min() > 8


@pytest.mark.parametrize("name", ["arm/belt1", "arm/belt2", "arm/belt3"])
def test_an_idler_takes_up_what_two_holes_marked_by_hand_are_off(intake: Assembly, name) -> None:
    """No guide drills both bearing holes of a belt, so the distance between them may be this much off."""
    parts = {p.path: p.part for p in intake.parts("extended")}
    by_hand = load_profile().accuracy[Accuracy.HAND].value
    belt, plate = parts[name], parts["arm/arm_plate_left"]
    assert isinstance(belt, Belt)
    assert isinstance(plate, Plate)
    assert len(belt.wheels) == 3, "nothing can tighten this belt"
    first, idler, last = belt.wheels
    assert idler.outside
    (hole,) = [h.hole.diameter for h in plate.holes if h.reason.startswith(f"{name[4:]} idler")]
    room = (hole - thread("10-32").major) / 2 - by_hand  # the hole itself is marked by hand as well
    away = np.array([last.x - first.x, last.y - first.y])
    along = away / np.linalg.norm(away)
    for off in (-2 * by_hand, 2 * by_hand):
        moved = replace(last, x=last.x + off * along[0], y=last.y + off * along[1])
        middle = replace(idler, x=idler.x + off / 2 * along[0], y=idler.y + off / 2 * along[1])
        way = fit_loop([first, middle, moved], belt.nominal_length, 1, (-along[1], along[0]), limit=30)
        assert abs(way) < room


@pytest.mark.parametrize(
    ("belt", "pulls", "follows"),
    [
        ("belt1", "front_roller", "low_roller"),
        ("belt2", "roller", "front_roller"),
        ("belt3", "roller", "inner_roller"),
    ],
)
def test_each_idler_presses_on_the_run_that_the_motor_does_not_pull(intake, belt, pulls, follows) -> None:
    """On that run the surface of the pulley that turns the belt moves away, towards the other pulley."""
    at = {p.path: np.array(p.frame.origin) for p in intake.parts("extended")}
    first, last = (at[f"arm/{belt}_{roller}_pulley"] for roller in (pulls, follows))
    turning = (0, 1, 0)  # right-handed about +Y, as in drive_at_balls: the low side of a roller moves inwards
    surface = np.cross(turning, at[f"arm/{belt}_idler_tube"] - (first + last) / 2)
    assert surface @ (last - first) > 0


def test_the_arm_is_no_heavier_than_its_drive_was_chosen_for(intake: Assembly) -> None:
    from designs.demo_intake import ARM_KG, ARM_REACH, PIVOT

    masses = masses_of(Context(intake))
    arm = [p for p in intake.parts("extended") if p.path.startswith("arm/")]
    known = [(p.part.mass_properties(), p.frame) for p in arm]
    kg = sum(m.mass.value or 0 for m, _ in known)
    assert masses.total > kg
    middle = sum((m.mass.value or 0) * np.array(f.point(m.center)) for m, f in known) / kg
    assert kg < ARM_KG - 0.7  # the pulleys, belts and sleeves have no known mass
    assert math.dist((middle[0], middle[2]), PIVOT) < ARM_REACH


# In the simulator, over numbers that nobody has measured ---------------------------------------------------

BALLS = [(330, -215), (350, -20), (370, 205)]


@pytest.mark.parametrize(("grip", "wall"), [(0.4, 0.2), (0.4, 0.8), (1.0, 0.4), (1.5, 0.2), (1.5, 0.8)])
def test_balls_get_in_over_a_wide_range_of_grip_squash_and_speed(model, grip, wall) -> None:
    for push, drive, rpm in product((10, 60), (0.2, 1.5, 3.0), (1300, 2200)):
        went = drive_at_balls(
            model, "arm/roller/shaft", at=BALLS, drive_m_s=drive, rpm=rpm, grip=grip, wall=wall, push_n=push
        )
        assert not np.isnan(went.left).any(), (grip, wall, push, drive, rpm)
        assert not went.scene.feel.is_measured


@pytest.mark.parametrize("gone", ["arm/ramp", "low_roller"])
def test_with_little_grip_the_simulator_also_needs_the_ramp_and_the_low_roller(model, gone) -> None:
    went = drive_at_balls(
        without(model, gone), "arm/roller/shaft", at=BALLS, drive_m_s=0.5, rpm=1900, grip=0.4, wall=0.4,
        push_n=30,
    )  # fmt: skip
    assert np.isnan(went.left).all()


def test_turning_the_other_way_throws_the_ball_out(model) -> None:
    out = drive_at_balls(
        model, "arm/roller/shaft", at=[(280, 0)], drive_m_s=0.2, rpm=-1900, grip=1.0, wall=0.4, push_n=30,
        seconds=0.6,
    )  # fmt: skip
    assert np.isnan(out.left[0])
    assert out.where[-1, 0, 0] > 280 + RADIUS
