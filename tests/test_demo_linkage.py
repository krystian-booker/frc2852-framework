"""The linkage and winch demonstrations: free of errors, and they do what they are for."""

import math

import numpy as np
import pytest

from frccad.checks.gearbox import gearboxes
from frccad.checks.interference import find_overlaps
from frccad.checks.suite import validate
from frccad.core.assembly import Assembly
from frccad.core.frames import Frame
from frccad.core.geometry import mesh
from frccad.design import load_design
from frccad.parts.stock import Plate
from frccad.units import inch

GRAVITY = np.array([0, 0, -9.80665])
BUMPER, BUMPER_TOP = inch(3.5), inch(5.75)  # how far it stands out of the frame, and its top (2026 rules)
RADIUS = inch(5.91) / 2
SECONDS = 2.0  # what the demonstration is planned for
STEPS = 60


@pytest.mark.slow
@pytest.mark.parametrize("settings", [{}, {"width": "10in"}])
def test_the_linkage_demonstration_has_no_errors(settings) -> None:
    found = load_design("demo_linkage", settings).validate().findings()
    assert [f.message for f in found if f.severity.value == "error"] == []


@pytest.fixture(scope="module")
def lift() -> Assembly:
    return load_design("demo_linkage", {}).assembly


def poses(lift: Assembly) -> list[dict[str, float]]:
    """The whole lift in equal steps of time: speeding up for a third of it, and slowing down for the last."""
    top = lift.joints()["lift"].upper

    def done(u: float) -> float:
        if u < 1 / 3:
            return 2.25 * u**2
        return 0.25 + 1.5 * (u - 1 / 3) if u < 2 / 3 else 1 - 2.25 * (1 - u) ** 2

    return [lift.pose({"lift": top * done(i / STEPS)}) for i in range(STEPS + 1)]


def ball_at(lift: Assembly, pose: dict[str, float]) -> Frame:
    """Its x runs forward along the tray's floor, and its z up out of it."""
    return next(p.frame for p in lift.parts(pose) if p.path == "tray/ball")


def test_the_tray_keeps_the_ball_until_it_is_past_the_bumper_and_then_lets_it_go(lift: Assembly) -> None:
    """What the ball feels along the floor is gravity less the tray's own acceleration."""
    frames = [ball_at(lift, p) for p in poses(lift)]
    path = np.array([f.origin for f in frames])
    step = SECONDS / STEPS
    pull = (path[2:] - 2 * path[1:-1] + path[:-2]) / 1000 / step**2
    forward = [float((GRAVITY - a) @ f.x_axis) for a, f in zip(pull, frames[1:-1], strict=True)]
    held = [f for f, p in zip(forward, path[1:-1], strict=True) if p[0] < BUMPER]
    assert max(held) < 0  # it leans on the back of the tray the whole way
    assert GRAVITY @ np.array(frames[0].x_axis) < -0.5  # and while it waits at the bottom
    assert GRAVITY @ np.array(frames[-1].x_axis) > 1.0  # at the top it rolls out by itself
    side = next(p for p in lift.parts(poses(lift)[-1]) if p.path == "tray/floor")
    lip = side.frame.points(mesh(side.part).vertices)[:, 0].max()
    assert lip - RADIUS > BUMPER  # so even a ball that drops straight down misses the bumper


def test_the_ball_leans_on_the_rear_axle_and_nothing_else_touches_it(lift: Assembly) -> None:
    ball, axle = None, None
    for pose in poses(lift)[::6]:
        parts = lift.parts(pose)
        ball = next(p for p in parts if p.path == "tray/ball")
        axle = next(p for p in parts if "rocker_pin_axle" in p.path)
        others = [p for p in parts if p is not ball]
        hits = find_overlaps([ball, *others], pairs=[(0, i + 1) for i in range(len(others))])
        assert hits == []
    assert ball
    assert axle
    points = ball.frame.inverse().points(np.array([axle.frame.origin]))
    behind = np.hypot(points[0][0], points[0][2]) - RADIUS
    assert points[0][0] < 0
    assert inch(0.375) - 1 < behind < inch(0.375) + 2  # the radius of the spacer round that axle


def test_the_lift_clears_the_bumper_and_stays_under_30_inches(lift: Assembly) -> None:
    bumper = Assembly("bumper")
    block = Plate(thickness=BUMPER_TOP + 5, size=(BUMPER, 600), material="polycarbonate", name="bumper")
    bumper.add(block, "bumper", at=Frame.at(BUMPER / 2 + 0.5))
    for pose in poses(lift)[::3]:
        parts = [p for p in lift.parts(pose) if p.moves_with]
        assert find_overlaps([*bumper.parts(), *parts], pairs=[(0, i + 1) for i in range(len(parts))]) == []
    for pose in (poses(lift)[0], poses(lift)[-1]):
        top = max(p.frame.points(mesh(p.part).vertices)[:, 2].max() for p in lift.parts(pose))
        assert top < inch(30)
    down = [p for p in lift.parts(poses(lift)[0]) if p.moves_with]
    assert max(p.frame.points(mesh(p.part).vertices)[:, 0].max() for p in down) < 0  # inside the frame


# The winch ------------------------------------------------------------------------------------------------


@pytest.mark.slow
@pytest.mark.parametrize("settings", [{}, {"mass_kg": "30", "travel": "900mm", "seconds": "4"}])
def test_the_winch_demonstration_has_no_errors(settings) -> None:
    found = load_design("demo_linkage:winch", settings).validate().findings()
    assert [f.message for f in found if f.severity.value == "error"] == []


def test_the_winch_lifts_the_robot_in_time_and_holds_it() -> None:
    robot = load_design("demo_linkage:winch", {}).assembly
    box = next(g.spec for _, g in gearboxes(robot))
    load_nm = 55 * 9.80665 * (31.75 + 3) / 2000
    ratio, kept = math.prod(box.stages), 0.9 ** (len(box.stages) + 1)
    share = load_nm / ratio / kept / 2.6  # of the torque at stall that REV gives for a NEO
    rope_speed = 5676 * (1 - share) / ratio / 60 * math.pi * 34.75
    assert 500 / rope_speed < 3 / 1.5  # half as much again in hand, to get going
    assert box.brake == "motor_end"
    assert load_nm < 150 * 0.112985  # REV's 150 in-lb for the brake, even without the gears behind it
    assert validate(robot, only=["power.planetary-brake"]).findings() == []


@pytest.mark.parametrize("drawn_in", [0, 250, 500])
def test_the_rope_runs_from_the_drum_to_the_hook_and_touches_nothing_on_the_way(drawn_in) -> None:
    robot = load_design("demo_linkage:winch", {"drawn_in": str(drawn_in)}).assembly
    parts = robot.parts()
    rope = next(p for p in parts if p.path == "winch_rope")
    top = rope.frame.points(mesh(rope.part).vertices)[:, 2].max()
    assert top == pytest.approx(158 + 600 - drawn_in, abs=2)  # the drum's axis, and the hook over it
    others = [p for p in parts if p is not rope]
    assert find_overlaps([rope, *others], pairs=[(0, i + 1) for i in range(len(others))]) == []
