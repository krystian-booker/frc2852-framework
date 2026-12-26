"""Carrying a game piece of any shape through a mechanism. The depths are worked out by hand."""

from __future__ import annotations

import math
from itertools import pairwise

import pytest

from frccad.core.assembly import Assembly, Joint
from frccad.core.frames import Frame
from frccad.parts.stock import Plate
from frccad.rules.carry import Stop, _between, carry, story, touched
from frccad.rules.field import game_piece
from frccad.sim.shapes import Cylinder, ShapePart
from frccad.units import inch

FUEL = game_piece(2026, "FUEL")
RADIUS = inch(5.91) / 2


def channel(gap: float) -> Assembly:
    """Two walls of 6 mm along X, with ``gap`` mm between them, 600 mm long and 200 high."""
    robot = Assembly("channel")
    for name, y in (("left", gap / 2), ("right", -gap / 2)):
        wall = Plate(thickness=6, size=(600, 200))
        way = "+Y" if name == "left" else "-Y"
        robot.add(wall, name, at=Frame.looking((0, y, 0), way, "+X"))
    return robot


def test_a_ball_is_pressed_by_half_of_what_the_channel_is_too_narrow():
    way = [Stop(at=Frame.at(-500)), Stop(at=Frame.at(500))]
    steps = carry(channel(2 * RADIUS - 8), FUEL, way)
    found = touched(steps)
    assert found == pytest.approx({"left": 4.0, "right": 4.0}, abs=0.1)
    # The ball meets the end of a wall when its middle is this far before it: r^2 = (r - 4)^2 + d^2.
    before = math.sqrt(RADIUS**2 - (RADIUS - 4) ** 2)
    first = next(s for s in steps if s.touches).at.origin[0]
    assert first == pytest.approx(-300 - before, abs=5.1)  # the step is 5 mm
    assert touched(carry(channel(2 * RADIUS + 1), FUEL, way)) == {}


def test_a_ball_that_rests_on_something_touches_it_with_no_depth():
    robot = Assembly("table")
    robot.add(Plate(thickness=6, size=(300, 300)), "table", at=Frame.at(z=-6))
    steps = carry(robot, FUEL, [Stop(at=Frame.at(z=RADIUS + 20)), Stop(at=Frame.at(z=RADIUS))])
    assert steps[0].touches == {}
    assert steps[-1].touches == {"table": 0.0}
    assert "(0.0, 0.0, 3.0): table (only touching)" in story(steps)


def test_a_pipe_slides_over_a_post_that_stands_in_its_hole():
    """CORAL is 4 in inside. A post of 3 in goes through it, and one of 4.25 in cuts 0.125 in into it."""
    way = [Stop(at=Frame.at(z=400)), Stop(at=Frame.at())]
    for across, deep in ((3.0, None), (4.25, inch(0.125))):
        robot = Assembly("post")
        post = ShapePart.of(Cylinder(Frame.identity(), diameter=inch(across), length=300))
        robot.add(post, "post", at=Frame.identity())
        found = touched(carry(robot, game_piece(2025, "CORAL"), way))
        assert found == ({} if deep is None else pytest.approx({"post": deep}, abs=0.5))


def arm(turns: tuple[float, float] = (0, 360)) -> Assembly:
    """A plate on a joint that turns it about Y, and a still plate above its axis."""
    robot = Assembly("arm")
    base = robot.add(Plate(thickness=6, size=(40, 40)), "base", at=Frame.looking((0, 0, 0), "+Y", "+X"))
    paddle = robot.add(Plate(thickness=6, size=(40, 40)), "paddle")
    robot.mount(paddle["bottom"], base["top"], joint=Joint("swing", "revolute", *turns))
    robot.add(Plate(thickness=6, size=(60, 60)), "roof", at=Frame.at(0, 0, 400))
    robot.configure("level", swing=0)
    robot.configure("up", swing=90)
    return robot


@pytest.mark.parametrize("turn", [90, -90])
def test_a_held_piece_goes_round_with_the_part_and_not_straight(turn):
    robot = arm((-180, 180))
    start = Frame.at(300)
    steps = carry(robot, FUEL, [Stop("level", at=start), Stop({"swing": turn}, held_by="paddle")])
    far = {round(math.hypot(s.at.origin[0], s.at.origin[2]), 6) for s in steps}
    assert far == {300.0}
    end = steps[-1].at
    assert abs(end.origin[2]) == pytest.approx(300)
    assert end.angle_to(start) == pytest.approx(90)
    assert len(steps) > 300 * math.pi / 2 / 5


def test_a_whole_turn_is_looked_at_although_it_ends_where_it_began():
    """The roof is 400 mm above the axis. A ball held 380 mm out goes 6 + 75 - 20 mm into the space above."""
    steps = carry(arm(), FUEL, [Stop("level", at=Frame.at(380)), Stop({"swing": 360}, held_by="paddle")])
    assert steps[0].at.is_close(steps[-1].at, 1e-6, 1e-4)
    assert set(touched(steps)) == {"roof"}
    assert len(steps) > 2 * math.pi * 380 / 5


def test_nothing_moves_further_than_the_step_between_two_looks():
    steps = carry(arm(), FUEL, [Stop("level", at=Frame.at(300)), Stop("up", held_by="paddle")], step=8)
    gaps = [a.at.distance_to(b.at) for a, b in pairwise(steps)]
    assert max(gaps) <= 8
    still = carry(arm(), FUEL, [Stop("level", at=Frame.at(300)), Stop(at=Frame.at(300))])
    assert [s.leg for s in still] == [1, 1]


def test_the_mechanism_that_runs_into_a_piece_at_rest_is_seen():
    robot = arm()
    lies = Frame.at(0, 9, -RADIUS - 22)  # the paddle's sides are 20 mm from the axis, its corners 28.3
    steps = carry(robot, FUEL, [Stop("level", at=lies), Stop("up", at=lies)])
    assert steps[0].touches == {}
    assert steps[-1].touches == {}
    assert touched(steps) == pytest.approx({"paddle": 6.3}, abs=0.3)


def test_drawn_game_pieces_are_left_out_and_wrong_stops_are_refused():
    robot = arm()
    robot.add(FUEL, "drawn", at=Frame.at(300))
    assert touched(carry(robot, FUEL, [Stop(at=Frame.at(300)), Stop(at=Frame.at(310))])) == {}
    with pytest.raises(ValueError, match="where the piece starts"):
        carry(robot, FUEL, [Stop("level"), Stop("up", held_by="paddle")])
    with pytest.raises(ValueError, match="needs either at= or held_by="):
        carry(robot, FUEL, [Stop("level", at=Frame.at(300)), Stop("up")])
    whole = Assembly("robot")
    whole.add(robot, "arm", at=Frame.identity())
    with pytest.raises(KeyError, match="path of one part, not 'arm', such as: arm/base"):
        carry(whole, FUEL, [Stop(at=Frame.at(300)), Stop({"arm/swing": 90}, held_by="arm")])


def test_half_a_turn_between_two_places():
    start = Frame.at(10).turned(20)
    half = _between(start, start.turned(180), 0.5)
    assert half.angle_to(start) == pytest.approx(90)
    assert half.origin == pytest.approx((10, 0, 0))
    assert _between(start, start.flipped(), 1.0).is_close(start.flipped(), 1e-9, 1e-6)
