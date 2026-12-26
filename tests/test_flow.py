"""Balls in a mechanism: a jam is never missed, the shapes are true, and the demonstration empties a heap.

The numbers for grip and squash in here are made up. No test says how a real robot behaves.
"""

import math
from collections.abc import Mapping
from dataclasses import replace
from datetime import date, timedelta
from pathlib import Path
from typing import Any

import numpy as np
import pytest

from frccad.core.assembly import Assembly
from frccad.core.frames import Frame
from frccad.core.part import Mirrored
from frccad.design import load_design
from frccad.generators.conveyor import grip_needed
from frccad.parts.curved_sheet import Bend, CurvedSheet
from frccad.parts.stock import Plate
from frccad.rules.field import game_piece
from frccad.sim.flow import Count, count
from frccad.sim.lane import Lane, _main, feed, fence, heap
from frccad.sim.mechanism import FIXED, Collider, Link, Mechanism, Motion, mechanism
from frccad.sim.scene import NOT_MEASURED, Feel, Measured, Piece, Scene, Squash, Surface
from frccad.sim.shapes import Box, Cylinder, corners, depth, moved, shapes_of
from frccad.units import inch

FUEL = game_piece(2026, "FUEL")
R = 5.91 * 25.4 / 2
NOTHING = Mechanism("nothing", (Link(FIXED),))
FLOOR = {"floor": Box(Frame.at(0, 0, -50), (4000, 4000, 100))}


def feel(
    wall: float = 0.35, *, grip: float = 1.0, on_ball: float = 0.4, mm: float = 10, rollers: str = ""
) -> Feel:
    """``rollers`` are the patterns of the parts that grip, with a comma between them."""
    soft = Surface(grip, Squash(30, 1.3 * mm))
    return Feel(
        squash=Squash(30, mm), bounce=0.4, friction=on_ball, measured_by=NOT_MEASURED,
        surfaces={**{p: soft for p in rollers.split(",") if p}, "*": Surface(wall)},
    )  # fmt: skip


def run(scene: Scene, seconds: float):
    pytest.importorskip("mujoco", reason="needs `uv sync --extra sim`")
    from frccad.sim.run import simulate

    return simulate(scene, seconds)


def shelf(pieces: list[Piece], **more: Any) -> Scene:
    """A floor at z=0, and a gate that looks along +X at x=1000."""
    given: dict[str, Any] = {"exit": Frame.looking((1000, 0, R), "+X"), "obstacles": FLOOR, "feel": feel()}
    return Scene(mechanism=NOTHING, pieces=pieces, **{**given, **more})


# What comes out --------------------------------------------------------------------------------------------


def test_a_piece_counts_only_when_it_goes_through_the_exit_itself() -> None:
    """The first rolls through the gate. The second is beyond its plane from the start, in a hopper above."""
    rolls, above = Piece(FUEL, (900, 0, R), (2, 0, 0)), Piece(FUEL, (1100, 0, 900))
    scene = shelf([rolls, above], exit_radius=100)
    done = run(scene, 0.5)
    assert np.isfinite(done.left).tolist() == [True, False]
    assert count(done).passed == 1
    with pytest.raises(ValueError, match=r"piece 1 starts .*exit"):
        shelf([Piece(FUEL, (900, 0, R)), Piece(FUEL, (1040, 0, R))], exit_radius=100)


def test_a_piece_that_flies_past_the_edge_of_the_exit_is_not_counted_but_mentioned() -> None:
    done = run(shelf([Piece(FUEL, (900, 300, R), (2, 0, 0))], exit_radius=100), 0.5)
    assert count(done).passed == 0
    (said,) = [n for n in done.notes if "crossed the plane of the exit" in n]
    assert "300 mm or more from its middle" in said


def table(*pieces: Piece, **more: Any) -> Scene:
    """A small table with nothing round it."""
    small = {"floor": Box(Frame.at(0, 0, -50), (400, 400, 100))}
    return shelf(list(pieces), **{"obstacles": small, "exit_radius": 100, **more})


def test_a_piece_that_fell_out_is_called_lost_and_not_jammed() -> None:
    found = count(run(table(Piece(FUEL, (0, 0, R), (3, 0, 0))), 1.5))
    # It crosses the plane of the exit far below the gate.
    assert (found.passed, len(found.lost), found.left) == (0, 1, 0)
    assert "fell or flew out somewhere else: piece 0 was gone at 0." in str(found)


def test_a_piece_that_fell_out_is_taken_away_at_once_and_the_run_goes_on() -> None:
    """It once fell on for 10 s, until its speed stopped the whole run as "impossibly fast"."""
    done = run(table(Piece(FUEL, (0, 0, R), (2, 0, 0)), Piece(FUEL, (-100, -130, R))), 12)
    (gone,) = done.lost
    assert (gone.piece, gone.touched) == (0, "floor")
    assert gone.touched_s == pytest.approx(0.1, abs=0.03)  # 200 mm at 2 m/s
    assert gone.where[0] == pytest.approx(200, abs=20)
    assert gone.touched_s < gone.at_s < 0.4
    assert np.isnan(done.where[-1, 0]).all()
    assert done.where[-1, 1, 2] == pytest.approx(R, abs=1)  # the other one still lies on the table
    assert "it last touched floor at 0.1 s, with its middle at x=" in str(gone)


def test_a_piece_that_is_only_high_up_is_not_lost() -> None:
    """It flies 5 m up, far over everything, and comes down on the table again."""
    done = run(table(Piece(FUEL, (0, 0, R), (0, 0, 10))), 2.5)
    assert np.nanmax(done.where[:, 0, 2]) > 4500
    assert done.lost == ()
    assert np.nanmin(done.where[200:, 0, 2]) < 100


def test_a_piece_that_a_moving_part_carries_away_is_not_lost() -> None:
    """The box round everything moves with the parts."""
    tray = {
        "tray": Box(Frame.at(0, 0, -5), (400, 400, 10)), "back": Box(Frame.at(-100, 0, 50), (10, 400, 100)),
    }  # fmt: skip
    slide = Link(
        "slide", FIXED, Motion("prismatic", Frame.looking((0, 0, 0), "+X")),
        colliders=tuple(Collider(n, replace(b, frame=Frame.looking((0, 0, 0), "+X").inverse() @ b.frame))
                        for n, b in tray.items()),
    )  # fmt: skip
    scene = Scene(
        mechanism=Mechanism("sled", (Link(FIXED), slide)), feel=feel(), speeds={"slide": 1000},
        pieces=[Piece(FUEL, (-15, 0, R), (1, 0, 0))],
    )  # fmt: skip
    done = run(scene, 1.5)
    assert done.lost == ()
    assert done.where[-1, 0, 0] > 1300


def test_a_run_that_went_wrong_names_the_piece_and_what_it_touched() -> None:
    from frccad.sim.run import SimulationError

    walls = {
        "left": Box(Frame.at(0, 700, 0), (4000, 100, 4000)),
        "right": Box(Frame.at(0, -700, 0), (4000, 100, 4000)),
    }
    fast = shelf([Piece(FUEL, (0, 0, 0), (0, 150, 0))], obstacles=walls, exit=None)
    with pytest.raises(SimulationError, match=r"piece 0 went 1\d\d m/s\. It last touched"):
        run(fast, 0.1)


# What the newtons are ---------------------------------------------------------------------------------------


def test_a_ball_presses_on_the_floor_with_its_weight_and_on_what_squeezes_it() -> None:
    done = run(shelf([Piece(FUEL, (0, 0, R))]), 1)
    kg = done.scene.mass_of_piece(done.scene.pieces[0]).kg
    assert done.touching(0, 0.5, 1) == {"floor": pytest.approx(kg * 9.80665, rel=0.01)}
    # Two boards 10 mm closer than the ball is wide: 30 N squashed it by 10 mm.
    boards = {n: Box(Frame.at(0, y * (R + 45), 100), (300, 100, 300)) for n, y in (("near", -1), ("far", 1))}
    held = run(shelf([Piece(FUEL, (0, 0, 100))], obstacles=boards, exit=None), 0.5).touching(0, 0.3, 0.5)
    assert held == {"near": pytest.approx(30, rel=0.02), "far": pytest.approx(30, rel=0.02)}


# A jam is never missed --------------------------------------------------------------------------------------


def gated(left: list[float], *, seconds: float = 6, fed: list[float] | None = None) -> Count:
    """The count of a run in which pieces stood still and left at these times, NaN for never."""

    start = fed or [0.0] * len(left)
    pieces = [Piece(FUEL, (300.0 * i, 0, R), when=t) for i, t in enumerate(start)]
    times = np.arange(0, seconds + 1e-9, 0.01)
    where = np.tile(np.array([p.at for p in pieces]), (len(times), 1, 1))
    where[times[:, None] >= np.nan_to_num(left, nan=math.inf)] = math.nan
    return count(recorded(pieces, times, where, left, start))


def recorded(pieces: list[Piece], times: Any, where: Any, left: Any, start: Any, **more: Any) -> Any:
    from frccad.sim.run import Run

    scene = shelf(pieces, exit=Frame.looking((9000, 0, R), "+X"), **more)
    speed = np.gradient(where, 0.01, axis=0) / 1000
    return Run(scene, times, where, speed, {}, {}, {}, np.array(start), np.array(left), lost=(), notes=())


def test_a_jam_is_the_first_word_and_the_rate_is_over_the_whole_run() -> None:
    found = gated([0.5, 0.75] + [math.nan] * 10)
    assert found.jammed
    assert found.per_second == pytest.approx(2 / 6)  # and not 1 / 0.25 s = 4 a second
    lines = str(found).splitlines()
    assert lines[0] == (
        "JAMMED: 2 of 12 pieces came through, and then nothing for the last 5.2 s. 2 in 6 s is 0.3 a second"
    )
    assert lines[1] == "left behind: 10 inside (10 of them got nowhere)"
    assert lines[5].startswith("look where they stopped: contact_sheet(run.picture(robot, at=6)")


def test_nothing_at_all_is_a_jam_and_a_run_that_was_too_short_is_not() -> None:
    assert str(gated([math.nan] * 3)).startswith("JAMMED: 0 of 3 pieces came through in 6 s")
    short = gated([*(0.5 * i for i in range(1, 11)), math.nan], seconds=5.5)
    assert not short.jammed
    assert str(short).startswith("NOT FINISHED: 10 of 11 pieces came through when the 5.5 s were over.")


def test_a_stop_that_cleared_by_itself_is_reported() -> None:
    found = gated([0.5, 0.7, 0.9, 1.1, 3.6, 3.8, 4.0])
    assert found.longest_wait_s == pytest.approx(2.5)
    assert str(found).startswith("STOPS AND STARTS: 7 of 7 pieces came through")
    assert "nothing came out once for 1 s or longer, because the next piece got nowhere" in str(found)
    assert "from 1.1 to 3.6 s, piece 4 stood still for 2.5 s" in str(found)
    assert found.look_at_s == pytest.approx(3.5)


def test_a_stop_at_the_end_like_those_that_cleared_before_is_not_yet_a_jam() -> None:
    again = gated([0.5, 0.7, 0.9, 1.1, 3.6, 3.8, math.nan])
    assert again.stopped_s == pytest.approx(2.2)
    assert again.verdict == "STOPS AND STARTS"
    assert (
        gated([0.5, 0.7, 0.9, 1.1, 3.6, 3.8, math.nan], seconds=8).verdict == "JAMMED"
    )  # 4.2 s > 1.5 x 2.5 s


# Slow is not jammed -----------------------------------------------------------------------------------------


def slow_lane(rpm: float = 60, **how: Any) -> Scene:
    """Touching balls pass at most at pi x 50.8 mm x rpm / 60 / 2 / 150 mm a second: 0.53 at 60 rpm."""
    lane = Lane(rollers=4, pitch=80, gap=136, climb_deg=0)
    balls = feed(FUEL, at=lane.frame.point((-20, R, 0)), speed_m_s=(0.1, 0, 0), **{"count": 12, **how})
    return Scene(
        mechanism=lane.mechanism(), feel=feel(rollers="roller*"), pieces=balls, exit=lane.exit,
        speeds=dict.fromkeys(lane.names, rpm),
    )  # fmt: skip


@pytest.mark.parametrize("seconds", [10.5, 11.0, 28.5])
def test_a_slow_even_flow_is_called_slow_and_never_jammed(seconds: float) -> None:
    """One ball every 2 s, like last year's indexer. No ball stands still at any time."""
    found = count(run(slow_lane(), seconds))
    assert found.verdict == "SLOW BUT STEADY", str(found)
    assert not found.jammed
    assert (found.stops, found.stuck) == ((), ())
    assert found.every_s == pytest.approx(2.1, abs=0.2)
    assert found.next_m_s == pytest.approx(
        0.075, abs=0.01
    )  # half of 0.16 m/s at the surface, and a little slip
    assert (found.left == 0) is (seconds > 28)
    said = str(found)
    assert said.startswith("SLOW BUT STEADY: ")
    assert "one every 2.1 s" in said
    assert "nothing stopped: whenever nothing came out, the next piece kept moving, at 0.07 m/s" in said
    assert "JAMMED" not in said
    assert "STOPS" not in said


def test_a_slow_feeder_is_not_blamed_on_the_mechanism() -> None:
    for seconds in (9.5, 11.5):  # the last one is still inside, and then it is out
        found = count(run(slow_lane(200, count=6, every_s=2.0), seconds))
        assert found.passed == (5 if seconds < 10 else 6)
        assert found.feeder_set_pace, str(found)
        assert found.verdict in ("", "NOT FINISHED")
        assert found.stops == ()


def test_an_even_flow_in_which_each_ball_waits_for_the_next_one_stops_and_starts() -> None:
    """Uphill past the last roller nothing drives a ball. It stands there until the next one pushes it out."""
    lane = Lane(rollers=2, pitch=85, gap=136, climb_deg=20)
    up = lane.frame.x_axis
    balls = feed(FUEL, at=lane.entry(2 * R), speed_m_s=(up[0] / 2, 0, up[2] / 2), count=6, every_s=2)
    scene = Scene(
        mechanism=lane.mechanism(), feel=feel(rollers="roller*"), pieces=balls,
        speeds=dict.fromkeys(lane.names, 300), exit=Frame.looking(lane.frame.point((85 + 140, 68, 0)), up),
    )  # fmt: skip
    found = count(run(scene, 12.5))
    assert found.verdict == "STOPS AND STARTS", str(found)
    assert not found.jammed
    for stop in found.stops:
        assert stop.stood_s > 1
        assert lane.frame.inverse().point(stop.at)[0] == pytest.approx(
            85 + 48, abs=12
        )  # at the end of its reach
        assert stop.moving == ("roller2",)
        assert "wall" in stop.touching
    assert "roller2 (under 1 N) moved against it; it pressed on wall" in str(found)


def test_a_jam_names_the_roller_that_slips_on_the_ball_and_the_wall_behind_it() -> None:
    """Rollers 140 mm apart in a steep lane: below the first one, a ball lies on nothing that drives it up."""
    lane = Lane(pitch=140)
    ways = {"roller*": Surface(0.6), "*": Surface(0.4)}
    how = Feel(squash=Squash(30, 12), bounce=0.35, friction=0.5, surfaces=ways, measured_by=NOT_MEASURED)
    scene = Scene(
        mechanism=lane.mechanism(), feel=how, exit=lane.exit, speeds=dict.fromkeys(lane.names, 900),
        pieces=feed(FUEL, at=lane.entry(2 * R), speed_m_s=(0, 0, 1.2), count=12),
    )  # fmt: skip
    found = count(run(scene, 5))
    assert found.jammed, str(found)
    first = found.stuck[0]
    assert first.moving == ("roller1",)
    assert set(first.touching) == {"roller1", "wall"}
    assert first.stood_s > 2


def test_a_motor_that_is_too_weak_is_named() -> None:
    from frccad.sim.flow import Stop

    said = str(Stop(1, 4, 2, 3, 0, (0, 0, 0), {"wall": 40.0, "roller1": 38.0}, stalled=("roller1",)))
    assert (
        "No moving part touched it; the motor could not turn roller1 (38 N); it pressed on wall (40 N)"
        in said
    )


def test_a_ball_that_creeps_although_the_others_were_quick_is_stuck_too() -> None:
    times = np.arange(0, 6.001, 0.01)
    where = np.zeros((len(times), 5, 3))
    where[:, :, 1] = 300 * np.arange(5)
    where[:, 4, 0] = 18 * times  # mm: too fast to stand still, but it gets on by less than its own size
    left = [0.2, 0.4, 0.6, 0.8, math.nan]
    for i, gone in enumerate(left[:4]):
        where[times >= gone, i] = math.nan
    found = count(recorded([Piece(FUEL, (0, 300.0 * i, 0)) for i in range(5)], times, where, left, [0.0] * 5))
    assert found.jammed
    assert found.stuck[0].moved_mm == pytest.approx(18 * 5.2, abs=1)
    assert "piece 4 got only 9" in str(found)


def test_the_row_of_balls_that_holds_an_arch_is_named() -> None:
    """Made-up pushes. A corner holds one ball harder, but only a row of balls goes from side to side."""
    pushes = {
        (0, "floor"): 50.0, (0, "back"): 45.0, (0, "piece 1"): 5.0,
        (1, "piece 0"): 5.0, (1, "floor"): 20.0, (1, "piece 2"): 22.0,
        (2, "piece 1"): 22.0, (2, "piece 3"): 24.0, (3, "piece 2"): 24.0, (3, "front"): 30.0,
    }  # fmt: skip
    walls = {n: Box(Frame.at(0, 0, -5000), (10, 10, 10)) for n in ("floor", "back", "front")}
    pieces, times = [Piece(FUEL, (0, 300.0 * i, R)) for i in range(4)], np.arange(0, 3.001, 0.01)
    where = np.tile(np.array([p.at for p in pieces]), (len(times), 1, 1))
    still = recorded(pieces, times, where, [math.nan] * 4, [0.0] * 4, obstacles=walls)
    found = count(replace(still, pushes=(pushes,) * len(times)))
    assert found.jammed
    row = ("floor", "piece 1", "piece 2", "piece 3", "front")
    assert found.arch in (row, row[::-1])
    assert found.arch_n == 20
    assert "each pressing with 20 N or more" in str(found)


def test_two_lanes_that_come_out_together_do_not_make_a_silly_rate() -> None:
    few = gated([1.0, 1.001, 1.2, 1.201])
    assert few.per_second is None  # four balls: 3 / 0.201 s would be 15 a second
    assert "too few to give a rate" in str(few)
    assert gated([1.0, 1.0]).passed == 2  # at the very same moment, and nothing after them
    many = gated([1.0, 1.001, 1.2, 1.201, 1.4, 1.401, 1.6, 1.601])
    assert many.per_second == pytest.approx(6 / 0.601)


def test_a_mechanism_whose_rollers_stand_still_is_jammed() -> None:
    lane = Lane(rollers=2, climb_deg=20)
    start = lane.frame.point((-100, R, 0))
    scene = Scene(
        mechanism=lane.mechanism(), feel=feel(), pieces=[Piece(FUEL, start)], exit=lane.exit,
        speeds=dict.fromkeys(lane.names, 0), exit_radius=100,
        obstacles={"stop": Box(lane.frame.shifted(-200, R), (20, 300, 300))},
    )  # fmt: skip
    assert count(run(scene, 1.5)).jammed


@pytest.mark.parametrize(("rpm", "slow"), [(1800, True), (100, False)])
def test_a_feeder_that_is_slower_than_the_rollers_is_named(rpm: float, slow: bool) -> None:
    """Balls start at rest one after another, and roll down a slope to the rollers: under 3 a second."""
    lane = Lane(rollers=4, climb_deg=0)
    slope = lane.frame.shifted(-lane.pitch).turned(-20)
    scene = Scene(
        mechanism=lane.mechanism(), feel=feel(rollers="roller*"), exit=lane.exit, exit_radius=200,
        pieces=feed(FUEL, at=slope.point((-400, R + 1, 0)), count=8), speeds=dict.fromkeys(lane.names, rpm),
        obstacles={"slope": Box(slope.shifted(-350, -3), (700, 6, 300))},
    )  # fmt: skip
    found = count(run(scene, 14))
    assert found.passed == 8, str(found)
    assert found.feeder_set_pace is slow
    assert ("THE FEEDER SET THIS PACE" in str(found)) is slow


# Heaps ------------------------------------------------------------------------------------------------------


def test_a_heap_fills_its_box_from_below_and_no_two_pieces_touch() -> None:
    low, high = (0.0, 0.0, 100.0), (500.0, 330.0, 900.0)
    pieces = heap(FUEL, low=low, high=high, count=20, seed=3)
    at = np.array([p.at for p in pieces])
    assert (at >= np.array(low) + R - 1e-6).all()
    assert (at <= np.array(high) - R + 1e-6).all()
    apart = np.linalg.norm(at[:, None] - at, axis=2) + np.eye(20) * 1e9
    assert apart.min() > 2 * R
    assert at[0, 2] < at[-1, 2]
    assert [p.at for p in heap(FUEL, low=low, high=high, count=20, seed=4)] != [p.at for p in pieces]


def test_a_heap_that_does_not_fit_says_how_many_would() -> None:
    with pytest.raises(ValueError, match=r"there is room for 4\. Make the box higher.*fence"):
        heap(FUEL, low=(0, 0, 0), high=(330, 330, 200), count=5)


def test_a_fence_keeps_a_heap_in_its_box() -> None:
    low, high = (0.0, 0.0, 0.0), (340.0, 340.0, 700.0)
    walls = fence(low, high)
    points = np.concatenate([corners(w) for w in walls.values()])
    assert points.min(axis=0) == pytest.approx([-6, -6, 0])
    assert points.max(axis=0) == pytest.approx([346, 346, 700])
    done = run(shelf(heap(FUEL, low=low, high=high, count=12), obstacles={**FLOOR, **walls}), 2)
    assert ((done.where[-1, :, :2] > R - 3) & (done.where[-1, :, :2] < 340 - R + 3)).all()


# True shapes ------------------------------------------------------------------------------------------------


@pytest.mark.parametrize("hand", ["as drawn", "mirrored", "mirrored twice"])
@pytest.mark.parametrize("name", ["demo_indexer", "demo_shooter"])
def test_a_ball_that_just_touches_a_curved_sheet_is_not_inside_its_simple_shapes(
    name: str, hand: str
) -> None:
    """The boards may be 0.2 mm out. One flat board for each 45 degrees stood 12 to 13 mm into the channel."""
    parts = [p.part for p in load_design(name).assembly.parts()]
    sheet = next(p for p in parts if isinstance(p, CurvedSheet))
    part = {"as drawn": sheet, "mirrored": Mirrored(base=sheet)}.get(
        hand, Mirrored(base=Mirrored(base=sheet))
    )
    boards = shapes_of(part)
    assert all(isinstance(b, Box) for b in boards)
    for along in np.linspace(5, sheet.length - 5, 60):
        middle = np.array(sheet.at(along).shifted(z=R).origin)
        middle = middle * (1, -1, 1) if hand == "mirrored" else middle
        gaps = []
        for b in boards:
            assert isinstance(b, Box)
            here, half = np.array(b.frame.inverse().point(tuple(middle))), np.array(b.size) / 2
            gaps.append(np.linalg.norm(here - np.clip(here, -half, half)))
        assert min(gaps) == pytest.approx(R, abs=0.25)
        assert depth(part, middle[None], 2 * R)[0] == pytest.approx(0, abs=0.3)


def test_a_hard_ball_leaves_the_shooter_at_the_angle_it_was_drawn_for() -> None:
    """A soft one leaves up to 11 degrees lower: it presses itself into the hood on the way round."""
    robot = load_design("demo_shooter").assembly  # for 65 degrees
    start = next(p.frame.origin for p in robot.parts() if p.path == "fuel_going_in")
    hard = Feel(
        squash=Squash(1000, 10), bounce=0.4, friction=0.4, measured_by=NOT_MEASURED,
        surfaces={"wheels/wheel*": Surface(1.0), "*": Surface(0.4)},
    )  # fmt: skip
    model = mechanism(robot)
    axis = model.place()["wheels/shaft"].origin
    shot = run(
        Scene(
            mechanism=model, feel=hard, pieces=[Piece(FUEL, start, (-2, 0, 0))], speeds={"wheels/shaft": 3500}
        ),
        0.2,
    )
    away = np.linalg.norm((shot.where[:, 0] - axis)[:, [0, 2]], axis=1)
    free = int(np.argmax(away > R + inch(2) + 40))  # the first moment well clear of the wheels
    x, _, z = shot.speed_m_s[free, 0]
    assert math.degrees(math.atan2(z, x)) == pytest.approx(65, abs=1.5)


def test_how_deep_a_ball_is_in_a_plate() -> None:
    plate = Plate(thickness=10, size=(200, 100))
    top = plate.interface("top").frame
    over = [top.point((0, 0, R - 2)), top.point((100 + 3, 0, R - 1)), top.point((0, 0, R + 5))]
    want = [2, R - math.hypot(3, R - 1), -5]
    assert depth(plate, np.array(over), 2 * R) == pytest.approx(want, abs=0.01)


def sinks(solids: Mapping[str, Any], push_n: float = 80.0, *, held: bool = False) -> float:
    """How far a ball sinks into solids with their top at z=0, under a wanted force. ``held``: by walls."""
    robot = Mechanism("solids", (Link(FIXED, colliders=tuple(Collider(n, s) for n, s in solids.items())),))
    sides = {f"side{i}": Box(Frame.at(x * (R + 50), y * (R + 50), 0), (100, 100, 600))
             for i, (x, y) in enumerate(((1, 0), (-1, 0), (0, 1), (0, -1))) if held}  # fmt: skip
    slippery = {"side*": Surface(0.001)} if held else {}
    how = Feel(
        squash=Squash(60, 10), bounce=0.3, friction=0.5, measured_by=NOT_MEASURED,
        surfaces={**slippery, "*": Surface(0.5)},
    )  # fmt: skip
    scene = Scene(mechanism=robot, feel=how, pieces=[Piece(FUEL, (0, 0, R - 5))], obstacles=sides)
    kg = scene.mass_of_piece(scene.pieces[0]).kg
    scene.gravity_m_s2 = (0.0, 0.0, -push_n / kg)
    return R - float(run(scene, 1.5).where[-1, 0, 2])


def test_one_touch_has_one_spring_however_many_solids_the_part_is_cut_into() -> None:
    """60 N squashed the ball by 10 mm between two boards, so by 5 mm on each side: 80 N gives 6.67 mm."""
    by_hand = 80 / 12

    def slab(a: float, b: float, thick: float = 100) -> Box:
        return Box(Frame.at((a + b) / 2, 0, -thick / 2), (b - a, 600, thick))

    assert sinks({"one": slab(-500, 500)}) == pytest.approx(by_hand, rel=0.01)
    assert sinks({"left": slab(-500, -10), "right": slab(-10, 500)}) == pytest.approx(by_hand, rel=0.01)
    tube = Box(Frame.at(0, 0, -28), (25, 600, 50))
    assert sinks({"sheet": slab(-500, 500, 3), "tube": tube}) == pytest.approx(by_hand, rel=0.01)
    curve = CurvedSheet(stretches=(Bend(161.5, 90),), rows=(), width=320, thickness=1.6)
    lie = Frame.looking(curve.at(curve.length / 2).origin, curve.at(curve.length / 2).z_axis, "+Z").inverse()
    boards = {f"curve{i}": moved(b, lie) for i, b in enumerate(shapes_of(curve))}
    assert sinks(boards) == pytest.approx(by_hand, rel=0.05)


def test_wheels_with_a_gap_between_them_push_with_a_spring_each() -> None:
    """The guide says so. The ball starts 5.65 mm beside each of two wheels 24 mm apart."""

    def wheels(apart: float) -> dict[str, Cylinder]:
        return {
            f"wheel{x:g}": Cylinder(Frame.looking((x, 0, -25), "+X"), 50, 12.7)
            for x in (-apart / 2, apart / 2)
        }

    deep = 80 / 2 / 12  # each takes half of the push, almost straight up
    by_hand = R - math.sqrt((R - deep) ** 2 - (12 - 12.7 / 2) ** 2)
    assert sinks(wheels(24), held=True) == pytest.approx(by_hand, rel=0.03)  # 3.6 mm
    assert sinks(wheels(16), held=True) == pytest.approx(80 / 12, rel=0.03)  # 3.3 mm of air: like one wheel


def test_a_filled_in_hollow_that_a_ball_touched_is_reported() -> None:
    """Two boards at 160 degrees have a hollow 8.8 mm deep. The simple shape fills it, and says so."""
    a = math.radians(10)
    x, y = 100 * math.cos(a), 100 * math.sin(a)
    vee = Plate(
        thickness=200, material="6061-T6", name="Vee",
        outline=((-x, y), (0, 0), (x, y), (x, -30), (-x, -30)),
    )  # fmt: skip
    a_ = Assembly("vee")
    a_.add(vee, "vee", at=Frame.looking((0, 0, 0), "-Y", "+X").shifted(z=-100))
    robot = mechanism(a_)
    done = run(Scene(mechanism=robot, feel=feel(), pieces=[Piece(FUEL, (0, 0, y + R + 1))]), 1)
    (said,) = [n for n in done.notes if "stood" in n]
    assert "the simple shape of vee stood" in said
    assert "further out than the real part" in said
    straight = run(shelf([Piece(FUEL, (0, 0, R + 1))]), 0.5)
    assert not [n for n in straight.notes if "stood" in n]


# Grip and squash --------------------------------------------------------------------------------------------


def wheels() -> Mechanism:
    at = Motion("revolute", Frame.at(0, 0, 500))
    hub = Link(
        "roller2", FIXED, at, colliders=(Collider("roller2/wheel1", Cylinder(Frame.identity(), 50, 20)),)
    )
    return Mechanism(
        "wheels", (Link(FIXED, colliders=(Collider("wall", Box(Frame.at(), (10, 10, 10))),)), hub)
    )


def scene_with(surfaces: dict[str, Surface]) -> Scene:
    return Scene(
        mechanism=wheels(), feel=replace(feel(), surfaces=surfaces), pieces=[Piece(FUEL, (0, 900, 0))],
        speeds={"roller2": 100},
    )  # fmt: skip


def test_a_pattern_that_finds_no_part_is_an_error_and_gives_the_right_one() -> None:
    with pytest.raises(ValueError, match=r"'wheel\*'.*Write '\*/wheel\*', which finds roller2/wheel1"):
        scene_with({"wheel*": Surface(1.0), "*": Surface(0.2)})


def test_a_pattern_behind_a_wider_one_is_an_error() -> None:
    with pytest.raises(ValueError, match=r"'\*/wheel\*'.*'\*'"):
        scene_with({"*": Surface(0.2), "*/wheel*": Surface(1.0)})


def test_a_scene_says_which_part_got_which_grip() -> None:
    said = scene_with({"*/wheel*": Surface(1.0), "*": Surface(0.2)}).grips()
    assert "friction 1 ('*/wheel*'): roller2/wheel1" in said
    assert "friction 0.2 ('*'): wall" in said


def test_a_measurement_names_who_how_and_the_day() -> None:
    record = Measured(who="Ana and Ben", how="luggage scale, 3 balls", on=date(2026, 12, 20))
    how = replace(feel(), measured_by=record)
    assert how.is_measured
    assert str(record) == "Ana and Ben, luggage scale, 3 balls, 2026-12-20"
    said = str(replace(gated([1.0, 1.1]), measured_by=record))
    assert "grip and squash: Ana and Ben, luggage scale, 3 balls, 2026-12-20. Check the rate" in said
    assert "TRIAL" not in said
    assert "TRIAL" in str(gated([1.0, 1.1]))


@pytest.mark.parametrize(
    "words",
    ["Team 2852", "did not measure this, 2027-01-10", "NOT_MEASURED 9 January", "NOT MEASURED", "", "2027"],
)
def test_words_alone_are_never_a_measurement(words: str) -> None:
    """Any text with a digit in it once took the warning TRIAL away."""
    with pytest.raises(
        TypeError, match=r"Measured\(who=\.\.\., how=\.\.\., on=date\(\.\.\.\)\), or NOT_MEASURED"
    ):
        replace(feel(), measured_by=words)  # type: ignore[arg-type]


@pytest.mark.parametrize(
    ("change", "said"),
    [
        ({"who": " "}, "who has measured"),
        ({"how": "2027"}, "how it was measured"),
        ({"on": "2026-12-20"}, "date\\(2027, 1, 12\\)"),
        ({"on": date.today() + timedelta(days=1)}, "is still to come"),
    ],
)
def test_a_record_with_a_gap_or_a_day_to_come_is_refused(change: dict[str, Any], said: str) -> None:
    given = {"who": "Ana", "how": "luggage scale", "on": date(2026, 12, 20), **change}
    with pytest.raises((TypeError, ValueError), match=said):
        Measured(**given)


LANE = [
    "--rpm=900", "--pitch=140", "--squash", "30", "12", "--bounce=.35", "--roller-friction=.6",
    "--wall-friction=.4", "--ball-friction=.5",
]  # fmt: skip


def test_the_lane_command_says_only_what_its_reader_can_do(tmp_path: Path, monkeypatch, capsys) -> None:
    """It has no ``run`` and no ``robot``, but it can draw the picture itself."""
    pytest.importorskip("mujoco", reason="needs `uv sync --extra sim`")
    drawn = []
    monkeypatch.setattr("frccad.viewer.contact_sheet", lambda scene, to, **_: drawn.append((scene, to)) or to)
    _main([*LANE, "--not-measured"])
    said = capsys.readouterr().out
    assert "JAMMED" in said
    assert "run.picture" not in said
    assert "look where they stopped: add --picture jam.png to this command" in said
    assert not drawn
    _main([*LANE, "--not-measured", "--picture", str(tmp_path / "jam.png")])
    assert [to.name for _, to in drawn] == ["jam-1.png", "jam-2.png", "jam-3.png"]
    assert any("piece" in p.path for p in drawn[0][0].parts())
    said = capsys.readouterr().out
    assert f"look where they stopped: {tmp_path / 'jam-1.png'}" in said
    assert f"picture: {tmp_path / 'jam-1.png'}" in said
    assert "add --picture" not in said


def test_the_lane_command_wants_three_things_about_the_measurement(capsys) -> None:
    for words in (["--measured-by", "Team 2852"], ["--measured-by", "Ana", "scale", "yesterday"], []):
        with pytest.raises(SystemExit):
            _main([*LANE, *words])
        assert "measured" in capsys.readouterr().err


# The grip that a still wall needs ---------------------------------------------------------------------------


def test_a_slippery_wall_leaves_a_ball_between_two_turning_rollers() -> None:
    """The formula gives the wall's grip at which a ball at rest halfway is drawn on."""
    size, wheel, squeeze, pitch = 2 * R, 50.8, 13.97, 92.075
    need = grip_needed(piece=size, squeeze=squeeze, wheel=wheel, spacing=pitch)
    assert need == pytest.approx(0.25, abs=0.005)
    lane = Lane(rollers=4, pitch=pitch, diameter=wheel, gap=size - squeeze, climb_deg=0)
    start = lane.frame.point((pitch / 2, R, 0))
    for wall, goes in ((0.4 * need, False), (1.1 * need, True)):
        scene = Scene(
            mechanism=lane.mechanism(), feel=feel(wall, rollers="roller*"), pieces=[Piece(FUEL, start)],
            speeds=dict.fromkeys(lane.names, 300), exit=lane.exit,
        )  # fmt: skip
        assert count(run(scene, 3)).jammed is not goes


# The demonstration ------------------------------------------------------------------------------------------

GRIPPING = "*/wheel*,*/drum*"


def modelled(**settings: str) -> tuple[Mechanism, float]:
    pytest.importorskip("mujoco", reason="needs `uv sync --extra sim`")
    robot = load_design("demo_indexer", settings).assembly
    return mechanism(robot), max(p.frame.origin[2] for p in robot.parts() if "roller4/wheel" in p.path)


@pytest.fixture(scope="module")
def indexer() -> tuple[Mechanism, float]:
    return modelled()


def pour(
    indexer: tuple[Mechanism, float], how: Feel, seed: int, floor_rpm: float = -1300, balls: int = 16,
    raised: float = 0.0,
) -> Count:  # fmt: skip
    """Drop a heap into the hopper and give it time. The box in the air is as high as the heap needs.

    ``raised`` is how much higher the hopper is than the usual 20 in.
    """
    model, top = indexer
    low, high = (-540, -160, 560 + raised), (-90, 160, 775 + raised + 165 * math.ceil(balls / 4))
    scene = Scene(
        mechanism=model, feel=how, pieces=heap(FUEL, low=low, high=high, count=balls, seed=seed),
        speeds={"roller2/shaft": 900, "floor6/shaft": floor_rpm}, obstacles=fence(low, high),
        exit=Frame.looking((226, 0, top + 20), "+Z"), exit_radius=180,
    )  # fmt: skip
    return count(run(scene, 2 + balls / 4))


def test_a_heap_empties_through_the_indexer_for_many_grips(indexer) -> None:
    """None of these numbers is measured. The guide has the whole table.

    A heap is touchy, and another computer rounds differently, so two of the fourteen may jam here.
    """
    feels = [
        feel(rollers=GRIPPING),
        feel(grip=0.4, rollers=GRIPPING),
        feel(grip=1.4, rollers=GRIPPING),
        feel(0.15, rollers=GRIPPING),
        feel(0.6, grip=0.6, on_ball=0.8, rollers=GRIPPING),
        feel(mm=20, rollers=GRIPPING),
        feel(mm=5, rollers=GRIPPING),
    ]
    found = [pour(indexer, how, seed) for how in feels for seed in (1, 2)]
    empty = [c for c in found if c.passed == 16]
    assert len(empty) >= 12, "\n\n".join(str(c) for c in found if c.left)
    assert all(c.per_second and c.per_second > 3 for c in empty)
    assert np.median([c.per_second for c in empty if c.per_second]) > 6
    assert all("TRIAL" in str(c) for c in found)


STICKY = feel(0.6, grip=1.4, on_ball=0.8, rollers=GRIPPING)
SLICK = feel(0.15, on_ball=0.15, rollers=GRIPPING)
SOFT = feel(mm=20, rollers=GRIPPING)
LOW = feel(grip=0.4, rollers=GRIPPING)
# Heaps that jammed in the first version of this design, with a still front wall and three floor rollers.
DEEP = [
    (24, STICKY, 4), (24, STICKY, 6), (24, STICKY, 8), (24, SOFT, 6), (32, LOW, 4),
    (32, LOW, 6), (32, SLICK, 2), (32, SLICK, 8), (32, STICKY, 1), (32, STICKY, 6),
]  # fmt: skip


def test_a_deep_heap_empties_as_well(indexer) -> None:
    """The first version was only ever tried with 16 balls. These ten heaps all jammed in it."""
    found = [pour(indexer, how, seed, balls=balls) for balls, how, seed in DEEP]
    empty = [c for c in found if c.passed == c.fed]
    assert len(empty) >= 8, "\n\n".join(str(c) for c in found if c.left or c.lost)
    assert np.median([c.per_second for c in empty if c.per_second]) > 6
    assert sum(len(c.lost) for c in found) == 0  # none slipped through between two rollers


def test_a_taller_hopper_empties_with_even_more_balls() -> None:
    """39 of 40 such heaps did, so one of these three may jam on another computer."""
    tall = modelled(height="28in")
    found = [pour(tall, how, 1, balls=40, raised=inch(8)) for how in (feel(rollers=GRIPPING), SLICK, SOFT)]
    assert sum(c.passed == 40 for c in found) >= 2, "\n\n".join(map(str, found))


def test_the_same_hopper_jams_when_its_floor_rollers_stand_still(indexer) -> None:
    """The planted fault for the tests above. The rollers of the front wall stop with them: one chain."""
    found = [pour(indexer, feel(rollers=GRIPPING), seed, floor_rpm=0) for seed in range(1, 7)]
    stuck = [c for c in found if c.jammed]
    assert len(stuck) >= 3
    assert all(str(c).startswith("JAMMED") and c.passed < 12 for c in stuck)
