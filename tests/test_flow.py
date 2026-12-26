"""Balls in a mechanism: a jam is never missed, the shapes are true, and the demonstration empties a heap.

The numbers for grip and squash in here are made up. No test says how a real robot behaves.
"""

import math
from collections.abc import Mapping
from dataclasses import replace
from typing import Any

import numpy as np
import pytest

from frccad.core.assembly import Assembly
from frccad.core.frames import Frame
from frccad.design import load_design
from frccad.generators.conveyor import grip_needed
from frccad.parts.curved_sheet import Bend, CurvedSheet
from frccad.parts.stock import Plate
from frccad.rules.field import game_piece
from frccad.sim.lane import Count, Lane, count, feed, fence, heap
from frccad.sim.mechanism import FIXED, Collider, Link, Mechanism, Motion, mechanism
from frccad.sim.scene import NOT_MEASURED, Feel, Piece, Scene, Squash, Surface, is_measured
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


def test_a_piece_that_fell_out_is_called_lost_and_not_jammed() -> None:
    small = {"floor": Box(Frame.at(0, 0, -50), (400, 400, 100))}
    found = count(run(shelf([Piece(FUEL, (0, 0, R), (3, 0, 0))], obstacles=small, exit_radius=100), 1.5))
    # It crosses the plane of the exit far below the gate, and falls for ever.
    assert (found.passed, found.lost, found.left) == (0, 1, 0)
    assert "1 fell or flew out somewhere else" in str(found)


# A jam is never missed --------------------------------------------------------------------------------------


def gated(left: list[float], *, seconds: float = 6, fed: list[float] | None = None) -> Count:
    """The count of a run in which pieces left at these times, NaN for never."""
    from frccad.sim.run import Run

    start = fed or [0.0] * len(left)
    pieces = [Piece(FUEL, (300.0 * i, 0, R), when=t) for i, t in enumerate(start)]
    times = np.arange(0, seconds + 1e-9, 0.01)
    still = np.array([p.at for p in pieces])
    scene = shelf(pieces, exit=Frame.looking((9000, 0, R), "+X"))
    where, speed = np.tile(still, (len(times), 1, 1)), np.zeros((len(times), len(left), 3))
    return count(
        Run(scene, times, where, speed, {}, {}, {}, np.array(start), np.array(left), lost=(), notes=())
    )


def test_a_jam_is_the_first_word_and_the_rate_is_over_the_whole_run() -> None:
    found = gated([0.5, 0.75] + [math.nan] * 10)
    assert found.jammed
    assert found.per_second == pytest.approx(2 / 6)  # and not 1 / 0.25 s = 4 a second
    lines = str(found).splitlines()
    assert lines[0] == (
        "JAMMED: 2 of 12 pieces came through, and then nothing for the last 5.2 s. 2 in 6 s is 0.3 a second"
    )
    assert lines[1] == "left behind: 10 inside"
    assert lines[2].startswith("look where they stopped: contact_sheet(run.picture(robot, at=6)")


def test_nothing_at_all_is_a_jam_and_a_run_that_was_too_short_is_not() -> None:
    assert str(gated([math.nan] * 3)).startswith("JAMMED: 0 of 3 pieces came through in 6 s")
    short = gated([*(0.5 * i for i in range(1, 11)), math.nan], seconds=5.5)
    assert not short.jammed
    assert str(short).startswith("NOT FINISHED: 10 of 11 pieces came through when the 5.5 s were over.")


def test_a_stop_that_cleared_by_itself_is_reported() -> None:
    found = gated([0.5, 0.7, 0.9, 1.1, 3.6, 3.8, 4.0])
    assert found.longest_wait_s == pytest.approx(2.5)
    assert "STUCK FOR A WHILE: longest wait for the next one: 2.50 s, from 1.1 to 3.6 s" in str(found)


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


@pytest.mark.parametrize("name", ["demo_indexer", "demo_shooter"])
def test_a_ball_that_just_touches_a_curved_sheet_is_not_inside_its_simple_shapes(name: str) -> None:
    """The boards may be 0.2 mm out. One flat board for each 45 degrees stood 12 to 13 mm into the channel."""
    parts = [p.part for p in load_design(name).assembly.parts()]
    sheet = next(p for p in parts if isinstance(p, CurvedSheet))
    boards = shapes_of(sheet)
    assert all(isinstance(b, Box) for b in boards)
    for along in np.linspace(5, sheet.length - 5, 60):
        middle = np.array(sheet.at(along).shifted(z=R).origin)
        gaps = []
        for b in boards:
            assert isinstance(b, Box)
            here, half = np.array(b.frame.inverse().point(tuple(middle))), np.array(b.size) / 2
            gaps.append(np.linalg.norm(here - np.clip(here, -half, half)))
        assert min(gaps) == pytest.approx(R, abs=0.25)
        assert depth(sheet, middle[None], 2 * R)[0] == pytest.approx(0, abs=0.3)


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


def sinks(solids: Mapping[str, Any], push_n: float = 80.0) -> float:
    """How far a ball sinks into solids whose top is at z=0, with a wanted force on it."""
    robot = Mechanism("solids", (Link(FIXED, colliders=tuple(Collider(n, s) for n, s in solids.items())),))
    how = Feel(
        squash=Squash(60, 10),
        bounce=0.3,
        friction=0.5,
        surfaces={"*": Surface(0.5)},
        measured_by=NOT_MEASURED,
    )
    scene = Scene(mechanism=robot, feel=how, pieces=[Piece(FUEL, (0, 0, R - 5))])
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


@pytest.mark.parametrize(
    ("words", "measured"),
    [
        ("Ana and Ben, luggage scale, 2027-01-12", True),
        ("Ana, luggage scale, 12 January", True),
        (NOT_MEASURED, False),
        ("not measured", False),
        ("Not measured yet, 2027-01-12", False),
        ("guess, 2027", False),
        ("made up 2026-12-20", False),
        ("Ana", False),
        ("?", False),
    ],
)
def test_only_a_record_with_a_date_counts_as_measured(words: str, measured: bool) -> None:
    assert is_measured(words) is measured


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

GRIPPING = "*/wheel*,floor*/drum*"


@pytest.fixture(scope="module")
def indexer() -> tuple[Mechanism, float]:
    pytest.importorskip("mujoco", reason="needs `uv sync --extra sim`")
    robot = load_design("demo_indexer").assembly
    return mechanism(robot), max(p.frame.origin[2] for p in robot.parts() if "roller4/wheel" in p.path)


def pour(indexer: tuple[Mechanism, float], how: Feel, seed: int, floor_rpm: float = -1300) -> Count:
    model, top = indexer
    low, high = (-540, -160, 560), (-90, 160, 1300)
    scene = Scene(
        mechanism=model, feel=how, pieces=heap(FUEL, low=low, high=high, count=16, seed=seed),
        speeds={"roller2/shaft": 900, "floor3/shaft": floor_rpm}, obstacles=fence(low, high),
        exit=Frame.looking((226, 0, top + 20), "+Z"), exit_radius=180,
    )  # fmt: skip
    return count(run(scene, 6))


def test_a_heap_empties_through_the_indexer_for_many_grips(indexer) -> None:
    """None of these numbers is measured. About 1 start in 50 does jam: the guide has the whole table.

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


def test_the_same_hopper_jams_when_its_floor_rollers_stand_still(indexer) -> None:
    """The planted fault for the test above: an arch between the front wall and the floor."""
    found = [pour(indexer, feel(rollers=GRIPPING), seed, floor_rpm=0) for seed in range(1, 7)]
    stuck = [c for c in found if c.jammed]
    assert len(stuck) >= 3
    assert all(str(c).startswith("JAMMED") and c.passed < 12 for c in stuck)
