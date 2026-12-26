"""Measurements behind the structure and whole-robot checks, against numbers worked out by hand."""

from __future__ import annotations

import math

import pytest
from test_planted_faults import CLEAR, Block, Rod, bolted_plate, check, robot

from frccad.checks.context import Context
from frccad.checks.findings import Severity
from frccad.checks.geometry import model_of
from frccad.checks.structure import _all_holes, clusters
from frccad.checks.whole_robot import masses_of, stance_of
from frccad.core.assembly import Assembly, Joint
from frccad.core.frames import Frame
from frccad.core.interfaces import Hole
from frccad.parts.stock import Plate, RectTube
from frccad.units import inch

ERROR, WARNING, INFO, UNRESOLVED = Severity.ERROR, Severity.WARNING, Severity.INFO, Severity.UNRESOLVED


# Holes ------------------------------------------------------------------------------------------------------


def test_hole_depth_is_measured_from_the_solid() -> None:
    """One wall of a 1/8 in wall tube, and right through a tube that stands 2 in high."""
    tube = RectTube(length=100)
    tube.drill("top", 20, 0, CLEAR, through="wall")
    tube.drill("top", 60, 0, CLEAR, through="all")
    a = Assembly("tube")
    a.add(tube, "tube", at=Frame.identity())
    [(_, holes)] = _all_holes(Context(a))
    assert [h.length for h in holes] == pytest.approx([inch(0.125), inch(2)], abs=0.01)


def test_open_holes_need_a_reason() -> None:
    silent = check(bolted_plate(screws=()), "structure.empty-holes").findings(WARNING)
    assert silent
    plate = Plate(thickness=3.0, size=(80, 25))
    plate.drill("top", 0, 0, CLEAR, reason="open: zip tie")
    a = Assembly("plate")
    a.add(plate, "plate", at=Frame.identity())
    report = check(a, "structure.empty-holes")
    assert not report.findings(WARNING)
    assert "open: zip tie (1)" in report.findings(INFO)[0].message


@pytest.mark.parametrize(("miss", "bad"), [(0.10, False), (0.30, True)])
def test_a_screw_allows_only_its_own_play(miss: float, bad: bool) -> None:
    """A 5.0 mm hole over a 10-32 screw (4.826 mm) leaves 0.087 mm a side: 0.17 mm for two plates."""
    found = check(bolted_plate(plate_holes=(-30, 30 + miss)), "structure.hole-alignment").findings(ERROR)
    assert bool(found) is bad
    if bad:
        assert found[0].measured == pytest.approx(miss, abs=0.01)
        assert found[0].limit == pytest.approx(5.0 - inch(0.190), abs=0.001)


def test_clusters() -> None:
    assert clusters(6, [(0, 1), (4, 5), (1, 2)]) == [[0, 1, 2], [4, 5], [3]]
    assert clusters(2, []) == [[0], [1]]


# Whole robot ------------------------------------------------------------------------------------------------


@pytest.mark.parametrize(("height", "g", "degrees"), [(350, 0.857, 40.6), (700, 0.429, 23.2)])
def test_tipping_matches_the_worked_example(height: float, g: float, degrees: float) -> None:
    """docs/research/09 section 5.15: 0.30 m from the wheel line, 0.35 and 0.70 m high."""
    [found] = check(robot(height=height), "robot.tipping").findings(WARNING)
    assert found.measured == pytest.approx(g, abs=0.001)
    assert f"({degrees:.0f} degrees of tilt)" in found.message
    assert "towards the front" in found.message or "towards the back" in found.message


@pytest.mark.parametrize(("x", "side"), [(200.0, "front"), (-200.0, "back")])
def test_tipping_names_the_right_side(x: float, side: str) -> None:
    """The heavy block moves forward (+X), so the robot tips forward."""
    [found] = check(robot(height=350, ballast_x=x), "robot.tipping").findings(WARNING)
    assert f"towards the {side}" in found.message
    assert found.measured == pytest.approx(100 / 350, abs=0.01)


def test_wheel_outline_and_a_mechanism_with_no_wheels() -> None:
    stance = stance_of(Context(robot()))
    assert stance is not None
    assert stance.feet == {"wheel0", "wheel1", "wheel2", "wheel3"}
    assert stance.edge(0, 0)[0] == pytest.approx(300, abs=4)
    assert stance_of(Context(robot(lifted=50))) is None
    in_the_air = check(robot(lifted=50), "robot.tipping", "robot.ground-clearance").results
    assert [r.outcome for r in in_the_air] == ["not_applicable", "not_applicable"]


def test_balance_follows_the_arm() -> None:
    """2 kg on a slide and 2 kg fixed: raising the slide by 100 lifts the shared centre by 50."""
    a = Assembly("slide")
    base = a.add(Block(size=(40, 40, 20), kg=2), "base", at=Frame.identity())
    cube = a.add(Block(size=(40, 40, 20), kg=2), "cube")
    a.mount(cube["bottom"], base["top"], joint=Joint("up", "prismatic", 0, 100))
    [found] = check(a, "robot.centre-of-gravity").findings(INFO)
    assert found.data["by_pose_mm"]["home"] == pytest.approx((0, 0, 20))
    assert found.data["by_pose_mm"]["home with up=100"] == pytest.approx((0, 0, 70))


def test_unknown_mass_is_listed_and_never_counted_as_zero() -> None:
    a = robot(ballast_kg=None)
    masses = masses_of(Context(a))
    assert [p.path for p, _ in masses.unknown] == ["ballast"]
    report = check(a, "robot.mass", "robot.centre-of-gravity", "robot.tipping")
    assert "ballast" in report.findings(UNRESOLVED)[0].parts
    assert not [f for f in report.findings(INFO) if "tips at" in f.message]


def test_access_that_is_clear_only_in_some_poses() -> None:
    """An arm over the battery that swings away is a warning, and the report says where it is clear."""
    a = robot()
    post = a.add(Rod(length=10), "post", at=Frame.at(-150, 0, 400))
    cover = a.add(Block(size=(20, 440, 10), kg=0), "cover")
    a.mount(cover["bottom"], post["axis"], joint=Joint("swing", "revolute", 0, 90), contact="clear")
    a.configure("open", swing=90)
    [found] = check(a, "robot.access").findings(WARNING)
    assert set(found.parts) == {"battery", "cover"}
    assert "at pose home. It is clear at open" in found.message


def test_model_is_shared_between_checks() -> None:
    context = Context(bolted_plate())
    assert model_of(context) is model_of(context)
    assert math.isclose(model_of(context).at("home")[0].frame.origin[0], 0)


def test_hole_without_a_screw_name_is_not_trusted() -> None:
    """With no screw named, the play is unknown, and the finding says so instead of guessing a size."""
    tube, plate = RectTube(length=200), Plate(thickness=3.0, size=(80, 25))
    tube.drill("top", 60, 0, Hole(6.0), through="wall")
    plate.drill("top", 0.6, 0, Hole(6.0))
    a = Assembly("plain holes")
    base, top = a.add(tube, "tube", at=Frame.identity()), a.add(plate, "plate")
    a.mount(top["bottom"], base["top"].shifted(x=60))
    [found] = check(a, "structure.hole-alignment").findings(ERROR)
    assert "neither hole says which screw it is for" in found.message
