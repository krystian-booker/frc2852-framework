"""Field elements, game pieces, AprilTags, limit overlays, and the rules as part of the check suite."""

from __future__ import annotations

import json
import math

import numpy as np
import pytest
from test_rules_robots import Block, Pin, build, circuits, provisional

from frccad.checks import load_all
from frccad.checks.context import Context
from frccad.checks.findings import Severity, run_checks
from frccad.checks.interference import find_overlaps
from frccad.core.assembly import Assembly, Joint
from frccad.core.frames import Frame
from frccad.core.part import Origin
from frccad.rules import Outcome, available_seasons, judge, judge_rule, load_season, view_of
from frccad.rules import field as fields
from frccad.rules.field import (
    FieldFileError,
    _solid,
    apriltag_frames,
    field_cad,
    field_cad_labels,
    field_element,
    game_piece,
)
from frccad.rules.overlays import season_overlays
from frccad.rules.schema import SolidRecord
from frccad.units import inch, lb
from frccad.values import MissingDataError


def size(part) -> list[float]:
    low, high = part.bounds()
    return [(b - a) / 25.4 for a, b in zip(low, high, strict=True)]


# Game pieces ------------------------------------------------------------------------------------------


def test_fuel_is_a_ball_of_the_size_and_weight_in_the_manual():
    fuel = game_piece(2026, "FUEL")
    assert size(fuel) == pytest.approx([5.91] * 3, abs=0.02)
    mass = fuel.mass_properties().mass
    assert mass.value == pytest.approx(lb(0.474))  # the middle of 0.448 to 0.500 lb
    assert "middle" in mass.note
    assert "216" in str(fuel.value("mass_average").value * 1000)  # grams, from FIRST's whitepaper


def test_coral_is_a_pipe_and_the_weight_of_algae_is_not_known(monkeypatch):
    coral = game_piece(2025, "CORAL")
    assert size(coral) == pytest.approx([4.5, 4.5, 11.875], abs=0.02)
    # A pipe 4.5 in outside and 4.0 in inside: pi/4 x (4.5^2 - 4^2) x 11.875 = 39.64 in3.
    assert coral.shape().volume / 25.4**3 == pytest.approx(39.64, abs=0.02)
    assert not game_piece(2025, "ALGAE").mass_properties().mass.known
    with pytest.raises(KeyError, match="there are: FUEL"):
        game_piece(2026, "CORAL")
    monkeypatch.setattr(fields, "load_season", lambda year: provisional())
    with pytest.raises(MissingDataError, match="shape"):
        game_piece(2027, "UNNAMED").bounds()


def test_a_ball_on_the_robot_is_not_part_of_the_robot():
    robot = build()
    robot.add(game_piece(2026, "FUEL"), "fuel", at=Frame.at(z=inch(60)))
    assert judge_rule(view_of(robot, 2026), "R104").outcome is Outcome.PASS


# Field elements ---------------------------------------------------------------------------------------


@pytest.mark.parametrize(
    ("year", "id", "expected"),
    [
        (2026, "BUMP", (44.4, 73.0, 6.513)),
        (2026, "TRENCH", (47.0, 65.65, 40.25)),
        (2026, "DEPOT", (27.0, 42.0, 1.125)),
        (2026, "TOWER", (45.2, 49.25, 78.25)),
        (2025, "BARGE", (44.0, 350.0, 39.0)),
        (2025, "REEF", (65.5, 75.63, 18.0)),  # 65.5 across flats is 65.5 / cos 30 across the points
    ],
)
def test_elements_have_the_manuals_outside_size(year, id, expected):
    element = field_element(year, id)
    assert element.origin is Origin.REFERENCE
    assert size(element) == pytest.approx(expected, abs=0.03)


def test_a_bar_that_rises_is_drawn_from_one_end_to_the_other():
    """A peg that rose 20 degrees once had to be built up from five flat prisms."""
    bar = SolidRecord.model_validate({"rod": 1.66, "ends": [[2, 0, 18], [11, 3, 21.3]]})
    shape = _solid(bar, [inch(1.66)], inch(1))
    length = math.dist(*bar.ends)
    assert shape.volume == pytest.approx(math.pi / 4 * inch(1.66) ** 2 * inch(length), rel=1e-6)
    middle = shape.center()
    assert (middle.X, middle.Y, middle.Z) == pytest.approx((inch(6.5), inch(1.5), inch(19.65)), abs=1e-3)
    assert shape.is_inside((inch(10.9), inch(2.96), inch(21.26)))
    for wrong, why in (
        ({"rod": 1}, "needs its two ends"),
        ({"rod": 1, "ends": [[0, 0, 1], [0, 0, 1]]}, "same point"),
        ({"rod": 1, "ends": [[0, 0, 1], [0, 0, 2]], "at": [0, 0, 1]}, "leave out at and along"),
        ({"sphere": 1, "ends": [[0, 0, 1], [0, 0, 2]]}, "only a rod has them"),
    ):
        with pytest.raises(ValueError, match=why):
            SolidRecord.model_validate(wrong)


def test_a_robot_under_the_trench_limit_fits_and_a_taller_one_hits_it():
    """The passage is 22.25 in high. Robots of 21.5 and 23 in on either side of that show the arm is right."""
    assert field_element(2026, "TRENCH").value("passage_height").value == pytest.approx(inch(22.25))
    for tall, hits in ((21.5, False), (23.0, True)):
        scene = Assembly("passage")
        scene.add(field_element(2026, "TRENCH"), "trench", at=Frame.identity())
        scene.add(Block(size=(20, 27, tall)), "robot", at=Frame.at(y=inch(4)))
        assert bool(find_overlaps(scene.parts())) is hits


def test_an_element_without_a_shape_still_has_its_numbers():
    with pytest.raises(MissingDataError, match="use its values"):
        field_element(2025, "PROCESSOR")
    with pytest.raises(KeyError, match="there are: HUB, BUMP"):
        field_element(2026, "REEF")


# Field CAD --------------------------------------------------------------------------------------------


@pytest.fixture
def small_field(tmp_path, monkeypatch):
    """A STEP file with two boxes, drawn with Y up as the 2025 file is, and a package that describes it."""
    from build123d import Box, Compound, Pos, export_step

    boxes = []
    for x in (100, -100):
        box = Pos(x, 10, 30) * Box(40, 20, 6)
        box.label = "GE-1: Wall"
        boxes.append(box)
    export_step(Compound(label="field", children=boxes), tmp_path / "FE-2025.STEP")
    season = load_season(2025)
    record = season.field.cad[0].model_copy(update={"sha256": fields.sha256_of(tmp_path / "FE-2025.STEP")})
    data = season.field.model_copy(update={"cad": [record]})
    altered = type(season)(season.info, list(season.rules.values()), data, season.amendments, "test")
    monkeypatch.setattr(fields, "load_season", lambda year: altered)
    return tmp_path


def test_field_cad_is_turned_into_the_field_frame(small_field):
    """In the file X is backwards, Y is up and Z is to the left. So (100, 10, 30) becomes (-100, 30, 10)."""
    assert field_cad_labels(2025, small_field)["GE-1: Wall"] == 2
    wall = field_cad(2025, "GE-1: Wall", only=1, folder=small_field)
    low, high = wall.bounds()
    assert low == pytest.approx((-120, 27, 0), abs=1e-3)
    assert high == pytest.approx((-80, 33, 20), abs=1e-3)
    low, high = field_cad(2025, "wall", folder=small_field).bounds()
    assert (low[0], high[0]) == pytest.approx((-120, 120), abs=1e-3)
    low, high = field_cad(2025, "wall", only=2, centred=True, folder=small_field).bounds()
    assert low == pytest.approx((-20, -3, 0), abs=1e-3)
    with pytest.raises(FieldFileError, match="nothing in the 2025 field CAD is named 'reef'"):
        field_cad(2025, "reef", folder=small_field).bounds()


def test_missing_or_changed_field_cad_says_what_to_do(tmp_path, monkeypatch):
    with pytest.raises(FieldFileError, match=r"Download https://firstfrc\S+STEP\.zip and save it there"):
        field_cad(2025, folder=tmp_path)
    (tmp_path / "FE-2025.STEP").write_text("another file")
    with pytest.raises(FieldFileError, match="is not the file that"):
        field_cad(2025, folder=tmp_path)
    monkeypatch.setattr(fields, "load_season", lambda year: provisional())
    with pytest.raises(FieldFileError, match="none may be published yet"):
        field_cad(2027, folder=tmp_path)


# AprilTags --------------------------------------------------------------------------------------------


def tag(id: int, at: tuple[float, float, float], turn: tuple[float, float, float, float]) -> dict:
    return {
        "ID": id,
        "pose": {
            "translation": dict(zip("xyz", at, strict=True)),
            "rotation": {"quaternion": dict(zip("WXYZ", turn, strict=True))},
        },
    }


def test_both_wpilib_layouts_put_a_tag_in_the_same_place(tmp_path):
    """Tag 1 of 2026 as WPILib publishes it in its old and its new file, metres and quaternions."""
    old, new = tmp_path / "old.json", tmp_path / "new.json"
    old.write_text(
        json.dumps(
            {
                "tags": [tag(1, (11.8779798, 7.4247756, 0.889), (0, 0, 0, 1))],
                "field": {"length": 16.541, "width": 8.069},
            }
        )
    )
    new.write_text(
        json.dumps(
            {
                "field-tags": [tag(1, (-3.6074798, -3.3902756, 0.889), (1, 0, 0, 0))],
                "field-dimensions": {"length": 16.541, "width": 8.069},
            }
        )
    )
    a, b = apriltag_frames(2026, old)[1], apriltag_frames(2026, new)[1]
    assert np.allclose(a.matrix, b.matrix, atol=0.01)
    assert np.allclose(a.origin, (-3607.48, -3390.28, 889), atol=0.01)
    assert np.allclose(a.matrix[:3, 0], (1, 0, 0), atol=1e-9)  # it looks towards the blue wall


def test_a_turned_tag_faces_the_right_way_and_a_wrong_file_is_refused(tmp_path):
    path = tmp_path / "t.json"
    half = math.sqrt(0.5)  # 90 degrees about Z
    path.write_text(json.dumps({"field-tags": [tag(5, (1, 2, 3), (half, 0, 0, half))]}))
    frame = apriltag_frames(2026, path)[5]
    assert np.allclose(frame.origin, (1000, 2000, 3000))
    assert np.allclose(frame.matrix[:3, 0], (0, 1, 0))
    path.write_text("{}")
    with pytest.raises(ValueError, match="is not a WPILib AprilTag layout"):
        apriltag_frames(2026, path)


def test_a_missing_layout_names_the_official_file(monkeypatch, tmp_path):
    monkeypatch.setattr(fields, "field_folder", lambda: tmp_path)
    with pytest.raises(FieldFileError, match=r"Download https://\S+2026-rebuilt-welded\.json"):
        apriltag_frames(2026)
    monkeypatch.setattr(fields, "load_season", lambda year: provisional())
    with pytest.raises(FieldFileError, match="None is published yet"):
        apriltag_frames(2027)


# Overlays ---------------------------------------------------------------------------------------------


def corners(overlay) -> tuple[list[float], list[float]]:
    """The overlay's box in the robot's frame, in inches."""
    ends = np.array([overlay.low, overlay.high]) @ np.eye(3)
    points = np.array([(x, y, z) for x in ends[:, 0] for y in ends[:, 1] for z in ends[:, 2]])
    world = overlay.frame.points(points) / 25.4
    return world.min(axis=0).tolist(), world.max(axis=0).tolist()


def test_overlays_sit_where_the_limits_are():
    """A frame 28 in long and 26 in wide, with the origin in the middle of it."""
    drawn = {
        o.name: corners(o)
        for o in season_overlays(build(), 2026, only=("start", "extension", "height", "bumpers"))
    }
    low, high = drawn["R104 starting height 30.00 in"]
    assert low == pytest.approx([-14, -13, 0], abs=0.01)
    assert high == pytest.approx([14, 13, 30], abs=0.01)
    low, high = drawn["R105 12.00 in over the front"]
    assert low == pytest.approx([14, -13, 0], abs=0.01)
    assert high == pytest.approx([26, 13, 30], abs=0.01)
    low, high = drawn["R105 12.00 in over the right"]
    assert low == pytest.approx([-14, -25, 0], abs=0.01)
    assert high == pytest.approx([14, -13, 30], abs=0.01)
    low, high = drawn["R403 4.00 in bumper, left"]
    assert low == pytest.approx([-14, 13, 2.5], abs=0.01)
    assert high == pytest.approx([14, 17, 5.75], abs=0.01)
    low, _ = drawn["R107 match height 30.00 in"]
    assert low == pytest.approx([-26, -25, 30], abs=0.01)


def test_a_season_without_a_limit_gets_no_box_and_an_estimate_is_labelled():
    robot = build()
    assert season_overlays(robot, 2025, only="height") == []
    assert season_overlays(robot, provisional(), only="height") == []  # nobody knows yet
    names = [o.name for o in season_overlays(robot, provisional())]
    assert all("PLANNING ESTIMATE, NOT A RULE" in n for n in names if n.startswith("EST-"))
    assert sum(n.startswith("EST-") for n in names) == 6
    with pytest.raises(ValueError, match="there are: perimeter, start"):
        season_overlays(robot, 2026, only="width")


# The check suite --------------------------------------------------------------------------------------


@pytest.fixture(scope="module", autouse=True)
def checks():
    load_all()


def results(robot, **more):
    report = run_checks(Context(robot, **more), only=["rules"])
    return {r.id: r for r in report.results}


def test_the_suite_reports_rules_by_topic_and_never_passes_a_manual_rule():
    robot = build(length=32)
    found = results(robot, season=2026, options={"circuits": circuits(robot)})
    assert found["rules.size"].outcome == "fail"
    (bad,) = [f for f in found["rules.size"].findings if f.severity is Severity.ERROR]
    assert bad.message.startswith("R104: the robot perimeter is 116.00 in")
    assert bad.data["rule"] == "R104"
    assert found["rules.motors"].outcome == "pass"
    people = found["rules.person"]
    assert people.outcome == "unresolved"
    season = load_season(2026)
    listed = {id for f in people.findings for id in f.data}
    assert listed == {r.id for r in season.rules.values() if r.how != "automatic"}
    assert all(f.message.startswith("a person must check this") for f in people.findings)
    assert found["rules.package"].outcome == "unresolved"  # nobody has compared it with the manual
    # Topics with only manual rules are not looked at, so they are not a pass either.
    assert found["rules.pneumatics"].outcome == "not_applicable"
    assert found["rules.safety"].outcome == "not_applicable"


def test_a_person_can_settle_a_manual_rule_in_the_suite():
    note = {"R202": "Ana, 2026-02-14: all edges filed"}
    before = results(build(), season=2026)["rules.person"].findings
    after = results(build(), season=2026, options={"confirmed": note})["rules.person"].findings
    left = [{id for f in found for id in f.data} for found in (before, after)]
    assert left[0] - left[1] == {"R202"}
    everything = dict.fromkeys(left[0], "Ana, 2026-05-20: checked")
    assert results(build(), season=2026, options={"confirmed": everything})["rules.person"].outcome == "pass"


def test_without_a_season_no_rule_check_claims_anything():
    assert {r.outcome for r in results(build()).values()} == {"not_applicable"}


def test_a_provisional_season_leaves_the_suite_unresolved():
    package = results(build(), season=provisional())["rules.package"]
    assert package.outcome == "unresolved"
    assert any("cannot show that a robot is legal in 2027" in f.message for f in package.findings)


def test_every_topic_in_the_data_has_a_check():
    from frccad.checks.season import TOPICS

    for year in available_seasons():
        assert {r.topic for r in load_season(year).rules.values()} <= set(TOPICS)


# The starting configuration ---------------------------------------------------------------------------


def with_turning_part(reach: float, *, around: str, home: float = 0) -> Assembly:
    """A robot with one part that turns all the way round, as a swerve module or a turret does."""
    robot = build(arm=0)
    at = Frame.at(0, 0, inch(12))
    pin = robot.add(Pin(), "axis", at=at.turned(-90, "+X") if around == "+Z" else at)
    node = robot.add(Block(size=(1, 1, reach)), "turning")
    robot.on_shaft(node["pivot"], pin["axis"], joint=Joint("spin", "revolute", -180, 180, home=home))
    del robot.configurations["starting"]
    return robot


def test_a_part_that_only_spins_inside_the_frame_needs_no_starting_pose():
    level = with_turning_part(6, around="+Z")
    assert judge(level, 2026).outcome("R104") is Outcome.PASS
    beyond = with_turning_part(20, around="+Z")  # the frame ends 13 and 14 in from the axis
    assert judge(beyond, 2026).outcome("R104") is Outcome.UNRESOLVED


def test_a_part_that_could_stand_taller_needs_a_starting_pose():
    """The part is 6 in long and pivots 12 in up, so it tops out between 12.5 and 18 in."""
    view = view_of(with_turning_part(6, around="+Y"), 2026)
    (reach,) = view.reaches
    assert reach.top == pytest.approx(inch(18), abs=inch(0.05))
    lying = with_turning_part(6, around="+Y", home=90)
    assert judge(lying, 2026).outcome("R104") is Outcome.UNRESOLVED
    lying.configure("starting", spin=90)
    assert judge(lying, 2026).outcome("R104") is Outcome.PASS
