"""The swerve drivetrain generator, against sizes worked out by hand and the framework's own checks.

Hand numbers for a 27.5 in square frame: each steering axis is 2.625 in inside the frame, so the wheelbase is
22.25 in, and the rails start 4.25 in from each corner, so they are 19.0 in long.
"""

import math
from dataclasses import replace
from textwrap import dedent
from typing import Any

import numpy as np
import pytest

from frccad.checks.findings import Severity
from frccad.checks.interference import find_overlaps, intended_contacts
from frccad.checks.suite import validate
from frccad.core.assembly import Assembly
from frccad.core.frames import Frame
from frccad.core.geometry import mesh
from frccad.core.part import Mirrored
from frccad.design import load_design
from frccad.generators import bumpers as bumpers_module
from frccad.generators import drive_wiring
from frccad.generators import drivetrain as drivetrain_module
from frccad.generators.bumpers import BumperRules, TeeNut, bumpers
from frccad.generators.drivetrain import SwerveDrivetrain, perimeter_margin, swerve_drivetrain
from frccad.generators.electronics import (
    Spot,
    cable,
    electronics_plate,
    electronics_tray,
    fasten_devices,
    radio_mast,
    where_in,
)
from frccad.generators.fastening import rivet
from frccad.generators.sensor_mounts import sensor_bracket
from frccad.parts.electrical import PDH, BatteryConnector, MainBreaker, Wire, device
from frccad.parts.fasteners import BlindRivet, Nut, Screw
from frccad.parts.sensors import LimitSwitch
from frccad.parts.spacers import Spacer
from frccad.parts.stock import Plate, RectTube
from frccad.rules import judge, load_season
from frccad.rules.engine import Outcome
from frccad.team.profile import Accuracy, load_profile
from frccad.units import inch, to_inch
from frccad.values import MissingDataError

SIDE = inch(27.5)
VORTEX = "rev.neo-vortex"


@pytest.fixture(scope="module")
def rules() -> BumperRules:
    return BumperRules.from_season(load_season(2026))


@pytest.fixture(scope="module")
def drive(rules) -> SwerveDrivetrain:
    return swerve_drivetrain(length=SIDE, width=SIDE, ratio="L2", motor=VORTEX, bumper_rules=rules)


def _clashes(design) -> list:
    """Overlaps that are not a screw in its thread."""
    return [o for o in find_overlaps(design.parts(), intended=intended_contacts(design)) if not o.intended]


def _at(drive, name):
    return tuple(to_inch(v) for v in drive.interface(name).frame.origin)


# Layout ---------------------------------------------------------------------------------------------------


def test_main_sizes(drive):
    assert to_inch(drive.wheelbase) == pytest.approx(22.25, abs=0.002)
    assert to_inch(drive.track) == pytest.approx(22.25, abs=0.002)
    for name in ("front", "back", "left", "right"):
        rail = drive.find(f"{name}_rail").item
        assert isinstance(rail, RectTube)
        assert to_inch(rail.length) == pytest.approx(19.0, abs=0.002)
    low = min(p.frame.point((0, 0, p.part.bounds()[0][2]))[2] for p in drive.parts() if "wheel" in p.path)
    assert low == pytest.approx(0, abs=0.01)


def _bolts(d) -> set[float]:
    """X of the bumper bolt holes in the side rails, in inches on the robot."""
    out = set()
    for name in ("left_rail", "right_rail"):
        rail = d.nodes[name]
        face = d.locate(rail) @ rail.item.interface("left").frame
        holes = [h for h in rail.item.holes if h.reason == "bumper bolt"]
        assert len(holes) == 2, name
        out |= {round(to_inch(face.point((h.x, h.y, 0))[0]), 3) for h in holes}
    return out


@pytest.mark.parametrize(
    ("length", "cross", "battery"),
    [(28, (-5, 4), -0.5), (32, (-6, 7), 0.5), (32, (-7, 5), -1), (30, (-5, 6), 0.5), (30, (-6, 5), -0.5)],
)
def test_bumper_bolts_miss_both_crossmembers(rules, length, cross, battery):
    """A crossmember is 1 in wide. A 1/4-20 nut is 7/16 in across, and a socket on it about 5/8 in."""
    d = swerve_drivetrain(
        length=inch(length), width=inch(27), ratio="L2", motor=VORTEX, bumper_rules=rules,
        crossmembers=(inch(cross[0]), inch(cross[1])), battery_at=(inch(battery), 0),
    )  # fmt: skip
    for bolt in _bolts(d):
        for middle in cross:
            assert abs(bolt - middle) - 0.5 > 5 / 16, (bolt, middle)


def test_the_margin_for_saw_cuts_comes_from_the_team_profile():
    """By hand: 0.8 mm for the saw and 2 x 0.3 mm for two drill guides on each of four sides."""
    assert perimeter_margin() == pytest.approx(5.6)
    team = load_profile()
    saw = team.accuracy[Accuracy.SAW].model_copy(update={"value": 2.0})
    worse = team.model_copy(update={"accuracy": {**team.accuracy, Accuracy.SAW: saw}})
    assert perimeter_margin(worse) == pytest.approx(10.4)


@pytest.mark.parametrize("name", ["drive_base", "demo_drivetrain", "demo_robot"])
def test_the_ready_made_frames_stay_legal_when_the_saw_is_off(name):
    """R104 of 2026 allows 110 in. These were 27.5 in square, which is 110.00 in with nothing to spare."""
    robot = load_design(name, {"season": "2026"}).assembly
    base = robot if isinstance(robot, SwerveDrivetrain) else robot.nodes["drivetrain"].item
    assert isinstance(base, SwerveDrivetrain)
    assert 2 * (base.length + base.width) + perimeter_margin() <= inch(110)


def test_the_example_of_the_module_is_legal_and_works():
    """It was 28 in square, over the limit of the season it loads, and showed no way to fasten a part."""
    robot = Assembly("example")
    bracket = Plate(thickness=inch(0.125), size=(inch(4), inch(1)), material="6061-t6", part_id="X-1")
    seen: dict[str, Any] = {"robot": robot, "bracket": bracket, "Frame": Frame}
    exec(_example(drivetrain_module), seen)
    drive = seen["drive"]
    assert 2 * (drive.length + drive.width) + perimeter_margin() <= inch(110)
    assert len(bracket.holes) == 2
    report = validate(robot, only=["fastening", "geometry.interference"])
    assert not report.findings(Severity.ERROR)
    assert f"length=inch({to_inch(drive.length):g}), width=inch({to_inch(drive.width):g})" in _example(
        bumpers_module
    )


def _example(module) -> str:
    """The indented block at the top of a module's docstring."""
    start = module.__doc__.index("\n    ") + 1
    end = module.__doc__.index("\n\n**" if module is drivetrain_module else "\n\n``", start)
    return dedent(module.__doc__[start:end])


def test_a_design_can_choose_where_the_front_bumper_bolts_go(rules):
    size = {"length": inch(27.5), "width": inch(27.5), "ratio": "L2", "motor": "rev.neo-vortex"}
    unit = swerve_drivetrain(**size, bumper_rules=rules, front_bolts=(-90, 90))
    ends = [at for at in unit.bumper_screws if abs(at[0]) > abs(at[1])]
    assert sorted(round(y) for x, y, _ in ends if abs(y) < 100) == [-90, -90, 90, 90]
    with pytest.raises(ValueError, match="too close to a module"):
        swerve_drivetrain(**size, bumper_rules=rules, front_bolts=(-200, 200))


def test_bumper_bolts_stay_clear_of_a_battery_beside_the_rail(rules):
    """In a 24 in square the battery lies across, 3.5 in wide in X, and here it is against the left rail."""
    asked: dict[str, Any] = {"length": inch(24), "width": inch(24), "ratio": "L2", "motor": VORTEX}
    with pytest.raises(ValueError, match="no room on the side rails for the bumper bolts"):
        swerve_drivetrain(**asked, battery_at=(0.0, inch(5.2)), bumper_rules=rules)


@pytest.mark.parametrize(("length", "width"), [(26, 26), (26, 32), (26.5, 28), (23.5, 19.5)])
def test_a_short_frame_gets_its_battery_across_the_robot(length, width):
    """The tray is 7.63 x 3.53 in, and in a 26 in frame there are only 7.06 in between the crossmembers."""
    d = swerve_drivetrain(length=inch(length), width=inch(width), ratio="L2", motor=VORTEX)
    battery = next(p for p in d.parts() if p.part.catalog_id == "enersys.np18-12")
    low, high = _world_box(battery)
    assert to_inch(high[0] - low[0]) == pytest.approx(3.0, abs=0.1)
    assert to_inch(high[1] - low[1]) == pytest.approx(7.1, abs=0.2)
    assert any("across the robot" in n for n in d.notes)
    assert _clashes(d) == []


@pytest.mark.parametrize("pan", [0.125, 0.25, 0.375])
def test_ground_clearance_is_under_the_lowest_screw(pan):
    """The rails' undersides are 1.75 in up. Below the pan hang a #10 washer, a nut and the screw's end."""
    d = swerve_drivetrain(length=SIDE, width=SIDE, ratio="L2", motor=VORTEX, pan_thickness=inch(pan))
    path, height = d.lowest
    assert height == d.ground_clearance
    assert path.startswith("battery_box_mount_screw")
    # Nut 0.25 in, washer 0.05 in and at least one thread, and less than the 1/8 in steps of screws more.
    assert 0.30 < 1.75 - pan - to_inch(height) < 0.50
    [seen] = validate(d, only=["robot.ground-clearance"]).results
    assert f"({to_inch(height):.2f} in)" in seen.findings[0].message


def test_a_long_frame_keeps_its_length_along_x():
    d = swerve_drivetrain(length=inch(30), width=inch(25), ratio="L1", motor="rev.neo-v1-1")
    assert to_inch(d.wheelbase) == pytest.approx(24.75, abs=0.002)
    assert to_inch(d.track) == pytest.approx(19.75, abs=0.002)
    # The rails' outer faces are the frame's outside.
    assert _at(d, "front_outside")[0] == pytest.approx(15.0, abs=0.002)
    assert _at(d, "right_outside")[1] == pytest.approx(-12.5, abs=0.002)
    assert _at(d, "left_inside")[1] == pytest.approx(11.5, abs=0.002)
    assert _clashes(d) == []


def test_the_four_modules_are_turned_and_not_mirrored(drive):
    """Turning the front left module a quarter turn about the middle must give the next one, motors too."""
    assert not any(isinstance(p.part, Mirrored) for p in drive.parts())
    parts = {p.path: p for p in drive.parts()}
    for one, two in (("fl", "bl"), ("bl", "br"), ("br", "fr"), ("fr", "fl")):
        for what in ("body", "drive/motor", "steer/motor"):
            a, b = parts[f"{one}/{what}"].frame, parts[f"{two}/{what}"].frame
            x, y, z = a.point((10, 20, 30))
            assert b.point((10, 20, 30)) == pytest.approx((-y, x, z), abs=1e-6), (one, two, what)
    keys = {parts[f"{c}/body"].part.key for c in ("fl", "bl", "br", "fr")}
    assert len(keys) == 1  # one part to buy, four times


def test_every_wheel_points_forward_at_home(drive):
    for p in drive.parts():
        if p.path.endswith("/wheel"):
            assert p.frame.direction((1, 0, 0)) == pytest.approx((1, 0, 0), abs=1e-9), p.path


def test_exposed_faces_look_the_right_way(drive):
    ways = {
        "front_outside": (1, 0, 0), "front_inside": (-1, 0, 0), "back_outside": (-1, 0, 0),
        "left_outside": (0, 1, 0), "right_outside": (0, -1, 0), "right_inside": (0, 1, 0),
        "front_top": (0, 0, 1), "pan_top": (0, 0, 1), "crossmember_front_top": (0, 0, 1),
    }  # fmt: skip
    for name, way in ways.items():
        assert drive.interface(name).frame.z_axis == pytest.approx(way, abs=1e-9), name
    assert _at(drive, "fl_axis")[:2] == pytest.approx((11.125, 11.125), abs=0.002)
    assert _at(drive, "br_axis")[:2] == pytest.approx((-11.125, -11.125), abs=0.002)


def test_free_areas_are_free(drive):
    """A 50 mm high box over each area, 1 mm smaller all round, must touch nothing."""
    for name, area in drive.areas.items():
        assert min(area.size) > inch(4), name
        z = drive.interface("pan_top").frame.origin[2]
        for p in drive.parts():
            low, high = _world_box(p)
            apart = (
                high[0] <= area.centre[0] - area.size[0] / 2 + 1
                or low[0] >= area.centre[0] + area.size[0] / 2 - 1
                or high[1] <= area.centre[1] - area.size[1] / 2 + 1
                or low[1] >= area.centre[1] + area.size[1] / 2 - 1
                or high[2] <= z + 4  # rivet heads and washers under the pan
                or low[2] >= z + 50
            )
            assert apart, (name, p.path)


def _world_box(p):
    low, high = p.part.bounds()
    corners = [p.frame.point((x, y, z)) for x in (low[0], high[0]) for y in (low[1], high[1])
               for z in (low[2], high[2])]  # fmt: skip
    return [min(c[i] for c in corners) for i in range(3)], [max(c[i] for c in corners) for i in range(3)]


# Joints ---------------------------------------------------------------------------------------------------


def test_nothing_overlaps_and_every_join_is_true(drive):
    assert _clashes(drive) == []
    assert len(drive.joins) > 150
    for join in drive.joins:
        distance, angle = drive.claim_error(join)
        assert distance < 0.01, join
        assert angle < 0.01, join


def test_rail_holes_match_the_modules(drive):
    """Six holes in every rail for the modules, 0.25, 1.25 and 2.25 in from each end, on the middle line."""
    for name in ("front", "back", "left", "right"):
        rail = drive.find(f"{name}_rail").item
        assert isinstance(rail, RectTube)
        holes = [h for h in rail.holes if h.reason == "swerve module"]
        assert sorted(to_inch(h.x) for h in holes) == pytest.approx([0.25, 1.25, 2.25, 16.75, 17.75, 18.75])
        assert all(abs(h.y) < 1e-6 and h.through == "all" for h in holes)


def test_a_printed_guide_is_good_enough_for_the_holes_of_the_modules(drive):
    """0.201 in, as SDS's CAD file has it, forgives 0.14 mm. A guide is good to 0.30 mm."""
    guide = load_profile().accuracy[Accuracy.GUIDE].value
    spacers = [p.part for p in drive.parts() if "_sleeve_x" in p.path or "_sleeve_y" in p.path]
    for side in ("front", "left", "back", "right"):
        rail = drive.find(f"{side}_rail").item
        holes = [h for h in rail.holes if h.reason == "swerve module"]
        assert len(holes) == 6
        for h in holes:
            room = (h.hole.diameter - 4.826) / 2
            assert room > guide
            # The spacer in the tube still stands on metal all round, also when the hole is off.
            assert min(s.outside_diameter for s in spacers) / 2 - h.hole.diameter / 2 - room > 1.5
            assert min(h.x, rail.length - h.x) - h.hole.diameter / 2 > 3.5
    assert any("7/32 in. SDS's CAD file shows 0.201 in" in str(n) for n in drive.notes)


def test_fasteners_are_the_ones_a_shop_would_use(drive):
    parts = drive.parts()
    frame = [p.part for p in parts if "_screw_x" in p.path or "_screw_y" in p.path]
    assert len(frame) == 24  # six for each module
    assert all(isinstance(s, Screw) and s.thread == "10-32" and s.length == inch(2.5) for s in frame)
    assert sum(isinstance(p.part, BlindRivet) for p in parts) > 40


def test_a_bracket_rivets_onto_an_exposed_rail_face():
    d = swerve_drivetrain(length=SIDE, width=SIDE, ratio="L2", motor=VORTEX)
    plate = d.add(Plate(thickness=inch(0.25), size=(60, 60)), "bracket")
    top = d.nodes["left_rail"]["top"]
    d.mount(plate["bottom"], top.shifted(inch(9.5), 0))
    made = rivet(d, plate["top"], [d.nodes["left_rail"]], points=[(-20, 0), (20, 0)])
    assert len(made.fasteners) == 2
    assert _clashes(d) == []


def _on_a_face(face: str, x: float, length: float, rules: BumperRules) -> list:
    """Clashes when a 1 in high block is riveted on a face, with its middle at ``x``."""
    d = swerve_drivetrain(length=SIDE, width=SIDE, ratio="L2", motor=VORTEX, bumper_rules=rules)
    tube = d.exposed[face].node
    foot = d.add(Plate(thickness=inch(0.125), size=(length, inch(0.9))), "foot")
    d.mount(foot["bottom"], d.exposed[face].shifted(x=x))
    ends = [(-length / 2 + inch(0.3), 0), (length / 2 - inch(0.3), 0)]
    rivet(d, foot["top"], [tube], points=ends)
    block = d.add(Plate(thickness=inch(0.7), size=(length, inch(0.9)), cutouts=()), "block")
    d.mount(block["bottom"], foot["top"], gap=inch(0.17))  # over the heads of the rivets
    return _clashes(d)


def test_free_stretches_of_the_frame_are_free(drive, rules):
    assert {f"{r}_{f}" for r in ("front", "back", "left", "right") for f in ("top", "inside", "outside")} <= {
        *drive.faces
    }
    for face in ("left_top", "front_inside", "crossmember_front_outside"):
        for low, high in drive.free(face):
            assert _on_a_face(face, (low + high) / 2, high - low - 1, rules) == [], face
    assert drive.free("left_outside") == []  # the bumpers are there
    # Hand check: the crossmembers are at +-4.78 in and the rail starts at -9.5, so their gussets are around
    # 4.7 and 14.3 in along it, and the middle is free.
    [(low, high)] = drive.free("left_top")
    assert (low + high) / 2 == pytest.approx(inch(9.5), abs=1)
    assert inch(5) < low < inch(7)


def test_a_place_that_is_not_free_really_is_taken(drive, rules):
    [(low, _)] = drive.free("left_top")
    clashes = _on_a_face("left_top", low - inch(1), inch(1.5), rules)
    assert any("gusset" in o.a + o.b for o in clashes)


def test_more_room_leaves_less_that_is_free(drive):
    """A bolt right through the rail meets the bumper sleeves, which a rivet in its top does not."""

    def total(**room) -> float:
        return sum(b - a for a, b in drive.free("front_top", **room))

    assert total() > total(inside=inch(1.9)) > 0
    with pytest.raises(ValueError, match="left_top"):
        drive.free("top_left")


def test_the_drivetrain_tells_where_to_mount_things(drive):
    text = drive.describe()
    low, high = drive.free("left_top")[0]
    line = next(row for row in text.splitlines() if row.strip().startswith("left_top"))
    assert f"{to_inch(low):.2f} to {to_inch(high):.2f}" in line
    assert "runs +X" in line
    assert "looks +Z" in line
    assert all(f"area_{name}" in text for name in drive.areas)
    assert f"{to_inch(drive.bumper_screws[0][0]):.2f}" in text


# Refusals -------------------------------------------------------------------------------------------------


@pytest.mark.parametrize(
    ("change", "message"),
    [
        ({"length": inch(16)}, "too small"),
        ({"length": inch(23.4)}, "at least 23.5 in long and 19.5 in wide"),
        ({"width": inch(19.4)}, "at least 23.5 in long and 19.5 in wide"),
        ({"crossmembers": (inch(-9), inch(9))}, "gusset would hit a module"),
        ({"crossmembers": (inch(3), inch(-3))}, r"\(back, front\)"),
        ({"battery_at": (0.0, inch(11))}, "side rail"),
        ({"battery_at": (inch(3), 0.0)}, "crossmembers"),
        ({"motor": "rev.neo-2-0"}, "does not document"),
        ({"ratio": "L9"}, "L1"),
    ],
)
def test_layouts_that_cannot_be_built_are_refused(change, message):
    asked: dict[str, Any] = {"length": SIDE, "width": SIDE, "ratio": "L2", "motor": VORTEX} | change
    with pytest.raises((ValueError, KeyError), match=message):
        swerve_drivetrain(**asked)


# Bumpers and rules ----------------------------------------------------------------------------------------


def test_bumper_limits_are_the_2026_manuals(rules):
    """2026 manual, R405: the bumper zone is from 2.5 in to 5.75 in above the floor."""
    assert to_inch(rules.zone_bottom) == pytest.approx(2.5)
    assert to_inch(rules.zone_top) == pytest.approx(5.75)


def test_limits_that_are_only_our_estimates_are_not_taken_for_rules(rules):
    """FIRST had published no bumper numbers for 2027 when its season package was written."""
    season = load_season(2027)
    with pytest.raises(MissingDataError, match=r"EST-R405.*allow_estimates=True"):
        BumperRules.from_season(season)
    planned = BumperRules.from_season(season, allow_estimates=True)
    assert "EST-R405" in planned.estimates
    asked: dict[str, Any] = {
        "length": SIDE, "width": SIDE, "front_bolts": [0.0], "side_bolts": [inch(6)], "bolt_height": inch(4),
    }  # fmt: skip
    pair = bumpers(**asked, rules=planned)
    assert any("PLANNING ESTIMATE, NOT A RULE" in n for n in pair.notes)
    boards = [p.part.description for p in pair.parts() if "board" in p.part.description]
    assert len(boards) == 6
    assert all("DO NOT CUT" in b for b in boards)
    official = bumpers(**asked, rules=rules)
    assert rules.estimates == ()
    assert not any(
        "ESTIMATE" in t for t in (*official.notes, *(p.part.description for p in official.parts()))
    )


def test_bumpers_cover_the_zone_and_go_all_the_way_round(drive, rules):
    foam = [_world_box(p) for p in drive.parts() if "bumper_padding" in p.tags]
    assert max(low[2] for low, _ in foam) <= rules.zone_bottom + 1e-6
    assert min(high[2] for _, high in foam) >= rules.zone_top - 1e-6
    for axis in (0, 1):
        assert min(low[axis] for low, _ in foam) == pytest.approx(-max(high[axis] for _, high in foam))
    # Look in from outside at 72 directions, half way up the zone: foam everywhere but the two gaps.
    z = (rules.zone_bottom + rules.zone_top) / 2
    missed = [a for a in range(0, 360, 5) if not _hits(foam, a, z)]
    assert set(missed) <= {90, 270}


def _hits(boxes, angle: float, z: float) -> bool:
    for r in range(300, 700, 4):
        x, y = r * math.cos(math.radians(angle)), r * math.sin(math.radians(angle))
        if any(lo[0] <= x <= hi[0] and lo[1] <= y <= hi[1] and lo[2] <= z <= hi[2] for lo, hi in boxes):
            return True
    return False


def test_bumpers_that_break_a_limit_are_refused(rules):
    asked: dict[str, Any] = {
        "length": SIDE, "width": SIDE, "rules": rules, "front_bolts": [0.0], "side_bolts": [inch(6)],
        "bolt_height": inch(4),
    }  # fmt: skip
    with pytest.raises(ValueError, match="depth of hard parts"):
        bumpers(**asked, gap=inch(0.7))
    asked["side_bolts"] = [-inch(6)]
    with pytest.raises(ValueError, match="between the split and the front"):
        bumpers(**asked)


def _slid(design, half: str, way: int, distance: float, *, with_screws: bool = False) -> list:
    """The robot with one bumper half moved straight away from it, after its screws came out."""
    out = []
    for p in design.parts():
        if p.path.startswith(f"bumpers/{half}/"):
            out.append(replace(p, frame=Frame.at(way * distance) @ p.frame))
        elif with_screws or not p.path.startswith(f"{half}_bumper_screw"):
            out.append(p)
    return find_overlaps(out, intended=intended_contacts(design))


@pytest.mark.parametrize(("half", "way"), [("front", 1), ("back", -1)])
def test_a_bumper_half_slides_off_when_its_screws_are_out(drive, half, way):
    """What the bumpers have to do between matches. With the screws in, the side boards must not let go."""
    for distance in (3, 10, 30, 100, 300):
        assert [o for o in _slid(drive, half, way, distance) if not o.intended] == [], distance
    held = [o for o in _slid(drive, half, way, 10, with_screws=True) if not o.intended]
    assert any("bumper_screw" in o.a + o.b for o in held)


def test_bumper_screws_come_from_inside_and_reach_their_tee_nuts(drive):
    """By hand: a 1 in rail, a 1/4 in gap and a 3/4 in board are 2 in, so a 2 in screw stays in the wood."""
    screws = [p for p in drive.parts() if isinstance(p.part, Screw) and "bumper" in p.path]
    assert len(screws) == len(drive.bumper_screws) == 8
    for p in screws:
        assert isinstance(p.part, Screw)
        x, y, z = p.frame.origin
        assert max(abs(x), abs(y)) < SIDE / 2 - inch(1)  # the head is inside the frame
        assert to_inch(p.part.length) == 2
        assert to_inch(z) == pytest.approx(2.75)
    report = validate(drive, only=["fastening.engagement", "fastening.crush", "fastening.holes"])
    assert [f.message for r in report.results for f in r.findings if f.severity is not Severity.INFO] == []


def test_a_bumper_board_without_its_tee_nut_is_reported(rules):
    d = swerve_drivetrain(length=SIDE, width=SIDE, ratio="L2", motor=VORTEX, bumper_rules=rules)
    half = d.nodes["bumpers"].item.nodes["front"].item  # type: ignore[union-attr]
    assert isinstance(half, Assembly)
    del half.nodes["front_tee_nut_1"]
    half.joins = [j for j in half.joins if "front_tee_nut_1" not in (j.moving.node.name, j.fixed.node.name)]
    d.joins = [j for j in d.joins if "front_front_bolt_1" not in (j.moving.name, j.fixed.name)]
    del half.exposed["front_bolt_1"]
    report = validate(d, only=["fastening.engagement"])
    assert any("nothing holds front_bumper_screw_front_1" in f.message
               for r in report.results for f in r.findings)  # fmt: skip


def test_a_tee_nut_fits_its_board():
    """The distributor's table: barrels of 5/16 to 9/16 in. A 3/4 in board takes the longest."""
    assert to_inch(TeeNut.for_board(inch(0.75)).barrel) == pytest.approx(9 / 16)
    assert to_inch(TeeNut.for_board(inch(0.5)).barrel) == pytest.approx(3 / 8)
    with pytest.raises(ValueError, match="no listed tee nut is short enough"):
        TeeNut.for_board(inch(0.25))


def test_module_screws_do_not_crush_the_rails_and_pan_rivets_keep_from_the_edge(drive):
    """A 2 x 1 x 1/8 in tube is 1.75 in high inside. A 3/16 in rivet hole wants 2.5 x 0.196 = 0.49 in."""
    sleeves = [p.part for p in drive.parts() if "_sleeve_x" in p.path or "_sleeve_y" in p.path]
    assert len(sleeves) == 24
    assert {round(to_inch(s.length), 3) for s in sleeves} == {1.75}
    assert all(isinstance(s, Spacer) for s in sleeves)  # one that is for sale, not one to make
    pan = drive.nodes["pan"].item
    for h in pan.holes:
        if "rivet" in h.reason:
            x, y = abs(h.x), abs(h.y)
            assert min(SIDE / 2 - 1.5 - max(x, y), SIDE) >= 2.5 * h.hole.diameter


def test_the_drivetrain_writes_its_own_motor_circuits(drive):
    made = drive.circuits("robot/drive")
    assert len(made) == 8
    assert made[0].feeds == {"robot/drive/fl/drive/controller": ["robot/drive/fl/drive/motor"]}
    paths = {f"robot/drive/{p.path}" for p in drive.parts()}
    assert all({k, *v[0:]} <= paths for c in made for k, v in c.feeds.items())
    neo = swerve_drivetrain(length=SIDE, width=SIDE, ratio="L2", motor="rev.neo-v1-1")
    with pytest.raises(ValueError, match="Place a SPARK MAX for each"):
        neo.circuits()


def test_the_drive_base_gives_its_circuits_to_the_rules():
    """R504 and R505 look at them. A NEO's controller is not on the base, so its wiring stays unjudged."""
    base = load_design("drive_base", {"season": "2026"})
    assert base.circuits is not None
    assert len(base.circuits) == 8
    results = {r.id: r for r in base.validate(only=["rules.motors", "rules.power"]).results}
    text = " ".join(f.message for r in results.values() for f in r.findings)
    assert "nobody has described the wiring" not in text
    assert load_design("drive_base", {"motor": "rev.neo-v1-1"}).circuits is None


def test_the_2026_rules_accept_the_frame_and_the_bumpers(drive):
    """The rule evaluators measure the finished shapes and share no code with the generator."""
    verdict = judge(drive, season=2026)
    assert verdict.with_outcome(Outcome.FAIL) == []
    # Coverage, depth, hard parts and height of the bumpers.
    for rule in ("R401", "R403", "R404", "R405"):
        assert verdict.outcome(rule) is Outcome.PASS, rule
    # The perimeter is 110 in, which is allowed, but saw cuts alone can make it longer.
    assert verdict.outcome("R104") is Outcome.WARN
    assert verdict.outcome("R402") is Outcome.PARTLY  # the cloth needs a person


def test_the_whole_check_suite_finds_no_error(drive):
    report = validate(drive, season=load_season(2026))
    assert [f"{f.check}: {f.message}" for f in report.findings() if f.severity is Severity.ERROR] == []


# The complete drivetrain: demonstration D ------------------------------------------------------------------


@pytest.fixture(scope="module")
def demo() -> Assembly:
    return load_design("demo_drivetrain", {}).assembly


def _moved(design, group: str, by, *, without=()) -> list:
    """Clashes when ``group`` is moved, after ``without`` came off."""
    out = []
    for p in design.parts():
        if p.path.startswith(tuple(without)):
            continue
        moves = p.path == group or p.path.startswith(group + "/")
        out.append(replace(p, frame=Frame.at(*by) @ p.frame) if moves else p)
    return [o for o in find_overlaps(out, intended=intended_contacts(design)) if not o.intended]


@pytest.mark.parametrize(
    "settings", [{}, {"length": "27in", "width": "28in"}, {"length": "26.6in"}, {"width": "33.4in"}]
)
def test_the_complete_drivetrain_has_no_errors(settings):
    report = load_design("demo_drivetrain", settings).validate()
    errors = [f"{f.check}: {f.message}" for f in report.findings() if f.severity is Severity.ERROR]
    assert errors == []
    done = {r.id: r.outcome for r in report.results}
    for check in (
        "electrical.battery-removal",
        "electrical.bend-radius",
        "electrical.channels",
        "robot.access",
    ):
        assert done[check] == "pass", check


def test_the_battery_lifts_out_past_every_wire(demo):
    """The check suite leaves wires out of this. Here only the battery's leads and strap come off first."""
    loose = ("battery_positive", "battery_negative", "battery_strap")
    for up in (5, 50, 120, 200, 400):
        assert _moved(demo, "battery", (0, 0, up), without=loose) == [], up
    held = _moved(demo, "battery", (0, 0, 50), without=loose[:2])
    assert any("battery_strap" in o.a + o.b for o in held)


def test_the_battery_plug_has_room_to_be_pulled_apart(demo):
    """Each SB50 half is 1.89 in long and a pair is 3.2 in, so one half moves 0.58 in before it is free."""
    plug = next(p for p in demo.parts() if p.path == "power/plug")
    leads = ("battery_positive", "battery_negative")
    assert _moved(demo, "power/plug", (inch(0.6), 0, 0), without=leads) == []
    low, high = _world_box(plug)
    assert to_inch(high[0] - low[0]) == pytest.approx(3.2, abs=0.01)


def test_the_bumpers_still_come_off_the_complete_robot(demo):
    for half, way in (("front", 1), ("back", -1)):
        for distance in (3, 30, 300):
            assert [o for o in _slid(demo, half, way, distance) if not o.intended] == [], (half, distance)


def test_the_radio_has_the_free_space_its_maker_asks_for(demo):
    """VH-109: keep other objects 12 in away, except behind it. Behind is the mast's side of its back face."""
    parts = {p.path: p for p in demo.parts()}
    low, high = _world_box(parts["mast_radio"])
    near = {}
    for path, p in parts.items():
        points = p.frame.points(mesh(p.part).vertices)
        in_front = points[points[:, 0] > low[0] + 0.1]
        if len(in_front) and path not in {"mast_radio", "radio_power", "network_cable"}:
            out = np.maximum(np.maximum(np.array(low) - in_front, in_front - np.array(high)), 0)
            near[path] = np.linalg.norm(out, axis=1).min()
    path = min(near, key=lambda n: near[n])
    assert near[path] > inch(12), path


def test_the_signal_light_is_above_everything_else(demo):
    """So it is seen from every side. In 2026 a robot could be 30 in tall at the start."""
    boxes = {p.path: _world_box(p) for p in demo.parts()}
    lamp = demo.nodes["mast_light"]
    panel = (demo.locate(lamp) @ lamp.item.interface("mount").frame).origin[2]  # it shines above this
    top = boxes["mast_light"][1][2]
    assert [n for n, (_, b) in boxes.items() if b[2] > panel + 0.1 and n != "mast_light"] == []
    assert to_inch(top) < 30


def test_the_battery_leads_are_no_longer_than_wpilib_allows(demo):
    """WPILib's battery page: at least 6 AWG, and at most 12 in long."""
    for name in ("battery_positive", "battery_negative"):
        wire = demo.nodes[name].item
        assert isinstance(wire, Wire)
        assert wire.gauge_awg <= 6
        assert to_inch(wire.length()) <= 12


def test_power_flows_from_the_battery_through_the_breaker_to_the_hub(demo):
    """Each cable's ends are where the next device begins, and the positive side goes through the breaker."""
    ends = {}
    for name in ("plug_to_breaker", "breaker_to_hub", "negative_to_hub", "battery_positive"):
        node = demo.nodes[name]
        wire = next(j for j in demo.joins if j.moving.node is node and j.moving.name == "start")
        stop = next(j for j in demo.joins if j.moving.node is node and j.moving.name == "end")
        ends[name] = (wire.fixed.name, stop.fixed.name)
    assert ends["plug_to_breaker"] == ("plug_cable", "breaker_battery_stud")
    assert ends["breaker_to_hub"] == ("breaker_load_stud", "pdh_battery_input")
    assert ends["negative_to_hub"] == ("plug_cable", "pdh_battery_input")
    assert ends["battery_positive"][1] == "terminals"
    plus, minus = (demo.nodes[n].item.path[-1] for n in ("breaker_to_hub", "negative_to_hub"))
    assert math.dist(plus, minus) == pytest.approx(15, abs=0.01)  # REV: the hub's terminals are 15 mm apart


def test_each_can_bus_passes_through_every_device_of_its_two_modules(demo):
    """Follow the wires from Systemcore: 4 controllers and 2 CANcoders on each bus, and none twice."""
    wires = [(n, demo.nodes[n]) for n in demo.nodes if n.startswith("can_")]
    ends = []
    for name, node in wires:
        a, b = (node.item.interface(e).frame.origin for e in ("start", "end"))
        ends.append((name, demo.locate(node).point(a), demo.locate(node).point(b)))
    devices = {
        f"{c}_{d}": demo.interface(f"{c}_{d}_leads").frame.origin
        for c in ("fl", "fr", "bl", "br") for d in ("drive", "steer", "encoder")
    }  # fmt: skip

    def nearest(point) -> str:
        name = min(devices, key=lambda n: math.dist(devices[n], point))
        return name if math.dist(devices[name], point) < 12 else "systemcore"

    links = [(nearest(a), nearest(b)) for _, a, b in ends]
    for first in ("fr", "br"):
        bus, at, last = [], "", "systemcore"
        start = next(link for link in links if link[0] == last and link[1].startswith(first))
        left, at = [link for link in links if link != start], start[1]
        while at:
            bus.append(at)
            step = next((link for link in left if at in link), None)
            if step:
                left.remove(step)
            at = "" if step is None else step[0] if step[1] == at else step[1]
        other = {"fr": "fl", "br": "bl"}[first]
        assert set(bus) == {f"{c}_{d}" for c in (first, other) for d in ("drive", "steer", "encoder")}
        assert len(bus) == 6


def test_the_network_cable_goes_from_the_rio_socket_to_systemcore(demo):
    net = demo.nodes["network_cable"].item
    assert isinstance(net, Wire)
    assert net.part_number == "CG01100"  # the 600 mm one: the run is about 510 mm
    ends = {(j.fixed.node.name, j.fixed.name) for j in demo.joins if j.moving.node.name == "network_cable"}
    assert {("mast_radio", "rio"), ("systemcore", "ethernet")} <= ends
    assert any("Network cable" in n and "Measure" in n for n in demo.notes)


def test_a_note_says_that_the_terminals_of_the_real_battery_are_elsewhere(demo):
    """EnerSys shows one at each end of a long side. The leads of the drawing would then be cut too short."""
    assert any("one at each end of a long side" in n and "real battery" in n for n in demo.notes)


def test_the_notes_say_which_motor_leads_are_too_short(demo):
    [note] = [n for n in demo.notes if "SPARK Flex comes with" in n]
    assert all(f"{name} (" in note for name in ("fl_drive", "fl_steer", "fr_drive", "fr_steer"))
    assert "bl_" not in note
    assert "br_" not in note


def test_something_over_the_breaker_or_the_battery_is_reported():
    """The planted faults: a shelf over each of the two things a person must reach."""
    design = load_design("demo_drivetrain", {})
    robot = design.assembly
    x, y, _ = robot.locate(robot.nodes["power"]).point((inch(-2.45), inch(5.42), 0))
    robot.add(Plate(thickness=3, size=(60, 60), name="lid"), "lid", at=Frame.at(x, y, inch(7)))
    robot.add(Plate(thickness=3, size=(60, 60), name="shelf"), "shelf", at=Frame.at(0, 0, inch(12)))
    report = validate(robot, season=2027, only=["robot.access", "electrical.battery-removal"])
    errors = [f.message for f in report.findings() if f.severity is Severity.ERROR]
    assert any("reaching the main breaker" in m and "lid" in m for m in errors)
    assert any("shelf" in m and "cannot be lifted out" in m for m in errors)


def test_a_frame_too_small_for_the_layout_is_refused():
    says = r"at least 26\.6 in long and 27\.5 in wide, not {} in\. .* fit from 26\.6 x 23\.75 in"
    with pytest.raises(ValueError, match=says.format(r"26 x 27\.5")):
        load_design("demo_drivetrain", {"length": "26in"})
    with pytest.raises(ValueError, match=says.format(r"27\.25 x 27")):
        load_design("demo_drivetrain", {"width": "27in"})


@pytest.mark.parametrize("size", [(27, 27), (27.25, 27.25), (27.25, 27.5)])
def test_every_frame_near_that_size_can_have_the_panel_and_the_main_wires(size):
    """Another robot takes these from ``generators.drive_wiring``, and copies nothing from a demonstration."""
    base = swerve_drivetrain(length=inch(size[0]), width=inch(size[1]), ratio="L2", motor=VORTEX)
    panel = drive_wiring.power_panel(base)
    drive_wiring.systemcore_on_pan(base)
    drive_wiring.battery_cables(base, panel)
    drive_wiring.motor_leads(base, panel)
    checks = ["geometry", "electrical", "fastening"]
    report = validate(base, season=2026, circuits=base.circuits(), only=checks)
    assert [f.message for f in report.findings(Severity.ERROR)] == []
    [told] = [f.message for f in report.findings() if "main wires of 6 AWG" in f.message]
    assert told.startswith("5 main wires")
    y = where_in(base, drive_wiring.hub_channel(base, panel, "left", -3.4))[1]
    assert y == pytest.approx(-3.4)


def swerve(**change) -> SwerveDrivetrain:
    asked: dict[str, Any] = {"length": inch(27.25), "width": inch(27.25), "ratio": "L2", "motor": VORTEX}
    return swerve_drivetrain(**asked | change)


def test_the_wiring_helpers_say_what_they_rely_on():
    """They stopped with a KeyError, or with a corner of a wire that the caller cannot move."""
    with pytest.raises(ValueError, match=r"battery in the middle of the frame, not at X = 1\.00, Y = 0\.00"):
        drive_wiring.power_panel(swerve(battery_at=(inch(1), 0)))
    neo = swerve(motor="rev.neo-v1-1")
    panel = drive_wiring.power_panel(neo)
    with pytest.raises(ValueError, match=r"there is none on fl/drive, fl/steer, .*give each a SPARK MAX"):
        drive_wiring.motor_leads(neo, panel)


def test_a_channel_past_the_end_of_the_hub_is_refused():
    """The hub is 8.87 in long and its middle at Y = -1.1, so it reaches from -5.54 to 3.34."""
    base = swerve()
    panel = drive_wiring.power_panel(base)
    with pytest.raises(ValueError, match=r"Y = 7 in is beyond .* from Y = -5\.54 to 3\.34 in"):
        drive_wiring.hub_channel(base, panel, "left", 7.0)
    with pytest.raises(ValueError, match="not 'front'"):
        drive_wiring.hub_channel(base, panel, "front", 0.0)
    here = base.nodes["pan"]["top"]
    with pytest.raises(ValueError, match=r"mine: .*wires_left.* is past the end of power, .* within 113 mm"):
        cable(base, panel["pdh_wires_left"].shifted(200), here, gauge_awg=18, name="mine")


# Power panel, device screws and cables ---------------------------------------------------------------------


def test_device_screws_go_through_the_device_and_the_plate_to_a_nut():
    """By hand: a 1/4 in ear, a 1/8 in plate, a #10 washer and a locknut need between 5/8 and 1 in."""
    plate = electronics_plate({"pdh": Spot(PDH(), 0, 0)}, size=(260, 140))
    assert fasten_devices(plate) == ["pdh"]
    screws = [p.part for p in plate.parts() if isinstance(p.part, Screw)]
    assert [s.thread for s in screws] == ["10-32"] * 4
    assert all(inch(0.625) < s.length < inch(1) for s in screws)
    assert _clashes(plate) == []
    below = [p for p in plate.parts() if isinstance(p.part, Nut)]
    assert len(below) == 4
    assert all(p.frame.origin[2] < 0 for p in below)


def test_a_device_nobody_measured_gets_a_note_and_no_screws():
    plate = electronics_plate({"plug": Spot(BatteryConnector(), 0, 0)}, size=(80, 80))
    assert fasten_devices(plate) == []
    assert not any(isinstance(p.part, Screw) for p in plate.parts())
    assert any("screw_seat_height" in n for n in plate.notes)


def test_two_devices_in_one_place_on_a_plate_are_refused():
    spots = {"a": Spot(PDH(), 0, 0), "b": Spot(MainBreaker(), 60, 0)}
    with pytest.raises(ValueError, match="same place"):
        electronics_plate(spots, size=(260, 140))


@pytest.mark.parametrize("turn", [0, 37, 90])
def test_a_nut_goes_straight_up_into_its_pocket_in_the_tray(turn):
    """Move the nut out of the tray in steps. It may touch nothing on the way."""
    from build123d import Pos

    unit = electronics_tray(
        {"power": Spot(device("rev.mini-power-module"), 0, 0, turn=turn)}, size=(200, 190)
    )
    assert fasten_devices(unit) == ["power"]
    assert _clashes(unit) == []
    parts = {p.path: p for p in unit.parts()}
    tray, nut = parts["tray"].part.shape(), parts["power_nut_1"]
    for down in (0, 2, 4, 8, 12):
        inside = (Pos(0, 0, -down) * nut.frame.to_location() * nut.part.shape()) & tray
        assert inside is None or inside.volume < 0.01, down
    tip = min(p.frame.point((0, 0, p.part.length))[2] for p in unit.parts() if isinstance(p.part, Screw))
    assert tip >= 0  # the screws do not reach what the tray stands on


def test_a_touch_sensor_is_screwed_to_its_bracket():
    unit = sensor_bracket(LimitSwitch(component_id="rev.touch-sensor"), height=40)
    assert fasten_devices(unit) == ["sensor"]
    assert [p.part.thread for p in unit.parts() if isinstance(p.part, Screw)] == ["M3", "M3"]
    assert _clashes(unit) == []


def _two_boxes(second: Frame) -> tuple[Assembly, Any, Any]:
    robot = Assembly("two boxes")
    a = robot.add(Plate(thickness=6, size=(40, 40), name="a"), "a", at=Frame.identity())
    b = robot.add(Plate(thickness=6, size=(40, 40), name="b"), "b", at=second)
    return robot, a["top"], b["top"]


def test_a_cable_is_as_long_as_two_straights_and_a_bend():
    """Up 200 mm from z=6 and across 300 mm. A 90 degree bend of radius r saves 2r - pi r / 2."""
    robot, start, end = _two_boxes(Frame.looking((-306, 0, 206), "+X"))
    node = cable(robot, start, end, gauge_awg=6, via=[(0, 0, 206)], name="lead")
    wire = node.item
    assert isinstance(wire, Wire)
    r = wire.radius_wanted
    assert r >= 6 * 8  # six times the outside diameter, and 6 AWG is at least 8 mm thick
    assert wire.length() == pytest.approx(200 + 300 - 2 * r + math.pi * r / 2, abs=0.5)


def test_a_cable_without_room_to_bend_is_refused():
    robot, start, end = _two_boxes(Frame.looking((-306, 0, 36), "+X"))
    with pytest.raises(ValueError, match="lead: the 90 degree corner"):
        cable(robot, start, end, gauge_awg=6, via=[(0, 0, 36)], straight=10, name="lead")


def test_a_ready_made_cable_needs_the_length_of_its_plug():
    robot, start, end = _two_boxes(Frame.looking((-306, 0, 206), "+X"))
    lead: dict[str, Any] = {"ready_made": "c2g.cat6-slim-patch-cable", "via": [(0, 0, 206)], "name": "lead"}
    with pytest.raises(ValueError, match="Measure a real one"):
        cable(robot, start, end, **lead)
    wire = cable(robot, start, end, straight=40, **lead).item
    assert isinstance(wire, Wire)
    assert wire.length() == pytest.approx(500 - 2 * 15.2 + math.pi * 15.2 / 2, abs=0.5)


def test_a_radio_mast_needs_its_wide_side_forward():
    robot = swerve_drivetrain(length=SIDE, width=SIDE, ratio="L2", motor=VORTEX)
    with pytest.raises(ValueError, match="cannot be \\+Y"):
        radio_mast(robot, robot.nodes["crossmember_front"], at=200, radio_from=300, front="+Y")
