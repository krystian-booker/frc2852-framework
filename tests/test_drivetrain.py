"""The swerve drivetrain generator, against sizes worked out by hand and the framework's own checks.

Hand numbers for a 27.5 in square frame: each steering axis is 2.625 in inside the frame, so the wheelbase is
22.25 in, and the rails start 4.25 in from each corner, so they are 19.0 in long.
"""

import math
from typing import Any

import pytest

from frccad.checks.findings import Severity
from frccad.checks.interference import find_overlaps, intended_contacts
from frccad.checks.suite import validate
from frccad.core.part import Mirrored
from frccad.generators.bumpers import BumperRules, bumpers
from frccad.generators.drivetrain import SwerveDrivetrain, swerve_drivetrain
from frccad.generators.fastening import rivet
from frccad.parts.fasteners import BlindRivet, Screw
from frccad.parts.stock import Plate, RectTube
from frccad.rules import judge, load_season
from frccad.rules.engine import Outcome
from frccad.units import inch, to_inch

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


# Refusals -------------------------------------------------------------------------------------------------


@pytest.mark.parametrize(
    ("change", "message"),
    [
        ({"length": inch(16)}, "too small"),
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


def test_the_2026_rules_accept_the_frame_and_the_bumpers(drive):
    """The rule evaluators measure the finished shapes and share no code with the generator."""
    verdict = judge(drive, season=2026)
    assert verdict.with_outcome(Outcome.FAIL) == []
    # Perimeter 110 in, coverage, depth, hard parts and height of the bumpers.
    for rule in ("R104", "R401", "R403", "R404", "R405"):
        assert verdict.outcome(rule) is Outcome.PASS, rule
    assert verdict.outcome("R402") is Outcome.PARTLY  # the cloth needs a person


def test_the_whole_check_suite_finds_only_what_is_known(drive):
    """Every error left has a cause outside this generator, and each one is named here."""
    report = validate(drive, season=load_season(2026))
    errors = {(r.id, f.message.split(":")[0]) for r in report.results for f in r.findings
              if f.severity is Severity.ERROR}  # fmt: skip
    # SDS's own outer frame hole is 0.25 in from the end of the tube, which is under 1.5 diameters. The
    # battery is out of the robot when its tray is bolted down.
    known = {"manufacturing.hole-edge", "fastening.edge-distance", "fastening.access"}
    assert {check for check, _ in errors} <= known
