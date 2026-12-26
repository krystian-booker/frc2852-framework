"""Measurements behind the structure and whole-robot checks, against numbers worked out by hand."""

from __future__ import annotations

import json
import math
from collections.abc import Mapping
from dataclasses import dataclass
from typing import Any

import pytest
from test_planted_faults import CLEAR, Bearing, Block, Rod, bolted_plate, check, robot

from frccad.calc.shafts import declare
from frccad.calc.stability import Stance
from frccad.checks import fastening, performance  # noqa: F401 - registers the checks
from frccad.checks.context import Context
from frccad.checks.findings import Finding, Severity
from frccad.checks.geometry import model_of
from frccad.checks.structure import _all_holes, clusters
from frccad.checks.suite import to_json
from frccad.checks.whole_robot import masses_of, stance_of
from frccad.core.assembly import Assembly, Contact, Joint
from frccad.core.frames import Frame
from frccad.core.interfaces import Bore, Face, Hole, HolePattern, Interface, Profile
from frccad.core.part import LOD, Mirrored, Part
from frccad.parts.bearings import half_hex_bearing
from frccad.parts.electrical import SignalLight
from frccad.parts.fasteners import HeatSetInsert, Screw, Washer
from frccad.parts.rollers import TubeSpacer
from frccad.parts.spacers import TurnedSpacer
from frccad.parts.stock import HexShaft, Plate, RectTube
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


def lamp(hole: float, *, off: float = 0.0, light: bool = True, part: Part | None = None) -> list[Finding]:
    """A signal light on a plate with a hole for its neck."""
    plate = Plate(thickness=3.0, size=(80, 80))
    plate.drill("top", off, 0, Hole(hole))
    a = Assembly("lamp")
    panel = a.add(plate, "panel", at=Frame.at(z=100))
    if light:
        a.mount(a.add(part or SignalLight(), "light")["mount"], panel["top"])
    return check(a, "structure.empty-holes", "geometry.interference").findings(WARNING, ERROR)


def test_a_light_fills_the_hole_that_its_neck_goes_through() -> None:
    assert lamp(22.5) == []
    assert lamp(22.5, part=Mirrored(base=SignalLight())) == []


@pytest.mark.parametrize(
    ("change", "says"),
    [
        ({"light": False}, "nothing in"),
        ({"hole": 20.0}, "share space"),
        ({"off": 15.0}, "share space"),
        ({"part": SignalLight(mount_hole=30.0)}, "share space"),
    ],
    ids=["no light", "too small", "beside it", "a larger light"],
)
def test_a_hole_that_the_neck_does_not_fit_is_reported(change: dict[str, Any], says: str) -> None:
    assert [f for f in lamp(**{"hole": 22.5, **change}) if "panel" in f.parts and says in f.message]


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


def test_a_centre_of_gravity_under_the_floor_does_not_lose_the_report() -> None:
    """The report used to hold the number infinity here, which JSON cannot carry, so none of it came out."""
    a = robot(height=350)
    a.add(Block(size=(20, 20, 20), kg=500), "anchor", at=Frame.at(0, 0, -400))
    report = check(a, "robot")
    [found] = [f for f in report.findings(UNRESOLVED) if f.check == "robot.tipping"]
    assert "mm below the floor (z = 0) at home, so nobody can tell whether" in found.message
    assert json.loads(to_json(report))["counts"]["unresolved"] >= 1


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


# Holes that do not suit each other --------------------------------------------------------------------------

TAPPED = Hole(4.1, thread="10-32")


@dataclass(eq=False, kw_only=True)
class Patterned(Plate):
    """A plate that offers its first two holes as a pattern, on both faces."""

    def interfaces(self) -> Mapping[str, Interface]:
        spec = HolePattern(tuple((h.x, h.y) for h in self.holes[:2]), self.holes[0].hole)
        faces = super().interfaces()
        return {**faces, **{f"{n}_holes": Interface(n, faces[n].frame, spec) for n in ("top", "bottom")}}


def patterned(hole: Hole, *extra: float) -> Patterned:
    plate = Patterned(thickness=6.35, size=(200, 50))
    for x in (-30, 30, *extra):
        plate.drill("top", x, 0, hole)
    return plate


@dataclass(eq=False, kw_only=True)
class Pipe(Rod):
    """A round tube, 40 mm outside."""

    inside: float

    def interfaces(self) -> Mapping[str, Interface]:
        return {"bore": Interface("bore", Frame.identity(), Bore(Profile.ROUND, self.inside, self.length))}

    def build(self, lod: LOD) -> Any:
        from build123d import Cylinder, Pos

        return Pos(0, 0, self.length / 2) * (
            Cylinder(20, self.length) - Cylinder(self.inside / 2, self.length)
        )


def two_plates(low: Hole, high: Hole, *, mirrored: bool = False) -> Assembly:
    """A plate on a plate, each drilled in the same two places."""
    a = Assembly("stack")
    base, top = Plate(thickness=6.35, size=(200, 50)), Plate(thickness=6.35, size=(80, 50))
    for x in (-30, 30):
        base.drill("top", x, 0, low)
        top.drill("top", x, 0, high)
    under = a.add(base, "base", at=Frame.at(z=100))
    a.mount(a.add(Mirrored(base=top) if mirrored else top, "plate")["bottom"], under["top"])
    return a


@pytest.mark.parametrize("mirrored", [False, True])
@pytest.mark.parametrize(
    ("low", "high", "says"),
    [
        (TAPPED, Hole(6.6, for_fastener="1/4-20"), "different fasteners, 1/4-20 and 10-32"),
        (TAPPED, TAPPED, "both are threaded"),
        (Hole(5.0, for_fastener="10-32"), Hole(5.3, for_fastener="M5"), "different fasteners, 10-32 and M5"),
        (Hole(3.3, for_fastener="0.125 in rivet"), Hole(5.0, for_fastener="10-32"), "different fasteners"),
        (TAPPED, Hole(3.0, for_fastener="10-32"), "a 10-32 screw is 4.83 mm wide"),
    ],
)
def test_holes_in_line_must_be_for_the_same_screw(low: Hole, high: Hole, says: str, mirrored: bool) -> None:
    found = check(two_plates(low, high, mirrored=mirrored), "structure.hole-alignment").findings(ERROR)
    assert [says in f.message for f in found] == [True]
    assert "plate" in found[0].parts


@pytest.mark.parametrize(
    ("low", "high"),
    [
        (TAPPED, Hole(5.0, for_fastener="10-32")),
        (Hole(5.0, for_fastener="10-32"), Hole(5.4, for_fastener="10-32")),
        (Hole(4.9, for_fastener="0.1875 in rivet"), Hole(5.0, for_fastener="10-32")),  # a gusset is riveted
        (TAPPED, Hole(12.0)),  # room for a screw head
    ],
)
def test_holes_that_suit_each_other_are_quiet(low: Hole, high: Hole) -> None:
    assert not check(two_plates(low, high), "structure.hole-alignment").findings(ERROR, WARNING)


def test_joined_patterns_are_compared_the_same_way() -> None:
    a = Assembly("stack")
    low = a.add(patterned(TAPPED), "low", at=Frame.at(z=9))
    a.mount(a.add(patterned(TAPPED), "high")["bottom_holes"], low["top_holes"])
    [found] = check(a, "structure.hole-alignment").findings(ERROR)
    assert "both are threaded" in found.message


def test_a_joined_pattern_does_not_hide_the_other_holes() -> None:
    """Two plates are joined by a pattern. One more hole in each, outside the pattern, is 1 mm out."""
    a = Assembly("stack")
    low = a.add(patterned(CLEAR, 60.0), "low", at=Frame.at(z=9))
    a.mount(a.add(patterned(CLEAR, 61.0), "high")["bottom_holes"], low["top_holes"])
    [found] = check(a, "structure.hole-alignment").findings(ERROR)
    assert found.measured == pytest.approx(1.0, abs=0.01)


# Mirrored parts ---------------------------------------------------------------------------------------------


def side_plate(*, mirrored: bool) -> Assembly:
    """A plate on a tube. Its holes are at -30 and 31 mm, where the tube has them 30 mm either side."""
    a, tube = Assembly("side plate"), RectTube(length=200)
    for x in (60, 120):
        tube.drill("top", x, 0, CLEAR, through="wall")
    plate = Plate(thickness=3.175, size=(80, 25))
    for x in (-30, 31):
        plate.drill("top", x, 0, CLEAR)
    base = a.add(tube, "tube", at=Frame.identity())
    a.mount(a.add(Mirrored(base=plate) if mirrored else plate, "plate")["bottom"], base["top"].shifted(x=90))
    return a


def test_a_mirrored_plate_is_checked_like_the_plain_one() -> None:
    """The holes are on the mirror line, so both hands have exactly the same two faults."""
    names = ("structure.hole-alignment", "structure.empty-holes")
    plain, other = (check(side_plate(mirrored=m), *names).findings(ERROR, WARNING) for m in (False, True))
    assert [(f.check, f.severity, f.measured) for f in other] == [
        (f.check, f.severity, f.measured) for f in plain
    ]
    assert {f.check for f in plain} == set(names)


def test_holes_of_a_mirrored_plate_are_on_the_other_side() -> None:
    """Mirrored across its XZ plane, a hole at y = 8 is at y = -8, and still goes in from the top."""
    plate = Plate(thickness=3.0, size=(80, 25))
    plate.drill("top", 10, 8, CLEAR)
    a = Assembly("plate")
    a.add(Mirrored(base=plate), "plate", at=Frame.identity())
    [(_, [hole])] = _all_holes(Context(a))
    assert hole.mouth == pytest.approx((10, -8, 3))
    assert hole.length == pytest.approx(3.0, abs=0.01)


@dataclass(eq=False, kw_only=True)
class Notched(Plate):
    """A plate with a notch on its left, which nothing in the class says how to put on the right."""

    def build(self, lod: LOD) -> Any:
        from build123d import Box, Pos

        return super().build(lod) - Pos(0, self.size[1] / 2, 0) * Box(10, 10, 20)


def test_a_mirrored_part_whose_holes_cannot_be_told_is_not_passed_over() -> None:
    plate = Notched(thickness=3.0, size=(80, 25))
    plate.drill("top", 30, 0, CLEAR)
    for part in (Mirrored(base=plate), Mirrored(base=Mirrored(base=plate))):
        a = Assembly("plate")
        a.add(part, "plate", at=Frame.identity())
        found = check(a, "structure.empty-holes").findings(WARNING, UNRESOLVED)
        assert found
        assert "plate" in found[0].parts


# Loose rings, and faces that only line up -------------------------------------------------------------------


def ringed(shaft: Part, ring: Part, contact: Contact = "touch") -> list[Finding]:
    """A ring on a shaft."""
    a = Assembly("ring")
    a.on_shaft(a.add(ring, "ring")["bore"], a.add(shaft, "shaft", at=Frame.identity())["axis"], at=2)
    return check(a, "structure.fits").findings(ERROR, WARNING)


TEN = Screw(thread="10-32", length=inch(0.75))


@pytest.mark.parametrize(
    ("shaft", "ring"),
    [
        (TEN, Washer(thread="10-32")),  # 0.74 mm of play, as in every bolted joint
        (TEN, Washer(thread="10-32", style="large")),
        (TEN, TurnedSpacer(length=10, bore=5.4)),
        (HexShaft(length=60), TubeSpacer(length=20)),  # 1.2 mm of play over the corners of the hex
    ],
)
def test_washers_and_spacers_need_no_snug_bore(shaft: Part, ring: Part) -> None:
    assert not ringed(shaft, ring)


@pytest.mark.parametrize(
    ("shaft", "ring"),
    [
        (TEN, Washer(thread="1/4-20")),  # the head of the screw nearly goes through it
        (TEN, TurnedSpacer(length=10, bore=8)),
        (HexShaft(length=60), TurnedSpacer(length=20, bore=17.5, outside_diameter=19.05)),
        (Rod(length=60), Bearing(bore=14)),  # not a ring: it has to hold the shaft in place
    ],
)
def test_a_ring_that_can_slip_off_its_seat_is_reported(shaft: Part, ring: Part) -> None:
    [found] = ringed(shaft, ring)
    assert found.severity is WARNING
    assert set(found.parts) == {"ring", "shaft"}


def test_a_ring_too_small_for_its_shaft_is_an_error() -> None:
    assert [f.severity for f in ringed(HexShaft(length=60), TurnedSpacer(length=10, bore=9))] == [ERROR]


@pytest.mark.parametrize(("reach", "short"), [(8.0, False), (2.0, True), (-1.0, True)])
def test_a_screw_need_not_fill_an_insert_but_too_few_threads_are_reported(reach: float, short: bool) -> None:
    a = Assembly("insert")
    screw = a.add(TEN, "screw", at=Frame.looking((0, 0, 100), "-Z"))
    insert = a.add(HeatSetInsert(thread="10-32", length=inch(0.375)), "insert")
    a.on_shaft(insert["bore"], screw["axis"], at=TEN.length - reach, contact="thread")
    report = check(a, "structure.fits", "fastening.engagement")
    found = [f for f in report.findings(ERROR, WARNING) if {"screw", "insert"} <= {*f.parts}]
    assert bool(found) is short


@dataclass(eq=False, kw_only=True)
class Tab(Block):
    """A block with a frame on its top that looks into it, to line the top up with something."""

    lines_up = frozenset({"level"})
    off: float = 0.0

    def interfaces(self) -> Mapping[str, Interface]:
        level = Frame.looking((0, 0, self.size[2] + self.off), "-Z")
        return {**super().interfaces(), "level": Interface("level", level, Face(20, 20))}


class Inward(Tab):
    """The same frame with nothing to say that it is meant to look in."""

    lines_up = frozenset()


@pytest.mark.parametrize(("part", "bad"), [(Tab(), False), (Tab(off=0.6), True), (Inward(), True)])
def test_only_a_face_meant_to_line_up_may_look_into_its_part(part: Part, bad: bool) -> None:
    a = Assembly("level")
    a.mount(a.add(part, "tab")["level"], a.add(Block(), "block", at=Frame.at(z=100))["top"])
    found = check(a, "structure.contact").findings(WARNING)
    assert ["tab" in f.parts for f in found] == [True] * bad


# Bearings in their holes ------------------------------------------------------------------------------------


def bearing_plate(
    hole: float, contact: Contact = "touch", *, x: float = 0.0, mirrored: bool = False
) -> Assembly:
    """A 1.125 in (28.575 mm) flanged bearing in a drilled plate."""
    a, plate = Assembly("bearing plate"), Plate(thickness=6.35, size=(80, 80))
    if hole:
        plate.drill("top", x, 0, Hole(hole), reason="bearing")
    held = a.add(Mirrored(base=plate) if mirrored else plate, "plate", at=Frame.at(z=100))
    a.mount(a.add(half_hex_bearing(), "bearing")["mount"], held["top"], contact=contact)
    return a


@pytest.mark.parametrize("mirrored", [False, True])
@pytest.mark.parametrize(
    ("hole", "contact", "severity"),
    [
        (28.575, "touch", None),
        (28.50, "press", None),
        (31.0, "touch", ERROR),
        (31.0, "press", ERROR),
        (28.15, "press", ERROR),
        (28.15, "touch", ERROR),
        (28.875, "touch", WARNING),  # it slides in with 0.3 mm of play
        (28.875, "press", ERROR),
        (22.225, "touch", ERROR),  # the hole for a 7/8 in bearing
        (34.925, "touch", ERROR),  # the hole for a 1-3/8 in bearing
    ],
)
def test_a_bearing_is_compared_with_its_hole(
    hole: float, contact: Contact, severity: Severity | None, mirrored: bool
) -> None:
    found = check(bearing_plate(hole, contact, mirrored=mirrored), "structure.bearing-holes").findings()
    assert [f.severity for f in found] == ([] if severity is None else [severity])
    if found:
        assert found[0].measured == pytest.approx(hole - inch(1.125), abs=0.001)
        assert set(found[0].parts) == {"bearing", "plate"}


def test_a_bearing_beside_its_hole() -> None:
    [found] = check(bearing_plate(28.575, x=0.4), "structure.bearing-holes").findings(ERROR)
    assert found.measured == pytest.approx(0.4, abs=0.001)


def test_a_bearing_with_no_hole_is_not_checked() -> None:
    [found] = check(bearing_plate(0), "structure.bearing-holes").findings()
    assert found.severity is UNRESOLVED


@pytest.mark.parametrize(("size", "bad"), [(28.6, False), (31.0, True)])
def test_a_bore_interface_counts_as_the_hole(size: float, bad: bool) -> None:
    """A bearing in the end of a round tube, joined to the tube's bore."""
    a = Assembly("roller")
    tube = a.add(Pipe(inside=size), "tube", at=Frame.identity())
    a.on_shaft(a.add(half_hex_bearing(), "bearing")["seat"], tube["bore"], at=0)
    report = check(a, "structure.bearing-holes", "structure.fits")
    assert [f.check for f in report.findings(ERROR, WARNING)] == ["structure.bearing-holes"] * bad


def test_a_bearing_that_runs_free_on_a_shaft_is_named() -> None:
    a = Assembly("idler")
    shaft = a.add(HexShaft(length=100), "shaft", at=Frame.identity())
    a.on_shaft(a.add(half_hex_bearing(), "idler")["bore"], shaft["axis"], at=40)
    [found] = check(a, "structure.bearing-holes").findings()
    assert found.severity is INFO
    assert "idler" in found.message


# The floor --------------------------------------------------------------------------------------------------


def low_robot(**heights: float) -> Assembly:
    """The robot with one small block at each of these heights."""
    a = robot()
    for n, (name, z) in enumerate(heights.items()):
        a.add(Block(size=(10, 10, 20), kg=0), name, at=Frame.at(30 * n, 0, z))
    return a


def test_parts_through_the_floor_are_one_finding_that_gives_every_depth() -> None:
    """A plate and its screws are one fault: raising the plate puts them all right."""
    [found] = check(low_robot(plate=-2, screw1=-6, screw2=-7), "robot.ground-clearance").findings(ERROR)
    assert found.parts == ("screw2", "screw1", "plate")  # the lowest first
    assert found.measured == pytest.approx(-7)
    assert found.data["lowest_mm"] == {"screw2": -7, "screw1": -6, "plate": -2}
    assert "screw1 (6.0 mm deep), plate (2.0 mm deep)" in found.message


def test_what_moves_apart_is_reported_apart() -> None:
    a = low_robot(plate=-2)
    down = Joint("down", "prismatic", 0, 60)
    a.mount(a.add(Block(kg=0), "foot")["top"], a.nodes["frame"]["bottom"], joint=down)
    a.configure("lowered", down=60)
    found = check(a, "robot.ground-clearance").findings(ERROR)
    assert [f.parts for f in found] == [("foot",), ("plate",)]
    assert found[0].measured == pytest.approx(40 - 20 - 60)
    assert "pose lowered" in found[0].message


def test_every_part_that_is_too_low_is_named() -> None:
    [found] = check(low_robot(plate=9, screw=5, bracket=39), "robot.ground-clearance").findings(WARNING)
    assert found.parts == ("screw", "plate")
    assert found.measured == pytest.approx(5)


# Tipping, which two checks can judge ------------------------------------------------------------------------


def tipping(a: Assembly) -> tuple[list[Finding], list[Finding]]:
    report = check(a, "robot.tipping", "performance.tipping")
    return report.findings(ERROR, WARNING), report.repeats()


def stance(grip: float = 1.3, **more: Any) -> Stance:
    return Stance.rectangle(length=600, width=830, grip=grip, **more)


def test_a_robot_that_tips_is_reported_once() -> None:
    """300 mm from its middle to its wheels and 350 mm high: 0.86 g."""
    a = robot(height=350)
    [alone], again = tipping(a)
    assert (alone.check, again) == ("robot.tipping", [])  # nobody declared a Stance
    declare(a, stance())
    [found], again = tipping(a)
    assert found.check == "performance.tipping"
    assert [f.check for f in again] == ["robot.tipping"]
    assert found.measured == again[0].measured == pytest.approx(300 / 350, abs=0.001)


def test_a_stance_with_a_mistake_in_it_hides_nothing() -> None:
    """The Stance has wheels 2 m apart and a pose that does not exist. Its own check says so and passes."""
    a = robot(height=350)
    declare(a, Stance.rectangle(length=2000, width=2000, grip=1.3, poses=("home", "hoem")))
    found, again = tipping(a)
    assert [(f.check, f.severity) for f in found] == [
        ("performance.tipping", ERROR),
        ("robot.tipping", WARNING),
    ]
    assert not again


def test_a_robot_that_falls_over_is_reported_once() -> None:
    a = robot(ballast_x=320)
    declare(a, stance())
    [found], again = tipping(a)
    assert (found.check, found.severity) == ("performance.tipping", ERROR)
    assert [f.severity for f in again] == [ERROR]


def test_tipping_is_still_reported_when_the_other_check_cannot_judge_it() -> None:
    """With a mass missing, performance.tipping stops. What is known already tips."""
    a = robot(height=350)
    a.add(Block(kg=None), "box", at=Frame.at(100, 0, 60))
    declare(a, stance())
    [found], again = tipping(a)
    assert found.check == "robot.tipping"
    assert not again


@pytest.mark.parametrize(("grip", "warns"), [(1.3, True), (0.8, False)])
def test_the_grip_that_a_stance_declares_is_used(grip: float, warns: bool) -> None:
    a = robot(height=350)
    a.add(Block(kg=None), "box", at=Frame.at(100, 0, 60))  # so that robot.tipping speaks for itself
    declare(a, stance(grip=grip))
    assert bool(tipping(a)[0]) is warns


@pytest.mark.parametrize("reach", [500.0, 4000.0])
def test_a_pose_the_robot_never_drives_in_is_judged_standing_still(reach: float) -> None:
    """10 of 60 kg slides forward. At 4 m the balance is 667 mm forward, 367 past the wheels."""
    a = robot()
    hub = a.add(Block(kg=0), "hub", at=Frame.looking((0, 0, 80), "+X", "+Z"))
    a.mount(a.add(Block(kg=10), "arm")["bottom"], hub["top"], joint=Joint("out", "prismatic", 0, reach))
    a.configure("driving", out=0)
    declare(a, stance(poses=("driving",)))
    found, _ = tipping(a)
    assert [f.severity for f in found] == ([] if reach == 500 else [ERROR])


# Balance between the ends of travel -------------------------------------------------------------------------


@pytest.mark.parametrize("span", [(-90.0, 90.0), (-180.0, 180.0)])
def test_the_worst_balance_can_be_in_the_middle_of_travel(span: tuple[float, float]) -> None:
    """A 10 kg block 700 mm from a pivot at x = 0. Straight ahead it carries the balance 117 mm forward."""
    a = robot(height=80)
    swing = Joint("swing", "revolute", *span, home=span[0])
    a.mount(a.add(Block(size=(20, 20, 10), kg=0), "hub")["bottom"], a.nodes["frame"]["top"], joint=swing)
    a.mount(a.add(Block(size=(20, 20, 20), kg=10), "weight")["bottom"], a.nodes["hub"]["top"].shifted(x=700))
    [found] = check(a, "robot.centre-of-gravity").findings(INFO)
    assert found.data["by_pose_mm"]["home with swing=0"][0] == pytest.approx(10 * 700 / 60, abs=0.5)
