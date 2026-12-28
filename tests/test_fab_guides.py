"""Drill guides: right place, right way round, printable, and an error when they are wrong or out of date."""

from __future__ import annotations

import math
import random
import re
import struct
from dataclasses import fields, replace
from typing import Any

import numpy as np
import pytest

from frccad import fab
from frccad.checks import manufacturing
from frccad.checks.findings import Report
from frccad.core.features import MadePart
from frccad.core.interfaces import Hole
from frccad.fab import (
    BearingPressTool,
    FabError,
    PocketCoupon,
    SpacingGauge,
    SquaringCorner,
    TubeGuide,
    check_guides,
    hole_table,
    miter_guide,
    punch_template,
    put_on,
)
from frccad.fab import guides as guides_module
from frccad.fab.fixtures import MiterGuide
from frccad.fab.guides import PlateGuide, ShaftGuide
from frccad.fab.planning import (
    clamps_reach,
    error_stack,
    group_error,
    group_guides,
    place_error,
    split,
    turned_error,
    why_no_guide,
)
from frccad.fab.printed import box, join
from frccad.fab.shop import bushing_choices, datum, tag_list
from frccad.fab.validate import hollows
from frccad.parts.bearings import half_hex_bearing
from frccad.parts.stock import HexShaft, Plate, RectTube, TurnedEnd, cut_ends
from frccad.team.profile import Accuracy, TeamProfile, load_profile
from frccad.units import inch
from frccad.values import MissingDataError

NINE = Hole(inch(0.196), for_fastener="10-32")  # a #9 drill, the usual 10-32 clearance hole
LOOSE = Hole(inch(0.257), for_fastener="10-32")  # an F drill leaves 1.7 mm of room round the same screw


REAL_DRILL_LENGTHS = manufacturing.drill_lengths


@pytest.fixture(autouse=True)
def _drill_lengths(monkeypatch: pytest.MonkeyPatch) -> None:
    """A 13/64 in jobber drill for every size: 2 7/16 in flute and 3 5/8 in overall (AutomationDirect)."""
    monkeypatch.setattr(manufacturing, "drill_lengths", lambda d: (inch(2.4375), inch(3.625)))


def drill_guides(part: MadePart, **options: Any) -> list[fab.DrillGuide]:
    """Guides without engraving, which build three times as fast. One test below keeps the text."""
    return [g.without_text() for g in fab.drill_guides(part, **options)]


def with_hand_accuracy(mm: float) -> TeamProfile:
    """Our team, but marking holes this well. Where marks are poor, a guide is worth moving along often."""
    team = load_profile()
    hand = team.accuracy[Accuracy.HAND].model_copy(update={"value": mm})
    return team.model_copy(update={"accuracy": {**team.accuracy, Accuracy.HAND: hand}})


POOR_MARKS = with_hand_accuracy(3.0)


def tube(y: float = 0.1, length: float = 8.0) -> RectTube:
    t = RectTube(length=inch(length), part_id="T-1")
    t.drill("top", inch(1), inch(y), NINE, through="wall")
    t.drill("top", inch(length - 0.5), inch(y), NINE, through="wall")
    return t


def failed(report: Report) -> set[str]:
    return {f.check for f in report.findings() if f.severity.value == "error"}


def start_and_end(part: MadePart) -> tuple[TubeGuide, TubeGuide]:
    first, second = drill_guides(part)
    assert isinstance(first, TubeGuide)
    assert isinstance(second, TubeGuide)
    return first, second


@pytest.fixture(scope="module")
def long_tube() -> RectTube:
    """Holes near both ends of a 20 in tube, so that it takes two guides."""
    return tube(length=20)


# The position of every bushing, against numbers worked out by hand --------------------------------------


def pocket_axes(guide: TubeGuide) -> list[tuple[float, float]]:
    """Pocket positions measured on the guide's solid."""
    want = {round(s.part.body + guide.press, 3) for s in guide.stations}
    found = {
        (round(h.axis.origin[0], 3), round(h.axis.origin[1], 3))
        for h in hollows(guide)
        if round(h.diameter, 3) in want
    }
    return sorted(found)


def test_bushings_are_where_a_tape_measure_says(long_tube: RectTube) -> None:
    start, end = start_and_end(long_tube)
    # From the start stop to a hole 1 in along the tube is 25.4 mm. The tube is 1 in wide, and 0.1 in to the
    # left of its middle is 0.6 in from the right side, which is the datum wall.
    assert pocket_axes(start) == [(pytest.approx(25.4), pytest.approx(2.54))]
    assert start.datum_wall == "-Y"
    assert inch(1) / 2 + 2.54 == pytest.approx(inch(0.6))
    # The other hole is 0.5 in from the end. Seen from the end the guide is turned round, so its datum wall
    # changes hands and the hole is on the other side of the middle.
    assert pocket_axes(end) == [(pytest.approx(12.7), pytest.approx(-2.54))]
    assert end.datum_wall == "+Y"


def test_good_guides_pass_every_check_and_warn_about_tight_holes(long_tube: RectTube) -> None:
    report = check_guides(long_tube, drill_guides(long_tube))
    assert report.ok, [f.message for f in report.findings()]
    assert not failed(report)
    # A #9 hole has 0.196 - 0.190 = 0.006 in (0.15 mm) of room round a 10-32 screw, less than a guide holds.
    warned = [f for f in report.findings() if f.severity.value == "warning"]
    assert {f.check for f in warned} == {"fixture.accuracy"}
    assert {round(f.limit or 0, 2) for f in warned} == {0.15}


def test_a_roomy_hole_needs_no_accuracy_warning() -> None:
    t = RectTube(length=inch(6), part_id="T-2")
    t.drill("top", inch(1), 0, LOOSE, through="wall")
    findings = check_guides(t, drill_guides(t)).findings()
    assert not [f for f in findings if f.severity.value in {"error", "warning"}]


def test_guide_follows_a_design_change_and_the_old_one_is_an_error(long_tube: RectTube) -> None:
    old = drill_guides(long_tube)[0]
    changed = replace(long_tube, holes=[])
    changed.drill("top", inch(1.5), 0, NINE, through="wall")
    report = check_guides(changed, old)
    assert {"fixture.revision", "fixture.holes"} <= failed(report)
    new = drill_guides(changed)[0]
    assert isinstance(new, TubeGuide)
    assert pocket_axes(new) == [(pytest.approx(38.1), pytest.approx(0.0))]
    assert new.revision != old.revision
    assert check_guides(changed, new).ok


def test_with_the_real_catalog_only_drill_lengths_may_be_unknown(
    long_tube: RectTube, monkeypatch: pytest.MonkeyPatch
) -> None:
    """The other tests supply a drill length. This one shows what a user gets, with or without one."""
    monkeypatch.setattr(manufacturing, "drill_lengths", REAL_DRILL_LENGTHS)
    report = check_guides(long_tube, drill_guides(long_tube))
    unknown = {f.check for f in report.findings() if f.severity.value == "unresolved"}
    assert unknown <= {"fixture.drill-reach"}
    assert report.ok == (not unknown)
    assert not failed(report)


# Planted faults ---------------------------------------------------------------------------------------


def test_moved_and_mirrored_bushings_are_found(long_tube: RectTube) -> None:
    good = drill_guides(long_tube)[0]
    one = good.stations[0]
    moved = replace(good, stations=(replace(one, x=one.x + 0.5),))
    mirrored = replace(good, stations=(replace(one, y=-one.y),))
    assert failed(check_guides(long_tube, moved)) == {"fixture.holes"}
    assert failed(check_guides(long_tube, mirrored)) == {"fixture.holes"}


def test_left_and_right_hand_parts_need_their_own_guides() -> None:
    left, right = tube(0.1), tube(-0.1)
    guide = drill_guides(left)[0]
    swapped = replace(guide, made_for=right.key)  # even with the version check fooled
    assert "fixture.holes" in failed(check_guides(right, swapped))


def test_bushings_too_close_and_drill_through_the_stop(long_tube: RectTube) -> None:
    good = drill_guides(long_tube)[0]
    one = good.stations[0]
    crowded = replace(
        good, stations=(one, replace(one, x=one.x + one.part.body + 1.0)),
        setups=(replace(good.setups[0], tags=("A1", "A2")),),
    )  # fmt: skip
    assert "fixture.pocket-walls" in failed(check_guides(long_tube, crowded))
    in_the_stop = replace(good, stations=(replace(one, x=-4.0, y=9.0),))
    assert "fixture.drill-path" in failed(check_guides(long_tube, in_the_stop))


class Hooked(TubeGuide):
    """Reaches under the tube, so that it cannot be lifted off."""

    def build(self, lod):  # type: ignore[no-untyped-def]
        s, a, d = (1 if self.datum_wall == "+Y" else -1), self.across / 2, self.depth
        wall = box(self.wall_frame("+Z"), (0, 10), (s * a, s * (a + 8)), (-d - 5, 0))
        lip = box(self.wall_frame("+Z"), (0, 10), (0, s * (a + 8)), (-d - 5, -d - 0.2))
        return join([super().build(lod), wall, lip])


class Hollowed(TubeGuide):
    """The datum wall does not reach the tube."""

    def build(self, lod):  # type: ignore[no-untyped-def]
        s, a = (1 if self.datum_wall == "+Y" else -1), self.across / 2
        return super().build(lod) - box(
            self.wall_frame("+Z"), (-20, 500), (s * (a - 1), s * (a + 1)), (-30, 0)
        )


def as_kind[T: TubeGuide](kind: type[T], guide: TubeGuide) -> T:
    return kind(**{f.name: getattr(guide, f.name) for f in fields(guide)})


def test_guides_that_cannot_come_off_or_do_not_touch_their_datum(long_tube: RectTube) -> None:
    good = start_and_end(long_tube)[0]
    assert failed(check_guides(long_tube, as_kind(Hooked, good))) == {"fixture.removal"}
    assert failed(check_guides(long_tube, as_kind(Hollowed, good))) == {"fixture.seating"}


def test_guides_that_do_not_fit_the_tube_the_printer_or_the_clamp(long_tube: RectTube) -> None:
    good, team = start_and_end(long_tube)[0], load_profile()
    assert "fixture.fit" in failed(check_guides(long_tube, replace(good, slack=0.1)))
    assert "fixture.fit" in failed(check_guides(long_tube, replace(good, across=good.across - 1)))
    small = team.model_copy(
        update={"printers": [team.printers[0].model_copy(update={"build_mm": (60.0, 60.0, 60.0)})]}
    )
    assert "fixture.printer" in failed(check_guides(long_tube, good, small))


def test_short_and_unknown_drills(long_tube: RectTube, monkeypatch: pytest.MonkeyPatch) -> None:
    guide = drill_guides(long_tube)[0]
    monkeypatch.setattr(manufacturing, "drill_lengths", lambda d: (inch(0.75), inch(1.75)))
    assert failed(check_guides(long_tube, guide)) == {"fixture.drill-reach"}

    def unknown(d: float) -> tuple[float, float]:
        raise MissingDataError("the length of jobber drills")

    monkeypatch.setattr(manufacturing, "drill_lengths", unknown)
    report = check_guides(long_tube, guide)
    assert "fixture.drill-reach" in {f.check for f in report.findings() if f.severity.value == "unresolved"}


# Other shapes and styles ------------------------------------------------------------------------------


def test_sleeve_drills_both_walls_and_corner_guide_works() -> None:
    t = RectTube(length=inch(5), part_id="T-3")
    t.drill("top", inch(1.5), inch(0.1), NINE)  # both walls
    (sleeve,) = drill_guides(t, style="slip_on")
    assert sorted(s.wall for s in sleeve.stations) == ["+Z", "-Z"]
    assert not failed(check_guides(t, sleeve))
    corners = drill_guides(t, style="corner")
    assert [g.setups[0].face for g in corners] == ["top", "bottom"]
    assert not failed(check_guides(t, corners))


def test_bushings_on_two_faces_of_one_guide() -> None:
    t = RectTube(length=inch(5), part_id="T-4")
    t.drill("top", inch(1), 0, NINE, through="wall")
    t.drill("right", inch(2), inch(0.25), NINE, through="wall")
    (guide,) = drill_guides(t, together=True)
    assert len({s.wall for s in guide.stations}) == 2
    assert not failed(check_guides(t, guide))


def test_large_hole_gets_a_pilot_and_shaft_and_plate_guides_pass() -> None:
    p = Plate(thickness=inch(0.25), size=(90, 60), part_id="P-1")
    p.drill("top", -30, -15, NINE)
    p.drill("top", 5, 5, inch(1.125), reason="clearance")
    p.drill("bottom", 32, 15, NINE)  # y reads mirrored on the bottom face
    (guide,) = drill_guides(p)
    assert [s.use for s in guide.stations] == ["drill", "pilot", "drill"]
    assert [(s.x, s.y) for s in guide.stations] == [(-30, -15), (5, 5), (32, -15)]
    assert not failed(check_guides(p, guide))

    s = HexShaft(length=inch(6), part_id="S-1", start_turn=TurnedEnd(inch(0.375), inch(0.5)))
    s.drill("flat2", inch(1.5), 0, NINE)
    (block,) = drill_guides(s)
    assert not failed(check_guides(s, block))


def side_plate(shaped: bool = False) -> Plate:
    """24 x 8 in: too long for the printer. Two rows of screws, and two bearings."""
    x, y = inch(12), inch(4)
    shape: Any = {"size": (2 * x, 2 * y)}
    if shaped:  # both lower corners cut off, so that the finished lower edge starts 9 in from the left
        shape = {"outline": ((-x, 0), (-inch(3), -y), (inch(3), -y), (x, 0), (x, y), (-x, y))}
    p = Plate(thickness=inch(0.25), part_id="P-9", **shape)
    for i in (-11, -8, -5.5, -3, -0.5, 2, 4.5, 7.5, 11):
        p.drill("top", inch(i), inch(0.75), NINE)
        p.drill("top", inch(i), inch(3.25), LOOSE)
    p.drill("top", inch(-1.75), inch(2), inch(1.125))
    p.drill("top", inch(6), inch(2), inch(1.125))
    return p


def plain_pan() -> Plate:
    """A belly pan of 26 x 26 in, with rivets along its edges and screws in the middle."""
    p = Plate(thickness=inch(0.125), size=(inch(26), inch(26)), part_id="P-13")
    for i in range(-12, 13, 4):
        p.drill("top", inch(i), -inch(12.5), NINE)
        p.drill("top", inch(i), inch(12.5), NINE)
    for x, y in ((-3, -2), (3, -2), (-3, 4), (3, 4)):
        p.drill("top", inch(x), inch(y), LOOSE)
    return p


def pinned_rail() -> RectTube:
    t = RectTube(length=inch(60), part_id="T-11")
    for i in range(15):
        t.drill("top", inch(2 + 4 * i), 0, NINE, through="wall")
    return t


def by_guides(guides: list[fab.DrillGuide]) -> list[str]:
    return sorted(
        tag
        for g in guides
        for s in g.setups
        for x, tag in zip(g.stations, s.tags, strict=True)
        if x.use != "pin"
    )


@pytest.mark.parametrize("shaped", [False, True])
def test_a_plate_larger_than_the_printer_gets_guides_that_slide_along_its_edge(shaped: bool) -> None:
    p = side_plate(shaped)
    guides = drill_guides(p, team=POOR_MARKS)
    assert [g.setups[0].locate for g in guides] == ["stop"] + ["pin"] * (len(guides) - 1)
    assert [g.setups[0].chain for g in guides] == list(range(len(guides)))  # each is pinned to the one before
    report = check_guides(p, guides, POOR_MARKS)
    assert not failed(report)
    assert not [f for f in report.findings() if "no guide here" in f.message]
    assert by_guides(guides) == sorted(r.tag for r in hole_table(p))  # every hole, and none of them twice
    for g in guides[1:]:
        assert isinstance(g, PlateGuide)
        assert g.fences == (False, True)
        assert set(g.rests_on()) == {"the drilled face", "the lower edge"}


@pytest.mark.parametrize("part", [side_plate(), side_plate(shaped=True), plain_pan(), pinned_rail()])
def test_no_guide_is_less_accurate_than_marking_from_paper(part: MadePart) -> None:
    """Found on a belly pan: its fifth guide put a hole within 1.90 mm, and paper is good to 0.80 mm."""
    team = load_profile()
    paper = team.accuracy[Accuracy.HAND].value
    guides = drill_guides(part)
    errors = [place_error(g, i, team) for g in guides for i in range(len(g.setups))]
    assert max(errors) < paper
    assert max(errors) > team.accuracy[Accuracy.GUIDE].value  # one move is still better than paper
    # One move more would be worse than paper, so the holes further on are left for the template, by name.
    assert max(errors) + min(errors) > paper
    left = [r.tag for r in hole_table(part) if r.tag not in by_guides(guides)]
    assert left
    said = [f.message for f in check_guides(part, guides).findings() if "no guide here" in f.message]
    assert said == [f"no guide here drills {tag_list(left)}"]


def test_marks_that_are_as_good_as_a_guide_make_guides_useless() -> None:
    with pytest.raises(FabError, match="as good as a guide"):
        drill_guides(tube(), team=with_hand_accuracy(0.3))


def test_a_guide_from_the_far_end_is_right_from_that_end() -> None:
    """The cut length moves its holes from START. That is no fault of the guide, but it must be said."""
    t = RectTube(length=inch(20), part_id="T-9")
    t.drill("top", inch(1), 0, NINE, through="wall")
    t.drill("top", inch(18), 0, NINE, through="wall")
    team = load_profile()
    ends = {
        s.end: (place_error(g, i, team), sum(v for _, v in error_stack(g, i, team)))
        for g in drill_guides(t)
        for i, s in enumerate(g.setups)
    }
    assert ends["start"] == (pytest.approx(0.3), pytest.approx(0.3))
    assert ends["end"] == (pytest.approx(0.3), pytest.approx(1.1))


def test_a_drill_that_would_lean_too_far_gets_a_guide_on_each_wall() -> None:
    """After one move 0.70 mm is used up, and a drill through both walls leans by 0.11 mm more."""
    t = RectTube(length=inch(30), part_id="T-10")
    t.drill("left", inch(8), 0, NINE)
    (alone,) = drill_guides(t)
    assert alone.stations[0].both  # 0.30 + 0.11 mm is still better than paper
    t.drill("left", inch(15), 0, NINE)
    guides = drill_guides(t)
    moved = [(s.face, x.both) for g in guides for s in g.setups if s.chain for x in g.stations]
    assert sorted(set(moved)) == [("left", False), ("right", False)]
    report = check_guides(t, guides)
    assert not failed(report)
    assert not [f for f in report.findings() if "no guide here" in f.message]


def test_a_tall_plate_slides_the_other_way_and_starts_well_before_its_holes() -> None:
    p = Plate(thickness=inch(0.125), size=(inch(8), inch(20)), part_id="P-10")
    for x in (-3, 3):
        p.drill("top", inch(x), -inch(3), NINE)
        p.drill("top", inch(x), inch(3), NINE)
    corner, far = drill_guides(p)
    assert isinstance(far, PlateGuide)
    assert (corner.setups[0].locate, far.setups[0].locate) == ("stop", "pin")
    assert far.fences == (True, False)
    # The guide starts before the pin, so that its fence has enough edge to lie against.
    assert far.setups[0].shift < inch(7)
    report = check_guides(p, [corner, far])
    assert not failed(report)
    assert [f.measured for f in report.findings() if "along by pin" in f.message] == [
        pytest.approx(0.7, abs=0.01)
    ]


@pytest.mark.parametrize("bottom", [(0, 0), (-200, -80)])
def test_one_face_without_a_guide_does_not_cost_the_others_theirs(bottom: tuple[float, float]) -> None:
    """A single blind hole in the middle of the bottom used to take all the guides of the top with it."""
    p = Plate(thickness=inch(0.5), size=(500, 260), part_id="P-12")
    for x in (-220, -120):
        for y in (-100, 0):
            p.drill("top", x, y, NINE)
    top = by_guides(drill_guides(p))
    assert len(top) == 4
    p.drill("bottom", *bottom, Hole(inch(0.196), depth=6))
    guides = drill_guides(p)
    [blind] = [r.tag for r in hole_table(p) if r.face == "bottom"]
    reached = bottom != (0, 0)
    assert by_guides(guides) == sorted([*top, blind] if reached else top)
    said = [f.message for f in check_guides(p, guides).findings() if "no guide here" in f.message]
    assert bool(said) != reached
    if not reached:
        assert blind in said[0]
        with pytest.raises(FabError, match=rf"{blind} on the bottom of .*use the paper template there"):
            drill_guides(p, faces=["bottom"])


def test_holes_out_of_reach_from_both_edges_are_named() -> None:
    p = Plate(thickness=inch(0.25), size=(inch(14), inch(13)), part_id="P-11")
    for x, y in ((-6, -5.5), (5, -5.5), (-6, 5.5), (5, 5.5)):
        p.drill("top", inch(x), inch(y), NINE)
    report = check_guides(p, drill_guides(p))
    assert not failed(report)
    [left] = [f.message for f in report.findings() if "no guide here drills" in f.message]
    [far] = [r for r in hole_table(p) if min(r.from_end, r.from_edge) > inch(10)]
    assert left.split()[-1] == far.tag  # the corner across from the datum corner, and only that one


# Groups far from every edge -----------------------------------------------------------------------------

ROOMY = Hole(inch(7 / 32), for_fastener="10-32")


def far_plate(turned: float = 0.0, size: tuple[float, float] = (535, 480)) -> tuple[Plate, list[str]]:
    """A plate with the three holes of a tube plug where no guide reaches from an edge."""
    p = Plate(thickness=inch(0.25), size=size, part_id="P-12")
    for n in (-1, 0, 1):
        a = math.radians(turned)
        p.drill("top", 90 + n * 12.7 * math.cos(a), 60 + n * 12.7 * math.sin(a), ROOMY)
    return p, [r.tag for r in hole_table(p)]


@pytest.mark.parametrize("turned", [0, 37, 90])
def test_a_group_far_from_every_edge_gets_a_guide_that_is_turned_to_a_line(turned: float) -> None:
    p, tags = far_plate(turned)
    with pytest.raises(FabError, match="use the paper template there"):
        drill_guides(p)
    [guide] = group_guides(p, [tags])
    report = check_guides(p, guide)
    assert not failed(report), [f.message for f in report.findings()]
    assert not [f for f in report.findings() if f.severity.value in {"warning", "unresolved"}]
    assert {*guide.setups[0].tags} == {*tags}
    assert guide.setups[0].tags[0] == tags[1]  # the middle one is drilled by hand
    assert guide.line is not None
    assert guide.size[1 - guide.line] >= 100  # the side that is laid along the line
    d = datum(p, "top")
    away = (guide.corner[0] - d.x0) * d.way if guide.line == 0 else (guide.corner[1] - d.y0) * d.side
    assert away / inch(1 / 8) == pytest.approx(round(away / inch(1 / 8)), abs=1e-4)
    # The LINE side is one flat face, all the way down to the plate, where the line is.
    corner, sides = guide.corner[guide.line], []
    for f in guide.without_text().shape().faces():
        low, high = f.bounding_box().min, f.bounding_box().max
        if max(abs((v.X, v.Y)[guide.line] - corner) for v in (low, high)) < 1e-6:
            sides.append((low.Z, high.Z))
    assert sides == [pytest.approx((0, guide.top), abs=1e-6)]


def test_a_group_guide_drills_the_hole_in_its_middle_too_and_leaves_out_what_it_must() -> None:
    p, _ = far_plate()
    p.holes.clear()
    for x, y in ((-25, -5), (-18, 18), (25, 5), (18, -18)):
        p.drill("top", 90 + x, 60 + y, ROOMY)
    p.drill("top", 90, 60, Hole(inch(0.875)))
    big, *small = sorted(hole_table(p), key=lambda r: -r.hole.hole.diameter)
    tags = [r.tag for r in small]
    [guide] = group_guides(p, [tags])
    assert {*guide.setups[0].tags} == {big.tag, *tags}
    assert guide.setups[0].tags[0] != big.tag
    assert not failed(check_guides(p, guide))
    [guide] = group_guides(p, [tags], skip=[big.tag])
    assert {*guide.setups[0].tags} == {*tags}
    assert group_guides(p, [tags], skip=tags[:1]) == []


def test_no_hole_is_drilled_through_two_guides_that_stand_on_one_hole() -> None:
    """The guide for the outer pattern took a hole of the inner one. A second guide then drills beside it."""
    p = Plate(thickness=inch(0.25), size=(600, 480), material="polycarbonate", part_id="F-13", name="Side")
    for x, y in ((-40, -30), (40, -30), (-40, 30), (40, 30), (-12.7, 0), (0, 0), (12.7, 0), (0, 25)):
        p.drill("top", x, y, NINE)
    rows = {(r.hole.x, r.hole.y): r.tag for r in hole_table(p)}
    outer = [rows[x, y] for x in (-40, 40) for y in (-30, 30)]
    inner = [rows[x, 0] for x in (-12.7, 0, 12.7)]
    guides = group_guides(p, [outer, inner])
    drilled = [set(g.setups[0].tags) for g in guides]
    assert drilled == [{*outer, rows[0, 25]}, set(inner)]


def test_a_group_that_no_guide_can_hold_gets_none() -> None:
    p = Plate(thickness=inch(0.25), size=(900, 900), part_id="P-13")
    for x in (-150, 150):
        p.drill("top", x, 0, ROOMY)  # wider than the printer
    for x in (-4, 4):
        p.drill("top", x, 200, ROOMY)  # no plastic between two bushings
    wide, close = ([r.tag for r in hole_table(p) if (r.hole.y > 100) is up] for up in (False, True))
    assert group_guides(p, [wide, close]) == []
    why, _ = why_no_guide(p, wide, load_profile())
    assert re.fullmatch(r"a guide for them is 12\.\d+ in long, and the printer makes 9\.\d+ in", why)
    assert "too close for two bushings" in why_no_guide(p, close, load_profile())[0]


@pytest.mark.parametrize("at", [(0, 0), (-90, 60), (150, -40), (60, 125)])
@pytest.mark.parametrize("turned", [0, 40, 90])
def test_two_common_clamps_reach_a_guide_that_stands_on_one_hole(at, turned) -> None:
    """The marks were up to 10.5 in from every edge, and a 6 in C-clamp reaches 3.5 in."""
    p = Plate(thickness=inch(0.25), size=(620, 500), part_id="P-15")
    for n in (-1, 0, 1):
        x, y = (12.7 * n * f(math.radians(turned)) for f in (math.cos, math.sin))
        p.drill("top", at[0] + x, at[1] + y, ROOMY)
    team = load_profile()
    [guide] = group_guides(p, [["A1", "A2", "A3"]])
    assert clamps_reach(p, guide) <= team.limits["clamp_reach_mm"].value
    (ax, ay), (bx, by) = guide.pads
    edges = {
        "left": (ax + 310, bx + 310), "right": (310 - ax, 310 - bx), "low": (ay + 250, by + 250),
        "high": (250 - ay, 250 - by),
    }  # fmt: skip
    first, second = (min(edges, key=lambda e: edges[e][i]) for i in (0, 1))
    if first == second:  # side by side, so that neither clamp is in the other's way
        assert abs(ay - by if first in {"left", "right"} else ax - bx) > 48
    assert not failed(check_guides(p, guide))
    for pads in (guide.pads[:1], ((at[0] + 40, at[1]), guide.pads[1])):  # it turns, or no clamp gets there
        assert "fixture.clamps" in failed(check_guides(p, replace(guide, pads=pads)))


def test_the_true_reason_is_given_when_no_guide_holds_a_group() -> None:
    team = load_profile()
    p = Plate(thickness=inch(0.25), size=(900, 900), part_id="P-16")
    p.drill("top", -13, 0, ROOMY)
    p.drill("top", 13, 0, ROOMY)
    assert group_guides(p, [["A1", "A2"]]) == []
    why, what = why_no_guide(p, ["A1", "A2"], team)
    assert "to where a common clamp reaches, 3.425 in from an edge of the plate" in why
    assert "nearer to an edge" in what
    small = Plate(thickness=inch(0.125), size=(100, 100), part_id="P-17")
    for x in (-15, 15):
        small.drill("top", x, 0, Hole(2.2, for_fastener="M2"))
    why, what = why_no_guide(small, ["A1", "A2"], team)
    assert "the catalog has no drill bushing for #43" in why
    assert "add a bushing for it to the catalog, with its source" in what
    small.holes.clear()
    small.drill("top", -30, 0, ROOMY)
    small.drill("top", 30, 0, ROOMY)
    assert why_no_guide(small, ["A1", "A2"], team) == ("", "")


def test_how_far_the_holes_of_a_group_are_off_beside_each_other() -> None:
    """With the worst errors that the team's numbers allow, a screw goes in as :func:`group_error` says."""
    team, chance = load_profile(), random.Random(7)
    one = team.accuracy[Accuracy.GUIDE].value
    p, tags = far_plate()
    [guide] = group_guides(p, [tags])
    said = group_error(p, [guide], tags, team)
    play = 2 * (said - one)
    assert play == pytest.approx(0.1, abs=0.01)  # the drill in its bushing and in the first hole
    assert said < (ROOMY.diameter - 4.826) / 2  # all the room that a #10 screw has in a 7/32 in hole
    for _ in range(500):
        off = [one * complex(math.cos(a), math.sin(a)) for a in (chance.uniform(0, 7) for _ in range(3))]
        off[0] *= 1 + play / one  # the first hole was there before the guide was
        shift = off[0] / abs(off[0]) * play / 2  # the bought part takes half of it
        assert max(abs(o - shift) for o in off) <= said + 1e-9
    paper = team.accuracy[Accuracy.HAND].value
    assert group_error(p, [], tags, team) == paper
    near = Plate(thickness=inch(0.25), size=(200, 200), part_id="P-14")
    for x in (-60, -30):
        near.drill("top", x, -60, ROOMY)
    assert group_error(near, drill_guides(near), ["A1", "A2"], team) == one
    assert place_error(guide, 0, team) == paper  # on the plate it is as good as the mark for its first hole
    assert paper < turned_error(p, guide, team) < 1.1 * paper


def test_a_group_guide_names_its_line_and_all_its_holes(monkeypatch: pytest.MonkeyPatch) -> None:
    for turned in (0, 90):
        p, tags = far_plate(turned)
        [guide] = group_guides(p, [tags])
        text = engraved(guide, monkeypatch)
        assert {*tags, "CLAMP"} <= {*text}
        assert text[0].split() == ["LINE"] * 3
        assert text[1] == f"P-12 {guide.revision} TOP FACE  A=#21"


def test_random_plates_get_guides_that_pass_every_check() -> None:
    rng = random.Random(2852)
    for n in range(8):
        w, h = rng.uniform(200, 650), rng.uniform(100, 320)
        p = Plate(thickness=inch(0.25), size=(w, h), part_id=f"R-{n}")
        while len(p.holes) < 6:
            x, y = rng.uniform(25 - w / 2, w / 2 - 25), rng.uniform(25 - h / 2, h / 2 - 25)
            if all(math.hypot(x - o.x, y - o.y) > 45 for o in p.holes):
                p.drill("top", x, y, rng.choice([NINE, LOOSE, Hole(inch(1.125))]))
        report = check_guides(p, drill_guides(p))
        assert not failed(report), (n, w, h, [f.message for f in report.findings()])


def test_a_plate_guide_moved_to_the_wrong_place_is_found() -> None:
    p = side_plate()
    first, second, *others = drill_guides(p)
    assert isinstance(second, PlateGuide)
    off = replace(second, corner=(second.corner[0], second.corner[1] - 1.0))
    assert "fixture.seating" in failed(check_guides(p, [first, off, *others]))
    alone = [f for f in check_guides(p, second).findings() if f.check == "fixture.pins"]
    assert [f.severity.value for f in alone] == ["unresolved"]


def test_long_part_is_split_and_one_guide_serves_the_repeats() -> None:
    t = RectTube(length=inch(47), part_id="T-5")
    for i in range(31):
        t.drill("top", inch(0.5 + 1.5 * i), 0, NINE, through="wall")
    guides = drill_guides(t, team=POOR_MARKS)
    assert len(guides) == 3  # one for each end, and one that moves along
    moved = [s for g in guides for s in g.setups if s.locate == "pin"]
    assert [s.chain for s in moved] == [1, 2, 3, 4]
    drilled = {tag for g in guides for s in g.setups for tag in s.tags}
    assert drilled == {r.tag for r in hole_table(t)}


def test_crowded_holes_shrink_their_bushings_until_there_is_room_or_stop() -> None:
    """Found with random parts: the choice used to give up early and leave thin plastic."""

    def plate(gap: float) -> Plate:
        p = Plate(thickness=inch(0.25), size=(120, 80), part_id="P-7")
        p.drill("top", 0, 0, inch(0.5))
        p.drill("top", gap, 0, LOOSE)
        return p

    # The holes need 6.35 + 3.26 = 9.61 mm. At 9.8 mm two 1/4 in bushings leave 9.8 - 6.35 = 3.4 mm between.
    (tight,), (far,) = drill_guides(plate(9.8)), drill_guides(plate(40))
    assert max(s.part.body for s in tight.stations) < min(s.part.body for s in far.stations)
    assert not failed(check_guides(plate(9.8), tight))
    small = Plate(thickness=inch(0.25), size=(120, 80), part_id="P-8")
    small.drill("top", 0, 0, NINE)
    small.drill("top", 7, 0, NINE)  # 7 - 6.35 leaves 0.65 mm
    with pytest.raises(fab.HolesTooCloseError):
        drill_guides(small)


# Holes through both walls -----------------------------------------------------------------------------


def side_bolt(size: float = 0.196) -> RectTube:
    """A bolt through the 1 in side of 1 x 2 in tube: both walls."""
    t = RectTube(length=inch(6), part_id="BW-1")
    t.drill("left", inch(3), inch(0.3), inch(size))
    return t


def messages(report: Report, severity: str) -> str:
    return " / ".join(f.message for f in report.findings() if f.severity.value == severity)


def test_hole_through_both_walls_is_drilled_in_one_go_when_the_drill_reaches() -> None:
    t = side_bolt()
    (guide,) = drill_guides(t)
    (bushing,) = guide.stations
    assert bushing.both
    report = check_guides(t, guide)
    assert report.ok, messages(report, "error")
    assert not messages(report, "warning")
    # Clearance 0.0014 in over a 0.5 in bushing, and the far wall is 1 in further than the near one's top.
    assert "lean to the far wall 0.1" in messages(report, "info")
    # The same guide used through one wall only leaves the other wall whole, and says so.
    near = replace(guide, stations=(replace(bushing, both=False),))
    assert "no guide here drills A1 in the right wall" in messages(check_guides(t, near), "warning")


@pytest.mark.parametrize("lengths", [(inch(1), inch(2.5)), None])
def test_hole_through_both_walls_gets_two_guides_when_the_drill_is_short_or_of_unknown_length(
    lengths: tuple[float, float] | None, monkeypatch: pytest.MonkeyPatch
) -> None:
    def table(d: float) -> tuple[float, float]:
        if lengths is None:
            raise MissingDataError("the length of jobber drills")
        return lengths

    # 2.5 in less 1 in in the chuck leaves 1.5 in. The guide takes 0.6 in, and the tube is 1 in across.
    monkeypatch.setattr(manufacturing, "drill_lengths", table)
    t = side_bolt()
    guides = drill_guides(t)
    assert [(g.setups[0].face, g.stations[0].both) for g in guides] == [("left", False), ("right", False)]
    report = check_guides(t, guides)
    assert not messages(report, "error")
    assert "no guide here drills" not in messages(report, "warning")
    alone = check_guides(t, guides[0])
    assert "no guide here drills A1 in the right wall" in messages(alone, "warning")


def test_reach_is_measured_to_the_wall_that_the_drill_must_get_through() -> None:
    t = side_bolt()
    (guide,) = drill_guides(t)
    # Guide 0.65 in, tube 1 in, drill point and 2 mm more: 1.8 in. A drill with 1.5 in below the chuck is
    # long enough for one wall and not for two.
    with pytest.MonkeyPatch.context() as m:
        m.setattr(manufacturing, "drill_lengths", lambda d: (inch(1), inch(2.5)))
        assert failed(check_guides(t, guide)) == {"fixture.drill-reach"}


def test_large_hole_and_sleeve_drill_each_wall_from_its_own_side() -> None:
    big = side_bolt(1.125)
    big.holes[0] = replace(big.holes[0], y=0)
    assert [(g.setups[0].face, g.stations[0].both) for g in drill_guides(big)] == [
        ("left", False),
        ("right", False),
    ]
    (sleeve,) = drill_guides(side_bolt(), style="slip_on")  # there is plastic behind the far wall
    assert [s.both for s in sleeve.stations] == [False, False]


# Guides that are moved along with a pin ---------------------------------------------------------------


def pinned_tube(*holes: tuple[float, float, float], length: float = 30) -> RectTube:
    t = RectTube(length=inch(length), part_id="PIN-1")
    for x, y, d in holes:
        t.drill("left", inch(x), inch(y), inch(d), through="wall")
    return t


MIXED = [
    # A 0.257 in hole close to a smaller one gets only a pilot, and the next guide is pinned there.
    pinned_tube((2.5, -0.5, 0.257), (4.75, -0.5, 0.196), (5.25, -0.5, 0.257), (10.75, -0.5, 0.257)),
    pinned_tube((5.75, 0.5, 0.257), (6.25, 0.5, 0.196), (8.5, 0.5, 0.196), (18, 0, 0.257),
                (18.5, 0, 0.196), (28.5, 0.5, 0.257)),
    # A mix of sizes in the last column, and a bearing hole that no pin can fill.
    pinned_tube((6, 0.6, 0.196), (6, -0.6, 0.257), (7, 0, 1.125), (12, 0, 0.196)),
]  # fmt: skip


@pytest.mark.parametrize("t", MIXED)
def test_pin_is_the_drill_that_made_its_hole(t: RectTube) -> None:
    guides = drill_guides(t)
    made: dict[str, float] = {}
    pins = 0
    for guide in guides:
        for setup in guide.setups:
            for station, tag in zip(guide.stations, setup.tags, strict=True):
                if station.use == "pin":
                    assert station.part.bore == pytest.approx(made[tag])
                    pins += 1
                else:
                    made[tag] = station.part.bore
    assert pins
    report = check_guides(t, guides)
    assert report.ok, messages(report, "error")


def test_pin_of_the_wrong_size_or_in_an_unknown_hole_is_found() -> None:
    t = MIXED[0]
    first, moved = drill_guides(t)
    k = next(i for i, s in enumerate(moved.stations) if s.use == "pin")
    # A2 is drilled to 0.201 in as a pilot. A pin of its finished size, 0.257 in, does not go in.
    big = next(b for b in bushing_choices(inch(0.257)) if b.length == moved.stations[k].part.length)
    wrong = replace(moved.stations[k], bushing=big.part_number or "")
    swapped = replace(moved, stations=tuple(wrong if i == k else s for i, s in enumerate(moved.stations)))
    report = check_guides(t, [first, swapped])
    assert "fixture.pins" in failed(report)
    assert "A2 was drilled" in messages(report, "error")
    alone = check_guides(t, moved)
    assert "size of the hole for the pin is not known" in messages(alone, "unresolved")


# Clamps -----------------------------------------------------------------------------------------------


@pytest.mark.parametrize("long", [0.75, 1.0, 1.5, 2.0, 3.0])
def test_clamps_of_a_short_tube_are_over_the_tube(long: float) -> None:
    t = RectTube(length=inch(long), part_id="SHORT")
    t.drill("top", inch(long / 2), 0, NINE, through="wall")
    (guide,) = drill_guides(t)
    assert isinstance(guide, TubeGuide)
    assert guide.screws
    assert all(3 < x < inch(long) - 3 for x in guide.screws)
    assert all(12 <= x <= inch(long) - 12 for x, _ in guide.clamp_pads())  # half a clamp foot
    assert not failed(check_guides(t, guide))


def test_clamp_in_the_air_or_in_a_hole_is_found() -> None:
    t = RectTube(length=inch(1.5), part_id="SHORT")
    t.drill("top", inch(0.75), 0, NINE, through="wall")
    (guide,) = drill_guides(t)
    assert isinstance(guide, TubeGuide)
    for moved in (replace(guide, screws=(inch(1.6),)), replace(guide, pads=((inch(1.6), 0.0),))):
        assert "fixture.clamps" in failed(check_guides(t, moved))
    # A 0.5 in hole in the 1 in side is where the far screw would push: 6 mm below the top face.
    side = RectTube(length=inch(6), width=inch(2), height=inch(1), part_id="SIDE")
    side.drill("top", inch(3), 0, NINE, through="wall")
    side.drill("left", inch(3) + 22, 0, inch(0.5), through="wall")
    guide = next(g for g in drill_guides(side) if g.setups[0].face == "top")
    assert isinstance(guide, TubeGuide)
    apart = [math.hypot(x - inch(3) - 22, inch(0.5) - 6) for x in guide.screws]
    assert min(apart) > inch(0.25) + 2.5  # the hole's radius and half a 10-32 screw
    there = replace(guide, screws=(inch(3) + 22,))
    assert "pushes where the part has a hole" in messages(check_guides(side, there), "warning")
    stub = RectTube(length=10, part_id="STUB")
    stub.drill("top", 5, 0, NINE, through="wall")
    with pytest.raises(FabError, match="too short to clamp"):
        drill_guides(stub)


def test_clamp_screw_of_a_shaft_guide_presses_on_a_flat() -> None:
    s = HexShaft(
        length=inch(3), part_id="S-3", start_turn=TurnedEnd(inch(0.375), inch(1)),
        end_turn=TurnedEnd(inch(0.375), inch(0.75)),
    )  # fmt: skip
    s.drill("flat0", inch(0.4), 0, NINE)
    (guide,) = drill_guides(s)
    assert isinstance(guide, ShaftGuide)
    assert all(inch(1) < x < inch(2.25) for x in guide.screws)  # between the two turned ends
    assert not failed(check_guides(s, guide))  # the hole is in the turned end, below the flats
    assert "fixture.clamps" in failed(check_guides(s, replace(guide, screws=(inch(2.5),))))


# Engraving --------------------------------------------------------------------------------------------


def engraved(guide: fab.DrillGuide, monkeypatch: pytest.MonkeyPatch) -> list[str]:
    said: list[str] = []
    monkeypatch.setattr(guides_module, "engrave", lambda lines, *a, **k: said.extend(lines) or [])
    guide._labels()
    return said


def test_engraving_names_every_hole_and_every_place(monkeypatch: pytest.MonkeyPatch) -> None:
    t = RectTube(length=inch(12), part_id="COL")
    t.drill("left", inch(3), inch(-0.5), inch(0.257), through="wall")
    t.drill("left", inch(3), inch(0.4), inch(0.196), through="wall")
    text = engraved(drill_guides(t)[0], monkeypatch)
    # Y of the left face points down, so B1 is nearer to the bottom, which is the datum wall.
    assert "B1 A1" in text
    row = RectTube(length=inch(8), part_id="ROW")
    for y in (-0.6, 0, 0.6):
        row.drill("left", inch(3), inch(y), inch(0.196), through="wall")
    assert "A3-A1" in engraved(drill_guides(row)[0], monkeypatch)
    shaft = HexShaft(length=inch(12), part_id="SHF")
    for x in (1, 11):
        shaft.drill("flat0", inch(x), 0, inch(0.196))
    (guide,) = drill_guides(shaft)
    assert [s.end for s in guide.setups] == ["start", "end"]
    text = engraved(guide, monkeypatch)
    assert "START FLAT0 / END FLAT0" in text
    assert text.count("#9") == 2  # the legend, and beside the bushing, because the hole's name differs


def test_legend_tells_apart_two_drills_for_one_letter(monkeypatch: pytest.MonkeyPatch) -> None:
    text = " ".join(engraved(drill_guides(MIXED[0])[0], monkeypatch))
    assert "A1=F A2=#7 B=#9" in text  # A2 has no room for a bushing of its full size, so it gets a pilot


def test_hole_that_an_angled_end_cuts_away_is_refused() -> None:
    """Found with random parts: the guide was made, and pointed at air."""
    t = RectTube(length=inch(8), part_id="T-8", end_cut=cut_ends("end", -45, "top"))  # long point on the left
    t.drill("right", inch(7.7), 0, NINE, through="wall")
    with pytest.raises(FabError, match=r"no metal at the centre of A1.*angled end"):
        drill_guides(t)
    kept = RectTube(length=inch(8), part_id="T-8", end_cut=cut_ends("end", 45, "top"))  # and on the right
    kept.drill("right", inch(7.0), 0, NINE, through="wall")
    assert not failed(check_guides(kept, drill_guides(kept)))


def test_a_hole_that_no_guide_reaches_is_left_for_the_template() -> None:
    t = RectTube(length=inch(70), part_id="T-6")
    t.drill("top", inch(35), 0, NINE, through="wall")
    with pytest.raises(FabError, match=r"A1 on the top of .*use the paper template there"):
        drill_guides(t)
    assert split([], 100, 50, moves=1) == []


def test_messages_say_what_to_do() -> None:
    with pytest.raises(FabError, match="no holes"):
        drill_guides(RectTube(length=100))
    t = RectTube(length=200)
    t.drill("top", 40, 0, NINE)
    t.drill("top", 47, 0, NINE)
    with pytest.raises(FabError, match="paper template") as caught:
        drill_guides(t)
    assert isinstance(caught.value, fab.HolesTooCloseError)
    (guide,) = drill_guides(t, faces=["top"], skip=[caught.value.tag])
    assert guide.setups[0].tags == ("A1",)
    report = check_guides(t, guide)
    assert any("no guide here drills A2" in f.message for f in report.findings())  # never left out silently
    with pytest.raises(FabError, match="top, bottom, left, right"):
        drill_guides(tube(), faces=["front"])


def test_hole_table_measures_every_face_from_the_same_corner() -> None:
    """A hole through both side walls must be the same distance from the bottom, whichever side is read."""
    t = RectTube(length=200)
    for face, frame in t.faces().items():
        d = datum(t, face)
        # The corner where the right and bottom faces meet, 10 mm from the start.
        x, y, _ = frame.inverse().point((10, -t.width / 2, -t.height / 2))
        along, across = d.measure(x, y)
        assert along == pytest.approx(10)
        assert across == pytest.approx(0), face


# Files and other fixtures -----------------------------------------------------------------------------


def test_stl_lies_on_the_bed_the_right_way_up(tmp_path, long_tube: RectTube) -> None:  # type: ignore[no-untyped-def]
    guide = fab.drill_guides(long_tube)[0]
    assert guide.engraved
    data = guide.write_stl(tmp_path / "guide.stl").read_bytes()
    n = struct.unpack("<I", data[80:84])[0]
    rows = np.frombuffer(data[84:], dtype=[("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    v = rows["v"].astype(float)
    assert len(rows) == n
    assert v[..., 2].min() == pytest.approx(0, abs=1e-4)
    volume = np.einsum("ij,ij->i", v[:, 0], np.cross(v[:, 1], v[:, 2])).sum() / 6
    assert volume == pytest.approx(guide.shape().volume, rel=2e-3)  # positive, so the surface faces out
    # The roof, which is the widest flat, is on the bed.
    flat = np.abs(v[..., 2]).max(axis=1) < 1e-4
    area = np.linalg.norm(np.cross(v[:, 1] - v[:, 0], v[:, 2] - v[:, 0]), axis=1) / 2
    assert area[flat].sum() > 0.4 * np.prod([np.ptp(v[..., k]) for k in (0, 1)])


def test_bushings_sit_in_their_pockets_without_overlap(long_tube: RectTube) -> None:
    from frccad.checks.interference import find_overlaps

    bench = put_on(long_tube, drill_guides(long_tube)[0])
    # The pocket is larger than the largest bushing by the printer's press clearance, so nothing overlaps.
    assert find_overlaps(bench.parts()) == []
    bush = next(p.part for p in bench.parts() if p.path == "bushing1")
    assert bush.bore == pytest.approx(inch(0.196), abs=0.01)  # type: ignore[attr-defined]


@pytest.mark.parametrize(
    ("end", "angle", "face"),
    [("end", 30, "top"), ("start", 25, "top"), ("end", -40, "left"), ("start", -20, "left")],
)
def test_miter_guide_slot_lies_on_the_cut(end: str, angle: float, face: str) -> None:
    cut = cut_ends(end, angle, face)  # type: ignore[arg-type]
    t = RectTube(length=200, part_id="M-1", **{f"{end}_cut": cut})  # type: ignore[arg-type]
    guide = miter_guide(t, end).without_text()
    assert check_guides(t, guide).ok, [f.message for f in check_guides(t, guide).findings()]
    wrong = replace(guide, long_side=-guide.long_side)
    assert isinstance(wrong, MiterGuide)
    assert "fixture.marks" in failed(check_guides(t, wrong))


def test_punch_template_marks_the_holes_and_square_ends_need_no_guide() -> None:
    t = tube(length=5)
    template = punch_template(t, "top").without_text()
    assert check_guides(t, template).ok
    label, x, y, size = template.marks[0]
    assert "fixture.marks" in failed(check_guides(t, replace(template, marks=((label, x + 1, y, size),))))
    assert size == pytest.approx(inch(12 / 64))  # the largest 1/64 in step that enters a 0.196 in hole
    with pytest.raises(FabError, match="stop block"):
        miter_guide(t, "end")


def test_simple_fixtures_have_the_sizes_they_promise() -> None:
    gauge = SpacingGauge.between_rollers(centers=100, diameters=(50, 40), tolerance=0.5)
    lo, hi = gauge.bounds()
    assert (gauge.go, gauge.no_go) == (54.5, 55.5)  # 100 - 45 = 55
    assert hi[1] - lo[1] == pytest.approx(55.5)
    corner = SquaringCorner(leg=80)
    a, b = corner.interface("side_a").frame.z_axis, corner.interface("side_b").frame.z_axis
    assert sum(p * q for p, q in zip(a, b, strict=True)) == pytest.approx(0)
    with pytest.raises(MissingDataError, match="measure it"):
        BearingPressTool(bearing=half_hex_bearing())
    tool = BearingPressTool(bearing=half_hex_bearing(), ring=2.5)
    assert tool.bounds()[1][0] * 2 < tool.bearing.od  # it can follow the bearing into the hole
    coupon = PocketCoupon(bushing=bushing_choices(inch(0.196))[0], clearances=(0.0, 0.1), engraved=False)
    sizes = sorted({round(h.diameter - coupon.bushing.body, 3) for h in hollows(coupon)} & {0.0, 0.1})
    assert sizes == [0.0, 0.1]


def test_print_walls_are_thick_enough(long_tube: RectTube) -> None:
    for tool in (
        drill_guides(long_tube)[0],
        SquaringCorner(engraved=False),
        SpacingGauge(gap=30, engraved=False),
    ):
        thin, _ = manufacturing.thinnest_wall(tool)
        assert thin >= 2.0, tool.description
    assert math.isfinite(thin)
