"""Drill guides: right place, right way round, printable, and an error when they are wrong or out of date."""

from __future__ import annotations

import math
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
from frccad.fab.fixtures import MiterGuide
from frccad.fab.planning import split
from frccad.fab.printed import box, join
from frccad.fab.shop import bushing_choices, datum
from frccad.fab.validate import hollows
from frccad.parts.bearings import half_hex_bearing
from frccad.parts.stock import HexShaft, Plate, RectTube, TurnedEnd, cut_ends
from frccad.team.profile import load_profile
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


def test_long_part_is_split_and_one_guide_serves_the_repeats() -> None:
    t = RectTube(length=inch(47), part_id="T-5")
    for i in range(31):
        t.drill("top", inch(0.5 + 1.5 * i), 0, NINE, through="wall")
    guides = drill_guides(t)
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


def test_hole_that_an_angled_end_cuts_away_is_refused() -> None:
    """Found with random parts: the guide was made, and pointed at air."""
    t = RectTube(length=inch(8), part_id="T-8", end_cut=cut_ends("end", -45, "top"))  # long point on the left
    t.drill("right", inch(7.7), 0, NINE, through="wall")
    with pytest.raises(FabError, match=r"no metal at the centre of A1.*angled end"):
        drill_guides(t)
    kept = RectTube(length=inch(8), part_id="T-8", end_cut=cut_ends("end", 45, "top"))  # and on the right
    kept.drill("right", inch(7.0), 0, NINE, through="wall")
    assert not failed(check_guides(kept, drill_guides(kept)))


def test_split_uses_a_scribed_line_when_nothing_is_near_enough() -> None:
    t = RectTube(length=inch(70), part_id="T-6")
    t.drill("top", inch(35), 0, NINE, through="wall")
    (guide,) = drill_guides(t)
    assert guide.setups[0].locate == "line"
    assert split([], 100, 50) == []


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
