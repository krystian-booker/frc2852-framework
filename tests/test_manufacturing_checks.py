"""Manufacturing checks: a sound part passes, and each planted fault is found by the right check."""

from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass, replace
from types import SimpleNamespace
from typing import Any, ClassVar

import pytest

from frccad.checks import manufacturing
from frccad.checks.context import Context
from frccad.checks.findings import Finding, run_checks
from frccad.checks.manufacturing import Circle, drill_for, face_outline, thinnest_wall, thread
from frccad.core.assembly import Assembly
from frccad.core.features import Process
from frccad.core.frames import Frame
from frccad.core.interfaces import Hole, Interface
from frccad.core.part import LOD, Mirrored, Origin, Part
from frccad.generators.bumpers import TeeNut
from frccad.parts.elevator import StopPuck
from frccad.parts.rollers import RollerTube, find_tubes
from frccad.parts.spacers import CrushBlock, TurnedSpacer
from frccad.parts.stock import Groove, HexShaft, Plate, RectTube, TappedEnd, TurnedEnd, drill_all
from frccad.team.profile import RoundStock, TeamProfile, load_profile
from frccad.units import inch
from frccad.values import MissingDataError

NINE = Hole(inch(0.196), for_fastener="10-32")
LOOSE = Hole(inch(0.257), for_fastener="10-32")


REAL_DRILL_LENGTHS = manufacturing.drill_lengths


@pytest.fixture(autouse=True)
def _drill_lengths(monkeypatch: pytest.MonkeyPatch) -> None:
    """A 13/64 in jobber drill for every size: 2 7/16 in flute and 3 5/8 in overall (AutomationDirect)."""
    monkeypatch.setattr(manufacturing, "drill_lengths", lambda d: (inch(2.4375), inch(3.625)))


def look(*parts: Part, team: TeamProfile | None = None) -> list[Finding]:
    bench = Assembly("bench")
    for i, p in enumerate(parts):
        bench.add(p, f"p{i}", at=Frame.at(y=300 * i))
    report = run_checks(Context(bench, team=team or load_profile()), only=["manufacturing"])
    return report.findings()


def bad(findings: list[Finding], severity: str = "error") -> set[str]:
    return {f.check.removeprefix("manufacturing.") for f in findings if f.severity.value == severity}


@dataclass(eq=False, kw_only=True)
class Shell(Part):
    """A printed cup with a wall of a chosen thickness."""

    wall: float
    size: float = 30.0

    default_origin: ClassVar[Origin] = Origin.PRINTED

    def interfaces(self) -> Mapping[str, Interface]:
        return {}

    def build(self, lod: LOD) -> Any:
        from build123d import Box, Pos

        return Box(self.size, self.size, self.size) - Pos(0, 0, 4) * Box(
            self.size - 2 * self.wall, self.size - 2 * self.wall, self.size
        )


def good_tube() -> RectTube:
    t = RectTube(length=inch(20), part_id="G-1")
    t.drill("top", inch(1), 0, LOOSE, through="wall")
    t.drill("left", inch(3), inch(0.5), LOOSE, through="wall")
    return t


def test_sound_parts_raise_no_errors_or_warnings() -> None:
    plate = Plate(thickness=inch(0.25), size=(80, 60))
    plate.drill("top", -20, 0, LOOSE)
    findings = look(good_tube(), plate, HexShaft(length=inch(10)), Shell(wall=3))
    assert not bad(findings)
    assert not bad(findings, "warning"), [f.message for f in findings]


def test_process_the_team_does_not_have() -> None:
    t = good_tube()
    t.drill("top", inch(5), 0, LOOSE, through="wall", process=Process.CNC_MILL)
    findings = look(t)
    assert bad(findings) == {"process"}
    assert any("cnc mill" in f.message for f in findings)


def test_stock_that_is_not_on_the_rack_or_too_long() -> None:
    assert "stock" in bad(look(RectTube(length=300, wall=inch(0.25), width=inch(1.5))))
    longest = max(s.length_in for s in load_profile().stock.tube)
    assert "stock" in bad(look(RectTube(length=inch(longest + 1))))
    assert "stock" in bad(look(HexShaft(length=300, across_flats=inch(0.375))))
    assert "stock" in bad(look(Plate(thickness=9.0, size=(50, 50))))


@pytest.mark.parametrize(
    ("x", "y", "severity"),
    # A 0.196 in hole wants 0.392 in from its centre to an edge, and must have 0.294 in.
    [(0.40, 0.0, None), (0.35, 0.0, "warning"), (0.25, 0.0, "error"), (19.75, 0.0, "error")],
)
def test_hole_too_near_an_end(x: float, y: float, severity: str | None) -> None:
    t = RectTube(length=inch(20))
    t.drill("top", inch(x), inch(y), NINE, through="wall")
    findings = [f for f in look(t) if f.check == "manufacturing.hole-edge"]
    if severity is None:
        assert not findings
    else:
        assert severity in {f.severity.value for f in findings}
        assert findings[0].measured == pytest.approx(min(inch(x), inch(20 - x)), abs=0.01)


def test_hole_too_near_the_corner_of_a_tube() -> None:
    def severity(y: float) -> set[str]:
        t = RectTube(length=inch(20))
        t.drill("top", inch(5), inch(y), NINE, through="wall")
        return {f.severity.value for f in look(t) if "corner of the tube" in f.message}

    # The face ends 0.5 in from its middle. The hole wants 0.294 in from there, and a sliver of less than
    # 1.5 mm (0.059 in) outside the hole is an error: 0.5 - 0.098 - 0.059 = 0.343 in.
    assert severity(0.20) == set()
    assert severity(0.25) == {"warning"}
    assert severity(0.35) == {"error"}
    middle = RectTube(length=inch(20))
    middle.drill("top", inch(5), 0, LOOSE, through="wall")  # a 1/4 in screw on a 1 in face is normal practice
    assert not [f for f in look(middle) if f.check == "manufacturing.hole-edge"]


def test_hole_too_near_a_corner_or_a_slanted_edge_of_a_plate() -> None:
    triangle = Plate(thickness=inch(0.25), outline=((0, 0), (80, 0), (0, 80)))
    # (35, 35) is far from both straight sides but 10 / sqrt(2) = 7.07 mm from the slanted one.
    triangle.drill("top", 35, 35, NINE)
    (finding,) = [f for f in look(triangle) if f.check == "manufacturing.hole-edge"]
    assert finding.severity.value == "error"  # 1.5 x 4.98 = 7.47 mm is the least
    assert finding.measured == pytest.approx(10 / math.sqrt(2), abs=0.01)
    outside = Plate(thickness=inch(0.25), outline=((0, 0), (80, 0), (0, 80)))
    outside.drill("top", 41.5, 41.5, NINE)
    assert "hole-edge" in bad(look(outside))


def test_holes_too_near_each_other_are_reported_once() -> None:
    t = RectTube(length=inch(10))
    t.drill("left", 100, 0, NINE, through="wall")
    t.drill("left", 106, 0, NINE, through="wall")  # 6.00 - 4.98 = 1.02 mm of metal between them
    close = [f for f in look(t) if "next hole" in f.message]
    assert len(close) == 1
    assert close[0].severity.value == "error"
    assert close[0].measured == pytest.approx(6 - inch(0.196), abs=0.01)


@pytest.mark.parametrize("dx", [-9.0, 9.0])
def test_hole_inside_a_larger_hole_is_found_on_either_side(dx: float) -> None:
    """Found with random parts: a swallowed hole leaves no edge, and was missed on one side."""
    plate = Plate(thickness=inch(0.25), size=(100, 80))
    plate.drill("top", 0, 0, inch(1.125), reason="clearance")
    plate.drill("top", dx, 0, NINE)
    lost = [f for f in look(plate) if "off the metal" in f.message]
    assert len(lost) == 1
    assert lost[0].severity.value == "error"
    assert "0.196 in" in lost[0].message


def test_hole_that_runs_into_the_side_wall_of_a_tube() -> None:
    t = RectTube(length=inch(10))
    t.drill("left", 100, inch(0.75), NINE, through="wall")
    # The inside ends 0.875 in from the middle, and this hole reaches 0.75 + 0.098 = 0.848 in.
    assert not [f for f in look(t) if "side wall" in f.message]
    t.drill("left", 150, inch(0.80), NINE, through="wall")
    (finding,) = [f for f in look(t) if "side wall" in f.message]
    assert finding.measured == pytest.approx(inch(0.80 + 0.098 - 0.875), abs=0.01)


def test_a_plate_of_another_material_can_be_given_a_limit() -> None:
    board = Plate(thickness=19, size=(700, 50), material="plywood")
    (asked,) = [f for f in look(board) if f.check == "manufacturing.plate-size"]
    assert "plywood_plate_max_mm" in asked.fix
    team = load_profile()
    limit = team.limits["aluminum_plate_max_mm"].model_copy(update={"value": 600})
    team = team.model_copy(update={"limits": {**team.limits, "plywood_plate_max_mm": limit}})
    assert "plate-size" in bad(look(board, team=team))


def test_large_aluminum_plate_and_large_print() -> None:
    limit = load_profile().limits["aluminum_plate_max_mm"].value
    assert "plate-size" in bad(look(Plate(thickness=inch(0.25), size=(limit + 5, 50))))
    assert "plate-size" not in bad(look(Plate(thickness=inch(0.25), size=(limit - 5, 50))))
    plastic = Plate(thickness=inch(0.25), size=(limit + 5, 50), material="polycarbonate")
    assert "plate-size" not in bad(look(plastic))
    biggest = max(max(p.build_mm) for p in load_profile().printers)
    assert "print-size" in bad(look(Shell(wall=5, size=biggest + 10)))


def test_thin_printed_walls_are_measured_on_the_solid() -> None:
    thin, _ = thinnest_wall(Shell(wall=0.6))
    assert thin == pytest.approx(0.6, abs=0.01)
    assert "print-walls" in bad(look(Shell(wall=0.6)))
    assert "print-walls" in bad(look(Shell(wall=1.0)), "warning")


def test_a_thin_spacer_that_is_printed_standing_up_has_no_thin_wall() -> None:
    """1 mm is five layers of a floor, but only two and a half lines of a standing wall."""
    washer = TurnedSpacer(length=1.0, bore=5, outside_diameter=16, printed=True, material="PETG")
    assert not [f for f in look(washer) if f.check == "manufacturing.print-walls"]
    # The wall of a pipe of the same size stands up, and one thin floor does not hide it.
    pipe = TurnedSpacer(length=1.1, bore=14, outside_diameter=16, printed=True, material="PETG")
    (thin,) = [f for f in look(pipe) if f.check == "manufacturing.print-walls"]
    assert (thin.severity.value, round(thin.measured or 0, 2)) == ("warning", 1.0)
    # A floor of one or two layers is still too thin, and so is a shape that does not say how it is printed.
    foil = TurnedSpacer(length=0.6, bore=5, outside_diameter=16, printed=True, material="PETG")
    assert "print-walls" in bad(look(foil))
    assert "print-walls" in bad(look(Shell(wall=1.0)), "warning")


def test_drill_that_cannot_reach(monkeypatch: pytest.MonkeyPatch) -> None:
    # A 2 in deep tube needs 50.8 + 1.5 + 2 = 54.3 mm. 3 5/8 in less 25 mm in the chuck gives 67 mm.
    t = RectTube(length=inch(10))
    t.drill("top", 100, 0, NINE)
    assert not [f for f in look(t) if f.check == "manufacturing.drill-reach"]
    monkeypatch.setattr(manufacturing, "drill_lengths", lambda d: (inch(1), inch(2.5)))
    (each_wall,) = [f for f in look(t) if f.check == "manufacturing.drill-reach"]
    assert each_wall.severity.value == "info"
    assert "from its own face" in each_wall.message
    deep = Plate(thickness=60, size=(50, 50))
    deep.drill("top", 0, 0, NINE)
    assert "drill-reach" in bad(look(deep))


def test_drill_lengths_are_read_from_a_catalog_table(monkeypatch: pytest.MonkeyPatch) -> None:
    """The rows have the form that the catalog is asked for. 3/16 and 13/64 in are listed; #9 lies between."""
    rows = [
        {"drill": "3/16 in", "diameter_in": 0.1875, "flute_length_in": 2.3125, "overall_length_in": 3.5},
        {"drill": "13/64 in", "diameter_in": 0.2031, "flute_length_in": 2.4375, "overall_length_in": 3.625},
    ]
    table = SimpleNamespace(category="tool", record=SimpleNamespace(options=rows))
    monkeypatch.setattr(manufacturing, "catalog", lambda: {"drills": table})
    assert REAL_DRILL_LENGTHS(inch(13 / 64)) == (pytest.approx(inch(2.4375)), pytest.approx(inch(3.625)))
    assert REAL_DRILL_LENGTHS(inch(0.196)) == (pytest.approx(inch(2.3125)), pytest.approx(inch(3.5)))
    with pytest.raises(MissingDataError, match="1/2 in"):
        REAL_DRILL_LENGTHS(inch(0.5))
    monkeypatch.setattr(manufacturing, "catalog", dict)
    with pytest.raises(MissingDataError, match="jobber"):
        REAL_DRILL_LENGTHS(inch(0.196))


def test_thread_in_a_thin_wall() -> None:
    # 10-32 has 32 threads per inch: a 1/16 in wall holds 2, and a 1/8 in wall holds 4.
    tapped = Hole(thread("10-32").tap_drill, thread="10-32")
    for wall, severity, count in ((0.0625, "error", 2), (0.125, "warning", 4)):
        t = RectTube(length=inch(10), wall=inch(wall))
        t.drill("top", 100, 0, tapped, through="wall")
        (finding,) = [f for f in look(t) if f.check == "manufacturing.tapped-wall"]
        assert finding.severity.value == severity
        assert finding.measured == pytest.approx(count)
    block = Plate(thickness=inch(0.25), size=(50, 50))
    block.drill("top", 0, 0, tapped)
    assert not [f for f in look(block) if f.check == "manufacturing.tapped-wall"]


def test_accuracy_a_hole_needs_against_what_the_shop_can_do() -> None:
    tight, roomy = good_tube(), good_tube()
    tight.drill("top", inch(6), 0, NINE, through="wall")
    roomy.drill("top", inch(6), 0, Hole(inch(0.25)), through="wall")
    (warned,) = [f for f in look(tight) if f.check == "manufacturing.hole-accuracy"]
    assert warned.severity.value == "warning"
    assert warned.limit == pytest.approx(inch(0.196 - 0.190), abs=0.001)
    (silent,) = [f for f in look(roomy) if f.check == "manufacturing.hole-accuracy"]
    assert "do not name a screw" in silent.message.replace("does", "do")
    seat = good_tube()
    seat.drill("left", inch(8), 0, inch(1.125), reason="bearing", through="wall")
    assert "hole-accuracy" in bad(look(seat), "warning")


def test_missing_stock_data_is_unresolved_and_not_a_pass() -> None:
    odd = Plate(thickness=6, size=(40, 40), material="Delrin")
    assert "stock" in bad(look(odd), "unresolved")


def test_round_stock_is_one_question_until_the_team_answers_it() -> None:
    wide = TurnedSpacer(length=20, bore=5.0, outside_diameter=16.0)
    thin = TurnedSpacer(length=30, bore=5.0, outside_diameter=12.0)
    [asked] = [f for f in look(wide, thin) if f.check == "manufacturing.stock"]
    assert asked.severity.value == "unresolved"
    assert len(asked.parts) == 2
    assert "team/profile.yaml" in asked.fix

    team = load_profile()
    bar = RoundStock(diameter_in=0.5, material="6061-T6", length_in=36, confirmed=True)
    answered = team.model_copy(update={"stock": team.stock.model_copy(update={"round": [bar]})})
    assert "stock" not in bad(look(thin, team=answered)) | bad(look(thin, team=answered), "unresolved")
    assert "stock" in bad(look(wide, team=answered))  # 16 mm does not come out of a 1/2 in bar
    none = team.model_copy(update={"stock": team.stock.model_copy(update={"round": []})})
    assert "stock" in bad(look(thin, team=none))


def test_drill_names_and_face_outline() -> None:
    assert str(drill_for(inch(0.196))) == "#9 (0.196 in)"
    assert str(drill_for(inch(1.125))) == "1 1/8 in"
    assert drill_for(33.6).name == "33.6 mm"  # no drill is near, so it says the size
    t = RectTube(length=100)
    t.drill("left", 30, 5, NINE, through="wall")
    (circle,) = [e for e in face_outline(t, "left") if isinstance(e, Circle)]
    assert circle.center == (pytest.approx(30), pytest.approx(5))
    assert not [e for e in face_outline(t, "right") if isinstance(e, Circle)]


def test_two_different_parts_with_one_name_are_found() -> None:
    def rail(x: float) -> RectTube:
        t = RectTube(length=300, name="rail")
        t.drill("top", x, 0, NINE, reason="open")
        return t

    assert "part-names" not in bad(look(rail(50), rail(50)))
    assert "part-names" in bad(look(rail(50), rail(80)))


# Mirrored parts ---------------------------------------------------------------------------------------


def test_mirrored_part_is_judged_like_the_part_itself() -> None:
    rail = RectTube(length=inch(18), part_id="RAIL-L")
    rail.drill("top", inch(0.05), inch(0.1), NINE, through="wall")  # hangs off the end
    rail.drill("left", inch(5), 0, NINE, through="wall", process=Process.CNC_MILL)
    rail.drill("left", inch(8), 0, Hole(thread("10-32").tap_drill, thread="10-32"), through="wall")
    plain, mirrored = look(rail), look(Mirrored(base=rail))
    assert {"hole-edge", "process"} <= bad(mirrored)
    assert bad(mirrored) == bad(plain)
    assert bad(mirrored, "warning") == bad(plain, "warning")
    # The other hand has its holes on the other side: y = 0.1 in on top becomes y = -0.1 in.
    assert any("on top at x=0.050, y=-0.100 in" in f.message for f in mirrored)
    assert any("on right at x=8.000" in f.message for f in mirrored if f.check.endswith("tapped-wall"))


class Handed(RectTube):
    """A tube with a notch on its left side, whose author forgot to say that it has a left and a right."""

    def build(self, lod: LOD) -> Any:
        from build123d import Box, Pos

        return super().build(lod) - Pos(50, self.width / 2, 0) * Box(20, 10, 20)


def test_mirrored_part_that_cannot_be_worked_out_is_unresolved_in_every_check() -> None:
    findings = look(Mirrored(base=Handed(length=100)))
    lost = {f.check for f in findings if f.severity.value == "unresolved" and "not checked" in f.message}
    # The other two checks look at prints only.
    assert lost == {
        f"manufacturing.{n}"
        for n in ("process", "part-names", "stock", "hole-edge", "plate-size", "drill-reach", "hole-size",
                  "tapped-wall", "hole-accuracy")
    }  # fmt: skip


# Threads and screw holes ------------------------------------------------------------------------------


def one_hole(hole: Hole) -> Plate:
    p = Plate(thickness=inch(0.25), size=(100, 60))
    p.drill("top", 0, 0, hole)
    return p


@pytest.mark.parametrize(
    ("size", "name", "severity"),
    [
        (0.196, "10-32", "error"),  # wider than the 0.190 in screw
        (0.190, "10-32", "error"),  # exactly the screw
        (0.180, "10-32", "error"),  # 0.010 in of thread, of 0.0338 in (1.0825 / 32): 30 %
        (0.159, "1/4-20", "error"),  # the hole inside a 1/4-20 nut is at least 0.196 in
        (0.173, "10-32", "warning"),  # 0.017 of 0.0338 in: 50 %
        (0.159, "10-32", None),  # #21, the listed tap drill
        (0.161, "10-32", None),  # #20 is within a drill's scatter of it
        (0.201, "1/4-20", None),  # #7
    ],
)
def test_threads_that_cannot_exist(size: float, name: str, severity: str | None) -> None:
    found = [f for f in look(one_hole(Hole(inch(size), thread=name))) if f.check == "manufacturing.hole-size"]
    assert [f.severity.value for f in found] == ([severity] if severity else [])
    if severity:
        assert "drill it #" in (found[0].fix or "")


@pytest.mark.parametrize(
    ("hole", "severity"),
    [
        (Hole(inch(0.159), for_fastener="10-32"), "error"),
        (Hole(inch(0.190), for_fastener="10-32"), "error"),
        (Hole(inch(0.196), for_fastener="10-32"), None),
        (Hole(4.9, for_fastener="M5"), "error"),
        (Hole(inch(0.120), for_fastener="0.125 in rivet"), "error"),
        (Hole(inch(0.1285), for_fastener="0.125 in rivet"), None),
        (Hole(5.0, for_fastener="wood screw"), "unresolved"),
    ],
)
def test_screw_that_does_not_go_through_its_hole(hole: Hole, severity: str | None) -> None:
    findings = look(one_hole(hole))
    found = [f for f in findings if f.check == "manufacturing.hole-size"]
    assert [f.severity.value for f in found] == ([severity] if severity else [])
    assert not any("by -" in f.message for f in findings)  # no "out of place by -0.79 mm at most"


def test_rivet_nut_hole_is_compared_with_its_makers_drill() -> None:
    from frccad.catalog.registry import component

    row = component("mcmaster.rivet-nut-10-32").record.options[0]
    right, number = inch(row["drill_in"]), row["part_number"]
    assert "hole-size" not in bad(look(one_hole(Hole(right, for_fastener=number))))
    assert "hole-size" in bad(look(one_hole(Hole(right + 0.5, for_fastener=number))))


def test_tee_nut_hole_is_compared_with_the_drill_of_its_whole_family() -> None:
    """Its hole names it by a description, and the catalog gives one drill size for all lengths."""
    hole = TeeNut.for_board(inch(0.75)).hole
    assert hole.diameter == pytest.approx(inch(0.3125))
    assert not [f for f in look(one_hole(hole)) if f.check == "manufacturing.hole-size"]
    assert "hole-size" in bad(look(one_hole(replace(hole, diameter=hole.diameter + 0.5))))


def shaft_faults(**fields: Any) -> set[str]:
    return bad(look(HexShaft(length=inch(8), **fields)))


@dataclass(eq=False, kw_only=True)
class Disc(TurnedSpacer):
    """A round flange with a hex bore, to be drilled beside the bore."""

    def build(self, lod: LOD) -> Any:
        from build123d import Cylinder, Pos, RegularPolygon, extrude

        body = Pos(0, 0, self.length / 2) * Cylinder(self.outside_diameter / 2, self.length)
        body -= extrude(RegularPolygon(self.bore / 2, 6, major_radius=False), self.length)
        depth = {"wall": self.length, "all": self.length}
        return drill_all(body, self.faces(), self.holes, dict.fromkeys(self.faces(), depth))


@pytest.mark.parametrize("kind", [Disc, TurnedSpacer])
@pytest.mark.parametrize(
    ("x", "severity", "words"),
    [
        (18.0, None, ""),  # in the middle of the ring, 11.7 from the bore and 12 from the rim
        (24.0, "error", "from its centre to the edge"),
        (32.0, "error", "off the metal"),
        (2.0, "error", "off the metal"),  # in the bore
    ],
)
def test_holes_in_a_round_disc(kind: type[TurnedSpacer], x: float, severity: str | None, words: str) -> None:
    disc = kind(length=inch(0.25), bore=inch(0.5), outside_diameter=60)
    disc.drill("end", x, 0, NINE)
    found = [f for f in look(disc) if f.check == "manufacturing.hole-edge"]
    if severity is None:
        assert found == []
    else:
        assert (severity, True) in [(f.severity.value, words in f.message) for f in found]


def test_hole_in_the_end_of_a_round_bar_is_judged_like_any_other() -> None:
    """The puck of a hard stop: 1 in round, 3/8 in long, with a 10-32 thread right through it."""
    tapped = Hole(inch(0.159), thread="10-32")
    puck = StopPuck()
    puck.drill("start", 0, 0, tapped)
    checks = {"hole-edge", "drill-reach", "tapped-wall"}
    assert not checks & bad(look(puck), "unresolved")
    assert not checks & bad(look(puck))
    # A slice of 0.08 in has two and a half turns of it. One near the rim breaks out, and 4 in is too deep.
    slice_, rim, long = StopPuck(length=inch(0.08)), StopPuck(), StopPuck(length=inch(4))
    slice_.drill("start", 0, 0, tapped)
    rim.drill("end", inch(0.42), 0, tapped)
    long.drill("end", 0, 0, tapped)
    assert "tapped-wall" in bad(look(slice_))
    assert "hole-edge" in bad(look(rim))
    assert "drill-reach" in bad(look(long))


def test_thread_in_the_end_of_a_shaft() -> None:
    quarter = TappedEnd("1/4-20", inch(0.201), inch(0.75))
    # (0.500 - 0.250) / 2 = 0.125 in of metal is left in the plain hex.
    assert not shaft_faults(end_tap=quarter)
    assert shaft_faults(end_turn=TurnedEnd(inch(0.25), inch(1)), end_tap=quarter) == {"tapped-wall"}
    # Turned to 0.3125 in it leaves 0.031 in (0.79 mm), at either end.
    assert shaft_faults(start_turn=TurnedEnd(inch(0.3125), inch(1)), start_tap=quarter) == {"tapped-wall"}
    # A ring groove 0.5 in from the end is over the thread, and 0.34 in thick: 0.045 in (1.14 mm) is left.
    groove = Groove(at=inch(7.5), width=1.2, diameter=inch(0.34))
    assert shaft_faults(end_tap=quarter, grooves=(groove,)) == {"tapped-wall"}
    assert not shaft_faults(start_tap=quarter, grooves=(groove,))
    assert shaft_faults(end_tap=TappedEnd("1/4-20", inch(0.159), inch(0.75))) == {"hole-size"}
    assert shaft_faults(end_tap=TappedEnd("1/4-20", inch(0.201), inch(0.1))) == {"tapped-wall"}  # 2 threads


def test_cross_hole_in_a_turned_end() -> None:
    def shaft(x: float, size: float = 0.196, turned: float = 0.375) -> set[str]:
        s = HexShaft(length=inch(8), start_turn=TurnedEnd(inch(turned), inch(0.75)))
        s.drill("flat0", inch(x), 0, inch(size))
        return bad(look(s))

    assert shaft(0.06) == {"hole-edge"}
    assert shaft(0.70, 0.125) == set()  # close to the shoulder, where the metal gets thicker
    assert shaft(0.40, 0.125) == set()
    assert shaft(0.40, 0.125, turned=0.196) == {"hole-edge"}  # (0.196 - 0.125) / 2 = 0.036 in (0.9 mm) a side
    assert shaft(0.80, 0.125) == {"hole-edge"}  # on the hex, 0.05 in from the shoulder
    two = HexShaft(length=inch(8), start_turn=TurnedEnd(inch(0.375), inch(0.75)))
    two.drill("flat0", 8, 0, 3)
    two.drill("flat0", 12, 0, 3)  # 1 mm of metal between them
    assert "hole-edge" in bad(look(two))


def test_round_tube_and_printed_block_are_judged_by_what_they_are() -> None:
    size = find_tubes()[0]
    tube = RollerTube(
        length=300, stock_id=size.stock_id, outside_diameter=size.outside_diameter,
        inside_diameter=size.inside_diameter,
    )  # fmt: skip
    tube.drill("side0", 30, 0, LOOSE, through="wall")
    assert "hole-edge" not in bad(look(tube)) | bad(look(tube), "unresolved")
    tube.drill("side1", 3, 0, LOOSE, through="wall")
    assert "hole-edge" in bad(look(tube))
    block = CrushBlock(length=25, width=18, height=44)
    block.drill("top", 12.5, 0, inch(0.208))
    assert not bad(look(block), "unresolved")
    wrong = CrushBlock(length=25, width=18, height=44, material="nylon")
    assert "stock" in bad(look(wrong))
