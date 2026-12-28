"""Templates, drawings and part packages. Scale is measured in the finished PDF, not in the code."""

from __future__ import annotations

import base64
import importlib.util
import json
import math
import random
import re
import sys
import zlib
from dataclasses import dataclass, replace
from itertools import pairwise
from pathlib import Path
from typing import Any

import numpy as np
import pytest
from PIL import Image
from test_winch import between_plates

from frccad.checks.context import Context
from frccad.checks.findings import Severity
from frccad.core import sources
from frccad.core.assembly import Assembly
from frccad.core.features import MadePart, Process, made
from frccad.core.frames import Frame
from frccad.core.interfaces import Hole
from frccad.core.part import LOD, Mirrored, Origin
from frccad.design import load_design
from frccad.export.reports import write_part_files
from frccad.fab import (
    FabError,
    check_guides,
    drawing,
    drill_guides,
    paper_template,
    part_package,
    part_packages,
)
from frccad.fab import packages as packages_module
from frccad.fab.fits import (
    HoleUse,
    Loop,
    PartUse,
    Through,
    called,
    find_uses,
    keeps_drills_away,
    part_key,
    tags_of,
    whole,
)
from frccad.fab.guides import DrillGuide, PlateGuide
from frccad.fab.packages import PackagesError, next_letter, on_short_stock
from frccad.fab.planning import drilled_by, group_error, shafts_error
from frccad.fab.sheets import Sheet, spread, wrap
from frccad.fab.shop import bushing_choices, datum, hole_table, is_shaped, place_list, tag_list
from frccad.fab.steps import WorkPlan, must_fit, plan_work
from frccad.fab.templates import AIR, TILE, _cuts, _marks, has_template, pieces
from frccad.generators.fastening import fasten, mount_and_fasten
from frccad.generators.shooter import HoodJournal
from frccad.generators.structure import brace
from frccad.generators.winch import plan_winch
from frccad.parts.electrical import PDH
from frccad.parts.elevator import StopPuck
from frccad.parts.motors import motor
from frccad.parts.rollers import RollerHub, RollerTube, SiliconeSleeve, find_tubes
from frccad.parts.spacers import CrushBlock, TurnedSpacer
from frccad.parts.stock import Groove, HexShaft, Plate, RectTube, TappedEnd, TurnedEnd, cut_ends
from frccad.team.profile import Accuracy, load_profile
from frccad.units import inch

NINE = Hole(inch(0.196), for_fastener="10-32")
POINTS = 72  # PDF points in an inch
DESIGNS = Path(__file__).parents[1] / "designs"


def pages(path: Path) -> list[str]:
    """The drawing commands of each page."""
    data, out = path.read_bytes(), []
    for raw in re.findall(rb"stream\r?\n(.*?)endstream", data, re.S):
        text = raw.strip()
        if text.endswith(b"~>"):
            text = (
                base64.a85decode(text, adobe=False)
                if not text.endswith(b"~>")
                else base64.a85decode(text[:-2])
            )
        try:
            plain = zlib.decompress(text).decode("latin-1")
        except zlib.error:
            continue
        if " l" in plain or "Tj" in plain:
            out.append(plain)
    return out


def segments(page: str) -> list[tuple[float, float, float, float]]:
    """Straight lines of two points, in inches on the paper."""
    number = r"(-?[\d.]+)"
    found = re.findall(rf"n {number} {number} m {number} {number} l\s+S", page)
    return [tuple(float(v) / POINTS for v in f) for f in found]  # type: ignore[misc]


def pointers(page: str) -> tuple[dict[str, float], dict[str, float]]:
    """Every distance beside a view, and the place that its line points at, in inches on the paper.

    First the labels under the view with their places from the left of the page, then the labels at its left
    with their places from the foot of the page.
    """
    n = r"(-?[\d.]+)"
    line = rf"n {n} {n} m {n} {n} l {n} {n} l\s+S\s+Q\s+"
    text = r"q\s+\S+ \S+ \S+ \S+ \S+ \S+ cm\s.*? rg\s+BT .*? ET\s+BT .*? Tm \((.*?)\) Tj"
    along, across = {}, {}
    for *spots, label in re.findall(line + text, page):
        x0, y0, x1, y1, *_ = (float(s) / POINTS for s in spots)
        assert (x0 == x1) != (y0 == y1)
        side, place = (along, x0) if x0 == x1 else (across, y0)
        assert label not in side
        side[label] = place
    return along, across


def crosses(page: str) -> list[tuple[float, float]]:
    """The middle of each hole, where two lines of one length cross, in inches on the paper."""
    lines = segments(page)
    level = [((a + c) / 2, b, abs(a - c)) for a, b, c, d in lines if b == d]
    upright = [(a, (b + d) / 2, abs(b - d)) for a, b, c, d in lines if a == c]
    return [u[:2] for u in upright if any(u == pytest.approx(v, abs=1e-5) for v in level)]


def words(path: Path) -> str:
    joined = " ".join(re.findall(r"\((.*?)(?<!\\)\) Tj", " ".join(pages(path))))
    return joined.replace("\\(", "(").replace("\\)", ")")


def test_a_package_that_was_written_while_somebody_saved_code_is_not_kept(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, saved_long_ago: None
) -> None:
    tube, write = RectTube(length=300, part_id="T-1"), packages_module._Writer.write
    with monkeypatch.context() as during:

        def slowly(self: packages_module._Writer) -> Any:
            during.setattr(sources.Version, "holds", lambda version: False)  # somebody saves a file
            return write(self)

        during.setattr(packages_module._Writer, "write", slowly)
        assert part_package(tube, tmp_path, pictures=False).rebuilt
    assert part_package(tube, tmp_path, pictures=False).rebuilt
    assert not part_package(tube, tmp_path, pictures=False).rebuilt


@dataclass(eq=False, kw_only=True)
class RoundPlate(StopPuck):
    """A disc cut from sheet."""

    def faces(self) -> dict[str, Frame]:
        return {"top": Frame.at(z=self.length), "bottom": Frame.looking((0, 0, 0), "-Z")}

    def stock(self) -> dict[str, str | float]:
        return {
            "form": "sheet", "material": self.material, "thickness": self.length,
            "length": self.diameter, "width": self.diameter,
        }  # fmt: skip


def small_tube(**extra: Any) -> RectTube:
    t = RectTube(length=inch(6), part_id="T-1", name="Test rail", **extra)
    t.drill("top", inch(1), 0, NINE, through="wall", reason="gusset")
    t.drill("top", inch(2.5), inch(0.1), NINE, through="wall", reason="gusset")
    return t


# Paper templates --------------------------------------------------------------------------------------


def test_template_is_full_size_in_both_directions(tmp_path: Path) -> None:
    (page,) = pages(paper_template(small_tube(), tmp_path / "t.pdf"))
    lines = segments(page)
    across = [abs(a - c) for a, b, c, d in lines if abs(b - d) < 1e-6]
    upright = [abs(b - d) for a, b, c, d in lines if abs(a - c) < 1e-6]
    assert max(upright) == pytest.approx(6.0, abs=1e-4)
    assert any(x == pytest.approx(6.0, abs=1e-4) for x in across)
    # The two crosses are 1.5 in apart along the tube and 0.1 in across it.
    cross = 0.196 + 2 * 2.0 / 25.4
    centers = sorted({
        (round((a + c) / 2, 3), round(b, 3))
        for a, b, c, d in lines if abs(b - d) < 1e-6 and abs(abs(a - c) - cross) < 1e-3
    })  # fmt: skip
    assert len(centers) == 2
    (x1, y1), (x2, y2) = centers
    assert x2 - x1 == pytest.approx(1.5, abs=2e-3)
    assert y2 - y1 == pytest.approx(0.1, abs=2e-3)
    text = words(tmp_path / "t.pdf")
    for needed in (
        "TOP FACE",
        "START",
        "RIGHT SIDE",
        "A1",
        "A2",
        "100 %",
        "Center punch only",
        "5.985 to 6.015",
    ):
        assert needed in text


def test_both_bars_on_every_page_are_six_inches_with_a_tick_at_each_inch(tmp_path: Path) -> None:
    """A bar that is wrong itself makes a student change a printer that was right."""
    first, *rest = pages(paper_template(big_plate(), tmp_path / "t.pdf"))
    assert "This bar" not in first  # the map
    assert len(rest) == 6
    for page in rest:
        assert page.count("(This bar must measure 6.000 in") == 2
        lines = segments(page)  # nothing else on this template is between 5.8 and 6.2 in long
        level = [(a, b, c) for a, b, c, d in lines if b == d and 5.8 < abs(c - a) < 6.2]
        upright = [(a, b, d) for a, b, c, d in lines if a == c and 5.8 < abs(d - b) < 6.2]
        ((left, foot, right),), ((side, low, high),) = level, upright
        assert (right - left, high - low) == pytest.approx((6, 6), abs=1e-4)
        up = [a - left for a, b, c, d in lines if a == c and b == foot and a < side]
        out = [b - low for a, b, c, d in lines if b == d and side in (a, c)]
        assert sorted(up) == pytest.approx(range(7), abs=1e-4)
        assert sorted(out) == pytest.approx(range(7), abs=1e-4)


def test_long_template_is_cut_into_pieces_measured_from_the_start(tmp_path: Path) -> None:
    t = RectTube(length=inch(30), part_id="T-2")
    t.drill("top", inch(9), 0, NINE, through="wall")  # a page is 9 in long, so this hole sits on the boundary
    t.drill("top", inch(20), 0, NINE, through="wall")
    text = words(paper_template(t, tmp_path / "t.pdf"))
    starts = [float(v) for v in re.findall(r"([\d.]+) in from START", text)]
    assert starts == [8.625, 17.625]  # moved back to a whole eighth of an inch that clears the hole
    assert "A1" in text
    assert "A2" in text


def test_hole_through_both_walls_is_marked_on_both_faces(tmp_path: Path) -> None:
    t = RectTube(length=inch(6), part_id="T-3")
    t.drill("left", inch(2), 0, inch(1.125))
    text = words(paper_template(t, tmp_path / "t.pdf"))
    assert "LEFT FACE" in text
    assert "RIGHT FACE" in text
    with pytest.raises(FabError, match="no holes"):
        paper_template(RectTube(length=100), tmp_path / "none.pdf")


def test_a_small_hole_is_drilled_from_one_side_only_when_the_drill_is_long_enough() -> None:
    t = RectTube(length=inch(6), part_id="T-4")
    t.drill("top", inch(1), 0, inch(0.196))  # 3 5/8 in long, 1 in of it in the chuck: too short
    t.drill("left", inch(2), 0, inch(0.25))  # 4 in long, and the tube is 1 in across
    t.drill("left", inch(4), 0, inch(1.125))  # a step drill cuts one wall at a time
    drilled: dict[float, list[tuple[str, bool]]] = {}
    for guide in drill_guides(t):
        for s in guide.stations:
            size = round(s.finished / 25.4, 3)
            drilled.setdefault(size, []).append((guide.setups[0].face, s.both))
    assert drilled == {
        0.196: [("top", False), ("bottom", False)],
        0.25: [("left", True)],
        1.125: [("left", False), ("right", False)],
    }


def card_text(part: Any, guides: Any = ()) -> str:
    """Everything that the job card says, without writing it."""
    plan = plan_work(part, [(f"g{i}", g) for i, g in enumerate(guides)], load_profile())
    steps = [f"{s.title}. {s.words}" for s in plan.steps]
    return " ".join([*plan.tools, *plan.drills, *plan.taps, *steps, *plan.safety])


def page_words(path: Path) -> list[str]:
    """The text of each page."""
    return [" ".join(re.findall(r"\((.*?)(?<!\\)\) Tj", page)) for page in pages(path)]


def big_plate() -> Plate:
    """14 x 14 in, so six pages: 9 in and 5 in across, and 5.5, 5.5 and 3 in up."""
    p = Plate(thickness=inch(0.125), size=(inch(14), inch(14)), part_id="PAN")
    for x in (-6, 0, 6):
        for y in (-6, 0, 6):
            p.drill("top", inch(x), inch(y), NINE)
    return p


def test_every_page_of_a_large_plate_says_where_it_goes(tmp_path: Path) -> None:
    first, *rest = page_words(paper_template(big_plate(), tmp_path / "t.pdf"))
    assert len(rest) == 6
    where = r"([\d.]+) to ([\d.]+) in from the (left|lower) edge"
    heads = [found for text in rest for found in re.findall(where, text)]
    across = [(float(a), float(b)) for a, b, edge in heads if edge == "left"]
    up = [(float(a), float(b)) for a, b, edge in heads if edge == "lower"]
    assert across == [(0, 9), (9, 14)] * 3
    assert up == [(0, 5.5)] * 2 + [(5.5, 11)] * 2 + [(11, 14)] * 2
    assert "5.500 in from LOWER EDGE" in rest[2]
    assert "LOWER EDGE: line this edge up" in rest[0]
    assert "LOWER EDGE: line this edge up" not in rest[2]
    # The first page is a small map with the number of the page that goes on each place.
    assert "Do not measure on this page" in first
    assert all(f" {n} " in first for n in range(2, 8))
    assert all(tag in first for tag in ("A1", "A9"))
    assert "must measure 6.000" not in first


def test_a_template_is_always_cut_into_pages_whatever_the_holes() -> None:
    """The cutter once moved a cut back by nothing, for ever. Here are 3000 rows of holes."""
    chance, crossed = random.Random(1), 0
    for _ in range(3000):
        room, way = chance.choice(TILE), chance.choice((1, -1))
        low = chance.uniform(-900, 100)
        high = low + chance.uniform(1, 1500)
        biggest = chance.choice((3, 10, 60, 200))
        holes = [
            (chance.uniform(low, high), chance.uniform(1, biggest)) for _ in range(chance.randrange(0, 80))
        ]
        found = sorted(_cuts(low, high, room, holes, way))  # they start at the datum
        assert (found[0][0], found[-1][1]) == pytest.approx((low, high))
        assert all(a[1] == b[0] for a, b in pairwise(found))
        assert all(0 < b - a <= room + 1e-6 for a, b in found)
        inner = found[:-1] if way > 0 else found[1:]
        assert all(b - a >= room / 4 - inch(1 / 8) for a, b in inner)
        for a, b in inner:
            start, cut = (a, b) if way > 0 else (b, a)
            eighths = abs(cut - (low if way > 0 else high)) / inch(1 / 8)
            assert eighths == pytest.approx(round(eighths), abs=1e-6)
            if any(abs(x - cut) - r < AIR - 1e-6 for x, r in holes):  # only when no place was free
                crossed += 1
                for k in range(int(room / 4 / inch(1 / 8)) + 1, int(room / inch(1 / 8)) + 1):
                    other = start + way * inch(k / 8)
                    assert any(abs(x - other) - r < AIR for x, r in holes)
    assert crossed > 100


@pytest.mark.parametrize("name", [d.stem for d in sorted(DESIGNS.glob("*.py")) if d.stem != "__init__"])
def test_every_part_of_every_design_gets_its_pages(name: str) -> None:
    """Each hole is on a page, and the pages lie side by side."""
    parts = {m.key: m for p in load_design(name).assembly.parts() if (m := made(p.part))}
    for part in (m.as_cut() for m in parts.values() if m.origin is not Origin.PRINTED and has_template(m)):
        for face, marks in _marks(part).items():
            found = pieces(part, face, marks)
            for m in marks:
                assert any(p.x[0] <= m.x <= p.x[1] and p.y[0] <= m.y <= p.y[1] for p in found), (part, m)
            assert len({(p.x[0], p.y[0]) for p in found}) == len(found)


def test_template_marks_holes_that_are_not_drilled(tmp_path: Path) -> None:
    t = small_tube()
    t.drill("top", inch(5), 0, inch(0.38), through="wall", process=Process.COUNTERSINK)
    marked = words(paper_template(t, tmp_path / "t.pdf"))
    assert "B1" in marked
    assert "B = countersink to 0.380 in" in marked
    card = card_text(t)
    assert "B1: countersink to 0.380 in" in card
    assert "drill 9.652 mm" not in card
    # A drilled hole of the same size is another kind of hole, so it has another letter.
    t.drill("top", inch(5.6), 0, inch(0.38), through="wall")
    assert [r.tag for r in hole_table(t)] == ["A1", "A2", "B1", "C1"]


def test_template_reaches_over_the_turned_end_of_a_shaft(tmp_path: Path) -> None:
    s = HexShaft(length=inch(4), part_id="S-1", start_turn=TurnedEnd(inch(0.375), inch(0.75)))
    s.drill("flat0", inch(0.4), 0, 3.0)  # in the turned end, where the flat has gone
    assert "A1" in words(paper_template(s, tmp_path / "t.pdf"))


def test_round_tube_has_no_template_and_its_card_says_how_to_mark_it(tmp_path: Path) -> None:
    tube = roller()
    tube.drill("side0", inch(1), 0, NINE, through="wall")
    tube.drill("side1", inch(1), 0, NINE, through="wall")
    with pytest.raises(FabError, match="does not lie flat"):
        paper_template(tube, tmp_path / "t.pdf")
    package = part_package(tube, tmp_path, pictures=False)
    card = words(package.index)
    assert not [f for f in package.files if "template" in f]
    assert "template" not in card
    assert "SIDE1 is 1 quarter turn further" in card
    assert "Measure every hole from START" in card


def around(part: Any, a: str, b: str) -> float:
    """How far to turn from face ``a`` to face ``b``, in degrees clockwise, seen from the start end."""
    faces = part.faces()
    first, other = faces[a], faces[b]
    up, forward = np.array(first.z_axis), np.array(first.x_axis)
    right = np.cross(forward, up)
    way = np.array(other.z_axis)
    return math.degrees(math.atan2(way @ right, way @ up)) % 360


def test_flats_and_sides_count_clockwise_from_the_start() -> None:
    assert around(HexShaft(length=100), "flat0", "flat2") == pytest.approx(120)
    assert around(roller(), "side0", "side1") == pytest.approx(90)


# Shaped plates and datum edges ------------------------------------------------------------------------


def gusset(**fields: Any) -> Plate:
    """4 x 4 in with one corner cut off, from 1 in up the left side to 1 in along the top."""
    outline = ((0, 0), (inch(4), 0), (inch(4), inch(1)), (inch(1), inch(4)), (0, inch(4)))
    g = Plate(thickness=inch(0.125), outline=outline, part_id="GUS", **fields)
    for x in (0.5, 1.5, 2.5, 3.5):
        g.drill("top", inch(x), inch(0.5), NINE)
    return g


def test_card_and_drawing_say_how_to_cut_a_shaped_plate(tmp_path: Path) -> None:
    package = part_package(gusset(corner_radius=3), tmp_path, pictures=False)
    card = words(package.index)
    assert card.index("Drill with guide") < card.index("Cut the outline") < card.index("sharp edges")
    assert "LEFT EDGE and LOWER EDGE" in card
    drawn = words(package.folder / "GUS-drawing.pdf")
    # The two ends of the slanted edge, each as (from the left, from below).
    assert "c3 4.000 in (101.60 mm) 1.000 in (25.40 mm)" in drawn
    assert "c4 1.000 in (25.40 mm) 4.000 in (101.60 mm)" in drawn
    assert "radius of 0.118 in (3.00 mm)" in drawn
    assert "Cut the outline" not in card_text(big_plate())


def test_plate_with_a_window_and_no_holes_gets_the_template_that_its_card_asks_for(tmp_path: Path) -> None:
    square = ((-10, -10), (10, -10), (10, 10), (-10, 10))
    p = Plate(thickness=inch(0.125), size=(inch(4), inch(3)), cutouts=(square,), part_id="CUT")
    package = part_package(p, tmp_path, pictures=False)
    assert "CUT-template.pdf" in package.files
    assert "inside each window" in words(package.index)
    # The window starts 50.8 - 10 = 40.8 mm from the left edge and 38.1 - 10 = 28.1 mm from the lower one.
    assert "w1-1 1.606 in (40.80 mm) 1.106 in (28.10 mm)" in words(package.folder / "CUT-drawing.pdf")
    # And its 20 mm sides are on the template at full size.
    (page,) = pages(package.folder / "CUT-template.pdf")
    sides = [math.hypot(a - c, b - d) for a, b, c, d in segments(page)]
    assert sum(abs(side - 20 / 25.4) < 1e-3 for side in sides) == 4


CORNERS = [
    # A triangle for each square corner, with a hole 0.5 in from both of its straight edges.
    (((0, 0), (4, 0), (0, 4)), (0.5, 0.5), ("left edge", "lower edge")),
    (((0, 0), (4, 0), (4, 4)), (3.5, 0.5), ("right edge", "lower edge")),
    (((0, 0), (4, 4), (0, 4)), (0.5, 3.5), ("left edge", "upper edge")),
    (((4, 0), (4, 4), (0, 4)), (3.5, 3.5), ("right edge", "upper edge")),
]


@pytest.mark.parametrize("face", ["top", "bottom"])
@pytest.mark.parametrize(("outline", "hole", "edges"), CORNERS)
def test_card_drawing_template_and_guide_use_the_same_corner(
    tmp_path: Path, outline: Any, hole: tuple[float, float], edges: tuple[str, str], face: str
) -> None:
    p = Plate(thickness=inch(0.25), outline=tuple((inch(x), inch(y)) for x, y in outline), part_id="TRI")
    up = 1 if face == "top" else -1  # Y reads mirrored on the bottom face
    blind = Hole(inch(0.196), depth=3.0)  # so that it has to be drilled from this face
    p.drill(face, inch(hole[0]), up * inch(hole[1]), blind)
    (row,) = hole_table(p)
    assert (row.from_end, row.from_edge) == (pytest.approx(inch(0.5)), pytest.approx(inch(0.5)))
    (guide,) = drill_guides(p, faces=[face])
    assert isinstance(guide, PlateGuide)
    assert guide.edges == edges
    corner = [c for c in outline if sorted((abs(c[0] - hole[0]), abs(c[1] - hole[1]))) == [0.5, 0.5]]
    assert len(corner) == 1
    assert guide.corner == pytest.approx((inch(corner[0][0]), up * inch(corner[0][1])))
    names = [e.upper() for e in edges]
    package = part_package(p, tmp_path, pictures=False)
    card = words(package.index)
    assert f"Write {names[0]} and {names[1]} on the two square edges" in card
    assert f"tight against {names[0]} and {names[1]}" in card
    assert f"{edges[0].capitalize()}" in card or f"From {edges[0]}" in card
    marked = words(package.folder / "TRI-template.pdf")
    assert names[0] in marked
    assert f"{names[1]}: line this edge up" in marked
    others = {"LEFT EDGE", "RIGHT EDGE", "LOWER EDGE", "UPPER EDGE"} - set(names)
    assert not [o for o in others if o in card + marked]


# Drawings ---------------------------------------------------------------------------------------------


def test_drawing_says_what_a_machinist_needs(tmp_path: Path) -> None:
    t = small_tube(end_cut=cut_ends("end", 30))
    text = words(drawing(t, tmp_path / "d.pdf", name="Test rail", revision="B"))
    for needed in ("T-1", "Test rail", "6061-T6", "1 x 2 x 0.125 in tube", "6.000 in (152.40 mm)",
                   "30 degrees", "long point is on the right", "drill #9 (0.196 in), this wall only",
                   "2.500 in (63.50 mm)",
                   "0.600 in (15.24 mm), right", "has not measured", "seen from START"):  # fmt: skip
        assert needed in text, needed


# A plate 6 x 4 in about its middle, and two triangles with a square corner at the right. Then a hole, and
# what the drawing must say of it: how far from the end and from the edge, worked out from the corners.
WIDE = ((-3, -2), (3, -2), (3, 2), (-3, 2))
MEASURED = [
    (WIDE, "top", (-2, -1.25), ("LEFT EDGE", 1), ("from lower edge", 0.75)),
    (WIDE, "top", (1.5, 1), ("LEFT EDGE", 4.5), ("from lower edge", 3)),
    (WIDE, "bottom", (1.5, 1), ("LEFT EDGE", 4.5), ("from lower edge", 3)),
    (((0, 0), (6, 0), (6, 4)), "top", (4.75, 1.25), ("RIGHT EDGE", 1.25), ("from lower edge", 1.25)),
    (((6, 0), (6, 4), (0, 4)), "top", (5.25, 2.5), ("RIGHT EDGE", 0.75), ("from upper edge", 1.5)),
    (((6, 0), (6, 4), (0, 4)), "bottom", (5.25, 2.5), ("RIGHT EDGE", 0.75), ("from upper edge", 1.5)),
]


@pytest.mark.parametrize(("outline", "face", "hole", "end", "edge"), MEASURED)
def test_distances_beside_the_drawing_are_those_of_the_hole(
    tmp_path: Path, outline: Any, face: str, hole: Any, end: tuple[str, float], edge: tuple[str, float]
) -> None:
    p = Plate(thickness=inch(0.25), outline=tuple((inch(x), inch(y)) for x, y in outline), part_id="P-1")
    up = 1 if face == "top" else -1  # seen from below, the plate is turned over about its long edge
    p.drill(face, inch(hole[0]), inch(up * hole[1]), Hole(inch(0.196), depth=3.0))
    page = pages(drawing(p, tmp_path / "d.pdf"))[0]
    text = words(tmp_path / "d.pdf")
    assert end[0] in text
    assert edge[0] in text
    along, across = pointers(page)
    assert set(along) == {"0", f"{end[1]:.3f}  A1", "6.000"}
    assert set(across) == {"0", f"{edge[1]:.3f}"}
    # The plate is 6 in wide, so its picture gives the scale. Each line starts at the edge or the hole.
    scale = abs(along["6.000"] - along["0"]) / 6
    from_end = along[f"{end[1]:.3f}  A1"] - along["0"]
    from_edge = across[f"{edge[1]:.3f}"] - across["0"]
    assert from_end == pytest.approx(scale * end[1] * (1 if "LEFT" in end[0] else -1), abs=1e-4)
    seen = up if "lower" in edge[0] else -up  # the lower edge is at the top of a plate that is turned over
    assert from_edge == pytest.approx(scale * edge[1] * seen, abs=1e-4)
    assert crosses(page) == [pytest.approx((along["0"] + from_end, across["0"] + from_edge), abs=1e-4)]


def test_distances_on_the_drawing_of_a_tube_start_at_the_start_and_at_a_side(tmp_path: Path) -> None:
    from build123d import Vertex

    t = RectTube(length=inch(9), part_id="T-9")  # 1 in wide and 2 in high
    t.drill("top", inch(1.25), inch(0.2), NINE, through="wall")
    t.drill("left", inch(7), inch(-0.4), NINE, through="wall")
    # In the metal, one is 0.2 in to the left of the middle and the other 0.4 in above it. So they are
    # 0.5 + 0.2 in from the right side, and 1 + 0.4 in from the bottom.
    for place in ((1.25, 0.2, 0.95), (7, 0.45, 0.4)):
        assert not t.shape().solids()[0].is_inside(Vertex(*map(inch, place)).center())
    (page, *_) = pages(drawing(t, tmp_path / "d.pdf"))
    first, second = page.split("(LEFT FACE)")
    assert "(from right side)" in first
    assert "(from bottom side)" in second
    # With START at the left, the left face is seen with the bottom of the tube upwards.
    for view, name, end, edge, up in ((first, "A1", 1.25, 0.7, 1), (second, "A2", 7, 1.4, -1)):
        along, across = pointers(view)
        scale = (along["9.000"] - along["0"]) / 9
        far, side = scale * end, up * scale * edge
        assert along == pytest.approx(
            {"0": along["0"], f"{end:.3f}  {name}": along["0"] + far, "9.000": along["9.000"]}, abs=1e-4
        )
        assert across == pytest.approx({"0": across["0"], f"{edge:.3f}": across["0"] + side}, abs=1e-4)
        assert crosses(view) == [pytest.approx((along["0"] + far, across["0"] + side), abs=1e-4)]


def test_distances_on_the_drawing_of_a_shaft_name_its_shoulders_and_grooves(tmp_path: Path) -> None:
    s = HexShaft(
        length=inch(8), part_id="S-8", start_turn=TurnedEnd(inch(0.375), inch(0.5)),
        end_turn=TurnedEnd(inch(0.375), inch(0.75)), grooves=(Groove(inch(3), 1.0, 11.5),),
    )  # fmt: skip
    s.drill("flat0", inch(2), inch(0.1), Hole(inch(0.125)))
    page = pages(drawing(s, tmp_path / "d.pdf"))[0]
    along, across = pointers(page)
    # The second shoulder is 8 - 0.75 = 7.25 in from the start.
    expected = {"0": 0, "0.500  shoulder": 0.5, "2.000  A1": 2, "3.000  groove": 3, "7.250  shoulder": 7.25,
                "8.000": 8}  # fmt: skip
    assert set(along) == set(expected)
    scale = (along["8.000"] - along["0"]) / 8
    assert along == pytest.approx({k: along["0"] + scale * v for k, v in expected.items()}, abs=1e-4)
    assert set(across) == {"0", "0.100"}
    assert across["0.100"] - across["0"] == pytest.approx(scale * 0.1, abs=1e-4)
    # The shoulders are where the outline of the picture steps in, too.
    upright = {round((a - along["0"]) / scale, 3) for a, b, c, d in segments(page) if a == c and b != d}
    assert {0.5, 7.25} <= upright


def test_each_accuracy_on_the_drawing_belongs_to_its_own_way_of_working(tmp_path: Path) -> None:
    team = load_profile()
    given = {Accuracy.SAW: 1.0, Accuracy.GUIDE: 0.25, Accuracy.HAND: 0.9, Accuracy.LATHE: 0.05}
    own = {k: team.accuracy[k].model_copy(update={"value": v}) for k, v in given.items()}
    team = team.model_copy(update={"accuracy": own})
    # 1 / 25.4 = 0.0394, 0.25 / 25.4 = 0.0098, 0.9 / 25.4 = 0.0354 and 0.05 / 25.4 = 0.0020
    said = (
        "cut length within 0.039 in (1.00 mm); hole position with a printed guide within 0.010 in (0.25 mm); "
        "hole position marked by hand within 0.035 in (0.90 mm)"
    )
    assert f"This shop holds {said}." in words(drawing(small_tube(), tmp_path / "t.pdf", team=team))
    shaft = HexShaft(length=100, part_id="S-1", start_turn=TurnedEnd(9.5, 12))
    text = words(drawing(shaft, tmp_path / "s.pdf", team=team))
    assert "This shop holds cut length within 0.039 in (1.00 mm); turned diameter within 0.002 in" in text


def test_same_part_gives_the_same_file(tmp_path: Path) -> None:
    a = drawing(small_tube(), tmp_path / "a.pdf").read_bytes()
    assert a == drawing(small_tube(), tmp_path / "b.pdf").read_bytes()


def test_labels_and_wrapped_text_never_collide(tmp_path: Path) -> None:
    place = spread([10, 10.1, 10.2, 50], 3, 0, 60)
    assert place == sorted(place)
    assert min(b - a for a, b in pairwise(place)) >= 3 - 1e-6
    assert "".join(wrap("supercalifragilistic word", 12, 10)).replace(" ", "") == "supercalifragilisticword"
    sheet = Sheet(tmp_path / "s.pdf", "table")
    sheet.table(20, 250, ["A"], [[str(i)] for i in range(80)], [30])
    sheet.save()
    text = words(tmp_path / "s.pdf").split()
    assert [t for t in text if t.isdigit() and int(t) < 80][:3] == ["0", "1", "2"]
    assert "79" in text
    assert len(pages(tmp_path / "s.pdf")) > 1


# Job steps --------------------------------------------------------------------------------------------


def test_ends_are_cut_at_an_angle_after_drilling_and_lathe_work_comes_first() -> None:
    team = load_profile()
    t = small_tube(end_cut=cut_ends("end", 30))
    titles = [s.title for s in plan_work(t, [], team).steps]
    assert titles.index("Mark and drill A1, A2") < titles.index("Cut the end at an angle")
    s = HexShaft(length=200, start_turn=TurnedEnd(9, 15), end_tap=TappedEnd("1/4-20", inch(0.201), 19))
    s.drill("flat0", 100, 0, NINE)
    plan = plan_work(s, [], team)
    titles = [x.title for x in plan.steps]
    assert titles.index("Lathe: turn start") < titles.index("Mark and drill A1")
    assert titles.index("Mark the ends and the faces") < titles.index("Lathe: turn start")
    assert plan.taps == ["1/4-20 tap, with cutting fluid"]
    assert any(d.startswith("#7") for d in plan.drills)


def test_shaft_ends_and_flats_are_named_before_the_lathe() -> None:
    team = load_profile()

    def mark(**fields: Any) -> str:
        s = HexShaft(length=200, **fields)
        s.drill("flat1", 100, 0, NINE)
        s.drill("flat3", 60, 0, NINE)
        steps = plan_work(s, [], team).steps
        assert steps[1].title == "Mark the ends and the faces"
        return steps[1].words

    turned, tapped = TurnedEnd(inch(0.375), inch(0.75)), TappedEnd("10-32", inch(0.159), 19)
    text = mark(start_turn=turned, end_tap=tapped)
    assert "START on the end that will be turned to 0.375 in for 0.750 in" in text
    assert "END on the end that will be tapped 10-32" in text
    assert "FLAT3 is 2 flats further" in text
    assert "START on the end that stays plain" in mark(end_tap=tapped)
    assert "START on one end and END on the other" in mark(start_tap=tapped, end_tap=tapped)  # either will do


def test_card_says_which_walls_to_drill(tmp_path: Path) -> None:
    t = RectTube(length=inch(12), part_id="BW-1")
    t.drill("left", inch(3), 0, NINE, reason="bolt")  # through both walls, 1 in apart
    t.drill("left", inch(6), 0, Hole(inch(0.257)), through="wall")
    card = words(part_package(t, tmp_path, pictures=False).index)
    assert "Drill A1 with #9, right through BOTH walls; B1 with F, through this wall only." in card


def test_card_asks_for_a_shop_clamp_only_where_the_guide_has_room_for_one() -> None:
    def text(long: float) -> str:
        t = RectTube(length=inch(long), part_id="T-1")
        t.drill("top", inch(0.5), 0, NINE, through="wall")
        return card_text(t, drill_guides(t))

    assert "shop clamp on the CLAMP mark" in text(12)
    assert "clamp screws by hand" in text(1)
    assert "CLAMP mark" not in text(1)


def test_card_says_to_drill_through_the_other_part_when_a_guide_is_not_accurate_enough() -> None:
    """A 10-32 screw in a #9 hole forgives 0.15 mm, and a printed guide places holes within 0.30 mm."""
    title = "Is the part that bolts on already drilled?"

    def steps(hole: Hole) -> dict[str, str]:
        plate = Plate(thickness=inch(0.25), size=(150, 100), part_id="P-1")
        for x in (-50, -25, 0, 25):
            plate.drill("top", x, 20, hole)
        plate.drill("top", 60, 0, Hole(inch(1.125)), reason="bearing")  # says nothing of a screw
        guides = [("top", g) for g in drill_guides(plate)]
        return {s.title: s.words for s in plan_work(plate, guides, load_profile()).steps}

    tight = steps(NINE)
    order = list(tight)
    assert order.index("Mark the edges") < order.index(title) < order.index("Drill with guide top")
    assert tight[title].startswith("A1 to A4 must be within 0.006 in (0.15 mm) of the holes they meet")
    assert "a guide only gives 0.012 in (0.30 mm)" in tight[title]
    assert title not in steps(Hole(inch(0.201), for_fastener="8-32"))  # that leaves 0.94 mm


def test_holes_in_a_row_are_named_in_short() -> None:
    assert tag_list(["A7", "A8", "A9", "A10", "A12", "A13", "B1"]) == "A7 to A10, A12, A13, B1"
    assert tag_list(["A2", "A1", "AB1", "AB2", "AB3"]) == "A2, A1, AB1 to AB3"
    walls = [("A1", "top"), ("A2", "top"), ("A3", "top"), ("B1", "")]
    assert place_list(walls) == "A1 to A3 in the top wall, B1"
    plate = Plate(thickness=3, size=(300, 100), part_id="P-1")
    for i in range(20):
        plate.drill("top", -140 + 14 * i, 10 * (i % 2), Hole(inch(3 / 32)))
    (step,) = [s for s in plan_work(plate, [], load_profile()).steps if s.title.startswith("Mark and drill")]
    assert step.title == "Mark and drill A1 to A20"
    assert "No guide covers A1 to A20: a guide would not fit there, or would be no more" in step.words
    assert "A hole marked this way is within 0.031 in (0.80 mm) of its place." in step.words
    assert "pilot" not in step.words  # nothing is smaller than a small pilot
    for i in range(12):
        plate.drill("top", -140 + 20 * i, 40, Hole(4 + i / 4))
    (step,) = [s for s in plan_work(plate, [], load_profile()).steps if s.title.startswith("Mark and drill")]
    assert step.title == "Mark and drill 32 holes"  # thirteen names do not fit on its line
    assert "Drill a small pilot first in every hole over 1/8 in." in step.words


def test_card_of_a_shaft_speaks_only_of_what_the_shaft_has(tmp_path: Path) -> None:
    shaft = HexShaft(
        length=100, name="Idler", start_tap=TappedEnd("10-32", inch(0.159), 19), part_id="S-1",
        grooves=(Groove(at=50, width=1.1, diameter=11),),
    )  # fmt: skip
    text = words(make(shaft, tmp_path).index)
    assert "cut it square, 4.000 in (101.59 mm) long. The lathe takes it down to 3.937 in" in text
    assert "10-32 threads A 10-32 screw turns in by hand" in text
    assert "Ring groove 0.433 in (11.00 mm) diameter" in text
    for absent in ("end stop of a guide", "Look at the marks", "Every hole"):  # it has no guide and no holes
        assert absent not in text
    plain = words(make(HexShaft(length=100, part_id="S-2"), tmp_path).index)
    assert "cut it square, 3.937 in (100.00 mm) long" in plain
    assert "threads" not in plain


def test_card_and_drawing_call_things_by_their_names(tmp_path: Path) -> None:
    plate = Plate(thickness=inch(0.125), size=(150, 100), name="Wing plate")
    for x in (-50, 50):
        plate.drill("top", x, 0, Hole(inch(0.191), for_fastener="0.1875 in rivet"))
    text = words(make(plate, tmp_path).index)
    assert "3/16 in rivet Drops through both of its holes" in text
    assert "2 holes for a 3/16 in rivet may be out of place by 0.09 mm at most" in text
    sheet = words(tmp_path / "Wing-plate" / "Wing-plate-drawing.pdf")
    assert sheet.startswith("Wing plate Team")  # once, with no part number to go above it


def test_drawing_names_every_hole_that_a_guide_cannot_place_well_enough(tmp_path: Path) -> None:
    plate = Plate(thickness=inch(0.125), size=(150, 100), part_id="P-1")
    plate.drill("top", -50, 0, NINE)  # may be 0.15 mm out
    plate.drill("top", 0, 0, Hole(inch(0.196), for_fastener="0.1875 in rivet"))  # may be 0.22 mm out
    plate.drill("top", 50, 0, Hole(inch(0.196), for_fastener="8-32"))  # may be 0.81 mm out
    text = words(drawing(plate, tmp_path / "d.pdf"))
    assert "up to 0.006 in (0.15 mm) out of place (A1)" in text
    assert "half of that where a screw goes into a thread" in text
    assert "drill A1, A2 through the mating part, if that has plain holes and no threads" in text


def test_pins_go_in_after_their_holes_are_drilled() -> None:
    """Guides that print the same are listed once, so the list alone is not the order of work."""
    team = load_profile()
    poor = team.accuracy[Accuracy.HAND].model_copy(update={"value": 5.0})  # so that guides move along often
    team = team.model_copy(update={"accuracy": {**team.accuracy, Accuracy.HAND: poor}})
    t = RectTube(length=inch(52), part_id="PIN-2")
    for i in range(13):
        t.drill("top", inch(2 + 4 * i), 0, NINE if i % 3 else Hole(inch(0.257)), through="wall")
    guides = [(f"g{i}", g) for i, g in enumerate(drill_guides(t, team=team))]
    steps = plan_work(t, guides, team).steps
    drilled: set[str] = set()
    pins = 0
    for step in steps:
        if step.title.startswith("Drill with guide"):
            if pin := re.search(r"PIN is over hole (\w+)", step.words):
                assert pin[1] in drilled
                pins += 1
            name, place = re.findall(r"\d+", f"{step.title}, 1")[:2]
            _, guide = guides[int(name)]
            tags = zip(guide.stations, guide.setups[int(place) - 1].tags, strict=True)
            drilled |= {tag for station, tag in tags if station.use != "pin"}
    assert pins > 1
    assert "Measure from START to the pin: it must be" in " ".join(s.words for s in steps)
    assert len(drilled) == 13


def test_every_way_to_place_a_hole_says_how_far_off_it_may_be() -> None:
    """A student chooses between a guide and paper by these numbers, so each step has to give its own."""
    t = RectTube(length=inch(52), part_id="PIN-3")
    for i in range(13):
        t.drill("top", inch(2 + 4 * i), 0, NINE, through="wall")
    t.drill("left", inch(3), 0, NINE)
    guides = [(f"g{i}", g) for i, g in enumerate(drill_guides(t))]
    steps = plan_work(t, guides, load_profile()).steps
    text = {
        "first": next(s.words for s in steps if "TOP face" in s.words and "START touches" in s.words),
        "moved": next(s.words for s in steps if "marked PIN" in s.words),
        "end": next(s.words for s in steps if "END touches the stop" in s.words),
        "walls": next(s.words for s in steps if "BOTH walls" in s.words),
        "paper": next(s.words for s in steps if s.title.startswith("Mark and drill")),
    }
    assert text["first"].endswith("Each hole is then within 0.012 in (0.30 mm) of its place.")
    assert text["moved"].endswith("The hole is then within 0.028 in (0.70 mm) of its place.")
    assert "within 0.012 in (0.30 mm) of its place, measured from END" in text["end"]
    assert "if the part is not within 0.020 in (0.50 mm) of its length, mark these" in text["end"]
    assert text["walls"].endswith("and within 0.016 in (0.41 mm) in the far wall.")
    assert "A hole marked this way is within 0.031 in (0.80 mm) of its place." in text["paper"]
    # The rivets need 0.15 mm, which neither way gives, so the student hears it for both.
    [meet] = [s.words for s in steps if s.title == "Is the part that bolts on already drilled?"]
    assert "A1 to A14 must be within 0.006 in (0.15 mm)" in meet
    assert (
        "a guide only gives 0.012 in (0.30 mm) at best, and marking from paper only 0.031 in (0.80 mm)"
        in meet
    )


def test_no_oil_on_polycarbonate() -> None:
    def text(material: str) -> str:
        p = Plate(thickness=inch(0.25), size=(inch(8), inch(6)), material=material, part_id="PC-1")
        p.drill("top", 0, 0, inch(1.125))  # a pilot in the guide, and then a hole saw
        p.drill("top", inch(2), inch(1), Hole(inch(0.159), thread="10-32"))
        return card_text(p, drill_guides(p))

    clear, metal, other = text("polycarbonate"), text("6061-T6"), text("acetal")
    assert clear.count("cutting fluid") == 1
    assert "cracks where oil or cutting fluid touches it" in clear
    assert "10-32 tap, with water or air, and no oil" in clear
    assert "1000 rpm up to 1/4 in" in clear  # Interstate Plastics: 1000 to 1500 rpm
    assert "10-32 tap, with cutting fluid" in metal
    assert "rpm" not in metal
    assert "cutting fluid" not in other
    assert "the coolant that suits acetal" in other


# Packages ---------------------------------------------------------------------------------------------


def roller() -> RollerTube:
    size = find_tubes()[0]
    return RollerTube(
        length=inch(15), stock_id=size.stock_id, outside_diameter=size.outside_diameter,
        inside_diameter=size.inside_diameter, part_id="ROL",
    )  # fmt: skip


def make(part: Any, folder: Path, **options: Any) -> Any:
    return part_package(part, folder, pictures=False, **options)


def test_package_is_complete_and_only_rebuilt_when_something_changed(tmp_path: Path) -> None:
    first = make(small_tube(), tmp_path, quantity=2)
    assert first.rebuilt
    assert (first.revision, first.folder.name) == ("A", "T-1")
    assert set(first.files) == {"T-1.pdf", "T-1-drawing.pdf", "T-1-template.pdf", "T-1-top-start.stl"}
    card = words(first.index)
    bushing = bushing_choices(inch(0.196))[0].part_number
    for needed in ("Test rail", "Revision A", first.version, "estimate, not measured", "Safety", "gloves",
                   "Drill with guide top-start", "engraved side against the RIGHT face", "Measured",
                   "Checked by", bushing, "1. Cut it square to length", "#9 (0.196 in)",
                   "T-1/T-1.pdf"):  # fmt: skip
        assert needed in card, needed

    stamp = {f: (first.folder / f).stat().st_mtime_ns for f in first.files}
    again = make(small_tube(), tmp_path, quantity=2)
    assert not again.rebuilt
    assert stamp == {f: (again.folder / f).stat().st_mtime_ns for f in again.files}
    assert make(small_tube(), tmp_path, quantity=3).rebuilt  # the count is on the card
    (first.folder / "T-1-drawing.pdf").unlink()
    assert make(small_tube(), tmp_path, quantity=3).rebuilt  # a missing file is made again


def test_a_part_whose_class_has_changed_gets_a_new_package(tmp_path: Path, saved_long_ago: None) -> None:
    """The part has the same parameters, so its key is the same. Only the code of the design is different."""
    code = """
from frccad.core.interfaces import Hole
from frccad.parts.stock import Plate


class Lid(Plate):
    def __post_init__(self):
        super().__post_init__()


def lid():
    return Lid(thickness=6, size=(100, 60), part_id="L-1")
"""

    def make_lid(text: str) -> bool:
        path = tmp_path / "lid_design.py"
        path.write_text(text)
        spec = importlib.util.spec_from_file_location("lid_design", path)
        assert spec is not None
        assert spec.loader is not None
        module = importlib.util.module_from_spec(spec)
        sys.modules["lid_design"] = module
        exec(compile(text, path, "exec"), module.__dict__)  # not from Python's cache of the old file
        return make(module.lid(), tmp_path / "shop").rebuilt

    try:
        assert make_lid(code)
        assert not make_lid(code)
        assert make_lid(code + "\n# the lid is built in another way now\n")
    finally:
        del sys.modules["lid_design"]


def test_cards_of_parts_that_are_gone_are_moved_out_of_the_way(tmp_path: Path) -> None:
    """The folder once kept the card of an axle whose number now belonged to a printed spacer."""
    robot = bolted()
    part_packages(robot, tmp_path, pictures=False)
    note = tmp_path / "F-2" / "from-the-shop.txt"
    note.write_text("keep me")
    robot.find("top_plate").item.part_id = "F-9"
    heard: list[str] = []
    part_packages(robot, tmp_path, pictures=False, told=heard.append)
    assert not (tmp_path / "F-2").exists()
    old = tmp_path / "OLD-DO-NOT-MAKE" / "F-2"
    assert {"F-2.pdf", "from-the-shop.txt"} <= {f.name for f in old.iterdir()}
    assert any("no longer has these parts: F-2" in words for words in heard)
    robot.find("top_plate").item.part_id = "F-2"  # it comes back, and is another plate now
    robot.find("top_plate").item.drill("top", 0, inch(1), 5.0)
    robot.find("top_plate").item.name = "Another plate"
    packages = part_packages(robot, tmp_path, pictures=False)
    assert {p.folder.name: p.revision for p in packages} == {"F-1": "A", "F-2": "B"}
    assert [(p.folder.name, bool(p.was)) for p in packages] == [("F-1", False), ("F-2", True)]
    assert not any(p.was for p in part_packages(robot, tmp_path, pictures=False))
    assert [f.name for f in (tmp_path / "OLD-DO-NOT-MAKE").iterdir()] == ["F-9"]


def test_design_change_gets_a_new_revision_and_removes_old_guides(tmp_path: Path) -> None:
    make(small_tube(), tmp_path)
    note = tmp_path / "T-1" / "notes-from-the-shop.txt"
    note.write_text("keep me")
    changed = RectTube(length=inch(6), part_id="T-1", name="Test rail")
    changed.drill("left", inch(1), 0, NINE, through="wall")
    package = make(changed, tmp_path)
    assert package.revision == "B"
    assert not (tmp_path / "T-1" / "T-1-top-start.stl").exists()
    assert (tmp_path / "T-1" / "T-1-left-start.stl").exists()
    assert note.read_text() == "keep me"
    history = json.loads((package.folder / "package.json").read_text())["history"]
    assert [h["revision"] for h in history] == ["A", "B"]
    assert history[1]["version"] == package.version
    assert not list(tmp_path.glob(".making-*"))
    assert [next_letter(x) for x in ("A", "Z", "AZ", "ZZ")] == ["B", "AA", "BA", "AAA"]


def test_card_warns_before_a_bad_part_is_made(tmp_path: Path) -> None:
    t = RectTube(length=inch(6), part_id="T-9")
    t.drill("top", inch(0.2), 0, NINE, through="wall")  # 0.2 in from the end; it needs 0.294 in
    package = make(t, tmp_path)
    assert "Do not make this part yet" in words(package.index)
    assert any(n.startswith("A1 has 0.200 in (5.08 mm) from its centre") for n in package.notes)


def test_notes_name_holes_as_the_card_does_and_say_things_once(tmp_path: Path) -> None:
    t = RectTube(length=inch(8), part_id="T-9")
    for x in (1, 2, 3):
        t.drill("top", inch(x), inch(0.25), NINE, through="wall")
    notes = make(t, tmp_path).notes
    corner = [n for n in notes if "corner of the tube" in n]
    assert corner == ["A1 to A3: each is 0.250 in (6.35 mm) from the corner of the tube"]
    # Beside a hole drawn on the bottom of a plate: the card calls it by its label too.
    p = Plate(thickness=inch(0.25), size=(80, 60), part_id="P-9")
    p.drill("bottom", 33, 0, NINE)
    plate_notes = make(p, tmp_path).notes
    assert any(n.startswith("A1 has") and "to the edge" in n for n in plate_notes)
    for package_notes in (notes, plate_notes):
        assert len(package_notes) == len(set(package_notes))
        assert not [n for n in package_notes if "category tool" in n or "x=" in n]


def test_guide_that_fails_its_checks_is_never_written(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    wrong = drill_guides(RectTube(length=inch(6), part_id="T-1", holes=[small_tube().holes[0]]))
    monkeypatch.setattr(packages_module, "drill_guides", lambda part, **_: wrong)
    package = make(small_tube(), tmp_path)
    assert not list(tmp_path.rglob("*.stl"))
    assert any(n.startswith("No drill guide: it failed its own check fixture.") for n in package.notes)
    assert "No guide covers A1, A2" in words(package.index)


def test_a_bad_guide_for_one_group_costs_the_others_nothing(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """One of them is moved by 3 mm, and the plate has guides from its corner and for another group."""
    robot = far_brace()
    low, high = robot.nodes["low"], robot.nodes["high"]
    brace(robot, low["top"].shifted(180, 60), high["bottom"], name="second")
    assert isinstance(low.item, Plate)
    low.item.drill("top", -240, -210, NINE)  # beside the corner
    honest = packages_module.group_guides

    def careless(*args: Any, **more: Any) -> list[PlateGuide]:
        first, *others = honest(*args, **more)
        moved = tuple(replace(s, x=s.x + 3) for s in first.stations)
        return [replace(first, stations=moved), *others]

    monkeypatch.setattr(packages_module, "group_guides", careless)
    package = next(p for p in part_packages(robot, tmp_path, pictures=False) if p.folder.name == "F-6")
    card = words(package.index)
    assert sorted(f.name for f in package.folder.glob("*.stl")) == ["F-6-top-line.stl", "F-6-top.stl"]
    assert [n for n in package.notes if n.startswith("No drill guide: it failed its own check fixture.holes")]
    assert card.count("by hand marks alone") == 1


def test_part_without_a_possible_guide_still_gets_a_card(tmp_path: Path) -> None:
    pan = Plate(thickness=inch(0.25), size=(inch(24), inch(24)), part_id="P-1")
    pan.drill("top", 0, 0, NINE)  # 12 in from every edge, and the printer is 10 in wide
    package = make(pan, tmp_path)
    assert not [f for f in package.files if f.endswith(".stl")]
    assert any("paper template" in n for n in package.notes)
    assert "No guide covers A1" in words(package.index)


def test_a_plate_with_no_square_corner_is_drilled_with_a_guide_as_a_blank(
    tmp_path: Path,
) -> None:
    """Its blank has two square edges, and the card says to drill the blank first."""
    diamond = Plate(thickness=6, outline=((-90, 0), (0, -70), (90, 0), (0, 70)), part_id="P-1")
    for x in (-60, 0, 60):
        diamond.drill("top", x, 0, NINE)
    (guide,) = drill_guides(diamond)
    assert not [f for f in check_guides(diamond, guide).findings() if f.severity is Severity.ERROR]
    package = make(diamond, tmp_path)
    assert "P-1-top.stl" in package.files
    card = words(package.index)
    assert (
        card.index("Do not cut the shape yet")
        < card.index("Drill with guide top")
        < card.index("Cut the outline")
    )


def test_card_says_which_edge_of_a_plate_is_the_long_one() -> None:
    """The blank is ``long x short``. With LEFT EDGE on the wrong side every hole would be wrong."""

    def mark(x: float, y: float) -> str:
        steps = plan_work(Plate(thickness=6, size=(x, y)), [], load_profile()).steps
        return next(s.words for s in steps if s.title == "Mark the edges")

    assert "The LEFT EDGE is a longer side, 12.000 in (304.80 mm) long." in mark(inch(5), inch(12))
    assert "The LOWER EDGE is a longer side, 12.000 in (304.80 mm) long." in mark(inch(12), inch(5))
    assert "longer side" not in mark(100, 100.2)


def test_one_crowded_hole_does_not_cost_the_part_its_guide(tmp_path: Path) -> None:
    t = small_tube()
    t.drill("top", inch(2.5) + 7, inch(0.1), NINE, through="wall")
    package = make(t, tmp_path)
    assert any(f.endswith(".stl") for f in package.files)
    assert any("too close for two bushings" in n for n in package.notes)
    assert "Mark and drill A3" in words(package.index)


def test_a_hole_that_no_bushing_suits_does_not_cost_the_part_its_guide(tmp_path: Path) -> None:
    t = small_tube()
    t.drill("top", inch(4), 0, 3.0, through="wall")
    package = make(t, tmp_path)
    assert "T-1-top-start.stl" in package.files
    assert "Not in a guide: no drill bushing in the catalog suits hole B1 of 3.00 mm, or a pilot for it" in (
        package.notes
    )
    assert "Mark and drill B1" in words(package.index)


def test_a_part_whose_holes_are_all_too_small_for_a_guide_says_only_that(tmp_path: Path) -> None:
    tab = Plate(thickness=3, size=(50, 30), part_id="P-1")
    tab.drill("top", 0, 0, Hole(inch(3 / 32)))
    assert drill_guides(tab, skip=["A1"]) == []
    assert not [n for n in make(tab, tmp_path).notes if "No drill guide" in n]


def test_packages_of_an_assembly_count_the_parts(tmp_path: Path) -> None:
    bench = Assembly("frame")
    for i in range(3):
        bench.add(small_tube(), f"rail{i}", at=Frame.at(y=100 * i))
    bench.add(HexShaft(length=100, part_id="S-1"), "shaft", at=Frame.at(z=200))
    rails, shaft = part_packages(bench, tmp_path, pictures=False)
    assert json.loads((rails.folder / "package.json").read_text())["quantity"] == 3
    assert shaft.folder.name == "S-1"
    bench.add(HexShaft(length=120, part_id="S-1"), "other", at=Frame.at(z=300))
    with pytest.raises(PackagesError, match="S-1: different parts share this id") as caught:
        part_packages(bench, tmp_path, pictures=False)
    assert [p.folder.name for p in caught.value.packages] == ["T-1"]
    assert "an old package is still there" in str(caught.value)


def test_a_design_that_says_do_not_make_gets_no_files(tmp_path: Path) -> None:
    """Nobody may cut metal from the faulty designs in designs/defects, nor from a robot with one in it."""
    arm = Assembly("faulty arm")
    arm.add(small_tube(), "rail", at=Frame.identity())
    assert part_packages(arm, tmp_path / "fine", pictures=False)
    arm.notes.append("DO NOT MAKE: this design has a mistake in it on purpose")
    robot = Assembly("robot")
    robot.add(arm, "arm", at=Frame.identity())
    for design in (arm, robot):
        with pytest.raises(FabError, match=r"nothing was written for faulty arm\. DO NOT MAKE: this design"):
            part_packages(design, tmp_path / "shop", pictures=False)
        with pytest.raises(FabError, match="DO NOT MAKE"):
            write_part_files(design, tmp_path / "parts")
    assert not (tmp_path / "shop").exists()
    assert not (tmp_path / "parts").exists()


def test_mirrored_part_gets_its_own_package(tmp_path: Path) -> None:
    rail = RectTube(length=inch(8), part_id="RAIL")
    rail.drill("left", inch(2), inch(0.5), NINE, through="wall")
    bench = Assembly("pair")
    bench.add(rail, "left", at=Frame.identity())
    bench.add(Mirrored(base=rail), "right", at=Frame.at(y=200))
    left, right = part_packages(bench, tmp_path, pictures=False)
    assert [left.folder.name, right.folder.name] == ["RAIL", "RAIL-M"]
    assert left.version != right.version
    assert "RAIL-left-start.stl" in left.files
    assert "RAIL-M-right-start.stl" in right.files  # the hole is in the other side
    # 0.5 in from the middle of the 2 in side is the same height above the bottom on both hands.
    heights = [re.findall(r"([\d.]+) in \([\d.]+ mm\), bottom", words(p.index)) for p in (left, right)]
    assert heights[0] == heights[1] != []


class Handed(RectTube):
    """A tube with a notch on one side, whose author forgot to say that it has a left and a right."""

    def build(self, lod: LOD) -> Any:
        from build123d import Box, Pos

        return super().build(lod) - Pos(50, self.width / 2, 0) * Box(20, 10, 20)


def test_one_bad_part_does_not_stop_the_others(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    bench = Assembly("robot")
    bench.add(small_tube(), "rail", at=Frame.identity())
    bench.add(Mirrored(base=Handed(length=100, part_id="H-1")), "handed", at=Frame.at(y=100))
    bench.add(HexShaft(length=100, part_id="S-1"), "shaft", at=Frame.at(y=200))
    bench.add(CrushBlock(length=25, width=18, height=44), "block", at=Frame.at(y=300))  # printed
    bench.add(TurnedSpacer(length=20, bore=inch(0.196), part_id="SP-1"), "spacer", at=Frame.at(y=400))
    real = packages_module.drawing

    def broken(part: Any, *args: Any, **options: Any) -> Path:
        if part.part_id == "S-1":
            raise RuntimeError("the pen is empty")
        return real(part, *args, **options)

    monkeypatch.setattr(packages_module, "drawing", broken)
    with pytest.raises(PackagesError) as caught:
        part_packages(bench, tmp_path, pictures=False)
    assert [p.folder.name for p in caught.value.packages] == ["T-1", "SP-1"]
    assert set(caught.value.failed) == {"handed", "S-1"}
    text = str(caught.value)
    assert text.startswith("packages written: 2, but these parts have none:")
    assert "the pen is empty" in text
    assert "other_hand" in text
    assert sorted(p.name for p in tmp_path.iterdir()) == ["ASSEMBLY.pdf", "READ-FIRST.pdf", "SP-1", "T-1"]
    first = words(tmp_path / "READ-FIRST.pdf")
    assert "Do not make these yet" in first
    assert first.count("S-1") == 1  # not in the list of parts, which each have a folder
    assert "S-1: the pen is empty" in first


def test_parts_without_flat_faces_and_odd_tubes_get_a_card(tmp_path: Path) -> None:
    package = make(roller(), tmp_path)
    assert set(package.files) == {"ROL.pdf", "ROL-drawing.pdf"}
    assert "round tube" in words(package.index)
    spacer = TurnedSpacer(length=20, bore=inch(0.196), part_id="SP-1")
    card, drawn = (words(make(spacer, tmp_path).folder / f"SP-1{n}.pdf") for n in ("", "-drawing"))
    assert "Lathe: outside and hole" in card
    assert "chop saw" not in card
    assert all(t in drawn for t in ("0.375 in (9.52 mm) diameter", "#9 (0.196 in), right through", "0.787"))
    sleeve = SiliconeSleeve(over=roller().outside_diameter, length=50, part_id="SL-1")
    card = words(make(sleeve, tmp_path).index)
    assert f"{sleeve.cut_length:.2f} mm" in card
    assert "Trim it to 1.969 in" in card
    odd = RectTube(length=inch(12), width=inch(1.5), height=inch(1.5), part_id="T15")
    odd.drill("top", inch(2), 0, NINE, through="wall")
    package = make(odd, tmp_path)
    assert "T15-top-start.stl" in package.files  # with no clamp side, it fits a tube of any size
    assert any("no clamp screws" in n and "1.5 in tube" in n for n in package.notes)


def test_pin_hole_in_a_turned_end_is_drilled_with_a_guide(tmp_path: Path) -> None:
    s = HexShaft(length=inch(8), part_id="SH", start_turn=TurnedEnd(inch(0.375), inch(0.75)))
    s.drill("flat0", inch(0.3), 0, inch(0.128), reason="cotter pin")
    package = make(s, tmp_path)
    assert "SH-flat0-start.stl" in package.files
    assert not [n for n in package.notes if "guide" in n]


def test_the_middle_of_a_round_bar_is_drilled_on_the_lathe(tmp_path: Path) -> None:
    """The puck of a hard stop: 1 in round, 3/8 in long, with a 10-32 thread through its middle."""
    puck = StopPuck(part_id="P-1")
    puck.drill("start", 0, 0, Hole(inch(0.159), thread="10-32"))
    package = part_package(puck, tmp_path, pictures=False)
    assert set(package.files) == {"P-1.pdf", "P-1-drawing.pdf"}
    text = words(package.index)
    assert "round bar, 1 in or larger" in text
    assert "Saw off a piece 0.438 in" in text
    assert "Center drill, then drill #21 (0.159 in) for A1, through" in text
    assert "Tap A1 10-32" in text
    assert "No guide covers" not in text
    assert "drill press or" not in text.partition("Safety")[0]
    assert "In the middle of the start face" in text
    assert not any("No drill guide" in n for n in package.notes)


def test_the_shop_folder_says_how_long_to_cut_chain_and_rope(tmp_path: Path) -> None:
    """Chain and rope are bought, so they have no job card. The notes of the design say how long they are."""
    bench = Assembly("bench")
    bench.add(StopPuck(part_id="P-9"), "puck", at=Frame.identity())
    bench.notes += [
        "cut the drive chain to 225 links (56.25 in, 1429 mm)",
        *[f"note {n} " * 30 for n in range(40)],
    ]
    part_packages(bench, tmp_path, pictures=False)
    text = words(tmp_path / "READ-FIRST.pdf")
    assert "cut the drive chain to 225 links (56.25 in, 1429 mm)" in text
    assert "note 39" in text
    bench.notes.clear()
    part_packages(bench, tmp_path, pictures=False)
    text = words(tmp_path / "READ-FIRST.pdf")
    assert "P-9" in text  # the list of parts stays
    assert "note" not in text
    assert "225 links" not in text


def test_holes_beside_the_middle_of_a_round_bar_get_a_template(tmp_path: Path) -> None:
    """Its face has no straight edge, so the paper is cut out along the circle."""
    flange = StopPuck(part_id="P-2", diameter=inch(3))
    flange.drill("end", inch(1), 0, NINE)
    flange.drill("end", -inch(1), 0, NINE)
    package = part_package(flange, tmp_path, pictures=False)
    assert "P-2-template.pdf" in package.files
    text = words(package.folder / "P-2-template.pdf")
    assert "Cut along the circle" in text
    assert "START" not in text
    (page,) = pages(package.folder / "P-2-template.pdf")
    cross = 0.196 + 2 * 2.0 / 25.4
    level = [(a, c) for a, b, c, d in segments(page) if abs(b - d) < 1e-6 and abs(abs(a - c) - cross) < 1e-3]
    first, second = sorted((a + c) / 2 for a, c in level)
    assert second - first == pytest.approx(2.0, abs=2e-3)
    card = words(package.index)
    assert "Print the paper template" in card
    assert "1.000 in (25.40 mm) from middle" in card


def test_a_round_plate_is_drawn_whole_on_its_template(tmp_path: Path) -> None:
    disc = RoundPlate(part_id="P-3", length=6, diameter=inch(8))
    disc.drill("top", inch(3), 0, NINE)
    assert is_shaped(disc)
    d = datum(disc, "top")
    assert (d.x0, d.y0) == pytest.approx((-inch(4), -inch(4)))
    assert pieces(disc, "top", [])[0].x == pytest.approx((-inch(4), inch(4)))
    text = words(paper_template(disc, tmp_path / "t.pdf"))
    assert "TOP FACE" in text


def test_bought_and_printed_parts_have_no_package(tmp_path: Path) -> None:
    with pytest.raises(FabError, match="bought, not made"):
        make(bushing_choices(inch(0.196))[0], tmp_path)
    with pytest.raises(FabError, match="is printed"):
        make(CrushBlock(length=25, width=18, height=44), tmp_path)


def test_qr_code_holds_the_link(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    seen: list[str] = []
    original = Sheet.qr
    monkeypatch.setattr(Sheet, "qr", lambda self, data, *a: (seen.append(data), original(self, data, *a))[1])
    make(small_tube(), tmp_path / "a")
    make(small_tube(), tmp_path / "b", base_url="https://example.org/parts/")
    assert seen == ["T-1/T-1.pdf", "https://example.org/parts/T-1/T-1.pdf"]


def test_long_part_is_cut_short_for_its_picture() -> None:
    t = RectTube(length=inch(40), part_id="T-4")
    t.drill("top", inch(39), 0, NINE, through="wall")
    (guide,) = drill_guides(t)
    scene, at = on_short_stock(t, guide)
    work = next(p.part for p in scene.parts() if p.path == "work")
    assert isinstance(work, RectTube)
    assert work.length < inch(8)
    # The hole is still 1 in from the end, and still under the bushing.
    assert work.length - work.holes[0].x == pytest.approx(inch(1))
    bush = next(p for p in scene.parts() if p.path == "bushing1")
    assert bush.frame.origin[0] == pytest.approx(work.holes[0].x)
    assert at.origin[0] == pytest.approx(work.length)


@pytest.mark.browser
def test_pictures_of_the_part_and_of_each_guide(tmp_path: Path) -> None:
    from frccad.viewer import BrowserNotFoundError, find_browser

    try:
        find_browser()
    except BrowserNotFoundError as missing:
        pytest.skip(str(missing))
    package = part_package(small_tube(), tmp_path)
    for name in ("T-1.png", "T-1-top-start-1.png"):
        assert (package.folder / name).stat().st_size > 5000
    assert len(hole_table(small_tube())) == 2


# What the card says because the whole design is known ---------------------------------------------------


def bolted() -> Assembly:
    """A plate on a tube, with a bought bracket beside it."""
    robot = Assembly("bolted")
    rail = robot.add(RectTube(length=inch(20), name="Rail", part_id="F-1"), "left_rail", at=Frame.identity())
    plate = Plate(
        thickness=inch(0.25), size=(inch(6), inch(3)), material="6061-T6", part_id="F-2", name="Top"
    )
    top = robot.add(plate, "top_plate")
    robot.mount(top["bottom"], rail["top"].shifted(x=inch(10)))
    fasten(robot, top["top"], [rail], points=[(-inch(2), 0), (inch(2), 0)], crush="sleeve")
    return robot


def test_the_card_says_where_the_part_goes_and_what_goes_in_each_hole(tmp_path: Path) -> None:
    rail, plate, *_ = part_packages(bolted(), tmp_path, pictures=False, settings="length=20in")
    card = words(rail.index)
    assert "Place left rail" in card
    assert "in orange: where it goes, seen from the front left" in card
    assert card.count("socket head screw, holds") == 2
    assert "F-2 Top" in card
    assert "Built with length=20in" in card
    assert "screw, holds" in words(rail.folder / "F-1-drawing.pdf")
    assert "screw, holds F-1" in words(plate.index)
    first = words(tmp_path / "READ-FIRST.pdf")
    assert "was made with: length=20in" in first
    assert "Built with length=20in" in words(tmp_path / "ASSEMBLY.pdf")
    # A part by itself still gets a card, which says less.
    assert "Place" not in words(part_package(small_tube(), tmp_path / "alone", pictures=False).index)


def test_the_plate_is_drilled_first_and_the_tube_through_it(tmp_path: Path) -> None:
    rail, plate, *_ = part_packages(bolted(), tmp_path, pictures=False)
    card = words(rail.index)
    assert "Drill through F-2 Top" in card
    assert "Lay it on the TOP FACE with its TOP FACE up. Pin it at A1 with its hole A1." in card
    assert "Turn it until its hole A2, for A2, is 12.000 in (304.80 mm) from START" in card
    assert "Is the part that bolts on already drilled?" not in card
    assert card.count("Drill A1 with #9") == 2  # from the top and from the bottom, and never A2
    other = words(plate.index)
    assert "Drill through" not in other
    assert "Then give it to whoever makes F-1 Rail" in other
    first = words(tmp_path / "READ-FIRST.pdf")
    assert "Needs first" in first
    assert first.index("F-1") < first.index("F-2 Top") < first.index("nothing")


def test_a_tapped_hole_is_marked_through_the_plate_and_not_drilled_through_it() -> None:
    block = RectTube(length=inch(4), part_id="F-3")
    tap = Hole(inch(0.159), thread="10-32")
    for x in (inch(1), inch(3)):
        block.drill("top", x, 0, tap, through="wall", reason="cover")
    use = PartUse(
        ("block",), (HoleUse("screw", 0.15),) * 2, (Through("through", "F-4 Lid", ((0, 1),), "mark"),)
    )
    plan = plan_work(block, [], load_profile(), use)
    step = next(s for s in plan.steps if s.title == "Mark the holes of F-4 Lid")
    assert "Mark the centers through them" in step.words
    assert "tap the hole that is here already, and put a screw through it" in step.words
    assert "and mark A2" in step.words


def test_a_part_is_pinned_in_a_hole_that_fits_the_pin(tmp_path: Path) -> None:
    """The shank of a #9 drill is 2.5 mm loose in the 19/64 in hole of a rivet nut."""
    robot = Assembly("mid rail")
    rail = robot.add(RectTube(length=inch(40), part_id="X-1", name="Rail"), "rail", at=Frame.identity())
    plate = Plate(
        thickness=inch(0.25), size=(inch(8), inch(1)), material="polycarbonate", part_id="X-2", name="Plate"
    )
    top = robot.add(plate, "plate")
    robot.mount(top["bottom"], rail["top"].shifted(x=inch(20)), gap=0.7)
    fasten(robot, top["top"], [rail], points=[(-inch(3), 0), (0, 0), (inch(3), 0)], into="rivet_nut")
    [use] = [u for (number, _), u in find_uses(Context(robot)).items() if number == "X-1"]
    plan = plan_work(rail.item, [], load_profile(), use)
    titles = [s.title for s in plan.steps]
    first, through, opened = (titles.index(t) for t in (
        "Mark and drill A1", "Drill through X-2 Plate", "Open A1 to size"
    ))  # fmt: skip
    assert first < through < opened
    assert "A1: drill #9 (0.196 in) for now, this wall only" in plan.steps[first].words
    assert "Pin it at A1" in plan.steps[through].words
    assert "Drill A1 to 19/64 in" in plan.steps[opened].words
    assert any(d.startswith("#9") for d in plan.drills)


def test_nothing_with_electronics_or_gears_lies_under_a_drill() -> None:
    panel = Assembly("panel")
    board = panel.add(
        Plate(thickness=inch(0.25), size=(320, 320), material="polycarbonate", part_id="X-3"), "board",
        at=Frame.identity(),
    )  # fmt: skip
    hub = panel.add(PDH(), "hub")
    mount_and_fasten(panel, hub["mount"], board["top"])
    [use] = find_uses(Context(panel)).values()
    [rule] = use.plan
    assert (rule.how, rule.then) == ("through", "pen")
    plan = plan_work(board.item, [], load_profile(), use)
    assert not any("Drill through" in s.title for s in plan.steps)
    [step] = [s for s in plan.steps if s.title == "Mark the holes of Power Distribution Hub with a pen"]
    assert "away from the drill press" in step.words
    assert step.words.index("Then put it away") < step.words.index("drill #9")
    assert keeps_drills_away(motor("rev.neo-v1-1"))
    assert not keeps_drills_away(RollerHub())


def test_a_part_can_have_lines_for_its_own_card(tmp_path: Path) -> None:
    @dataclass(eq=False, kw_only=True)
    class Drum(RectTube):
        words: str = "Turn it only after both hubs are in."

        def shop_notes(self) -> list[str]:
            return [self.words]

    first = part_package(Drum(length=200, part_id="X-4"), tmp_path, pictures=False)
    said = "What the designer says about this part - Turn it only after both hubs are in."
    assert said.replace(" - ", " ") in words(first.index)
    assert plan_work(RectTube(length=200), [], load_profile()).said == []


def test_the_first_page_has_the_current_limit_of_every_motor(tmp_path: Path) -> None:
    bench = bolted()
    bench.add(motor("rev.neo-v1-1", current_limit_a=25), "deploy", at=Frame.at(z=300))
    bench.add(motor("rev.neo-v1-1"), "spin", at=Frame.at(z=500))
    part_packages(bench, tmp_path, pictures=False)
    first = words(tmp_path / "READ-FIRST.pdf")
    assert "Set these current limits in the robot code" in first
    assert "deploy: 25 A" in first
    assert "spin: the design gives no limit. Ask a mentor before it runs" in first


def test_a_bought_plug_is_tried_and_never_marked_through(tmp_path: Path) -> None:
    brace = Assembly("brace")
    tube = brace.add(RectTube(length=inch(14), part_id="F-5"), "brace", at=Frame.identity())
    holes = tuple(HoleUse("screw", 0.15) for _ in range(2))
    for x in (inch(1), inch(3)):
        tube.item.drill("top", x, 0, NINE, through="wall", reason="plug")
    use = PartUse(("brace",), holes, (Through("try", "Endcap (REV-21-3613)", ((0, 1),)),))
    plan = plan_work(tube.item, [], load_profile(), use)
    titles = [s.title for s in plan.steps]
    assert "Is the part that bolts on already drilled?" not in titles
    [step] = [s for s in plan.steps if s.title == "Try Endcap"]
    assert titles.index("Take off the sharp edges") < titles.index("Try Endcap") < titles.index("Check it")
    assert "through each of A1, A2 into it" in step.words
    assert "Do not drill through its threads" in step.words
    # No guide was given, and marks made by hand are 0.80 mm off where the screws have 0.075 mm of room.
    [stop] = plan.stop
    assert "Do not make A1, A2 by hand marks alone. They must fit the threads of Endcap (REV-21-3613)" in stop
    assert "must be within 0.003 in (0.07 mm) of its place" in stop
    assert "only good to 0.031 in (0.80 mm)" in stop
    assert not any(t.startswith("Mark and drill") for t in titles)


def far_brace() -> Assembly:
    """Two plates with a tube between them, far from every edge."""
    robot = Assembly("far brace")
    sheet: dict[str, Any] = {"thickness": inch(0.25), "size": (535, 480), "material": "polycarbonate"}
    low = robot.add(Plate(**sheet, part_id="F-6", name="Low"), "low", at=Frame.at())
    high = robot.add(Plate(**sheet, part_id="F-7", name="High"), "high", at=Frame.at(z=250))
    brace(robot, low["top"].shifted(90, 60), high["bottom"])
    return robot


def test_the_holes_of_a_far_plug_are_drilled_with_a_guide_and_never_from_marks_alone(tmp_path: Path) -> None:
    """The card asked for 0.15 mm, and for marks made by hand that are 0.8 mm off."""
    packages = part_packages(far_brace(), tmp_path, pictures=False)
    low = next(p for p in packages if p.folder.name == "F-6")
    card = words(low.index)
    assert (low.folder / "F-6-top-line.stl").exists()
    order = [card.index(t) for t in (
        "Center punch A2 through it, and no other hole",
        "No guide that is pushed against LEFT EDGE and LOWER EDGE holds all these holes",
        "Drill A2 with #21, right through, at its center mark", "draw a straight line through the two marks",
        "with its LINE side towards", "Put the shank of a second #21 drill through its bushing A2",
        "lies on the line, or is equally far from it at both ends",
        "The clamps must reach 3.5 in from the edge",
        "take the drill out of A2 again: the drill chuck needs its room", "Drill A1, A3 with #21 as a pilot",
        "within 0.014 in (0.35 mm) of its place beside the others", "That does not count how well the guide",
        "A tube between two plates then leans", "to 7/32 in, through", "Try REV MAXTube Endcap",
    )]  # fmt: skip
    assert order == sorted(order)
    assert "No guide covers" not in card
    assert "Do not make this part yet" not in card
    assert "That can happen here" not in card  # 0.35 mm off, and there is 0.36 mm of room
    assert "before the plug goes into its tube" in card
    assert "push a fine pen from behind through the empty thread" in card
    assert "long straight ruler" in card


def test_a_card_says_before_the_first_cut_what_no_guide_can_hold(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(packages_module, "group_guides", lambda *a, **k: [])
    packages = part_packages(far_brace(), tmp_path, pictures=False)
    card = words(next(p for p in packages if p.folder.name == "F-6").index)
    assert card.index("Do not make A1 to A3 by hand marks alone") < card.index("Cut the blank")
    assert "Mark and drill" not in card


def small_motor(size: float) -> Assembly:
    """A NEO 550, with its M3 screws, in the middle of a square plate."""
    robot = Assembly("small motor")
    sheet: dict[str, Any] = {"thickness": inch(0.25), "material": "polycarbonate", "part_id": "M-1"}
    plate = robot.add(Plate(size=(size, size), **sheet), "plate", at=Frame.identity())
    drive = robot.add(motor("rev.neo-550", current_limit_a=20), "motor")
    robot.mount(drive["mount"], plate["bottom"])
    fasten(robot, drive["mount"], [plate])
    return robot


def test_a_neo_550_is_bolted_to_a_plate_with_a_guide(tmp_path: Path) -> None:
    """Its larger hole had no drill bushing, so the card said not to make the plate."""
    [package] = part_packages(small_motor(130), tmp_path, pictures=False)
    card = words(package.index)
    assert package.stop == ()
    assert "Drill A1 to A4 with #25, right through" in card
    assert "McMaster-Carr 8491A028" in card
    assert "Do not make this part yet" not in card
    assert "That can happen here" not in card


def test_the_lists_name_the_second_drill_that_is_a_pin_and_how_far_the_drill_press_must_reach() -> None:
    """The holes of a NEO 550 are drilled to size at once, so no pilot is there to name the second drill."""
    lists = {}
    for size in (130, 500):
        robot = small_motor(size)
        [(key, use)] = find_uses(Context(robot)).items()
        [part] = [m.as_cut() for p in robot.parts() if (m := made(p.part)) and part_key(m) == key]
        lists[size] = guides_and_plan(part, use)[1]
    assert "Put the shank of a second #25 drill" in " ".join(s.words for s in lists[500].steps)
    assert lists[500].drills == ["#25 (0.149 in), and a second one as a pin"]
    assert lists[130].drills == ["#25 (0.149 in)"]
    [press] = [t for t in lists[500].tools if t.startswith("drill press")]
    assert (
        press
        == "drill press that reaches 9.5 in from the edge of the plate, or a hand drill, held square to it"
    )
    assert "drill press" in lists[130].tools


def test_a_package_that_says_stop_says_so_to_whoever_asked_for_it(tmp_path: Path) -> None:
    [package] = part_packages(small_motor(900), tmp_path, pictures=False)
    [stop] = package.stop
    assert "No printed guide holds them: no guide that the printer can make goes from there to where" in stop
    card = words(package.index)
    assert (
        card.index("Do not make this part yet")
        < card.index("to where a common clamp")
        < card.index("Cut the")
    )
    assert json.loads((package.folder / "package.json").read_text())["stop"] == [stop]
    assert "Do not make these yet - M-1: its job card says why. Do not make A1 to A4 by" in words(
        tmp_path / "READ-FIRST.pdf"
    )
    [again] = part_packages(small_motor(900), tmp_path, pictures=False)
    assert (again.rebuilt, again.stop) == (False, (stop,))


def test_the_centers_are_marked_in_one_step_and_the_template_is_taped_on_once() -> None:
    """The card had the template printed again for each guide that starts from a hole."""
    p = Plate(thickness=inch(0.25), size=(900, 480), part_id="F-9", name="Long")
    for x in (-200, 200):
        for n in (-1, 0, 1):
            p.drill("top", x + 12.7 * n, 60, Hole(inch(7 / 32), for_fastener="10-32"))
    p.drill("top", 0, 0, Hole(inch(0.196)))
    use = PartUse(("p",), (HoleUse("screw", 0.73),) * 7, (Through("try", "Plug", ((0, 1, 2), (3, 4, 5))),))
    guides, _ = packages_module._plan_guides(p, use, load_profile())
    plan = plan_work(p, [(f"g{n}", g) for n, g in enumerate(guides)], load_profile(), use)
    assert plan.stop == []
    assert sum("Print the paper template" in s.words for s in plan.steps) == 1
    [mark] = [s for s in plan.steps if s.title == "Mark the centers"]
    assert "Center punch A2, A5, B1 through it, and no other hole" in mark.words
    [by_hand] = [s for s in plan.steps if s.title.startswith("Mark and drill")]
    assert "Their centers are marked already" in by_hand.words
    assert "Center punch" not in by_hand.words


def test_a_drill_that_was_a_pin_is_taken_out_before_the_chuck_comes_down() -> None:
    rail = RectTube(length=inch(40), part_id="F-10")
    for x in range(2, 40, 3):
        rail.drill("top", inch(x), 0, NINE)
    guides = drill_guides(rail)
    plan = plan_work(rail, [(f"g{n}", g) for n, g in enumerate(guides)], load_profile())
    pinned = [s.words for s in plan.steps if "over hole" in s.words]
    assert pinned
    for said in pinned:
        assert said.index("The guide is held now, so take the drill out of") < said.index("Drill A")
    assert any("the chuck must not touch a clamp or a guide" in line for line in plan.safety)


def test_a_maker_gives_a_hole_that_a_guide_cannot_promise() -> None:
    """A #7 hole leaves 0.14 mm round the screw, and a guide is good to 0.30. In 7/32 in there is 0.36."""
    rail = RectTube(length=inch(12), part_id="F-8")
    for x in (inch(1), inch(2)):
        rail.drill("top", x, 0, Hole(inch(0.201), for_fastener="10-32"), through="wall")
    use = PartUse(("rail",), (HoleUse("screw", 0.279),) * 2, (Through("try", "Swerve", ((0, 1),)),))
    [guide] = drill_guides(rail)
    plan = plan_work(rail, [("top-start", guide)], load_profile(), use)
    [step] = [s for s in plan.steps if s.title == "Try Swerve"]
    assert (
        "each of these holes may be only 0.005 in (0.14 mm) off, and ours may be 0.012 in (0.30" in step.words
    )
    assert "With a mentor, open them to 7/32 in. Then each may be 0.014 in (0.37 mm) off" in step.words
    assert plan.stop == []


def guides_and_plan(part: MadePart, use: PartUse) -> tuple[list[DrillGuide], WorkPlan]:
    """The guides that a package has for a part, and its job card."""
    guides, _ = packages_module._plan_guides(part, use, load_profile())
    return guides, plan_work(part, [(f"g{n}", g) for n, g in enumerate(guides)], load_profile(), use)


def used_in(design: str, part_id: str) -> tuple[MadePart, PartUse]:
    robot = load_design(design).assembly
    [(key, use)] = [(k, u) for k, u in find_uses(Context(robot)).items() if k[0] == part_id]
    return next(m.as_cut() for p in robot.parts() if (m := made(p.part)) and part_key(m) == key), use


def drilled_together(guides: list[DrillGuide], tags: list[str]) -> bool:
    return any(set(tags) <= set(s.tags) for g in guides for s in g.setups)


def test_a_gearbox_its_outer_plate_and_the_shaft_it_drives_come_from_one_guide() -> None:
    """A group far from the edges can be 1 mm off as a whole. What belongs to its shaft must be so too."""
    part, use = used_in("demo_intake", "DMC-003")
    guides, plan = guides_and_plan(part, use)
    rows = hole_table(part)
    [t] = [t for t in use.plan if t.how == "try" and any(name for name, _ in t.outer)]
    [(gearbox, (plate, posts))] = zip(t.groups, t.outer, strict=True)
    assert (len(gearbox), len(posts)) == (4, 3)
    assert plate == "DMC-015 roller drive outer plate"
    [loop] = [x for x in use.loops if not x.belt]
    assert loop.name == "roller drive chain"
    assert gearbox in loop.shafts  # one end of the chain is the gearbox's shaft
    everything = tags_of(part, rows, [*gearbox, *posts, *(i for s in loop.shafts for i in s)])
    assert drilled_together(guides, everything)
    [step] = [s for s in plan.steps if "Its shaft also runs in a bearing" in s.words]
    assert step.title.startswith("Try MAXPlanetary")
    assert (
        "a bearing in DMC-015 roller drive outer plate. When that is on, turn the shaft by hand" in step.words
    )
    assert "before you tighten any screw: it must turn freely. If it does not, loosen" in step.words


def test_posts_that_no_guide_can_hold_leave_the_gearbox_its_own() -> None:
    p = Plate(thickness=inch(0.25), size=(900, 480), material="polycarbonate", part_id="F-11", name="Long")
    for x, y in ((-20, 0), (20, 0), (0, 20), (0, -20), (330, 60), (330, -60)):
        p.drill("top", x, y, Hole(inch(7 / 32), for_fastener="10-32"))
    outer = (("Outer plate", (4, 5)),)
    use = PartUse(
        ("p",), (HoleUse("screw", 0.73),) * 6, (Through("try", "Gearbox", ((0, 1, 2, 3),), outer=outer),)
    )
    guides, plan = guides_and_plan(p, use)
    rows = hole_table(p)
    assert drilled_together(guides, tags_of(p, rows, (0, 1, 2, 3)))
    assert not drilled_together(guides, tags_of(p, rows, (0, 4)))
    [step] = [s for s in plan.steps if s.title == "Try Gearbox"]
    assert "Its shaft also runs in a bearing in Outer plate" in step.words


def axles(apart: float, loop: Loop, *, both: bool = True) -> tuple[list[DrillGuide], WorkPlan]:
    """A large plate with two bearings, far from its edges, and a belt or a chain between them."""
    p = Plate(thickness=inch(0.25), size=(1100, 480), material="polycarbonate", part_id="F-12", name="Side")
    for x in (-apart / 2, apart / 2):
        p.drill("top", x, 0, Hole(inch(1.125)))
    shafts = ((0,), (1,)) if both else ((0,),)
    return guides_and_plan(
        p, PartUse(("p",), (HoleUse("bearing", None),) * 2, loops=(replace(loop, shafts=shafts),))
    )


CHAIN = Loop(
    "long chain", False, 1.524, 0.457, "4 in to 5 in", cure="move them", cure_apart="put them in one plate"
)


@pytest.mark.parametrize(
    ("apart", "off"),
    [(100, "0.028 in (0.70 mm)"), (400, "0.063 in (1.60 mm)")],  # in one guide, and by hand
)
def test_a_chain_that_nothing_can_adjust_is_named_before_anything_is_cut(apart: float, off: str) -> None:
    guides, plan = axles(apart, CHAIN)
    assert drilled_together(guides, ["A1", "A2"]) == (apart == 100)
    [said] = plan.stop
    assert said.startswith("The chain 'long chain' may not fit. Its two shafts must be 4 in to 5 in apart.")
    assert f"Nothing can adjust it, and these holes can put them {off} off" in said
    assert said.endswith("The designer has to move them. See docs/guides/mechanisms.md.")
    assert any(what == "Shafts of the long chain, middle to middle" for what, _ in plan.checks)


def test_a_chain_that_these_holes_surely_fit_stops_nobody() -> None:
    """One guide holds two shafts within 0.70 mm, and by hand it is 1.60."""
    loose = replace(CHAIN, low=1.0, high=1.0)
    assert axles(100, loose)[1].stop == []
    assert axles(400, loose)[1].stop


def test_an_adjuster_that_does_not_reach_far_enough_stops_a_plate_as_well() -> None:
    little = replace(CHAIN, low=1.4, high=1.4, by="C-3 Printed cam")
    [said] = axles(400, little)[1].stop
    assert "Its C-3 Printed cam takes up no more, and these holes can put them 0.063 in (1.60 mm) off" in said
    guides, plan = axles(100, little)
    assert drilled_together(guides, ["A1", "A2"])
    assert plan.stop == []
    [(_, words)] = [c for c in plan.checks if c[0] == "Shafts of the long chain, middle to middle"]
    assert words.startswith("4 in to 5 in, measured when both are in: the C-3 Printed cam takes that up")
    assert axles(400, replace(little, low=1.7, high=1.7))[1].stop == []


def test_nobody_reads_a_negative_distance_when_the_drawing_itself_is_wrong() -> None:
    [said] = axles(100, replace(CHAIN, low=2.12, high=-0.14))[1].stop
    assert "Its two shafts are drawn 0.006 in (0.14 mm) too far apart. Show this" in said
    assert "The designer has to move one of them" in said
    [said] = axles(100, replace(CHAIN, low=-0.14, high=2.12))[1].stop
    assert "drawn 0.006 in (0.14 mm) too close together" in said


def test_a_card_says_that_nobody_knows_how_far_an_adjuster_moves() -> None:
    _, plan = axles(400, Loop("long chain", False))
    assert plan.stop == []
    [(_, words)] = [c for c in plan.checks if c[0] == "Shafts of the long chain"]
    assert "Nobody said how far" in words
    assert "not checked" in words


def test_the_room_of_a_gearbox_in_its_holes_is_named_where_the_chain_needs_it() -> None:
    """It can use up what the chain allows, and it is also a way to get the distance right."""
    for reach, told in ((1.0, True), (1.1, False)):
        _, plan = axles(100, replace(CHAIN, low=reach, high=reach, play=0.365))
        assert plan.stop == []
        said = dict(plan.checks)["Shafts of the long chain, middle to middle"]
        assert ("has 0.014 in (0.36 mm) of room in its holes: push it until the" in said) == told


def test_a_long_row_of_rollers_gets_a_guide_that_starts_from_the_hole_of_the_one_before() -> None:
    """Two guides that each start from a mark are 1.6 mm apart. On one hole, the next shaft is 0.70 mm off."""
    p = Plate(thickness=inch(0.25), size=(1100, 480), material="polycarbonate", part_id="F-13", name="Row")
    spots = [-150, -50, 50, 150]
    for x in spots:
        p.drill("top", x, 0, Hole(inch(1.125)))
    chain = replace(CHAIN, low=0.99, high=0.99)
    loops = tuple(replace(chain, name=f"chain {i}", shafts=((i,), (i + 1,))) for i in range(3))
    guides, plan = guides_and_plan(p, PartUse(("p",), (HoleUse("bearing", None),) * 4, loops=loops))
    assert not drilled_together(guides, ["A1", "A4"])
    assert plan.stop == []
    [step] = [s for s in plan.steps if "is there already, from another guide" in s.words]
    assert "It must still have the size of" in step.words
    assert "through the bushing marked PIN into hole" in step.words
    assert "at its center mark" not in step.words
    marked = next(s for s in plan.steps if s.title == "Mark the centers")
    pin = re.search(r"Hole (A\d) is there already", step.words)
    assert pin
    assert pin[1] not in marked.words
    drills = [tag for g in guides for s in g.setups for tag, _ in drilled_by(p.as_cut(), g, s)]
    assert len(drills) == len(set(drills))  # and no hole is drilled twice
    team = load_profile()
    for a, b in (("A1", "A2"), ("A2", "A3"), ("A3", "A4")):
        assert shafts_error(p, guides, [a], [b], team) < 0.71
    assert shafts_error(p, guides, ["A1"], ["A4"], team) > 1.6


def test_nobody_promises_the_length_of_a_belt_whose_other_shaft_sits_in_another_part() -> None:
    belt = Loop("belt one", True, 5, 5, "4 in to 5 in", cure="move them", cure_apart="put them in one plate")
    [said] = axles(100, belt, both=False)[1].stop
    assert said.startswith("The belt 'belt one' may not fit")
    assert "Nothing can adjust it, and one of its shafts sits in another part" in said
    assert "The designer has to put them in one plate. See docs/guides/mechanisms.md" in said
    assert axles(100, replace(belt, by="Idler"), both=False)[1].stop == []


def test_what_tightens_a_belt_or_a_chain_is_compared_with_the_holes() -> None:
    """The arm of this design has a cam, and its rollers have belts with idlers."""
    uses = find_uses(Context(load_design("demo_intake").assembly))
    by = {x.name: (x.by, x.low, x.high) for u in uses.values() for x in u.loops}
    assert by.keys() == {"roller drive chain", "deploy drive chain", "belt1", "belt2", "belt3"}
    assert by["roller drive chain"] == ("", pytest.approx(0.991), pytest.approx(0.991))
    cam, low, high = by["deploy drive chain"]
    assert "cam" in cam
    # Too close, the cam takes up 2.0 mm, and the chain may then still be 3.05 mm too long. Its way over the
    # cam goes up and down, so that is worth 2.0 mm of distance too. Too far apart is without the cam: the
    # sprockets are drawn 3.0 mm closer than exact, and a chain may be 0.46 mm too tight.
    assert (low, high) == (pytest.approx(4.02, abs=0.05), pytest.approx(3.46, abs=0.05))
    for name in ("belt1", "belt2", "belt3"):
        assert "Belt idler" in by[name][0]
        assert min(by[name][1:]) > 1.7


def test_a_chain_to_a_hood_is_measured_from_the_screws_of_its_journal() -> None:
    """The bearing on the same line holds the shooter's wheels. The hood turns on a journal round it."""
    part, use = used_in("demo_shooter", "DMJ-002")
    rows = hole_table(part)
    at = {r.tag: (r.hole.x, r.hole.y) for r in rows}  # the axis of the hood and of the wheels is the origin
    belt, chain = sorted(use.loops, key=lambda x: x.name, reverse=True)
    assert (belt.name, chain.name) == ("wheel drive belt", "hood drive chain")
    gearbox, journal = (tags_of(part, rows, s) for s in chain.shafts)
    assert [len(gearbox), len(journal)] == [4, 4]
    assert [math.hypot(*at[t]) for t in journal] == [pytest.approx(HoodJournal.SCREWS)] * 4
    assert [at[t] for t in tags_of(part, rows, belt.shafts[1])] == [(0, 0)]
    guides, plan = guides_and_plan(part, use)
    assert drilled_together(guides, [*gearbox, *journal])
    assert plan.stop == []
    [step] = [s for s in plan.steps if s.title == "Try Printed hood journal"]
    assert (
        "The shaft through its middle runs in a bearing of this plate. When both are in, turn" in step.words
    )


def test_a_printed_journal_and_the_bearing_in_its_middle_come_from_one_guide() -> None:
    """The shaft has 1 mm of room in the journal, and two marks can be 1.6 mm off."""
    part, use = used_in("demo_shooter", "DMJ-001")
    guides, _ = guides_and_plan(part, use)
    rows = hole_table(part)
    near = [r.tag for r in rows if math.hypot(r.hole.x, r.hole.y) < HoodJournal.SCREWS + 0.01]
    assert len(near) == 5
    assert drilled_together(guides, near)


@pytest.mark.slow
@pytest.mark.parametrize("name", [d.stem for d in sorted(DESIGNS.glob("*.py")) if d.stem != "__init__"])
def test_no_card_asks_for_holes_that_its_own_numbers_forbid(name: str) -> None:
    """Of 119 groups of screws into bought threads in these designs, not one could be drilled well enough."""
    team, robot = load_profile(), load_design(name).assembly
    uses, seen = find_uses(Context(robot, team=team)), set()
    for part in (m.as_cut() for p in robot.parts() if (m := made(p.part))):
        use = uses.get(part_key(part))
        if use is None or part_key(part) in seen or part.origin is Origin.PRINTED:
            continue
        seen.add(part_key(part))
        guides, _ = packages_module._plan_guides(part, use, team)
        plan = plan_work(part, [(f"g{n}", g) for n, g in enumerate(guides)], team, use)
        tries = " ".join(s.words for s in plan.steps if s.title.startswith("Try"))
        by_hand = " ".join(s.title + s.words for s in plan.steps if s.title.startswith("Mark and drill"))
        for room, tags, t, _ in must_fit(part, use):
            off = group_error(part, guides, tags, team)
            assert off <= room or (t.other in tries and "With a mentor, open them to 7/32 in" in tries)
            assert off <= 0.3651, (part, tags)  # what a #10 screw has in a 7/32 in hole
            assert not any(re.search(rf"\b{tag}\b", by_hand) for tag in tags), (part, tags)
        guided = [tag for g in guides for s in g.setups for tag, _ in drilled_by(part, g, s)]
        if part.stock().get("form") == "sheet":
            assert len(guided) == len(set(guided)), part  # no hole is drilled twice, in two guides
        assert plan.stop == [], part
        assert all(x.needs for x in use.loops), part


def test_a_roller_tube_says_that_its_hub_screws_need_holes(tmp_path: Path) -> None:
    unit = Assembly("one roller")
    tube = RollerTube(
        length=300, stock_id="wcp.aluminium-roller-tube", part_id="F-6",
        outside_diameter=inch(1.25), inside_diameter=inch(1.125),
    )  # fmt: skip
    near = unit.add(RollerHub(), "hub", at=Frame.identity())
    body = unit.add(tube, "tube", tags={"load"})
    unit.on_shaft(body["bore"], near["plug"])
    package = part_packages(unit, tmp_path, pictures=False)[0]
    card = words(package.index)
    assert "Mark and drill the holes for the hub screws" in card
    assert "two 10-32 x 3/8 in button head screws from its kit, through 13/64 in holes in the tube" in card
    assert "the finished part, without the holes for the hub screws" in card
    assert "No gloves at the drill press" in card
    assert "Not drawn here" in words(package.folder / "F-6-drawing.pdf")
    assert "chop saw, drill press" in words(tmp_path / "READ-FIRST.pdf")


def test_a_winch_drum_says_so_too_and_how_long_its_screws_may_be() -> None:
    plan = plan_winch(mass_kg=55, travel=500, seconds=3)
    [use] = [u for u in find_uses(Context(between_plates(plan)[0])).values() if u.marked]
    [marked] = use.marked
    assert "Hold each hub with two 10-32 x 1/4 in button head screws, through 13/64 in holes" in marked.words
    assert (
        "Do not use the 3/8 in screws from its kit: longer than 5/16 in, they reach the shaft" in marked.words
    )
    assert marked.words.count("3/8") == 1  # one length to use, and the other only to warn about


def test_a_part_that_is_only_an_estimate_gets_no_card(tmp_path: Path) -> None:
    bench = bolted()
    bench.add(StopPuck(part_id="P-9"), "puck", at=Frame.at(z=300))
    part_packages(bench, tmp_path, pictures=False)
    assert (tmp_path / "P-9" / "P-9.pdf").exists()
    puck = bench.find("puck").item
    puck.name = "Bumper board (ESTIMATE, DO NOT CUT)"
    assert {p.folder.name for p in part_packages(bench, tmp_path, pictures=False)} == {"F-1", "F-2"}
    assert not (tmp_path / "P-9").exists()  # the old card would still say how to cut it
    first = words(tmp_path / "READ-FIRST.pdf")
    assert (
        "Do not make these yet - P-9: Bumper board (ESTIMATE, DO NOT CUT). Its size is an estimate" in first
    )
    with pytest.raises(FabError, match="Settle the size in the design first"):
        part_package(puck, tmp_path, pictures=False)


def test_several_processes_write_the_same_files_as_one(tmp_path: Path) -> None:
    said: list[str] = []

    def files(folder: Path, workers: int) -> dict[str, bytes]:
        part_packages(bolted(), folder, pictures=False, workers=workers, told=said.append)
        return {str(p.relative_to(folder)): p.read_bytes() for p in folder.rglob("*") if p.is_file()}

    assert files(tmp_path / "one", 1) == files(tmp_path / "two", 2)
    assert said[:3] == ["ASSEMBLY.pdf", "1 of 2: F-1", "2 of 2: F-2"]
    assert sorted(said[3:]) == sorted(["ASSEMBLY.pdf", said[4], said[5]])


def test_a_picture_gives_the_same_bytes_wherever_its_file_lay(tmp_path: Path) -> None:
    """The PDF library writes the path of a picture into the file, and cards are made in a random folder."""
    out = []
    for name in ("one", "two"):
        (tmp_path / name).mkdir()
        picture = tmp_path / name / "part.png"
        Image.new("RGB", (40, 30), (250, 180, 80)).save(picture)
        sheet = Sheet(tmp_path / f"{name}.pdf", "card")
        sheet.image(picture, 20, 20, 60, 40)
        out.append(sheet.save().read_bytes())
    assert out[0] == out[1]


@dataclass(eq=False, kw_only=True)
class OnlyHere(RectTube):
    def __reduce__(self) -> Any:
        raise TypeError("cannot be sent to another process")


def test_a_part_that_no_other_process_can_read_is_made_here(tmp_path: Path) -> None:
    bench = Assembly("bench")
    bench.add(OnlyHere(length=100, part_id="Q-1"), "one", at=Frame.identity())
    bench.add(RectTube(length=120, part_id="Q-2"), "two", at=Frame.at(y=200))
    made = part_packages(bench, tmp_path, pictures=False, workers=2)
    assert [p.folder.name for p in made] == ["Q-1", "Q-2"]


def _lands(here: MadePart, x: Through, there: MadePart) -> list[tuple[float, str]]:
    """How far each hole of the other part is from its hole here, when it is laid on as the card says.

    Works from the hole tables alone, as a student does: the first and the last hole of a group place it.
    """
    theirs = {r.tag: r for r in hole_table(there)}
    out = []
    for group, seat in zip(x.groups, x.seats, strict=True):
        tags, flip = dict(seat.tags), -1 if "FACE down" in seat.side else 1
        assert seat.side
        assert set(group) <= set(tags), f"it is not said how {x.other} lies there"
        mine = {i: next(r for r in hole_table(here) if r.is_for(here, here.holes[i])) for i in group}
        a = {i: complex(mine[i].hole.x, mine[i].hole.y) for i in group}
        b = {i: complex(theirs[tags[i]].hole.x, flip * theirs[tags[i]].hole.y) for i in a}
        first = min(a, key=lambda i: mine[i].tag)
        far = max(a, key=lambda i: abs(a[i] - a[first]))
        turn = (a[far] - a[first]) / (b[far] - b[first])
        out += [(abs(a[first] + turn * (b[i] - b[first]) - a[i]), mine[i].tag) for i in a]
    return out


@pytest.mark.parametrize("name", ["demo_intake", "demo_structure", "demo_elevator", "demo_linkage"])
def test_a_part_laid_on_as_the_card_says_has_every_hole_where_it_belongs(name: str) -> None:
    """Flipped, a gearbox plate still met two holes, and the other two were drilled in the wrong place."""
    uses = find_uses(Context(load_design(name).assembly))
    parts = {}
    for p in load_design(name).assembly.parts():
        if isinstance(part := whole(p.part), MadePart) and part.origin is not Origin.PRINTED:
            parts[part_key(part)] = part
    called_so = {called(part): part for part in parts.values()}
    judged = 0
    for key, use in uses.items():
        for x in use.plan:
            if x.how == "through" and x.other in called_so:
                for off, tag in _lands(parts[key], x, called_so[x.other]):
                    assert off < 0.2, f"{key[0]} {tag}: {x.other} is {off:.1f} mm away"
                    judged += 1
    assert judged >= 3
