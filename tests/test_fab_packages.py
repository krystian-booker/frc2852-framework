"""Templates, drawings and part packages. Scale is measured in the finished PDF, not in the code."""

from __future__ import annotations

import base64
import json
import re
import zlib
from itertools import pairwise
from pathlib import Path
from typing import Any

import pytest

from frccad.core.assembly import Assembly
from frccad.core.frames import Frame
from frccad.core.interfaces import Hole
from frccad.fab import (
    FabError,
    drawing,
    drill_guides,
    hole_table,
    paper_template,
    part_package,
    part_packages,
)
from frccad.fab import packages as packages_module
from frccad.fab.packages import next_letter, on_short_stock
from frccad.fab.sheets import Sheet, spread, wrap
from frccad.fab.shop import bushing_choices
from frccad.fab.steps import plan_work
from frccad.parts.stock import HexShaft, Plate, RectTube, TappedEnd, TurnedEnd, cut_ends
from frccad.team.profile import load_profile
from frccad.units import inch

NINE = Hole(inch(0.196), for_fastener="10-32")
POINTS = 72  # PDF points in an inch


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


def words(path: Path) -> str:
    joined = " ".join(re.findall(r"\((.*?)(?<!\\)\) Tj", " ".join(pages(path))))
    return joined.replace("\\(", "(").replace("\\)", ")")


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


# Drawings ---------------------------------------------------------------------------------------------


def test_drawing_says_what_a_machinist_needs(tmp_path: Path) -> None:
    t = small_tube(end_cut=cut_ends("end", 30))
    text = words(drawing(t, tmp_path / "d.pdf", name="Test rail", revision="B"))
    for needed in ("T-1", "Test rail", "6061-T6", "1 x 2 x 0.125 in tube", "6.000 in (152.40 mm)",
                   "30 degrees", "long point is on the right", "drill #9 (0.196 in), this wall only",
                   "2.500 in (63.50 mm)",
                   "0.600 in (15.24 mm), right", "has not measured", "seen from START"):  # fmt: skip
        assert needed in text, needed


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
    assert plan.taps == ["1/4-20 tap, with cutting fluid"]
    assert any(d.startswith("#7") for d in plan.drills)


# Packages ---------------------------------------------------------------------------------------------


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
    assert corner == ["A1, A2, A3: each is 0.250 in (6.35 mm) from the corner of the tube"]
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
    from frccad.fab import drill_guides

    wrong = drill_guides(RectTube(length=inch(6), part_id="T-1", holes=[small_tube().holes[0]]))
    monkeypatch.setattr(packages_module, "drill_guides", lambda part, **_: wrong)
    with pytest.raises(FabError, match="fixture"):
        make(small_tube(), tmp_path)
    assert not list(tmp_path.rglob("*.stl"))


def test_part_without_a_possible_guide_still_gets_a_card(tmp_path: Path) -> None:
    disc = Plate(thickness=inch(0.25), outline=((0, 0), (40, -12), (60, 30), (15, 45)), part_id="P-1")
    disc.drill("top", 30, 15, NINE)
    package = make(disc, tmp_path)
    assert not [f for f in package.files if f.endswith(".stl")]
    assert any("paper template" in n for n in package.notes)
    assert "No guide covers A1" in words(package.index)


def test_one_crowded_hole_does_not_cost_the_part_its_guide(tmp_path: Path) -> None:
    t = small_tube()
    t.drill("top", inch(2.5) + 7, inch(0.1), NINE, through="wall")
    package = make(t, tmp_path)
    assert any(f.endswith(".stl") for f in package.files)
    assert any("too close for two bushings" in n for n in package.notes)
    assert "Mark and drill A3" in words(package.index)


def test_packages_of_an_assembly_count_the_parts(tmp_path: Path) -> None:
    bench = Assembly("frame")
    for i in range(3):
        bench.add(small_tube(), f"rail{i}", at=Frame.at(y=100 * i))
    bench.add(HexShaft(length=100, part_id="S-1"), "shaft", at=Frame.at(z=200))
    rails, shaft = part_packages(bench, tmp_path, pictures=False)
    assert json.loads((rails.folder / "package.json").read_text())["quantity"] == 3
    assert shaft.folder.name == "S-1"
    bench.add(HexShaft(length=120, part_id="S-1"), "other", at=Frame.at(z=300))
    with pytest.raises(FabError, match="S-1"):
        part_packages(bench, tmp_path, pictures=False)


def test_qr_code_holds_the_link(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    seen: list[str] = []
    original = Sheet.qr
    monkeypatch.setattr(Sheet, "qr", lambda self, data, *a: (seen.append(data), original(self, data, *a))[1])
    make(small_tube(), tmp_path / "a")
    make(small_tube(), tmp_path / "b", base_url="https://example.org/parts/")
    assert seen == ["T-1/T-1.pdf", "https://example.org/parts/T-1/T-1.pdf"]


def test_long_part_is_cut_short_for_its_picture() -> None:
    from frccad.fab import drill_guides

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
