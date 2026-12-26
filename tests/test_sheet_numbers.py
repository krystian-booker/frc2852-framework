"""The numbers on templates, drawings and job cards, read from the finished PDF as a student reads them.

A student cuts by these numbers and checks the part with them, so nobody in the shop finds a wrong one. Every
expected number here is worked out by hand from the sizes of the part, in inches.
"""

from __future__ import annotations

import math
import re
from collections.abc import Callable
from dataclasses import dataclass
from itertools import pairwise
from pathlib import Path

import pytest
from test_fab_packages import crosses, pages, pointers, words

from frccad.core.features import MadePart
from frccad.core.interfaces import Hole
from frccad.fab import drawing, paper_template, part_package
from frccad.fab.steps import plan_work
from frccad.parts.spacers import TurnedSpacer
from frccad.parts.stock import Groove, HexShaft, Plate, RectTube, TappedEnd, TurnedEnd
from frccad.team.profile import Accuracy, TeamProfile, load_profile
from frccad.units import inch

Point = tuple[float, float]
NUMBER = r"(-?[\d.]+)"
CLOSE = 1e-3  # in


# What is printed on a page ----------------------------------------------------------------------------


@dataclass(frozen=True)
class Line:
    """A straight line, in inches from the lower left corner of the paper."""

    width: float  # mm
    dashed: bool
    ends: tuple[Point, Point]

    @property
    def upright(self) -> bool:
        return self.ends[0][0] == self.ends[1][0]

    @property
    def place(self) -> float:
        """How far right an upright line is, and how high a level one."""
        return self.ends[0][0 if self.upright else 1]


def lines(page: str) -> list[Line]:
    n = NUMBER
    style = rf"{n} w\s+1 j\s+\S+ \S+ \S+ RG\s+\[(.*?)\] 0 d\s+"
    out = []
    for width, dash, *spots in re.findall(rf"{style}n {n} {n} m {n} {n} l\s+S", page):
        ax, ay, bx, by = (float(s) / 72 for s in spots)
        out.append(Line(float(width) / 72 * 25.4, bool(dash), ((ax, ay), (bx, by))))
    return out


def circles(page: str) -> list[tuple[Point, float]]:
    """The middle and the diameter of every circle."""
    out = []
    for x, y, curves in re.findall(rf"n\s+{NUMBER} {NUMBER} m\s+((?:[-\d. ]+ c\s+){{4}})S", page):
        ends = [c.split()[-2:] for c in curves.split("c") if c.strip()]  # a quarter further each time
        xs, ys = zip(*((float(a) / 72, float(b) / 72) for a, b in [(x, y), *ends]), strict=True)
        assert max(xs) - min(xs) == pytest.approx(max(ys) - min(ys), abs=CLOSE)
        out.append((((max(xs) + min(xs)) / 2, (max(ys) + min(ys)) / 2), max(xs) - min(xs)))
    return out


def texts(page: str) -> list[tuple[str, Point]]:
    """Every line of text with the place it was written at."""
    place = rf"q\s+\S+ \S+ \S+ \S+ {NUMBER} {NUMBER} cm\s+\S+ \S+ \S+ rg\s+"
    found = re.findall(place + r"BT .*? ET\s+BT .*? Tm \((.*?)(?<!\\)\) Tj", page)
    return [(text, (float(x) / 72, float(y) / 72)) for x, y, text in found]


# Paper templates --------------------------------------------------------------------------------------


def strips(path: Path) -> list[str]:
    """What is drawn of each piece of the part, over all pages. Several low pieces share a page."""
    return [piece for page in pages(path) for piece in page.split("re W* n")[1:]]


def from_the_lines(strip: str, at: Point) -> Point:
    """How far a point is to the right of the upright line, and above the level one.

    These are the two lines that go on the metal. A heavy one lies outside the part, so its inner side is the
    edge of the metal. A dashed one goes on a mark that was made with a tape measure.
    """
    used = [line for line in lines(strip) if line.dashed or line.width == pytest.approx(0.8, abs=0.01)]
    (upright,), (level,) = ([v for v in used if v.upright is way] for way in (True, False))
    out = []
    for line, value in zip((upright, level), at, strict=True):
        away = value - line.place
        out.append(away if line.dashed else away - math.copysign(line.width / 2 / 25.4, away))
    return out[0], out[1]


def holes_on(strip: str) -> dict[str, tuple[float, float, float]]:
    """Each hole by the name beside it: how far from the two lines its cross is, and how large its circle."""
    middles, round_things = crosses(strip), circles(strip)
    out = {}
    for name, place in texts(strip):
        if re.fullmatch(r"[A-Z]\d+", name):
            cross = min(middles, key=lambda c: math.dist(c, place))
            (size,) = [d for middle, d in round_things if math.dist(middle, cross) < CLOSE]
            assert name not in out
            out[name] = (*from_the_lines(strip, cross), size)
    assert len(out) == len(middles)
    return out


def nine(depth: float | None = None) -> Hole:
    return Hole(inch(0.196), depth=depth)


def tube() -> RectTube:
    """1 in wide and 2 in high, with a hole in the top and a larger one in the left face."""
    t = RectTube(length=inch(9), part_id="TUBE")
    t.drill("top", inch(1.25), inch(0.2), nine(), through="wall")
    t.drill("left", inch(7), inch(-0.4), Hole(inch(0.5)), through="wall")
    return t


def long_tube() -> RectTube:
    t = RectTube(length=inch(40), part_id="LONG")
    for x, y in ((2, 0), (9, 0.2), (12.5, -0.3), (20, 0), (30, 0.1)):
        t.drill("top", inch(x), inch(y), nine(), through="wall")
    return t


def plate(
    outline: tuple[Point, ...], *holes: Point, face: str = "top", window: tuple[Point, ...] = ()
) -> Plate:
    """Its holes are given as they are seen from the top. Those in the bottom face are not drilled through."""

    def mm(points: tuple[Point, ...]) -> tuple[Point, ...]:
        return tuple((inch(x), inch(y)) for x, y in points)

    p = Plate(
        thickness=inch(0.25), outline=mm(outline), cutouts=(mm(window),) if window else (), part_id="PLATE"
    )
    for x, y in holes:
        p.drill(face, inch(x), inch(y if face == "top" else -y), nine(None if face == "top" else 3.0))
    return p


GUSSET = ((0, 0), (5, 0), (5, 1.5), (2, 4), (0, 4))
WINDOW = ((1, 1.5), (2, 1.5), (2, 2.5), (1, 2.5))
LOW_RIGHT = ((0, 0), (6, 0), (6, 4))  # the only square corner is the lower right one
HIGH_RIGHT = ((6, 0), (6, 4), (0, 4))
SQUARE = ((0, 0), (8, 0), (8, 8), (0, 8))
LONG_RIGHT = ((0, 0), (14, 0), (14, 4))


# The part, the face, and which strip of its template. Then what is written beside the two lines, and for each
# hole how far it is to the right of the upright line and above the level one, and its diameter.
TEMPLATES = [
    pytest.param(  # 0.5 in from the middle to the right side, and 0.2 in on
        tube, "top", 0, ("START", "RIGHT SIDE: line this edge up"), {"A1": (1.25, 0.7, 0.196)},
        id="top of a tube",
    ),
    pytest.param(  # with START at the left the bottom of the tube is up, 1 + 0.4 in from the hole
        tube, "left", 0, ("START", "BOTTOM SIDE: line this edge up"), {"B1": (7, -1.4, 0.5)},
        id="left side of a tube",
    ),
    pytest.param(
        lambda: plate(LOW_RIGHT, (4.5, 1.25)), "top", 0, ("RIGHT EDGE", "LOWER EDGE: line this edge up"),
        {"A1": (-1.5, 1.25, 0.196)}, id="plate with its corner at the lower right",
    ),
    pytest.param(  # turned over about its long edge, so the lower edge is up
        lambda: plate(LOW_RIGHT, (4.5, 1.25), face="bottom"), "bottom", 0,
        ("RIGHT EDGE", "LOWER EDGE: line this edge up"), {"A1": (-1.5, -1.25, 0.196)},
        id="the same from below",
    ),
    pytest.param(
        lambda: plate(HIGH_RIGHT, (5.25, 2.5)), "top", 0, ("RIGHT EDGE", "UPPER EDGE: line this edge up"),
        {"A1": (-0.75, -1.5, 0.196)}, id="plate with its corner at the upper right",
    ),
    pytest.param(
        lambda: plate(GUSSET, (0.5, 0.5), (4, 0.75), window=WINDOW), "top", 0,
        ("LEFT EDGE", "LOWER EDGE: line this edge up"),
        {"A1": (0.5, 0.5, 0.196), "A2": (4, 0.75, 0.196)}, id="shaped plate",
    ),
    pytest.param(  # 9 - 8.625 = 0.375 and 12.5 - 8.625 = 3.875
        long_tube, "top", 1, ("8.625 in from START", "RIGHT SIDE: line this edge up"),
        {"A2": (0.375, 0.7, 0.196), "A3": (3.875, 0.2, 0.196)}, id="second strip of a tube",
    ),
    pytest.param(  # two strips of 9 in further. Three fit on a page, so this one is on the second
        long_tube, "top", 3, ("26.625 in from START", "RIGHT SIDE: line this edge up"),
        {"A5": (3.375, 0.6, 0.196)}, id="second page of a tube",
    ),
    pytest.param(  # 3.5 in from the left is 10.5 in from the right
        lambda: plate(LONG_RIGHT, (3.5, 0.4), (13, 1)), "top", 1,
        ("9.000 in from RIGHT EDGE", "LOWER EDGE: line this edge up"), {"A1": (-1.5, 0.4, 0.196)},
        id="second page of a plate from the right",
    ),
    pytest.param(  # 7 - 5.5 = 1.5
        lambda: plate(SQUARE, (1, 1), (1, 7)), "top", 1, ("LEFT EDGE", "5.500 in from LOWER EDGE"),
        {"A2": (1, 1.5, 0.196)}, id="second page of a plate upwards",
    ),
]  # fmt: skip


@pytest.mark.parametrize(("part", "face", "number", "beside", "expected"), TEMPLATES)
def test_every_hole_on_a_template_is_where_its_two_lines_say(
    tmp_path: Path, part: Callable[[], MadePart], face: str, number: int, beside: tuple[str, str],
    expected: dict[str, tuple[float, float, float]],
) -> None:  # fmt: skip
    strip = strips(paper_template(part(), tmp_path / "t.pdf", faces=[face]))[number]
    assert set(beside) <= {text for text, _ in texts(strip)}
    found = holes_on(strip)
    assert set(found) == set(expected)
    for name, numbers in expected.items():
        assert found[name] == pytest.approx(numbers, abs=CLOSE), name


def test_the_holes_of_the_tube_are_in_the_metal_where_the_template_test_says() -> None:
    from build123d import Vertex

    # From START, up from the middle of the left side, and up from the middle of the bottom.
    metal = tube().shape().solids()[0]
    assert not metal.is_inside(Vertex(*map(inch, (1.25, -0.5 + 0.7, 1 - 0.05))).center())
    assert not metal.is_inside(Vertex(*map(inch, (7, 0.5 - 0.05, -1 + 1.4))).center())


OUTLINES = [
    (tube(), "top", ((0, 0), (9, 0), (9, 1), (0, 1))),
    (plate(GUSSET, (0.5, 0.5), window=WINDOW), "top", (*GUSSET, *WINDOW)),
    (plate(LOW_RIGHT, (4.5, 1.25)), "top", ((-6, 0), (0, 0), (0, 4))),
    (plate(LOW_RIGHT, (4.5, 1.25), face="bottom"), "bottom", ((-6, 0), (0, 0), (0, -4))),
    (plate(HIGH_RIGHT, (5.25, 2.5)), "top", ((0, -4), (0, 0), (-6, 0))),
]


@pytest.mark.parametrize(("part", "face", "corners"), OUTLINES)
def test_the_outline_on_a_template_starts_at_the_same_lines_as_its_holes(
    tmp_path: Path, part: MadePart, face: str, corners: tuple[Point, ...]
) -> None:
    """A plate is cut by this outline after its holes are drilled."""
    (strip,) = strips(paper_template(part, tmp_path / "t.pdf", faces=[face]))
    drawn = [v for v in lines(strip) if v.width == pytest.approx(0.18, abs=0.005) and not v.dashed]
    ends = {tuple(round(v, 2) + 0.0 for v in from_the_lines(strip, end)) for v in drawn for end in v.ends}
    assert ends == set(corners)


# Drawings ---------------------------------------------------------------------------------------------


# A plate, what its drawing measures from, which way the part lies from there, and the corners by name: how
# far each is from the end and from the edge.
CORNERS = [
    (
        plate(GUSSET, (0.5, 0.5), window=WINDOW), "top", ("left edge", "lower edge"), (1, 1),
        {"c1": (0, 0), "c2": (5, 0), "c3": (5, 1.5), "c4": (2, 4), "c5": (0, 4),
         "w1-1": (1, 1.5), "w1-2": (2, 1.5), "w1-3": (2, 2.5), "w1-4": (1, 2.5)},
    ),
    (
        plate(LOW_RIGHT, (4.5, 1.25)), "top", ("right edge", "lower edge"), (-1, 1),
        {"c1": (6, 0), "c2": (0, 0), "c3": (0, 4)},
    ),
    (
        plate(LOW_RIGHT, (4.5, 1.25), face="bottom"), "bottom", ("right edge", "lower edge"), (-1, -1),
        {"c1": (6, 0), "c2": (0, 0), "c3": (0, 4)},
    ),
    (
        plate(HIGH_RIGHT, (5.25, 2.5)), "top", ("right edge", "upper edge"), (-1, -1),
        {"c1": (0, 4), "c2": (0, 0), "c3": (6, 0)},
    ),
]  # fmt: skip


@pytest.mark.parametrize(("part", "face", "edges", "way", "corners"), CORNERS)
def test_a_corner_has_one_name_in_the_picture_and_in_the_table(
    tmp_path: Path, part: Plate, face: str, edges: tuple[str, str], way: tuple[int, int],
    corners: dict[str, Point],
) -> None:  # fmt: skip
    path = drawing(part, tmp_path / "d.pdf")
    page, text = pages(path)[0], words(path)
    assert f"{face.upper()} FACE" in text
    assert f"Corner From {edges[0]} From {edges[1]}" in text
    along, across = pointers(page)
    long = max(x for x, _ in corners.values())
    scale = abs(along[f"{long:.3f}"] - along["0"]) / long
    places = {
        name: (along["0"] + way[0] * scale * x, across["0"] + way[1] * scale * y)
        for name, (x, y) in corners.items()
    }
    named = {name: at for name, at in texts(page) if re.fullmatch(r"c\d+|w\d+-\d+", name)}
    assert set(named) == set(corners)
    for name, at in named.items():
        assert min(places, key=lambda n: math.dist(places[n], at)) == name
        says(text, f"{name} # #", *corners[name])


# A part, the end that its drawing measures from, how long the part is, and which way it lies from there.
MEASURED_FROM = [
    (tube(), "START", 9, (1, 1)),
    (plate(GUSSET, (0.5, 0.5)), "LEFT EDGE", 5, (1, 1)),
    (plate(LOW_RIGHT, (4.5, 1.25)), "RIGHT EDGE", 6, (-1, 1)),
    (plate(LOW_RIGHT, (4.5, 1.25), face="bottom"), "RIGHT EDGE", 6, (-1, -1)),
    (plate(HIGH_RIGHT, (5.25, 2.5)), "RIGHT EDGE", 6, (-1, -1)),
]


@pytest.mark.parametrize(("part", "end", "long", "way"), MEASURED_FROM)
def test_the_heavy_lines_on_a_drawing_are_on_the_edges_to_measure_from(
    tmp_path: Path, part: MadePart, end: str, long: float, way: tuple[int, int]
) -> None:
    # The second view of the tube is under the first, so only what stands before it counts.
    page = pages(drawing(part, tmp_path / "d.pdf"))[0].partition("(LEFT FACE)")[0]
    along, across = pointers(page)
    zero, far = along["0"], along[f"{long:.3f}"]
    assert (far > zero) == (way[0] > 0)
    heavy = [v for v in lines(page) if v.width == pytest.approx(0.7, abs=0.005)]
    (upright,), (level,) = ([v for v in heavy if v.upright is w] for w in (True, False))
    half = 0.35 / 25.4  # of the thickness of the line
    assert upright.place == pytest.approx(zero, abs=half)
    assert level.place == pytest.approx(across["0"], abs=half)
    # The upright line goes from the lower edge to the upper one, and the level one starts at the same corner.
    corner, other = sorted((y for _, y in upright.ends), reverse=way[1] < 0)
    assert corner == pytest.approx(across["0"], abs=half)
    assert (other - corner) * way[1] > 0
    first, last = sorted((x for x, _ in level.ends), reverse=way[0] < 0)
    assert first == pytest.approx(zero, abs=half)
    assert (last - first) * way[0] > 0
    (name,) = [at for text, at in texts(page) if text == end]
    assert abs(name[0] - zero) < 0.3 < abs(name[0] - far)


# Words of the job card and the drawing ----------------------------------------------------------------

SIZE = rf"{NUMBER} in \({NUMBER} mm\)"
OWN = {Accuracy.SAW: 1.0, Accuracy.GUIDE: 0.25, Accuracy.HAND: 0.9, Accuracy.LATHE: 0.05}  # mm, four numbers


def says(text: str, label: str, *sizes: float) -> None:
    """The text has the label once, and each # in it is that size in inches, with the same in mm."""
    (found,) = re.findall(label.replace("#", SIZE), text)
    numbers = [float(v) for v in found]
    assert numbers[::2] == pytest.approx(sizes, abs=6e-4), label
    assert numbers[1::2] == pytest.approx([25.4 * v for v in sizes], abs=6e-3), label


def between(text: str, first: str, last: str) -> str:
    return text[text.index(first) : text.index(last, text.index(first))]


def own_team() -> TeamProfile:
    team = load_profile()
    own = {k: team.accuracy[k].model_copy(update={"value": v}) for k, v in OWN.items()}
    return team.model_copy(update={"accuracy": own})


@dataclass(frozen=True)
class Papers:
    """The job card in its three parts, and the drawing."""

    front: str
    steps: str
    checklist: str
    drawing: str


def papers(part: MadePart, folder: Path) -> Papers:
    package = part_package(part, folder, pictures=False, team=own_team())
    front, _, rest = words(package.index).partition("What to do")
    steps, _, checklist = rest.partition("Check the finished part")
    return Papers(front, steps, checklist, words(package.folder / f"{part.part_id}-drawing.pdf"))


@pytest.fixture(scope="module")
def shaft(tmp_path_factory: pytest.TempPathFactory) -> Papers:
    """8 in long. No two of its sizes are alike, so that none can stand in for another."""
    part = HexShaft(
        length=inch(8), part_id="SHAFT", start_turn=TurnedEnd(inch(0.4), inch(0.5)),
        end_turn=TurnedEnd(inch(0.35), inch(0.75)), end_tap=TappedEnd("10-32", inch(0.159), inch(0.6)),
        grooves=(Groove(inch(3), inch(0.039), inch(0.468)),),
    )  # fmt: skip
    return papers(part, tmp_path_factory.mktemp("shaft"))


@pytest.fixture(scope="module")
def turned_spacer(tmp_path_factory: pytest.TempPathFactory) -> Papers:
    part = TurnedSpacer(length=inch(0.83), bore=inch(0.196), outside_diameter=inch(0.45), part_id="SPACER")
    return papers(part, tmp_path_factory.mktemp("spacer"))


@pytest.mark.parametrize("where", ["front", "steps", "drawing"])
def test_the_lathe_sizes_of_a_shaft_are_the_same_wherever_they_are_said(shaft: Papers, where: str) -> None:
    text = getattr(shaft, where)
    heads = {
        "front": ["Turn start", "Turn end", "Tap end", "Groove", "Time about"],
        "steps": [f"Lathe: {v}" for v in ("turn start", "turn end", "tap end", "groove")] + ["Take off"],
        "drawing": ["Turn start", "Turn end", "Tap end", "Groove", "This shop holds"],
    }[where]
    start, end, tap, groove = (between(text, a, b) for a, b in pairwise(heads))
    says(start, "# diameter", 0.4)
    says(start, "# long", 0.5)
    says(end, "# diameter", 0.35)
    says(end, "# long", 0.75)
    assert "drill #21 (0.159 in)" in tap
    assert "tap 10-32" in tap
    says(tap, "# deep", 0.6)
    says(groove, "# diameter", 0.468)
    says(groove, "# wide", 0.039)
    says(groove, "near edge # from START", 3)


def test_the_length_of_a_shaft_leaves_a_sixteenth_for_the_lathe(shaft: Papers) -> None:
    for text in (shaft.front, shaft.drawing):
        says(text, "Saw to #", 8.0625)
        says(text, "Finished #", 8)
    says(between(shaft.steps, "Cut it square", "Mark the ends"), "# long", 8.0625)
    says(shaft.steps, "takes it down to #", 8)
    says(shaft.steps, "final length of #", 8)


def test_the_ends_of_a_shaft_are_named_by_the_sizes_they_will_have(shaft: Papers) -> None:
    mark = between(shaft.steps, "Mark the ends", "Lathe:")
    assert re.findall(r"(START|END) on the end that will be turned to ([\d.]+) in for ([\d.]+) in", mark) == [
        ("START", "0.400", "0.500"), ("END", "0.350", "0.750"),
    ]  # fmt: skip


def test_the_checklist_of_a_shaft_has_its_sizes_and_the_right_accuracies(shaft: Papers) -> None:
    saw, lathe = OWN[Accuracy.SAW] / 25.4, OWN[Accuracy.LATHE] / 25.4
    says(shaft.checklist, "Overall length #, within #", 8, saw)
    says(shaft.checklist, "Turned START diameter #, within #", 0.4, lathe)
    says(shaft.checklist, "Turned END diameter #, within #", 0.35, lathe)
    groove = between(shaft.checklist, "Ring groove", "threads")
    says(groove, "# diameter", 0.468)
    says(groove, "# wide", 0.039)
    says(groove, "near edge # from START", 3)


def test_a_turned_spacer_has_its_sizes_and_the_accuracy_of_the_lathe(turned_spacer: Papers) -> None:
    """The lathe faces both its ends, so the saw does not decide how long it is."""
    lathe = OWN[Accuracy.LATHE] / 25.4
    for text in (turned_spacer.front, turned_spacer.drawing):
        says(text, "Outside #", 0.45)
        says(text, "Saw to #", 0.8925)
        says(text, "Length #", 0.83)
        assert "Hole #9 (0.196 in)" in text
    says(turned_spacer.steps, "a piece # long", 0.8925)
    says(turned_spacer.steps, "Turn the bar to #", 0.45)
    says(turned_spacer.steps, "to a length of #", 0.83)
    assert "drill #9 (0.196 in)" in turned_spacer.steps
    says(turned_spacer.checklist, "Overall length #, within #", 0.83, lathe)
    says(turned_spacer.checklist, "Outside diameter #", 0.45)
    says(turned_spacer.checklist, "Hole #", 0.196)
    holds = between(turned_spacer.drawing, "This shop holds", "Not confirmed")
    says(holds, "within #", lathe)
    assert "cut length" not in holds


def test_a_tube_and_a_plate_are_cut_to_the_sizes_they_have(tmp_path: Path) -> None:
    rail = papers(RectTube(length=inch(6), part_id="T-1"), tmp_path)
    panel = papers(plate(((0, 0), (5, 0), (5, 3), (0, 3))), tmp_path)
    for text in (rail.front, rail.drawing):
        says(text, "Cut length #", 6)
    says(rail.steps, "cut it square, # long", 6)
    for text in (panel.front, panel.drawing):
        says(text, "Blank size # x #", 5, 3)
    says(panel.steps, "Cut a blank # x #", 5, 3)


def test_each_accuracy_on_the_card_belongs_to_its_own_way_of_working(tmp_path: Path) -> None:
    saw, guide, hand = (OWN[k] / 25.4 for k in (Accuracy.SAW, Accuracy.GUIDE, Accuracy.HAND))
    t = RectTube(length=inch(6), part_id="T-1")
    t.drill("top", inch(1), 0, nine(), through="wall")
    card = papers(t, tmp_path)
    says(card.checklist, "Overall length #, within #", 6, saw)
    says(between(card.steps, "Drill with guide", "Take off"), "within # of its place", guide)
    (by_hand,) = [s.words for s in plan_work(t, [], own_team()).steps if s.title.startswith("Mark and drill")]
    says(by_hand, "within # of its place", hand)
    blank = papers(plate(((0, 0), (5, 0), (5, 3), (0, 3)), (1, 1)), tmp_path)
    says(blank.checklist, "Overall length #, within #", 5, saw)
    says(blank.checklist, "Width #, within #", 3, saw)
