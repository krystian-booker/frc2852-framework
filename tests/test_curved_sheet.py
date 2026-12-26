"""A sheet that its screws hold in a curve: the flat plate for the shop, against hand sums and the solid."""

from __future__ import annotations

import math
from itertools import pairwise
from pathlib import Path
from typing import Any, cast

import pytest
from test_fab_packages import words

from frccad.checks.context import Context
from frccad.checks.findings import run_checks
from frccad.core.assembly import Assembly
from frccad.core.features import made
from frccad.core.frames import Frame
from frccad.core.interfaces import Hole
from frccad.core.part import Mirrored
from frccad.design import load_design
from frccad.export.bom import cut_list
from frccad.export.dxf import flat_profile
from frccad.fab import check_guides, drill_guides, hole_table, part_package
from frccad.parts.curved_sheet import Bend, CurvedSheet, FlatSheet, TooTightError, tightest_curve
from frccad.parts.stock import Plate
from frccad.units import inch
from frccad.values import MissingDataError

NINE = Hole(inch(0.196), for_fastener="10-32")


def bent(**extra: Any) -> CurvedSheet:
    """40 mm straight, a quarter turn of 200 mm radius, and 60 mm straight, 1.5 mm thick."""
    settings: dict[str, Any] = {
        "stretches": (40, Bend(200, 90), 60), "rows": (14, 40 + 157.66869, 320), "width": 120,
        "thickness": 1.5, "part_id": "CS-1", "name": "Quarter turn",
    }  # fmt: skip
    return CurvedSheet(**settings | extra)


# By hand ----------------------------------------------------------------------------------------------------


def test_the_flat_length_is_measured_at_the_middle_of_the_thickness() -> None:
    """A quarter of a circle of 200.75 mm is 315.3374 mm: pi / 2 x (200 + 1.5 / 2). With 200 it is 1.18 less,
    and with 201.5, the outside, 1.18 more."""
    flat = bent().as_cut()
    assert flat.outline[2] == pytest.approx((40 + 315.3374 + 60, 60), abs=1e-3)
    assert flat.thickness == 1.5
    assert type(flat) is FlatSheet
    assert flat.stock() == bent().stock()


def test_holes_are_measured_along_the_flat_sheet() -> None:
    """On paper: the middle of the bend is 40 + 315.3374 / 2 = 197.6687 mm from the start."""
    sheet = bent()
    sheet.drill("hollow2", 5, 45, NINE)
    sheet.drill("back2", 5, 45, NINE)
    sheet.drill("back1", 0, -45, NINE)
    from_start = {(r.from_end, r.from_edge) for r in hole_table(sheet)}
    # The width runs up on the hollow face and down on the back, so y=45 is 15 mm from the edge on one of them
    # and 105 mm on the other, when both are looked at from the hollow side.
    wanted = {(202.6687, 105.0), (202.6687, 15.0), (14.0, 105.0)}
    assert {(round(a, 3), round(b, 3)) for a, b in from_start} == {
        (round(a, 3), round(b, 3)) for a, b in wanted
    }


def test_the_hollow_side_is_the_one_nearer_to_the_middle_of_the_circle() -> None:
    """In this frame the bend turns to the left while it runs along +Y, so its middle is on the -X side."""
    sheet = CurvedSheet(stretches=(Bend(200, 60),), rows=(105.1,), width=100, thickness=1.5, flat=5)
    solid = sheet.shape()
    middle = (-200.0, 0.0, 0.0)
    assert math.dist(sheet.faces()["hollow1"].origin, middle) == pytest.approx(200, abs=0.01)
    assert math.dist(sheet.faces()["back1"].origin, middle) == pytest.approx(201.5, abs=0.01)
    assert sheet.faces()["hollow1"].z_axis[0] == pytest.approx(-1)
    # And the same thing on the metal: it is there from 200 to 201.5 mm, and nowhere else.
    for radius, there in ((199.9, False), (200.1, True), (201.4, True), (201.6, False)):
        spot = (-200 + radius * math.cos(0.3), radius * math.sin(0.3), 0)
        assert solid.is_inside(spot) is there, radius


# By unrolling the solid -------------------------------------------------------------------------------------


class Unrolled:
    """Both sides of a solid sheet, followed from its start along the edges of one cross-section."""

    def __init__(self, sheet: CurvedSheet) -> None:
        from build123d import Plane, section

        half, solid = sheet.width / 2, cast(Any, sheet.shape())
        (cut,) = section(solid, Plane.XY.offset(half - 1)).faces()  # beside every hole
        edges = list(cut.outer_wire().order_edges())
        ends = [i for i, e in enumerate(edges) if abs(e.length - sheet.thickness) < 1e-6]
        assert len(ends) == 2
        first, second = edges[ends[0] + 1 : ends[1]], edges[ends[1] + 1 :] + edges[: ends[0]]
        start = sheet.at(0).origin
        self.sides = [self._from_start(chain, start, sheet.thickness) for chain in (first, second)]
        self.sides.sort(key=lambda side: math.dist(side[0], (start[0], start[1], 0)))

    @staticmethod
    def _from_start(chain: list[Any], start: tuple[float, float, float], thick: float) -> list[Any]:
        def point(e: Any, t: float) -> tuple[float, float, float]:
            p = e.position_at(t)
            return p.X, p.Y, 0.0

        here = (start[0], start[1], 0.0)
        ends = [point(chain[0], t) for t in (0, 1)] + [point(chain[-1], t) for t in (0, 1)]
        nearest = min(ends, key=lambda p: math.dist(p, here))
        assert math.dist(nearest, here) < thick + 1e-6
        if nearest in ends[2:]:
            chain = chain[::-1]
        out, at = [], nearest
        for e in chain:
            forward = math.dist(point(e, 0), at) < 1e-6
            assert forward or math.dist(point(e, 1), at) < 1e-6
            steps = [point(e, i / 400 if forward else 1 - i / 400) for i in range(401)]
            out += steps if not out else steps[1:]
            at = steps[-1]
        return out

    def lengths(self) -> list[float]:
        return [sum(math.dist(a, b) for a, b in pairwise(s)) for s in self.sides]

    def along(self, x: float, y: float) -> float:
        """How far from the start a point on the axis of a hole is: the mean of the two sides."""
        out = []
        for side in self.sides:
            run, best, found = 0.0, math.inf, 0.0
            for a, b in pairwise(side):
                step = math.dist(a, b)
                t = ((x - a[0]) * (b[0] - a[0]) + (y - a[1]) * (b[1] - a[1])) / step**2
                t = min(1.0, max(0.0, t))
                away = math.dist((x, y), (a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])))
                if away < best:
                    best, found = away, run + t * step
                run += step
            out.append(found)
        return sum(out) / 2


def drilled_places(solid: Any, radius: float) -> list[tuple[float, float, float]]:
    """The middle of every round hole in a solid, found by its curved wall."""
    from build123d import GeomType

    walls = [f for f in solid.faces() if f.geom_type == GeomType.CYLINDER and abs(f.radius - radius) < 1e-6]
    return [(c.X, c.Y, c.Z) for c in (f.bounding_box().center() for f in walls)]


def demo_sheet(name: str) -> CurvedSheet:
    parts = [p.part for p in load_design(name, {}).assembly.parts()]
    (sheet,) = [p for p in parts if isinstance(p, CurvedSheet)]
    return sheet


@pytest.mark.parametrize("name", ["quarter", "demo_indexer", "demo_shooter"])
def test_unrolling_the_solid_gives_the_flat_sheet(name: str) -> None:
    from dataclasses import replace

    if name == "quarter":
        sheet = bent()
        sheet.drill("hollow1", 0, 30, NINE)
        sheet.drill("hollow2", 0, -45, NINE)
        sheet.drill("back3", 0, 10, NINE)
    else:
        sheet = demo_sheet(name)
    # A row on a bend is drawn flat, with a step at each end. The real sheet has no steps, so leave them out.
    smooth = replace(sheet, flat=1e-3, holes=list(sheet.holes))
    paper, flat = Unrolled(smooth), sheet.as_cut()
    inner, outer = paper.lengths()
    turned = sum(math.radians(s.angle) for s in sheet.stretches if isinstance(s, Bend))
    assert outer - inner == pytest.approx(turned * sheet.thickness, abs=1e-3)
    length, width = flat.outline[2][0], sheet.width
    assert (inner + outer) / 2 == pytest.approx(length, abs=2e-3)

    holes = drilled_places(smooth.shape(), inch(0.196) / 2)
    assert len(holes) == len(flat.holes) >= 3
    unrolled = sorted((round(paper.along(x, y), 2), round(z + width / 2, 2)) for x, y, z in holes)
    drawn = sorted((round(r.from_end, 2), round(width - r.from_edge, 2)) for r in hole_table(sheet))
    for a, b in zip(unrolled, drawn, strict=True):
        assert a == pytest.approx(b, abs=0.02)


def test_the_bent_and_the_flat_solid_have_the_same_volume() -> None:
    sheet = bent(rows=(14, 401))
    for n, y in ((1, 45), (2, 45), (2, -45)):
        sheet.drill(f"hollow{n}", 0, y, NINE)
    assert sheet.as_cut().shape().volume == pytest.approx(sheet.shape().volume, rel=1e-6)


# What the demonstrations had before the two classes became one, measured on the old solids in the robot.
# The indexer's rollers have since moved closer together, from 92.075 to 69.3166 mm: X is 2 x 22.7584 mm less.
OLD = {
    "demo_indexer": (128694.62375, (242.10719, 0, 185.07001), (139.1332, -159.864, 125.11694),
                     (302.06026, 159.864, 288.044)),
    "demo_shooter": (118445.21909, (-114.07122, 0, 255.83672), (-191.33216, -82.05, 160.1985),
                     (60, 82.05, 442.90189)),
}  # fmt: skip


@pytest.mark.parametrize("name", OLD)
def test_the_demonstrations_keep_their_solids(name: str) -> None:
    parts = load_design(name, {}).assembly.parts()
    (sheet,) = [p for p in parts if isinstance(p.part, CurvedSheet)]
    solid = sheet.part.shape().moved(sheet.frame.to_location())
    volume, centre, low, high = OLD[name]
    box = solid.bounding_box()
    assert solid.volume == pytest.approx(volume, rel=1e-7)
    assert tuple(solid.center()) == pytest.approx(centre, abs=1e-4)
    assert tuple(box.min) == pytest.approx(low, abs=1e-4)
    assert tuple(box.max) == pytest.approx(high, abs=1e-4)


# Everything for the shop reads the flat sheet ---------------------------------------------------------------


def test_package_guides_dxf_and_cut_list_show_the_flat_sheet(tmp_path: Path) -> None:
    sheet = bent()
    for row in (1, 2, 3):
        for y in (45, -45):
            sheet.drill(f"hollow{row}", 0, y, NINE)
    robot = Assembly("one sheet")
    robot.add(sheet, "sheet", at=Frame.identity())
    (line,) = cut_list(robot).to_dict()["cuts"]
    assert line["length_mm"] == pytest.approx(415.34, abs=0.01)
    profile = flat_profile(sheet)
    assert (profile.high[0] - profile.low[0], profile.high[1] - profile.low[1]) == pytest.approx(
        (415.337, 120)
    )
    assert sorted({round(h.x, 2) for h in profile.holes}) == [14, 197.67, 320]
    guides = drill_guides(sheet)
    assert not [f for f in check_guides(sheet, guides).findings() if f.severity.value == "error"]
    package = part_package(sheet, tmp_path, pictures=False)
    assert package.version == sheet.as_cut().key[:6].upper()
    card, sketch = words(package.index), words(package.folder / "CS-1-drawing.pdf")
    for text in (card, sketch):
        assert "16.352 in (415.34 mm)" in text
        assert "7.782 in (197.67 mm)" in text
        assert "TOP on the inside" in text


def test_hole_edges_of_a_curved_sheet_are_the_edges_of_the_flat_one() -> None:
    """10 mm from its row is where the drawn flat ends, not where the sheet does."""

    def found(sheet: CurvedSheet) -> set[str]:
        bench = Assembly("bench")
        bench.add(sheet, "sheet", at=Frame.identity())
        report = run_checks(Context(bench), only=["manufacturing.hole-edge"])
        return {f"{f.severity.value} {f.message}" for f in report.findings()}

    good = bent()
    good.drill("hollow1", 0, 45, NINE)
    good.drill("hollow2", 0, 45, NINE)
    assert found(good) == set()
    near = bent(rows=(10, 100))
    near.drill("hollow1", -2, 45, NINE)  # 8 mm from the end of the sheet, and 2 diameters are 9.96
    (one,) = found(near)
    assert one.startswith("error")
    assert "(8.00 mm)" in one


def test_a_hole_beside_its_row_on_a_bend_has_no_known_place() -> None:
    sheet = bent()
    sheet.drill("hollow2", 60, 0, NINE)
    with pytest.raises(MissingDataError, match="put a row there"):
        sheet.as_cut()
    straight = bent()
    straight.drill("hollow1", 20, 0, NINE)  # the first 40 mm are straight, so this one is known
    assert straight.as_cut().holes[0].x == pytest.approx(34)


def test_the_other_hand_is_the_mirror_image_and_is_measured_from_the_same_end() -> None:
    sheet = bent()
    sheet.drill("hollow1", 3, 30, NINE)
    sheet.drill("back3", 0, 10, NINE)
    other = made(Mirrored(base=sheet))  # compares the two solids
    assert other is not None
    assert other.part_id == "CS-1-M"
    places = [(h.face, round(h.x, 2), h.y) for h in other.as_cut().holes]
    assert places == [("top", round(415.337 - 17, 2), 30), ("bottom", round(415.337 - 320, 2), 10)]


def test_a_curve_that_is_too_tight_or_a_row_off_the_sheet_is_refused() -> None:
    assert tightest_curve(inch(1 / 16)) == pytest.approx(inch(6.25))  # a hundred times 1/16 in
    with pytest.raises(TooTightError, match=r"may be curved to a 318 mm radius .* has 200 mm: use a thinner"):
        bent(thickness=inch(1 / 8))
    with pytest.raises(MissingDataError, match="6061-T6"):
        bent(material="6061-T6")
    with pytest.raises(ValueError, match="or more from the ends"):
        bent(rows=(5,))
    with pytest.raises(ValueError, match="needs a bend"):
        bent(stretches=(100,))


def test_a_plain_plate_is_what_it_is_cut_as() -> None:
    plate = Plate(thickness=3, size=(100, 50))
    assert plate.as_cut() is plate
    assert bent().as_cut().as_cut().key == bent().as_cut().key
