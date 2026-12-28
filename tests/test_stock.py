"""Stock geometry against closed-form volumes."""

import math

import pytest

from frccad.core.features import EndCut, HoleConflictError, Process
from frccad.core.interfaces import Hole
from frccad.parts.stock import Groove, HexShaft, Plate, RectTube, TappedEnd, TurnedEnd
from frccad.units import inch

HEX_AREA = math.sqrt(3) / 2 * 12.7**2


def section(w=25.4, h=50.8, t=3.175):
    return w * h - (w - 2 * t) * (h - 2 * t)


def test_plain_tube_volume_and_bounds() -> None:
    tube = RectTube(length=inch(10))
    assert tube.shape().volume == pytest.approx(section() * 254)
    lo, hi = tube.bounds()
    assert lo == pytest.approx((0, -12.7, -25.4))
    assert hi == pytest.approx((254, 12.7, 25.4))


@pytest.mark.parametrize(("through", "walls"), [("wall", 1), ("all", 2)])
@pytest.mark.parametrize("face", ["top", "bottom", "left", "right"])
def test_holes_remove_exactly_the_walls_they_pass_through(face, through, walls) -> None:
    tube = RectTube(length=200)
    tube.drill(face, 50, 0, 5.0, through=through)
    removed = section() * 200 - tube.shape().volume
    assert removed == pytest.approx(walls * math.pi * 2.5**2 * 3.175, rel=1e-6)


@pytest.mark.parametrize("face", ["top", "bottom", "left", "right"])
def test_hole_is_where_the_face_coordinates_say(face) -> None:
    from build123d import Vertex

    tube = RectTube(length=200)
    tube.drill(face, 60, 4, 5.0, through="wall")
    in_wall = tube.faces()[face].shifted(60, 4, -1.5)
    beside = tube.faces()[face].shifted(60, 4 - 3.5, -1.5)
    solid = tube.shape().solids()[0]
    assert not solid.is_inside(Vertex(*in_wall.origin).center())
    assert solid.is_inside(Vertex(*beside.origin).center())


@pytest.mark.parametrize("end", ["start", "end"])
@pytest.mark.parametrize("angle", [30, -45])
@pytest.mark.parametrize(("face", "across"), [("top", 25.4), ("left", 50.8)])
def test_miter_removes_half_the_wedge_and_keeps_overall_length(end, angle, face, across) -> None:
    cut = EndCut(end, angle, face)
    tube = RectTube(length=300, **{f"{end}_cut": cut})
    wedge = across * math.tan(math.radians(abs(angle)))
    assert tube.shape().volume == pytest.approx(section() * (300 - wedge / 2), rel=1e-6)
    lo, hi = tube.bounds()
    assert (lo[0], hi[0]) == pytest.approx((0, 300), abs=1e-4)
    assert Process.SAW_ANGLE in tube.processes()


L_SHAPE = ((0, 0), (100, 0), (100, 30), (30, 30), (30, 90), (0, 90))
TRIANGLE = ((0, 0), (100, 0), (0, 80))  # a circle of 25.97 mm touches all its sides: (a + b - c) / 2


def test_a_closed_outline_and_a_point_along_a_side_round_the_same_corners() -> None:
    square = ((0, 0), (100, 0), (100, 60), (0, 60))
    ways = (square, (*square, (0, 0)), ((0, 0), (3, 0), (4, 0), *square[1:]))
    volumes = [Plate(thickness=6, outline=o, corner_radius=5).shape().volume for o in ways]
    assert volumes == pytest.approx([(6000 - (4 - math.pi) * 25) * 6] * 3)
    with pytest.raises(ValueError, match=r"must stay under 30\.00 mm"):
        Plate(thickness=6, outline=ways[1], corner_radius=31)


@pytest.mark.parametrize(
    ("make", "most"),
    [
        (lambda r: Plate(thickness=6, size=(100, 100), corner_radius=r, name="disc"), 50),
        (lambda r: Plate(thickness=6, size=(100, 160), corner_radius=r, name="disc"), 50),
        (lambda r: Plate(thickness=6, outline=TRIANGLE, corner_radius=r, name="disc"), 25.97),
        (lambda r: Plate(thickness=6, outline=L_SHAPE, corner_radius=r, name="disc"), 15),
        (lambda r: RectTube(length=50, corner_radius=r, name="disc"), 12.7),
    ],
    ids=["square", "rectangle", "triangle", "L", "tube"],
)
def test_a_corner_radius_that_does_not_fit_is_refused_by_name(make, most) -> None:
    """The CAD library makes everything just below the limit, so nothing that works is refused."""
    assert make(most - 0.03).shape().volume > 0
    for wrong in (most, most + 5, -1):
        with pytest.raises(ValueError, match=r"disc: a corner_radius of .* does not fit"):
            make(wrong)


def test_drilling_twice_is_harmless_but_a_conflict_is_an_error() -> None:
    tube = RectTube(length=100)
    tube.drill("top", 20, 0, Hole(5), through="wall", reason="gusset")
    tube.drill("top", 20.001, 0, Hole(5), through="all")
    assert len(tube.holes) == 1
    assert tube.holes[0].through == "all"
    with pytest.raises(HoleConflictError, match="gusset"):
        tube.drill("top", 20, 0, Hole(6.5), reason="bearing")
    with pytest.raises(KeyError, match="top, bottom, left, right"):
        tube.drill("front", 0)


def test_key_follows_holes_but_not_names() -> None:
    a, b = RectTube(length=100, name="left rail"), RectTube(length=100, name="right rail")
    assert a.key == b.key
    b.drill("top", 10)
    assert a.key != b.key


def test_plate_with_holes_and_cutout() -> None:
    plate = Plate(thickness=6.35, size=(100, 60), cutouts=(((-10, -10), (10, -10), (10, 10), (-10, 10)),))
    plate.drill("top", 40, 20, 5)
    expected = (100 * 60 - 400 - math.pi * 6.25) * 6.35
    assert plate.shape().volume == pytest.approx(expected, rel=1e-6)
    assert Process.SHEET_CUT_CURVED in plate.processes()
    with pytest.raises(ValueError, match="either a size or an outline"):
        Plate(thickness=3)


def test_hex_shaft_operations() -> None:
    shaft = HexShaft(
        length=200,
        start_turn=TurnedEnd(9.525, 15),
        end_tap=TappedEnd("10-32", 4.04, 20),
        grooves=(Groove(100, 1, 11.5),),
    )
    ring = HEX_AREA - _hex_and_circle(12.7, 11.5)
    expected = HEX_AREA * 185 + math.pi * (9.525 / 2) ** 2 * 15 - math.pi * 2.02**2 * 20 - ring
    assert shaft.shape().volume == pytest.approx(expected, rel=1e-5)
    assert shaft.interface("start_journal").spec.size == 9.525
    assert shaft.interface("hex").frame.origin[2] == 15
    assert {Process.LATHE_TURN, Process.LATHE_GROOVE, Process.TAP} <= shaft.processes()


def _areas(part, *heights: float) -> list[float]:
    """The area of the metal when the solid is cut across at these heights, in mm2."""
    from build123d import Plane, section

    return [section(part.shape().solids()[0], section_by=Plane.XY.offset(z)).area for z in heights]


def test_shoulders_and_grooves_are_in_the_metal_where_the_shaft_says() -> None:
    """Drawings and cards use the numbers, but the clash check and the STEP file use this solid."""
    shaft = HexShaft(
        length=200,
        start_turn=TurnedEnd(9.525, 15),
        end_turn=TurnedEnd(8, 24),
        start_tap=TappedEnd("10-32", 4.04, 20),
        grooves=(Groove(60, 1.1, 11.5), Groove(120, 1.5, 11)),
    )

    def round_bar(d: float) -> float:
        return math.pi * d * d / 4

    whole = pytest.approx(HEX_AREA)  # 139.68 mm2
    # The end is turned from 200 - 24 = 176 to 200. The first groove goes from 60 to 61.1.
    assert _areas(shaft, 0.05, 14.95) == pytest.approx([round_bar(9.525) - round_bar(4.04)] * 2)
    assert _areas(shaft, 15.05, 19.95) == pytest.approx([HEX_AREA - round_bar(4.04)] * 2)
    assert _areas(shaft, 20.05, 59.95, 61.15, 119.95, 121.55, 175.95) == [whole] * 6
    assert _areas(shaft, 60.05, 61.05) == pytest.approx([round_bar(11.5)] * 2)
    assert _areas(shaft, 120.05, 121.45) == pytest.approx([round_bar(11)] * 2)
    assert _areas(shaft, 176.05, 199.95) == pytest.approx([round_bar(8)] * 2)
    lo, hi = shaft.bounds()
    assert (lo[2], hi[2]) == pytest.approx((0, 200))


def test_a_hole_tapped_in_the_far_end_is_measured_from_the_far_end() -> None:
    shaft = HexShaft(length=100, corner_diameter=13.75, end_tap=TappedEnd("1/4-20", 5.105, 25))
    # Rounded hex: six arcs of the circle and six flats. Half a flat is seen at an angle of acos(r / R).
    r, big = 6.35, 13.75 / 2
    turn = math.acos(r / big)
    area = 6 * (r * math.sqrt(big**2 - r**2) + big**2 * (math.pi / 6 - turn))
    assert _areas(shaft, 0.05, 74.95) == pytest.approx([area] * 2, rel=1e-5)
    assert _areas(shaft, 75.05, 99.95) == pytest.approx([area - math.pi * 5.105**2 / 4] * 2, rel=1e-5)


def test_hex_shaft_has_a_flat_facing_x() -> None:
    lo, hi = HexShaft(length=50).bounds()
    assert hi[0] - lo[0] == pytest.approx(12.7, abs=1e-6)
    assert hi[1] - lo[1] == pytest.approx(12.7 * 2 / math.sqrt(3), abs=1e-6)


def test_impossible_stock_is_refused() -> None:
    with pytest.raises(ValueError, match="no hollow"):
        RectTube(length=100, wall=13)
    with pytest.raises(ValueError, match="longer than the shaft"):
        HexShaft(length=20, start_turn=TurnedEnd(9, 12), end_turn=TurnedEnd(9, 12))


def _hex_and_circle(flats: float, diameter: float) -> float:
    """Area shared by a hexagon and a circle that is smaller than its flats."""
    assert diameter < flats
    return math.pi * diameter**2 / 4


def test_a_plate_can_be_copied_with_one_size_changed() -> None:
    from dataclasses import replace

    plate = Plate(thickness=3, size=(10, 20))
    assert replace(plate, thickness=4).outline == plate.outline
    with pytest.raises(ValueError, match="either a size or an outline"):
        Plate(thickness=3, size=(10, 20), outline=((0, 0), (5, 0), (0, 5)))


def test_short_alloy_names_have_a_density() -> None:
    from frccad.catalog.materials import density

    for name in ("6061-T6", "5052-H32", "polycarbonate", "PETG", "PLA"):
        assert density(name).known, name
