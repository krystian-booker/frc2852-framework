"""Beams, shafts and bearings against worked examples from docs/research/09 section 5 and hand sums."""

import math

import numpy as np
import pytest

from frccad.calc.beams import (
    PointLoad,
    Section,
    SpreadLoad,
    Strength,
    bend,
    flat_bar,
    hex_bar,
    rect_tube,
    round_bar,
)
from frccad.calc.bearings import Rating, life_hours, moment_loads, overhung_loads, static_margin
from frccad.calc.shafts import (
    ShaftLoad,
    Span,
    analyse_shaft,
    pull,
    spans_of,
    yield_torque_nm,
)
from frccad.core.features import MadePart
from frccad.core.interfaces import Hole
from frccad.parts.rollers import RollerTube
from frccad.parts.stock import Groove, HexShaft, TappedEnd, TurnedEnd
from frccad.units import inch, lbf, lbf_in, psi
from frccad.values import MissingDataError, Sourced, Status

# 6061-T6 as in research 09: E = 10 000 ksi, yield 35 ksi. Given here so that the catalog cannot move them.
ALLOY = Strength(
    "test alloy",
    Sourced.calculated(psi(10_000_000), "hand"),
    Sourced.calculated(psi(35_000), "hand"),
    Sourced.calculated(26_000, "hand"),
)


def test_tube_section_matches_the_worked_example():
    s = rect_tube(width=inch(1), height=inch(2), wall=inch(1 / 16))
    assert s.i_height / inch(1) ** 4 == pytest.approx(0.186015, rel=1e-4)
    assert s.i_width / inch(1) ** 4 == pytest.approx(0.061991, rel=1e-4)
    assert s.area / inch(1) ** 2 == pytest.approx(0.359375, rel=1e-6)


def test_hex_section_matches_the_worked_example():
    s = hex_bar(inch(0.5))
    assert s.area / inch(1) ** 2 == pytest.approx(0.216506, rel=1e-5)
    assert s.i_height / inch(1) ** 4 == pytest.approx(0.00375879, rel=1e-4)
    # Timoshenko's table for a regular hexagon: J = 0.1154 F^4 to three figures.
    assert s.j / inch(0.5) ** 4 == pytest.approx(0.1154, rel=0.005)


def test_a_hex_turned_down_to_its_flats_is_a_round_bar():
    turned, plain = hex_bar(12.7, corner_diameter=12.7), round_bar(12.7)
    assert turned.area == pytest.approx(plain.area, rel=1e-3)
    assert turned.i_height == pytest.approx(plain.i_height, rel=1e-3)
    assert turned.j == pytest.approx(plain.j, rel=2e-3)


def test_beam_deflection_and_stress_match_the_worked_examples():
    tube = rect_tube(width=inch(1), height=inch(2), wall=inch(1 / 16))
    simple = bend(
        tube, length=inch(24), material=ALLOY, loads=[PointLoad(inch(12), lbf(100))], supports=(0, inch(24))
    )
    assert simple.deflection_mm.require("d") / inch(1) == pytest.approx(0.015483, rel=1e-3)
    assert simple.stress_mpa.require("s") / psi(1) == pytest.approx(3225.5, rel=1e-3)
    arm = bend(tube, length=inch(24), material=ALLOY, loads=[PointLoad(inch(24), lbf(25))], fixed_at=0)
    assert arm.deflection_mm.require("d") / inch(1) == pytest.approx(0.061931, rel=1e-3)
    assert arm.stress_mpa.require("s") / psi(1) == pytest.approx(3225.5, rel=1e-3)


def test_a_beam_on_its_side_bends_more():
    tube = rect_tube(width=inch(1), height=inch(2), wall=inch(1 / 8))
    load = [PointLoad(300, 200)]
    upright, flat = (
        bend(tube, length=600, material=ALLOY, loads=load, supports=(0, 600), along=way)
        for way in ("height", "width")
    )
    ratio = flat.deflection_mm.require("d") / upright.deflection_mm.require("d")
    assert ratio == pytest.approx(tube.i_height / tube.i_width, rel=1e-6)


def test_spread_load_and_three_supports_match_the_textbook():
    bar = flat_bar(width=20, height=10)
    ei = psi(10_000_000) * bar.i_height
    spread = bend(bar, length=500, material=ALLOY, loads=[SpreadLoad(0, 500, 100)], supports=(0, 500))
    assert spread.deflection_mm.require("d") == pytest.approx(5 * 100 * 500**3 / (384 * ei), rel=1e-3)
    # Two equal spans under an even load: the middle support takes 1.25 w L (three-moment equation).
    three = bend(bar, length=1000, material=ALLOY, loads=[SpreadLoad(0, 1000, 200)], supports=(0, 500, 1000))
    assert three.support_loads[1][1] == pytest.approx(1.25 * 100, rel=2e-3)
    assert sum(n for _, n in three.support_loads) == pytest.approx(200, rel=1e-6)


@pytest.mark.parametrize(("start", "end"), [(600, 0), (300, 300), (300, math.nan)])
def test_a_spread_load_must_end_after_it_starts(start, end):
    with pytest.raises(ValueError, match="use PointLoad"):
        SpreadLoad(start, end, 100)


@pytest.mark.parametrize("wide", [0.0004, 0.02, 2.0])
def test_a_short_spread_load_acts_like_a_point_load(wide):
    """100 N at 300 mm along a cantilever: 30 N-m at the clamp, which carries all 100 N."""
    load = SpreadLoad(300 - wide / 2, 300 + wide / 2, 100)
    r = bend(round_bar(12.7), length=600, material=ALLOY, loads=[load], fixed_at=0)
    assert r.moment_nm == pytest.approx(30, rel=1e-3)
    assert r.support_loads[0][1] == pytest.approx(100)


@pytest.mark.parametrize("apart", [0.0006, 0.001, 0.002, 0.01, 0.1])
def test_places_that_are_almost_the_same_do_not_spoil_the_answer(apart):
    """250 N in the middle of 680 mm: F L / 4 = 42.5 N-m, and F L^3 / 48 E I of sag."""
    bar = round_bar(12.7)
    r = bend(
        bar,
        length=720 + apart,
        material=ALLOY,
        loads=[PointLoad(360, 125), PointLoad(360 + apart, 125), PointLoad(20 + apart, 0)],
        supports=(20, 700),
    )
    assert r.moment_nm == pytest.approx(42.5, rel=1e-3)
    sag = 250 * 680**3 / (48 * psi(10_000_000) * bar.i_height)
    assert r.deflection_mm.require("d") == pytest.approx(sag, rel=1e-3)
    assert [n for _, n in r.support_loads] == pytest.approx([125, 125], rel=1e-3)


def test_two_supports_in_one_place_are_refused():
    with pytest.raises(ValueError, match="same place"):
        bend(round_bar(10), length=100, material=ALLOY, loads=[PointLoad(50, 10)], supports=(0, 0, 100))


def test_unknown_material_strength_gives_an_unknown_margin():
    mystery = Strength("mystery", Sourced.unknown(), Sourced.unknown(), Sourced.unknown())
    r = bend(round_bar(10), length=100, material=mystery, loads=[PointLoad(50, 10)], supports=(0, 100))
    assert r.stress_mpa.known
    assert not r.deflection_mm.known
    assert not r.safety_factor.known


# Shafts -----------------------------------------------------------------------------------------------


def test_combined_bending_and_twist_matches_the_worked_example():
    """Research 5.5: 1/2 in hex, 125 lb-in of bending and 150 lb-in of twist is 14 598 psi, factor 2.40."""
    shaft = (Span(0, inch(10), hex_bar(inch(0.5))),)
    twist = lbf_in(150)
    # 50 lb in the middle of a 10 in span bends by 125 lb-in; the torque runs from the middle to the end.
    r = analyse_shaft(
        shaft,
        material=ALLOY,
        bearings=[0, inch(10)],
        loads=[ShaftLoad(inch(5), fx=lbf(50), torque_nm=twist), ShaftLoad(inch(10), torque_nm=-twist)],
    )
    assert r.moment_nm == pytest.approx(lbf_in(125), rel=1e-6)
    assert r.stress_mpa.require("s") / psi(1) == pytest.approx(14_598, rel=0.01)
    assert r.safety_factor.require("sf") == pytest.approx(2.40, rel=0.01)
    assert [b.newtons for b in r.bearing_loads] == pytest.approx([lbf(25), lbf(25)])


def test_overhung_pull_loads_the_near_bearing_harder():
    r = analyse_shaft(
        (Span(0, 200, round_bar(12.7)),),
        material=ALLOY,
        bearings=[50, 150],
        loads=[ShaftLoad(0, fy=100)],
    )
    near, far = overhung_loads(100, overhang=50, spacing=100)
    assert (r.bearing_loads[0].fy, r.bearing_loads[1].fy) == pytest.approx((near, far))
    assert near == 150


def test_loads_in_x_and_y_combine_by_pythagoras():
    def stress(fx: float, fy: float) -> float:
        loads = [ShaftLoad(100, fx=fx, fy=fy)]
        shaft = (Span(0, 200, round_bar(12)),)
        return analyse_shaft(shaft, material=ALLOY, bearings=[0, 200], loads=loads).stress_mpa.require("s")

    assert stress(30, 40) == pytest.approx(stress(50, 0), rel=1e-6)


def test_a_shaft_needs_two_bearings_and_balanced_torque():
    shaft = (Span(0, 200, round_bar(12)),)
    with pytest.raises(ValueError, match="two bearings"):
        analyse_shaft(shaft, material=ALLOY, bearings=[10], loads=[])
    with pytest.raises(ValueError, match="add up to"):
        analyse_shaft(shaft, material=ALLOY, bearings=[10, 190], loads=[ShaftLoad(50, torque_nm=5)])


def test_turned_ends_grooves_and_taps_change_the_section():
    shaft = HexShaft(
        length=200,
        start_turn=TurnedEnd(diameter=10, length=20),
        end_tap=TappedEnd(thread="1/4-20", diameter=5.1, depth=25),
        grooves=(Groove(at=100, width=1, diameter=11),),
    )
    spans = spans_of(shaft)
    assert spans[0].end == 20
    assert spans[0].section.area == pytest.approx(math.pi * 25)
    assert sum(s.end - s.start for s in spans) == pytest.approx(200)
    groove = next(s for s in spans if s.start == 100)
    assert groove.section.area == pytest.approx(math.pi / 4 * 121)
    tapped = spans[-1].section
    assert tapped.area == pytest.approx(spans[1].section.area - math.pi / 4 * 5.1**2, rel=1e-6)


def section_at(part: MadePart, z: float) -> Section:
    return next(s.section for s in spans_of(part) if s.start <= z <= s.end)


def test_a_cross_drilled_hex_loses_the_strip_that_the_drill_takes():
    """A #10 hole flat to flat takes d F^3 / 12 one way and F d^3 / 12 the other.

    60 N-m then puts 555 MPa on the corners beside the drilled flat, in the worst direction, and 533 MPa on
    that flat when the load lines up with the hole. The undrilled shaft sees 281 MPa.
    """
    f, d, moment = 12.7, inch(0.196), 60_000
    whole = 5 * math.sqrt(3) / 144 * f**4
    along, across = whole - d * f**3 / 12, whole - f * d**3 / 12
    assert moment * (f / 2) / along == pytest.approx(533, abs=0.5)
    worst = moment * math.hypot(f / 2 / along, f / 2 / math.sqrt(3) / across)

    shaft = HexShaft(length=200)
    shaft.drill("flat0", 100, 0, d)
    r = analyse_shaft(
        spans_of(shaft), material="7075-T6", bearings=[20, 180], loads=[ShaftLoad(100, fx=1500)]
    )
    assert r.stress_mpa.require("s") == pytest.approx(worst, rel=1e-3)
    assert worst == pytest.approx(555, abs=0.5)
    assert r.stress_at == pytest.approx(100, abs=d / 2)
    # Any flat is as bad as any other, and away from the hole the shaft is whole.
    assert section_at(shaft, 50).i_height == pytest.approx(whole)
    other = HexShaft(length=200)
    other.drill("flat4", 100, 0, d)
    assert section_at(other, 100).i_height == pytest.approx(along, rel=1e-6)


def test_a_cross_drilled_round_bar_matches_the_published_net_section():
    """Shigley, table A-15: pi D^3 / 32 - d D^2 / 6 in bending, and pi D^3 / 16 - d D^2 / 6 in twist."""
    shaft = HexShaft(length=100, start_turn=TurnedEnd(diameter=12, length=60))
    shaft.drill("flat1", 30, 0, 1.2)
    s = section_at(shaft, 30)
    assert s.i_height / s.c_height == pytest.approx(math.pi * 12**3 / 32 - 1.2 * 12**2 / 6, rel=0.01)
    assert s.torsion_modulus == pytest.approx(math.pi * 12**3 / 16 - 1.2 * 12**2 / 6, rel=0.01)


def test_a_tapped_cross_hole_is_as_wide_as_its_thread():
    """10-32 is 0.190 in across, and its #21 tap drill only 0.159 in."""
    shaft = HexShaft(length=100)
    shaft.drill("flat0", 50, 0, Hole(inch(0.159), thread="10-32"))
    left = 5 * math.sqrt(3) / 144 * 12.7**4 - inch(0.190) * 12.7**3 / 12
    assert section_at(shaft, 50).i_height == pytest.approx(left, rel=1e-3)


def off_centre_blind_hole() -> MadePart:
    shaft = HexShaft(length=100, corner_diameter=13.75, end_tap=TappedEnd("10-32", 4.0, 25))
    shaft.drill("flat1", 85, 1.5, Hole(5, depth=4))
    return shaft


def tube_with_one_wall_drilled() -> MadePart:
    tube = RollerTube(stock_id="ttb.polycarbonate-tube", length=100)
    tube.drill("side0", 85, 0, 5, through="wall")
    return tube


def tube_drilled_through_twice() -> MadePart:
    tube = RollerTube(stock_id="ttb.polycarbonate-tube", length=100)
    tube.drill("side0", 85, 0, 5)
    tube.drill("side1", 85, 2, 5)
    return tube


@pytest.mark.parametrize(
    "make", [off_centre_blind_hole, tube_with_one_wall_drilled, tube_drilled_through_twice]
)
def test_net_sections_match_a_slice_of_the_solid_part(make):
    from build123d import Box, Pos

    part, thin = make(), 0.02
    slab = part.shape() & Pos(0, 0, 85) * Box(60, 60, thin)
    turning = np.array(slab.matrix_of_inertia)[:2, :2] / thin  # about X and Y: the second moments
    s = section_at(part, 85)
    assert s.area == pytest.approx(slab.volume / thin, rel=1e-3)
    assert s.i_height == pytest.approx(np.linalg.eigvalsh(turning)[0], rel=1e-3)


def test_a_hole_as_wide_as_the_shaft_is_refused():
    shaft = HexShaft(length=100)
    shaft.drill("flat0", 50, 0, 15)
    with pytest.raises(ValueError, match="leave almost nothing"):
        spans_of(shaft)


def test_roller_tube_is_a_hollow_shaft():
    (span,) = spans_of(RollerTube(stock_id="ttb.polycarbonate-tube", length=300))
    inner, outer = inch(1.125), inch(1.25)
    assert span.section.i_height == pytest.approx(math.pi / 64 * (outer**4 - inner**4), rel=1e-6)


def test_chain_pull_and_belt_pull():
    # 8 N-m on a 40 mm sprocket is 400 N of chain pull. A slack side at half the tight side triples it.
    assert pull(8, diameter=40, toward=(0, 2)) == pytest.approx((0, 400))
    assert pull(8, diameter=40, toward=(1, 0), slack=0.5) == pytest.approx((1200, 0))


def test_short_alloy_names_find_their_catalog_entry():
    assert Strength.of("6061-T6").yield_strength.known
    assert Strength.of("7075-T6").yield_strength.require("y") > Strength.of("6061-T6").yield_strength.require(
        "y"
    )
    assert not Strength.of("unobtainium").modulus.known


def test_yield_torque_of_half_inch_hex():
    """Research 07 puts a 6061 1/2 in hex shaft at about 53 N-m for a 240 MPa yield."""
    alloy = Strength("6061", Sourced.unknown(), Sourced.calculated(240, "hand"), Sourced.unknown())
    assert yield_torque_nm(hex_bar(12.7), alloy).require("t") == pytest.approx(53, rel=0.02)


# Bearings ---------------------------------------------------------------------------------------------


def test_bearing_life_matches_the_worked_example():
    assert life_hours(radial_n=120, dynamic_rating_n=1000, speed_rpm=600).require("h") == pytest.approx(
        16_075, rel=1e-3
    )


def test_unpublished_bearing_ratings_stay_unknown():
    rating = Rating.of("rev.bearing")
    assert not life_hours(radial_n=100, dynamic_rating_n=rating.dynamic_n, speed_rpm=100).known
    with pytest.raises(MissingDataError):
        static_margin(radial_n=100, static_rating_n=rating.static_n).require("static margin")


def test_a_result_is_never_better_than_its_weakest_input():
    guess = Sourced(1000.0, Status.PROVISIONAL)
    assert life_hours(radial_n=100, dynamic_rating_n=guess, speed_rpm=100).status is Status.PROVISIONAL


def test_elevator_blocks_push_harder_when_closer_together():
    """Research 07: 20 lb hung 12 in out is 40 lb on blocks 6 in apart and 80 lb at 3 in."""
    moment = lbf_in(240)
    assert moment_loads(moment, spacing=inch(6)) / lbf(1) == pytest.approx(40)
    assert moment_loads(moment, spacing=inch(3)) / lbf(1) == pytest.approx(80)
