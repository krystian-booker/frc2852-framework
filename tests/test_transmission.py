"""Belt, chain and gear arithmetic, against numbers published by REV, Gates and WCP."""

from __future__ import annotations

import math
from typing import Any

import numpy as np
import pytest
from scipy.spatial import ConvexHull

from frccad.calc.transmission import (
    BeltRating,
    LoopError,
    Wheel,
    belt_center_distance,
    belt_length,
    belt_tension,
    center_distance_tolerance,
    chain_center_distance,
    chain_clearance_diameter,
    chain_length,
    even_links,
    fit_loop,
    gear_center_distance,
    gear_outside_diameter,
    in_range,
    pulley_pitch_diameter,
    rate_belt,
    sprocket_outside_diameter,
    sprocket_pitch_diameter,
    teeth_in_mesh,
    wrap_angle,
    wrap_loop,
)
from frccad.catalog.registry import catalog
from frccad.units import inch, lbf_in, to_inch

RT25, HTD, P25, P35 = 6.35, 5.0, inch(0.25), inch(0.375)


# Belts ----------------------------------------------------------------------------------------------------


@pytest.mark.parametrize(
    ("small", "large", "belt", "inches"),
    [(12, 24, 56, 4.7259), (16, 48, 72, 4.8312), (16, 64, 80, 4.5973)],
)
def test_rt25_centers_match_revs_own_ratio_plates(small, large, belt, inches):
    """REV drills these plates, sold for these pulleys and belts, at the distances on its drawings."""
    assert to_inch(belt_center_distance(small, large, belt, RT25)) == pytest.approx(inches, abs=0.0001)


def test_htd_center_and_wrap_match_the_gates_worked_example():
    """Gates' belt design paper: 24T and 48T, 5 mm pitch, 450 mm belt gives 133.63 mm, 164 deg, 10 teeth."""
    c = belt_center_distance(24, 48, 90, HTD)
    assert c == pytest.approx(133.63, abs=0.01)
    wrap = wrap_angle(pulley_pitch_diameter(24, HTD), pulley_pitch_diameter(48, HTD), c)
    assert wrap == pytest.approx(163.6, abs=0.1)
    assert teeth_in_mesh(24, wrap) == 10


@pytest.mark.parametrize(("teeth", "pitch", "expected"), [(14, 5, 22.28), (44, 5, 70.03), (16, 3, 15.28)])
def test_pulley_pitch_diameters_match_the_gates_sprocket_tables(teeth, pitch, expected):
    assert pulley_pitch_diameter(teeth, pitch) == pytest.approx(expected, abs=0.006)


def test_equal_pulleys_need_half_of_what_is_left_of_the_belt():
    assert belt_center_distance(24, 24, 90, HTD) == pytest.approx((90 - 24) * HTD / 2)


def test_a_belt_shorter_than_the_large_pulley_is_refused():
    with pytest.raises(LoopError, match="too short"):
        belt_center_distance(24, 72, 60, HTD)


# Chain ----------------------------------------------------------------------------------------------------


def test_chain_length_and_center_match_a_hand_calculation():
    """#25, 16T to 48T at 10 in. By the ANSI formula: 2C + (n+N)/2 + ((N-n)/2pi)^2 / C, in pitches."""
    ansi = 2 * 40 + (16 + 48) / 2 + ((48 - 16) / (2 * math.pi)) ** 2 / 40
    assert chain_length(16, 48, P25, inch(10)) == pytest.approx(ansi, abs=0.01)
    assert even_links(112.65) == 112
    assert even_links(113.2) == 114
    assert to_inch(chain_center_distance(16, 48, 114, P25)) == pytest.approx(10.170, abs=0.001)


def test_an_odd_number_of_links_never_comes_back():
    assert all(even_links(n / 7) % 2 == 0 for n in range(100, 1000))


@pytest.mark.parametrize(
    ("teeth", "pitch", "inches"),
    [(12, P25, 1.10), (16, P25, 1.41), (24, P25, 2.05), (9, P35, 1.28), (80, P35, 9.77)],
)
def test_sprocket_outside_diameters_are_close_to_revs(teeth, pitch, inches):
    assert to_inch(sprocket_outside_diameter(teeth, pitch)) == pytest.approx(inches, abs=0.03)


def test_sprocket_pitch_circle_carries_whole_links():
    """Pins one pitch apart on the pitch circle close up after exactly ``teeth`` of them."""
    d = sprocket_pitch_diameter(16, P25)
    pins = [(d / 2 * math.cos(2 * math.pi * i / 16), d / 2 * math.sin(2 * math.pi * i / 16)) for i in (0, 1)]
    assert math.dist(*pins) == pytest.approx(P25)
    assert chain_clearance_diameter(16, P25) == pytest.approx(d + P25)


# Gears ----------------------------------------------------------------------------------------------------


def test_gears_that_add_up_to_80_teeth_sit_two_inches_apart():
    assert to_inch(gear_center_distance(38, 42, 20)) == pytest.approx(2.0)


def test_a_small_pinion_is_spaced_by_its_spacing_teeth():
    """REV: the 10T NEO pinion is spaced like a 12T, so with 60T it needs 1.800 in and not 1.750 in."""
    assert to_inch(gear_center_distance(12, 60, 20)) == pytest.approx(1.8)
    assert to_inch(gear_outside_diameter(16, 20)) == pytest.approx(0.9)  # REV's 14T and 15T, spaced as 16T


# Loops of any shape ---------------------------------------------------------------------------------------


def test_a_loop_round_outside_wheels_is_their_convex_hull():
    """Worked out a second way: the outline of the convex hull of four finely drawn circles."""
    wheels = [(0, 0, 20), (150, 10, 35), (75, 80, 10), (-10, 60, 15)]
    turn = np.linspace(0, 2 * np.pi, 20000)
    points = np.concatenate([np.c_[x + r * np.cos(turn), y + r * np.sin(turn)] for x, y, r in wheels])
    assert wrap_loop([Wheel(*w) for w in wheels]).length == pytest.approx(ConvexHull(points).area, abs=1e-4)


def test_an_idler_on_the_back_adds_wrap_to_both_pulleys():
    a, b = Wheel.pulley(0, 0, 24, HTD), Wheel.pulley(150, 0, 24, HTD)
    straight = wrap_loop([a, b])
    pressed = wrap_loop([a, Wheel(75, -18, 12, outside=True), b])
    assert straight.wraps == pytest.approx((180, 180))
    assert pressed.wraps[0] > 185
    assert pressed.length > straight.length
    assert pressed.wraps[0] + pressed.wraps[2] - pressed.wraps[1] == pytest.approx(360)


def test_order_and_side_of_the_idler_do_not_matter():
    a, b = Wheel(0, 0, 20), Wheel(150, 0, 20)
    lengths = {
        round(wrap_loop(loop).length, 6)
        for y in (25, -25)
        for loop in ([a, b, Wheel(75, y, 10, True)], [a, Wheel(75, y, 10, True), b])
    }
    assert len(lengths) == 1


@pytest.mark.parametrize("wheel", [Wheel(75, 45, 10, outside=True), Wheel(75, 5, 5)])
def test_an_idler_that_does_not_touch_the_belt_is_refused(wheel):
    with pytest.raises(LoopError, match="presses on"):
        wrap_loop([Wheel(0, 0, 20), Wheel(150, 0, 20), wheel])


def test_fit_loop_finds_where_the_tensioner_goes():
    wheels = [Wheel.pulley(0, 0, 24, HTD), Wheel.pulley(133, 0, 48, HTD)]
    moved = fit_loop(wheels, 90 * HTD, 1, (1, 0))
    assert 133 + moved == pytest.approx(belt_center_distance(24, 48, 90, HTD), abs=1e-6)
    assert belt_length(24, 48, HTD, 133 + moved) == pytest.approx(450)
    with pytest.raises(LoopError, match="moving wheel 2"):
        fit_loop(wheels, 900 * HTD, 1, (1, 0))


# Tension and rating ---------------------------------------------------------------------------------------


def test_tension_follows_gates_formula():
    """3 N-m on a 38.2 mm pulley pulls with 157 N. Gates sets each span to 1.21 Q / d = 0.605 of that."""
    t = belt_tension(3, 38.2)
    assert t.effective == pytest.approx(157.07, abs=0.01)
    assert t.static == pytest.approx(0.605 * t.effective)
    assert t.tight - t.slack == pytest.approx(t.effective)
    assert t.shaft_load == pytest.approx(2 * t.static)
    assert belt_tension(3, 38.2, minimum_static=500).static == 500
    assert belt_tension(3, 38.2, static=50).slack < 0  # too loose: this belt would jump


def rate(**changes) -> BeltRating:
    job: dict[str, Any] = {
        "width": 9, "belt_teeth": 100, "small_teeth": 24, "teeth_meshed": 11, "torque_nm": lbf_in(12.3),
        "speed_rpm": 1000, "service_factor": 1.0,
    }  # fmt: skip
    return rate_belt("HTD 5M", **{**job, **changes})


def allowed(**changes) -> float:
    found = rate(**changes)
    assert found.allowed_torque_nm is not None, found.problem
    return found.allowed_torque_nm


def used(**changes) -> float:
    found = rate(**changes)
    assert found.utilisation is not None, found.problem
    return found.utilisation


def test_htd_rating_matches_the_gates_table():
    """Gates: 24T at 1000 rpm carries 24.6 lb-in in a 9 mm belt. 15 mm carries 1.89 times that."""
    factor = in_range(catalog()["gates.5m-htd-rating"].table("length_factors"), 100)
    assert factor == pytest.approx(0.9)  # Gates, belts of 88 to 110 teeth
    assert allowed() == pytest.approx(lbf_in(24.6) * 0.9)
    assert used() == pytest.approx(0.5 / 0.9)
    assert allowed(width=15) / allowed() == pytest.approx(1.89)
    assert used(service_factor=2.0) == pytest.approx(2 * used())
    assert used(service_factor=None) > used()  # the default is not optimistic


def test_rating_is_between_its_neighbours_and_never_extrapolated():
    low, mid, high = (allowed(small_teeth=t) for t in (24, 25, 26))
    assert low <= mid <= high
    assert allowed(speed_rpm=5) == allowed(speed_rpm=200)
    assert rate(speed_rpm=50000).utilisation is None


@pytest.mark.parametrize(
    ("changes", "why"),
    [
        ({"small_teeth": 12}, "nothing smaller"),
        ({"belt_teeth": 60}, "starts at 70T"),
        ({"teeth_meshed": 2}, "redesign"),
        ({"width": 12}, "no 12 mm"),
    ],
)
def test_what_the_table_does_not_cover_is_not_guessed(changes, why):
    result = rate(**changes)
    assert result.utilisation is None
    assert why in result.problem


def test_rt25_has_no_vendor_rating():
    result = rate_belt("RT25", width=12.7, belt_teeth=80, small_teeth=24, teeth_meshed=11, torque_nm=1,
                       speed_rpm=500)  # fmt: skip
    assert (result.utilisation, result.basis) == (None, "no vendor rating")


def test_ranges_meet_without_gaps():
    table = {"70-87": 0.8, "88-111": 0.9, "219+": 1.2}
    assert [in_range(table, v) for v in (69.9, 70, 87.5, 88, 500)] == [None, 0.8, 0.8, 0.9, 1.2]
    assert in_range({"0-254": 0.2, "254-381": 0.23}, 381.1) is None


def test_center_tolerance_is_read_or_unknown():
    """Gates table 11: 0.25 mm for belts up to 508 mm long."""
    found = center_distance_tolerance(450)
    assert found.value is None or found.value == pytest.approx(0.25, abs=0.005)
