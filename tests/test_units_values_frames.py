import math

import numpy as np
import pytest

from frccad.core.frames import Frame
from frccad.units import (
    _TO_INTERNAL,
    UnitError,
    foot,
    format_length,
    gram,
    inch,
    kg,
    lb,
    lbf,
    lbf_ft,
    lbf_in,
    mm,
    oz,
    parse_length,
    psi,
    rad_s_to_rpm,
    rpm_to_rad_s,
    to_inch,
    to_internal,
    to_lb,
    unit_dimension,
)
from frccad.values import MissingDataError, Sourced, Status, weakest


@pytest.mark.parametrize(
    ("text", "expected"),
    [("1/2 in", 12.7), ("1-1/2in", 38.1), ("1 1/2 in", 38.1), ("0.5in", 12.7), ("12.7 mm", 12.7),
     (".196 in", 4.9784), ("-3 mm", -3.0), ("2 ft", 609.6),
     ("-1-1/2 in", -38.1), ("-1 1/2 in", -38.1)],  # the minus sign belongs to the fraction too
)  # fmt: skip
def test_parse_length(text: str, expected: float) -> None:
    assert parse_length(text) == pytest.approx(expected)


def test_a_length_is_written_in_inches_and_in_millimetres() -> None:
    assert format_length(-38.1) == "-1.500 in (-38.10 mm)"


@pytest.mark.parametrize("text", ["5", "abc", "", "3 kg", "1/2"])
def test_parse_length_rejects_ambiguous_or_wrong_units(text: str) -> None:
    with pytest.raises(UnitError):
        parse_length(text)


def test_conversions_against_published_factors() -> None:
    assert inch(1) == 25.4
    assert to_inch(inch(3.75)) == pytest.approx(3.75)
    assert lb(125) == pytest.approx(56.699, abs=1e-3)
    assert lbf_in(1) == pytest.approx(0.1129848, rel=1e-6)
    assert psi(40000) == pytest.approx(275.79, abs=0.01)
    assert to_internal(2.70, "g/cm3", expect="density") == pytest.approx(2700)
    with pytest.raises(UnitError):
        to_internal(1, "lb", expect="length")


# What one of each unit is in the framework's own units: mm, kg, N, N-m, MPa, degrees, seconds.
# Typed in from NIST Special Publication 811, appendix B.8, with the decimal point moved by hand where NIST
# gives metres or pascals:
# https://www.nist.gov/pml/special-publication-811/nist-guide-si-appendix-b-conversion-factors/nist-guide-si-appendix-b8
PUBLISHED = {
    "length": {"mm": 1, "cm": 10, "m": 1000, "in": 25.4, "ft": 304.8},
    "area": {"mm2": 1, "in2": 645.16},
    "volume": {"mm3": 1, "in3": 16387.06},
    "mass": {"kg": 1, "g": 0.001, "lb": 0.4535924, "oz": 0.02834952},
    "force": {"N": 1, "lbf": 4.448222},
    "torque": {"N*m": 1, "lbf*in": 0.1129848, "lbf*ft": 1.355818},
    "stress": {"MPa": 1, "GPa": 1000, "psi": 0.006894757, "ksi": 6.894757, "Msi": 6894.757},
    "density": {"kg/m3": 1, "g/cm3": 1000, "lb/in3": 27679.90, "lb/ft3": 16.01846},
    "inertia": {"kg*m2": 1, "lb*in2": 2.926397e-4},
    "stiffness": {"N/mm": 1, "lbf/in": 0.1751268},
    "angle": {"deg": 1, "rad": 57.29578},
    "speed": {"rpm": 1},
    "linear_speed": {"m/s": 1, "ft/s": 0.3048},
    "current": {"A": 1, "mA": 0.001},
    "voltage": {"V": 1},
    "power": {"W": 1, "hp": 745.6999},
    "resistance": {"ohm": 1, "mohm": 0.001},
    "time": {"s": 1, "ms": 0.001, "us": 1e-6},
    "frequency": {"Hz": 1},
    "temperature": {"degC": 1},
    "velocity_constant": {"rpm/V": 1},
    "torque_constant": {"N*m/A": 1},
    "charge": {"A*h": 1},
    "data_rate": {"Mbit/s": 1},
    "ratio": {"": 1, "%": 0.01},
    # 0.02834952 kg / 0.3048 m, 0.4535924 kg / 304.8 m and 1 ohm / 304.8 m
    "linear_density": {"kg/m": 1, "lb/ft": 1.488164, "oz/ft": 0.09301024, "lb/1000ft": 0.001488164},
    "linear_resistance": {"ohm/1000ft": 0.003280840},
    "thermal_expansion": {"um/(m*K)": 1e-6, "in/in/degF": 1.8},  # 1 K is 1.8 degrees Fahrenheit
    "feed": {"mm/rev": 1},
    "twist_rate": {"twists/m": 1},
    "wire_gauge": {"AWG": 1},
    "hardness": {"HRC": 1},
    "tooth_pitch": {"teeth/in": 1},
    "text": {"text": 1},
}


def test_every_unit_has_the_factor_of_a_published_table() -> None:
    typed = {unit: (kind, factor) for kind, units in PUBLISHED.items() for unit, factor in units.items()}
    assert set(typed) == set(_TO_INTERNAL), (
        "give a new unit its factor here, from a table and not from the code"
    )
    for unit, (kind, factor) in typed.items():
        assert unit_dimension(unit) == kind, unit
        assert to_internal(1, unit) == pytest.approx(factor, rel=1e-6), unit


@pytest.mark.parametrize(
    ("written", "factor"),
    [("lbs", 0.4535924), ("grams", 0.001), ("in-lb", 0.1129848), ("in-lbs", 0.1129848), ("in*lbf", 0.1129848),
     ("ft-lb", 1.355818), ("ft-lbs", 1.355818), ("N-m", 1), ('"', 25.4), ("inches", 25.4), ("in^2", 645.16),
     ("g/cc", 1000), ("lb*in^2", 2.926397e-4), ("percent", 0.01)],
)  # fmt: skip
def test_other_ways_to_write_a_unit_mean_the_same(written: str, factor: float) -> None:
    assert to_internal(1, written) == pytest.approx(factor, rel=1e-6)


def test_every_conversion_function_agrees_with_the_table() -> None:
    made = [mm(2), foot(2), gram(2), kg(2), oz(2), lb(2), lbf(2), lbf_in(2), lbf_ft(2), psi(2)]
    assert made == pytest.approx(
        [2, 609.6, 0.002, 2, 0.05669904, 0.9071848, 8.896444, 0.2259696, 2.711636, 0.013789514], rel=1e-6
    )
    assert to_lb(1) == pytest.approx(2.204622, rel=1e-6)
    assert rpm_to_rad_s(60) == pytest.approx(6.283185)  # one turn in a second
    assert rad_s_to_rpm(1) == pytest.approx(9.549297)


def test_unknown_values_cannot_be_used_silently() -> None:
    unknown = Sourced.unknown()
    with pytest.raises(MissingDataError, match="mass is unknown"):
        unknown.require("mass", "rev.neo")
    with pytest.raises(ValueError, match="exactly when"):
        Sourced(None, Status.ESTIMATED)
    with pytest.raises(ValueError, match="basis"):
        Sourced.estimated(1.0, "")


def test_result_is_only_as_good_as_its_weakest_input() -> None:
    firm = Sourced(1, Status.MANUFACTURER_VERIFIED)
    assert weakest(firm, Sourced.estimated(1, "guess")) is Status.ESTIMATED
    assert weakest(firm, Sourced.unknown()) is Status.UNKNOWN
    assert not Status.PROVISIONAL.is_firm


def test_frame_compose_and_invert() -> None:
    f = Frame.at(10, 20, 30).turned(37, "+Y").shifted(x=5).turned(-12)
    assert (f @ f.inverse()).is_close(Frame.identity())
    assert Frame.rotation("+Z", 90).point((1, 0, 0)) == pytest.approx((0, 1, 0))


def test_looking_builds_right_handed_frames() -> None:
    for z in ("+X", "-X", "+Y", "-Y", "+Z", "-Z", (1, 2, 3)):
        r = Frame.looking((1, 2, 3), z).matrix[:3, :3]
        assert np.linalg.det(r) == pytest.approx(1)
    with pytest.raises(ValueError, match="parallel"):
        Frame.looking((0, 0, 0), "+Z", "-Z")


def test_mirrored_placement_stays_right_handed() -> None:
    f = Frame.looking((10, 5, 2), (0.2, 1, 0.1), "+X").mirrored("XZ")
    assert f.origin == pytest.approx((10, -5, 2))
    assert np.linalg.det(f.matrix[:3, :3]) == pytest.approx(1)


def test_axis_offset_ignores_direction_and_position_along_the_axis() -> None:
    a = Frame.looking((0, 0, 0), "+Y")
    assert a.axis_offset(Frame.looking((0, 300, 0), "-Y")) == pytest.approx((0, 0), abs=1e-9)
    distance, tilt = a.axis_offset(Frame.looking((0.3, 300, 0.4), (0, math.cos(0.01), math.sin(0.01))))
    assert distance == pytest.approx(0.5)
    assert tilt == pytest.approx(math.degrees(0.01))


def test_small_angles_are_measured_accurately() -> None:
    assert Frame.identity().angle_to(Frame.rotation("+X", 1e-5)) == pytest.approx(1e-5, rel=1e-3)
    assert Frame.identity().angle_to(Frame.rotation((1, 1, 0), 180)) == pytest.approx(180)


def test_frame_matches_the_cad_kernel() -> None:
    from build123d import Vertex

    f = Frame.at(3, -4, 5).turned(33, "+X").turned(71, "+Z")
    v = Vertex(1, 2, 3).moved(f.to_location())
    assert (v.X, v.Y, v.Z) == pytest.approx(f.point((1, 2, 3)))
