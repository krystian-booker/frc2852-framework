import math

import numpy as np
import pytest

from frccad.core.frames import Frame
from frccad.units import UnitError, inch, lb, lbf_in, parse_length, psi, to_inch, to_internal
from frccad.values import MissingDataError, Sourced, Status, weakest


@pytest.mark.parametrize(
    ("text", "expected"),
    [("1/2 in", 12.7), ("1-1/2in", 38.1), ("1 1/2 in", 38.1), ("0.5in", 12.7), ("12.7 mm", 12.7),
     (".196 in", 4.9784), ("-3 mm", -3.0), ("2 ft", 609.6)],
)  # fmt: skip
def test_parse_length(text: str, expected: float) -> None:
    assert parse_length(text) == pytest.approx(expected)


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
