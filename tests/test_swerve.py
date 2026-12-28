"""The MK4i module against SDS's published numbers and positions worked out by hand from its drawing.

Hand numbers, in inches: the steering axis is 2.625 from both outer edges, the tube holes are 4.5, 5.5 and 6.5
from the outer corner on the middle of a 1 in tube, and the wheel is 4 in across.
"""

import math

import pytest

from frccad.catalog.registry import component
from frccad.checks.interference import find_overlaps, intended_contacts
from frccad.core.assembly import Assembly
from frccad.core.interfaces import HolePattern
from frccad.parts.fasteners import Screw
from frccad.parts.swerve import (
    MK4iBody,
    Support,
    UnsupportedBuildError,
    belt_centres,
    clockings,
    drive_ratio,
    drive_ratios,
    frame_screw,
    free_speed,
    mk4i,
    steering_ratio,
    support,
)
from frccad.units import inch, to_inch

NEO, VORTEX, NEO2, NEO550 = "rev.neo-v1-1", "rev.neo-vortex", "rev.neo-2-0", "rev.neo-550"


@pytest.fixture(scope="module", params=[NEO, VORTEX])
def module(request):
    return mk4i(ratio="L2", motor=request.param)


@pytest.fixture(scope="module")
def vortex():
    return mk4i(ratio="L2", motor=VORTEX)


def _at(unit, name):
    return tuple(to_inch(v) for v in unit.interface(name).frame.origin)


# Gearing -------------------------------------------------------------------------------------------------


@pytest.mark.parametrize(
    ("name", "published"),
    [("L1", 8.14), ("L2", 6.75), ("L3", 6.12), ("L1+", 7.13), ("L2+", 5.9), ("L3+", 5.36)],
)
def test_drive_ratios_are_the_ones_sds_prints(name, published):
    assert float(drive_ratio(name).ratio) == pytest.approx(published, abs=0.01)


def test_there_are_no_other_ratios_and_a_wrong_name_lists_them():
    assert set(drive_ratios()) == {"L1", "L2", "L3", "L1+", "L2+", "L3+"}
    with pytest.raises((KeyError, ValueError), match="L1"):
        drive_ratio("L4")


def test_steering_ratio_is_150_to_7():
    assert float(steering_ratio()) == pytest.approx(150 / 7)


def test_free_speed_by_hand():
    # 5676 rpm / 8.143 = 697 rpm; x pi x 4 in / 12 / 60 = 12.17 ft/s
    assert free_speed("L1", 5676) * 1000 / 304.8 == pytest.approx(12.17, abs=0.01)
    # 6784 / 6.746 = 1005.6 rpm -> 17.55 ft/s
    assert free_speed("L2", 6784) * 1000 / 304.8 == pytest.approx(17.55, abs=0.02)


def test_the_steering_belt_reaches_its_pulleys():
    """SDS's belt is 320 mm long on 60 and 10 teeth of 5 mm pitch. Wrap it round the pulleys to check C."""
    c, big, small = belt_centres(MK4iBody().component), 60 * 5 / math.tau, 10 * 5 / math.tau
    lean = math.asin((big - small) / c)
    length = 2 * c * math.cos(lean) + big * (math.pi + 2 * lean) + small * (math.pi - 2 * lean)
    assert length == pytest.approx(320, abs=0.01)
    assert c == pytest.approx(58.2, abs=0.5)  # where SDS's STEP file has the steering shaft


# What can be built -----------------------------------------------------------------------------------------


def test_only_documented_motors_are_built_without_asking():
    assert support(NEO)[0] is Support.DOCUMENTED
    assert support(VORTEX)[0] is Support.DOCUMENTED
    assert support(VORTEX, NEO)[0] is Support.INFERRED
    with pytest.raises(UnsupportedBuildError, match="does not document"):
        mk4i(ratio="L2", motor=NEO2)
    assert "UNDOCUMENTED" in " ".join(mk4i(ratio="L2", motor=NEO2, allow_undocumented=True).notes)


def test_a_motor_that_cannot_bolt_on_is_refused_even_when_asked():
    with pytest.raises(UnsupportedBuildError, match="bolt circle"):
        mk4i(ratio="L2", motor=NEO550, allow_undocumented=True)


def test_the_builder_is_told_about_the_vortex_dangers(vortex):
    text = " ".join(vortex.notes)
    for warning in ("semicircle spacer", "depth gauge", "date code", "recalled"):
        assert warning in text
    assert "semicircle" not in " ".join(mk4i(ratio="L2", motor=NEO).notes)


def test_a_plus_ratio_names_its_kit_and_admits_the_motor_position_is_a_guess():
    unit = mk4i(ratio="L2+", motor=NEO)
    assert "16" in " ".join(unit.notes)
    body = unit.find("body").item
    assert isinstance(body, MK4iBody)
    assert bool(body.guesses()) == (not body.gearing.adapter or body._kit("drive_motor_axis_x") is None)


# Geometry -------------------------------------------------------------------------------------------------


def test_frame_holes_are_where_the_drawing_puts_them(module):
    for name, axis in (("rail_x", 0), ("rail_y", 1)):
        i = module.interface(name)
        assert isinstance(i.spec, HolePattern)
        places = sorted(i.frame.point((x, y, 0)) for x, y in i.spec.points)
        along = sorted(to_inch(p[axis]) for p in places)
        assert along == pytest.approx([2.625 - 6.5, 2.625 - 5.5, 2.625 - 4.5], abs=0.002)
        assert [to_inch(p[1 - axis]) for p in places] == pytest.approx([2.125] * 3, abs=0.002)
        assert i.spec.hole.thread == "10-32"


def test_the_clamp_takes_a_two_inch_tube(module):
    for side in "xy":
        top, low = _at(module, f"rail_{side}"), _at(module, f"clamp_{side}")
        assert top[2] - low[2] == pytest.approx(2.0, abs=0.006)
        assert top[:2] == pytest.approx(low[:2])
        # the frame starts where a tube cut to 4.25 in does
        assert min(top[:2]) == pytest.approx(2.625 - 4.25, abs=0.002)


def test_the_frame_screw_fills_the_main_plate_and_no_more_than_a_little(module):
    """SDS's 2.5 in screws start in counterbores and end just above the main plate."""
    assert isinstance(frame_screw(), Screw)
    assert frame_screw().length == pytest.approx(inch(2.5))
    seat, thread = _at(module, "screw_x")[2], _at(module, "rail_x")[2]
    into = 2.5 - (thread - seat)
    assert 0.19 < into < 0.45  # at least one screw diameter of thread


def test_the_wheel_stands_on_the_floor_under_the_steering_axis(module):
    assert _at(module, "contact") == pytest.approx((0, 0, 0), abs=1e-6)
    low, high = module.find("wheel").item.bounds()
    assert low[2] == pytest.approx(0, abs=0.01)
    assert to_inch(high[0] - low[0]) == pytest.approx(4.08, abs=0.03)  # 4 in wheel, and the bearing's lip


def test_nothing_sticks_out_of_the_frame_corner(module):
    for p in module.parts():
        low, high = p.part.bounds()
        corners = [p.frame.point((x, y, 0)) for x in (low[0], high[0]) for y in (low[1], high[1])]
        assert max(max(c[:2]) for c in corners) <= inch(2.625) + 0.01, p.path


def test_no_two_parts_of_the_module_overlap(module):
    assert find_overlaps(module.parts(), intended=intended_contacts(module)) == []


@pytest.mark.parametrize("heading", [0, 45, 137, -90])
def test_the_wheel_points_where_it_is_told(heading):
    unit = mk4i(ratio="L2", motor=NEO, heading=heading)
    wheel = next(p for p in unit.parts() if p.path == "wheel")
    x, y, _ = wheel.frame.direction((1, 0, 0))
    assert math.degrees(math.atan2(y, x)) == pytest.approx(heading, abs=1e-6)
    assert find_overlaps(unit.parts(), intended=intended_contacts(unit)) == []


def _screws_that_meet(module: Assembly, role: str) -> list[int]:
    """Directions of the drawn motor screws that meet a tapped hole, seen from above, in whole degrees."""
    seat = module.interface(f"{role}_motor")
    assert isinstance(seat.spec, HolePattern)
    tapped = [
        p.frame.point(i.frame.point((x, y, 0)))
        for p in module.parts()
        if p.path.startswith(role)
        for name, i in p.part.interfaces().items()
        if name == "mount" and isinstance(i.spec, HolePattern)
        for x, y in i.spec.points
    ]
    cx, cy, _ = seat.frame.origin
    holes = [seat.frame.point((x, y, 0)) for x, y in seat.spec.points]
    return sorted(
        round(math.degrees(math.atan2(h[1] - cy, h[0] - cx))) % 360
        for h in holes
        if min(math.dist(h, t) for t in tapped) < 0.1
    )


def test_three_screws_of_each_motor_meet_tapped_holes(module):
    for role in ("drive", "steer"):
        angles = _screws_that_meet(module, role)
        assert len(angles) == 3
        assert {(b - a) % 360 for a, b in zip(angles, angles[1:] + angles[:1], strict=True)} == {90, 180}


@pytest.mark.parametrize("motor", [NEO, "rev.neo-vortex"])
@pytest.mark.parametrize("ratio", ["L1+", "L2+", "L3+"])
def test_the_16t_adapter_holds_the_drive_motor_with_four_screws(ratio, motor):
    """SDS's adapter file: holes 1, 2, 4 and 6 are 1.000 in from the axis along +X, +Z, -X and -Z of the file.

    Those are the X and Y axes of our module. SDS's drawing lets the wires out between holes 4 and 2, which is
    from -X to -Y here. Steering still has its three screws, and only its Vortex needs the semicircle spacer.
    """
    unit = mk4i(ratio=ratio, motor=motor)
    assert _screws_that_meet(unit, "drive") == [0, 90, 180, 270]
    assert len(_screws_that_meet(unit, "steer")) == 3
    parts = [p for p in unit.parts() if p.path.startswith("drive") and "leads" in p.part.interfaces()]
    for p in parts:
        x, y, _ = (p.frame @ p.part.interface("leads").frame).z_axis
        assert 179.5 <= math.degrees(math.atan2(y, x)) % 360 <= 270.5, p.path
    assert parts
    assert find_overlaps(unit.parts(), intended=intended_contacts(unit)) == []
    text = "\n".join(unit.notes)
    assert "four 10-32 x 5/16 in screws" in text
    assert "no semicircle spacer" in text
    assert ("on the module's own plate: fit the semicircle spacer" in text) is (motor != NEO)


def test_motor_turning_finds_every_way_the_holes_line_up():
    square = [0, 90, 180, 270]
    assert sorted(t % 360 for t in clockings(square, [10, 100, 190])) == pytest.approx([10, 100, 190, 280])
    assert clockings([0, 120, 240], [0, 90, 180]) == []


def test_nothing_is_weighed_twice():
    """SDS publishes one mass for everything, so the parts must add up to it."""
    whole = component("sds.mk4i").get("mass_with_neo")
    parts = [p.part.mass_properties().mass for p in mk4i(ratio="L2", motor=NEO).parts()]
    assert sum(m.require("mass") for m in parts) == pytest.approx(whole)


def test_the_encoder_reads_the_steering_axis() -> None:
    module = mk4i(ratio="L2", motor="rev.neo-vortex")
    placed = next(p for p in module.parts() if p.path == "encoder")
    magnet = placed.frame @ placed.part.interface("magnet").frame
    assert magnet.origin[0] == pytest.approx(0, abs=0.01)
    assert magnet.origin[1] == pytest.approx(0, abs=0.01)
