"""Wheels, hubs, roller tube and sleeves: catalog data turned into parts that fit together."""

import math

import pytest

from frccad.calc.flywheel import inertia_of
from frccad.catalog.registry import CatalogError, component
from frccad.checks.interference import find_overlaps
from frccad.core.assembly import Assembly
from frccad.core.frames import Frame
from frccad.core.interfaces import HolePattern, check_fit
from frccad.parts.rollers import RollerHub, RollerTube, SiliconeSleeve, find_tubes
from frccad.parts.stock import HexShaft
from frccad.parts.wheels import KINDS, Wheel, WheelHub, find_wheels
from frccad.units import inch
from frccad.values import MissingDataError, Status


def compliant(width: float | None = None) -> Wheel:
    """A 3 in wheel with a MAXSpline bore."""
    return Wheel(component_id="rev.compliant-wheels", part_number="REV-21-2452", width=width)


def shaft() -> HexShaft:
    return HexShaft(length=200)


def test_a_wheel_is_found_by_what_it_is():
    found = find_wheels(kind="compliant", diameter=inch(2), bore="1/2 in hex", durometer="30A")
    assert {"REV-21-2029-PK4", "TTB-0032"} <= {w.part_number for w in found}
    assert all(w.durometer == "30A" and w.diameter == pytest.approx(inch(2)) for w in found)
    assert all(check_fit(w.interface("bore"), shaft().interface("axis")).ok for w in found)
    assert find_wheels(diameter=inch(17)) == []
    with pytest.raises(ValueError, match="choose from"):
        find_wheels(kind="square")


@pytest.mark.parametrize("component_id", KINDS)
def test_every_family_gives_wheels_or_says_what_is_missing(component_id):
    wheels = [w for w in find_wheels(kind=KINDS[component_id]) if w.component_id == component_id]
    assert wheels
    for wheel in wheels:
        assert wheel.diameter > 0
        assert wheel.max_speed().known or wheel.max_speed().note
        assert not wheel.stiffness().known
        if wheel.width is None:
            with pytest.raises(MissingDataError, match="width"):
                wheel.interfaces()
        else:
            assert {"start", "end"} <= set(wheel.interfaces())


def test_wheel_shape_has_the_right_size_and_bore():
    wheel = Wheel(component_id="wcp.stainless-flywheel")
    box = wheel.shape().bounding_box()
    assert box.max.X == pytest.approx(wheel.diameter / 2, abs=1e-3)
    assert (box.min.Z, box.max.Z) == pytest.approx((0, wheel.length), abs=1e-6)
    solid = math.pi / 4 * wheel.diameter**2 * wheel.length
    hexagon = math.sqrt(3) / 2 * inch(0.5) ** 2 * wheel.length
    assert wheel.shape().volume == pytest.approx(solid - hexagon, rel=1e-4)


def test_cone_wheel_is_bigger_at_its_start():
    cone = Wheel(component_id="rev.cone-wheels", part_number="REV-21-6563")
    assert cone.diameter == pytest.approx(inch(3))
    assert cone.shape().center().Z < cone.length / 2


def test_published_inertia_is_used_and_the_rest_is_estimated():
    brass = Wheel(component_id="sds.4in-brass-flywheel")
    assert brass.inertia() == brass.component.value("moment_of_inertia")
    # The maker's figure must be near a plain disc of the same mass, or a unit was misread.
    disc = brass.mass().require("mass") * (brass.diameter / 2000) ** 2 / 2
    assert brass.inertia().require("inertia") == pytest.approx(disc, rel=0.4)
    soft = compliant()
    assert soft.inertia().status is Status.ESTIMATED
    assert 0 < soft.inertia().require("J") < soft.mass().require("m") * (soft.diameter / 2000) ** 2
    assert not Wheel(component_id="wcp.colson-wheels", size="4 in").inertia().known


def test_estimated_inertia_agrees_with_the_solid_model():
    for wheel in (
        Wheel(component_id="rev.omni-wheels", part_number="REV-21-2474"),
        Wheel(component_id="rev.cone-wheels", part_number="REV-21-6563"),
    ):
        body = wheel.shape()
        per_mass = body.matrix_of_inertia[2][2] / body.volume * 1e-6
        expected = wheel.mass().require("mass") * per_mass
        assert wheel.inertia().require("inertia") == pytest.approx(expected, rel=1e-4)


def test_the_lowest_of_a_range_of_speed_limits_counts():
    wheel = Wheel(component_id="ttb.solid-urethane-wheels", part_number="TTB-0334")
    listed = wheel.component.record.values["max_speed"].value
    assert isinstance(listed, list)
    assert wheel.max_speed().value == min(listed)
    assert not compliant().max_speed().known


def test_a_stretchy_bore_fits_the_shaft_it_is_pulled_onto():
    loose = Wheel(component_id="ttb.squish-wheels", part_number="TTB-0032")
    pulled = Wheel(component_id="ttb.squish-wheels", part_number="TTB-0032", bore="1/2 in hex")
    assert loose.bore_size.size < inch(0.4)
    assert pulled.bore_size.size == pytest.approx(inch(0.5))
    with pytest.raises(CatalogError, match="bore"):
        _ = Wheel(
            component_id="ttb.solid-urethane-wheels", part_number="TTB-0334", bore="3/8 in hex"
        ).bore_size


def test_mistakes_get_a_useful_answer():
    with pytest.raises(CatalogError, match="REV-21-2029-PK4"):
        Wheel(component_id="rev.compliant-wheels")
    with pytest.raises(CatalogError, match="not a wheel"):
        Wheel(component_id="rev.neo-vortex")
    with pytest.raises(CatalogError, match="durometer="):
        Wheel(component_id="wcp.flex-wheels", size="Solid core 2 in narrow")
    with pytest.raises(CatalogError, match="in wide, not"):
        compliant(width=inch(3))
    with pytest.raises(CatalogError, match="choose from"):
        WheelHub(part_number="REV-0")


def test_a_width_given_by_the_design_is_reported():
    wheel = Wheel(component_id="wcp.colson-wheels", size="4 in", width=inch(1.5))
    assert wheel.length == inch(1.5)
    assert "width" in wheel.guesses()[0]


def test_the_same_wheel_found_two_ways_is_the_same_part():
    a = compliant()
    b = next(w for w in find_wheels(bore="MAXSpline") if w.part_number == a.part_number)
    assert a.key == b.key


def test_bolt_circle_is_only_given_for_its_own_wheel_size():
    four = Wheel(component_id="rev.traction-wheels", part_number="REV-21-3280")
    three = Wheel(component_id="rev.traction-wheels", part_number="REV-21-2423")
    pattern = four.interface("mount").spec
    assert isinstance(pattern, HolePattern)
    record = next(i for i in four.component.record.interfaces if i.kind == "bolt_circle")
    assert len(pattern.points) == record.count
    assert "mount" not in three.interfaces()


def test_maxspline_wheel_on_hubs_on_hex_shaft_without_overlap():
    a = Assembly("wheel on hubs")
    s = a.add(shaft(), "shaft", at=Frame.identity())
    wheel, hub = compliant(), WheelHub(part_number="REV-21-2037-PK2")
    w = a.add(wheel, "wheel")
    joins = [
        a.on_shaft(w["bore"], s["axis"], at=50),
        a.on_shaft(a.add(hub, "near")["spline"], w["bore"]),
        a.on_shaft(a.add(hub, "far")["spline"], w["bore"], at=wheel.length, flip=True),
    ]
    assert not joins[0].fit().ok  # the wheel alone does not fit hex: that is what the hubs are for
    assert all(j.fit().ok for j in joins[1:])
    assert not find_overlaps(a.parts())
    frames = {p.path: p.frame for p in a.parts()}
    assert frames["near"].origin[2] == pytest.approx(50)
    assert frames["far"].origin[2] == pytest.approx(50 + wheel.length)


# Rollers ----------------------------------------------------------------------------------------------


def test_tube_is_chosen_by_size():
    assert find_tubes(outside_diameter=inch(1.25), material="polycarbonate")
    tube = RollerTube(
        stock_id="wcp.aluminium-roller-tube",
        outside_diameter=inch(1.25),
        inside_diameter=inch(1.125),
        length=200,
    )
    assert tube.stock()["material"] == "6061-T6"
    with pytest.raises(CatalogError, match="give both diameters"):
        RollerTube(stock_id="wcp.aluminium-roller-tube", length=200)
    with pytest.raises(CatalogError, match="not roller tube"):
        RollerTube(stock_id="rev.neo-vortex", length=200)
    with pytest.raises(ValueError, match="sold"):
        RollerTube(stock_id="ttb.polycarbonate-tube", length=inch(40))


def test_tube_mass_is_a_share_of_the_full_length():
    stock = component("ttb.polycarbonate-tube")
    half = RollerTube(stock_id=stock.id, length=stock.get("length") / 2)
    assert half.mass_properties().mass.require("mass") == pytest.approx(stock.get("mass") / 2, rel=1e-6)
    # Thin tube: J is close to m r^2 at the mean radius.
    r = (half.outside_diameter + half.inside_diameter) / 4000
    assert inertia_of(half).require("J") == pytest.approx(stock.get("mass") / 2 * r**2, rel=0.01)


def test_a_screw_hole_goes_through_one_wall_only():
    tube = RollerTube(stock_id="ttb.polycarbonate-tube", length=100)
    whole = tube.shape().volume
    tube.drill("side0", 10, 0, 5.0, through="wall")
    drilled = RollerTube(stock_id="ttb.polycarbonate-tube", length=100)
    drilled.drill("side0", 10, 0, 5.0)
    wall = (tube.outside_diameter - tube.inside_diameter) / 2
    plug = math.pi / 4 * 25 * wall
    assert whole - tube.shape().volume == pytest.approx(plug, rel=0.05)
    assert whole - drilled.shape().volume == pytest.approx(2 * plug, rel=0.05)


def test_live_roller_goes_together_without_overlap():
    a = Assembly("roller")
    tube, hub = RollerTube(stock_id="ttb.polycarbonate-tube", length=200), RollerHub()
    t = a.add(tube, "tube", at=Frame.identity())
    sleeve = SiliconeSleeve(over=tube.outside_diameter, length=120)
    joins = [
        a.on_shaft(a.add(hub, "start")["plug"], t["bore"]),
        a.on_shaft(a.add(hub, "end")["plug"], t["bore"], at=tube.length, flip=True),
        a.on_shaft(a.add(sleeve, "grip")["bore"], t["axis"], at=40),
        a.on_shaft(a.add(HexShaft(length=260), "shaft")["axis"], t["axis"], at=-30),
    ]
    assert all(j.fit().ok for j in joins)
    assert not find_overlaps(a.parts())
    flange = next(p for p in a.parts() if p.path == "start").frame
    assert flange.origin[2] < 0  # the flange stays outside the tube
    assert -flange.origin[2] == pytest.approx(inch(0.708 - 0.625))  # both are on the maker's drawing
    assert "13/64" in hub.held_by
    assert "mark them from the hub" in hub.fitting


def test_hub_mass_is_what_that_much_aluminium_can_weigh():
    """The drawing's 0.25 lb is over three times as heavy as a solid slug of this size, so it is not used."""
    hub = RollerHub()
    slug = math.pi / 4 * inch(1.25) ** 2 * hub.length * 2.7e-6  # kg
    assert 0.3 * slug < hub.mass().require("mass") < slug < hub.component.get("mass") / 2
    assert hub.mass().status is Status.ESTIMATED
    assert hub.inertia().known


def test_sleeve_keeps_its_volume_when_stretched():
    sleeve = SiliconeSleeve(over=inch(1.25), length=100)
    wall = component("wcp.silicone-tube").get("wall")
    assert sleeve.free_inside == pytest.approx(inch(1.125))
    # Mid-wall length around, times wall, times length, before and after. The mid-wall circle stretches less
    # than the inside, so the two agree only to about 1 %.
    before = math.pi * (sleeve.free_inside + wall) * wall * sleeve.cut_length
    after = math.pi * (sleeve.over + sleeve.wall) * sleeve.wall * sleeve.length
    assert after == pytest.approx(before, rel=0.01)
    assert sleeve.cut_length > sleeve.length
    assert not sleeve.inertia().known
    with pytest.raises(CatalogError, match="small enough"):
        SiliconeSleeve(over=2.0, length=100)
