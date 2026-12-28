"""Bearings: they come from the catalog, sit in their hole, and say when a size is not known."""

from __future__ import annotations

import pytest

from frccad.catalog.registry import CatalogError, catalog
from frccad.checks.interference import find_overlaps, intended_contacts
from frccad.core.assembly import Assembly
from frccad.core.frames import Frame
from frccad.core.interfaces import Bore, Profile, Shaft, check_fit
from frccad.core.part import LOD, Part, Representation
from frccad.parts.bearings import Bearing, half_hex_bearing
from frccad.parts.collars import BoreSize, Collar, Spacer, read_bore, same_bore
from frccad.parts.stock import HexShaft, Plate
from frccad.units import inch
from frccad.values import MissingDataError

HEX = "1/2 in hex"


def size_of(part: Part, interface: str) -> float:
    spec = part.interface(interface).spec
    assert isinstance(spec, (Bore, Shaft))
    return spec.size


@pytest.mark.parametrize(
    ("text", "profile", "size"),
    [
        ("1/2 in hex", Profile.HEX, 12.7),
        ("0.500 in hex", Profile.HEX, 12.7),
        ("3/8 in hex", Profile.HEX, 9.525),
        ("1/2 in rounded hex (13.75 mm)", Profile.ROUNDED_HEX, 12.7),
        ("13.75 mm round (rounded hex)", Profile.ROUND, 13.75),
        ("13.75 mm (1/2 in rounded hex)", Profile.ROUND, 13.75),
        ("8 mm keyed (NEO 1.1)", Profile.KEYED, 8.0),
        ("8 mm SplineXS (15T)", Profile.SPLINE, 8.0),
        ("8 mm (15T spline shaft)", Profile.ROUND, 8.0),
        ("1.125 in bearing", Profile.ROUND, 28.575),
        ("1-1/8 in round", Profile.ROUND, 28.575),
    ],
)
def test_bore_text_is_read_the_way_a_person_would(text, profile, size):
    bore = read_bore(text)
    assert (bore.profile, bore.size) == (profile, pytest.approx(size))


@pytest.mark.parametrize("text", ["plate", "hub", "3/8 or 1/2 in hex", "SplineXL"])
def test_a_bore_that_is_not_one_known_size_is_missing_data(text):
    with pytest.raises(MissingDataError):
        read_bore(text)


def test_the_same_bore_matches_however_it_is_written():
    assert same_bore("0.500 in hex", "1/2 in hex")
    assert same_bore("15T SplineXS", "8 mm 15T spline (NEO 2.0)")
    assert same_bore("3/8 in hex or 1/2 in hex", "1/2 in hex")
    assert not same_bore("1/2 in rounded hex", "1/2 in hex")
    assert not same_bore("8 mm keyed", "8 mm SplineXS")


def test_a_rounded_hex_needs_the_round_hole_of_its_corners():
    assert BoreSize(Profile.HEX, 12.7).envelope == pytest.approx(14.66, abs=0.01)
    assert read_bore("1/2 in rounded hex").envelope == pytest.approx(13.75)


def test_part_number_and_description_name_the_same_part():
    by_number = Bearing(component_id="rev.bearing", part_number="REV-21-1915-PK4")
    assert half_hex_bearing().key == by_number.key
    assert half_hex_bearing().order_number == "REV-21-1915-PK4"


def test_the_flanged_bearing_has_revs_outside_sizes():
    """Measured on REV's own STEP file: 28.575 body, 31.115 flange, 7.95 wide."""
    low, high = half_hex_bearing().bounds()
    assert high[0] - low[0] == pytest.approx(31.115, abs=0.05)
    assert high[2] - low[2] == pytest.approx(7.95, abs=0.05)
    assert size_of(half_hex_bearing(), "seat") == pytest.approx(28.575, abs=0.01)


def test_a_bearing_in_its_plate_on_its_shaft_touches_without_overlapping():
    a = Assembly("bearing test")
    plate = Plate(thickness=inch(0.25), size=(60, 60))
    bearing, shaft = half_hex_bearing(), HexShaft(length=50)
    plate.drill("top", 0, 0, bearing.housing_hole(), reason="bearing")
    p = a.add(plate, "plate", at=Frame.at(z=10))
    b = a.add(bearing, "bearing")
    a.mount(b["mount"], p["top"])
    s = a.add(shaft, "shaft")
    a.on_shaft(s["axis"], b["bore"], at=-20)
    assert find_overlaps(a.parts(), intended=intended_contacts(a)) == []
    top_of_plate = 10 + inch(0.25)
    assert a.locate(b).origin[2] < top_of_plate < a.locate(b).origin[2] + bearing.width
    assert all(j.fit().ok for j in a.joins)


def test_missing_width_is_an_error_and_not_a_guess():
    wcp = Bearing(component_id="wcp.bearing", bore=HEX, outside_diameter=inch(1.125))
    if wcp.number("width").known:
        pytest.skip("the catalog has WCP bearing widths now")
    with pytest.raises(MissingDataError, match="width"):
        wcp.interfaces()


def test_choosing_a_bearing_badly_explains_what_to_do():
    with pytest.raises(CatalogError, match="give outside_diameter"):
        Bearing(component_id="wcp.bearing", bore="0.500 in round", flanged=True)
    with pytest.raises(CatalogError, match="REV-21-1915-PK4"):
        Bearing(component_id="rev.bearing", bore="3/4 in hex")


def test_guessed_flanges_make_the_part_incomplete():
    for row in catalog()["rev.bearing"].record.options:
        part = Bearing(component_id="rev.bearing", part_number=row["part_number"])
        expected = Representation.INCOMPLETE if part.guesses() else Representation.SIMPLIFIED
        assert part.representation(LOD.MECHANICAL) is expected
        if part.flanged and row.get("flange_thickness_mm") is None:
            assert any("flange thickness" in g for g in part.guesses())


def test_a_round_bearing_does_not_take_sharp_hex():
    round_bearing = Bearing(component_id="rev.bearing", part_number="REV-21-1916-PK4")
    assert not check_fit(HexShaft(length=50).interface("axis"), round_bearing.interface("bore")).ok


def test_collars_and_spacers():
    collar = Collar(component_id="rev.half-hex-shaft-collar", part_number="REV-21-2900-PK4")
    low, high = collar.bounds()
    assert (high[0] - low[0], high[2]) == (pytest.approx(27.94, abs=0.05), pytest.approx(6.35))
    assert size_of(collar, "bore") == pytest.approx(12.7)
    quarter = Spacer(component_id="rev.half-hex-spacer", width=inch(0.25))
    assert quarter.key == Spacer(component_id="rev.half-hex-spacer", part_number=quarter.part_number).key
    with pytest.raises(CatalogError, match=r"0\.25 in wide"):
        Spacer(component_id="rev.half-hex-spacer", width=5.0)


@pytest.mark.parametrize(
    ("number", "body", "flange"),
    [
        ("REV-21-3900-PK8", 19.05, 21.59),
        ("REV-21-3902-PK8", 25.4, 27.94),
        ("REV-21-3903-PK8", 28.575, 31.115),
    ],
)
def test_revs_plastic_bushings_have_a_flange(number, body, flange):
    """Measured on REV's STEP files. The shop page does not mention the flange."""
    bushing = Bearing(component_id="rev.bearing", part_number=number)
    low, high = bushing.bounds()
    assert high[0] - low[0] == pytest.approx(flange, abs=0.01)
    assert size_of(bushing, "seat") == pytest.approx(body)
    assert "mount" in bushing.interfaces()


def test_a_bearing_sold_in_one_version_still_has_a_bore_and_a_flange():
    """AndyMark's FR8ZZ-HexHD: "1/2 in Hex ID, 1.125 in OD Shielded Flanged Bearing"."""
    bearing = Bearing(component_id="andymark.fr8zz-hexhd")
    assert bearing.flanged
    assert "mount" in bearing.interfaces()
    assert (bearing.bore_size.profile, bearing.bore_size.size) == (Profile.HEX, pytest.approx(12.7))
    assert any("flange diameter" in g for g in bearing.guesses())
    for wrong in ({"bore": "8 mm"}, {"flanged": False}):
        with pytest.raises(CatalogError, match="has no row"):
            Bearing(component_id="andymark.fr8zz-hexhd", **wrong)


def test_a_bearing_of_unknown_shape_says_so():
    """WCP lists X-Contact bearings by inside and outside diameter only."""
    turret = Bearing(component_id="wcp.x-contact-bearing", outside_diameter=inch(1.375))
    assert any("does not say whether it has one" in g for g in turret.guesses())
    assert turret.key == Bearing(component_id="wcp.x-contact-bearing", bore="1 in").key
    with pytest.raises(CatalogError, match="has no row"):
        Bearing(component_id="wcp.x-contact-bearing", bore="1 in", outside_diameter=inch(2.125))
