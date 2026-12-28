"""Screws, nuts, washers, rivets, inserts, rings, spacers and standoffs.

Expected numbers come from outside the code: ASME B18.3 and B1.1 tables, drill charts and maker catalogs.
"""

from __future__ import annotations

import math
import re

import pytest

from frccad.catalog.materials import density
from frccad.catalog.registry import component
from frccad.checks import manufacturing
from frccad.checks.manufacturing import drill_for
from frccad.core.part import LOD, Representation
from frccad.parts import fasteners as f
from frccad.parts.fasteners import (
    BlindRivet,
    HeatSetInsert,
    Nut,
    RetainingRing,
    RivetNut,
    Screw,
    ShoulderScrew,
    UnlistedLengthError,
    Washer,
    row_value,
    thread,
)
from frccad.parts.spacers import CrushBlock, Spacer, Standoff, TurnedSpacer, spacer
from frccad.parts.stock import HexShaft, RectTube
from frccad.select.fasteners import choose_rivet_nut
from frccad.units import inch
from frccad.values import MissingDataError


def test_10_32_has_the_drill_sizes_on_every_shop_chart() -> None:
    t = thread("10-32")
    assert t.major == pytest.approx(inch(0.190))
    assert t.pitch == pytest.approx(25.4 / 32)
    assert t.hole("close").diameter == pytest.approx(inch(0.196))  # #9, the team default
    assert t.hole("free").diameter == pytest.approx(inch(0.201))  # #7
    assert t.hole("tapped").diameter == pytest.approx(inch(0.159), abs=0.01)  # #21
    assert t.hole("tapped").thread == "10-32"
    assert t.hole("close").for_fastener == "10-32"
    assert t.stress_area == pytest.approx(0.0200 * 25.4**2, rel=0.01)  # ASME B1.1


# Typed in from the tap and clearance chart of LittleMachineShop.com, the lines for a 75 % thread:
# https://sherwingroup.itst.ucsb.edu/wp-content/uploads/2025/11/imperial-tap-sizes.pdf
# Page 82 of the Unbrako Engineering Guide has the same tap drills:
# https://unbrako.com/images/downloads/engguide.pdf
INCH_CHART = {  # major diameter and threads per inch, then name and size of the tap, close and free drill, in
    "4-40": (0.1120, 40, "#43", 0.0890, "#32", 0.1160, "#30", 0.1285),
    "6-32": (0.1380, 32, "#36", 0.1065, "#27", 0.1440, "#25", 0.1495),
    "8-32": (0.1640, 32, "#29", 0.1360, "#18", 0.1695, "#16", 0.1770),
    "10-24": (0.1900, 24, "#25", 0.1495, "#9", 0.1960, "#7", 0.2010),
    "10-32": (0.1900, 32, "#21", 0.1590, "#9", 0.1960, "#7", 0.2010),
    "1/4-20": (0.2500, 20, "#7", 0.2010, "F", 0.2570, "H", 0.2660),
    "1/4-28": (0.2500, 28, "#3", 0.2130, "F", 0.2570, "H", 0.2660),
    "5/16-18": (0.3125, 18, "F", 0.2570, "P", 0.3230, "Q", 0.3320),
    "3/8-16": (0.3750, 16, "5/16 in", 0.3125, "W", 0.3860, "X", 0.3970),
}
# Pitch and tap drill are from the metric page of the University of Florida's chart, 75 % thread:
# https://web.mae.ufl.edu/designlab/Lab%20Assignments/EML2322L%20Tap%20Drill%20Chart.pdf
# The holes are ISO 273, close and normal, as printed by Albany County Fasteners:
# https://www.albanycountyfasteners.com/media/6b/b8/g0/1764944339/clearance-hole-chart.pdf
METRIC_CHART = {  # pitch, tap drill, close and normal hole, mm
    "M2": (0.4, 1.6, 2.2, 2.4),
    "M2.5": (0.45, 2.05, 2.7, 2.9),
    "M3": (0.5, 2.5, 3.2, 3.4),
    "M4": (0.7, 3.3, 4.3, 4.5),
    "M5": (0.8, 4.2, 5.3, 5.5),
    "M6": (1.0, 5.0, 6.4, 6.6),
    "M8": (1.25, 6.8, 8.4, 9.0),
}


def test_every_inch_thread_has_the_drills_of_a_published_chart() -> None:
    assert {t.name for t in f.all_threads() if not t.is_metric} == set(INCH_CHART)
    for name, (major, per_inch, *drills) in INCH_CHART.items():
        t = thread(name)
        assert (t.major, t.pitch) == pytest.approx((inch(major), 25.4 / per_inch)), name
        sizes = [t.hole(fit).diameter for fit in ("tapped", "close", "free")]
        assert sizes == pytest.approx([inch(d) for d in drills[1::2]], abs=1e-6), name
        # A card names the drill, and that is what a student takes from the index.
        assert [drill_for(d).name for d in sizes] == drills[::2], name
        # The checks read the same table a second time.
        c = manufacturing.thread(name)
        same = [t.major, t.pitch, *sizes]
        assert [c.major, c.pitch, c.tap_drill, c.close_hole, c.free_hole] == pytest.approx(same), name


def test_every_metric_thread_has_the_drills_of_a_published_chart() -> None:
    assert {t.name for t in f.all_threads() if t.is_metric} == set(METRIC_CHART)
    for name, (pitch, *drills) in METRIC_CHART.items():
        t = thread(name)
        assert (t.major, t.pitch) == (float(name[1:]), pitch), name
        assert [t.hole(fit).diameter for fit in ("tapped", "close", "free")] == drills, name
        c = manufacturing.thread(name)
        assert [c.major, c.pitch, c.tap_drill, c.close_hole, c.free_hole] == [t.major, t.pitch, *drills]


@pytest.mark.parametrize("t", f.all_threads(), ids=lambda t: t.name)
def test_holes_of_a_thread_make_sense_together(t) -> None:
    """Rules of thumb that hold for every size, so that a slip in a chart or in a copy of it shows."""
    assert t.tap_drill == pytest.approx(t.major - t.pitch, abs=0.1)  # leaves about 75 % of the thread
    assert t.major + 0.09 < t.close < t.free < 1.21 * t.major
    # The area of a rod as strong as the screw, by ASME B1.1 in inches and ISO 898-1 in mm.
    k = 0.9382 if t.is_metric else 0.9743
    assert t.stress_area == pytest.approx(math.pi / 4 * (t.major - k * t.pitch) ** 2, rel=0.01)
    assert t.pitch_diameter == pytest.approx(t.major - 0.6495 * t.pitch, abs=0.003)
    # What the thread holds in 6061-T6 for each mm of depth: a third of the cylinder at the pitch diameter, at
    # 0.6 of the 38 ksi (262 MPa) that the alloy pulls. This is the form of NASA RP-1228.
    holds = manufacturing.thread(t.name).pullout_6061
    if not t.is_metric:
        assert holds == pytest.approx(math.pi * t.pitch_diameter / 3 * 0.6 * 262, rel=0.001)


# Typed in from the column "Rec. Hole" for Series 19 and 29 on page 8 of Spirol's design guide, inches and mm:
# https://uk.spirol.com/assets/files/ins-threaded-inserts-design-guide-uk.pdf
SPIROL_HOLES = {
    "2-56": (0.126, 3.20), "4-40": (0.157, 3.99), "6-32": (0.188, 4.78), "8-32": (0.221, 5.61),
    "10-32": (0.252, 6.40), "1/4-20": (0.315, 8.00), "5/16-18": (0.377, 9.58),
}  # fmt: skip
# Typed in from the table "Hole diameter D3" of CNC Kitchen's inserts, mm:
# https://www.3djake.com/cnc-kitchen/threaded-inserts-set-standard
CNC_KITCHEN_HOLES = {
    "M2": 3.2, "M2.5": 4.0, "M3": 4.0, "M3-short": 4.0, "M4": 5.6, "M5": 6.4, "M6": 8.0, "M8": 9.7,
    "1/4-20": 8.0,
}  # fmt: skip


def test_the_printed_hole_of_every_insert_is_the_one_its_maker_gives() -> None:
    rows = component("spirol.heat-set-insert-straight").record.options
    assert {r["thread_inch"]: (r["hole_dia_in"], r["hole_dia_mm"]) for r in rows} == SPIROL_HOLES
    rows = component("cnc-kitchen.heat-set-insert").record.options
    assert {r["thread"]: r["hole_dia_mm"] for r in rows} == CNC_KITCHEN_HOLES
    assert HeatSetInsert(length=inch(0.25)).hole.diameter == pytest.approx(inch(0.252))
    assert HeatSetInsert(thread="M3", length=5.7).hole.diameter == 4.0


def test_the_hole_of_every_blind_rivet_is_the_one_its_maker_gives() -> None:
    """The columns "Drill No. and Hole Size", the same for steel and aluminium, in Marson's catalog.

    https://mm.digikey.com/Volume0/opasdata/d220001/medias/docus/5880/a3862.pdf
    """
    marson = {
        "1/8": ("#30", 0.129, 0.133), "5/32": ("#20", 0.160, 0.164), "3/16": ("#11", 0.192, 0.196),
    }  # fmt: skip
    for family in f.RIVETS.values():
        rows = component(family).record.options
        found = {(r["diameter"], r["drill"], r["hole_min_in"], r["hole_max_in"]) for r in rows}
        assert found == {(size, *hole) for size, hole in marson.items()}, family


# Typed in from the column "Drill Bit Size" of McMaster-Carr's pages of rivet nuts, 10-32 and 1/4-20:
# https://www.mcmaster.com/products/rivet-nuts/thread-size~10-32/
# https://www.mcmaster.com/products/rivet-nuts/thread-size~1-4-20/
RIVET_NUT_DRILLS = {
    "mcmaster.rivet-nut-10-32": {
        "94020A335": "19/64", "94020A339": "19/64", "95105A135": "19/64", "95105A139": "19/64",
        "93482A651": "1/4", "93482A661": "1/4", "93482A671": "1/4", "98560A562": "9/32",
    },
    "mcmaster.rivet-nut-1-4-20": {"94020A343": "25/64", "94020A347": "25/64", "93482A681": "Q"},
}  # fmt: skip


def test_the_drill_of_every_rivet_nut_is_the_one_its_maker_gives() -> None:
    # That the name of a drill and its size agree is tested for the whole catalog, in test_catalog.py.
    for family, drills in RIVET_NUT_DRILLS.items():
        assert {r["part_number"]: r["drill"] for r in component(family).record.options} == drills, family


@pytest.mark.parametrize("name", ["#10-32", "10-32 UNF", " 10-32 "])
def test_people_write_threads_in_many_ways(name) -> None:
    assert thread(name).name == "10-32"


def test_metric_pitch_must_be_the_listed_one() -> None:
    assert thread("M5x0.8").name == "M5"
    with pytest.raises(MissingDataError, match="coarse pitch"):
        thread("M5x0.5")


def test_10_24_uses_the_drill_that_leaves_enough_thread() -> None:
    """The thread of a standard 1/4 in shoulder screw. Unbrako prints a stress area of 0.0175 in2."""
    t = thread("10-24")
    assert t.major == pytest.approx(inch(0.190))
    assert t.stress_area == pytest.approx(0.0175 * 25.4**2, rel=0.01)
    assert t.hole("close").diameter == pytest.approx(inch(0.196))
    assert t.hole("tapped").diameter == pytest.approx(inch(0.1495))  # #25, not the #22 of one shop chart


def test_a_thread_outside_the_table_has_no_guessed_tap_drill() -> None:
    with pytest.raises(MissingDataError, match="tapped hole size"):
        thread("12-24").hole("tapped")


def test_unknown_thread_says_how_to_write_one() -> None:
    with pytest.raises(MissingDataError, match="write it like"):
        thread("ten thirty-two")


def test_socket_head_screw_matches_asme_b18_3() -> None:
    s = Screw(length=inch(0.75))
    assert s.head_diameter == pytest.approx(inch(0.312))
    assert s.head_height == pytest.approx(inch(0.190))
    assert s.key_size == pytest.approx(inch(5 / 32), abs=0.02)
    low, high = s.bounds()
    assert low[2] == pytest.approx(-s.head_height)
    assert high[2] == pytest.approx(inch(0.75))
    assert s.description == "10-32 x 3/4 in socket head screw"


def test_length_of_a_flat_head_includes_the_head() -> None:
    s = Screw(length=inch(0.75), head="flat")
    low, high = s.bounds()
    assert (low[2], high[2]) == pytest.approx((0.0, inch(0.75)))


def test_only_listed_lengths_can_be_made() -> None:
    with pytest.raises(UnlistedLengthError, match=r"not listed at 1\.100 in.*1, 1-1/4"):
        Screw(length=inch(1.1))
    with pytest.raises(UnlistedLengthError):
        Screw(length=inch(1.25), head="button")  # 10-32 button heads stop at 1 in


def test_a_length_in_mm_and_in_inches_is_one_part() -> None:
    assert Screw(length=19.05).key == Screw(length=19.0500001).key == Screw(length=inch(0.75)).key


def test_long_screws_are_not_threaded_to_the_head() -> None:
    assert Screw(length=inch(0.5)).thread_start == 0
    assert Screw(length=inch(2)).thread_start == pytest.approx(inch(2 - 0.875))  # Unbrako LT


@pytest.mark.parametrize(
    ("size", "head", "length", "start"),
    [
        ("M5", "socket", 25, 0),  # Unbrako US Product Guide p. 19: threaded to the head
        ("M5", "socket", 30, 8),  # p. 18: LG 8
        ("M6", "socket", 35, 11),
        ("M3", "socket", 25, 7),  # p. 18 says 7 and p. 19 says fully threaded: the worse one counts
        ("M8", "socket", 40, 12),
        ("M4", "flat", 30, 0),  # p. 42
        ("M4", "flat", 35, 15),  # p. 41: LG 15
        ("10-32", "flat", inch(1.5), inch(0.62)),  # p. 44
        ("M8", "button", 40, 0),  # p. 49: all supplied with full thread
        ("10-32", "shaft_end", inch(3.75), inch(2.75)),  # REV-21-3741.STEP: 1 in of thread
    ],
)
def test_where_the_thread_starts(size, head, length, start) -> None:
    s = Screw(thread=size, head=head, length=length)
    assert s.thread_start == pytest.approx(start, abs=0.15)
    assert s.shank_end == s.thread_start


def test_a_neck_is_not_a_shank() -> None:
    s = Screw(head="shaft_end", length=inch(0.5))  # REV-21-2805.STEP: thread from 2.1 mm, 3.81 mm neck above
    assert s.thread_start == pytest.approx(2.1)
    assert s.shank_end == 0


def test_unknown_thread_length_is_not_called_full() -> None:
    with pytest.raises(MissingDataError, match="thread_length"):
        _ = Screw(head="shaft_end", length=inch(1.25)).thread_start  # REV's file shows no start


def test_the_rivet_nut_docstring_runs() -> None:
    call = re.search(r"``(frccad\.select\.fasteners\.)(choose_rivet_nut\(.*?\))``", RivetNut.__doc__ or "")
    assert call is not None
    nut = eval(call[2], {"choose_rivet_nut": choose_rivet_nut, "wall": inch(0.125)})
    assert isinstance(nut, RivetNut)
    assert nut.thread == "10-32"


def test_holes_of_a_crush_block_are_bores() -> None:
    block = CrushBlock(length=30, width=20, height=40)
    block.drill("left", 10, 5, thread("10-32").hole("close"))
    bore = block.interface("bore_1")
    assert bore.frame.origin == pytest.approx((10, 10, -5))  # y on the left face points down
    assert bore.frame.z_axis == pytest.approx((0, -1, 0))
    assert bore.spec.length == 20


def test_instructions_do_not_change_what_is_ordered() -> None:
    assert Screw(length=inch(1), threadlocker=True, reason="x").key == Screw(length=inch(1)).key


def test_missing_screw_families_are_named() -> None:
    with pytest.raises(MissingDataError, match="stainless button"):
        Screw(length=inch(1), head="button", material="stainless")
    with pytest.raises(MissingDataError, match="10-32 only"):
        Screw(length=inch(0.5), head="shaft_end", thread="1/4-20")
    assert not Screw(length=inch(1), material="stainless").length_is_listed


def test_shoulder_screw_has_its_own_thread() -> None:
    s = ShoulderScrew(shoulder="1/4", length=inch(0.5))
    assert s.thread == "10-24"
    assert s.shank_diameter == pytest.approx(inch(0.248), abs=0.05)
    assert s.tip > s.length == s.thread_start
    with pytest.raises(UnlistedLengthError):
        ShoulderScrew(length=inch(0.55))
    with pytest.raises(MissingDataError):
        _ = ShoulderScrew(length=inch(0.375), maker="wcp").head_diameter


def test_nuts_and_washers() -> None:
    nut = Nut()
    assert nut.across_flats == pytest.approx(inch(0.375), abs=0.05)
    assert Nut(style="plain").height < nut.height
    assert nut.bounds()[0][2] == pytest.approx(0)
    assert Nut(style="flange").widest > nut.across_flats
    wide, narrow = Washer(style="large"), Washer(style="small")
    assert wide.outer_diameter == pytest.approx(inch(0.625))
    assert narrow.outer_diameter == pytest.approx(inch(0.375))
    with pytest.raises(MissingDataError, match="only #10"):
        Washer(thread="M5", style="large")
    with pytest.raises(MissingDataError, match="flange nut in metric"):
        Nut(thread="M5", style="flange")


def test_mass_uses_steel_from_the_catalog_or_stays_unknown() -> None:
    """Unbrako prints 9.20 lb for 1000 screws of 10-32 x 1 in."""
    mass = Screw(length=inch(1)).mass()
    if density(f.STEEL).value is None:
        assert mass.value is None
        assert "density" in mass.note
    else:
        assert mass.value == pytest.approx(9.20 * 0.45359237 / 1000, rel=0.20)


def test_a_rivet_says_what_is_only_drawn() -> None:
    r = BlindRivet(part_number="M50347", stack=5.0)
    assert r.diameter == pytest.approx(inch(3 / 16))
    assert r.grip == pytest.approx((inch(0.126), inch(0.250)))
    assert r.representation(LOD.MECHANICAL) is Representation.INCOMPLETE
    assert r.bounds()[1][2] > 5.0  # the formed end stands out behind the stack
    with pytest.raises(ValueError, match="choose_rivet"):
        BlindRivet(stack=5.0)


def test_rivet_nut_and_insert_carry_their_own_hole() -> None:
    n = RivetNut(part_number="94020A335", stack=inch(0.125))
    assert n.thread == "10-32"
    assert n.hole.diameter > thread("10-32").major
    i = HeatSetInsert(thread="10-32", length=inch(0.25))
    assert i.hole.depth == pytest.approx(inch(0.25) + 2 * 25.4 / 32)  # Spirol: two pitches deeper
    assert i.boss_diameter > i.outside_diameter
    with pytest.raises(UnlistedLengthError):
        HeatSetInsert(length=5.0)


def test_retaining_ring_makes_its_own_groove() -> None:
    ring = RetainingRing(shaft_diameter=inch(0.5))
    groove = ring.groove(at=10)
    assert groove.at == 10
    assert ring.thickness < groove.width < 2 * ring.thickness
    assert groove.diameter < inch(0.5) < ring.clearance_diameter < ring.fitting_diameter
    shaft = HexShaft(length=50, grooves=(groove,))
    assert shaft.shape().is_valid
    with pytest.raises(MissingDataError, match="listed"):
        RetainingRing(shaft_diameter=11.1)


# Typed in from page 20 of Rotor Clip's catalog, in inches: shaft diameter Ds, groove diameter Dg and width W.
# https://www.rotorclip.com/wp-content/uploads/2023/06/sh.pdf
ROTOR_CLIP_GROOVES = {
    "SH-25": (0.250, 0.230, 0.029), "SH-31": (0.312, 0.290, 0.029), "SH-37": (0.375, 0.352, 0.029),
    "SH-50": (0.500, 0.468, 0.039), "SH-55": (0.551, 0.519, 0.039), "SH-62": (0.625, 0.588, 0.039),
    "SH-75": (0.750, 0.704, 0.046), "SH-87": (0.875, 0.821, 0.046),
}  # fmt: skip


def test_the_groove_of_every_ring_is_the_one_its_maker_gives() -> None:
    rows = component(RetainingRing.component_id).record.options
    assert {r["ring_no"] for r in rows} == set(ROTOR_CLIP_GROOVES)
    for name, (shaft, diameter, width) in ROTOR_CLIP_GROOVES.items():
        ring = RetainingRing(shaft_diameter=inch(shaft))
        assert ring.order_number == name
        groove = ring.groove(at=10)
        assert (groove.diameter, groove.width) == pytest.approx((inch(diameter), inch(width))), name


def test_spacer_is_stocked_or_turned() -> None:
    stocked, turned = spacer(inch(0.75)), spacer(inch(0.83))
    assert isinstance(stocked, Spacer)
    assert isinstance(turned, TurnedSpacer)
    assert stocked.inside_diameter == pytest.approx(inch(0.196))
    assert turned.shape().volume == pytest.approx(
        math.pi / 4 * (0.375**2 - 0.196**2) * 0.83 * 25.4**3, rel=1e-3
    )
    quarter = spacer(inch(0.75), "1/4-20")
    assert isinstance(quarter, TurnedSpacer)
    assert quarter.outside_diameter - quarter.bore > 2 * inch(0.08)
    with pytest.raises(UnlistedLengthError, match="have one turned"):
        Spacer(length=20.0)
    with pytest.raises(ValueError, match="filament"):
        TurnedSpacer(length=5, bore=5, printed=True)


def test_standoff_ends_are_threaded_and_do_not_meet() -> None:
    s = Standoff(length=inch(1.5))
    for end in ("start", "end"):
        hole = s.interface(end).spec.hole
        assert hole.thread == "10-32"
        assert hole.depth <= s.length / 2
    with pytest.raises(UnlistedLengthError):
        Standoff(length=inch(1.6))


def test_crush_block_slides_into_the_tube() -> None:
    tube = RectTube(length=300)
    block = CrushBlock.inside(tube, length=20)
    assert 0.1 < inch(0.75) - block.width < 1.0
    assert 0.1 < inch(1.75) - block.height < 1.0
    assert block.origin.value == "printed"


@pytest.mark.parametrize(
    ("row", "expected"),
    [({"a_in": 1}, 25.4), ({"a_mm": 3}, 3), ({"a": {"value": 2, "unit": "in"}}, 50.8), ({"a_kn": 2}, 2000)],
)
def test_rows_are_read_in_any_unit(row, expected) -> None:
    assert row_value(row, "test", "b", "a") == pytest.approx(expected)
    with pytest.raises(MissingDataError, match="test: c"):
        row_value(row, "test", "c")


# Brighton-Best 2010 catalog, "Weight/M" columns for 10-32, read as pounds per 1000. A carton of 2,500
# 10-32 x 7/8 screws weighs 22.38 lb with its box, which agrees with pounds.
WEIGHT_LB_PER_1000 = {
    "socket": {0.375: 5.04, 0.5: 5.79, 0.75: 7.29, 1.0: 8.82, 1.25: 10.62, 2.0: 17.64, 2.5: 21.67},
    "button": {0.375: 4.29, 0.5: 4.91, 0.75: 6.35, 1.0: 7.59},
}


@pytest.mark.parametrize("head", ["socket", "button"])
def test_screw_masses_agree_with_a_makers_weight_table(head) -> None:
    for length, pounds in WEIGHT_LB_PER_1000[head].items():
        ours = Screw(thread="10-32", length=inch(length), head=head).mass().require("mass")
        assert ours * 1000 / 0.45359237 == pytest.approx(pounds, rel=0.2), length


def test_a_rivet_is_lighter_than_its_share_of_a_full_carton() -> None:
    """4,000 rivets for 1/4 in of grip weigh 11.92 lb with box and mandrels (Fastener SuperStore)."""
    aluminum = BlindRivet(component_id="marson.blind-rivet-aluminum", part_number="M50247", stack=inch(0.25))
    grams = aluminum.mass().require("mass") * 1000
    assert 0.5 * 1.35 < grams < 1.35
    steel = BlindRivet(part_number="M50347", stack=inch(0.25)).mass().require("mass") * 1000
    assert grams < steel < 2 * grams
