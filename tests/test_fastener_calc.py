"""Joint formulas against worked examples from outside, and the choice of hardware."""

from __future__ import annotations

import math

import pytest

from frccad.calc.fasteners import (
    Layer,
    bearing_strength,
    edge_limits,
    engagement_for,
    find_material,
    group_shear,
    is_plastic,
    is_polycarbonate,
    material_kind,
    pull_out,
    rivet_joint,
    screw_joint,
    screw_shear,
    screw_tension,
    seating_torque,
    torque_guide,
)
from frccad.catalog.registry import of_category
from frccad.parts.fasteners import BlindRivet, Nut, Screw
from frccad.select.fasteners import (
    NoFastenerError,
    choose_insert,
    choose_rivet,
    choose_rivet_nut,
    choose_washer,
    screw_for_nut,
    screw_for_thread,
)
from frccad.units import N_PER_LBF, inch, lbf, lbf_in
from frccad.values import MissingDataError, Status

QUARTER = inch(0.25)


@pytest.mark.parametrize(
    ("material", "engagement", "pounds"),
    [("6061-T6", 0.125, 506), ("6063-T5", 0.125, 293), ("6061-T6", 0.375, 1519)],
)
def test_pull_out_against_the_worked_values(material, engagement, pounds) -> None:
    """NASA RP-1228 formula worked by hand in docs/research/09: pi x 0.1697 x F_s x L / 3."""
    assert pull_out("10-32", inch(engagement), material).value == pytest.approx(lbf(pounds), rel=0.01)


def test_engagement_is_the_inverse_of_pull_out() -> None:
    load = pull_out("1/4-20", 7.0, "6061-T6").require("load")
    assert engagement_for("1/4-20", "6061-T6", load) == pytest.approx(7.0)


def test_threads_in_plastic_are_refused() -> None:
    with pytest.raises(ValueError, match="insert"):
        pull_out("10-32", 6, "PETG")


def test_torque_in_a_thin_wall_is_far_below_the_screw_rating() -> None:
    """By hand: half of 506 lb, less 35 percent scatter, is 187 lb. T = 0.2 x 187 x 0.190 = 7.1 in-lb."""
    s = Screw(length=inch(0.5))
    guide = torque_guide(s, engagement=inch(0.125), into="6061-T6")
    assert guide.torque == pytest.approx(lbf_in(7.1), rel=0.02)
    assert guide.high == pytest.approx(lbf(253), rel=0.01)  # never more than half the pull-out
    assert guide.high / guide.low == pytest.approx(1.35 / 0.65)
    assert "thread strength" in guide.limited_by
    assert guide.torque < seating_torque(s).require("torque") / 5
    assert "anywhere from" in guide.text()


def test_torque_wrench_narrows_the_spread() -> None:
    s = Screw(length=inch(0.5))
    feel = torque_guide(s, engagement=6.0, into="6061-T6")
    wrench = torque_guide(s, engagement=6.0, into="6061-T6", method="torque wrench")
    assert wrench.torque > feel.torque
    with pytest.raises(ValueError, match="method must be"):
        torque_guide(s, method="impact driver")
    with pytest.raises(ValueError, match="both engagement and into"):
        torque_guide(s, engagement=6.0)


def test_bolt_group_against_shigley_example_8_7() -> None:
    """16 kN at 425 mm from four bolts at (+-60, +-75). The book gives 21.0 kN on the worst bolts."""
    shear = group_shear([(-60, 75), (60, 75), (60, -75), (-60, -75)], (0, -16000), at=(425, 0))
    direct, r = 4000.0, math.hypot(60, 75)
    turning = 16000 * 425 / (4 * r)
    by_hand = math.hypot(direct + turning * 60 / r, turning * 75 / r)
    assert max(shear) == pytest.approx(by_hand)
    assert max(shear) == pytest.approx(21000, rel=0.03)


def test_bolt_group_needs_two_bolts_for_a_moment() -> None:
    assert group_shear([(0, 0), (10, 0)], (100, 0), at=(5, 0)) == pytest.approx([50, 50])
    with pytest.raises(ValueError, match="one fastener"):
        group_shear([(0, 0)], (0, 100), at=(50, 0))


def test_screw_strength_is_plausible_for_a_170_ksi_screw() -> None:
    """0.0200 in2 x 190 ksi = 3800 lb in tension, and 0.6 of that in shear."""
    s = Screw(length=inch(1))
    assert screw_tension(s).value == pytest.approx(lbf(3800), rel=0.03)
    assert screw_shear(s).value == pytest.approx(lbf(0.6 * 3800), rel=0.03)
    body = screw_shear(s, threads_in_shear=False).require("shear")
    assert body > screw_shear(s).require("shear")


def test_joint_names_the_weakest_part() -> None:
    plate = Layer("6061-T6", inch(0.125), edge=inch(0.5))
    joint = screw_joint(Screw(length=inch(0.5)), [plate], engagement=inch(0.125), into="6061-T6")
    assert "strips" in joint.tension_fails
    assert joint.status is Status.ESTIMATED
    assert joint.margin(tension=joint.tension / 3) == pytest.approx(3)
    assert joint.margin(shear=joint.shear / 2, tension=joint.tension / 2) == pytest.approx(1)
    rivets = rivet_joint(BlindRivet(part_number="M50347", stack=6), [plate, plate])
    assert rivets.shear < joint.shear
    assert "rivet shears" in rivets.shear_fails


def test_a_hole_near_an_edge_tears_out() -> None:
    far = bearing_strength(4.8, 3.2, "6061-T6", edge=20).require("load")
    near = bearing_strength(4.8, 3.2, "6061-T6", edge=5).require("load")
    assert near < far / 2
    with pytest.raises(ValueError, match="cracks"):
        bearing_strength(4.8, 3.2, "polycarbonate")


def test_materials_by_everyday_name() -> None:
    assert find_material("6061-T6").id.endswith("6061-t6")
    with pytest.raises(MissingDataError):
        find_material("unobtainium")
    assert is_polycarbonate("polycarbonate")
    assert not is_polycarbonate("PCTG-free aluminium")
    assert is_plastic("PETG")
    assert not is_plastic("6061-T6")
    assert not is_plastic("plain carbon steel")
    assert is_polycarbonate("Polymaker PolyMax PC")
    assert edge_limits("polycarbonate")[1] > edge_limits("6061-T6")[1]


@pytest.mark.parametrize(
    ("kind", "names"),
    [
        ("plastic", "polycarb,Lexan,PC-ABS,PET-CF,PLA+,PLA-CF,Onyx,NylonX,PPA-CF,PAHT-CF,TPU95A,PP,POM,PEI,"
         "PEEK,ABS,Carbon Fibre PLA,UHMW,maxcomposite-sheets"),
        ("metal", "6061,6061-T6,7075-T651,5052-H32,2024-T3,4130,steel,stainless,brass,aluminium"),
        ("wood", "plywood,Baltic birch,MDF"),
        ("composite", "carbon fiber,G10/FR4"),
        (None, "unobtainium,the grey stuff,"),
    ],
)  # fmt: skip
def test_what_a_material_is(kind, names) -> None:
    assert {n: material_kind(n) for n in names.split(",")} == dict.fromkeys(names.split(","), kind)


def test_every_material_in_the_catalog_is_recognised() -> None:
    for c in of_category("material", "sheet"):
        names = [c.id, c.name, *(c.text("aliases") or "").split("|")]
        assert not [n for n in names if n and material_kind(n) is None]


def test_a_material_nobody_knows_is_not_treated_as_metal() -> None:
    assert is_polycarbonate("polycarb")
    assert edge_limits("unobtainium") == edge_limits("polycarbonate")
    wide = choose_washer("10-32", "unobtainium")
    assert wide is not None
    assert wide.outer_diameter == pytest.approx(inch(0.625))
    assert choose_washer("10-32", "") is None  # a bought part: its maker chose the face


# Choosing ----------------------------------------------------------------------------------------------


@pytest.mark.parametrize("grip", [3.0, 6.35, 9.5, 12.7, 20.0, 31.75, 44.0])
def test_nut_gets_two_threads_and_no_more_than_one_step(grip) -> None:
    s = screw_for_nut(grip)
    past = s.length - grip - Nut().height
    assert past >= 2 * 25.4 / 32 - 1e-6
    shorter = [v for v in Screw.lengths("10-32") if v < s.length]
    if shorter:
        assert shorter[-1] - grip - Nut().height < 2 * 25.4 / 32


def test_too_long_a_joint_says_what_would_work() -> None:
    with pytest.raises(NoFastenerError, match="head='socket' is listed"):
        screw_for_nut(inch(1.25), head="button")


def test_blind_hole_is_never_bottomed() -> None:
    for grip in (2.0, 3.175, 5.0, 6.35):
        s = screw_for_thread(grip, 9.0, bottom=8.2)
        assert grip + 4 * 25.4 / 32 <= s.length <= grip + 8.2
    with pytest.raises(NoFastenerError, match="four threads"):
        screw_for_thread(5.0, 3.3, bottom=3.2)  # needs 8.2 mm; 5/16 in is 7.9 and 3/8 in is 9.5


def test_open_thread_is_used_fully() -> None:
    assert screw_for_thread(inch(0.125), inch(0.125)).length >= QUARTER


def test_rivets_follow_their_grip_ranges() -> None:
    for stack in (inch(0.1), inch(0.22), inch(0.3), inch(0.55)):
        low, high = choose_rivet(stack).grip
        assert low - 0.03 <= stack <= high + 1e-6
    with pytest.raises(NoFastenerError, match="fewer layers"):
        choose_rivet(inch(2))
    with pytest.raises(ValueError, match="body must be"):
        choose_rivet(5, body="plastic")


def test_rivet_nut_insert_and_washer() -> None:
    low, high = choose_rivet_nut(inch(0.125)).grip
    assert low <= inch(0.125) <= high
    with pytest.raises(NoFastenerError, match="Listed grips"):
        choose_rivet_nut(20)
    with pytest.raises(NoFastenerError, match="not M5"):
        choose_rivet_nut(3, thread="M5")
    assert choose_insert(30).length > choose_insert(7).length
    with pytest.raises(NoFastenerError, match="only"):
        choose_insert(3)
    wide = choose_washer("10-32", "polycarbonate")
    assert wide is not None
    assert wide.outer_diameter == pytest.approx(inch(0.625))
    assert choose_washer("10-32", "6061-T6") is None
    assert N_PER_LBF == pytest.approx(4.448, abs=0.001)
