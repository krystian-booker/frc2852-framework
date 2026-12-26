"""fasten(), rivet() and mount_and_fasten(): what they drill, choose and place, and what they refuse.

Positions and stacks are worked out by hand from the sizes of the tubes and plates.
"""

from __future__ import annotations

import numpy as np
import pytest

from frccad.checks.context import Context
from frccad.checks.findings import run_checks
from frccad.checks.interference import find_overlaps, intended_contacts
from frccad.core import geometry
from frccad.core.assembly import Assembly, Joint, Node
from frccad.core.features import DrilledHole
from frccad.core.frames import Frame
from frccad.core.interfaces import Hole
from frccad.core.part import Mirrored, Part
from frccad.fab.shop import bushing_choices, pilot_choices
from frccad.generators.fastening import (
    FastenError,
    crossings,
    fasten,
    mount_and_fasten,
    rivet,
    roomy_hole,
)
from frccad.parts.battery import Battery
from frccad.parts.electrical import PDH, Systemcore, device
from frccad.parts.fasteners import BlindRivet, Nut, RivetNut, Screw, Washer, thread
from frccad.parts.gussets import Gusset, TubePlug
from frccad.parts.motors import motor
from frccad.parts.sensors import CANcoder, LimitSwitch
from frccad.parts.spacers import CrushBlock, Spacer, Standoff, TurnedSpacer
from frccad.parts.stock import HexShaft, Plate, RectTube, TappedEnd
from frccad.select.fasteners import NoFastenerError, fastener_list, fastener_table
from frccad.team.profile import Accuracy, load_profile
from frccad.units import inch

EIGHTH, QUARTER = inch(0.125), inch(0.25)
CLOSE, TAPPED = inch(0.196), inch(0.159)  # #9 and #21 drills


def tube_and_plate(
    *, wall: float = 0.125, thick: float = QUARTER, material: str = "6061-T6", gap: float = 0.0, face="left"
) -> tuple[Assembly, Node, Node]:
    """A 1 x 2 in tube along X with a plate on one face, centred at x=100."""
    a = Assembly("joint")
    tube = a.add(RectTube(length=300, wall=inch(wall)), "tube", at=Frame.identity())
    plate = a.add(Plate(thickness=thick, size=(80, 40), material=material), "plate")
    a.mount(plate["bottom"], tube[face].shifted(x=100), gap=gap)
    return a, tube, plate


def assert_sound(a: Assembly) -> None:
    """Nothing overlaps by accident, and every claim is true."""
    parts = a.parts()
    accidents = [o for o in find_overlaps(parts, intended=intended_contacts(a)) if not o.intended]
    assert accidents == []
    for _, join in a.all_joins():
        distance, angle = a.claim_error(join)
        assert distance < 0.01
        assert angle < 0.01
        assert join.fit().ok


def head_at(a: Assembly, node: Node) -> tuple[Frame, Screw | BlindRivet]:
    assert isinstance(node.item, (Screw, BlindRivet))
    return a.locate(node), node.item


# What it builds ----------------------------------------------------------------------------------------


@pytest.mark.parametrize(
    ("only", "fit", "size"), [(None, "auto", 7 / 32), ([0], "auto", 0.196), (None, "close", 0.196)]
)
def test_only_a_group_of_screws_into_bought_threads_gets_the_normal_size(only, fit, size) -> None:
    """ASME B18.3 gives 0.221 in for it. Unbrako's guide says when, on page 82. One screw finds its thread."""
    a = Assembly("plug")
    plate = a.add(Plate(thickness=QUARTER, size=(80, 80)), "plate", at=Frame.identity())
    plug = a.add(TubePlug(part_number="REV-21-3613"), "plug")
    a.mount(plug["mount"], plate["bottom"])
    fasten(a, plug["mount"], [plate], only=only, fit=fit)
    assert [h.hole.diameter for h in plate.item.holes] == pytest.approx(
        [inch(size)] * (len(only) if only else 3)
    )
    assert run_checks(Context(a), only=["fastening"]).ok


def test_parts_that_are_drilled_through_each_other_keep_their_close_holes() -> None:
    a, tube, plate = tube_and_plate()
    fasten(a, plate["top"], [tube], points=[(-25.4, 0), (25.4, 0)])
    assert all(h.hole.diameter == CLOSE for h in (*plate.item.holes, *tube.item.holes))


@pytest.mark.parametrize(
    ("name", "size"),
    [
        ("8-32", inch(0.196)), ("10-32", inch(7 / 32)), ("1/4-20", inch(9 / 32)), ("M3", inch(0.1495)),
        ("M4", inch(0.196)), ("M5", 5.8), ("M6", 7.0),
    ],
)  # fmt: skip
def test_the_hole_for_bought_threads_forgives_what_a_guide_needs_and_can_have_one(name, size) -> None:
    hole = roomy_hole(name)
    assert (hole.diameter, hole.for_fastener) == (pytest.approx(size, abs=0.01), name)
    team, screw = load_profile(), thread(name)
    assert (hole.diameter - screw.major) / 2 >= team.accuracy[Accuracy.GUIDE].value
    drilled = DrilledHole("top", 0, 0, hole)
    assert bushing_choices(hole.diameter) or pilot_choices(drilled)
    if name.startswith("M"):  # the coarse series of ISO 273, with its tolerance H14
        coarse = {"M3": 3.6, "M4": 4.8, "M5": 5.8, "M6": 7.0}[name]
        assert coarse - 0.05 < hole.diameter < coarse + 0.30


def test_a_thread_with_no_larger_hole_that_a_guide_can_place_keeps_its_close_hole() -> None:
    assert roomy_hole("M2") == thread("M2").hole("close")


def test_through_bolt_is_measured_across_the_hollow() -> None:
    a, tube, plate = tube_and_plate()
    r = fasten(a, plate["top"], [tube], points=[(-25.4, 0), (25.4, 0)])
    stack = r.stacks[0]
    assert stack.grip == pytest.approx(inch(1.25), abs=0.01)  # 1 in tube + 1/4 in plate
    assert [n.part for n in stack.layers] == ["plate", "tube", "tube"]
    assert [n.thickness for n in stack.layers] == pytest.approx([QUARTER, EIGHTH, EIGHTH], abs=0.01)
    assert stack.gaps[0].length == pytest.approx(inch(0.75), abs=0.01)
    assert stack.gaps[0].inside == "tube"
    frame, screw = head_at(a, r.fasteners[0])
    # 1.25 in of parts, 0.25 in nut and two threads (0.0625 in) need 1.56 in, so the 1-3/4 in screw.
    assert screw.length == pytest.approx(inch(1.75))
    assert frame.origin == pytest.approx((74.6, inch(0.5) + QUARTER, 0), abs=1e-6)
    assert frame.z_axis == pytest.approx((0, -1, 0), abs=1e-9)  # the shank points into the tube
    nut = a.locate(r.nuts[0])
    assert nut.origin == pytest.approx((74.6, -inch(0.5), 0), abs=1e-6)
    assert nut.z_axis == pytest.approx((0, -1, 0), abs=1e-9)
    assert_sound(a)


def test_holes_are_drilled_where_a_tape_measures_them() -> None:
    a, tube, plate = tube_and_plate()
    fasten(a, plate["top"], [tube], points=[(-25.4, 5), (25.4, 5)])
    holes = tube.item.holes
    assert {round(h.x, 2) for h in holes} == {74.6, 125.4}
    assert {h.face for h in holes} == {"left"}
    assert {h.through for h in holes} == {"all"}
    assert all(h.hole.diameter == pytest.approx(CLOSE) for h in [*holes, *plate.item.holes])
    assert all(h.hole.for_fastener == "10-32" for h in holes)
    assert_sound(a)  # the y direction is right too, or the screws would hit metal


def test_crush_support_is_asked_for_and_added() -> None:
    a, tube, plate = tube_and_plate()
    bare = fasten(a, plate["top"], [tube])
    assert len(bare.needs_crush_support) == 1
    assert "crush='sleeve'" in bare.text()

    a, tube, plate = tube_and_plate()
    sleeved = fasten(a, plate["top"], [tube], crush="sleeve")
    assert not sleeved.needs_crush_support
    spacer = sleeved.supports[0].item
    assert isinstance(spacer, Spacer)
    assert spacer.length == pytest.approx(inch(0.75))
    assert_sound(a)

    a, tube, plate = tube_and_plate()
    blocked = fasten(a, plate["top"], [tube], points=[(-10, 0), (10, 0)], crush="block")
    (block,) = blocked.supports  # holes 20 mm apart share one block
    assert isinstance(block.item, CrushBlock)
    assert len(block.item.holes) == 2
    assert block.item.holes[0].hole.diameter > CLOSE + 0.1  # printed holes come out small
    assert not blocked.needs_crush_support
    assert_sound(a)


def test_tapping_a_tube_wall_leaves_the_far_wall_alone() -> None:
    a, tube, plate = tube_and_plate(thick=EIGHTH, face="top")
    r = fasten(a, plate["top"], [tube], into="tapped")
    (hole,) = tube.item.holes
    assert (hole.face, hole.through, hole.hole.thread) == ("top", "wall", "10-32")
    assert hole.hole.diameter == pytest.approx(TAPPED, abs=0.01)
    assert r.nuts == []
    assert r.stacks[0].engagement == pytest.approx(EIGHTH, abs=0.01)
    assert r.fasteners[0].item.threadlocker
    assert_sound(a)


def test_pointing_at_the_face_between_two_parts_threads_that_part() -> None:
    a, tube, plate = tube_and_plate(thick=EIGHTH, face="top")
    fasten(a, tube["top"].shifted(x=100), [plate], into="tapped")
    assert tube.item.holes[0].hole.thread == "10-32"
    assert plate.item.holes[0].hole.thread is None
    assert_sound(a)


def test_head_on_turns_the_screw_round() -> None:
    a, tube, plate = tube_and_plate()
    r = fasten(a, plate["top"], [tube], head_on=tube)
    frame, _ = head_at(a, r.fasteners[0])
    assert frame.z_axis == pytest.approx((0, 1, 0), abs=1e-9)
    assert_sound(a)
    other = a.add(Plate(thickness=5, size=(20, 20)), "other", at=Frame.at(z=200))
    with pytest.raises(FastenError, match="not at either end"):
        fasten(a, plate["top"].shifted(x=15), [tube], head_on=other)


def test_rivets_hold_a_gusset_to_two_tubes() -> None:
    a = Assembly("corner")
    rail = a.add(RectTube(length=300), "rail", at=Frame.identity())
    cross = a.add(RectTube(length=200), "cross")
    a.mount(cross["start"], rail["left"].shifted(x=150))
    for side in ("top", "bottom"):
        g = a.add(Gusset(kind="T-Shape"), side)
        a.mount(g["mount"], rail[side].shifted(x=150), turn=0 if side == "top" else 180)
        r = rivet(a, g["top"], [rail, cross])
        assert len(r.fasteners) == 10  # seven on the rail and three on the stem; the rest are at an edge
        assert "stay empty" in r.text()
        stack = r.stacks[0]
        assert stack.grip == pytest.approx(2.5 + EIGHTH, abs=0.01)
        low, high = r.fasteners[0].item.grip
        assert low <= stack.grip <= high
    # The second gusset sits over the same axes, and its own wall still gets drilled.
    assert len([h for h in rail.item.holes if h.face == "top"]) == 7
    assert len([h for h in rail.item.holes if h.face == "bottom"]) == 7
    assert {h.through for h in rail.item.holes} == {"wall"}
    assert_sound(a)


def test_threads_of_a_bought_part_win() -> None:
    a = Assembly("t")
    post = a.add(Standoff(length=inch(1.5)), "post", at=Frame.identity())
    near = a.add(Plate(thickness=QUARTER, size=(40, 40)), "near")
    far = a.add(Plate(thickness=QUARTER, size=(40, 40)), "far")
    a.mount(near["top"], post["start"])
    a.mount(far["bottom"], post["end"])
    first = fasten(a, near["bottom"], [post])  # from the plate's side
    second = fasten(a, post["end"], [far])  # from the standoff's side
    for r, z in ((first, -QUARTER), (second, inch(1.5) + QUARTER)):
        assert r.nuts == []
        assert r.stacks[0].into == "post"
        assert r.stacks[0].engagement >= 5 * 25.4 / 32
        assert a.locate(r.fasteners[0]).origin == pytest.approx((0, 0, z), abs=1e-6)
    assert_sound(a)
    with pytest.raises(FastenError, match="is threaded 10-32"):
        fasten(a, far["top"].shifted(x=0), [post], thread="M5")
    with pytest.raises(FastenError, match="already threaded"):
        fasten(a, far["top"], [post], into="nut")


def test_shaft_end_screw_holds_a_cap() -> None:
    a = Assembly("t")
    shaft = a.add(HexShaft(length=100, end_tap=TappedEnd("10-32", TAPPED, 20)), "shaft", at=Frame.identity())
    cap = a.add(Plate(thickness=EIGHTH, size=(30, 30)), "cap")
    r = mount_and_fasten(a, cap["bottom"], shaft["end_tap"], head="shaft_end")
    assert r.stacks[0].into == "shaft"
    assert a.locate(r.fasteners[0]).origin == pytest.approx((0, 0, 100 + EIGHTH), abs=1e-6)
    assert_sound(a)


def test_tube_plug_takes_screws_from_three_sides() -> None:
    a = Assembly("t")
    rail = a.add(RectTube(length=150), "rail", at=Frame.identity())
    plug = a.add(TubePlug.for_tube(rail.item), "plug")
    foot = a.add(Plate(thickness=QUARTER, size=(40, 70)), "foot")
    a.mount(plug["flush"], rail["end"])
    a.mount(foot["bottom"], rail["end"])
    for side in ("left", "right"):
        assert len(fasten(a, plug[side], [rail]).fasteners) == 3
    assert len(fasten(a, plug["mount"], [foot]).fasteners) == 3
    assert {h.face for h in rail.item.holes} == {"left", "right"}
    assert {h.through for h in rail.item.holes} == {"wall"} or len(rail.item.holes) == 6
    assert_sound(a)


def test_plastic_gets_wide_washers_and_no_threadlocker() -> None:
    a = Assembly("t")
    block = a.add(Plate(thickness=16, size=(60, 60), material="PETG"), "block", at=Frame.identity())
    shield = a.add(Plate(thickness=EIGHTH, size=(60, 60), material="polycarbonate"), "shield")
    a.mount(shield["bottom"], block["top"])
    r = fasten(a, shield["top"], [block], points=[(-15, 0), (15, 0)], into="insert")
    washer = r.washers[0].item
    assert isinstance(washer, Washer)
    assert washer.outer_diameter == pytest.approx(inch(0.625))
    assert not r.fasteners[0].item.threadlocker
    assert "polycarbonate" in r.text()
    assert r.stacks[0].engagement > 5 * 25.4 / 32
    assert_sound(a)  # so the tip stops above the bottom of the printed hole


@pytest.mark.parametrize(("thick", "width"), [(EIGHTH, 15.9), (QUARTER, 12.7)])
def test_a_standard_washer_when_no_screw_suits_the_wide_one(thick, width) -> None:
    """A Vortex has 1/4 in of thread. Under a wide washer a 1/2 in screw is 0.006 mm too long for it."""
    a = Assembly("t")
    guard = Plate(thickness=thick, size=(120, 120), material="polycarbonate")
    guard.drill("top", 0, 0, 20)
    plate = a.add(guard, "plate", at=Frame.identity())
    unit = a.add(motor("rev.neo-vortex"), "motor")
    a.mount(unit["mount"], plate["bottom"])
    r = fasten(a, unit["mount"], [plate])
    assert len(r.fasteners) == len(r.washers) == 6
    assert {round(w.item.outer_diameter, 1) for w in r.washers if isinstance(w.item, Washer)} == {width}
    assert_sound(a)


def test_washers_never_overlap_on_a_half_inch_grid() -> None:
    a, tube, plate = tube_and_plate(material="polycarbonate")
    r = fasten(a, plate["top"], [tube], points=[(0, 0), (inch(0.5), 0)], crush="sleeve", washers="auto")
    assert all(w.item.outer_diameter <= inch(0.5) + 1e-6 for w in r.washers)
    assert_sound(a)


def test_rivet_nut_needs_room_for_its_flange() -> None:
    a, tube, plate = tube_and_plate(thick=QUARTER, face="top")
    with pytest.raises(FastenError, match="gap="):
        fasten(a, plate["top"], [tube], into="rivet_nut")
    a, tube, plate = tube_and_plate(thick=QUARTER, face="top", gap=0.73)
    r = fasten(a, plate["top"], [tube], into="rivet_nut")
    assert not r.needs_crush_support
    assert tube.item.holes[0].hole.diameter > inch(0.25)
    assert_sound(a)


def test_near_wall_nut_is_noted_as_hard_to_reach() -> None:
    a, tube, plate = tube_and_plate(face="top")
    r = fasten(a, plate["top"], [tube], near_wall=True)
    assert tube.item.holes[0].through == "wall"
    assert "inside tube" in r.text()
    assert_sound(a)


# Shared and mirrored parts -----------------------------------------------------------------------------


def two_rails() -> tuple[Assembly, Node, Node, Node]:
    a = Assembly("t")
    rail = RectTube(length=200)
    left = a.add(rail, "left", at=Frame.identity())
    right = a.add(rail, "right", at=Frame.at(y=300))
    plate = a.add(Plate(thickness=6, size=(60, 40)), "plate")
    a.mount(plate["bottom"], left["left"].shifted(x=50))
    return a, left, right, plate


def test_a_shared_part_is_drilled_everywhere_and_said_so() -> None:
    a, left, right, plate = two_rails()
    r = fasten(a, plate["top"], [left])
    assert r.also_drilled == ["right"]
    assert "only_here=True" in r.text()
    assert len(right.item.holes) == 1
    assert left.item is right.item


def test_only_here_makes_a_separate_part() -> None:
    a, left, right, plate = two_rails()
    r = fasten(a, plate["top"], [left], only_here=True)
    assert r.also_drilled == []
    assert left.item is not right.item
    assert (len(left.item.holes), len(right.item.holes)) == (1, 0)


def test_only_here_cannot_split_one_assembly_used_twice() -> None:
    leg = Assembly("leg")
    tube = leg.add(RectTube(length=200), "tube", at=Frame.identity())
    leg.expose("side", tube["left"])
    a = Assembly("robot")
    left = a.add(leg, "left", at=Frame.identity())
    a.add(leg, "right", at=Frame.at(y=300))
    brace = a.add(Plate(thickness=6, size=(60, 40)), "brace")
    a.mount(brace["bottom"], left["side"].shifted(x=50))
    with pytest.raises(FastenError, match="one assembly used more than once"):
        fasten(a, brace["top"], [left], only_here=True)
    r = fasten(a, brace["top"], [left], crush="sleeve")
    assert r.also_drilled == ["right/tube"]
    assert_sound(a)


def test_mirrored_parts_get_the_mirrored_hole() -> None:
    a = Assembly("t")
    plate = Plate(thickness=QUARTER, size=(80, 60))
    a.add(plate, "left", at=Frame.at(z=-100))
    right = a.add(Mirrored(base=plate), "right", at=Frame.identity())
    lid = a.add(Plate(thickness=QUARTER, size=(80, 60)), "lid")
    a.mount(lid["bottom"], right["top"])
    r = fasten(a, lid["top"], [right], points=[(20, 12)])
    (hole,) = plate.holes
    point = plate.faces()[hole.face].point((hole.x, hole.y, 0))
    assert point[:2] == pytest.approx((20, -12))  # mirrored in y, so the mirror image is under the lid
    assert r.also_drilled == ["left"]
    assert_sound(a)


def test_two_mirrored_copies_in_one_joint_get_each_others_holes() -> None:
    a = Assembly("t")
    plate = Plate(thickness=6, size=(80, 60))
    one = a.add(plate, "one", at=Frame.identity())
    two = a.add(Mirrored(base=plate), "two")
    a.mount(two["bottom"], one["top"])
    r = fasten(a, two["top"], [one], points=[(20, 10)])
    assert {(h.x, abs(h.y)) for h in plate.holes} == {(20, 10)}
    assert len(plate.holes) == 2
    assert "one part drilled in different places" in r.text()
    assert_sound(a)


# What it refuses, without leaving a mess ---------------------------------------------------------------


@pytest.mark.parametrize(
    ("options", "message"),
    [
        ({"points": [(200, 0)]}, "is not on plate"),
        ({"points": [(0, 0), (39, 0)]}, "edge, corner or side wall of plate"),
        ({"points": [(0, 0)], "only": [3]}, "holes 0 to 0"),
        ({"points": [(0, 0)], "head": "flat"}, "countersink"),
        ({"points": [(0, 0)], "length": inch(1)}, "does not reach"),
        ({"points": [(0, 0)], "head": "button"}, "head='socket'"),
        ({"points": [(0, 0)], "into": "insert"}, "need plastic"),
        ({"points": [(0, 0), (3, 0)]}, "would run into"),
        ({"points": [(0, 0)], "thread": "5-40"}, "5-40: close hole size is unknown"),
    ],
)
def test_bad_requests_change_nothing(options, message) -> None:
    a, tube, plate = tube_and_plate()
    before = (dict(a.nodes), list(a.joins))
    with pytest.raises((FastenError, NoFastenerError, ValueError, LookupError), match=message):
        fasten(a, plate["top"], [tube], **options)
    assert (a.nodes, a.joins) == before
    assert tube.item.holes == plate.item.holes == []


def test_parts_that_are_not_there_are_named() -> None:
    a, tube, plate = tube_and_plate()
    away = a.add(Plate(thickness=5, size=(20, 20)), "away", at=Frame.at(z=300))
    with pytest.raises(FastenError, match="passes through away"):
        fasten(a, plate["top"], [tube, away])
    with pytest.raises(FastenError, match="name the other parts"):
        fasten(a, plate["top"], [])


@pytest.mark.parametrize("join", [rivet, fasten])
def test_holes_in_the_opposite_wall_of_a_tube_are_not_in_the_way(join) -> None:
    """A plate on top and one below, 1.5 mm further along: each fastener goes through its own wall."""
    options = {"near_wall": True, "into": "tapped", "crush": None} if join is fasten else {}

    def below(face: str) -> Assembly:
        a, tube, plate = tube_and_plate(face="top")
        join(a, plate["top"], [tube], points=[(0, 0)], **options)
        other = a.add(Plate(thickness=EIGHTH, size=(60, 40)), "other")
        a.mount(other["bottom"], tube[face].shifted(x=101.5))
        join(a, other["top"], [tube], points=[(0, 0)], **options)
        return a

    tube = below("bottom").nodes["tube"].item
    assert isinstance(tube, RectTube)
    assert sorted((h.face, h.through) for h in tube.holes) == [("bottom", "wall"), ("top", "wall")]
    with pytest.raises(FastenError, match="would cut into an existing hole"):
        below("top")


def test_one_part_of_an_assembly_can_be_named_by_its_face() -> None:
    """The screw line crosses both uprights of the stage, and only the near one is wanted."""
    stage = Assembly("stage")
    for side, y, z in (("near", 0, 0), ("far", 300, 0), ("lower", 0, -80)):
        upright = stage.add(RectTube(length=300), side, at=Frame.at(y=y, z=z))
        stage.expose(side, upright["right"])

    a = Assembly("t")
    whole = a.add(stage, "stage", at=Frame.identity())
    plate = a.add(Plate(thickness=QUARTER, size=(80, 40)), "plate")
    a.mount(plate["bottom"], whole["near"].shifted(x=100))
    with pytest.raises(NoFastenerError, match="at least 13"):
        fasten(a, plate["top"], [whole], points=[(0, 0)], crush="sleeve")
    r = fasten(a, plate["top"], [whole["near"]], points=[(0, 0)], crush="sleeve")
    assert {n.part for n in r.stacks[0].layers} == {"plate", "stage/near"}
    near, far = (stage.nodes[n].item for n in ("near", "far"))
    assert isinstance(near, RectTube)
    assert isinstance(far, RectTube)
    assert (len(near.holes), len(far.holes)) == (1, 0)
    with pytest.raises(FastenError, match=r"no hole of .* passes through stage/lower"):
        fasten(a, plate["top"], [whole["near"], whole["lower"]], points=[(20, 0)], crush="sleeve")


def base_with_pan(under: float) -> Assembly:
    """A rail with a belly pan ``under`` mm below its top wall, like a drivetrain."""
    base = Assembly("base")
    rail = base.add(RectTube(length=300), "rail", at=Frame.identity())
    top = (base.locate(rail) @ rail.item.interface("top").frame).origin[2]
    base.add(Plate(thickness=EIGHTH, size=(600, 200)), "pan", at=Frame.at(z=top - under - EIGHTH))
    base.expose("rail_top", rail["top"])
    base.expose("pan_top", base.nodes["pan"]["top"])
    return base


def test_a_rivet_into_a_base_holds_its_rail_and_not_the_pan_far_below() -> None:
    a = Assembly("robot")
    base = a.add(base_with_pan(70), "base", at=Frame.identity())
    plate = a.add(Plate(thickness=EIGHTH, size=(80, 20)), "plate")
    a.mount(plate["bottom"], base["rail_top"].shifted(x=100))
    for r in (
        rivet(a, plate["top"], [base], points=[(0, 0)], name="whole"),
        rivet(a, plate["top"], [base["rail_top"]], points=[(20, 0)], name="face"),
    ):
        assert {layer.part for layer in r.stacks[0].layers} == {"plate", "base/rail"}
        assert any("base/pan is further on" in n for n in r.notes) is (
            r.fasteners[0].name.startswith("whole")
        )
    # Both named one by one: then the gap is a fault, and the message says between what.
    with pytest.raises(FastenError, match=r"gap between base/rail and base/pan .*base\[\"pan_top\"\]"):
        rivet(a, plate["top"], [base["rail_top"], base["pan_top"]], points=[(-20, 0)])

    assert [n for n in a.notes if "base/pan is further on" in n]  # so that the report has it too


def box_of_plates(apart: float) -> tuple[Assembly, Node]:
    """A box of two plates with air between them, inside a robot."""
    box = Assembly("box")
    for name, z in (("lower", 0.0), ("upper", EIGHTH + apart)):
        box.add(Plate(thickness=EIGHTH, size=(200, 80), name=name), name, at=Frame.at(z=z))
        box.expose(name, box.nodes[name]["top"])
    robot = Assembly("robot")
    return robot, robot.add(box, "box", at=Frame.identity())


def test_a_rivet_that_would_hold_one_part_only_is_refused() -> None:
    """The far plate was left out as "further on", and the rivets then went through the near one alone."""
    robot, box = box_of_plates(inch(0.5))
    with pytest.raises(FastenError, match=r"12\.7 mm gap between box/upper and box/lower"):
        rivet(robot, box["upper"], [box], points=[(-20, 0), (20, 0)])
    assert robot.nodes.keys() == {"box"}
    touching, box = box_of_plates(0)
    r = rivet(touching, box["upper"], [box], points=[(20, 0)])
    assert [layer.part for layer in r.stacks[0].layers] == ["box/upper", "box/lower"]


def test_what_is_behind_a_gap_needs_no_hole_and_may_move() -> None:
    """The battery and an arm behind the rail stopped a rivet that never gets there."""
    base = base_with_pan(70)
    battery = base.add(Battery(), "battery", at=Frame.at(100, z=-400))
    arm = base.add(Plate(thickness=EIGHTH, size=(80, 80)), "arm")
    hinge = Joint("arm", "revolute", -90, 90)
    base.mount(arm["top"], base.nodes["pan"]["bottom"].shifted(x=100), joint=hinge, gap=20)
    base.expose("battery_top", battery["top"])
    a = Assembly("robot")
    drive = a.add(base, "base", at=Frame.identity())
    plate = a.add(Plate(thickness=EIGHTH, size=(80, 20)), "plate")
    a.mount(plate["bottom"], drive["rail_top"].shifted(x=100))
    r = rivet(a, plate["top"], [drive], points=[(0, 0)])
    assert {layer.part for layer in r.stacks[0].layers} == {"plate", "base/rail"}
    # Named by itself it is in the joint, so then its missing hole counts.
    with pytest.raises(FastenError, match="base/battery is a bought part and has no hole"):
        rivet(a, plate["top"], [drive["rail_top"], drive["battery_top"]], points=[(20, 0)])


def test_a_part_inside_another_assembly_is_named_by_its_face() -> None:
    a = Assembly("robot")
    inner = base_with_pan(70)
    base = a.add(inner, "base", at=Frame.identity())
    plate = a.add(Plate(thickness=EIGHTH, size=(80, 20)), "plate")
    a.mount(plate["bottom"], base["rail_top"].shifted(x=100))
    with pytest.raises(FastenError, match=r"name it by an exposed face: base\[\"rail_top\"\]"):
        rivet(a, plate["top"], [inner.nodes["rail"]], points=[(0, 0)])
    closed = Assembly("closed")  # exposes nothing
    a.add(closed, "closed", at=Frame.identity())
    hidden = closed.add(Plate(thickness=EIGHTH, size=(80, 20)), "hidden", at=Frame.identity())
    with pytest.raises(FastenError, match=r"expose\(\) a face of it"):
        rivet(a, plate["top"], [hidden], points=[(0, 0)])


def test_bought_parts_are_never_drilled() -> None:
    a = Assembly("t")
    g = a.add(Gusset(kind="90deg"), "gusset", at=Frame.identity())
    plate = a.add(Plate(thickness=6, size=(80, 80)), "plate")
    a.mount(plate["top"], g["mount"])
    with pytest.raises(FastenError, match=r"gusset"):
        fasten(a, plate["bottom"], [g], points=[(-6, 6)])
    fasten(a, plate["bottom"], [g], points=[(0, 0)])
    assert_sound(a)


def test_a_failed_request_takes_back_every_hole() -> None:
    a = Assembly("t")
    inner = Assembly("inner")
    block = inner.add(Plate(thickness=16, size=(60, 60)), "block", at=Frame.identity())
    inner.expose("pin", inner.add(Plate(thickness=5, size=(9, 9)), "pin", at=Frame.at(x=90))["top"])
    lid = a.add(Plate(thickness=QUARTER, size=(60, 60)), "lid", at=Frame.at(z=16))
    base = a.add(inner, "base", at=Frame.identity())
    with pytest.raises(FastenError, match="exposes no face of it"):
        fasten(a, lid["top"], [base], into="tapped", only_here=True)
    assert lid.item.holes == block.item.holes == []
    assert set(a.nodes) == {"lid", "base"}
    inner.expose("top", block["top"])
    assert fasten(a, lid["top"], [base], into="tapped").stacks[0].into == "base/block"
    assert_sound(a)


def test_a_spacer_between_plates_is_just_another_layer() -> None:
    a = Assembly("t")
    one = a.add(Plate(thickness=QUARTER, size=(60, 60)), "one", at=Frame.identity())
    ring = a.add(Spacer(length=inch(0.5)), "ring")
    two = a.add(Plate(thickness=QUARTER, size=(60, 60)), "two")
    a.mount(ring["start"], one["top"])
    a.mount(two["bottom"], ring["end"])
    with_gap = fasten(a, two["top"].shifted(x=20), [one])
    assert "gap of 12.7 mm between separate parts" in with_gap.text()
    r = fasten(a, two["top"], [ring, one])
    assert [n.part for n in r.stacks[0].layers] == ["two", "ring", "one"]
    assert not r.needs_crush_support
    assert_sound(a)


def test_moving_parts_cannot_be_screwed_together() -> None:
    a = Assembly("t")
    base = a.add(Plate(thickness=6, size=(60, 60)), "base", at=Frame.identity())
    lid = a.add(Plate(thickness=6, size=(60, 60)), "lid")
    a.mount(lid["bottom"], base["top"], joint=Joint("hinge", "revolute", 0, 90))
    with pytest.raises(FastenError, match="hinge"):
        fasten(a, base["top"], [lid])


def test_thin_walls_and_plastic_are_not_tapped() -> None:
    a, tube, plate = tube_and_plate(wall=1 / 16, thick=EIGHTH, face="top")
    with pytest.raises(FastenError, match=r"2\.0 threads.*rivet_nut"):
        fasten(a, plate["top"], [tube], into="tapped")
    a = Assembly("t")
    block = a.add(Plate(thickness=16, size=(60, 60), material="PETG"), "block", at=Frame.identity())
    lid = a.add(Plate(thickness=6, size=(60, 60)), "lid")
    a.mount(lid["bottom"], block["top"])
    with pytest.raises(FastenError, match="into='insert'"):
        fasten(a, lid["top"], [block], into="tapped")


def test_overlapping_parts_are_reported_first() -> None:
    a = Assembly("t")
    one = a.add(Plate(thickness=6, size=(60, 60)), "one", at=Frame.identity())
    two = a.add(Plate(thickness=6, size=(60, 60)), "two", at=Frame.at(z=4))
    with pytest.raises(FastenError, match=r"overlap by 2\.00 mm"):
        fasten(a, one["bottom"], [two])


def test_a_rivet_will_not_bridge_a_gap() -> None:
    a, tube, plate = tube_and_plate(thick=EIGHTH, gap=2, face="top")
    with pytest.raises(FastenError, match=r"2\.0 mm gap"):
        rivet(a, plate["top"], [tube])
    assert tube.item.holes == []


def two_plates(*, gap: float = 0.0, material: str = "6061-T6") -> tuple[Assembly, Node, Node]:
    """Two 1/4 in plates, "top" on "low"."""
    a = Assembly("pair")
    top = a.add(Plate(thickness=QUARTER, size=(80, 40)), "top", at=Frame.identity())
    low = a.add(Plate(thickness=QUARTER, size=(80, 40), material=material), "low")
    a.mount(low["top"], top["bottom"], gap=gap)
    return a, top, low


# Boxed devices -----------------------------------------------------------------------------------------


@pytest.mark.parametrize(
    ("part", "ear", "length"),
    [
        # Ear, 1/8 in pan, nut and two threads: 6.35 + 3.18 + 6.32 + 1.59 = 17.4 mm needs 3/4 in.
        (PDH(), 6.35, inch(0.75)),  # REV-11-1850.STEP: ears from 0 to 6.35 mm
        (Mirrored(base=PDH()), 6.35, inch(0.75)),
        (device("rev.pneumatic-hub"), 6.35, inch(0.75)),
        (LimitSwitch(component_id="rev.magnetic-limit-switch"), 3.0, 12),  # 3 + 3.18 + 4 + 1 = 11.2 mm of M3
        (device("ctre.pigeon-2"), inch(0.37), 20),  # Pigeon 2 User's Guide, mechanical drawing
        (Systemcore(), 23.18, inch(1.5)),  # 23.18 + 3.18 + 6.07 + 1.59 = 34 mm of 8-32
    ],
)
def test_screws_for_a_boxed_device_fit_its_real_ears(part: Part, ear, length) -> None:
    a = Assembly("t")
    pan = a.add(Plate(thickness=EIGHTH, size=(300, 200)), "pan", at=Frame.identity())
    box = a.add(part, "box")
    a.mount(box["mount"], pan["top"])
    r = fasten(a, box["mount"], [pan])
    assert [n.thickness for n in r.stacks[0].layers] == pytest.approx([ear, EIGHTH], abs=0.01)
    frame, screw = head_at(a, r.fasteners[0])
    assert frame.origin[2] == pytest.approx(EIGHTH + ear, abs=0.01)
    assert screw.length == pytest.approx(length)


@pytest.mark.parametrize("part", [CANcoder(), device("rev.servo-hub")])
def test_ears_nobody_measured_are_not_guessed(part: Part) -> None:
    a = Assembly("t")
    pan = a.add(Plate(thickness=EIGHTH, size=(300, 200)), "pan", at=Frame.identity())
    box = a.add(part, "box")
    a.mount(box["mount"], pan["top"])
    with pytest.raises(FastenError, match="screw_seat_height"):
        fasten(a, box["mount"], [pan])
    assert set(a.nodes) == {"pan", "box"}


# Hardware that covers its hole -------------------------------------------------------------------------


def test_washers_cover_the_hole_they_sit_on() -> None:
    a, top, low = two_plates()
    low.item.drill("top", 0, 0, 12.8)  # the usual 1/2 in washer falls through
    r = fasten(a, top["top"], [low])
    (washer,) = r.washers
    assert isinstance(washer.item, Washer)
    assert washer.item.outer_diameter == pytest.approx(inch(0.625))

    a, top, low = two_plates()
    low.item.drill("top", 0, 0, 15.5)
    with pytest.raises(FastenError, match=r"the nut for 10-32 .* pulls through the 15"):
        fasten(a, top["top"], [low])


def test_washers_that_cover_the_hole_but_not_each_other() -> None:
    a, top, low = two_plates()
    holes = [(0, 0), (12.6, 0)]
    for x, y in holes:
        top.item.drill("top", x, y, 10.0)  # needs 11 mm of washer, and the smallest of those is 12.7 mm
    with pytest.raises(FastenError, match="move the holes apart"):
        fasten(a, top["top"], [low], points=holes)


@pytest.mark.parametrize(("plate", "what"), [("top", "head"), ("low", "nut")])
def test_no_washers_still_means_no_head_or_nut_through_the_hole(plate, what) -> None:
    a, top, low = two_plates()
    a.nodes[plate].item.drill("top", 0, 0, 11.0)  # type: ignore[union-attr]
    with pytest.raises(FastenError, match=f"the {what} for 10-32 .* pulls through"):
        fasten(a, top["top"], [low], washers="none")


# Which walls, and how deep -----------------------------------------------------------------------------


@pytest.mark.parametrize(("into", "material"), [("tapped", "6061-T6"), ("insert", "PETG")])
def test_a_thread_beyond_a_tube_gets_a_hole_through_both_walls(into, material) -> None:
    a = Assembly("t")
    base = a.add(Plate(thickness=15, size=(120, 60), material=material), "base", at=Frame.identity())
    tube = a.add(RectTube(length=100, width=inch(1), height=inch(1)), "tube")
    a.mount(tube["bottom"].shifted(x=50), base["top"])
    r = fasten(a, tube["top"].shifted(x=50), [base], into=into, crush="sleeve")
    assert [(n.part, round(n.start, 2)) for n in r.stacks[0].layers] == [("tube", 0.0), ("tube", 22.23)]
    (sleeve,) = r.supports
    assert isinstance(sleeve.item, Spacer)
    assert sleeve.item.length == pytest.approx(inch(0.75))  # a 1 in tube with 1/8 in walls
    assert_sound(a)


def test_near_wall_still_takes_one_wall_only() -> None:
    a = Assembly("t")
    base = a.add(Plate(thickness=15, size=(120, 60)), "base", at=Frame.identity())
    tube = a.add(RectTube(length=100, width=inch(1), height=inch(1)), "tube")
    a.mount(tube["bottom"].shifted(x=50), base["top"])
    r = fasten(a, tube["bottom"].shifted(x=50), [base], into="tapped", near_wall=True, head_on=tube)
    assert [n.thickness for n in r.stacks[0].layers] == pytest.approx([EIGHTH], abs=0.01)
    assert [h.through for h in tube.item.holes] == ["wall"]


def test_a_screw_may_not_reach_the_far_wall() -> None:
    # The far wall starts 1/4 + 1/8 + 3/4 = 1.125 in below the head.
    a, tube, plate = tube_and_plate()
    with pytest.raises(FastenError, match=r"1\.125 in below its head"):
        fasten(a, plate["top"], [tube], length=inch(1.25), near_wall=True)
    fasten(a, plate["top"], [tube], length=inch(1), near_wall=True)
    assert_sound(a)
    # Through a 1/8 in plate it starts at 25.4 mm. An M5 x 25 has thread all the way, and leaves 0.4 mm.
    a, tube, plate = tube_and_plate(thick=EIGHTH)
    with pytest.raises(FastenError, match=r"1\.000 in below its head"):
        fasten(a, plate["top"], [tube], thread="M5", into="tapped", length=25, reason="ours")
    fasten(a, plate["top"], [tube], thread="M5", into="tapped", length=20, reason="ours")
    assert_sound(a)


def test_a_screw_with_a_plain_shank_is_refused_where_it_would_jam() -> None:
    a, tube, plate = tube_and_plate()  # M5 x 30 has 22 mm of thread, and the thread starts 6.35 mm down
    with pytest.raises(FastenError, match=r"not threaded for the first 8.0 mm.*starts 6.3 mm below"):
        fasten(a, plate["top"], [tube], thread="M5", into="tapped", length=30, reason="ours")


def test_a_rivet_nut_fills_only_its_flange_of_a_gap() -> None:
    a, tube, plate = tube_and_plate(gap=5.0)
    r = fasten(a, plate["top"], [tube], into="rivet_nut")
    (nut,) = r.nuts
    assert isinstance(nut.item, RivetNut)
    (gap,) = r.stacks[0].gaps
    assert not gap.filled
    assert gap.length == pytest.approx(5.0 - nut.item.flange_thickness)
    assert "between separate parts" in r.text()


# One part used twice -----------------------------------------------------------------------------------


@pytest.mark.parametrize("make", [fasten, rivet])
def test_a_plate_used_on_both_sides_gets_each_hole_once(make) -> None:
    a = Assembly("arm")
    side = Plate(thickness=EIGHTH, size=(100, 60))
    left = a.add(side, "left", at=Frame.identity())
    right = a.add(side, "right")
    a.mount(right["bottom"], left["bottom"])
    r = make(a, left["top"], [right], points=[(-25, 10), (25, 10), (-25, -10), (25, -10)])
    assert sorted((h.x, h.y) for h in side.holes) == [(-25, -10), (-25, 10), (25, -10), (25, 10)]
    assert not r.notes
    assert_sound(a)


def test_a_plate_used_on_both_sides_with_different_holes_says_so() -> None:
    a = Assembly("arm")
    side = Plate(thickness=EIGHTH, size=(100, 60))
    left = a.add(side, "left", at=Frame.identity())
    a.mount(a.add(side, "right")["bottom"], left["bottom"])
    r = fasten(a, left["top"], [a.nodes["right"]], points=[(-25, 10)])  # seen from below, (-25, -10)
    assert len(side.holes) == 2
    assert "drilled in different places" in r.text()


def test_one_part_cannot_be_both_tapped_and_drilled_at_one_place() -> None:
    a = Assembly("t")
    block = Plate(thickness=9, size=(80, 40))
    upper = a.add(block, "upper", at=Frame.identity())
    lower = a.add(block, "lower")
    a.mount(lower["bottom"], upper["bottom"])  # turned over, so its thread starts on the other face
    with pytest.raises(FastenError, match="only_here=True"):
        fasten(a, upper["top"], [lower], into="tapped")
    assert block.holes == []
    fasten(a, upper["top"], [lower], into="tapped", only_here=True)
    assert_sound(a)


# Materials ---------------------------------------------------------------------------------------------


def test_a_material_by_its_shop_name_is_still_plastic() -> None:
    a, tube, shield = tube_and_plate(material="polycarb")
    r = fasten(a, shield["top"], [tube], into="tapped")
    assert [n.item.outer_diameter for n in r.washers] == [pytest.approx(inch(0.625))]  # type: ignore[union-attr]
    assert not r.fasteners[0].item.threadlocker  # type: ignore[union-attr]
    for name in ("PET-CF", "PLA+", "PA6-GF"):
        a, top, low = two_plates(material=name)
        with pytest.raises(FastenError, match="strip; use into='insert'"):
            fasten(a, top["top"], [low], into="tapped")


def test_a_material_nobody_knows_is_named_and_not_trusted() -> None:
    a, top, low = two_plates(material="unobtainium")
    with pytest.raises(FastenError, match="Name it as the catalog does"):
        fasten(a, top["top"], [low], into="tapped")
    with pytest.raises(FastenError, match="nothing says is plastic"):
        fasten(a, top["top"], [low], into="insert")
    r = fasten(a, top["top"], [low])
    assert "'unobtainium', the material of low" in r.text()
    assert len(r.washers) == 1


def test_printed_parts_are_plastic_whatever_they_are_called() -> None:
    a = Assembly("t")
    block = a.add(
        CrushBlock(length=60, width=40, height=20, material="the grey stuff"), "b", at=Frame.identity()
    )
    plate = a.add(Plate(thickness=QUARTER, size=(60, 40)), "plate")
    a.mount(plate["bottom"], block["top"].shifted(x=30))
    with pytest.raises(FastenError, match="strip; use into='insert'"):
        fasten(a, plate["top"], [block], into="tapped")
    fasten(a, plate["top"], [block], into="insert")


def test_polycarbonate_on_a_motor_is_not_told_to_use_a_nut() -> None:
    a = Assembly("t")
    neo = a.add(motor("rev.neo-v1-1"), "neo", at=Frame.identity())
    shield = a.add(Plate(thickness=QUARTER, size=(80, 80), material="polycarbonate"), "shield")
    a.mount(shield["bottom"], neo["mount"])
    text = fasten(a, neo["mount"], [shield]).text()
    assert "locknut instead" not in text
    assert "make the polycarbonate part from aluminium, or paint a line across each head" in text
    assert "lock washer" not in text  # none is in the catalog, and no source says that one holds


# Shaft ends --------------------------------------------------------------------------------------------


def shaft_with_hub(proud: float) -> tuple[Assembly, Node, Node]:
    """A tapped 1/2 in hex shaft with a hub at its end. The hub stands out by ``proud`` mm."""
    a = Assembly("t")
    end = TappedEnd("10-32", TAPPED, 20)
    shaft = a.add(HexShaft(length=100, end_tap=end), "shaft", at=Frame.identity())
    hub = a.add(TurnedSpacer(length=12.7, bore=14.7, outside_diameter=25.4), "hub")
    a.on_shaft(hub["bore"], shaft["axis"], at=100 - 12.7 + proud, contact="clear")
    return a, shaft, hub


@pytest.mark.parametrize("proud", [0.0, 1.0])
def test_shaft_end_screw_holds_a_hub(proud) -> None:
    a, shaft, hub = shaft_with_hub(proud)
    r = fasten(a, shaft["end_tap"], [hub], head="shaft_end")
    frame, screw = head_at(a, r.fasteners[0])
    assert frame.origin == pytest.approx((0, 0, 100 + proud), abs=0.01)
    assert screw.length == inch(0.5)
    assert screw.head_diameter > 14.7 + 1  # it covers the bore
    assert not r.washers
    assert_sound(a)


def test_shaft_end_screw_needs_no_other_part() -> None:
    a, shaft, _ = shaft_with_hub(0)
    r = fasten(a, shaft["end_tap"], [], head="shaft_end")
    assert a.locate(r.fasteners[0]).origin == pytest.approx((0, 0, 100))
    assert r.stacks[0].grip == 0
    assert_sound(a)


def test_shaft_end_screw_that_would_not_reach_the_hub() -> None:
    a, shaft, hub = shaft_with_hub(-2)
    with pytest.raises(FastenError, match="stands out past hub"):
        fasten(a, shaft["end_tap"], [hub], head="shaft_end")
    a2, top, low = two_plates()
    with pytest.raises(FastenError, match="needs a tapped shaft end"):
        fasten(a2, top["top"], [low], head="shaft_end")


def test_a_head_without_a_list_of_lengths_says_what_to_pass() -> None:
    a, tube, plate = tube_and_plate()
    # 1.25 in of parts, a nut of 8 mm and two threads of 1.27 mm: about 1.67 in.
    with pytest.raises(FastenError, match=r"at least 1\.6\d+ in .* pass length="):
        fasten(a, plate["top"], [tube], thread="1/4-20", head="hex", reason="ours")
    fasten(a, plate["top"], [tube], thread="1/4-20", head="hex", reason="ours", length=inch(1.75))
    assert_sound(a)


def test_a_bolt_may_not_destroy_a_thread_on_the_far_side() -> None:
    a, tube, plate = tube_and_plate(face="top")
    tube.item.drill("bottom", 100, 0, Hole(TAPPED, thread="10-32"), through="wall")
    with pytest.raises(FastenError, match="threaded hole on its bottom"):
        fasten(a, plate["top"], [tube])


def test_mount_and_fasten_undoes_the_mount_when_it_fails() -> None:
    a = Assembly("t")
    tube = a.add(RectTube(length=300), "tube", at=Frame.identity())
    plate = a.add(Plate(thickness=QUARTER, size=(80, 40)), "plate")
    with pytest.raises(FastenError):
        mount_and_fasten(a, plate["bottom"], tube["left"].shifted(x=100), points=[(39, 0)])
    assert not plate.is_placed
    assert a.joins == []


# The list for the hardware drawers ---------------------------------------------------------------------


def test_fastener_list_groups_what_is_the_same() -> None:
    a, tube, plate = tube_and_plate()
    fasten(a, plate["top"], [tube], points=[(-25.4, 0), (25.4, 0)], crush="sleeve")
    lid = a.add(Plate(thickness=EIGHTH, size=(80, 40)), "lid")
    a.mount(lid["bottom"], tube["top"].shifted(x=220))
    fasten(a, lid["top"], [tube], points=[(-25.4, 0), (0, 0), (25.4, 0)], into="tapped")
    lines = fastener_list(a)
    assert [(n.kind, n.thread, n.quantity) for n in lines] == [
        ("screw", "10-32", 3), ("screw", "10-32", 2), ("nut", "10-32", 2), ("spacer", "", 2),
    ]  # fmt: skip
    assert lines[0].length < lines[1].length
    assert lines[0].threadlocker == 3
    assert sum(isinstance(n.item, Nut) for n in a.nodes.values()) == 2
    text = fastener_table(lines)
    assert "10-32 x 1-3/4 in socket head screw" in text
    assert "threadlocker on 3" in text


def test_rays_find_the_walls_of_a_tube() -> None:
    mesh = geometry.mesh(RectTube(length=100))
    (straight, outside, along) = (
        crossings(mesh, np.array([(50.0, 1.0, -100.0)]), (0, 0, 1))[0],
        crossings(mesh, np.array([(150.0, 0.0, -100.0)]), (0, 0, 1))[0],
        crossings(mesh, np.array([(-5.0, 0.3, 0.2)]), (1, 0, 0))[0],
    )
    assert np.allclose(straight, [(74.6, 77.775), (122.225, 125.4)])
    assert outside == along == []


@pytest.mark.parametrize("tilt", [0, 6e-17, -6e-17, 1e-16, -1e-16])
def test_a_ray_along_an_edge_of_the_outline_still_finds_the_wall(tilt: float) -> None:
    """A hole in line with an inner corner had no wall round it, so it was called too close to the edge."""
    for i in range(20):
        x, y = 7.3 + 1.7 * i, 9.1 + 0.9 * i
        plate = Plate(thickness=6, outline=((0, 0), (80, 0), (80, 50), (x, 50), (x, y), (0, y)))
        mesh = geometry.mesh(plate)
        low = mesh.vertices.min(axis=0)
        for way in ((tilt, 1, 0), (tilt, -1, 0)):
            stretches = crossings(mesh, np.array([low + np.array((x, y / 2, 3))]), way)[0]
            assert any(start < -y / 2 + 0.01 and end > y / 2 - 0.01 for start, end in stretches)
