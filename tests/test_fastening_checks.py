"""The fastening checks, one planted fault at a time, and clean joints that must stay quiet."""

from __future__ import annotations

from dataclasses import replace

import pytest

from frccad.checks import fastening  # noqa: F401 - registers the checks
from frccad.checks.context import Context
from frccad.checks.findings import Finding, Report, Severity, run_checks
from frccad.core.assembly import Assembly, Node
from frccad.core.frames import Frame
from frccad.core.interfaces import Hole
from frccad.generators.fastening import Fastening, fasten, rivet
from frccad.parts.fasteners import BlindRivet, Nut, Screw, hex_key_reach, thread
from frccad.parts.gussets import Gusset
from frccad.parts.stock import HexShaft, Plate, RectTube, TappedEnd
from frccad.units import inch

E, W, U, I = Severity.ERROR, Severity.WARNING, Severity.UNRESOLVED, Severity.INFO  # noqa: E741
TWO = ((-25.4, 0.0), (25.4, 0.0))


def report(a: Assembly, **options) -> Report:
    return run_checks(Context(a, options=options), only=["fastening"])


def found(a: Assembly, check: str, severity: Severity, **options) -> list[Finding]:
    r = report(a, **options)
    crashed = [f for f in r.findings(U) if "the check itself failed" in f.message]
    assert not crashed, crashed[0].message
    return [f for f in r.findings(severity) if f.check == f"fastening.{check}"]


def joint(
    *, wall=0.125, material="6061-T6", points=TWO, face="left", thick=0.25, crush: str | None = "sleeve", **k
) -> tuple[Assembly, Node, Node, Fastening]:
    a = Assembly("joint")
    tube = a.add(RectTube(length=300, wall=inch(wall)), "tube", at=Frame.identity())
    plate = a.add(Plate(thickness=inch(thick), size=(80, 40), material=material), "plate")
    a.mount(plate["bottom"], tube[face].shifted(x=100))
    r = fasten(a, plate["top"], [tube], points=points, crush=crush, **k)  # type: ignore[arg-type]
    return a, tube, plate, r


# Clean joints ------------------------------------------------------------------------------------------


@pytest.mark.parametrize("options", [{}, {"crush": "block"}, {"head": "socket", "washers": "both"}])
def test_a_good_bolted_joint_is_quiet(options) -> None:
    a, *_ = joint(**options)
    r = report(a)
    assert r.findings() == []
    examined = {x.id: x.examined for x in r.results}
    assert examined["fastening.engagement"] == 2
    assert examined["fastening.nut-access"] == 2
    assert examined["fastening.rivets"] == 0  # nothing to look at is not a pass


def test_a_good_riveted_corner_is_quiet() -> None:
    a = Assembly("corner")
    rail = a.add(RectTube(length=300), "rail", at=Frame.identity())
    cross = a.add(RectTube(length=200), "cross")
    a.mount(cross["start"], rail["left"].shifted(x=150))
    g = a.add(Gusset(kind="T-Shape"), "gusset")
    a.mount(g["mount"], rail["top"].shifted(x=150))
    rivet(a, g["top"], [rail, cross])
    assert report(a).findings() == []


def test_a_screw_in_a_shaft_end_is_quiet() -> None:
    a = Assembly("t")
    tap = TappedEnd("10-32", inch(0.159), 20)
    shaft = a.add(HexShaft(length=100, end_tap=tap), "shaft", at=Frame.identity())
    cap = a.add(Plate(thickness=inch(0.125), size=(30, 30)), "cap")
    a.mount(cap["bottom"], shaft["end_tap"])
    fasten(a, shaft["end_tap"], [cap])
    assert report(a).findings() == []


# Length and engagement ---------------------------------------------------------------------------------


@pytest.mark.parametrize(
    ("length", "severity", "text"),
    [
        (1.5, W, "threads of"),  # ends level with the nut
        (2.0, W, "a shorter one is made"),
        (2.5, E, "unthreaded part"),  # 1.625 in of plain shank in 1.25 in of parts
    ],
)
def test_wrong_screw_length(length, severity, text) -> None:
    a, _, _, r = joint()
    r.fasteners[0].item = Screw(length=inch(length))
    (f,) = found(a, "engagement", severity)
    assert text in f.message
    assert r.fasteners[0].name in f.parts


def test_screw_that_misses_the_nylon_is_an_error() -> None:
    a, _, _, r = joint()
    r.fasteners[0].item = Screw(length=inch(1.25))  # the nut sits where the parts end
    (f,) = found(a, "engagement", E)
    assert "short of the end" in f.message


def test_bottoming_screw() -> None:
    a = Assembly("t")
    tap = TappedEnd("10-32", inch(0.159), 10)
    shaft = a.add(HexShaft(length=100, end_tap=tap), "shaft", at=Frame.identity())
    cap = a.add(Plate(thickness=inch(0.125), size=(30, 30)), "cap")
    a.mount(cap["bottom"], shaft["end_tap"])
    r = fasten(a, shaft["end_tap"], [cap])
    r.fasteners[0].item = Screw(length=inch(0.625))  # 15.9 mm into 3.2 + 10 mm
    (f,) = found(a, "engagement", E)
    assert "hits the bottom" in f.message
    assert "2.7 mm too long" in f.message


def test_four_threads_in_an_eighth_wall_are_a_warning_with_a_load() -> None:
    a, tube, *_ = joint(face="top", thick=0.125, crush=None, into="tapped")
    (f,) = found(a, "engagement", W)
    assert "4.0 threads in tube" in f.message
    assert "506 lbf" in f.message  # worked by hand in docs/research/09
    assert tube.name in f.parts


def test_no_nut_and_wrong_nut() -> None:
    a, _, _, r = joint()
    del a.nodes[r.nuts[0].name]
    (f,) = found(a, "engagement", E)
    assert "nothing holds" in f.message
    a, _, _, r = joint()
    r.nuts[0].item = Nut(thread="1/4-20")
    assert any("is 10-32 but" in f.message for f in found(a, "engagement", E))


def test_length_nobody_lists_is_unresolved() -> None:
    a, _, _, r = joint()
    r.fasteners[0].item = Screw(length=inch(1.75), material="stainless")
    (f,) = found(a, "engagement", U)
    assert "may not be for sale" in f.message


# Holes -------------------------------------------------------------------------------------------------


def test_fastener_without_a_hole() -> None:
    a, tube, _, r = joint(points=[(0, 0)])
    tube.item.holes.clear()
    (f,) = found(a, "holes", E)
    assert "runs into solid material of tube" in f.message
    assert set(f.parts) == {r.fasteners[0].name, "tube"}


def test_a_part_moved_after_fastening_is_caught() -> None:
    a, _, plate, _ = joint()
    plate.item.holes = [h for h in plate.item.holes if h.x < 0]
    assert len(found(a, "holes", E)) == 1


def test_hole_without_a_fastener() -> None:
    a, _, plate, _ = joint()
    plate.item.drill("top", 0, 12, thread("10-32").hole("close"))
    (f,) = found(a, "holes", W)
    assert "1 of 3 fastener holes in plate" in f.message
    plate.item.drill("top", 0, -14, Hole(6.0))  # not a fastener hole, so nothing to say
    assert len(found(a, "holes", W)) == 1


def test_hole_that_is_too_small() -> None:
    a, tube, _, _ = joint(points=[(0, 0)])
    tube.item.holes[0] = type(tube.item.holes[0])("left", 100, 0, Hole(4.5, for_fastener="10-32"))
    (f,) = found(a, "holes", E)
    assert "smaller than" in f.message


def test_spare_holes_of_a_shared_part_are_only_worth_knowing() -> None:
    a = Assembly("t")
    rail = RectTube(length=200)
    left = a.add(rail, "left", at=Frame.identity())
    a.add(rail, "right", at=Frame.at(y=300))
    plate = a.add(Plate(thickness=6, size=(60, 40)), "plate")
    a.mount(plate["bottom"], left["left"].shifted(x=50))
    fasten(a, plate["top"], [left], crush="sleeve")
    (f,) = found(a, "holes", I)
    assert "the same part is used at left" in f.message
    assert found(a, "holes", W) == []


def test_floating_head_and_lonely_nut() -> None:
    a, _, _, r = joint(points=[(0, 0)])
    a.add(Nut(), "lost", at=Frame.at(z=200))
    assert [f.parts for f in found(a, "holes", E)] == [("lost",)]
    lifted = a.locate(r.fasteners[0]).shifted(z=-3.0)
    a.nodes[r.fasteners[0].name].placed_by = None
    a.nodes[r.fasteners[0].name].fixed_at = lifted
    assert any("floats 3.0 mm" in f.message for f in found(a, "holes", E))


def test_head_that_pulls_through() -> None:
    a = Assembly("t")
    base = a.add(Plate(thickness=6, size=(60, 60)), "base", at=Frame.identity())
    lid = a.add(Plate(thickness=6, size=(60, 60)), "lid")
    a.mount(lid["bottom"], base["top"])
    fasten(a, lid["top"], [base])
    lid.item.holes = [replace(lid.item.holes[0], hole=Hole(7.5, for_fastener="10-32"))]
    (f,) = found(a, "holes", E)
    assert "pull through the 7.5 mm hole" in f.message


# Access ------------------------------------------------------------------------------------------------


def test_screw_that_cannot_go_in() -> None:
    a, _, plate, r = joint(face="top", thick=0.125, crush=None, into="tapped")
    lid = a.add(Plate(thickness=5, size=(80, 40)), "lid")
    a.mount(lid["bottom"], plate["top"], gap=8)
    (f,) = found(a, "access", W)
    assert "lid is in the way" in f.message
    assert {n.name for n in r.fasteners} <= set(f.parts)


def test_screw_with_its_head_inside_the_tube() -> None:
    a = Assembly("t")
    tube = a.add(RectTube(length=300), "tube", at=Frame.identity())
    plate = a.add(Plate(thickness=inch(0.125), size=(80, 40)), "plate")
    a.mount(plate["bottom"], tube["top"].shifted(x=100))
    fasten(a, plate["top"], [tube], near_wall=True, head_on=tube)
    (f,) = found(a, "access", W)
    assert "face the inside of tube" in f.message


def test_long_screw_that_hits_the_far_wall_on_its_way_in() -> None:
    a = Assembly("t")
    tube = a.add(RectTube(length=300, height=inch(1)), "tube", at=Frame.identity())
    plate = a.add(Plate(thickness=inch(0.125), size=(80, 20)), "plate")
    a.mount(plate["bottom"], tube["top"].shifted(x=100))
    fasten(a, plate["top"], [tube], near_wall=True, head_on=tube)
    (f,) = found(a, "access", E)  # 15.9 mm of screw and 4.8 mm of head do not fit in 19 mm
    assert "tube is in the way" in f.message


def test_rivet_that_no_tool_reaches() -> None:
    a, node = riveted()
    a.add(Plate(thickness=5, size=(40, 40)), "roof", at=Frame.at(x=100, z=60))
    (f,) = found(a, "access", W)
    assert "roof leaves no straight line" in f.message
    assert node.name in f.parts


def test_room_for_the_screw_but_not_for_a_tool() -> None:
    a, _, plate, _ = joint(face="top", thick=0.125, crush=None, into="tapped")
    lid = a.add(Plate(thickness=5, size=(80, 40)), "lid")
    a.mount(lid["bottom"], plate["top"], gap=20)  # 13 mm of screw fits; a 5/32 key needs 24 mm
    severity, text = (U, "no hex key") if hex_key_reach(inch(5 / 32)) is None else (W, "no straight driver")
    (f,) = found(a, "access", severity)
    assert text in f.message


def test_nut_inside_a_closed_tube() -> None:
    a, _, _, r = joint(face="top", thick=0.25, crush=None, near_wall=True)
    (f,) = found(a, "nut-access", W)
    assert "inside tube" in f.message
    assert {n.name for n in r.nuts} <= set(f.parts)


def test_nut_in_a_corner_depends_on_the_socket() -> None:
    a, _, _, _ = joint(points=[(0, 0)])
    a.add(Plate(thickness=5, size=(40, 40)), "wall", at=Frame.looking((106.5, -30, 0), "+X", "+Y"))
    (f,) = found(a, "nut-access", U)  # 6.5 mm from the axis, and nobody publishes socket sizes
    assert f.measured == pytest.approx(13.0, abs=0.3)
    assert found(a, "nut-access", U, socket_od_mm={"3/8": 12.5}) == []
    assert "does not fit" in found(a, "nut-access", W, socket_od_mm={"3/8": 14.0})[0].message


# Clamping, edges and materials -------------------------------------------------------------------------


@pytest.mark.parametrize(("wall", "severity"), [(1 / 16, E), (0.125, W)])
def test_bolts_that_crush_a_tube(wall, severity) -> None:
    a, *_ = joint(wall=wall, crush=None)
    (f,) = found(a, "crush", severity)
    assert "tube" in f.parts
    assert f.measured == pytest.approx(inch(1 - 2 * wall), abs=0.02)


@pytest.mark.parametrize(("x", "severity"), [(-34.0, E), (-31.5, W)])
def test_holes_near_an_edge(x, severity) -> None:
    """The plate ends at x=-40: 6.0 mm is 1.2 diameters and 8.5 mm is 1.8."""
    a, *_ = joint(points=[(x, 0), (25.4, 0)])
    (f,) = found(a, "edge-distance", severity)
    assert "plate" in f.parts
    assert f.measured == pytest.approx(40 + x, abs=0.1)


def test_plastic_wants_more_edge() -> None:
    at = [(-29.0, 0), (25.4, 0)]  # 11.0 mm is 2.3 diameters
    assert found(joint(points=at)[0], "edge-distance", W) == []
    assert len(found(joint(points=at, material="polycarbonate")[0], "edge-distance", W)) == 1


def test_holes_too_close_together() -> None:
    a, _, plate, _ = joint(points=[(0, 0)])
    plate.item.drill("top", 9.0, 0, Hole(5.0))
    (f,) = found(a, "edge-distance", W)
    assert f.measured == pytest.approx(9.0 - (5.0 + inch(0.196)) / 2, abs=0.01)
    plate.item.drill("top", -5.5, 0, Hole(5.0))
    assert len(found(a, "edge-distance", E)) == 1


def test_threadlocker_on_polycarbonate() -> None:
    a, _, _, r = joint(material="polycarbonate", threadlocker=True, points=[(0, 0)])
    (f,) = found(a, "threadlocker", E)
    assert "polycarbonate (plate)" in f.message
    assert any("cracks it" in n for n in r.notes)


def test_screws_that_can_shake_loose() -> None:
    a, *_ = joint(nut="plain")
    assert len(found(a, "threadlocker", W)) == 1
    a, _, _, r = joint(face="top", thick=0.125, crush=None, into="tapped", threadlocker=False)
    (f,) = found(a, "threadlocker", W)
    assert "2 screws" in f.message
    assert len(r.fasteners) == 2


def test_odd_thread_needs_a_reason() -> None:
    a, *_ = joint(thread="M5")
    (f,) = found(a, "threads", W)
    assert "2 M5 screws" in f.message
    assert found(joint(thread="M5", reason="sensor holes are M5")[0], "threads", W) == []


# Rivets ------------------------------------------------------------------------------------------------


def riveted(thick: float = 0.125) -> tuple[Assembly, Node]:
    a = Assembly("t")
    tube = a.add(RectTube(length=300), "tube", at=Frame.identity())
    plate = a.add(Plate(thickness=inch(thick), size=(80, 40)), "plate")
    a.mount(plate["bottom"], tube["top"].shifted(x=100))
    r = rivet(a, plate["top"], [tube])
    return a, r.fasteners[0]


def test_rivet_outside_its_grip_range() -> None:
    a, node = riveted()
    assert report(a).findings() == []
    node.item = BlindRivet(part_number="M50345", stack=inch(0.125))  # grips 0.020 to 0.125 in
    (f,) = found(a, "rivets", E)
    assert "0.250 in, outside its grip range of 0.02 to 0.125" in f.message


def test_rivet_in_the_wrong_hole() -> None:
    a, _ = riveted()
    plate = a.nodes["plate"].item
    hole = plate.holes[0]
    plate.holes[0] = type(hole)(hole.face, hole.x, hole.y, Hole(5.6))
    (f,) = found(a, "rivets", E)
    assert "5.60 mm hole in plate" in f.message
