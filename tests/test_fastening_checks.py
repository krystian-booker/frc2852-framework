"""The fastening checks, one planted fault at a time, and clean joints that must stay quiet."""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass, replace
from typing import Any

import pytest

from frccad.checks import fastening, structure  # noqa: F401 - registers the checks
from frccad.checks.context import Context
from frccad.checks.findings import Finding, Report, Severity, run_checks
from frccad.core.assembly import Assembly, Node
from frccad.core.features import made
from frccad.core.frames import Frame
from frccad.core.interfaces import Hole, HolePattern, Interface
from frccad.core.part import LOD, Mirrored, Origin, Part
from frccad.generators.electronics import Spot, electronics_tray, fasten_devices
from frccad.generators.fastening import Fastening, fasten, rivet
from frccad.parts.electrical import Wire, device
from frccad.parts.fasteners import BlindRivet, Nut, Screw, ShoulderScrew, TeeNut, hex_key_reach, thread
from frccad.parts.gussets import Gusset
from frccad.parts.motors import motor
from frccad.parts.spacers import TurnedSpacer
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


def test_a_hole_that_is_wide_enough_but_out_of_place() -> None:
    a, _, plate, r = joint(points=[(0, 0)])
    assert isinstance(plate.item, Plate)
    plate.item.holes = [replace(plate.item.holes[0], x=plate.item.holes[0].x + 1.6)]
    (f,) = found(a, "holes", E)
    assert f"the hole in plate is 1.60 mm out of place for {r.fasteners[0].name}" in f.message
    assert "larger" not in f.fix.partition(":")[0]
    assert f.measured == pytest.approx(1.6)


def test_a_screw_that_cuts_the_edge_of_a_hole_it_does_not_use() -> None:
    """Its tip meets the edge of a 6 mm hole behind the nut. That is an overlap, and not a bad screw hole."""
    a, _, _, _ = joint(points=[(0, 0)], length=inch(2.0))
    behind = Plate(thickness=3, size=(80, 80))
    behind.drill("top", 2, 0, 6)
    a.add(behind, "behind", at=Frame.looking((100, -24, 0), "+Y", "+X"))
    assert [f.message for f in found(a, "holes", E)] == []
    both = run_checks(Context(a), only=["geometry.interference"]).findings(E)
    assert ["behind" in f.message for f in both] == [True]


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


def test_an_empty_hole_is_listed_once_when_the_structure_check_finds_it_too() -> None:
    a, tube, *_ = joint()
    tube.item.drill("left", 200, 0, Hole(5.0, for_fastener="10-32"), through="wall")  # type: ignore[union-attr]
    both = run_checks(Context(a), only=["fastening.holes", "structure.empty-holes"])
    assert [f.check for f in both.findings(W)] == ["structure.empty-holes"]
    assert [f.check for f in both.repeats()] == ["fastening.holes"]
    assert [f.check for f in run_checks(Context(a), only=["fastening.holes"]).findings(W)] == [
        "fastening.holes"
    ]


def test_an_empty_hole_that_the_structure_check_accepts_is_still_reported() -> None:
    a, tube, *_ = joint()
    hole = Hole(5.0, for_fastener="10-32")
    tube.item.drill("left", 200, 0, hole, through="wall")  # type: ignore[union-attr]
    tube.item.drill("left", 220, 0, hole, through="wall", reason="open: zip tie")  # type: ignore[union-attr]
    both = run_checks(Context(a), only=["fastening.holes", "structure.empty-holes"])
    assert {f.check for f in both.findings(W)} == {"fastening.holes", "structure.empty-holes"}


# Access ------------------------------------------------------------------------------------------------


@dataclass(eq=False, kw_only=True)
class Case(Part):
    """A closed box in one piece, with room inside."""

    size: tuple[float, float, float] = (400.0, 200.0, 200.0)

    def interfaces(self) -> Mapping[str, Interface]:
        return {}

    def build(self, lod: LOD) -> Any:
        from build123d import Box

        x, y, z = self.size
        return Box(x, y, z) - Box(x - 10, y - 10, z - 10)


def covered() -> tuple[Assembly, Node, Fastening]:
    """Two screws in a tapped tube, with a lid 8 mm over the plate they hold."""
    a, _, plate, r = joint(face="top", thick=0.125, crush=None, into="tapped")
    lid = a.add(Plate(thickness=5, size=(80, 60)), "lid")
    a.mount(lid["bottom"], plate["top"], gap=8)
    return a, lid, r


def test_screws_that_go_in_before_the_part_over_them_are_a_note() -> None:
    a, lid, r = covered()
    assert not found(a, "access", W)
    (f,) = found(a, "access", I)
    assert "in before lid" in f.message
    assert {n.name for n in r.fasteners} <= set(f.parts)
    # The lid may be held too, as long as what holds it comes out first.
    post = a.add(Plate(thickness=6, size=(80, 60)), "post")
    a.mount(post["bottom"], lid["top"])
    fasten(a, post["top"], [lid], points=((-25, 25), (25, 25)), into="tapped")
    assert not found(a, "access", W)


def test_screw_that_cannot_go_in() -> None:
    """The lid is shut in a case, so no order of assembly gets the screws past it."""
    a, _, r = covered()
    a.add(Case(), "case", at=Frame.at(150, 0, 25))
    (f,) = found(a, "access", W)
    assert "lid is in the way" in f.message
    assert {n.name for n in r.fasteners} <= set(f.parts)


class Ball(Plate):
    """A flat game piece."""

    default_origin = Origin.REFERENCE


@pytest.mark.parametrize(("kind", "notes"), [(Plate, 1), (Ball, 0)])
def test_a_game_piece_is_not_in_the_way_of_a_screw(kind, notes) -> None:
    a, _, plate, _ = joint(face="top", thick=0.125, crush=None, into="tapped")
    a.mount(a.add(kind(thickness=5, size=(80, 60)), "over")["bottom"], plate["top"], gap=8)
    assert len(found(a, "access", I)) == notes
    assert not found(a, "access", W)


def test_a_wire_through_a_plate_stops_nothing() -> None:
    """It has a corner on both sides of the hole, and comes out all the same: it bends."""
    a = Assembly("t")
    plate = Plate(thickness=6, size=(80, 60))
    plate.drill("top", 0, 0, 10)
    a.add(plate, "plate", at=Frame.identity())
    a.add(
        Wire(gauge_awg=12, path=((-60, 0, 40), (0, 0, 40), (0, 0, -40), (60, 0, -40))),
        "wire",
        at=Frame.identity(),
    )
    study = fastening._study(Context(a))
    for part in study.parts:
        assert fastening._comes_off(study, part, study.parts) == set()


def test_a_plate_that_only_moves_about_in_a_room_is_not_off() -> None:
    """It has free space on every side, and further on a wall."""
    a = Assembly("t")
    a.add(Plate(thickness=5, size=(40, 40)), "lid", at=Frame.identity())
    for i, way in enumerate(("+X", "-X", "+Y", "-Y", "+Z", "-Z")):
        a.add(Plate(thickness=3, size=(200, 200)), f"wall{i}", at=Frame.looking((0, 0, 0), way).shifted(z=80))
    study = fastening._study(Context(a))
    lid, *walls = study.parts
    assert fastening._comes_off(study, lid, study.parts) == {w.path for w in walls}
    assert not fastening._comes_off(study, lid, study.parts[:-1])


def test_a_closed_case_does_not_come_off_over_what_is_in_it() -> None:
    """Its walls are 5 mm thick and so is the plate, and the case is 200 to 400 mm wide."""
    a = Assembly("t")
    a.add(Plate(thickness=5, size=(40, 40)), "roof", at=Frame.at(100, 0, 60))
    a.add(Case(), "case", at=Frame.at(100, 0, 60))
    study = fastening._study(Context(a))
    roof, case = study.parts
    assert fastening._comes_off(study, case, study.parts) == {"roof"}
    assert fastening._comes_off(study, roof, study.parts) == {"case"}
    a.nodes["roof"].fixed_at = Frame.at(100, 0, 260)  # beside it, in one of the six directions
    study = fastening._study(Context(a))
    assert fastening._comes_off(study, study.parts[1], study.parts) == set()


def test_a_screw_that_goes_in_early_still_needs_a_tool() -> None:
    """The lid comes off. The tube over it stays, because its own screw is shut in, so no driver fits."""
    a, _, r = covered()
    roof = a.add(RectTube(length=200, height=inch(1)), "roof", at=Frame.at(0, 0, 55))
    side = a.add(Plate(thickness=inch(0.125), size=(80, 20)), "side")
    a.mount(side["bottom"], roof["top"].shifted(x=100))
    assert not found(a, "access", W)  # the roof can go on last
    fasten(a, side["top"], [roof], near_wall=True, head_on=roof)
    assert "in before lid" in found(a, "access", I)[0].message
    (f,) = found(a, "access", U if hex_key_reach(inch(5 / 32)) is None else W)
    assert "no straight driver" in f.message
    assert {n.name for n in r.fasteners} == set(f.parts)


def test_two_plates_that_cover_each_others_screws() -> None:
    """Neither screw comes out before the other."""
    a = Assembly("t")
    plate = lambda: Plate(thickness=6, size=(80, 60))  # noqa: E731
    low = a.add(plate(), "low", at=Frame.identity())
    one, two, high = (a.add(plate(), name) for name in ("one", "two", "high"))
    a.mount(one["bottom"], low["top"])
    a.mount(two["bottom"], one["top"], gap=8)
    a.mount(high["bottom"], two["top"])
    fasten(a, one["top"], [low], points=((-25, 0),), into="tapped")
    fasten(a, two["bottom"], [high], points=((-25, 20),), into="tapped")
    assert {f.parts[0] for f in found(a, "access", W)} >= {"one", "two"}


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
    """The roof is shut in a case, so it is there when the rivet goes in."""
    a, node = riveted()
    a.add(Plate(thickness=5, size=(40, 40)), "roof", at=Frame.at(x=100, z=60))
    (f,) = found(a, "access", I)
    assert f"put {node.name} in before roof. It leaves no room for a tool" in f.message
    assert found(a, "access", W) == []
    a.add(Case(), "case", at=Frame.at(100, 0, 60))
    (f,) = found(a, "access", W)
    assert "roof leaves no straight line" in f.message
    assert node.name in f.parts


def test_room_for_the_screw_but_not_for_a_tool() -> None:
    a, _, plate, _ = joint(face="top", thick=0.125, crush=None, into="tapped")
    lid = a.add(Plate(thickness=5, size=(80, 40)), "lid")
    a.mount(lid["bottom"], plate["top"], gap=20)  # 13 mm of screw fits; a 5/32 key needs 24 mm
    (f,) = found(a, "access", I)  # nothing holds the lid, so it can go on last
    assert "in before lid. It leaves no room for a tool" in f.message
    assert found(a, "access", W) == found(a, "access", U) == []
    a.add(Case(), "case", at=Frame.at(150, 0, 40))  # now the lid is there first
    severity, text = (U, "no hex key") if hex_key_reach(inch(5 / 32)) is None else (W, "no straight driver")
    (f,) = found(a, "access", severity)
    assert text in f.message


def test_a_plate_with_its_own_screws_goes_on_after_the_screws_that_face_it() -> None:
    """A gearbox plate 20 mm inside an upright. Its screws face the upright, and hold only the plate."""
    a, _, plate, r = joint(face="top", thick=0.125, crush=None, into="tapped")
    upright = a.add(Plate(thickness=5, size=(120, 90)), "upright")
    a.mount(upright["bottom"], plate["top"], gap=20)
    post = a.add(Plate(thickness=6, size=(120, 20)), "post")
    a.mount(post["bottom"], upright["top"].shifted(y=35))
    fasten(a, post["top"], [upright], points=((-50, 0), (50, 0)), into="tapped")
    assert found(a, "access", W) == found(a, "access", U) == []
    (f,) = found(a, "access", I)
    assert "in before upright. It leaves no room for a tool" in f.message
    assert {n.name for n in r.fasteners} <= set(f.parts)


def test_two_plates_that_leave_each_others_screws_no_room_for_a_tool() -> None:
    """The heads fit in the 26 mm between them, but no tool reaches the screw of whichever goes on second."""
    a = Assembly("t")
    plate = lambda: Plate(thickness=6, size=(160, 120))  # noqa: E731
    low = a.add(plate(), "low", at=Frame.identity())
    one, two, high = (a.add(plate(), name) for name in ("one", "two", "high"))
    a.mount(one["bottom"], low["top"])
    a.mount(two["bottom"], one["top"], gap=26)
    a.mount(high["bottom"], two["top"])
    first = fasten(a, one["top"], [low], points=((0, -20),), into="tapped")
    second = fasten(a, two["bottom"], [high], points=((0, 20),), into="tapped")
    severity = U if hex_key_reach(inch(5 / 32)) is None else W
    (f,) = found(a, "access", severity)
    assert "no straight driver" in f.message
    assert set(f.parts) == {first.fasteners[0].name, second.fasteners[0].name}
    assert found(a, "access", I) == []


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


@dataclass(eq=False, kw_only=True)
class Block(Part):
    """A printed block, 20 mm thick, with a hole down through it and a hexagonal pocket from below."""

    flats: float  # mm across the pocket
    floor: float = 0.0  # mm of plastic that closes the pocket again

    name = "block"

    def interfaces(self) -> Mapping[str, Interface]:
        return {"top": Interface("top", Frame.at(z=20), HolePattern(((0, 0),), Hole(5.1)))}

    def build(self, lod: LOD) -> Any:
        from build123d import Box, Cylinder, Pos, RegularPolygon, extrude

        pocket = extrude(RegularPolygon(self.flats / 2, 6, major_radius=False), 10 - self.floor)
        return (
            Pos(0, 0, 10) * Box(40, 40, 20)
            - Pos(0, 0, 10) * Cylinder(2.55, 20)
            - Pos(0, 0, self.floor) * pocket
        )


def pocketed(clearance: float, floor: float = 0.0) -> Assembly:
    """A plate on a block, with a screw down into a nut that sits against the end of the pocket."""
    a = Assembly("t")
    nut = Nut(thread="10-32")
    a.add(Block(flats=nut.across_flats + clearance, floor=floor), "block", at=Frame.identity())
    plate = Plate(thickness=6, size=(40, 40))
    plate.drill("top", 0, 0, 5.1)
    a.add(plate, "plate", at=Frame.at(z=20))
    screw = Screw(thread="10-32", length=inch(0.875), head="socket")
    a.add(screw, "screw", at=Frame.looking((0, 0, 26), "-Z", "+X"))
    a.add(nut, "nut", at=Frame.looking((0, 0, 10), "-Z", "+X"))
    return a


def test_a_nut_slides_into_a_pocket_of_its_own_shape() -> None:
    """The pocket holds the nut as well, so it needs no room for a socket."""
    r = report(pocketed(0.3))
    assert {x.id: x.examined for x in r.results}["fastening.nut-access"] == 1
    assert [f for f in r.findings() if f.check == "fastening.nut-access"] == []


@pytest.mark.parametrize(("clearance", "floor"), [(-0.4, 0.0), (0.3, 3.0)])
def test_a_nut_that_does_not_go_into_its_pocket(clearance, floor) -> None:
    """The pocket is too small, or shut in below."""
    (f,) = found(pocketed(clearance, floor), "nut-access", E)
    assert "block is in the way when nut goes on" in f.message


def test_a_part_in_front_of_a_nut_pocket() -> None:
    a = pocketed(0.3)
    a.add(Plate(thickness=5, size=(40, 40)), "lid", at=Frame.at(z=-5))
    (f,) = found(a, "nut-access", W)
    assert "lid is in the way when nut goes on" in f.message


def test_the_nuts_of_an_electronics_tray_go_in() -> None:
    tray = electronics_tray({"power": Spot(device("rev.mini-power-module"), 0, 0)}, size=(160, 140))
    assert fasten_devices(tray) == ["power"]
    assert found(tray, "nut-access", E) == []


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


@pytest.mark.parametrize(("apart", "warned"), [(12.7, False), (11.8, True)])
@pytest.mark.parametrize("size", [0.196, 7 / 32])
def test_the_distance_between_screws_counts_in_screws_and_not_in_holes(apart, warned, size) -> None:
    """Aluminum Design Manual 2015, J.5.2: 2.5 x the nominal diameter of the screw, 12.07 mm for a #10."""
    a = Assembly("two screws")
    plate = a.add(Plate(thickness=inch(0.25), size=(80, 80)), "plate", at=Frame.identity())
    for x in (0, apart):
        plate.item.drill("top", x, 0, Hole(inch(size), for_fastener="10-32"))
    assert bool(found(a, "edge-distance", W)) is warned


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


def test_a_tee_nut_is_hardware_that_pulls_against_the_far_side_of_the_wood() -> None:
    def bolted(hole: float) -> Assembly:
        a, nut = Assembly("t"), TeeNut.for_board(19)
        wood = Plate(thickness=19, size=(80, 80), material="plywood")
        wood.drill("top", 0, 0, Hole(hole))
        board = a.add(wood, "board", at=Frame.identity())
        a.mount(a.add(nut, "tee_nut")["mount"], board["bottom"], contact="press")
        bar = Plate(thickness=6, size=(80, 80))
        bar.drill("top", 0, 0, thread("1/4-20").hole("free"))
        a.mount(a.add(bar, "bar")["bottom"], board["top"])
        screw = Screw(thread="1/4-20", length=inch(0.75), threadlocker=True)
        a.mount(a.add(screw, "screw")["mount"], a.nodes["bar"]["top"])
        return a

    good = bolted(TeeNut().hole.diameter)
    assert found(good, "holes", E) == []
    assert found(good, "engagement", E) == []
    (f,) = found(bolted(25.0), "holes", E)
    assert "mm) can pull through the 25.0 mm hole in board" in f.message
    assert "tee_nut" in f.parts
    good.nodes = {n: node for n, node in good.nodes.items() if "screw" not in n}
    good.joins = [j for j in good.joins if "screw" not in j.moving.node.name + j.fixed.node.name]
    (f,) = [f for f in found(good, "holes", W) if "tee_nut" in f.parts]
    assert "no screw goes into tee_nut" in f.message


def test_rivet_in_the_wrong_hole() -> None:
    a, _ = riveted()
    plate = a.nodes["plate"].item
    hole = plate.holes[0]
    plate.holes[0] = type(hole)(hole.face, hole.x, hole.y, Hole(5.6))
    (f,) = found(a, "rivets", E)
    assert "5.60 mm hole in plate" in f.message


# The stack between the head and the nut ----------------------------------------------------------------


def two_plates(*, gap: float = 0.0, material: str = "6061-T6") -> tuple[Assembly, Node, Node]:
    """Two 1/4 in plates, "top" on "low"."""
    a = Assembly("pair")
    top = a.add(Plate(thickness=6.35, size=(80, 40)), "top", at=Frame.identity())
    low = a.add(Plate(thickness=6.35, size=(80, 40), material=material), "low")
    a.mount(low["top"], top["bottom"], gap=gap)
    return a, top, low


def by_hand(a: Assembly, top: Node, low: Node, screw: Screw, nut_at: float | None = None) -> None:
    """A screw, and a nut ``nut_at`` mm below its head, put in without fasten()."""
    for node in (top, low):
        node.item.drill("top", 0, 0, thread(screw.thread).hole("close"))  # type: ignore[union-attr]
    s = a.add(screw, "screw")
    a.mount(s["mount"], top["top"])
    if nut_at is not None:
        nut = a.add(Nut(thread=screw.thread), "nut")
        a.on_shaft(nut["bore"], s["axis"], at=nut_at, contact="thread")


def test_a_nut_that_floats() -> None:
    a, top, low = two_plates()
    fasten(a, top["top"], [low], points=[(-20, 0), (20, 0)])
    assert not found(a, "holes", E)
    low.item.thickness = 3.175  # type: ignore[union-attr] - somebody changes 1/4 in plate to 1/8 in
    first, second = found(a, "holes", E)
    assert "nut_1 floats 3.2 mm from low" in first.message
    assert "nut_2" in second.message

    a, top, low = two_plates()
    by_hand(a, top, low, Screw(length=inch(1.5)), nut_at=28)
    (f,) = found(a, "holes", E)
    assert f.measured == pytest.approx(28 - 12.7)


def test_a_washer_that_floats() -> None:
    a, top, low = two_plates()
    r = fasten(a, top["top"], [low], washers="nut", length=inch(1.25))
    washer, nut = r.washers[0], r.nuts[0]
    for node, at in ((washer, 15.0), (nut, 15.0 + washer.item.thickness)):  # type: ignore[union-attr]
        join = node.placed_by
        assert join is not None
        moved = replace(join, link=Frame.at(z=at))
        a.joins[a.joins.index(join)] = node.placed_by = moved
    (f,) = found(a, "holes", E)
    assert "nutwasher_1 floats 2.3 mm from low" in f.message


def test_air_between_plates_is_not_a_joint() -> None:
    a, top, low = two_plates(gap=12)
    fasten(a, top["top"], [low], points=[(-20, 0), (20, 0)])
    (f,) = found(a, "crush", E)
    assert "pull top and low together across 12.0 mm of air" in f.message
    a, top, low = two_plates(gap=12.7)
    fasten(a, top["top"], [low], crush="sleeve")
    assert report(a).findings() == []


def test_air_behind_the_flange_of_a_rivet_nut() -> None:
    for gap, faults in ((0.8, 0), (5.0, 1)):  # the flange takes about 0.7 mm
        a = Assembly("joint")
        tube = a.add(RectTube(length=300), "tube", at=Frame.identity())
        plate = a.add(Plate(thickness=6.35, size=(80, 40)), "plate")
        a.mount(plate["bottom"], tube["left"].shifted(x=100), gap=gap)
        fasten(a, plate["top"], [tube], into="rivet_nut")
        assert len(found(a, "crush", E)) == faults


@pytest.mark.parametrize(("node", "what"), [("top", "the head of"), ("low", "nut_1")])
def test_nut_or_washer_that_falls_through_its_hole(node, what) -> None:
    for washers in ("none", "both"):
        a, top, low = two_plates()
        r = fasten(a, top["top"], [low], washers=washers)
        assert not found(a, "holes", E)
        part = a.nodes[node].item
        wide = 9.0 if washers == "none" else 12.0  # a 1/2 in washer is 12.7 mm wide, the nut 9.55
        part.holes = [replace(part.holes[0], hole=Hole(wide, for_fastener="10-32"))]  # type: ignore[union-attr]
        (f,) = found(a, "holes", E)
        assert f"can pull through the {wide:.1f} mm hole in {node}" in f.message
        assert (what if washers == "none" else "washer_1") in f.message
        assert r.fasteners[0].name in f.parts


def test_a_nut_on_a_narrow_spacer_is_fine() -> None:
    a, top, low = two_plates()
    post = a.add(TurnedSpacer(length=10, bore=5.2, outside_diameter=8), "post")  # narrower than the nut
    a.mount(post["start"], low["bottom"])
    fasten(a, top["top"], [low, post])
    assert not found(a, "holes", E)


# How far the screw goes --------------------------------------------------------------------------------


def test_screw_that_runs_into_the_far_wall_of_the_part_it_is_threaded_in() -> None:
    a, tube, *_ = joint(crush=None, into="tapped", points=((0, 0),))
    assert not found(a, "holes", E)
    screw = a.nodes["plate_top_screw_1"]
    screw.item = Screw(length=inch(1.25))  # the far wall starts 1.125 in below the head
    (f,) = found(a, "holes", E)
    assert "runs into solid material of tube" in f.message
    assert f.at is not None
    assert abs(f.at[1]) == pytest.approx(12.7 - 3.175, abs=0.1)
    tube.item.drill("right", 100, 0, 4.2)  # type: ignore[union-attr] - a hole there, but too small
    assert "smaller than" in found(a, "holes", E)[0].message


def test_metric_screws_have_a_plain_shank_too() -> None:
    a, *_ = joint(crush=None, into="tapped", points=((0, 0),), thread="M5", reason="ours", length=12)
    assert not found(a, "engagement", E)
    a.nodes["plate_top_screw_1"].item = Screw(thread="M5", length=30, reason="ours")
    f = found(a, "engagement", E)[0]
    assert "the unthreaded part of plate_top_screw_1 goes 1.7 mm into tube" in f.message
    # LG is 8 mm (Unbrako p. 18) and the plate takes 6.35 mm of it.


def test_a_thread_start_nobody_gives_is_unresolved() -> None:
    a = Assembly("t")
    end = TappedEnd("10-32", inch(0.159), 40)
    shaft = a.add(HexShaft(length=100, end_tap=end), "shaft", at=Frame.identity())
    fasten(a, shaft["end_tap"], [], head="shaft_end", length=inch(1.25))
    assert ["where the thread" in f.message for f in found(a, "engagement", U)] == [True]


def pivot(thick: float) -> Assembly:
    """A lever that turns on a 5/16 in shoulder screw, 3/8 in long, in a tapped base."""
    a = Assembly("t")
    lever = a.add(Plate(thickness=thick, size=(80, 40)), "lever", at=Frame.identity())
    base = a.add(Plate(thickness=12.7, size=(80, 40)), "base")
    a.mount(base["top"], lever["bottom"])
    s = ShoulderScrew(shoulder="5/16", length=inch(0.375), threadlocker=True)
    lever.item.drill("top", 0, 0, 8.1)  # type: ignore[union-attr]
    base.item.drill("top", 0, 0, thread(s.thread).hole("tapped"))  # type: ignore[union-attr]
    n = a.add(s, "pivot")
    a.mount(n["mount"], lever["top"])
    a.mount(n["mount"], base["top"].shifted(z=thick), contact="thread")
    return a


def test_a_shoulder_does_not_go_into_a_tapped_hole() -> None:
    assert not found(pivot(inch(0.375)), "engagement", E)
    (f,) = found(pivot(inch(0.25)), "engagement", E)
    assert "the shoulder of pivot goes 3.2 mm into base" in f.message


def test_a_shoulder_that_is_too_short_clamps_the_pivot() -> None:
    (f,) = found(pivot(inch(0.5)), "engagement", W)
    assert "squeezes the parts that should turn" in f.message


# Devices, blocks, hubs and materials -------------------------------------------------------------------


def test_a_device_with_unknown_ears_is_not_passed() -> None:
    a = Assembly("t")
    pan = a.add(Plate(thickness=3.175, size=(300, 200)), "pan", at=Frame.identity())
    hub = a.add(device("rev.servo-hub"), "hub")
    a.mount(hub["mount"], pan["top"])
    spec = hub["mount"].interface.spec
    assert isinstance(spec, HolePattern)
    x, y = spec.points[0]
    pan.item.drill("top", x, -y, thread("10-32").hole("close"))  # type: ignore[union-attr]
    screw = a.add(Screw(length=inch(0.75)), "screw")
    a.mount(screw["mount"], pan["top"].shifted(x, -y, 6.35), contact="clear")
    nut = a.add(Nut(), "nut")
    a.on_shaft(nut["bore"], screw["axis"], at=6.35 + 3.175, contact="thread")
    (f,) = [f for f in found(a, "engagement", U) if "thickness" in f.message]
    assert set(f.parts) == {"hub", "screw"}
    assert "screw_seat_height" in f.fix


def test_a_crush_block_is_held_by_its_bolts() -> None:
    for thread_name in ("10-32", "M5"):
        a, *_ = joint(crush="block", thread=thread_name, reason="ours")
        r = run_checks(Context(a), only=["fastening", "structure"])
        assert [f for f in r.findings() if f.severity in (E, W)] == []


@pytest.mark.parametrize("proud", [0.0, 1.0])
def test_a_hub_under_a_shaft_end_screw_is_quiet(proud) -> None:
    a = Assembly("t")
    end = TappedEnd("10-32", inch(0.159), 20)
    shaft = a.add(HexShaft(length=100, end_tap=end), "shaft", at=Frame.identity())
    hub = a.add(TurnedSpacer(length=12.7, bore=14.7, outside_diameter=25.4), "hub")
    a.on_shaft(hub["bore"], shaft["axis"], at=100 - 12.7 + proud, contact="clear")
    fasten(a, shaft["end_tap"], [hub], head="shaft_end")
    assert report(a).findings() == []


def test_a_material_nobody_knows_is_unresolved() -> None:
    a, top, low = two_plates(material="unobtainium")
    fasten(a, top["top"], [low])
    (f,) = found(a, "threadlocker", U)
    assert "'unobtainium', the material of low" in f.message


@pytest.mark.parametrize(("hole", "near"), [(5.0, True), (9.0, True), (20.0, False)])
def test_threadlocker_through_a_large_hole_in_polycarbonate(hole, near) -> None:
    """Head, washer and nut all go through the 20 mm hole, so the screw stays away from its wall."""
    a, _, plate, _ = joint(material="polycarbonate", threadlocker=True, points=[(0, 0)])
    assert isinstance(plate.item, Plate)
    plate.item.holes = [replace(plate.item.holes[0], hole=Hole(hole))]
    assert len(found(a, "threadlocker", E)) == near


def test_threadlocker_on_polycarbonate_by_its_short_name() -> None:
    a, _, _, _ = joint(material="polycarb", crush=None, into="tapped", threadlocker=True)
    assert found(a, "threadlocker", E)


def test_polycarbonate_on_a_motor_gets_advice_that_works() -> None:
    a = Assembly("t")
    neo = a.add(motor("rev.neo-v1-1"), "neo", at=Frame.identity())
    shield = a.add(Plate(thickness=6.35, size=(80, 80), material="polycarbonate"), "shield")
    a.mount(shield["bottom"], neo["mount"])
    fasten(a, neo["mount"], [shield])
    (f,) = found(a, "threadlocker", W)
    assert "from aluminium and pass threadlocker=True" in f.fix
    assert "paint a line across each head" in f.fix  # the catalog has no lock washer to buy
    assert "locknut" not in f.fix


def test_empty_holes_are_named_as_the_drawing_of_a_mirrored_part_does() -> None:
    a = Assembly("t")
    plate = Plate(thickness=6.35, size=(80, 40))
    plate.drill("top", 20, 10, thread("10-32").hole("close"))
    a.add(Mirrored(base=plate), "other_hand", at=Frame.identity())
    (f,) = found(a, "holes", W)
    drawn = made(a.nodes["other_hand"].item)  # type: ignore[arg-type]
    assert drawn is not None
    h = drawn.holes[0]
    assert f"{h.face} x={h.x:.1f} y={h.y:.1f}" in f.message
    assert h.y == pytest.approx(-10)
