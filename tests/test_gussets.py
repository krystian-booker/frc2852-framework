"""Commercial gussets and tube plugs. Expected shapes were read from REV's drawings and CAD, not this code."""

from __future__ import annotations

import pytest

from frccad.catalog.registry import catalog
from frccad.checks import structure  # noqa: F401 - registers the checks
from frccad.checks.context import Context
from frccad.checks.findings import run_checks
from frccad.core.assembly import Assembly
from frccad.core.frames import Frame
from frccad.parts.gussets import Gusset, TubePlug
from frccad.parts.stock import RectTube
from frccad.units import inch, to_inch
from frccad.values import MissingDataError


def inches(points) -> set[tuple[float, float]]:
    return {(round(to_inch(x), 2), round(to_inch(y), 2)) for x, y in points}


def test_90_degree_bracket_has_rev_hole_grid() -> None:
    g = Gusset(kind="90deg")
    assert len(g.holes) == 15
    points = inches(g.holes)
    assert (0.0, 0.0) in points
    assert {(-2.0, 0.0), (0.0, 2.0)} <= points  # the two ends
    assert all((x * 2).is_integer() and (y * 2).is_integer() for x, y in points)  # 1/2 in pitch
    assert g.hole.diameter == pytest.approx(5.0, abs=0.01)
    assert g.thickness == pytest.approx(2.5)


def test_t_bracket_is_symmetric() -> None:
    points = inches(Gusset(kind="T-Shape").holes)
    assert len(points) == 17
    assert points == {(-x if x else 0.0, y) for x, y in points}


@pytest.mark.parametrize("kind", Gusset.kinds())
def test_every_hole_is_inside_the_plate(kind) -> None:
    g = Gusset(kind=kind)
    solid = g.shape()
    assert solid.is_valid
    assert solid.volume == pytest.approx(g.shape_volume(), rel=1e-3)  # every hole removed a full cylinder
    rows = catalog().get("rev.1in-bracket-shapes")
    if rows is not None:
        row = next(r for r in rows.record.options if g.part_number.startswith(r["part_number"]))
        assert solid.volume == pytest.approx(
            row["cad_volume_mm3"],
            rel=0.013 if kind == "30deg" else 2e-3,  # its slot is left out
        )


def test_both_faces_carry_the_same_holes() -> None:
    g = Gusset(kind="90deg")
    top, bottom = g.interface("top"), g.interface("mount")
    above = {tuple(round(v, 3) for v in top.frame.point((x, y, 0))[:2]) for x, y in top.spec.points}
    below = {tuple(round(v, 3) for v in bottom.frame.point((x, y, 0))[:2]) for x, y in bottom.spec.points}
    assert above == below


def test_unknown_kind_lists_the_known_ones() -> None:
    with pytest.raises(MissingDataError, match="90deg"):
        Gusset(kind="17deg")
    with pytest.raises(ValueError, match="give a gusset a kind"):
        Gusset()


def test_part_number_and_kind_are_the_same_part() -> None:
    assert Gusset(part_number="REV-21-2296-PK2").key == Gusset(kind="90deg").key


def test_plug_fits_its_tube_and_its_holes_face_out() -> None:
    tube = RectTube(length=100)
    plug = TubePlug.for_tube(tube)
    assert plug.part_number == "REV-21-3613"
    assert plug.section[0] < inch(0.75)
    assert plug.section[1] < inch(1.75)
    a = Assembly("t")
    rail = a.add(tube, "rail", at=Frame.identity())
    node = a.add(plug, "plug")
    a.mount(node["flush"], rail["end"])
    world = a.locate(node) @ plug.interface("mount").frame
    assert world.origin == pytest.approx((100, 0, 0), abs=1e-6)  # flush with the end of the tube
    assert world.z_axis == pytest.approx((1, 0, 0), abs=1e-9)
    left = a.locate(node) @ plug.interface("left").frame
    assert left.origin[0] == pytest.approx(100 - inch(0.5))
    assert abs(left.z_axis[1]) == pytest.approx(1)
    assert len(plug.interface("left").spec.points) == 3
    assert len(plug.interface("top").spec.points) == 1


def test_the_contact_check_accepts_a_plug_level_with_its_tube() -> None:
    a = Assembly("t")
    rail = a.add(RectTube(length=100), "rail", at=Frame.identity())
    a.mount(a.add(TubePlug.for_tube(RectTube(length=100)), "plug")["flush"], rail["end"])
    [result] = run_checks(Context(a), ["structure.contact"]).results
    assert (result.outcome, result.examined) == ("pass", 1)


def test_no_plug_for_an_odd_wall() -> None:
    with pytest.raises(MissingDataError, match=r"0\.079 in wall"):
        TubePlug.for_tube(RectTube(length=100, wall=2.0))
    with pytest.raises(ValueError, match="for_tube"):
        TubePlug()
