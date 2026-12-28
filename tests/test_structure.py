"""Gusseted tube joints, and tubes screwed between plates."""

import pytest

from frccad.checks.context import Context
from frccad.checks.findings import Severity, run_checks
from frccad.checks.suite import validate
from frccad.core.assembly import Assembly, Node
from frccad.core.frames import Frame
from frccad.generators.structure import brace, gusset_joint
from frccad.parts.fasteners import Screw
from frccad.parts.gussets import Gusset
from frccad.parts.stock import Plate, RectTube
from frccad.units import inch

RAIL, CROSS = inch(20), inch(12)


def errors(a: Assembly) -> list[str]:
    return [f.message for f in validate(a).findings() if f.severity.value == "error"]


def rail_and_cross(face: str = "left", **size: float) -> tuple[Assembly, Node, Node]:
    a = Assembly("joint")
    rail = a.add(RectTube(length=RAIL, name="rail"), "rail", at=Frame.at(z=100))
    return a, rail, a.add(RectTube(length=CROSS, name="cross", **size), "cross")


@pytest.mark.parametrize("face", ["left", "right"])
@pytest.mark.parametrize(("at", "kind"), [(inch(10), "T-Shape"), (inch(0.5), "90deg"), (inch(19.5), "90deg")])
def test_a_joint_is_riveted_to_both_tubes_and_stays_the_right_way_up(face, at, kind) -> None:
    a, rail, cross = rail_and_cross(face)
    joints = gusset_joint(a, rail, cross, at=at, face=face)
    assert errors(a) == []
    assert a.locate(cross).z_axis == pytest.approx((0, 0, 1))
    away = 1 if face == "left" else -1
    assert a.locate(cross).x_axis == pytest.approx((0, away, 0), abs=1e-9)
    assert a.locate(cross).origin == pytest.approx((at, away * inch(0.5), 100))
    gussets = [n.item for n in a.nodes.values() if isinstance(n.item, Gusset)]
    assert [g.kind for g in gussets] == [kind, kind]
    assert len(joints) == 2
    for tube in (rail, cross):  # both tubes are drilled, on both sides, inside their own length
        assert isinstance(tube.item, RectTube)
        assert {h.face for h in tube.item.holes} == {"top", "bottom"}
        assert all(0 < h.x < tube.item.length for h in tube.item.holes)


def test_a_joint_at_the_far_end_of_the_cross_tube() -> None:
    a, rail, cross = rail_and_cross()
    gusset_joint(a, rail, cross, at=inch(10), end="end")
    assert a.locate(cross).x_axis == pytest.approx((0, -1, 0), abs=1e-9)
    assert errors(a) == []


def test_tubes_that_are_not_level_or_not_there_are_refused() -> None:
    a, rail, cross = rail_and_cross(height=inch(1))
    with pytest.raises(ValueError, match=r"cross is 12\.70 mm off"):
        gusset_joint(a, rail, cross, at=inch(10))
    a, rail, cross = rail_and_cross()
    cross.fixed_at = Frame.at(inch(10), inch(0.5) + 3, 100).turned(90)
    with pytest.raises(ValueError, match=r"3\.00 mm away from it"):
        gusset_joint(a, rail, cross, at=inch(10))
    with pytest.raises(ValueError, match=r"508\.0 mm long"):
        gusset_joint(a, rail, cross, at=inch(21))


def between_plates(
    gap: float, *, tilt: float = 0.0, material: str = "6061-T6"
) -> tuple[Assembly, Node, Node]:
    a, thick = Assembly("braced"), inch(0.25)
    low = a.add(
        Plate(thickness=thick, size=(200, 120), name="left", material=material),
        "left",
        at=Frame.at(z=100 - thick),
    )
    top = Frame.at(z=100 + gap) if not tilt else Frame.looking((0, 0, 100 + gap), (0, tilt, 1))
    return (
        a,
        low,
        a.add(Plate(thickness=thick, size=(200, 120), name="right", material=material), "right", at=top),
    )


def test_a_brace_is_as_long_as_the_gap_and_screwed_at_both_ends() -> None:
    a, low, high = between_plates(300)
    tube = brace(a, low["top"].shifted(x=30, y=10), high["bottom"])
    assert isinstance(tube.item, RectTube)
    assert tube.item.length == pytest.approx(300)
    assert errors(a) == []
    for plate in (low, high):  # three 10-32 holes, half an inch apart, round the same line
        assert isinstance(plate.item, Plate)
        spots = [
            (a.locate(plate) @ plate.item.faces()[h.face]).point((h.x, h.y, 0)) for h in plate.item.holes
        ]
        assert len(spots) == 3
        assert sum(p[0] for p in spots) / 3 == pytest.approx(30)
        assert sum(p[1] for p in spots) / 3 == pytest.approx(10)


def test_the_screws_of_a_brace_have_room_in_their_holes() -> None:
    """A maker cut the threads of the plugs, so our holes give all the room. #9 left 0.08 mm all round."""
    a, low, high = between_plates(300)
    flat = brace(a, low["top"].shifted(x=-40), high["bottom"], name="flat")
    square = brace(a, low["top"].shifted(x=40), high["bottom"], height=inch(1), name="square")
    roomy, close = inch(7 / 32), inch(0.196)
    for tube in (flat.item, square.item):  # one screw in each side of the square one, but two hold the plug
        assert isinstance(tube, RectTube)
        assert all(h.hole.diameter == pytest.approx(roomy) for h in tube.holes)
    for plate in (low.item, high.item):  # the single screw in the square plug finds its thread by itself
        assert isinstance(plate, Plate)
        assert [h.hole.diameter for h in plate.holes] == pytest.approx([roomy, roomy, roomy, close])
    assert errors(a) == []


def test_a_brace_with_a_title_is_called_that_on_its_drawing() -> None:
    a, low, high = between_plates(300)
    named = brace(a, low["top"].shifted(x=-40), high["bottom"], title="Arm tie tube", name="tie")
    plain = brace(a, low["top"].shifted(x=40), high["bottom"], name="other")
    names = {n.name: n.item.description for n in (named, plain)}  # type: ignore[union-attr]
    assert names["tie"] == "Arm tie tube"
    assert names["other"].startswith("1 x 2 x 0.125 in tube, 11.811 in")


@pytest.mark.parametrize("material", ["6061-T6", "polycarbonate"])
def test_the_screws_of_a_brace_are_locked_or_reported(material) -> None:
    """Threadlocker holds them in aluminium. It cracks polycarbonate, and no nut fits behind a plug."""
    a, low, high = between_plates(300, material=material)
    brace(a, low["top"], high["bottom"])
    ends = {n.name: n.item for n in a.nodes.values() if "mount" in n.name and isinstance(n.item, Screw)}
    assert len(ends) == 6
    found = run_checks(Context(a), only=["fastening.threadlocker"]).findings()
    if material == "6061-T6":
        assert all(s.threadlocker for s in ends.values())
        assert found == []
        return
    assert not any(s.threadlocker for s in ends.values())
    (f,) = found
    assert f.severity is Severity.WARNING
    assert "shaking loose from brace_start_plug, brace_end_plug: threadlocker would crack" in f.message
    assert "nut" not in f.fix
    assert ends.keys() < set(f.parts)


def test_a_brace_between_plates_that_are_not_parallel_is_refused() -> None:
    a, low, high = between_plates(300, tilt=0.05)
    with pytest.raises(ValueError, match="not parallel"):
        brace(a, low["top"], high["bottom"])
    a, low, high = between_plates(300)
    with pytest.raises(ValueError, match="behind"):
        brace(a, low["bottom"], high["top"])
