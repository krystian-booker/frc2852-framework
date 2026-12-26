"""The demonstration designs stay free of errors, at the sizes they were made for and at others."""

import math

import numpy as np
import pytest

from frccad.checks.interference import find_overlaps
from frccad.checks.suite import validate
from frccad.core.assembly import Assembly
from frccad.core.frames import Frame
from frccad.core.geometry import mesh
from frccad.design import load_design
from frccad.parts.stock import RectTube
from frccad.rules.field import game_piece
from frccad.units import inch


def errors(target: str, settings: dict[str, str]) -> list[str]:
    found = load_design(target, settings).validate().findings()
    return [f"{f.check}: {f.message}" for f in found if f.severity.value == "error"]


@pytest.mark.parametrize("settings", [{}, {"length": "18in", "width": "30in"}])
def test_demonstration_a_structure(settings) -> None:
    assert errors("demo_structure", settings) == []


def test_the_structure_uses_one_rail_twice() -> None:
    frame = load_design("demo_structure", {}).assembly
    tubes = [p.part for p in frame.parts() if isinstance(p.part, RectTube)]
    assert sorted(t.part_id for t in tubes) == ["DMA-001", "DMA-001", "DMA-002", "DMA-002", "DMA-003"]
    assert len({t.key for t in tubes}) == 3


@pytest.mark.parametrize(
    "settings", [{}, {"gap": "9in", "wheels": "3"}, {"gap": "24in", "wheels": "7", "surface_speed_m_s": "5"}]
)
def test_demonstration_b_powered_roller(settings) -> None:
    assert errors("demo_roller", settings) == []


def test_demonstration_b_names_a_controller_for_its_motor() -> None:
    design = load_design("demo_roller", {})
    results = {r.id: r for r in validate(design.assembly, only=["electrical"]).results}
    assert results["electrical.motor-controller"].outcome == "pass"


@pytest.mark.parametrize("settings", [{}, {"width": "20in", "wheels": "6"}])
def test_demonstration_c_pivoting_intake(settings) -> None:
    assert errors("demo_intake", settings) == []


@pytest.fixture(scope="module")
def intake() -> Assembly:
    return load_design("demo_intake", {}).assembly


def reach_of(intake: Assembly, pose: str) -> np.ndarray:
    """The robot's box in a named pose: the least and the greatest x, y and z."""
    parts = [p for p in intake.parts(intake.configurations[pose]) if p.path != "fuel_on_floor"]
    boxes = [p.frame.points(mesh(p.part).vertices) for p in parts]
    points = np.concatenate(boxes)
    return np.array([points.min(axis=0), points.max(axis=0)])


def test_the_intake_folds_inside_the_frame_and_the_2026_limits(intake: Assembly) -> None:
    stowed, out = reach_of(intake, "starting"), reach_of(intake, "extended")
    assert stowed[1][0] <= 0.5  # nothing in front of the frame
    assert stowed[1][2] <= inch(30)
    assert inch(6) < out[1][0] <= inch(12)


def test_a_ball_goes_under_the_roller_and_over_the_bumper(intake: Assembly) -> None:
    """The ball rolls round the bumper's top corner and then along its top. Only the soft wheels touch it."""
    ball = game_piece(2026, "FUEL")
    radius = inch(5.91) / 2
    corner_x, corner_z = inch(3.5), inch(5.75)
    robot = [p for p in intake.parts(intake.configurations["extended"]) if p.path != "fuel_on_floor"]
    turning = [(corner_x + radius * math.cos(a), corner_z + radius * math.sin(a))
               for a in (math.radians(d) for d in range(0, 91, 15))]  # fmt: skip
    along = [(float(x), corner_z + radius) for x in range(75, -200, -25)]
    squeezed = False
    for x, z in turning + along:
        alone = Assembly("ball")
        alone.add(ball, "ball", at=Frame.at(x, 30, z + 1))
        hits = {
            n for o in find_overlaps([*robot, *alone.parts()]) for n in (o.a, o.b) if "ball" in (o.a, o.b)
        }
        assert all(n == "ball" or "/wheel" in n for n in hits), (x, z, hits)
        squeezed |= bool(hits)
    assert squeezed
