"""The demonstration designs stay free of errors, at the sizes they were made for and at others."""

import pytest

from frccad.checks.suite import validate
from frccad.design import load_design
from frccad.parts.stock import RectTube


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


@pytest.mark.parametrize("settings", [{}, {"frame_width": "30in"}])
def test_demonstration_c_pivoting_intake(settings) -> None:
    assert errors("demo_intake", settings) == []
