"""What a cut through a bumper shows: foam with air in it, thin foam, and foam with nothing behind it.

The frame is 28 x 26 in. Heights are in inches above the floor and depths in inches out from the frame.
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass

import pytest
from test_rules_robots import build, put

from frccad.checks.findings import Severity
from frccad.core.assembly import Assembly
from frccad.core.frames import Frame
from frccad.core.interfaces import Interface
from frccad.core.part import LOD, MassProperties, Origin, Part
from frccad.rules import Outcome, RobotView, judge_rule, view_of
from frccad.units import inch
from frccad.values import Sourced, Status

X, Y = 14.0, 13.0
FOAM, BOARD = "bumper_padding", "bumper_backing"


@dataclass(eq=False, kw_only=True)
class Noodle(Part):
    """A round pool noodle along Y, centred on its axis, with an optional hole. Sizes in inches."""

    diameter: float
    length: float
    hole: float = 0.0

    default_origin = Origin.MADE

    def interfaces(self) -> Mapping[str, Interface]:
        return {}

    def build(self, lod: LOD):
        from build123d import Cylinder, Rot

        body = Cylinder(inch(self.diameter / 2), inch(self.length))
        if self.hole:
            body -= Cylinder(inch(self.hole / 2), inch(self.length + 1))
        return Rot(90, 0, 0) * body

    def mass_properties(self) -> MassProperties:
        return MassProperties(Sourced.calculated(0.1, "test"), (0, 0, 0), Status.ESTIMATED)


def around(robot: Assembly, tag: str, inner: float, depth: float, bottom: float, height: float) -> None:
    """One band of material all the way round. The front and back pieces run through the corners."""
    name = f"{tag}_{inner}_{bottom}"
    for s in (1, -1):
        long = 2 * (Y + inner + depth)
        put(
            robot,
            f"{name}_end{s}",
            (depth, long, height),
            (s * (X + inner + depth / 2), 0, bottom),
            tags={tag},
        )
        put(
            robot,
            f"{name}_side{s}",
            (2 * (X + inner), depth, height),
            (0, s * (Y + inner + depth / 2), bottom),
            tags={tag},
        )


def bumpered(*bands: tuple[str, float, float, float, float]) -> Assembly:
    robot = build(bumpers=False)
    for band in bands:
        around(robot, *band)
    return robot


def noodles(hole: float = 0.0) -> Assembly:
    """Two 2.5 in noodles on top of each other, from 1.75 to 6.75 in, on a 0.75 x 5 in board."""
    robot = bumpered((BOARD, 0, 0.75, 1.75, 5))
    for z in (3.0, 5.5):
        for s in (1, -1):
            front = Noodle(diameter=2.5, length=2 * (Y + 3.25), hole=hole)
            side = Noodle(diameter=2.5, length=2 * (X + 0.75), hole=hole)
            at = Frame.at(inch(s * (X + 2)), 0, inch(z))
            robot.add(front, f"end{s}_{z}", at=at, tags={FOAM})
            at = Frame.at(0, inch(s * (Y + 2)), inch(z)).turned(90)
            robot.add(side, f"side{s}_{z}", at=at, tags={FOAM})
    return robot


def judged(robot: Assembly | RobotView, rule: str):
    result = judge_rule(robot if isinstance(robot, RobotView) else view_of(robot, 2026), rule)
    bad = {Severity.ERROR, Severity.WARNING}
    return result.outcome, [f for f in result.findings if f.severity in bad]


BOARD_OK = (BOARD, 0, 0.75, 1.75, 5)
FOAM_OK = (FOAM, 0.75, 2.5, 1.75, 5)


def test_solid_foam_on_a_board_of_the_same_height_has_no_fault():
    robot = view_of(bumpered(BOARD_OK, FOAM_OK), 2026)
    assert [judged(robot, r)[0] for r in ("R401", "R402", "R405", "R406")] == [
        Outcome.PASS, Outcome.PARTLY, Outcome.PASS, Outcome.PARTLY,
    ]  # fmt: skip


def test_two_strips_with_air_between_them_do_not_fill_the_bumper_zone():
    """Foam from 1.75 to 3.25 and from 5.25 to 6.75: 2 in of air, and no piece taller than 1.5 in."""
    robot = bumpered(BOARD_OK, (FOAM, 0.75, 2.5, 1.75, 1.5), (FOAM, 0.75, 2.5, 5.25, 1.5))
    outcome, (void,) = judged(robot, "R405")
    assert outcome is Outcome.FAIL
    assert void.measured == pytest.approx(inch(2), abs=0.05)
    assert "3.25 to 5.25 in above the floor" in void.message
    outcome, (short,) = judged(robot, "R402")
    assert outcome is Outcome.FAIL
    assert short.measured == pytest.approx(inch(1.5), abs=0.05)
    outcome, corners = judged(robot, "R406")
    assert outcome is Outcome.FAIL
    assert [f.measured for f in corners] == pytest.approx([inch(2)] * 4, abs=0.05)


def test_a_gap_inside_the_inspection_tolerance_is_a_warning():
    """0.2 in of air. Inspectors allow 0.25 in on bumper sizes (2026 manual, page 85)."""
    robot = bumpered(BOARD_OK, (FOAM, 0.75, 2.5, 1.75, 2.5), (FOAM, 0.75, 2.5, 4.45, 2.3))
    assert judged(robot, "R405")[0] is Outcome.WARN
    assert judged(robot, "R406")[0] is Outcome.WARN
    result = judge_rule(view_of(robot, 2026), "R402")
    height = next(f for f in result.findings if "foam height" in f.message)
    assert height.measured == pytest.approx(inch(2.5 + 2.3), abs=0.05)  # the air is not counted as foam


def test_air_between_two_layers_of_foam_is_not_depth():
    """1.25 in of foam, 0.75 in of air and 1 in of foam reach 3 in out, but only 1.25 in is one piece."""
    robot = bumpered(BOARD_OK, (FOAM, 0.75, 1.25, 1.75, 5), (FOAM, 2.75, 1.0, 1.75, 5))
    outcome, faults = judged(robot, "R402")
    assert outcome is Outcome.FAIL
    assert "foam depth" in faults[0].message
    assert faults[0].measured == pytest.approx(inch(1.25), abs=0.05)


def test_foam_that_stands_off_its_backing_is_not_supported():
    outcome, (loose,) = judged(bumpered(BOARD_OK, (FOAM, 1.75, 2.25, 1.75, 5)), "R402")
    assert outcome is Outcome.FAIL
    assert "stands 1.00 in off the backing" in loose.message


def test_foam_taller_than_its_backing_is_not_supported():
    """Figure 8-5 of the 2026 manual: foam that reaches past the backing is not OK."""
    outcome, (over,) = judged(bumpered((BOARD, 0, 0.75, 1.75, 4.5), (FOAM, 0.75, 2.5, 1.75, 5.5)), "R402")
    assert outcome is Outcome.FAIL
    assert "reaches 1.00 in past the backing" in over.message


def test_backing_in_two_strips_is_a_fault_and_a_bolt_hole_is_not():
    strips = bumpered((BOARD, 0, 0.75, 1.75, 1.5), (BOARD, 0, 0.75, 5.25, 1.5), FOAM_OK)
    outcome, (void,) = judged(strips, "R405")
    assert outcome is Outcome.FAIL
    assert "bumper backing" in void.message
    assert "2.00 in of empty space" in void.message
    assert judged(strips, "R402")[1][0].measured == pytest.approx(inch(1.5), abs=0.05)

    # The same board on the front in 4 pieces that leave a hole of 0.4 x 0.4 in, wherever the cuts are.
    for hole_at in (-3.0, 0.0, 2.0):
        drilled = bumpered(BOARD_OK, FOAM_OK)
        del drilled.nodes[f"{BOARD}_0_1.75_end1"]
        x, reach = X + 0.375, Y + 0.75
        low, high = hole_at - 0.2, hole_at + 0.2
        for name, a, b, bottom, height in (
            ("left", high, reach, 1.75, 5),
            ("right", -reach, low, 1.75, 5),
            ("under", low, high, 1.75, 2.05),
            ("over", low, high, 4.2, 2.55),
        ):
            put(drilled, name, (0.75, b - a, height), (x, (a + b) / 2, bottom), tags={BOARD})
        assert judged(drilled, "R405") == (Outcome.PASS, [])
        assert judged(drilled, "R402") == (Outcome.PARTLY, [])


def test_foam_that_is_thinner_over_part_of_the_zone():
    """2.5 in deep up to 3.25 in, and only 1.5 in deep above it."""
    robot = bumpered(BOARD_OK, (FOAM, 0.75, 2.5, 1.75, 1.5), (FOAM, 0.75, 1.5, 3.25, 3.5))
    outcome, (thin,) = judged(robot, "R402")
    assert outcome is Outcome.FAIL
    assert "less than 2.00 in deep from 3.25 to 5.50 in above the floor" in thin.message
    # At 45 degrees the corner has 1.5 x 1.414 = 2.12 in, which is over the 2 in of the inspection sheet.
    assert judged(robot, "R406")[1] == []


def test_a_corner_that_is_deep_only_at_the_bottom():
    robot = bumpered(BOARD_OK, (FOAM, 0.75, 2.5, 1.75, 1.5), (FOAM, 0.75, 1.0, 3.25, 3.5))
    outcome, corners = judged(robot, "R406")
    assert outcome is Outcome.FAIL
    assert len(corners) == 4
    assert "less than 2.00 in deep from 3.25 to 5.50 in" in corners[0].message


def test_stacked_noodles_are_legal_although_they_touch_only_along_a_line():
    """R402 allows "stacked rods". Hollow noodles were legal in 2025 only, which a person checks."""
    robot = view_of(noodles(), 2026)
    for rule in ("R401", "R402", "R403", "R404", "R405", "R406"):
        outcome, faults = judged(robot, rule)
        assert outcome in {Outcome.PASS, Outcome.PARTLY}, faults
    hollow = noodles(hole=0.9)
    # Above the hole the noodle is one piece of 2 x sqrt(1.25^2 - 0.45^2) = 2.33 in.
    result = judge_rule(view_of(hollow, 2025), "R402")
    assert result.outcome is Outcome.PARTLY
    depth = next(f for f in result.findings if "foam depth" in f.message)
    assert depth.measured == pytest.approx(inch(2.332), abs=0.3)


def test_noodles_that_do_not_touch_leave_a_gap():
    robot = noodles()
    for name in [n for n in robot.nodes if n.endswith("_5.5")]:
        node = robot.nodes[name]
        node.fixed_at = node.fixed_at.shifted(z=inch(0.5))
    outcome, (void,) = judged(robot, "R405")
    assert outcome is Outcome.FAIL
    assert void.measured == pytest.approx(inch(0.5), abs=0.2)
