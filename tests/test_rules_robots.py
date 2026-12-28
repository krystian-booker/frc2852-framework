"""A small robot for the rule tests, and the geometry the rules read from it.

Every size below is in inches, as in the game manual, so each expected number can be worked out by hand.
"""

from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass, replace
from pathlib import Path

import numpy as np
import pytest

from frccad.core.assembly import Assembly, Joint
from frccad.core.frames import Frame
from frccad.core.interfaces import Bore, Interface, Profile, Shaft
from frccad.core.part import LOD, MassProperties, Origin, Part
from frccad.parts.bought import BoughtPart
from frccad.rules import CannotJudgeError, Circuit, Season, load_season, view_of
from frccad.rules.perimeter import Perimeter, convex_outline
from frccad.units import inch, lb
from frccad.values import Sourced, Status


def provisional() -> Season:
    """A season before its manual exists. seasons/2027 is one only until Kickoff."""
    return load_season(Path(__file__).parent / "data" / "provisional_2027")


@dataclass(eq=False, kw_only=True)
class Block(Part):
    """A solid box, centred on X and Y and standing on z = 0. Its bore runs along Y through the bottom."""

    size: tuple[float, float, float]  # in
    pounds: float | None = 1.0

    default_origin = Origin.MADE

    def interfaces(self) -> Mapping[str, Interface]:
        spec = Bore(Profile.ROUND, 1.0, 1.0)
        return {"pivot": Interface("pivot", Frame.looking((0, 0, 0), "+Y", "+X"), spec)}

    def build(self, lod: LOD):
        from build123d import Align, Box

        return Box(*(inch(s) for s in self.size), align=(Align.CENTER, Align.CENTER, Align.MIN))

    def mass_properties(self) -> MassProperties:
        mass = Sourced.unknown() if self.pounds is None else Sourced.calculated(lb(self.pounds), "test")
        return MassProperties(mass, (0, 0, 0), Status.ESTIMATED)


class Scenery(Block):
    """Something that is not on the robot, such as a field wall."""

    default_origin = Origin.REFERENCE


@dataclass(eq=False, kw_only=True)
class Pin(Part):
    """A pivot along +Y that an arm can turn on."""

    default_origin = Origin.MADE

    def interfaces(self) -> Mapping[str, Interface]:
        frame = Frame.looking((0, 0, 0), "+Y", "+X")
        return {"axis": Interface("axis", frame, Shaft(Profile.ROUND, 1.0, 1.0))}

    def build(self, lod: LOD):
        from build123d import Box

        return Box(2, 2, 2)

    def mass_properties(self) -> MassProperties:
        return MassProperties(Sourced.calculated(0.01, "test"), (0, 0, 0), Status.ESTIMATED)


@dataclass(eq=False, kw_only=True)
class StandIn(BoughtPart):
    """A catalog part drawn as a 1 in cube, so the tests do not depend on how each part is modelled."""

    def interfaces(self) -> Mapping[str, Interface]:
        return {}

    def model(self):
        from build123d import Box

        return Box(inch(1), inch(1), inch(1))


def put(robot: Assembly, name: str, size, at, *, pounds: float | None = 1.0, tags: set[str] | None = None):
    """Add a box whose middle is at (x, y) and whose bottom is at z, all in inches."""
    return robot.add(Block(size=size, pounds=pounds), name, at=Frame.at(*(inch(v) for v in at)), tags=tags)


@dataclass(frozen=True)
class Shape:
    """What to build. The default robot breaks no size rule in 2025, 2026 or the 2027 estimates."""

    length: float = 28.0
    width: float = 26.0
    height: float = 28.0
    arm: float = 15.0  # from its pivot, which is 5 in behind the front of the frame
    back_arm: float = 0.0
    front_gap: float = 0.0
    bumpers: bool = True
    drive_motor: str = "rev.neo-v1-1"
    drive_motors: int = 4
    foam_depth: float = 2.5
    foam_bottom: float = 1.75
    foam_height: float = 4.75


def build(shape: Shape = Shape(), **changes) -> Assembly:
    """A box frame with a mast, arms that swing down over the front and back, and bumpers."""
    s = replace(shape, **changes)
    robot = Assembly("test_robot")
    x, y = s.length / 2, s.width / 2
    for side in (1, -1):
        name = "left" if side > 0 else "right"
        put(robot, f"{name}_rail", (s.length, 1, 2), (0, side * (y - 0.5), 3), pounds=4)
        for end in (1, -1):
            put(
                robot,
                f"{name}_{'front' if end > 0 else 'back'}_wheel",
                (4, 1.5, 4),
                (end * (x - 4), side * (y - 2), 0),
            )
    for end in (1, -1):
        name = "front" if end > 0 else "back"
        put(robot, f"{name}_rail", (1, s.width - 2, 2), (end * (x - 0.5), 0, 3), pounds=4)
    put(robot, "mast", (2, 2, s.height - 5), (-x + 8, 0, 5), pounds=10)
    for i in range(s.drive_motors):
        at = Frame.at(inch(-6 + 3 * i), inch(6), inch(6))
        robot.add(StandIn(component_id=s.drive_motor), f"drive_motor_{i + 1}", at=at, tags={"propulsion"})
        robot.add(StandIn(component_id="rev.spark-max"), f"spark_{i + 1}", at=at.shifted(y=inch(-3)))
    robot.add(StandIn(component_id="enersys.np18-12"), "battery", at=Frame.at(0, inch(-6), inch(6)))
    robot.add(StandIn(component_id="rev.pdh"), "pdh", at=Frame.at(0, inch(-3), inch(6)))
    poses = {}
    for name, long, end in (("arm", s.arm, 1), ("back_arm", s.back_arm, -1)):
        if long:
            at = Frame.at(inch(end * (x - 5)), 0, inch(8))
            pin = robot.add(Pin(), f"{name}_pin", at=at if end > 0 else at.turned(180))
            node = robot.add(Block(size=(1, 1, long), pounds=3), name)
            robot.on_shaft(node["pivot"], pin["axis"], joint=Joint(name, "revolute", 0, 90))
            poses[name] = 90
    robot.configure("starting", **dict.fromkeys(poses, 0))
    if "arm" in poses:
        robot.configure("extended", arm=90)
    if s.bumpers:
        add_bumpers(robot, s)
    return robot


def add_bumpers(robot: Assembly, s: Shape) -> None:
    """Backing 0.75 in thick against the frame, with foam that runs through the corners."""
    x, y, t, d = s.length / 2, s.width / 2, 0.75, s.foam_depth
    z, h = s.foam_bottom, s.foam_height
    for end in (1, -1):
        name = "front" if end > 0 else "back"
        pieces = [(0.0, s.width)]  # middle and length of each stretch of frame that is covered
        if end > 0 and s.front_gap:
            long = (s.width - s.front_gap) / 2
            pieces = [(k * (s.front_gap + long) / 2, long) for k in (1, -1)]
        for i, (middle, long) in enumerate(pieces):
            alone = len(pieces) == 1
            out = 1 if middle > 0 else -1
            for what, thick, inner, extra in (("backing", t, 0.0, t), ("padding", d, t, t + d)):
                length = long + (2 if alone else 1) * extra
                at = (end * (x + inner + thick / 2), middle if alone else middle + out * extra / 2, z)
                put(robot, f"{name}_{what}_{i}", (thick, length, h), at, tags={f"bumper_{what}"})
        side = "left" if end > 0 else "right"
        put(robot, f"{side}_backing", (s.length, t, h), (0, end * (y + t / 2), z), tags={"bumper_backing"})
        put(
            robot,
            f"{side}_padding",
            (s.length + 2 * t, d, h),
            (0, end * (y + t + d / 2), z),
            tags={"bumper_padding"},
        )


def circuits(robot: Assembly, breaker_a: float = 40, wire_awg: float = 12) -> list[Circuit]:
    """One breaker for each SPARK MAX, driving the motor beside it."""
    count = sum(n.startswith("spark_") for n in robot.nodes)
    return [
        Circuit(breaker_a=breaker_a, wire_awg=wire_awg, feeds={f"spark_{i}": [f"drive_motor_{i}"]})
        for i in range(1, count + 1)
    ]


# Outline ----------------------------------------------------------------------------------------------


def test_a_u_shaped_frame_has_a_rectangular_perimeter():
    """The manual's own example: the string runs straight across the open front (R101 blue box)."""
    u = [(0, 0), (30, 0), (30, 5), (5, 5), (5, 20), (30, 20), (30, 25), (0, 25)]
    outline = Perimeter(convex_outline(np.array(u, float)), square_off=0.25)
    assert outline.length == pytest.approx(110)
    assert [s.name for s in outline.sides] == ["right", "front", "left", "back"]


def test_a_chamfered_corner_is_a_side_and_a_tube_radius_is_not():
    chamfered = np.array([(0, 0), (700, 0), (700, 600), (600, 700), (0, 700)], float)
    assert len(Perimeter(convex_outline(chamfered)).sides) == 5
    a = np.radians(np.linspace(0, 90, 9))
    r = 6.0
    corners = [
        (cx + r * math.cos(t + q), cy + r * math.sin(t + q))
        for q, cx, cy in ((0, 694, 694), (math.pi / 2, 6, 694), (math.pi, 6, 6), (1.5 * math.pi, 694, 6))
        for t in a
    ]
    rounded = Perimeter(convex_outline(np.array(corners)))
    assert len(rounded.sides) == 4
    assert sorted(s.length for s in rounded.sides) == pytest.approx([700] * 4)
    # The string itself still follows the real radius: 4 straights of 688 and one full circle.
    assert rounded.length == pytest.approx(4 * 688 + 2 * math.pi * r, abs=0.3)


def test_a_large_round_section_is_marked_round():
    a = np.radians(np.linspace(-90, 90, 60))
    front = np.column_stack((400 + 300 * np.cos(a), 300 * np.sin(a)))
    outline = Perimeter(convex_outline(np.vstack((front, [(-400, -300), (-400, 300)]))))
    assert sorted(s.name for s in outline.sides if not s.round) == ["back", "left", "right"]
    assert sum(s.round for s in outline.sides) > 20


def test_distance_beyond_a_corner_is_measured_two_ways():
    square = Perimeter(convex_outline(np.array([(0, 0), (100, 0), (100, 100), (0, 100)], float)))
    spot = np.array([(103.0, 104.0), (50.0, 110.0), (50.0, 50.0)])
    assert square.out(spot) == pytest.approx([5, 10, 0])  # nearest point, as for extensions
    assert square.square_out(spot) == pytest.approx([4, 10, -50])  # square to the faces, as for bumpers
    assert list(square.over(spot)) == [-1, 2, -2]


# Reading a robot --------------------------------------------------------------------------------------


def test_the_perimeter_comes_from_fixed_parts_at_bumper_height_only():
    robot = build(arm=0, bumpers=True)
    put(robot, "high_shelf", (40, 10, 1), (0, 0, 10))  # above the zone, so it does not count here
    put(robot, "skid", (40, 1, 2.4), (0, 0, 0))  # below the zone
    assert view_of(robot, 2026).perimeter.length == pytest.approx(inch(2 * (28 + 26)))


def test_a_bolt_head_is_ignored_until_it_is_too_big():
    robot = build(arm=0)
    small = robot.add(
        StandIn(component_id=_a_fastener()), "bolt", at=Frame.at(inch(14 - 0.5 + 0.2), 0, inch(4))
    )
    view = view_of(robot, 2026)
    assert view.perimeter.length == pytest.approx(inch(108))
    assert view.perimeter.left_out == (("bolt", pytest.approx(inch(0.2))),)
    small.fixed_at = Frame.at(inch(14 - 0.5 + 0.3), 0, inch(4))
    assert view_of(robot, 2026).perimeter.length > inch(108)


def _a_fastener() -> str:
    from frccad.catalog.registry import of_category

    return next(of_category("fastener")).id


def test_a_moving_part_never_defines_the_perimeter():
    robot = build(arm=0)
    pin = robot.add(Pin(), "pin", at=Frame.at(inch(13.5), 0, inch(4)))
    flap = robot.add(Block(size=(1, 20, 6)), "flap")
    robot.on_shaft(flap["pivot"], pin["axis"], joint=Joint("flap", "revolute", 0, 90))
    assert view_of(robot, 2026).perimeter.length == pytest.approx(inch(108))


def test_a_robot_that_floats_or_has_no_frame_cannot_be_judged():
    robot = Assembly("shelf")
    put(robot, "shelf", (20, 20, 1), (0, 0, 10))
    with pytest.raises(CannotJudgeError, match="does not stand on the floor"):
        _ = view_of(robot, 2026).perimeter
    put(robot, "wheel", (2, 2, 2), (0, 0, 0))
    with pytest.raises(CannotJudgeError, match="no fixed part") as caught:
        _ = view_of(robot, 2026).perimeter
    assert "bumper height" in caught.value.fix


def test_the_reach_of_an_arm_is_found_between_the_grid_points():
    """An arm of 15 in, 1 in wide, on a pivot 5 in inside the front and 8 in up, swinging 0 to 90 degrees.

    Its far corner is (15, 0.5) from the pivot, so it reaches 15 - 5 = 10 in past the front when level, and
    sqrt(15^2 + 0.5^2) = 15.008 in above the pivot when nearly upright.
    """
    (reach,) = view_of(build(), 2026).reaches
    assert reach.out == pytest.approx(inch(math.hypot(15, 0.5) - 5), abs=inch(0.01))
    assert reach.top == pytest.approx(inch(8 + math.hypot(15, 0.5)), abs=0.05)
    assert reach.crossing is None
    assert len(reach.sides) == 1


def test_reference_parts_are_not_robot():
    robot = build(arm=0)
    robot.add(Scenery(size=(80, 80, 60), pounds=500), "field_wall", at=Frame.identity())
    assert view_of(robot, 2026).perimeter.length == pytest.approx(inch(108))


def test_a_misspelt_bumper_tag_is_refused():
    robot = build(arm=0)
    put(robot, "foam", (1, 1, 1), (0, 0, 5), tags={"bumper_foam"})
    with pytest.raises(ValueError, match="bumper_padding"):
        view_of(robot, 2026)
