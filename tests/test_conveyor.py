"""Rows of linked rollers, the walls opposite them, hoppers, and what a ball does in between."""

import importlib.util
import math
import re
import textwrap
from itertools import pairwise
from pathlib import Path
from typing import Any

import numpy as np
import pytest
from test_idlers import hits

from frccad.calc.transmission import pushes
from frccad.checks.context import Context
from frccad.checks.findings import Severity, run_checks
from frccad.checks.power import power_model
from frccad.checks.suite import validate
from frccad.core.assembly import Assembly, Node
from frccad.core.frames import Frame
from frccad.design import load_design
from frccad.generators import conveyor, rollers, shooter
from frccad.generators.conveyor import (
    GRIP,
    Channel,
    Link,
    Row,
    curved_wall,
    driven_hopper,
    flat_wall,
    floor_rollers,
    front_rollers,
    grip_needed,
    hopper,
    hopper_lead_in,
    link_rollers,
    longest_spacing,
    piece_flow,
    plan_link,
    roller_row,
    surface_speed_for,
    trouble,
    walk,
    wall,
    wall_stiffness,
)
from frccad.generators.drives import THIN
from frccad.generators.rollers import Drum, hang, roller
from frccad.generators.structure import brace
from frccad.parts.curved_sheet import CurvedSheet
from frccad.parts.stock import Plate
from frccad.parts.wheels import Wheel
from frccad.rules.field import game_piece
from frccad.sim.mechanism import mechanism
from frccad.units import inch

FUEL = inch(5.91)  # the 2026 manual
WHEEL = inch(2)
SQUEEZE = inch(0.5)
THICK = inch(0.25)
GAP = 162.0
HIGH = 600.0  # above the floor


@pytest.fixture(scope="module")
def link() -> Link:
    nearest = longest_spacing(piece=FUEL, squeeze=SQUEEZE, wheel=WHEEL)
    return plan_link(spacing=nearest, torque_nm=2.0, speed_rpm=900, kinds=["belt"])


def soft() -> Wheel:
    return Wheel(component_id="rev.compliant-wheels", part_number="REV-21-2029-PK4")


def sides(size: tuple[float, float] = (900, 900)) -> tuple[Assembly, Node, Node]:
    """Two plates whose inside faces look at each other. The left one's has x forward and y up."""
    a = Assembly("test")
    lie = Frame.looking((0, 0, HIGH), "+Y", "+X")
    plate = Plate(thickness=THICK, size=size, material="polycarbonate", name="side")
    return (
        a,
        a.add(plate, "left", at=lie.shifted(z=GAP / 2)),
        a.add(plate, "right", at=lie.shifted(z=-GAP / 2 - THICK)),
    )


def row_of(
    link: Link, headings: list[float], size: tuple[float, float] = (900, 900), **options: Any
) -> tuple[Assembly, Row]:
    a, left, right = sides(size)
    settings: dict[str, Any] = {"carries": [soft()] * 3, "at": [57, GAP / 2, 105], **options}
    return a, roller_row(a, left["bottom"], right["top"], link=link, headings=headings, **settings)


def errors(a: Assembly) -> list[str]:
    return [f"{f.check}: {f.message}" for f in validate(a).findings() if f.severity.value == "error"]


# How fast, and how many ------------------------------------------------------------------------------------


def test_a_ball_along_a_fixed_wall_moves_at_half_the_surface_speed_and_one_diameter_apart() -> None:
    flow = piece_flow(surface_speed_m_s=2.4, piece=150, lanes=2)
    assert flow.piece_speed_m_s == pytest.approx(1.2)
    assert flow.pieces_per_second == pytest.approx(16)  # two lanes, 1.2 m/s, one ball every 0.15 m
    turning = flow.piece_spin_rpm * 2 * math.pi / 60 * 0.075
    assert abs(turning) == pytest.approx(1.2)  # so it stands still at the wall and moves at 2.4 at the wheel


def test_a_driven_wall_doubles_the_flow() -> None:
    assert piece_flow(
        surface_speed_m_s=2.4, piece=150, wall_speed_m_s=2.4
    ).pieces_per_second == pytest.approx(16)


def test_the_words_say_that_it_is_a_limit_and_that_jams_are_left_out() -> None:
    words = piece_flow(surface_speed_m_s=2.4, piece=150).text()
    assert "upper limit 8.0" in words
    assert "Jams are not modelled" in words


def test_the_surface_speed_for_a_flow_gives_that_flow() -> None:
    speed = surface_speed_for(pieces_per_second=13, piece=FUEL, lanes=2, wall_speed_m_s=0.3)
    flow = piece_flow(surface_speed_m_s=speed, piece=FUEL, lanes=2, wall_speed_m_s=0.3)
    assert flow.pieces_per_second == pytest.approx(13)


def test_flow_needs_a_piece_and_a_lane() -> None:
    with pytest.raises(ValueError, match="at least one lane"):
        piece_flow(surface_speed_m_s=1, piece=150, lanes=0)


# Geometry ---------------------------------------------------------------------------------------------------


@pytest.mark.parametrize(("squeeze", "wheel"), [(SQUEEZE, WHEEL), (8.0, inch(4)), (20.0, inch(3))])
def test_at_the_longest_spacing_the_worst_place_still_has_the_grip(squeeze: float, wheel: float) -> None:
    apart = longest_spacing(piece=FUEL, squeeze=squeeze, wheel=wheel)
    above = (FUEL + wheel) / 2 - squeeze
    presses = [
        max((FUEL + wheel) / 2 - math.hypot(x - axis, above) for axis in (0.0, apart))
        for x in (apart * i / 1000 for i in range(1001))
    ]
    assert min(presses) == pytest.approx(GRIP, abs=1e-3)


def test_no_spacing_is_short_enough_when_the_squeeze_is_less_than_the_grip() -> None:
    assert longest_spacing(piece=FUEL, squeeze=1, wheel=WHEEL) == 0
    with pytest.raises(ValueError, match="squeeze"):
        longest_spacing(piece=FUEL, squeeze=0, wheel=WHEEL)


@pytest.mark.parametrize("beside", [20.0, 26.7])
def test_a_ball_between_two_wheels_of_a_roller_needs_rollers_closer_together(beside: float) -> None:
    """By plain geometry: how far the ball's surface is inside a wheel that is ``beside`` mm to its side."""
    apart = longest_spacing(piece=FUEL, squeeze=SQUEEZE, wheel=WHEEL, beside=beside)
    assert apart < longest_spacing(piece=FUEL, squeeze=SQUEEZE, wheel=WHEEL) - 5
    slice_ = math.sqrt((FUEL / 2) ** 2 - beside**2)  # the radius of the ball in the plane of that wheel
    away = math.hypot(apart / 2, (FUEL + WHEEL) / 2 - SQUEEZE)
    assert slice_ + WHEEL / 2 - away == pytest.approx(GRIP)
    with pytest.raises(ValueError, match="misses it"):
        longest_spacing(piece=FUEL, squeeze=SQUEEZE, wheel=WHEEL, beside=80)


def test_the_grip_that_draws_a_ball_on_is_less_with_rollers_closer_together() -> None:
    """A ball held by two pushes only: they lie on one line, so each is half the angle off its own surface."""
    sizes = {"piece": 150.114, "squeeze": 13.97, "wheel": 50.8}
    assert grip_needed(**sizes, spacing=92.075) == pytest.approx(0.25, abs=0.005)
    assert grip_needed(**sizes, spacing=69.85) == pytest.approx(0.194, abs=0.005)
    # The line from the ball's lowest point to where it touches the wheel, against straight up.
    wheel = (92.075 / 2, 150.114 + 25.4 - 13.97)
    ball = (0.0, 150.114 / 2)
    far = math.dist(wheel, ball)
    x, y = (b + (w - b) * 75.057 / far for w, b in zip(wheel, ball, strict=True))
    assert x / y == pytest.approx(grip_needed(**sizes, spacing=92.075), rel=1e-6)


@pytest.mark.parametrize("slope", [20, 35, 50])
def test_a_ball_in_the_corner_of_the_hopper_touches_the_first_roller(slope: float) -> None:
    corner = -hopper_lead_in(piece=FUEL, squeeze=SQUEEZE, wheel=WHEEL, slope=slope)
    r, a = FUEL / 2, math.radians(slope)
    x = corner + r * math.tan(a / 2)
    assert (x - corner) * math.sin(a) + r * math.cos(a) == pytest.approx(r)  # it touches the slope as well
    axis = WHEEL / 2 + FUEL - SQUEEZE
    assert r + WHEEL / 2 - math.hypot(x, axis - r) == pytest.approx(GRIP)


def test_a_steep_hopper_would_pinch_the_ball() -> None:
    with pytest.raises(ValueError, match="use at most 5"):
        hopper_lead_in(piece=FUEL, squeeze=SQUEEZE, wheel=WHEEL, slope=70)


def test_a_wall_gives_as_a_beam_on_two_supports_does() -> None:
    stiff = 48 * 2340 * (150 * 3.175**3 / 12) / 152.4**3  # 48 E I / L^3, E from Plaskolite's data sheet
    found = wall_stiffness(thickness=3.175, every=152.4, piece=150)
    assert found.value == pytest.approx(stiff, rel=0.01)
    assert found.value == pytest.approx(12.7, abs=0.2)


# Linking ----------------------------------------------------------------------------------------------------


def test_the_link_is_never_longer_than_asked(link: Link) -> None:
    assert 89.27 - 8 <= link.spacing <= 89.27
    assert link.option.ratio == pytest.approx(1)


def test_every_roller_of_a_row_turns_with_the_first(link: Link) -> None:
    a, row = row_of(link, [0, 0, 90])
    turned = turned_by(a, "roller1/shaft")
    for node in row.rollers:
        assert {f"{node.name}/wheel1", f"{node.name}/wheel3"} <= turned
    assert row.centres[-1] == pytest.approx((2 * link.spacing, link.spacing))


def test_a_missing_belt_leaves_rollers_that_do_not_turn(link: Link) -> None:
    """The planted fault for the test above."""
    a, left, right = sides()
    units = [a.add(roller(gap=GAP, carries=[soft()], start_outboard=link.room(2)), f"r{i}") for i in range(3)]
    for i, unit in enumerate(units):
        hang(a, unit, left["bottom"].shifted(x=i * link.spacing), right["top"])
    link_rollers(a, units[0], units[1], link)
    turned = turned_by(a, "r0/shaft")
    assert "r1/wheel1" in turned
    assert "r2/wheel1" not in turned


def turned_by(a: Assembly, part: str) -> set[str]:
    links, seen, todo = power_model(Context(a)).torque_links(), set(), [part]
    while todo:
        here = todo.pop()
        if here not in seen:
            seen.add(here)
            todo += links[here]
    return seen


def test_link_rollers_says_what_to_change(link: Link) -> None:
    a, left, right = sides()
    units = [a.add(roller(gap=GAP, carries=[soft()], start_outboard=room), f"r{i}")
             for i, room in enumerate((link.room(1), link.room(1), link.room(1), 0.0))]  # fmt: skip
    for unit, x in zip(units, (0, link.spacing, 2 * link.spacing + 1, -link.spacing), strict=True):
        hang(a, unit, left["bottom"].shifted(x=x), right["top"])
    with pytest.raises(ValueError, match=rf"89\.50 mm apart, and this belt needs {link.spacing:.2f}"):
        link_rollers(a, units[1], units[2], link)
    with pytest.raises(ValueError, match=rf"make r3 with start_outboard={link.room(1):.2f}"):
        link_rollers(a, units[3], units[0], link)
    link_rollers(a, units[0], units[1], link, name="first")
    with pytest.raises(ValueError, match="lane 1 of r0 already has a belt"):
        link_rollers(a, units[0], units[1], link, name="again")
    with pytest.raises(ValueError, match=rf"start_outboard={link.room(2):.2f}: .* 2 belts"):
        link_rollers(a, units[0], units[1], link, lane=2, name="second")


def pressed_side(a: Assembly, belt: str, first: str, last: str) -> int:
    """1 when the idler of a belt presses on the run on the left of the way from one roller to another.

    That is seen from the belt's side of the left plate, so from +Y. It comes from the push of the belt on the
    idler, and not from where the idler stands: one belt can stand on the other run and hold it as well.
    """
    [run] = [r for r in power_model(Context(a)).loops if r.path == belt]
    [i] = [i for i, end in enumerate(run.ends) if end.path == f"{belt}_idler_tube"]
    assert run.route is not None
    push = np.array(run.placed.frame.direction((*pushes(run.route, i), 0)))
    start, end = (np.array(a.locate(a.nodes[n]).origin) for n in (first, last))
    left = np.cross((0, 1, 0), end - start)
    return -int(np.sign(push @ left))  # the belt pushes the idler away from its other run


@pytest.mark.parametrize(("torque", "side", "nearest"), [(1.0, 1, 65), (2.5, -1, 84)])
def test_two_rollers_get_a_belt_with_an_idler_or_an_error_that_says_what_works(
    torque: float, side: Any, nearest: int
) -> None:
    job: dict[str, Any] = {"torque_nm": torque, "speed_rpm": 600, "kinds": ["belt"], "idler": side}
    held = []
    for apart in range(nearest, 290, 29):
        if apart > 205:
            with pytest.raises(
                LookupError, match="can have an idler that reaches far enough: at "
            ) as refused:
                plan_link(spacing=apart, **job)
            [works] = map(float, re.findall(r"shafts (\d+) mm apart: there it can", str(refused.value)))
            assert works - 8 <= plan_link(spacing=works, **job).spacing <= works
            continue
        made = plan_link(spacing=apart, **job)
        held.append(apart)
        assert made.idler == side
        assert apart - 8 <= made.spacing <= apart
        a, left, right = sides((600, 300))
        units = [
            a.add(roller(gap=GAP, carries=[soft()], start_outboard=made.room(1)), name)
            for name in ("r0", "r1")
        ]
        for x, unit in zip((-made.spacing / 2, made.spacing / 2), units, strict=True):
            hang(a, unit, left["bottom"].shifted(x=x), right["top"])
        link_rollers(a, *units, made, plate=left)
        assert pressed_side(a, "link", "r0", "r1") == side
        found = run_checks(Context(a), only=["power.loop-fit", "power.belt-match"]).findings()
        # At the smallest distance the idler makes up for holes from one guide, but not for marks by hand.
        assert all(f.severity is Severity.INFO and "one printed guide" in f.message for f in found)
        assert apart == nearest or found == []
        [note] = [n for n in a.notes if "its idler takes up the rest" in n]
        assert "-" not in "".join(re.findall(r"(\S+) mm too", note))
        assert hits(a) == (1, [])  # near each other, its pads would lie on the bearings
    assert len(held) >= 5


def test_a_link_with_an_idler_needs_the_plate_and_a_chain_gets_none() -> None:
    made = plan_link(spacing=100, torque_nm=1, speed_rpm=600, kinds=["belt"], idler=1)
    a, left, right = sides()
    units = [a.add(roller(gap=GAP, carries=[soft()], start_outboard=made.room(1)), f"r{i}") for i in range(2)]
    for i, unit in enumerate(units):
        hang(a, unit, left["bottom"].shifted(x=i * made.spacing), right["top"])
    with pytest.raises(ValueError, match="give link the plate= beside its belt"):
        link_rollers(a, *units, made)
    chain = plan_link(spacing=100, torque_nm=1, speed_rpm=600, kinds=["chain"], idler=1)
    assert chain.idler == 0
    assert chain == plan_link(spacing=100, torque_nm=1, speed_rpm=600, kinds=["chain"])


@pytest.mark.parametrize("side", [1, -1])
def test_every_idler_of_a_row_is_on_the_run_that_its_driven_roller_leaves_loose(side: Any) -> None:
    """The motor turns the second of four rollers, so in the first belt the second roller pulls."""
    made = plan_link(spacing=100, torque_nm=2, speed_rpm=600, kinds=["belt"], idler=side)
    a, _ = row_of(made, [0, 0, 0], driven=2)
    assert pressed_side(a, "roller_link1", "roller2", "roller1") == side
    assert pressed_side(a, "roller_link2", "roller2", "roller3") == side
    assert pressed_side(a, "roller_link3", "roller3", "roller4") == side
    assert [e for e in errors(a) if not e.startswith("power.torque-path: no motor turns")] == []


def test_the_shaft_outside_the_start_plate_is_full_so_nothing_slides(link: Link) -> None:
    """Every roller of a row: from the plate's bearing to the collar, the parts add up to the room."""
    a, row = row_of(link, [0, 0, 90])
    for node in row.rollers:
        unit = node.item
        spans = []
        for j in a.joins:
            if j.fixed.node is node and j.fixed.name == "axis" and "_link" in j.moving.node.name:
                low = j.link.origin[2] + unit.shaft_start  # type: ignore[union-attr]
                spans.append((low, low + j.moving.node.item.length))  # type: ignore[union-attr]
        spans.sort(reverse=True)
        assert spans[0][1] == pytest.approx(unit.start_outboard_at)  # type: ignore[union-attr]
        for near, far in pairwise(spans):
            assert near[0] == pytest.approx(far[1])
        assert spans[-1][0] == pytest.approx(unit.start_outboard_at - unit.start_outboard - THIN)  # type: ignore[union-attr]


def test_a_row_may_not_fold_back(link: Link) -> None:
    with pytest.raises(ValueError, match="rollers 1 and 3 are only 0"):
        row_of(link, [0, 180])
    with pytest.raises(ValueError, match="one direction for each roller"):
        row_of(link, [])
    with pytest.raises(ValueError, match="counted from 1"):
        row_of(link, [0], driven=3)


# The channel and its walls ----------------------------------------------------------------------------------


def test_a_channel_refuses_rollers_that_let_go_of_the_ball() -> None:
    long = plan_link(spacing=130, torque_nm=2.0, speed_rpm=900, kinds=["belt"])
    _, row = row_of(long, [0])
    with pytest.raises(ValueError, match=r"a piece would stop between two rollers: .* within 89\.3 mm"):
        Channel(row, piece=FUEL, squeeze=SQUEEZE)


def test_the_wall_must_be_on_the_outside_of_a_bend(link: Link) -> None:
    _, row = row_of(link, [0, 90])
    with pytest.raises(ValueError, match="inside of a 90 degree bend"):
        Channel(row, piece=FUEL, squeeze=SQUEEZE, side="left")


@pytest.mark.parametrize(
    ("headings", "side"), [([0, 90], "right"), ([0, -90], "left"), ([180, 90, 90], "left")]
)
def test_a_ball_goes_all_the_way_round_a_bend(link: Link, headings: list[float], side: Any) -> None:
    a, row = row_of(link, headings)
    channel = Channel(row, piece=FUEL, squeeze=SQUEEZE, side=side, lead_in=45, lead_out=45)
    sheets = wall(a, channel)
    assert [type(s.item) for s in sheets] == [Plate, CurvedSheet, Plate]
    ball = game_piece(2026, "FUEL")
    for across in (78.0, GAP / 2, 84.0):
        assert trouble(walk(a, row, ball, channel.path(before=45, after=45), across=across)) == []


def test_the_walls_stand_where_they_were_asked_to(link: Link) -> None:
    """A ball that goes 0.2 mm nearer to them than it should runs into them."""
    a, row = row_of(link, [0, 90])
    channel = Channel(row, piece=FUEL, squeeze=SQUEEZE, lead_in=45, lead_out=45)
    wall(a, channel)
    near = Channel(row, piece=FUEL + 0.4, squeeze=SQUEEZE)
    steps = walk(a, row, game_piece(2026, "FUEL"), near.path(), across=GAP / 2)
    assert {n for s in steps for n in s.blocked_by} >= {"wall1", "wall3"}


def test_walk_finds_a_brace_in_the_way_and_a_place_without_a_roller(link: Link) -> None:
    a, row = row_of(link, [0, 0])
    channel = Channel(row, piece=FUEL, squeeze=SQUEEZE)
    brace(a, row.spot(link.spacing, -140), row.end, name="oops")
    found = trouble(walk(a, row, game_piece(2026, "FUEL"), channel.path(after=80), across=GAP / 2))
    assert any("runs into oops" in t for t in found)
    assert "no roller touches the piece" in found[-1]
    assert found[-1].startswith("from (2")  # past the last roller, at x = 177


def test_a_ball_beside_the_wheels_is_not_driven(link: Link) -> None:
    a, row = row_of(link, [0], carries=[soft()], at=[12])
    channel = Channel(row, piece=FUEL, squeeze=SQUEEZE)
    steps = walk(a, row, game_piece(2026, "FUEL"), channel.path(), across=GAP / 2)
    assert "no roller touches the piece" in trouble(steps)[0]


def test_wheels_only_at_the_sides_of_the_ball_lose_it_between_two_rollers(link: Link) -> None:
    """A ball is thinner there: 25 mm from the middle a wheel presses 4 mm less."""
    a, row = row_of(link, [0], carries=[soft(), soft()], at=[GAP / 2 - 32, GAP / 2 + 32])
    steps = walk(a, row, game_piece(2026, "FUEL"), Channel(row, FUEL, SQUEEZE).path(), across=GAP / 2)
    found = trouble(steps)
    assert len(found) == 1
    assert "no roller touches the piece" in found[0]
    middle = [s for s in steps if not s.wheels]
    assert sum(s.at[0] for s in middle) / len(middle) == pytest.approx(link.spacing / 2, abs=3)


def test_a_wall_follows_its_plates(link: Link) -> None:
    """The sheet and its tubes hang on the plates, not on the robot."""
    a, left, right = sides()
    sheet = flat_wall(a, left["bottom"], right["top"], ((-100, 0), (200, 0)))
    assert errors(a) == []
    before = a.locate(sheet).origin
    b = Assembly("moved")
    moved = b.locate(b.add(a, "all", at=Frame.at(x=50)))
    assert (moved @ a.locate(sheet)).origin == pytest.approx((before[0] + 50, *before[1:]))
    top = a.locate(sheet) @ sheet["top"].frame  # type: ignore[index]
    assert top.z_axis == pytest.approx((0, 0, 1))  # pieces are on the left of a line that runs forward
    assert top.origin == pytest.approx((50, 0, HIGH))


def test_a_wall_too_short_for_two_tubes_is_refused() -> None:
    a, left, right = sides()
    with pytest.raises(ValueError, match="needs 80 for two tubes"):
        flat_wall(a, left["bottom"], right["top"], ((0, 0), (60, 0)))


# Curved sheets ----------------------------------------------------------------------------------------------


def test_a_curved_wall_that_would_crack_or_is_too_short_is_refused() -> None:
    a, left, right = sides()
    with pytest.raises(
        ValueError, match=r"3\.1\d mm polycarbonate may be curved to a 318 mm radius .* has 163"
    ):
        curved_wall(
            a, left["bottom"], right["top"], centre=(0, 0), radius=163, angles=(-90, 0), thickness=inch(1 / 8)
        )
    with pytest.raises(ValueError, match="turns only 20 degrees"):
        curved_wall(a, left["bottom"], right["top"], centre=(0, 0), radius=163, angles=(0, 20))


# Hoppers and the demonstration ------------------------------------------------------------------------------


def test_a_hopper_needs_the_wall_to_reach_its_corner(link: Link) -> None:
    a, row = row_of(link, [0])
    with pytest.raises(ValueError, match=r"give the channel lead_in=79\.6"):
        hopper(a, Channel(row, piece=FUEL, squeeze=SQUEEZE, lead_in=40), slope=50, height=320)
    need = hopper_lead_in(piece=FUEL, squeeze=SQUEEZE, wheel=WHEEL, slope=50)
    with pytest.raises(ValueError, match="at least 27"):
        hopper(a, Channel(row, piece=FUEL, squeeze=SQUEEZE, lead_in=need), slope=50, height=200)


def test_a_hopper_feeds_a_left_hand_channel_of_drums() -> None:
    """The pieces go backwards here, so the wall below them is on their left."""
    drum = Drum(length=100)
    sizes = {"piece": FUEL, "squeeze": SQUEEZE, "wheel": roller(gap=GAP, carries=[drum]).touch_diameter}
    near = plan_link(spacing=longest_spacing(**sizes), torque_nm=2, speed_rpm=900)
    a, row = row_of(near, [180, 180], carries=[drum], at=None)
    channel = Channel(row, FUEL, SQUEEZE, side="left", lead_in=hopper_lead_in(**sizes, slope=50), lead_out=40)
    wall(a, channel)
    feed, ball = hopper(a, channel, slope=50, height=340), game_piece(2026, "FUEL")
    assert trouble(walk(a, row, ball, channel.path(before=feed.rest, after=40), across=GAP / 2)) == []
    rolling = walk(a, row, ball, feed.path, across=GAP / 2)
    assert not any(s.blocked_by for s in rolling)
    assert rolling[-1].wheels
    assert feed.path[0][0] > feed.path[-1][0] > 0  # it comes from in front


@pytest.mark.parametrize(("heading", "side"), [(0.0, "right"), (180.0, "left")])
def test_a_driven_hopper_carries_a_ball_to_the_channel(heading: float, side: Any) -> None:
    sizes = {"piece": FUEL, "squeeze": SQUEEZE, "wheel": WHEEL}
    near = plan_link(spacing=longest_spacing(**sizes), torque_nm=2, speed_rpm=900)
    a, row = row_of(near, [heading])
    lead = hopper_lead_in(**sizes, slope=29)
    channel = Channel(row, FUEL, SQUEEZE, side=side, lead_in=lead, lead_out=40)
    under = floor_rollers(a, channel, slope=29, torque_nm=2, speed_rpm=900)
    feed, ball = driven_hopper(a, channel, under, length=300, height=400), game_piece(2026, "FUEL")
    assert len(feed.sheets) == 3
    base = a.locate(row.start.node) @ row.start.frame
    way = np.array([base.point((x, y, 0)) for x, y in feed.path])
    for node in under.rollers:  # the ball rolls over the top of each, and just touches it
        away = np.linalg.norm((way - a.locate(node).origin)[:, [0, 2]], axis=1).min()
        assert away == pytest.approx((FUEL + under.wheel) / 2, abs=0.1)
    steps = walk(a, row, ball, feed.path, across=GAP / 2)
    assert not any(s.blocked_by for s in steps)
    assert steps[-1].wheels  # it comes to rest in reach of the channel's first roller
    assert way[0, 2] > way[-1, 2]


def test_a_driven_hopper_says_what_size_it_needs(link: Link) -> None:
    sizes = {"piece": FUEL, "squeeze": SQUEEZE, "wheel": WHEEL}
    a, row = row_of(link, [0])
    channel = Channel(row, FUEL, SQUEEZE, lead_in=hopper_lead_in(**sizes, slope=29))
    under = floor_rollers(a, channel, slope=29, torque_nm=2, speed_rpm=900)
    with pytest.raises(ValueError, match=r"needs length=2\d\d or more, and height=3\d\d or more"):
        driven_hopper(a, channel, under, length=480, height=300)
    short = Channel(row, FUEL, SQUEEZE, lead_in=40)
    with pytest.raises(ValueError, match=r"give the channel lead_in=64\.0 for floor rollers that slope 29"):
        driven_hopper(a, short, under, length=480, height=500)


@pytest.fixture(scope="module")
def chain() -> Link:
    nearest = longest_spacing(piece=FUEL, squeeze=SQUEEZE, wheel=WHEEL)
    return plan_link(spacing=nearest, torque_nm=2.0, speed_rpm=900, kinds=["chain"])


def over_a_channel(link: Link, *, heading: float = 0.0, side: Any = "right", front: bool = True) -> Any:
    """A channel with driven rollers behind its entrance, and what the front rollers of its hopper need."""
    sizes = {"piece": FUEL, "squeeze": SQUEEZE, "wheel": WHEEL}
    a, row = row_of(link, [heading], size=(1200, 1200))
    channel = Channel(row, FUEL, SQUEEZE, side=side, lead_in=hopper_lead_in(**sizes, slope=29))
    under = floor_rollers(a, channel, slope=29, torque_nm=2, speed_rpm=900, front=front)
    return a, channel, under, {"torque_nm": 2, "speed_rpm": 900}


@pytest.mark.parametrize(("heading", "side"), [(0.0, "right"), (180.0, "left")])
@pytest.mark.parametrize("lean", [10.0, 15.0, 25.0])
def test_the_front_rollers_stand_in_the_front_wall_and_leave_the_way_free(
    chain: Link, heading: float, side: Any, lean: float
) -> None:
    a, channel, under, turning = over_a_channel(chain, heading=heading, side=side)
    front = front_rollers(a, channel, under, lean=lean, **turning)
    feed = driven_hopper(a, channel, under, front=front, length=480, height=500, lean=lean)
    sheet = a.locate(feed.front)
    for node in front.rollers:  # each stands 20 mm out of the plane of the sheet above them
        middle = sheet.inverse().point(a.locate(node).origin)
        assert abs(middle[2]) + front.wheel / 2 == pytest.approx(20, abs=4)  # and the sheet has a thickness
    lowest = min(a.locate(n).origin[2] for n in front.rollers)
    first = a.locate(channel.row.rollers[0]).origin[2]
    assert lowest - first > (WHEEL + front.wheel) / 2 + 5  # clear of the channel's first roller
    ball = game_piece(2026, "FUEL")
    steps = walk(a, channel.row, ball, feed.path, across=GAP / 2)
    assert not any(s.blocked_by for s in steps)
    assert [e for e in errors(a) if "no motor turns" not in e] == []


def test_front_rollers_say_what_is_wrong(link: Link, chain: Link) -> None:
    a, channel, under, turning = over_a_channel(link)  # a belt, and wider than the chain of the floor
    with pytest.raises(ValueError, match=r"would rub on the channel's belt: that takes 17\.0 mm"):
        front_rollers(a, channel, under, **turning)
    a, channel, under, turning = over_a_channel(chain, front=False)
    with pytest.raises(ValueError, match=r"make the floor_rollers\(\.\.\.\) with front=True"):
        front_rollers(a, channel, under, **turning)
    a, channel, under, turning = over_a_channel(chain)
    front = front_rollers(a, channel, under, lean=15, **turning)
    with pytest.raises(ValueError, match=r"front_rollers\(\.\.\.\) with the same lean=5 as this wall"):
        driven_hopper(a, channel, under, front=front, length=480, height=500, lean=5)
    with pytest.raises(ValueError, match=r"and height=4\d\d or more"):
        driven_hopper(a, channel, under, front=front, length=480, height=400)


def test_the_example_at_the_top_of_each_module_runs() -> None:
    """New designs start from them."""
    for module, gap in ((conveyor, 320.0), (rollers, inch(20)), (shooter, 210.0)):
        a, lie = Assembly("example"), Frame.looking((0, 0, HIGH), "+Y", "+X")
        plate = Plate(thickness=THICK, size=(1400, 900), material="polycarbonate", name="side")
        left = a.add(plate, "left", at=lie.shifted(z=gap / 2))
        right = a.add(plate, "right", at=lie.shifted(z=-gap / 2 - THICK))
        names = {**vars(rollers), **vars(module), "a": a, "left": left, "right": right, "inch": inch}
        names |= {"wheel": soft(), "lane": gap, "ball": 150.114}
        if module is shooter:
            names["wheel"] = Wheel(component_id="ttb.solid-urethane-wheels", part_number="TTB-0106")
            names["brass"] = Wheel(component_id="sds.4in-brass-flywheel")
        if module is rollers:  # its start plate looks up at the end plate
            names |= {"left": right, "right": left}
        blocks = re.findall(r"(?:^    .*\n|^\n)+", module.__doc__ or "", re.MULTILINE)
        exec("\n".join(textwrap.dedent(b) for b in blocks), names)
        assert len(a.nodes) > 6


def demo(name: str) -> Any:
    spec = importlib.util.spec_from_file_location(name, Path(__file__).parents[1] / "designs" / f"{name}.py")
    assert spec
    assert spec.loader
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.mark.parametrize("settings", [{}, {"lanes": "1", "most_per_second": "6"}])
def test_the_indexer_has_no_errors(settings: dict[str, str]) -> None:
    found = load_design("demo_indexer", settings).validate().findings()
    assert [f"{f.check}: {f.message}" for f in found if f.severity.value == "error"] == []


@pytest.mark.parametrize("lanes", [1, 2, 3])
def test_fuel_rolls_down_the_hopper_and_is_carried_out_at_the_top(lanes: int) -> None:
    module = demo("demo_indexer")
    robot, channel, feed = module.indexer(lanes, 8.0 * lanes, 60.0, inch(20))
    ball, row = game_piece(2026, "FUEL"), channel.row
    lane = row.gap / lanes
    ways = channel.path(before=feed.rest, after=45)
    for i in range(lanes):
        for beside in (-4.5, 0, 4.5):  # from one side of its lane to the other
            across = (i + 0.5) * lane + beside
            assert trouble(walk(robot, row, ball, ways, across=across)) == []
        rolling = walk(robot, row, ball, feed.path, across=(i + 0.5) * lane)
        assert not any(s.blocked_by for s in rolling)
        assert rolling[-1].wheels  # the lowest ball is always in reach of the first roller
    out = robot.locate(row.start.node) @ row.start.frame @ Frame.at(*ways[-1])
    start = robot.locate(row.start.node) @ row.start.frame @ Frame.at(*ways[0])
    assert out.origin[2] - start.origin[2] > inch(5)  # lifted


def test_one_motor_turns_every_wheel_of_the_indexer() -> None:
    robot = load_design("demo_indexer", {}).assembly
    turned = turned_by(robot, "roller_drive_gearbox/motor/motor")
    wheels = [p.path for p in robot.parts() if "/wheel" in p.path]
    assert len(wheels) == 4 * 6
    assert set(wheels) <= turned


def test_the_other_motor_turns_the_floor_and_the_front_wall_of_the_indexer() -> None:
    robot = load_design("demo_indexer", {}).assembly
    turned = turned_by(robot, "floor_drive_gearbox/motor/motor")
    drums = {
        p.path for p in robot.parts() if p.path.endswith("/shaft") and p.path.startswith(("floor", "front"))
    }
    assert len(drums) == 6 + 3
    assert drums <= turned


def test_the_side_of_the_front_rollers_toward_the_heap_moves_up_while_the_floor_carries_it_in() -> None:
    """Turned the other way they press the heap into the entrance, and it jams more often."""
    model = mechanism(load_design("demo_indexer", {}).assembly)
    place, turns = model.place(), {k.name: k.motion for k in model.links if k.motion}

    def surface(name: str, side: tuple[float, float, float]) -> Any:
        """Which way that side of a roller goes, when the floor's motor turns it by plus one."""
        joint = turns[f"{name}/shaft"]
        assert (joint.follows or f"{name}/shaft") == "floor6/shaft"
        return np.cross(np.array(place[f"{name}/shaft"].z_axis) * joint.ratio, side)

    forward = np.sign(surface("floor1", (0, 0, 1))[0])
    for i in range(1, 7):
        assert surface(f"floor{i}", (0, 0, 1))[0] * forward == pytest.approx(1)
    for i in range(1, 4):  # the heap is behind them
        assert surface(f"front{i}", (-1, 0, 0))[2] * forward == pytest.approx(1)
