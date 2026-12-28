"""The four-bar linkage: the loop against published examples, and that the built one closes and works."""

import cmath
import math
import textwrap
from dataclasses import replace
from itertools import pairwise
from typing import Literal

import pytest

from frccad.checks.findings import Severity
from frccad.checks.suite import validate
from frccad.core.assembly import Assembly, Joint, Node
from frccad.core.frames import Frame
from frccad.generators import linkage as module
from frccad.generators.linkage import (
    FollowingJoint,
    FourBar,
    Linkage,
    LinkageError,
    Mass,
    bars,
    drive_linkage,
    linkage,
    plan_linkage_drive,
    room,
)
from frccad.generators.pivots import Pivot, stop_block
from frccad.parts.stock import Plate
from frccad.units import inch

THICK = inch(0.25)


def williams(r2: float, r3: float, r4: float, *, r1: float = 10, turn: float = 0, at: float = 60) -> FourBar:
    """A linkage in the notation of R. L. Williams II, ME 3011 NotesBook Supplement, Ohio University, 2021.

    Links 1 to 4 are ground, input, coupler and output. The ground link points at ``turn`` degrees.
    https://sites.ohio.edu/williams/html/PDF/Supplement3011.pdf, "Joint Limit Example" 1 to 4.
    """
    pivot = cmath.rect(r1, math.radians(turn))
    return FourBar.of_lengths(
        rocker_pivot=(pivot.real, pivot.imag), crank=r2, coupler=r3, rocker=r4, crank_deg=at
    )


def direction(a: tuple[float, float], b: tuple[float, float]) -> float:
    return math.degrees(cmath.phase(complex(*b) - complex(*a)))


# The loop


def test_the_open_and_crossed_positions_close_the_loop_by_hand() -> None:
    """a=40, b=120, c=80, d=100 with the crank at 40 degrees. The vectors a + b = d + c in both shapes."""
    for crossed, coupler, rocker in ((False, 20.30, 57.32), (True, -60.98, -98.00)):
        four = FourBar.of_lengths(
            rocker_pivot=(100, 0), crank=40, coupler=120, rocker=80, crank_deg=40, crossed=crossed
        )
        assert direction(four.crank_pin, four.rocker_pin) == pytest.approx(coupler, abs=0.01)
        assert direction(four.rocker_pivot, four.rocker_pin) == pytest.approx(rocker, abs=0.01)
        for angle, length, other in ((coupler, 120, 40), (rocker, 80, None)):
            start = cmath.rect(40, math.radians(40)) if other else 100
            end = start + cmath.rect(length, math.radians(angle))
            assert abs(end - complex(*four.rocker_pin)) < 0.02


def test_the_toggles_are_where_williams_puts_them() -> None:
    double_rocker = williams(6, 8, 7)
    assert [t + 60 for t in double_rocker.limits] == pytest.approx([-137.9, 137.9], abs=0.05)
    folded = williams(8, 4, 7, at=45)
    assert [t + 45 for t in folded.limits] == pytest.approx([14.4, 74.4], abs=0.05)
    assert williams(4, 8, 7).limits == (-math.inf, math.inf)
    below = williams(8, 4, 7, at=-45)  # the same linkage on the other side of the ground link
    assert [t - 45 for t in below.limits] == pytest.approx([-74.4, -14.4], abs=0.05)


@pytest.mark.parametrize(
    ("four", "least", "most"),
    [(williams(4, 8, 7), 92.0, 161.8), (williams(3, 8, 7, r1=11.18, turn=10.3), 120.1, 172.5)],
)
def test_the_rocker_turns_back_where_crank_and_coupler_are_in_line(four, least, most) -> None:
    ends = [direction(four.rocker_pivot, four.at(t).rocker_pin) for t in four.dead_points]
    assert min(ends) == pytest.approx(least, abs=0.05)
    assert max(ends) == pytest.approx(most, abs=0.06)
    every = [direction(four.rocker_pivot, four.at(t).rocker_pin) for t in range(360)]
    assert min(every) == pytest.approx(least, abs=0.1)
    assert max(every) == pytest.approx(most, abs=0.1)
    for t in four.dead_points:
        assert four.rates(t)[1] == pytest.approx(0, abs=1e-6)


@pytest.mark.parametrize("seed", range(40))
def test_toggles_and_lengths_against_brute_force(seed: int) -> None:
    """Walk the crank in small steps until the bars cannot reach each other any more."""
    a, b, c = (20 + 13 * ((seed * k) % 11) for k in (3, 7, 5))
    pivot, start = (70.0, 25.0), 37.0 * seed
    try:
        four = FourBar.of_lengths(rocker_pivot=pivot, crank=a, coupler=b, rocker=c, crank_deg=start)
    except LinkageError:
        apart = abs(complex(*pivot) - cmath.rect(a, math.radians(start)))
        assert not abs(b - c) < apart < b + c
        return
    low, high = four.limits
    for way, limit in ((-1, low), (1, high)):
        turn = 0.0
        while abs(turn) < 360:
            apart = abs(complex(*pivot) - cmath.rect(a, math.radians(start + turn)))
            if not abs(b - c) <= apart <= b + c:
                break
            now = four.at(turn)
            pins = complex(*now.crank_pin), complex(*now.rocker_pin)
            assert (abs(pins[0]), abs(pins[1] - pins[0]), abs(pins[1] - complex(*pivot))) == pytest.approx(
                (a, b, c)
            )
            turn += way * 0.05
        assert turn == pytest.approx(limit, abs=0.06) if math.isfinite(limit) else abs(turn) >= 360


def test_bars_that_cannot_meet_are_refused_with_the_gap() -> None:
    with pytest.raises(LinkageError, match=r"its pin is 60\.0 mm from the rocker's pivot.*10\.0 to 50\.0 mm"):
        FourBar.of_lengths(rocker_pivot=(100, 0), crank=40, coupler=30, rocker=20, crank_deg=0)
    with pytest.raises(LinkageError, match="in line as drawn"):
        FourBar((100, 0), (40, 0), (70, 0))
    with pytest.raises(LinkageError, match="in one place"):
        FourBar((100, 0), (40, 0), (40, 0))


def test_a_travel_over_a_toggle_is_refused_and_a_flat_one_is_pointed_out() -> None:
    four = williams(8, 4, 7, at=45)
    with pytest.raises(LinkageError, match=r"jams at 29\.4 degrees.*upper limit is 40"):
        four.check_travel(-10, 40)
    with pytest.raises(LinkageError, match="cannot turn to 40"):
        four.at(40)
    assert "only" in four.problems(-10, 25)[0]
    assert "jams at -30.6 and 29.4" in four.text(-10, 10)
    square = FourBar((0, 100), (200, 0), (200, 100))
    assert square.problems(-40, 40) == []


def test_rates_match_the_positions() -> None:
    four = williams(4, 8, 7)
    for turn in range(-170, 180, 20):
        before, after = four.at(turn - 0.001), four.at(turn + 0.001)
        slopes = [(getattr(after, n) - getattr(before, n)) / 0.002 for n in ("coupler", "rocker")]
        assert four.rates(turn) == pytest.approx(slopes, abs=1e-4)


def test_the_torque_holds_every_bar_in_balance() -> None:
    """Free bodies by hand: the coupler's weight goes to the crank's pin and along the massless rocker."""
    four = FourBar((-6, 192), (98, -320), (154, -183))
    load = Mass(2.0, 220, -250)
    for turn in (0, 30, 60, 95):
        now = four.at(turn)
        b, c, d = (complex(*p) for p in (now.crank_pin, now.rocker_pin, four.rocker_pivot))
        p, weight = complex(*four.carried((load.x, load.y), "coupler", turn)), -2.0j * 9.80665
        along = (c - d) / abs(c - d)

        def moment(arm: complex, force: complex) -> float:
            return (arm.conjugate() * force).imag

        push = -moment(p - b, weight) / moment(c - b, along)  # by moments about the crank's pin
        on_crank = weight + push * along  # what is left for the pin to carry
        assert four.torque_nm([load], turn) == pytest.approx(-moment(b, on_crank) / 1000, rel=1e-9)
    # A parallelogram keeps its load level, so the load acts at the crank's radius wherever it is.
    level = FourBar((0, 100), (300, 0), (300, 100))
    for x in (300, 500):
        assert level.torque_nm([Mass(1, x, 40)], 0) == pytest.approx(0.3 * 9.80665)
        assert level.inertia_kg_m2([Mass(1, x, 40)], 25) == pytest.approx(0.09)


# The built linkage


SQUARE = FourBar((0, 110), (300, -90), (318, 40))
LIFT = Joint("lift", "revolute", -15, 45)


def stand(apart: float, size: tuple[float, float] = (120, 260)) -> tuple[Assembly, Node, Node]:
    robot = Assembly("linkage test")
    nodes = []
    for name, y in (("left", apart / 2 + THICK), ("right", -apart / 2)):
        side = Plate(thickness=THICK, size=size, material="polycarbonate", name=name)
        nodes.append(robot.add(side, name, at=Frame.looking((0, y, 600), "-Y", "+X")))
    return robot, nodes[0], nodes[1]


def built(
    stock: str = "plate", outside: bool = False, size: tuple[float, float] = (120, 260)
) -> tuple[Assembly, Linkage]:
    wall = THICK if stock == "plate" else inch(1)
    width = 200.0
    over = room(width) + 2 * wall
    apart = room(over, driven=True)
    if outside:  # the bars go round the frame, so the frame sets their width
        apart = width - 2 * THICK
        over = room(width, driven=True) + 2 * wall
    robot, left, right = stand(apart, size)
    members = {
        "crank": bars(SQUARE.crank, over=over, stock=stock, name="Crank"),  # type: ignore[arg-type]
        "rocker": bars(SQUARE.rocker, over=over, stock=stock, name="Rocker"),  # type: ignore[arg-type]
        "coupler": bars(SQUARE.coupler, over=width, name="Coupler", brace_at=SQUARE.coupler / 2),
    }
    crank, rocker, coupler = (robot.add(unit, name) for name, unit in members.items())
    faces = (left["bottom"], right["top"]) if outside else (left["top"], right["bottom"])
    made = linkage(
        robot, SQUARE, start=faces[0], end=faces[1], crank=crank, coupler=coupler, rocker=rocker, joint=LIFT
    )
    robot.configure("low", lift=LIFT.lower)
    robot.configure("high", lift=LIFT.upper)
    return robot, made


def found(robot: Assembly, *only: str) -> list[str]:
    return [f"{f.severity.value} {f.check}: {f.message}" for f in validate(robot, only=only).findings()]


def errors(robot: Assembly, *only: str) -> list[str]:
    return [f for f in found(robot, *only) if f.startswith(Severity.ERROR.value)]


LAYOUTS = [("plate", False), ("plate", True), ("1x2", False), ("1x2", True)]


@pytest.mark.parametrize(("stock", "outside"), LAYOUTS)
def test_the_loop_stays_closed_through_the_whole_travel(stock: str, outside: bool) -> None:
    robot, made = built(stock, outside)
    for turn in (-15, -4, 0, 7.3, 21, 45):
        pose = robot.pose({"lift": turn})
        assert max(robot.claim_error(j, pose)[0] for j in robot.joins) < 1e-6
        assert max(robot.claim_error(j, pose)[1] for j in robot.joins) < 1e-6
        now = SQUARE.at(turn)
        for label, (x, z) in (("crank_pin", now.crank_pin), ("rocker_pin", now.rocker_pin)):
            axle = next(p for p in robot.parts(pose) if p.path.endswith(f"linkage_{label}_axle"))
            assert (axle.frame.origin[0], axle.frame.origin[2] - 600) == pytest.approx((x, z), abs=1e-6)
    assert made.crank.joint.name == "lift"


@pytest.mark.parametrize(("stock", "outside"), LAYOUTS)
def test_every_layout_moves_freely_on_supported_axles(stock: str, outside: bool) -> None:
    robot, _ = built(stock, outside)
    wanted = ("structure.claims", "geometry.interference", "motion.travel", "power.shaft-support",
              "power.retention", "fastening", "manufacturing")  # fmt: skip
    assert errors(robot, *wanted) == []


def test_a_follower_built_for_another_loop_is_found() -> None:
    """The planted fault: the rocker's joint follows a linkage whose pivot is 2 mm away."""
    robot, _ = built()
    join = next(j for j in robot.joins if j.joint and j.joint.name == "lift_rocker")
    assert isinstance(join.joint, FollowingJoint)
    wrong = replace(join.joint, four=replace(SQUARE, rocker_pivot=(2, 110)))
    bad = replace(join, joint=wrong)
    robot.joins[robot.joins.index(join)] = bad
    join.moving.node.placed_by = bad
    assert any("not true at pose low, high" in e for e in found(robot, "structure.claims"))
    assert any("rocker_pin" in e for e in errors(robot, "geometry.interference"))


def test_the_followers_never_turn_faster_than_their_ratio() -> None:
    robot, _ = built()
    joints = robot.joints()
    for name in ("lift_coupler", "lift_rocker"):
        joint = joints[name]
        steps = [joint.turned(-15 + 0.05 * i) for i in range(1201)]  # type: ignore[attr-defined]
        fastest = max(abs(b - a) for a, b in pairwise(steps)) / 0.05
        assert 0.9 * joint.ratio < fastest <= joint.ratio


def test_the_curve_of_a_follower_is_its_motion() -> None:
    joint = built()[0].joints()["lift_coupler"]
    assert isinstance(joint, FollowingJoint)
    points = joint.curve()
    assert (points[0][0], points[-1][0]) == pytest.approx((joint.lower, joint.upper))
    for (a, x), (b, y) in pairwise(points):
        half_way = joint.motion((a + b) / 2)
        assert half_way.is_close(Frame.rotation("+Z", (x + y) / 2), tol_deg=0.01)


def test_a_follower_stays_put_past_the_toggle() -> None:
    """The stop check looks ten degrees past the limits, and may not fail there."""
    four = williams(8, 4, 7, at=45)
    joint = FollowingJoint("x", "revolute", -20, 20, follows="lift", ratio=1, four=four, member="rocker")
    jammed = four.limits[1]
    assert joint.motion(jammed + 8).is_close(joint.motion(jammed))


def hang(crank: Assembly, coupler: Assembly, end: str = "bottom", joint: Joint = LIFT) -> None:
    over = room(200) + 2 * THICK
    robot, left, right = stand(room(over, driven=True))
    rocker = bars(SQUARE.rocker, over=over, name="rocker")
    crank_node, coupler_node, rocker_node = (robot.add(u) for u in (crank, coupler, rocker))
    linkage(
        robot, SQUARE, start=left["top"], end=right[end], joint=joint,
        crank=crank_node, coupler=coupler_node, rocker=rocker_node,
    )  # fmt: skip


def test_mistakes_in_the_members_are_refused() -> None:
    over = room(200) + 2 * THICK

    def crank(length: float = SQUARE.crank, **more) -> Assembly:
        return bars(length, over=over, name="crank", **more)

    def coupler(width: float = 200) -> Assembly:
        return bars(SQUARE.coupler, over=width, name="coupler")

    with pytest.raises(LinkageError, match=r"corners of crank are 310\.00 mm apart.*needs 313\.21"):
        hang(crank(310), coupler())
    with pytest.raises(ValueError, match=r"crank is 220\.0 mm wide inside, and coupler needs 230\.0"):
        hang(crank(), coupler(210))
    with pytest.raises(ValueError, match="home=0"):
        hang(crank(), coupler(), joint=Joint("lift", "revolute", 10, 40, home=20))
    with pytest.raises(ValueError, match="look the same way"):
        hang(crank(), coupler(), end="top")
    with pytest.raises(ValueError, match="use 1x2 tube on edge"):
        hang(crank(stock="1x1"), coupler())
    with pytest.raises(TypeError, match="subassembly with two side walls"):
        hang(Plate(thickness=THICK, size=(300, 60), name="crank"), coupler())  # type: ignore[arg-type]
    with pytest.raises(KeyError, match="expose_corners"):
        hang(Assembly("crank"), coupler())


# Stops


def beside(bar: Pivot, near: tuple[float, float], far: tuple[float, float], along: float, off: float) -> dict:
    """The point ``along`` a bar and ``off`` to its left, and the way that edge looks."""
    way = cmath.phase(complex(*far) - complex(*near))
    spot = complex(along, off) * cmath.rect(1, way)
    return {
        "turning": bar,
        "edge": (spot.real, spot.imag),
        "facing": math.degrees(way) + math.copysign(90, off),
    }


@pytest.mark.parametrize("stock", ["plate", "1x2"])
def test_stop_blocks_catch_bars_of_plate_and_of_tube(stock: str) -> None:
    robot, made = built(stock, size=(480, 480))
    half = inch(1.5) if stock == "plate" else inch(1)
    low = beside(made.crank, (0, 0), SQUARE.crank_pin, 130, -half)
    high = beside(made.rocker, SQUARE.rocker_pivot, SQUARE.rocker_pin, 85, half)
    for name, angle, spot in (("low", -16.5, low), ("high", SQUARE.at(46.5).rocker, high)):
        stop_block(robot, angle=angle, name=name, **spot)
    stopped = found(robot, "motion.hard-stops")
    assert len(stopped) == 1
    assert "crank/start meets low at -16.5 (lower end)" in stopped[0]
    assert "rocker/start meets high at 46.5 (upper end)" in stopped[0]
    assert errors(robot, "geometry", "fastening", "manufacturing", "motion.travel") == []
    block = robot.nodes["low"].item
    assert block.height == pytest.approx(10 + (THICK if stock == "plate" else inch(1)))  # type: ignore[union-attr]


@pytest.mark.parametrize("stock", ["plate", "1x2"])
def test_bars_outside_the_frame_need_stops_too(stock: str) -> None:
    """Their axles turn in the frame's bearings, 0.5 mm from a spacer. That is no hard stop."""
    robot, _ = built(stock, outside=True)
    assert len(errors(robot, "motion.hard-stops")) == 2


def test_a_stop_block_says_what_it_can_catch() -> None:
    robot, made = built()
    axle = replace(made.crank, arm_start=made.crank.axle["axis"])
    with pytest.raises(
        TypeError, match="catches a Plate or a RectTube, and linkage_crank_pivot_axle is neither"
    ):
        stop_block(robot, axle, angle=-16, edge=(100, -35), facing=-90)


# The drive


def test_the_example_in_the_docstring_can_be_made() -> None:
    """Copied as it stands. The screws of the crank's sprocket have to stay clear of the plate's end."""
    robot, left, right = stand(room(215, driven=True), size=(500, 900))
    tray = robot.add(bars(148.0034, over=215 - 2 * THICK - 20, width=50, name="tray"), "tray")
    text = textwrap.dedent((module.__doc__ or "").split("\n\n", 1)[1].split("**Coordinates.**")[0])
    names = {**vars(module), "robot": robot, "left": left, "right": right, "tray": tray}
    exec(text, names)
    assert "linkage_drive_sprocket" in robot.nodes["crank"].item.nodes  # type: ignore[union-attr]
    assert errors(robot, "manufacturing", "fastening") == []


@pytest.mark.parametrize(("width", "end"), [(64.0, 36.0), (inch(3), None)])
def test_a_plate_crank_has_room_for_the_sprockets_screws(width: float, end: float | None) -> None:
    over = room(200) + 2 * THICK
    robot, left, right = stand(room(over, driven=True), size=(420, 420))
    crank = robot.add(bars(SQUARE.crank, over=over, width=width, end=end), "crank")
    rocker = robot.add(bars(SQUARE.rocker, over=over), "rocker")
    coupler = robot.add(bars(SQUARE.coupler, over=200), "coupler")
    made = linkage(
        robot, SQUARE, start=left["top"], end=right["bottom"], crank=crank, coupler=coupler, rocker=rocker,
        joint=LIFT,
    )  # fmt: skip
    drive_linkage(robot, made, plan_linkage_drive(SQUARE, [Mass(3, 300, 0)], -15, 45, seconds=1.5,
                                                  motor_at=(-120, -60)))  # fmt: skip
    assert errors(robot, "manufacturing.hole-edge") == []


@pytest.mark.parametrize("cam", [1, -1])
def test_a_cam_can_set_how_tight_the_chain_is(cam: Literal[1, -1]) -> None:
    """The weight turns this crank towards negative angles, so -1 puts it on the loose run. Both have room."""
    robot, made = built("plate", size=(420, 420))
    drive = plan_linkage_drive(SQUARE, [Mass(3, 300, 0)], -15, 45, seconds=1.5, motor_at=(-120, -60))
    drive_linkage(robot, made, drive, cam=cam)
    assert errors(robot, "power", "structure.claims", "geometry", "motion.travel", "manufacturing") == []
    crank, motor, disc = (
        robot.locate(robot.nodes[n]).origin
        for n in ("crank", "linkage_drive_driver", "linkage_drive_chain_cam")
    )
    line = motor[2] + (crank[2] - motor[2]) * (disc[0] - motor[0]) / (crank[0] - motor[0])
    # The crank points forward and the gearbox is behind it. The weight pulls the upper run tight.
    assert (disc[2] < line) is (cam == -1)


def test_a_crank_of_1x1_tube_cannot_carry_the_sprocket() -> None:
    robot, made = built("1x1", outside=True, size=(420, 420))
    drive = plan_linkage_drive(SQUARE, [Mass(3, 300, 0)], -15, 45, seconds=1.5, motor_at=(-120, -60))
    with pytest.raises(
        ValueError, match=r"25\.4 mm wide, and no screw .* make crank of plate, or of 1x2 tube"
    ):
        drive_linkage(robot, made, drive)


def test_the_drive_is_sized_for_the_hardest_place() -> None:
    level = FourBar((0, 100), (300, 0), (300, 100))
    drive = plan_linkage_drive(level, [Mass(3, 450, 50)], -40, 60, seconds=1, motor_at=(-150, -40))
    # The load rises fastest with the bars level: 3 kg at the crank's 300 mm, wherever it is on the coupler.
    assert 4 * drive.peak_torque_nm > 3 * 9.80665 * 0.3
    with pytest.raises(ValueError, match="nothing to lift"):
        plan_linkage_drive(level, [], -40, 60, seconds=1, motor_at=(-150, -40))
    with pytest.raises(LinkageError, match="jams"):
        plan_linkage_drive(williams(8, 4, 7), [Mass(3, 5, 5)], -40, 60, seconds=1, motor_at=(-150, -40))


@pytest.mark.slow
@pytest.mark.parametrize(("stock", "outside"), LAYOUTS)
def test_the_motor_turns_the_crank(stock: str, outside: bool) -> None:
    robot, made = built(stock, outside, size=(420, 420))
    masses, unknown = made.weigh(robot)
    assert {m.on for m in masses} == {"crank", "coupler", "rocker"}
    assert unknown == []
    drive = plan_linkage_drive(
        SQUARE, masses, -15, 45, seconds=1.5, motor_at=(-120, -60), motors=["rev.neo-vortex"]
    )
    assert any("no motor turns crank/end" in e for e in errors(robot, "power.torque-path"))
    if stock == "plate" and not outside:  # the frame without room for the chain
        with pytest.raises(ValueError, match=r"10\.0 mm between the crank and the frame.*need 18\.4"):
            drive_linkage(robot, replace(made, crank=replace(made.crank, span=made.crank.arm_to + 10)), drive)
    drive_linkage(robot, made, drive)
    assert errors(robot, "power", "structure.claims", "fastening", "geometry", "motion.travel") == []
