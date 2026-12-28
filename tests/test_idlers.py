"""The idler of a belt: it fits, it presses on the right run, and it takes up what its note says."""

from __future__ import annotations

import math
import re
from collections.abc import Callable
from dataclasses import replace
from functools import partial
from typing import Any

import pytest
from scipy.optimize import brentq
from test_rollers import errors, powered

from frccad.calc.transmission import BELT_SLACK, BELT_TIGHT, Wheel, fit_loop, pushes, take_up, wrap_loop
from frccad.checks.context import Context
from frccad.checks.findings import Severity, run_checks
from frccad.checks.interference import Scene, find_overlaps, near_pairs
from frccad.checks.power import power_model
from frccad.core.assembly import Assembly
from frccad.core.frames import Frame
from frccad.design import load_design
from frccad.fab.steps import plan_work
from frccad.generators.conveyor import plan_link
from frccad.generators.idlers import (
    HOLE,
    PAD,
    TRAVEL,
    IdlerTube,
    Side,
    Tightened,
    belt_idler,
    idler_distance,
    off_in_a_guide,
    with_room,
)
from frccad.generators.rollers import RollerDrive, plan_drive
from frccad.generators.shooter import plan_belt
from frccad.parts.bearings import Bearing
from frccad.parts.belts import Belt
from frccad.parts.stock import Plate, RectTube
from frccad.select.transmission import DriveOption
from frccad.team.profile import Accuracy, load_profile
from frccad.units import inch

HAND = load_profile().accuracy[Accuracy.HAND].value
JOB: dict[str, Any] = {"speed_rpm": 1000, "torque_nm": 1.2, "kinds": ["belt"]}


def drive(idler: Side, motor_at: tuple[float, float] = (-110, 40)) -> RollerDrive:
    return plan_drive(**JOB, motor_at=motor_at, idler=idler)


@pytest.mark.parametrize("motor_at", [(-110, 40), (0, 130)])
@pytest.mark.parametrize("idler", [1, -1])
def test_a_drive_with_an_idler_has_no_errors_and_its_belt_surely_fits(motor_at, idler) -> None:
    a, _ = powered(drive(idler, motor_at))
    assert errors(a) == []
    assert run_checks(Context(a), only=["power.loop-fit"]).findings() == []


def test_the_same_drive_without_an_idler_gets_a_warning() -> None:
    a, _ = powered(drive(0))
    [found] = run_checks(Context(a), only=["power.loop-fit"]).findings()
    assert found.severity is Severity.WARNING
    assert "nothing drawn tightens it" in found.message


def test_it_takes_up_as_much_as_its_note_says() -> None:
    """Both ends of its travel, with the length of the belt worked out again for each."""
    a, _ = powered(drive(1))
    (note,) = [n for n in a.notes if "its idler takes up the rest" in n]
    near, far = map(float, re.findall(r"([\d.]+) mm too", note))
    assert min(near, far) > 2 * HAND  # two holes that were both marked by hand
    belt = a.nodes["drive_belt"].item
    assert isinstance(belt, Belt)
    first, idler, last = belt.wheels
    apart = math.dist((first.x, first.y), (last.x, last.y))
    along = (last.x - first.x) / apart, (last.y - first.y) / apart
    from_middle = idler.x - (first.x + last.x) / 2, idler.y - (first.y + last.y) / 2
    assert abs(from_middle[0] * along[0] + from_middle[1] * along[1]) < 1e-6

    def length(pressed: float, moved: float) -> float:
        x, y = idler.x - pressed * along[1], idler.y + pressed * along[0]
        away = Wheel(last.x + moved * along[0], last.y + moved * along[1], last.radius)
        return wrap_loop([first, Wheel(x, y, idler.radius, outside=True), away], belt.nominal_length).length

    inwards = 1 if length(1, 0) > length(0, 0) else -1
    reach = inwards * (TRAVEL - HAND)
    assert length(0, 0) == pytest.approx(belt.nominal_length, abs=0.01)
    # The belt itself also allows a little: twice its limits of distance, because it goes there and back.
    assert length(reach, -near) == pytest.approx(belt.nominal_length - 2 * BELT_SLACK, abs=0.12)
    assert length(-reach, far) == pytest.approx(belt.nominal_length + 2 * BELT_TIGHT, abs=0.12)


@pytest.mark.parametrize("idler", [1, -1])
def test_it_sits_on_the_side_that_was_asked_for(idler: Side) -> None:
    """The drive is on the far side of the plates, so its belt is seen from +Z."""
    a, _ = powered(drive(idler))
    first, last, tube = (a.locate(a.nodes[f"drive_{n}"]) for n in ("driver", "driven", "belt_idler_tube"))
    (x0, y0, _), (x1, y1, _), (x, y, _) = (f.origin for f in (first, last, tube))
    assert ((x1 - x0) * (y - y0) - (y1 - y0) * (x - x0)) * idler > 0  # above 0: to the left of that way


def path_over(first: float, last: float, away: float, idler: tuple[float, float], radius: float) -> float:
    """The length of a belt round two pulleys, with an idler pressing on its upper run. Only for this test.

    The first pulley is at (0, 0) and the last at (``away``, 0). It is worked out from the right-angled
    triangles between the middles, and shares nothing with ``wrap_in_order``.
    """

    def to_the_idler(r: float, x: float, y: float) -> tuple[float, float]:
        """The straight run from a pulley to the idler, and how steeply it goes up."""
        far = math.hypot(x, y)
        return math.sqrt(far**2 - (r + radius) ** 2), math.atan2(y, x) - math.asin((r + radius) / far)

    x, y = idler
    left, up = to_the_idler(first, x, y)
    right, down = to_the_idler(last, away - x, y)
    assert up + down < 0, "the idler does not touch the belt"
    lean = math.asin((first - last) / away)
    return (
        math.sqrt(away**2 - (first - last) ** 2) + left + right
        + first * (math.pi - up + lean) + last * (math.pi - down - lean) - radius * (up + down)
    )  # fmt: skip


def root(function: Callable[[float], float], low: float, high: float) -> float:
    """Where ``function`` is 0."""
    return float(brentq(function, low, high))  # type: ignore[arg-type]


def without(first: float, last: float, away: float) -> float:
    """The same without the idler."""
    lean = math.asin((first - last) / away)
    straight = 2 * math.sqrt(away**2 - (first - last) ** 2)
    return straight + first * (math.pi + 2 * lean) + last * (math.pi - 2 * lean)


def option_of(wide: int) -> DriveOption:
    """Two equal pulleys for a belt of 9 mm, or 24 and 36 teeth for one of 15 mm."""
    if wide == 9:
        return plan_link(spacing=125, torque_nm=0.5, speed_rpm=600, kinds=["belt"], idler=1).option
    return plan_belt(speed_rpm=3500, ratio=1.5, motors=["rev.neo-vortex"], motor_at=(150, -6)).link


@pytest.mark.parametrize("side", [1, -1])
@pytest.mark.parametrize("wide", [9, 15])
def test_at_every_distance_it_presses_on_the_side_that_was_asked_for_or_there_is_an_error(
    wide: int, side: Side
) -> None:
    option = option_of(wide)
    first, last = option.driver.pitch_diameter / 2, option.driven.pitch_diameter / 2
    assert option.loop is not None
    held, refused = 0, 0
    for away in [*range(math.ceil(first + last) + 6, 300, 7), 149.7, 151.7]:
        a = Assembly("two pulleys")
        plate = a.add(Plate(thickness=6, size=(700, 300)), "plate", at=Frame.identity())
        x = -away / 2
        pulleys = [
            a.add(w.part(), name, at=Frame.at(x + d, 0, 14))
            for w, name, d in ((option.driver, "first", 0), (option.driven, "last", away))
        ]
        tightened = Tightened.of(option, plate=plate, side=side)
        try:
            node, error = tightened.connect(a, *pulleys, name="belt"), ""
        except ValueError as refusal:
            node, error = pulleys[0], str(refusal)
        if error:
            refused += 1
            assert "no idler can tighten belt: at " in error
            [works] = map(float, re.findall(r"Put the shafts (\d+) mm apart: there it can", error))
            assert idler_distance(option.loop.component_id, first, last, works) == works
            continue
        held += 1
        belt = node.item
        assert isinstance(belt, Belt)
        assert belt.band_width == wide
        x, y, _ = a.locate(a.nodes["belt_idler_tube"]).origin
        assert x == pytest.approx(0, abs=0.01)  # half-way
        [note] = [n for n in a.notes if "its idler takes up the rest" in n]
        near, far = map(float, re.findall(r"up to ([\d.]+) mm too .*? or ([\d.]+) mm too", note)[0])
        assert min(near, far) >= off_in_a_guide() - 0.05
        # Seen from +Z the first pulley is on the left, so side 1 is above. There the belt fits exactly.
        radius, depth = inch(0.5) + belt.back, side * y
        exact = path_over(first, last, away, (away / 2, depth), radius)
        assert exact == pytest.approx(belt.nominal_length, abs=0.02)
        # What the note says: the idler pressed in as far as it goes and the shafts too close, for a belt that
        # may be a little loose. And with the shafts too far apart, the idler pulled back or taken off.
        reach = TRAVEL - HAND
        loose = path_over(first, last, away - near, (away / 2, depth - reach), radius)
        tight = without(first, last, away + far)
        if depth + reach < (first + last) / 2 + radius:
            tight = min(tight, path_over(first, last, away + far, (away / 2, depth + reach), radius))
        assert loose >= belt.nominal_length - 2 * BELT_SLACK - 0.15
        assert tight <= belt.nominal_length + 2 * BELT_TIGHT + 0.15
    assert held > 12, (held, refused)
    assert refused, (held, refused)


def test_what_a_belt_takes_up_is_its_own_slack_and_what_the_idler_adds() -> None:
    """Worked out again with :func:`path_over`, for 24 and 36 teeth of 5 mm, 150.7 mm apart."""
    first, last, away = 24 * 5 / (2 * math.pi), 36 * 5 / (2 * math.pi), 150.7
    belt = Belt(component_id="wcp.htd-5m-belt-15mm", teeth=95)
    radius, long = inch(0.5) + belt.back, belt.nominal_length
    high = root(lambda y: path_over(first, last, away, (away / 2, y), radius) - long, -10, 30)
    wheels = [Wheel(0, 0, first), Wheel(away / 2, high, radius, outside=True), Wheel(away, 0, last)]
    ends = (away / 2, high - 2.0), (away / 2, high + 2.0)
    for slack, tight in ((0.0, 0.0), (BELT_SLACK, BELT_TIGHT), (1.5, 0.4)):
        got = take_up(wheels, 1, long, *ends, slack=slack, tight=tight, order=(2, 1, 0))

        def off(moved: float, y: float, more: float) -> float:
            return path_over(first, last, away + moved, (away / 2, y), radius) - long - more

        closer = -root(partial(off, y=high - 2.0, more=-2 * slack), -8, 0)
        apart = root(partial(off, y=high + 2.0, more=2 * tight), 0, 8)
        assert got == pytest.approx((closer, apart), abs=0.01)


@pytest.mark.parametrize("loose", [0.05, 0.2, 0.35, 0.5, 2.0])
@pytest.mark.parametrize("teeth", [(24, 24), (24, 36), (48, 48)])
def test_an_idler_never_makes_what_a_belt_allows_smaller(teeth: tuple[int, int], loose: float) -> None:
    """The shafts are drawn ``loose`` mm closer than the belt alone needs, and an idler takes that up.

    At 2 mm the belt alone hangs loose. Between where it is tight over the idler that is pulled back, and
    where it is no longer loose without one, there are distances at which nothing helps. They do not count.
    """
    first, last = (t * 5 / (2 * math.pi) for t in teeth)
    long, radius, order = 500.0, inch(0.5) + 1.7, (2, 1, 0)
    away = root(lambda d: without(first, last, d) - long, first + last + 1, 250) - loose
    wheels = [Wheel(0, 0, first), Wheel(away / 2, 10, radius, outside=True), Wheel(away, 0, last)]
    high = 10 + fit_loop(wheels, long, 1, (0, 1), order=order)
    wheels[1] = replace(wheels[1], y=high)
    ends = (away / 2, high - 3), (away / 2, high + 3)
    near, far = take_up(wheels, 1, long, *ends, slack=BELT_SLACK, tight=BELT_TIGHT, order=order)
    assert near > BELT_SLACK - loose + 0.05  # the idler adds to it
    if loose < BELT_SLACK:
        assert far >= loose + BELT_TIGHT - 1e-6
    else:
        assert 0 < far < loose - BELT_SLACK


def test_its_pads_cover_the_wide_hole_wherever_the_screw_is() -> None:
    assert PAD[0] / 2 > TRAVEL + HOLE / 2


@pytest.mark.parametrize("design", ["demo_roller", "demo_shooter"])  # a 9 mm belt, and one of 15 mm
def test_its_tube_is_as_wide_as_the_belt_and_free_between_the_flanges_of_its_bearings(design: str) -> None:
    a = load_design(design).assembly
    [end] = [e for run in power_model(Context(a)).loops for e in run.ends if e.path.endswith("_idler_tube")]
    [belt] = [n.item for n in a.nodes.values() if isinstance(n.item, Belt)]
    tube = end.part
    assert isinstance(tube, IdlerTube)
    flanges = []
    for name in ("near", "far"):
        node = a.nodes[end.path.replace("_tube", f"_{name}_bearing")]
        assert isinstance(node.item, Bearing)
        flanges.append(a.locate(node).point(node.item.interface("mount").frame.origin))
    assert math.dist(*flanges) == pytest.approx(tube.room, abs=0.02)
    team = load_profile()
    said = dict(plan_work(tube, [], team).checks)["Overall length"]
    drawn, longest, shortest = (float(v) for v in re.findall(r"\(([\d.]+) mm\)", said))
    assert "Never more than" in said
    assert shortest < drawn < longest == pytest.approx(tube.room, abs=0.006)
    assert shortest == pytest.approx(drawn - team.accuracy[Accuracy.SAW].value, abs=0.011)
    assert shortest >= belt.band_width
    assert any(f"({tube.room:.2f} mm) apart. A longer one jams there" in n for n in tube.shop_notes())
    assert run_checks(Context(a), only=["power.belt-match"]).findings() == []


def test_how_far_it_reaches_is_what_the_check_and_the_card_read() -> None:
    a, _ = powered(drive(1))
    model = power_model(Context(a))
    (run,) = model.loops
    give = model.give(run)
    (note,) = [n for n in a.notes if "its idler takes up the rest" in n]
    assert [give.closer, give.apart] == pytest.approx(
        [float(v) for v in re.findall(r"([\d.]+) mm too", note)], abs=0.06
    )
    assert give.by == "drive_belt_idler_tube"


def hits(robot: Assembly) -> tuple[int, list[str]]:
    """How many idlers there are, and what each hits when its screw goes to both ends of its hole.

    No check moves an idler. Pads and screws have to pass everything that stands beside the belt.
    """
    idlers, out = 0, []
    for run in power_model(Context(robot)).loops:
        [end] = [e for e in run.ends if e.path.endswith("_idler_tube")] or [None]
        if end is None:
            continue
        idlers += 1
        assert run.route is not None
        x, y = pushes(run.route, run.ends.index(end))
        way, name = run.placed.frame.direction((x, y, 0)), end.path.removesuffix("tube")
        for far in (-TRAVEL, 0, TRAVEL):
            there = Frame.at(*(far * v for v in way))
            parts = [
                replace(p, frame=there @ p.frame) if p.path.startswith(name) else p
                for p in robot.parts()
                if p.path != run.path
            ]
            scene = Scene()
            pairs = [
                (i, j)
                for i, j in near_pairs(scene.boxes(parts))
                if parts[i].path.startswith(name) != parts[j].path.startswith(name)
            ]
            out += [f"{o.a} and {o.b} at {far:.1f}" for o in find_overlaps(parts, scene=scene, pairs=pairs)]
    return idlers, out


@pytest.mark.parametrize("design", ["demo_roller", "demo_shooter", "demo_indexer", "demo_intake"])
def test_the_idlers_of_the_demonstrations_can_go_as_far_as_they_reach(design: str) -> None:
    idlers, found = hits(load_design(design).assembly)
    assert idlers
    assert found == []


@pytest.mark.parametrize("ratio", [1.0, 1.5])
@pytest.mark.parametrize(("angle", "idler"), [(180, 1), (215, -1), (300, 1)])
def test_no_advice_puts_an_idler_so_near_to_a_gearbox_that_it_hits_it(angle, idler, ratio) -> None:
    """Its pads and its screw are as wide as the gearbox is near, and nothing but a picture shows that."""

    def ask(away: float, side: Side) -> RollerDrive:
        way = math.radians(angle)
        at = away * math.cos(way), away * math.sin(way)
        return plan_drive(**{**JOB, "speed_rpm": 600}, motor_at=at, idler=side, ratio=ratio)

    with pytest.raises(LookupError, match="can have an idler that reaches far enough") as refused:
        ask(45, idler)
    says = run_checks(Context(powered(ask(80, 0))[0]), only=["power.loop-fit"]).findings()[0].fix
    for words in (str(refused.value), says):
        [works] = map(float, re.findall(r"(?:shafts|about) ([\d.]+) mm (?:\([\d.]+ in\) )?apart", words))
        robot, _ = powered(ask(works, idler))
        assert hits(robot) == (1, [])
        assert run_checks(Context(robot), only=["power.loop-fit"]).findings() == []


def test_a_belt_that_is_also_too_weak_says_so_at_once() -> None:
    """Further apart there is room for larger pulleys, which may or may not be enough."""
    with pytest.raises(LookupError, match=r"another problem too, .*: the load is [\d.]+ times"):
        plan_link(spacing=60, torque_nm=5, speed_rpm=600, kinds=["belt"], idler=1)
    with pytest.raises(LookupError, match="can have an idler") as refused:
        plan_link(spacing=60, torque_nm=1, speed_rpm=600, kinds=["belt"], idler=1)
    assert "another problem" not in str(refused.value)


def test_a_belt_with_no_longer_one_is_not_chosen() -> None:
    """195 teeth is the longest that is on sale, and an idler needs the next longer belt."""
    far = (-400, 0)
    assert drive(0, far).link.loop_teeth == 195
    with pytest.raises(LookupError, match="can have an idler that reaches far enough") as refused:
        drive(1, far)
    [works] = map(float, re.findall(r"Put the shafts (\d+) mm apart", str(refused.value)))
    assert drive(1, (-works, 0)).idler == 1
    short = drive(1).link
    assert with_room([short, drive(0, far).link], (-110, 40)) == [short]
    chain = plan_drive(**{**JOB, "kinds": ["chain"]}, motor_at=(-110, 40), idler=1).link
    assert with_room([chain], (-110, 40)) == [chain]


def test_the_motor_moves_away_when_the_belt_would_rub_on_itself() -> None:
    """24 and 36 teeth of 5 mm, 149.7 mm apart: the next belt is 25 mm longer, and an idler that takes that up
    leaves only 4.9 mm between the two runs. Their teeth need 4.8 mm, so it cannot go in any further."""
    job: dict[str, Any] = {"speed_rpm": 3500, "ratio": 1.5, "motors": ["rev.neo-vortex"]}
    plain, held = (plan_belt(**job, motor_at=(150, -6), idler=i) for i in (0, 1))
    assert plain.link.loop_teeth == held.link.loop_teeth == 90
    near, far = (math.hypot(*d.motor_at) for d in (plain, held))
    assert near == pytest.approx(plain.link.center_distance)
    assert far == pytest.approx(held.link.center_distance)
    assert 1 <= far - near <= 4
    assert held.motor_at[1] / held.motor_at[0] == pytest.approx(plain.motor_at[1] / plain.motor_at[0])

    belt, inside = Belt(component_id="wcp.htd-5m-belt-15mm", teeth=95), 24 * 5 / (2 * math.pi)
    a, b = Wheel(0, 0, inside), Wheel(near, 0, 1.5 * inside)
    idler = Wheel(near / 2, 10, inch(0.5) + belt.back, outside=True)
    drawn = replace(idler, y=10 + fit_loop([a, idler, b], 475, 1, (0, 1)))
    [gap] = [p.gap for p in wrap_loop([a, drawn, b], 475).passes if p.covered]
    assert 2 * belt.tooth_tip < gap < 2 * belt.tooth_tip + 0.2


def test_what_cannot_be_built_is_refused() -> None:
    a = Assembly("refused")
    plate = a.add(Plate(thickness=6, size=(200, 200)), "plate", at=Frame.identity())
    tube = a.add(RectTube(length=200, width=inch(1), height=inch(2)), "tube", at=Frame.at(z=100))
    belt = drive(0).link
    with pytest.raises(ValueError, match="on side 1 or -1"):
        Tightened.of(belt, plate=plate, side=0)
    chain = plan_drive(**{**JOB, "kinds": ["chain"]}, motor_at=(-110, 40)).link
    with pytest.raises(ValueError, match="A chain takes a cam"):
        Tightened.of(chain, plate=plate, side=1)
    with pytest.raises(TypeError, match="must be a Plate"):
        belt_idler(a, tube["top"], middle=30, belt=9)
    with pytest.raises(ValueError, match="runs too near to plate"):
        belt_idler(a, plate["top"], middle=8, belt=9)
