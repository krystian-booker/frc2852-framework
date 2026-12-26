"""The idler of a belt: it fits, it presses on the right run, and it takes up what its note says."""

from __future__ import annotations

import math
import re
from dataclasses import replace
from typing import Any

import pytest
from test_rollers import errors, powered

from frccad.calc.transmission import Wheel, fit_loop, pushes, wrap_loop
from frccad.checks.context import Context
from frccad.checks.findings import Severity, run_checks
from frccad.checks.interference import Scene, find_overlaps, near_pairs
from frccad.checks.power import power_model
from frccad.core.assembly import Assembly
from frccad.core.frames import Frame
from frccad.design import load_design
from frccad.generators.idlers import HOLE, LENGTH, PAD, TRAVEL, Side, Tightened, belt_idler, with_room
from frccad.generators.rollers import RollerDrive, plan_drive
from frccad.generators.shooter import plan_belt
from frccad.parts.bearings import Bearing
from frccad.parts.belts import Belt
from frccad.parts.stock import Plate, RectTube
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
    assert length(reach, -near) == pytest.approx(belt.nominal_length, abs=0.12)
    assert length(-reach, far) == pytest.approx(belt.nominal_length, abs=0.12)


@pytest.mark.parametrize("idler", [1, -1])
def test_it_sits_on_the_side_that_was_asked_for(idler: Side) -> None:
    """The drive is on the far side of the plates, so its belt is seen from +Z."""
    a, _ = powered(drive(idler))
    first, last, tube = (a.locate(a.nodes[f"drive_{n}"]) for n in ("driver", "driven", "belt_idler_tube"))
    (x0, y0, _), (x1, y1, _), (x, y, _) = (f.origin for f in (first, last, tube))
    assert ((x1 - x0) * (y - y0) - (y1 - y0) * (x - x0)) * idler > 0  # above 0: to the left of that way


def test_its_pads_cover_the_wide_hole_wherever_the_screw_is() -> None:
    assert PAD[0] / 2 > TRAVEL + HOLE / 2


def test_its_tube_is_free_between_the_flanges_of_its_bearings() -> None:
    a, _ = powered(drive(1))
    flanges = []
    for name in ("near", "far"):
        node = a.nodes[f"drive_belt_idler_{name}_bearing"]
        assert isinstance(node.item, Bearing)
        flanges.append(a.locate(node).point(node.item.interface("mount").frame.origin)[2])
    assert abs(flanges[0] - flanges[1]) == pytest.approx(LENGTH + 0.1, abs=0.02)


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


@pytest.mark.parametrize("design", ["demo_roller", "demo_shooter", "demo_indexer", "demo_intake"])
def test_the_idlers_of_the_demonstrations_can_go_as_far_as_they_reach(design: str) -> None:
    """No check moves an idler. Pads and screws have to pass everything that stands beside the belt."""
    robot = load_design(design).assembly
    idlers = 0
    for run in power_model(Context(robot)).loops:
        [end] = [e for e in run.ends if e.path.endswith("_idler_tube")] or [None]
        if end is None:
            continue
        idlers += 1
        assert run.route is not None
        x, y = pushes(run.route, run.ends.index(end))
        way, name = run.placed.frame.direction((x, y, 0)), end.path.removesuffix("tube")
        for far in (-TRAVEL, TRAVEL):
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
            assert find_overlaps(parts, scene=scene, pairs=pairs) == []
    assert idlers


def test_a_belt_with_no_longer_one_is_not_chosen() -> None:
    """195 teeth is the longest that is on sale, and an idler needs the next longer belt."""
    far = (-400, 0)
    assert drive(0, far).link.loop_teeth == 195
    with pytest.raises(LookupError, match="a longer one that an idler can tighten"):
        drive(1, far)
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
        belt_idler(a, tube["top"], middle=30)
    with pytest.raises(ValueError, match="runs too near to plate"):
        belt_idler(a, plate["top"], middle=8)
