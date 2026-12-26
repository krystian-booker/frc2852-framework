"""The cam that sets how tight a chain is: it is on the loose run, and takes up what its note says."""

import math
import re

import pytest
from test_pivots import hung

from frccad.calc.transmission import CHAIN_SLACK, CHAIN_TIGHT, Wheel, wrap_loop
from frccad.checks.context import Context
from frccad.checks.findings import Severity
from frccad.checks.power import power_model
from frccad.checks.suite import validate
from frccad.core.assembly import Assembly, Node
from frccad.generators.pivots import NEARER, PivotDrive, plan_pivot_drive, stop_block
from frccad.parts.chain import Chain, ChainCam


@pytest.fixture(scope="module")
def drive() -> PivotDrive:
    return plan_pivot_drive(mass_kg=3, reach=200, travel_deg=90, seconds=0.6, motor_at=(-130, 40))


def driven(drive: PivotDrive, cam: int, face: str = "top") -> tuple[Assembly, Node]:
    robot, turning, left = hung()
    drive.install(robot, turning, left[face], cam=cam)  # type: ignore[arg-type]
    stop_block(robot, turning, angle=91, edge=(85, 40), facing=90, name="down_stop")
    stop_block(robot, turning, angle=-1, edge=(85, -40), facing=-90, name="up_stop")
    return robot, left


@pytest.mark.parametrize("face", ["top", "bottom"])  # the gearbox outside the upright, and inside
@pytest.mark.parametrize("cam", [1, -1])
def test_a_chain_with_a_cam_has_no_errors(drive: PivotDrive, cam: int, face: str) -> None:
    robot, _ = driven(drive, cam, face)
    assert [str(f) for f in validate(robot).findings(Severity.ERROR)] == []


def test_the_cam_presses_on_the_run_that_the_weight_leaves_loose(drive: PivotDrive) -> None:
    """The arm points forward and falls towards positive angles, with the gearbox behind it.

    The top of its sprocket then goes forward, away from the gearbox, and pulls on the upper run. The lower
    one is loose.
    """
    gearbox, axis = -130.0, 400.0
    for cam, below in ((1, True), (-1, False)):
        robot, _ = driven(drive, cam)
        x, _, z = robot.locate(robot.nodes["arm_drive_chain_cam"]).origin
        middle = axis - 40 * (x - 60) / gearbox  # height of the line between the two sprockets there
        assert (z < middle) is below


def test_the_gearbox_moves_closer_and_the_cam_makes_up_for_what_its_note_says(drive: PivotDrive) -> None:
    robot, _ = driven(drive, 1)
    a, disc, b = (w for w in robot.nodes["arm_drive_chain"].item.wheels)  # type: ignore[union-attr]
    apart = math.dist((a.x, a.y), (b.x, b.y))
    assert apart == pytest.approx(math.hypot(*drive.motor_at) - NEARER, abs=0.01)

    chain = robot.nodes["arm_drive_chain"].item
    assert isinstance(chain, Chain)
    (note,) = [n for n in robot.notes if "printed cam" in n]
    near, far = map(float, re.findall(r"([\d.]+) mm too", note))
    drawn, tight = (float(re.findall(words, note)[0]) for words in (r"([\d.]+) mm apart", r"at ([\d.]+) mm,"))
    assert drawn == pytest.approx(apart, abs=0.006)  # a mentor once compared the wrong one with the holes
    assert tight == pytest.approx(math.hypot(*drive.motor_at), abs=0.02)
    # Away from the line between the sprockets, square to the run that the cam presses on.
    flat = wrap_loop((a, b))
    runs = [(flat.contacts[i].leave, flat.contacts[j].enter) for i, j in ((0, 1), (1, 0))]
    (x0, y0), (x1, y1) = min(runs, key=lambda r: sum(math.dist((disc.x, disc.y), end) for end in r))
    long = math.dist((x0, y0), (x1, y1))
    square = (y0 - y1) / long, (x1 - x0) / long
    if (disc.x - x0) * square[0] + (disc.y - y0) * square[1] < 0:
        square = -square[0], -square[1]
    reach = ChainCam.OFF - 0.8  # the hole for its screw may be off by a mark made by hand
    # Pressed in, the chain may still hang as loose as it may without a cam. At the other end the cam is off:
    # this chain is longer than the way over a cam that is turned away from it.
    cam = Wheel(disc.x - reach * square[0], disc.y - reach * square[1], disc.radius, outside=True)
    for between, moved, allows in (([cam], -near, -2 * CHAIN_SLACK), ([], far, 2 * CHAIN_TIGHT)):
        share = moved / apart
        away = Wheel(a.x + share * (a.x - b.x), a.y + share * (a.y - b.y), a.radius, False, a.length_radius)
        length = wrap_loop((away, *between, b)).length
        assert length == pytest.approx(chain.nominal_length + allows, abs=0.12)


def test_the_check_and_the_card_read_how_far_the_cam_reaches(drive: PivotDrive) -> None:
    robot, _ = driven(drive, 1)
    model = power_model(Context(robot))
    (run,) = model.loops
    give = model.give(run)
    (note,) = [n for n in robot.notes if "printed cam" in n]
    near, far = map(float, re.findall(r"([\d.]+) mm too", note))
    assert give.by == "arm_drive_chain_cam"
    # The note lets the gearbox move, and the check lets the arm: that is nearly the same.
    assert near - 0.05 <= give.closer <= near + 0.3
    assert far - 0.05 <= give.apart <= far + 0.3


def test_the_screw_of_the_cam_is_off_its_centre_and_its_head_is_outside(drive: PivotDrive) -> None:
    robot, left = driven(drive, 1)
    cam = robot.nodes["arm_drive_chain_cam"]
    assert isinstance(cam.item, ChainCam)
    (hole,) = cam.item.holes
    assert math.hypot(hole.x, hole.y) == pytest.approx(ChainCam.OFF)
    head = next(n for n in robot.nodes.values() if n.name.startswith("left_") and "screw" in n.name)
    assert robot.locate(head).origin[1] > robot.locate(left).origin[1]


def test_a_chain_without_a_cam_says_that_nothing_adjusts_it(drive: PivotDrive) -> None:
    robot, _ = driven(drive, 0)
    assert "arm_drive_chain_cam" not in robot.nodes
    assert any("nothing adjusts this chain" in n and "cam=1 or cam=-1" in n for n in robot.notes)
