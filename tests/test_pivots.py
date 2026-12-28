"""The pivot: where things end up, that the stops stop it, and that its mistakes are refused."""

import math

import pytest

from frccad.checks.findings import Severity
from frccad.checks.suite import validate
from frccad.core.assembly import Assembly, Joint, Node
from frccad.core.frames import Frame
from frccad.core.geometry import mesh
from frccad.generators.pivots import (
    SIDE_GAP,
    SPROCKET_GAP,
    Pivot,
    PivotDrive,
    pivot,
    plan_pivot_drive,
    stop_block,
    uprights_apart,
)
from frccad.generators.structure import brace
from frccad.parts.sprockets import Sprocket
from frccad.parts.stock import Plate
from frccad.units import inch

THICK = inch(0.25)
WIDE = 300.0  # over the arm's plates


def plate(name: str, size: tuple[float, float]) -> Plate:
    return Plate(thickness=THICK, size=size, name=name, material="polycarbonate")


def an_arm() -> Assembly:
    arm = Assembly("arm")
    lie = Frame.looking((0, 0, 0), "+Y", "+X")
    right = arm.add(plate("arm right", (300, 80)), "right", at=lie.shifted(x=100, z=-WIDE / 2))
    left = arm.add(plate("arm left", (300, 80)), "left", at=lie.shifted(x=100, z=WIDE / 2 - THICK))
    brace(arm, right["top"].shifted(x=120), left["bottom"], name="tie")
    arm.expose("pivot_right", right["bottom"].shifted(x=-100))
    arm.expose("pivot_left", left["top"].shifted(x=-100))
    return arm


def a_stand(apart: float) -> tuple[Assembly, Node, Node, Node]:
    robot = Assembly("pivot test")
    near = -WIDE / 2 - 6
    right = robot.add(
        plate("upright right", (400, 300)), "right", at=Frame.looking((0, near - THICK, 400), "+Y", "+X")
    )
    left = robot.add(
        plate("upright left", (400, 300)), "left", at=Frame.looking((0, near + apart, 400), "+Y", "+X")
    )
    return robot, robot.add(an_arm(), "arm"), right, left


def hung(joint: Joint | None = None) -> tuple[Assembly, Pivot, Node]:
    robot, arm, right, left = a_stand(uprights_apart(WIDE))
    turning = pivot(
        robot, arm, start=right["top"].shifted(x=60), end=left["bottom"], arm_start="pivot_right",
        arm_end="pivot_left", joint=joint or Joint("deploy", "revolute", 0, 90),
    )  # fmt: skip
    return robot, turning, left


@pytest.fixture(scope="module")
def drive() -> PivotDrive:
    return plan_pivot_drive(mass_kg=3, reach=200, travel_deg=90, seconds=0.6, motor_at=(-130, 40))


def where(robot: Assembly, path: str, **pose: float) -> tuple[float, float, float]:
    return next(p.frame.origin for p in robot.parts(pose) if p.path == path)


def test_a_positive_angle_swings_a_forward_arm_down() -> None:
    robot, turning, _ = hung()
    axle = robot.locate(turning.axle)
    assert (axle.origin[0], axle.origin[2]) == pytest.approx((60, 400))
    assert axle.z_axis == pytest.approx((0, 1, 0), abs=1e-9)
    x, _, z = where(robot, "arm/tie", deploy=0)
    assert (x - 60, z - 400) == pytest.approx((220, 0), abs=1e-6)
    x, _, z = where(robot, "arm/tie", deploy=90)
    assert (x - 60, z - 400) == pytest.approx((0, -220), abs=1e-6)
    x, _, z = where(robot, "arm/tie", deploy=30)
    assert (x - 60, z - 400) == pytest.approx(
        (220 * math.cos(math.radians(30)), -220 * math.sin(math.radians(30))), abs=1e-6
    )


def test_the_axle_is_fixed_and_the_sprocket_swings_with_the_arm(drive: PivotDrive) -> None:
    robot, turning, left = hung()
    drive.install(robot, turning, left["top"])
    moves = {p.path: bool(p.moves_with) for p in robot.parts()}
    assert moves["arm/arm_drive_sprocket"]
    assert moves["arm/right"]
    assert not any(moves[p] for p in ("pivot_axle", "arm_drive_chain", "arm_drive_driver"))
    sprocket = turning.arm.item.nodes["arm_drive_sprocket"].item  # type: ignore[union-attr]
    assert isinstance(sprocket, Sprocket)
    assert "mount" in sprocket.interfaces()
    assert drive.link.ratio == pytest.approx(4, rel=0.06)


def test_a_driven_arm_with_stops_has_no_errors(drive: PivotDrive) -> None:
    robot, turning, left = hung()
    drive.install(robot, turning, left["top"])
    stop_block(robot, turning, angle=91, edge=(85, 40), facing=90, name="down_stop")
    stop_block(robot, turning, angle=-1, edge=(85, -40), facing=-90, name="up_stop")
    report = validate(robot)
    assert [str(f) for f in report.findings(Severity.ERROR)] == []
    stopped = next(f for f in report.findings() if f.check == "motion.hard-stops")
    assert "meets up_stop at -1 " in stopped.message
    assert "meets down_stop at 91 " in stopped.message


def test_the_gearbox_can_stand_inside_the_upright(drive: PivotDrive) -> None:
    """Then nothing but nuts sticks out, and the upright itself holds the far end of the gearbox's shaft."""
    robot, turning, left = hung()
    drive.install(robot, turning, left["bottom"])
    stop_block(robot, turning, angle=91, edge=(85, 40), facing=90, name="down_stop")
    stop_block(robot, turning, angle=-1, edge=(85, -40), facing=-90, name="up_stop")
    assert [str(f) for f in validate(robot).findings(Severity.ERROR)] == []
    outside = robot.locate(left).origin[1] + THICK
    ends = {p.path: p.frame.points(mesh(p.part).vertices)[:, 1].max() for p in robot.parts()}
    assert max(ends.values()) < outside + 12
    assert max(y for name, y in ends.items() if "gearbox/motor" in name) < outside - 40
    assert "arm_drive_outer_plate" not in robot.nodes
    assert any(h.reason == "arm_drive shaft bearing" for h in left.item.holes)  # type: ignore[union-attr]


def test_an_arm_without_stops_is_reported(drive: PivotDrive) -> None:
    robot, turning, left = hung()
    drive.install(robot, turning, left["top"])
    report = validate(robot, only=["motion.hard-stops"])
    assert len(report.findings(Severity.ERROR)) == 2


def test_a_badly_placed_stop_is_reported(drive: PivotDrive) -> None:
    """Too near the axis, so the arm's tail runs into it."""
    robot, turning, left = hung()
    drive.install(robot, turning, left["top"])
    stop_block(robot, turning, angle=91, edge=(60, 40), facing=90)
    report = validate(robot, only=["geometry.interference"])
    assert any({"arm/right", "stop"} <= set(f.parts) for f in report.findings(Severity.ERROR))


def test_uprights_too_close_for_the_chain_are_refused() -> None:
    robot, arm, right, left = a_stand(uprights_apart(WIDE) - 5)
    with pytest.raises(ValueError, match="to leave room for the chain"):
        pivot(
            robot, arm, start=right["top"], end=left["bottom"], arm_start="pivot_right", arm_end="pivot_left",
            joint=Joint("deploy", "revolute", 0, 90),
        )  # fmt: skip


def an_arm_with_a_screw_head_outside() -> tuple[Assembly, Node, Node, Node]:
    """The heads of the tie's screws stand out of the arm, near the axis, where they pass the upright."""
    robot, arm, right, left = a_stand(uprights_apart(WIDE, 9))
    assert isinstance(arm.item, Assembly)
    inner = arm.item.nodes
    brace(arm.item, inner["right"]["top"].shifted(x=-30), inner["left"]["bottom"], name="near_tie")
    return robot, arm, right, left


@pytest.mark.parametrize(("gap", "hits"), [(SIDE_GAP, True), (9.0, False)])
def test_a_screw_head_on_the_arm_needs_more_room_than_the_usual_gap(gap: float, hits: bool) -> None:
    robot, arm, right, left = an_arm_with_a_screw_head_outside()
    turning = pivot(
        robot, arm, start=right["top"], end=left["bottom"], arm_start="pivot_right", arm_end="pivot_left",
        joint=Joint("deploy", "revolute", 0, 90), start_gap=gap,
    )  # fmt: skip
    assert turning.arm_from == gap
    found = validate(robot, only=["geometry.interference", "motion.travel"]).findings(Severity.ERROR)
    assert any("right and arm/near_tie" in f.message for f in found) is hits
    assert bool(found) is hits


def test_too_little_room_for_a_wider_gap_is_refused() -> None:
    robot, arm, right, left = a_stand(uprights_apart(WIDE))
    with pytest.raises(ValueError, match=r"at least 327\.\d mm apart to leave room"):
        pivot(
            robot, arm, start=right["top"], end=left["bottom"], arm_start="pivot_right", arm_end="pivot_left",
            joint=Joint("deploy", "revolute", 0, 90), start_gap=9,
        )  # fmt: skip


def test_a_stop_can_stand_on_the_end_upright() -> None:
    robot, turning, left = hung()
    stop_block(robot, turning, angle=91, edge=(85, 40), facing=90, on=left["bottom"], name="down_stop")
    stop_block(robot, turning, angle=-1, edge=(85, -40), facing=-90, on=left["bottom"], name="up_stop")
    report = validate(robot, only=["motion.hard-stops", "geometry.interference", "structure.contact"])
    assert [str(f) for f in report.findings(Severity.ERROR)] == []
    stopped = next(f for f in report.findings() if f.check == "motion.hard-stops")
    assert "meets up_stop at -1 " in stopped.message
    assert "arm/left" in stopped.message
    block = next(p for p in robot.parts() if p.path == "down_stop")
    ends = block.frame.points(mesh(block.part).vertices)[:, 1]
    inside = robot.locate(left).origin[1]
    assert (ends.min(), ends.max()) == pytest.approx((WIDE / 2 - THICK, inside), abs=1e-3)


def test_wrong_arm_faces_are_refused() -> None:
    robot, arm, right, left = a_stand(uprights_apart(WIDE))
    assert isinstance(arm.item, Assembly)
    inner = arm.item
    inner.expose("inside_right", inner.nodes["right"]["top"].shifted(x=-100))
    inner.expose("inside_left", inner.nodes["left"]["bottom"].shifted(x=-100))
    inner.expose("off_axis", inner.nodes["left"]["top"].shifted(x=-90))
    joint = Joint("deploy", "revolute", 0, 90)
    ends = {"start": right["top"], "end": left["bottom"], "joint": joint}
    with pytest.raises(ValueError, match="face each other"):
        pivot(robot, arm, arm_start="inside_right", arm_end="inside_left", **ends)  # type: ignore[arg-type]
    with pytest.raises(ValueError, match=r"not on one axis: 10\.00 mm"):
        pivot(robot, arm, arm_start="pivot_right", arm_end="off_axis", **ends)  # type: ignore[arg-type]
    with pytest.raises(KeyError, match="does not expose 'nope'"):
        pivot(robot, arm, arm_start="nope", arm_end="pivot_left", **ends)  # type: ignore[arg-type]


def test_the_drive_is_strong_enough_for_the_arm(drive: PivotDrive) -> None:
    """Worked by hand: 3 kg at 200 mm needs 5.88 N-m to hold level, before it speeds up."""
    turns = drive.gearbox.gearbox.ratio * drive.link.ratio
    assert drive.peak_torque_nm * drive.link.ratio > 5.88
    assert drive.driven_rpm(5.88) >= 90 / 6 / 0.6  # the average speed, in rpm
    assert turns > 10


def test_plate_sprockets_have_the_six_holes_that_rev_drew() -> None:
    """REV-21-1972's STEP file has 5 mm holes at (25.4, 0) and (12.7, 22.0)."""
    pattern = Sprocket(component_id="rev.25-sprocket", part_number="REV-21-1972").interface("mount").spec
    points = pattern.points  # type: ignore[union-attr]
    assert len(points) == 6
    assert min(math.dist(p, (25.4, 0)) for p in points) < 0.01
    assert min(math.dist(p, (12.7, 21.997)) for p in points) < 0.01
    assert SPROCKET_GAP > 5  # a screw head on the arm plate must not reach the chain
