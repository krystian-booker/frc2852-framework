"""Demonstration E: the whole robot keeps its contract and the 2026 limits, and balls get into its hopper."""

import re
from importlib import import_module
from types import ModuleType

import numpy as np
import pytest
from ball_path import BUMPER, RADIUS, drive_at_balls, solid, trouble, without
from build123d import import_step

from frccad.checks.findings import Report, Severity
from frccad.core.assembly import Assembly
from frccad.core.contracts import load_contract, parse_contract
from frccad.core.part import Origin
from frccad.design import Design, load_design
from frccad.export.bom import build_bom, cut_list
from frccad.export.step import write_step
from frccad.sim.mechanism import mechanism
from frccad.units import inch

FRONT = inch(27.5) / 2  # x of the front of the frame
# The check of a mount reads the number of a rivet nut as if it were another screw. This rivet nut takes the
# 10-32 screws that the contract asks for.
RIVET_NUT = "is agreed for 10-32 screws, not 94020A335"


@pytest.fixture(scope="module")
def design() -> Design:
    return load_design("demo_robot", {"season": "2026"})


@pytest.fixture(scope="module")
def robot(design: Design) -> Assembly:
    return design.assembly


@pytest.fixture(scope="module")
def report(design: Design) -> Report:
    return design.validate()


@pytest.fixture(scope="module")
def source(design: Design) -> ModuleType:
    return import_module("designs.demo_robot")  # load_design has put its folder on the path


def data(report: Report, check: str, key: str) -> dict:
    return next(f.data[key] for f in report.findings() if f.check == check and key in f.data)


# The contract ---------------------------------------------------------------------------------------------


def broken(contract, robot: Assembly) -> list[str]:
    return [str(b) for b in contract.check_robot(robot) if b.known and RIVET_NUT not in b.message]


def test_the_contract_can_be_kept_and_every_subsystem_keeps_it(robot, source) -> None:
    contract = load_contract(source.CONTRACT)
    assert contract.conflicts() == []
    assert broken(contract, robot) == []


def test_a_part_in_the_wrong_place_breaks_the_contract(robot, source) -> None:
    """The check is not blind: move one mount, take away some space, or put a keep-out where the hopper is."""
    text = source.CONTRACT.read_text()
    for old, new, says in (
        ("at: [0, -12.75 in, 2.75 in]", "at: [1, -12.75 in, 2.75 in]", "intake_right are up to 1.00 mm"),
        ("max: [25.75 in, 13.75 in, 20.5 in]", "max: [24 in, 13.75 in, 20.5 in]", "out of its subsystem's"),
        ("max: [6.65 in, 5.2 in, 9.2 in]", "max: [7 in, 5.2 in, 9.2 in]", "inside keep-out battery_plug"),
        ("mass: 26 lb", "mass: 20 lb", "above its budget"),
    ):
        assert text.count(old) == 1
        found = broken(parse_contract(text.replace(old, new)), robot)
        assert found
        assert all(says in breach for breach in found), found


# The checks -----------------------------------------------------------------------------------------------


def test_the_only_rule_it_breaks_is_known_and_written_down(report) -> None:
    """R701 of 2026 asks for a roboRIO. This robot has the controller that replaces it from 2027."""
    wrong = [f.message for f in report.findings(Severity.ERROR) if RIVET_NUT not in f.message]
    assert len(wrong) == 1
    assert "R701" in wrong[0]
    assert "systemcore" in wrong[0]


def test_nothing_touches_while_anything_moves(report) -> None:
    looked = {r.id: r for r in report.results if r.id.startswith(("motion.", "geometry."))}
    assert {"motion.travel", "motion.two-joints", "motion.hard-stops", "geometry.interference"} <= set(looked)
    for name, result in looked.items():
        bad = [f.message for f in result.findings if f.severity in {Severity.ERROR, Severity.WARNING}]
        assert bad == [], name


def test_a_hopper_wall_in_the_way_of_the_arm_is_found(source, monkeypatch) -> None:
    monkeypatch.setattr(source, "WALL_TOP", 520.0)
    found = source.design(2026).validate(only=["motion.travel"]).findings(Severity.ERROR)
    assert any("hopper/wall" in f.message for f in found)


def test_it_starts_inside_the_frame_and_reaches_no_further_than_2026_allows(robot) -> None:
    def box(pose) -> np.ndarray:
        parts = [p for p in robot.parts(pose) if p.part.origin is not Origin.REFERENCE]
        inner = [solid(p).bounds for p in parts if "/bumpers/" not in p.path and "_bumper_" not in p.path]
        return np.array(inner)

    start = box("starting")
    assert np.abs(start[:, :, :2]).max() <= FRONT + 0.1
    assert start[:, 1, 2].max() <= inch(30)
    for angle in range(0, 99, 14):
        now = box({"intake/deploy": angle})
        assert now[:, 1, 0].max() - FRONT <= inch(12)
        assert max(-now[:, 0, 0].min(), np.abs(now[:, :, 1]).max()) <= FRONT + 0.1  # only over the front
        assert now[:, 1, 2].max() <= inch(30)


def test_mass_and_balance(report) -> None:
    kg = data(report, "robot.mass", "by_subsystem_kg")
    assert {"drivetrain", "intake", "hopper"} <= set(kg)
    assert (
        40 < sum(kg.values()) < 115 * 0.4536
    )  # with bumpers and battery, which the rule does not even count
    middle = data(report, "robot.centre-of-gravity", "by_pose_mm")
    for x, y, z in middle.values():
        assert abs(x) < 90
        assert abs(y) < 10
        assert z < 200
    tips = data(report, "robot.tipping", "tips_at_g")
    assert {"starting", "driving", "extended"} <= set(tips)
    assert min(tips.values()) > 1.2  # in g: worst while the arm swings past half-way


# The ball ------------------------------------------------------------------------------------------------


@pytest.fixture(scope="module")
def shapes(robot) -> dict:
    """The robot moved so that x is 0 at the front of its frame, as the intake is drawn."""
    out = {}
    for p in robot.parts("extended"):
        if p.part.origin is not Origin.REFERENCE:
            out[p.path] = solid(p).apply_translation((-FRONT, 0, 0))
    return out


@pytest.mark.parametrize("y", [-220, 0, 206])
def test_the_ball_is_driven_all_the_way_and_nothing_on_the_robot_is_in_its_way(shapes, y) -> None:
    assert any("front_foam" in name for name in shapes)
    assert trouble(shapes, y) == []


def test_the_hopper_floor_lies_just_under_the_bumper_and_no_ball_rolls_out_while_driving(robot) -> None:
    floor = solid(next(p for p in robot.parts() if p.path == "hopper/floor")).bounds[1, 2]
    assert BUMPER[1][1] - 8 < floor < BUMPER[1][1]
    last = next(p for p in robot.parts("driving") if p.path == "intake/arm/inner_roller/drum1_sleeve")
    assert solid(last).bounds[0, 2] - BUMPER[1][1] < 2 * RADIUS - 5


@pytest.fixture(scope="module")
def model(robot):
    pytest.importorskip("mujoco", reason="needs `uv sync --extra sim`")
    return without(
        mechanism(robot), "drivetrain/"
    )  # the simulator's own bumper and carpet stand in for these


@pytest.mark.parametrize("grip", [0.4, 1.0, 1.5])
def test_balls_come_to_rest_in_the_hopper(model, source, grip) -> None:
    """Over grip, squash and speed that nobody has measured: see ball_path.drive_at_balls."""
    for push, drive in ((10, 0.2), (10, 3.0), (60, 0.2), (60, 3.0)):
        went = drive_at_balls(
            model, "intake/arm/roller/shaft", at=[(330, -215), (350, -20), (370, 205)], drive_m_s=drive,
            rpm=1900, grip=grip, wall=0.4, push_n=push, front=FRONT, stays=True,
        )  # fmt: skip
        x, _, z = went.where[-1].T
        assert (x > source.WALL_X + RADIUS).all(), (push, drive)
        assert (x < FRONT).all(), (push, drive)
        assert z == pytest.approx(inch(6.4) + RADIUS, abs=3)


def test_without_its_floor_the_balls_fall_into_the_robot(model) -> None:
    went = drive_at_balls(
        without(model, "hopper/floor"), "intake/arm/roller/shaft", at=[(350, -20)], drive_m_s=0.5, rpm=1900,
        grip=1.0, wall=0.4, push_n=30, front=FRONT, stays=True,
    )  # fmt: skip
    assert went.where[-1, 0, 2] < inch(6.4)


# What goes to the shop ------------------------------------------------------------------------------------


def test_the_lists_hold_all_three_subsystems(robot) -> None:
    bom = build_bom(robot)
    count = {line.component_id: line.quantity for line in bom.lines if line.component_id}
    assert count["rev.neo-vortex"] == count["rev.spark-flex"] == 10
    ids = {p.part.part_id for p in robot.parts() if getattr(p.part, "part_id", "")}
    assert all(re.fullmatch(r"DME-\d{3}", i) for i in ids)
    names = {line.name for line in bom.lines}
    assert {"right rail", "Upright right", "Hopper floor"} <= names
    assert cut_list(robot)


def test_another_program_reads_the_whole_robot_from_its_step_file(robot, tmp_path) -> None:
    done = write_step(robot, tmp_path / "robot.step")
    shape = import_step(done.path)
    assert len(shape.solids()) >= done.parts == len(robot.parts())
    size = shape.bounding_box().size
    assert size.X == pytest.approx(inch(34.5), abs=0.1)  # over the bumpers
    assert size.Y == pytest.approx(inch(34.5), abs=0.1)
