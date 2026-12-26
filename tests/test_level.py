"""The level arm: the claw stays level, its chain runs along the arm, and its mistakes are refused."""

import math
import re
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

from frccad.checks.context import Context
from frccad.checks.findings import Severity
from frccad.checks.power import power_model
from frccad.checks.suite import validate
from frccad.core.assembly import Assembly, Joint, Node
from frccad.core.frames import Frame
from frccad.export.bom import build_bom
from frccad.generators.level import TEETH, ears_apart, keep_level, level_gap, level_length
from frccad.generators.pivots import Pivot, pivot, plan_pivot_drive, stop_block, uprights_apart
from frccad.generators.structure import brace
from frccad.parts.stock import Plate
from frccad.units import inch

THICK = inch(0.25)
WIDE = 200.0  # over the arm's plates
LONG = level_length(inch(20))
UP, DOWN = 60.0, 40.0  # degrees that the arm swings from level
LIE = Frame.looking((0, 0, 0), "+Y", "+X")  # plates that stand along the robot


def plate(name: str, size: tuple[float, float]) -> Plate:
    return Plate(thickness=THICK, size=size, name=name, material="polycarbonate")


def an_arm(long: float, wrist: float = 0.0) -> Assembly:
    arm = Assembly("arm")
    ends = []
    for side, y in (("right", 0.0), ("left", WIDE - THICK)):
        part = plate(f"Arm plate {side}", (long + 80, 76))
        ends.append(arm.add(part, f"{side}_plate", at=LIE.shifted(x=long / 2, z=y)))
    for i, x in enumerate((-long / 2 + 150, long / 2 - 90)):
        brace(arm, ends[0]["top"].shifted(x=x), ends[1]["bottom"], name=f"tie{i}")
    for side, end, face in (("right", ends[0], "bottom"), ("left", ends[1], "top")):
        arm.expose(f"pivot_{side}", end[face].shifted(x=-long / 2))
        turn = wrist if side == "right" else -wrist
        arm.expose(f"wrist_{side}", end[face].shifted(x=long / 2).turned(turn))
    return arm


def a_claw(apart: float) -> Assembly:
    claw = Assembly("claw")
    ends = []
    for side, y in (("right", -THICK), ("left", apart)):
        part = plate(f"Claw ear {side}", (200, 80))
        ends.append(claw.add(part, f"{side}_ear", at=LIE.shifted(x=60, z=y)))
    brace(claw, ends[0]["top"].shifted(x=70), ends[1]["bottom"], name="cross")
    claw.expose("ear_right", ends[0]["top"].shifted(x=-60))
    claw.expose("ear_left", ends[1]["bottom"].shifted(x=-60))
    return claw


def hung(
    long: float = LONG, gap: float = level_gap(), swing: Joint | None = None, wrist: float = 0.0
) -> tuple[Assembly, Pivot, Node]:
    robot = Assembly("level arm")
    apart = uprights_apart(WIDE, gap)
    right = robot.add(plate("Upright right", (300, 400)), "right", at=LIE.shifted(y=-400, z=-THICK))
    left = robot.add(plate("Upright left", (300, 400)), "left", at=LIE.shifted(y=-400, z=apart))
    arm = robot.add(an_arm(long, wrist), "arm")
    turning = pivot(
        robot, arm, start=right["top"], end=left["bottom"], arm_start="pivot_right",
        arm_end="pivot_left", joint=swing or Joint("swing", "revolute", -UP, DOWN), start_gap=gap,
    )  # fmt: skip
    return robot, turning, left


def leveled(
    reach: float = 120, apart: float = ears_apart(WIDE), kg: float = 3, teeth: int = TEETH, **settings
) -> tuple[Assembly, Pivot, Node]:
    robot, turning, left = hung(**settings)
    claw = robot.add(a_claw(apart), "claw")
    keep_level(
        robot, turning, claw, arm_faces=("wrist_right", "wrist_left"), ears=("ear_right", "ear_left"),
        mass_kg=kg, reach=reach, teeth=teeth,
    )  # fmt: skip
    return robot, turning, left


@pytest.fixture(scope="module")
def robot() -> Assembly:
    return leveled()[0]


def test_its_turnbuckles_make_up_for_holes_that_are_off(robot: Assembly) -> None:
    """Holes that are both marked by hand may put the two sprockets 1.6 mm from their distance."""
    model = power_model(Context(robot))
    assert model.loops
    for run in model.loops:
        give = model.give(run)
        assert "turnbuckle" in give.by.lower()
        assert give.least > 1.6


def at(robot: Assembly, path: str, swing: float) -> Frame:
    return next(p.frame for p in robot.parts({"swing": swing}) if p.path == path)


def errors(robot: Assembly, *checks: str) -> list[str]:
    return [str(f) for f in validate(robot, only=checks).findings(Severity.ERROR)]


# What it does ---------------------------------------------------------------------------------------------


@pytest.mark.parametrize("swing", [-UP, -25, 0, DOWN])
def test_the_claw_goes_where_the_arm_goes_and_stays_level(robot: Assembly, swing: float) -> None:
    ear = at(robot, "claw/right_ear", swing)
    assert ear.angle_to(at(robot, "claw/right_ear", 0)) == pytest.approx(0, abs=1e-6)
    x, _, z = at(robot, "claw/level_axle", swing).origin
    turned = math.radians(swing)
    assert (x, z) == pytest.approx((LONG * math.cos(turned), 400 - LONG * math.sin(turned)), abs=1e-6)


def test_with_a_drive_and_stops_it_has_no_errors_and_the_stops_meet_the_arm() -> None:
    robot, turning, left = leveled()
    drive = plan_pivot_drive(mass_kg=5, reach=400, travel_deg=100, seconds=1.2, motor_at=(-60, 130))
    drive.install(robot, turning, left["top"])
    for name, angle, way in (("low_stop", DOWN + 1, 1), ("high_stop", -UP - 1, -1)):
        stop_block(
            robot, turning, angle=angle, edge=(150, way * 38), facing=way * 90, on=left["bottom"], name=name
        )
    report = validate(robot)
    assert [str(f) for f in report.findings(Severity.ERROR)] == []
    stopped = next(f.message for f in report.findings() if f.check == "motion.hard-stops")
    assert "meets high_stop at -61 " in stopped
    assert "meets low_stop at 41 " in stopped


def test_a_stop_on_the_side_of_the_chain_is_hit_by_it() -> None:
    """That is why the stops of a level arm stand on the other upright."""
    robot, turning, _ = leveled()
    stop_block(robot, turning, angle=DOWN + 1, edge=(150, 38), facing=90, name="low_stop")
    assert any("level_chain" in e and "low_stop" in e for e in errors(robot, "motion.travel"))


@pytest.mark.parametrize("reach", [120, -120])
def test_the_turnbuckle_is_in_the_run_that_the_weight_does_not_pull(reach: float) -> None:
    """A claw that hangs forward pulls on the upper run, and one that leans back the lower one."""
    robot, *_ = leveled(reach)
    height = at(robot, "level_adjuster/turnbuckle", 0).origin[2]
    assert height == pytest.approx(400 - math.copysign(97.09 / 2, reach), abs=0.01)


def test_the_turnbuckle_goes_with_the_chain(robot: Assembly) -> None:
    """Seen from the arm, it moves as fast as the rim of the claw's sprocket beside it, and the same way."""

    def seen(point: tuple[float, float, float], path: str, swing: float) -> np.ndarray:
        arm = at(robot, "arm/right_plate", swing)
        return np.array(arm.inverse().point(at(robot, path, swing).point(point)))

    sprocket, small = "claw/level_sprocket", 0.01
    rim = at(robot, sprocket, 0).inverse().point((LONG, 0, 400 - 97.09 / 2))[:2]
    side = float(at(robot, sprocket, 0).inverse().point((LONG, 0, 400))[2])
    beside = (rim[0], rim[1], side)
    moved = seen(beside, sprocket, small) - seen(beside, sprocket, 0)
    went = seen((0, 0, 0), "level_adjuster/turnbuckle", small) - seen(
        (0, 0, 0), "level_adjuster/turnbuckle", 0
    )
    assert np.linalg.norm(went) == pytest.approx(math.radians(small) * 97.09 / 2, rel=1e-3)
    assert went == pytest.approx(moved, abs=1e-5)


def test_the_uprights_can_be_the_other_way_round() -> None:
    """The start upright on the robot's left: then a positive angle raises the arm."""
    robot = Assembly("mirrored")
    apart, lie = uprights_apart(WIDE, level_gap()), LIE
    right = robot.add(plate("Upright right", (300, 400)), "right", at=lie.shifted(y=-400, z=-THICK))
    left = robot.add(plate("Upright left", (300, 400)), "left", at=lie.shifted(y=-400, z=apart))
    arm, claw = robot.add(an_arm(LONG), "arm"), robot.add(a_claw(ears_apart(WIDE)), "claw")
    turning = pivot(
        robot, arm, start=left["bottom"], end=right["top"], arm_start="pivot_left", arm_end="pivot_right",
        joint=Joint("swing", "revolute", -DOWN, UP), start_gap=level_gap(),
    )  # fmt: skip
    keep_level(
        robot, turning, claw, arm_faces=("wrist_left", "wrist_right"), ears=("ear_left", "ear_right"),
        mass_kg=3, reach=120,
    )  # fmt: skip
    ear = at(robot, "claw/right_ear", 0)
    assert ear.x_axis == pytest.approx((1, 0, 0), abs=1e-9)
    raised = at(robot, "claw/right_ear", 30)
    assert raised.angle_to(ear) == pytest.approx(0, abs=1e-6)
    assert raised.origin[2] - ear.origin[2] == pytest.approx(LONG / 2)
    assert at(robot, "level_adjuster/turnbuckle", 0).origin[2] < 400
    assert errors(robot, "structure.claims", "motion.travel", "power.chain-length", "power.coplanar") == []


# Teeth ----------------------------------------------------------------------------------------------------


@pytest.mark.parametrize("teeth", [48, 64])
@pytest.mark.parametrize("wrist", [0.0, 2.0, 25.0, 90.0, -100.0])
@pytest.mark.parametrize("reach", [120, -120])
def test_whole_links_go_from_teeth_to_teeth(teeth, wrist, reach) -> None:
    """REV's CAD has a roller's place in line with a screw hole of each plate: at 0, and then every tooth.

    So the holes of the two may be turned against each other by whole teeth only, and the run between them has
    to be whole links. The claw may stand at an angle to the arm: then the holes in the upright make up for
    that. With 64 teeth only two of the six ways to bolt a sprocket on are right, and the note says to
    keep a line across the two parallel.
    """
    robot, *_ = leveled(reach, teeth=teeth, wrist=wrist)
    fixed, claw = (at(robot, path, 0) for path in ("level_fixed_sprocket", "claw/level_sprocket"))
    x, y, _ = fixed.inverse().direction(claw.x_axis)
    turned = math.degrees(math.atan2(y, x)) / (360 / teeth)
    assert turned == pytest.approx(round(turned), abs=1e-6)
    x, y, _ = fixed.inverse().point(claw.origin)
    assert math.hypot(x, y) / inch(0.25) == pytest.approx(80, abs=1e-6)
    assert validate(robot, only=["power.chain-teeth"]).results[0].outcome == "pass"
    if teeth == 64:
        assert "keep the two lines parallel" in " ".join(robot.notes)
        assert turned / 32 == pytest.approx(round(turned / 32), abs=1e-6)


def test_a_sprocket_that_is_drilled_half_a_tooth_out_is_found(monkeypatch: pytest.MonkeyPatch) -> None:
    """Half of 360 / 48 degrees is 3.75, and that is how far off level the claw would hang."""
    monkeypatch.setattr("frccad.generators.level._twist", lambda *_: 3.75)
    (found,) = errors(leveled()[0], "power.chain-teeth")
    assert "0.50 of a tooth wrong" in found
    assert "claw/level_sprocket and all that is bolted to it has to stand 3.75 degrees off" in found


def test_a_wrist_that_is_half_a_link_too_far_is_found(monkeypatch: pytest.MonkeyPatch) -> None:
    """What this generator drew until 26 December 2026: 80.5 links, and every check passed."""
    monkeypatch.setattr("frccad.generators.level._check_length", lambda long: None)
    robot, *_ = leveled(long=80.5 * inch(0.25))
    (found,) = errors(robot, "power.chain-teeth")
    assert "has to stand 3.75 degrees off" in found


def test_it_says_which_way_round_a_sprocket_goes_on() -> None:
    """Six holes are 8 teeth apart on 48 teeth, and 10.67 on 64: there only half a turn gives whole teeth."""
    assert "Each of the six ways" in " ".join(leveled()[0].notes)
    assert "Only 2 of the six ways" in " ".join(leveled(teeth=64)[0].notes)


# What people are told -------------------------------------------------------------------------------------


def test_it_says_how_long_to_cut_the_chain_and_what_nobody_knows(robot: Assembly) -> None:
    """160 links go from axis to axis and back, 48 round the sprockets, and the turnbuckle takes 11."""
    notes = " ".join(robot.notes)
    assert "cut its chain to 197 links (49.25 in, 1251 mm)" in notes
    assert 2 * LONG / inch(0.25) + 48 == pytest.approx(197 + 11)
    assert "Set that to 57.1 mm from pin to pin" in notes  # 9 links. REV: from 41.3 to 60.3 mm
    assert "pulls 73 N on the chain, which is 12% of" in notes  # 3 kg x 9.807 x 120 mm / 48.5 mm
    assert "REV does not say how much its turnbuckle holds" in notes
    parts = {line.name: line.quantity for line in build_bom(robot).lines}
    assert parts["#25 chain, cut to 197 links (49.25 in, 1251 mm)"] == 1
    assert parts["#25 Chain Turnbuckle"] == 1
    assert parts["#25 connecting link"] == 2


# Mistakes -------------------------------------------------------------------------------------------------


@pytest.mark.parametrize(
    ("wrong", "says"),
    [
        ({"long": 505.0}, "505.00 mm from the pivot.* Make it 501.65 or 508.00 mm"),
        ({"gap": 20.0}, "20.0 mm from the start upright.* needs 33.7"),
        ({"apart": 210.0}, "ears are 210.0 mm apart, and an arm 200.0 mm wide needs 215.0"),
        ({"kg": 12.0, "reach": 300.0}, "pulls 727 N on the chain, and #25 chain is rated for 623"),
        ({"long": level_length(130)}, "turnbuckle would run onto a sprocket. Make the arm at least 158.8 mm"),
    ],
)
def test_what_cannot_work_is_refused_with_what_to_change(wrong: dict, says: str) -> None:
    with pytest.raises(ValueError, match=says):
        leveled(**wrong)


def test_what_a_refusal_asks_for_is_enough() -> None:
    leveled(long=158.75)
    leveled(long=501.65)


def test_a_claw_that_is_placed_already_is_refused() -> None:
    robot, turning, _ = hung()
    claw = robot.add(a_claw(ears_apart(WIDE)), "claw", at=Frame.identity())
    with pytest.raises(TypeError, match="not placed yet"):
        keep_level(
            robot, turning, claw, arm_faces=("wrist_right", "wrist_left"), ears=("ear_right", "ear_left"),
            mass_kg=3, reach=120,
        )  # fmt: skip


# The guide ------------------------------------------------------------------------------------------------


@pytest.mark.slow
def test_the_complete_test_in_the_guide_passes_under_pytest(tmp_path: Path) -> None:
    """``docs/guides/mechanisms.md`` shows it to people who copy it, planted fault and all."""
    root = Path(__file__).parents[1]
    page = (root / "docs/guides/mechanisms.md").read_text("utf-8")
    (code,) = [b for b in re.findall(r"^```python\n(.*?)^```", page, re.S | re.M) if "\ndef test_" in b]
    copied = tmp_path / "test_from_the_guide.py"
    copied.write_text(code, "utf-8")
    ran = subprocess.run(
        [sys.executable, "-m", "pytest", "-q", "-p", "no:cacheprovider", f"--rootdir={root}", str(copied)],
        cwd=root, capture_output=True, text=True, check=False,
    )  # fmt: skip
    assert ran.returncode == 0, ran.stdout
    assert "2 passed" in ran.stdout
