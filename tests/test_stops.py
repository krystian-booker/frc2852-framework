"""What a motor runs a joint into has to be made for it."""

import rig

from frccad.checks.findings import Finding, Severity
from frccad.checks.suite import validate
from frccad.core.assembly import Assembly, Joint, Node
from frccad.core.frames import Frame
from frccad.parts.stock import Plate

ERROR, WARNING, INFO = Severity.ERROR, Severity.WARNING, Severity.INFO


def stops(a: Assembly) -> dict[str, Finding]:
    """The results by the end of travel that they speak of."""
    found = validate(a, only=["motion.hard-stops"]).findings()
    return {w: f for f in found for w in ("lower", "upper") if f"{w} end" in f.message or w in f.message}


LOW, HIGH = -94.0, 104.0  # mm: where a block has to start to meet the bar at -1.3 and 11 degrees


def block(a: Assembly, node: str, z: float, **more) -> Node:
    """A block in the bar's path, 400 mm from its axis and 60 mm tall."""
    return a.add(Plate(thickness=60, size=(30, 30), **more), node, at=Frame.at(400, -70, z))


def swinging(**names: str) -> Assembly:
    """An arm between two blocks, a degree or so past its limits of 0 and 10 degrees."""
    a, _ = rig.arm(lower=0, upper=10, home=5)
    block(a, names.get("low", "low_stop"), LOW)
    block(a, names.get("high", "high_stop"), HIGH)
    return a


def test_blocks_that_are_called_stops_are_stops() -> None:
    found = stops(swinging())
    assert {f.severity for f in found.values()} == {INFO}
    assert "arm meets low_stop" in found["lower"].message
    assert "arm meets high_stop" in found["upper"].message


def test_a_frame_part_that_an_arm_happens_to_hit_is_named() -> None:
    found = stops(swinging(high="crossbar"))
    assert found["upper"].severity is WARNING
    assert "is arm against crossbar, and neither is called a stop" in found["upper"].message
    assert "put the word stop in its name" in found["upper"].fix
    assert found["lower"].severity is INFO


def test_a_part_can_say_in_its_own_name_that_it_is_the_stop() -> None:
    a, _ = rig.arm(lower=0, upper=10, home=5)
    block(a, "low_stop", LOW)
    block(a, "crossbar", HIGH, name="Cross bar and upper stop")
    assert {f.severity for f in stops(a).values()} == {INFO}


def test_a_joint_that_no_motor_drives_only_gets_a_note() -> None:
    a, hold = rig.post()
    bar = a.add(Plate(thickness=rig.THICK, size=(rig.LONG, rig.WIDE)), "arm")
    joint = Joint("swing", "revolute", 0, 10)
    a.mount(bar["bottom"].shifted(x=rig.FIRST), hold["top"], gap=60, joint=joint)
    block(a, "shelf", LOW)
    block(a, "crossbar", HIGH)
    assert {f.severity for f in stops(a).values()} == {INFO}


def test_an_arm_that_stops_on_its_own_claw_has_no_stop() -> None:
    """The rehearsal's fault: with both stops gone, the arm folds until it hits the claw that it carries."""
    a, bar = rig.arm(lower=-60, upper=75)
    plate = rig.claw(a, bar)
    tooth = a.add(Plate(thickness=16, size=(10, 10)), "tooth")  # straight below the wrist
    a.mount(tooth["bottom"], plate["bottom"].shifted(x=-74, y=98), gap=34)
    found = stops(a)["upper"]
    assert found.severity is WARNING
    assert "has no stop at its upper end" in found.message
    assert "which moves with it" in found.message
