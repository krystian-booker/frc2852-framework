"""Subsystem contracts: what the file accepts, what one mount means, and every way to break a promise."""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import pytest

from frccad.core.assembly import Assembly, Joint
from frccad.core.contracts import EXAMPLE, Breach, Contract, ContractError, load_contract, parse_contract
from frccad.core.frames import Frame
from frccad.core.interfaces import Bore, Face, Hole, HolePattern, Interface, Profile, Shaft
from frccad.core.part import LOD, MassProperties, Mirrored, Part
from frccad.parts.controllers import SparkMax
from frccad.parts.motors import motor
from frccad.parts.stock import Plate, RectTube
from frccad.units import inch
from frccad.values import Sourced, Status

# Lower rail along X with its top at z = 100, and an L-shaped foot that stands on it at x = 50.
SMALL = """
robot: test robot
revision: 3
limits: {mass: 10 kg, current: 100 A, motors: 4}
shared:
  width: {value: 27 in}
  gap: {value: 12.5}
subsystems:
  base:
    owner: agent-1
    space: [{min: [-200, -100, 0], max: [200, 100, 100]}]
    mass: 5 kg
    current: 60 A
    motors: 2
    can_ids: [1, 2]
  lifter:
    owner: agent-2
    space:
      - {min: [-200, -100, 100], max: [200, 100, 300]}
      - {min: [-200, -100, 100], max: [200, 100, 400], poses: [up]}
    mass: 2 kg
    current: 40 A
    motors: 1
    can_ids: [3]
mounts:
  foot:
    host: base
    guest: lifter
    at: [50, 0, 100]
    z: +Z
    x: +X
    holes: {points: [[-20, 0], [20, 0], [20, 10]], screw: 10-32}
keep_out:
  cable:
    min: [-200, -100, 150]
    max: [-150, 100, 200]
    why: the cable runs here
    allow: [base]
"""
PATTERN = ((-20.0, 0.0), (20.0, 0.0), (20.0, 10.0))


@dataclass(eq=False, kw_only=True)
class Slab(Part):
    """A box on its own origin, with a three-hole pattern on the top and the matching one underneath."""

    size: tuple[float, float, float]
    at_x: float = 0.0
    points: tuple[tuple[float, float], ...] = PATTERN
    screw: str | None = "10-32"
    kg: float | None = 1.0

    def mass_properties(self) -> MassProperties:
        known = Sourced.unknown("not weighed") if self.kg is None else Sourced.calculated(self.kg, "test")
        return MassProperties(known, self.bounds_center(), Status.CALCULATED)

    def interfaces(self) -> Mapping[str, Interface]:
        holes = HolePattern(self.points, Hole(5.0, for_fastener=self.screw))
        under = HolePattern(tuple((x, -y) for x, y in self.points), Hole(5.0, for_fastener=self.screw))
        return {
            "top": Interface("top", Frame.looking((self.at_x, 0, self.size[2]), "+Z", "+X"), holes),
            "under": Interface("under", Frame.looking((0, 0, 0), "-Z", "+X"), under),
            "plain": Interface("plain", Frame.looking((0, 0, 0), "-Z", "+X"), Face(10, 10)),
            "hinge": Interface("hinge", Frame.looking((0, 0, 0), "+Y", "+X"), Face(10, 10)),
            "pin": Interface("pin", Frame.identity(), Shaft(Profile.ROUND, 12.0, 30.0)),
            "eye": Interface("eye", Frame.identity(), Bore(Profile.ROUND, 12.0, 10.0)),
        }

    def build(self, lod: LOD) -> Any:
        from build123d import Box, Pos

        return Pos(0, 0, self.size[2] / 2) * Box(*self.size)


def base(**change: Any) -> Assembly:
    a = Assembly("base")
    rail = a.add(Slab(**{"size": (400, 50, 100), "at_x": 50.0, **change}), "rail", at=Frame.identity())
    a.expose("foot", rail["top"])
    return a


def lifter(
    contract: Contract, *, interface: str = "under", shift: Frame | None = None, **change: Any
) -> Assembly:
    a = Assembly("lifter")
    block = Slab(**{"size": (60, 40, 150), **change})
    seat = contract.mount("foot").place(block.interface("under"))
    node = a.add(block, "block", at=(shift or Frame.identity()) @ seat)
    a.expose("foot", node[interface])
    return a


def said(breaches: list[Breach], text: str, *, known: bool = True) -> Breach:
    """The only breach, which must contain ``text``."""
    assert [text in b.message for b in breaches] == [True], "\n".join(map(str, breaches)) or "nothing"
    assert breaches[0].known is known
    return breaches[0]


@pytest.fixture
def contract() -> Contract:
    return parse_contract(SMALL)


# The file ---------------------------------------------------------------------------------------------------


def test_example_is_valid_and_agrees_with_itself(tmp_path: Path) -> None:
    (tmp_path / "contract.yaml").write_text(EXAMPLE)
    c = load_contract(tmp_path / "contract.yaml")
    assert c.conflicts() == []
    assert c.value("frame_width") == pytest.approx(685.8)
    assert c.subsystem("drivetrain").mass == pytest.approx(60 * 0.45359237)
    assert c.mount("intake_left").frame.origin == pytest.approx((254.0, 304.8, 203.2))
    assert [m.name for m in c.mounts_of("intake")] == ["intake_left"]


@pytest.mark.parametrize(
    ("old", "new", "says"),
    [
        ("guest: lifter", "guest: lifer", "mount foot names 'lifer'; the subsystems are: base, lifter"),
        ("mass: 5 kg", "mass: 5 mm", "cannot read '5 mm' as a mass"),
        ("mass: 5 kg", "mas: 5 kg", "subsystems > base > mas"),
        ("guest: lifter", "guest: base", "joins two different subsystems"),
        ("screw: 10-32", "screw: 10-32, diameter: 5", "either a screw"),
        ("x: +X", "x: +Z", "foot"),
        ("x: +X", "x: +X\n    face: {size_x: 1, size_y: 1}", "exactly one of holes, face, shaft or bore"),
        ("max: [200, 100, 100]", "max: [200, 100, 0]", "every value of min must be below"),
        ("robot: test robot", "robot: [", "not valid YAML"),
    ],
)  # fmt: skip
def test_mistakes_in_the_file_are_named(old: str, new: str, says: str) -> None:
    assert old in SMALL
    with pytest.raises(ContractError) as caught:
        parse_contract(SMALL.replace(old, new, 1))
    assert says in str(caught.value)


def test_unknown_names_list_what_exists(contract: Contract) -> None:
    with pytest.raises(KeyError, match="no subsystem 'arm'; it has: base, lifter"):
        contract.subsystem("arm")


# Mounts -----------------------------------------------------------------------------------------------------


def test_place_puts_the_part_on_the_mount(contract: Contract) -> None:
    """Hand-worked: the block's origin lands on the mount, upright, with X still along X."""
    seat = contract.mount("foot").place(Slab(size=(60, 40, 150)).interface("under"))
    assert seat.origin == pytest.approx((50, 0, 100))
    assert seat.z_axis == pytest.approx((0, 0, 1))
    assert abs(seat.x_axis[0]) == pytest.approx(1)


def test_a_design_that_keeps_its_contract_is_quiet(contract: Contract) -> None:
    assert contract.conflicts() == []
    assert contract.check("base", base()) == []
    assert contract.check("lifter", lifter(contract)) == []
    robot = Assembly("robot")
    robot.add(base(), "base", at=Frame.identity())
    robot.add(lifter(contract), "lifter", at=Frame.identity())
    assert contract.check_robot(robot) == []


def test_a_subsystem_may_have_its_own_origin(contract: Contract) -> None:
    moved = Assembly("base")
    rail = moved.add(Slab(size=(400, 50, 100), at_x=50.0), "rail", at=Frame.at(0, 0, -30))
    moved.expose("foot", rail["top"])
    assert contract.check("base", moved, at=Frame.at(0, 0, 30)) == []
    assert contract.check("base", moved)


def test_mount_not_exposed(contract: Contract) -> None:
    a = Assembly("base")
    a.add(Slab(size=(400, 50, 100)), "rail", at=Frame.identity())
    said(contract.check("base", a), "does not expose the mount 'foot'; it exposes nothing")


def test_mount_out_of_place_on_either_side(contract: Contract) -> None:
    b = said(contract.check("base", base(at_x=51.5)), "holes of mount foot are up to 1.50 mm")
    assert b.measured == pytest.approx(1.5)
    high = contract.check("lifter", lifter(contract, shift=Frame.at(z=2)))
    said(high, "mount foot is 2.00 mm from its place")


def test_mirrored_pattern_is_caught(contract: Contract) -> None:
    mirrored = tuple((x, -y) for x, y in PATTERN)
    # The third hole should be at y = +10 and is at y = -10. Re-pairing the holes cannot hide that.
    found = said(contract.check("base", base(points=mirrored)), "holes of mount foot are up to")
    assert found.measured is not None
    assert found.measured > 9


def test_wrong_kind_screw_and_count(contract: Contract) -> None:
    said(contract.check("lifter", lifter(contract, interface="plain")), "must be a HolePattern")
    said(contract.check("base", base(screw="1/4-20")), "agreed for 10-32 screws, not 1/4-20")
    said(contract.check("base", base(screw=None)), "do not say which screw", known=False)
    said(contract.check("base", base(points=PATTERN[:2])), "needs 3 holes, but the part has 2")


def test_mount_facing_the_wrong_way(contract: Contract) -> None:
    said(contract.check("lifter", lifter(contract, interface="top", at_x=0.0)), "faces the wrong way")


def shaft_contract(size: float) -> Contract:
    holes = "holes: {points: [[-20, 0], [20, 0], [20, 10]], screw: 10-32}"
    return parse_contract(SMALL.replace(holes, f"shaft: {{profile: round, size: {size}, length: 20}}"))


@pytest.mark.parametrize(("size", "says"), [(12.0, ""), (12.7, "mount foot")])
def test_shaft_mounts(size: float, says: str) -> None:
    c = shaft_contract(size)
    a = Assembly("lifter")
    block = Slab(size=(60, 40, 150))
    # A bore may sit anywhere along the shaft, so 3 mm further up is fine.
    node = a.add(block, "block", at=Frame.at(z=3) @ c.mount("foot").place(block.interface("eye")))
    a.expose("foot", node["eye"])
    found = c.check("lifter", a)
    if says:
        said(found, says)
    else:
        assert found == []


# Budgets and space ------------------------------------------------------------------------------------------


def test_mass_over_budget_and_unknown(contract: Contract) -> None:
    b = said(contract.check("lifter", lifter(contract, kg=2.5)), "weighs 2.50 kg, above its budget of 2.00")
    assert (b.measured, b.limit, b.unit) == (2.5, 2.0, "kg")
    said(contract.check("lifter", lifter(contract, kg=None)), "no known mass", known=False)


def test_part_outside_its_space_at_one_pose_only(contract: Contract) -> None:
    """The 150 mm block starts at z = 100. Up 100 it reaches 350: allowed at 'up', but not at 'half'."""
    a = Assembly("lifter")
    foot = a.add(Slab(size=(60, 40, 50)), "foot", at=Frame.at(50, 0, 100))
    a.expose("foot", foot["under"])
    block = a.add(Slab(size=(60, 40, 150)), "block")
    a.mount(block["plain"], foot["top"], joint=Joint("lift", "prismatic", 0, 100), contact="clear")
    a.configure("up", lift=100)
    assert contract.check("lifter", a) == []
    a.configure("half", lift=60)
    b = said(contract.check("lifter", a), "block sticks 60.0 mm out of its subsystem's space at pose half")
    assert b.parts == ("block",)
    assert b.pose == "half"


def swinging(*, slide: bool = False) -> Assembly:
    """An arm on the foot, 140 mm long and 20 wide. It lies along -X at 'in' and along +X at 'out'."""
    a = Assembly("lifter")
    foot = a.add(Slab(size=(60, 40, 10)), "foot", at=Frame.at(50, 0, 100))
    a.expose("foot", foot["under"])
    if slide:
        turret = a.add(Slab(size=(10, 10, 10), kg=0.0), "turret")
        a.mount(turret["plain"], foot["top"], joint=Joint("slide", "prismatic", 0, 20), contact="clear")
    arm = a.add(Slab(size=(20, 20, 140)), "arm")
    hinge = (turret["hinge"].shifted(y=-20) if slide else foot["hinge"].shifted(y=-30)).turned(90)
    a.mount(arm["hinge"], hinge, joint=Joint("swing", "revolute", 0, 180), contact="clear")
    a.configure("in", swing=0)
    a.configure("out", swing=180, **({"slide": 5} if slide else {}))
    return a


LOW = SMALL.replace("max: [200, 100, 300]}", "max: [200, 100, 200]}").replace("poses: [up]", "poses: [in]")
LOW = LOW.replace("max: [200, 100, 400]", "max: [200, 100, 200]")
FOR_POSES = LOW.replace("max: [200, 100, 200]}", "max: [200, 100, 200], poses: [out]}")


def test_a_part_that_leaves_its_space_on_the_way_between_two_poses() -> None:
    """Hand-worked: from the hinge at z = 130 to a corner is (140^2 + 10^2)^0.5 = 140.4 mm, so it gets to 270.

    The corner is right above the hinge at 86 degrees. The nearest place that is looked at is 87.
    """
    b = said(parse_contract(LOW).check("lifter", swinging()), "between poses in and out, at swing=87, arm")
    assert "sticks 70.3 mm out of its subsystem's space" in b.message
    assert b.parts == ("arm",)
    assert b.at == pytest.approx((52.7, -10, 270.3), abs=0.1)
    assert parse_contract(SMALL).check("lifter", swinging()) == []  # this space is 300 high
    fixed = swinging()
    fixed.configurations["out"] = fixed.configurations["in"]
    assert parse_contract(LOW).check("lifter", fixed) == []  # it never goes to the other side


def test_a_small_miss_in_a_named_pose_does_not_hide_a_large_one_on_the_way() -> None:
    """The arm's end is at x = -90 at 'in'. A space that starts 1 mm later is 1 mm short there."""
    c = parse_contract(LOW.replace("min: [-200, -100, 100]", "min: [-89, -100, 100]"))
    named, way = (b.message for b in c.check("lifter", swinging()))
    assert named == "arm sticks 1.0 mm out of its subsystem's space at pose in"
    assert way.startswith("between poses in and out, at swing=87, arm sticks 70.3 mm out")


def test_the_way_between_poses_needs_a_box_of_its_own_when_every_box_is_for_a_pose() -> None:
    b = said(parse_contract(FOR_POSES).check("lifter", swinging()), "no box is for the way", known=False)
    assert "arm sticks 70.3 mm out of every box" in b.message
    assert "poses: [moving]" in b.fix
    box = "      - {min: [-200, -100, 100], max: [200, 100, %s], poses: [moving]}\n    mass: 2 kg"
    for height, known in (("300", []), ("260", [True])):
        c = parse_contract(FOR_POSES.replace("    mass: 2 kg", box % height))
        assert [b.known for b in c.check("lifter", swinging())] == known


def test_a_way_that_several_joints_make_together_is_not_certain() -> None:
    b = said(parse_contract(LOW).check("lifter", swinging(slide=True)), "arm sticks 7", known=False)
    assert "when its joints move together" in b.message
    assert "configure() a pose at each corner of the way" in b.fix


def test_a_keep_out_that_is_only_crossed_between_two_poses() -> None:
    """The keep-out starts at z = 250, and the arm's corner passes at 270.3. The arm is 20 mm thick."""
    cable = "min: [-200, -100, 150]\n    max: [-150, 100, 200]"
    c = parse_contract(SMALL.replace(cable, "min: [0, -100, 250]\n    max: [100, 100, 290]"))
    said(c.check("lifter", swinging()), "arm gets 20.0 mm into keep-out")


def test_the_whole_robot_is_checked_between_its_poses_as_well() -> None:
    robot = Assembly("robot")
    foot = robot.add(base(), "base", at=Frame.identity())
    robot.mount(robot.add(swinging(), "lifter")["foot"], foot["foot"])
    robot.configure("in", **{"lifter/swing": 0})
    robot.configure("out", **{"lifter/swing": 180})
    b = said(parse_contract(LOW).check_robot(robot), "at lifter/swing=87, lifter/arm sticks 70.3 mm out")
    assert b.subsystem == "lifter"


def test_a_box_for_the_way_must_not_be_somebody_elses_space() -> None:
    """A box for one pose clashes only with boxes for that pose, and one for the way clashes with all."""
    into = "{min: [-200, -100, 90], max: [200, 100, 200], poses: [%s]}\n    mass: 2 kg"
    for pose, clash in (("moving", True), ("up", True)):
        c = parse_contract(LOW.replace("    mass: 2 kg", "      - " + into % pose))
        assert bool(c.conflicts()) is clash
    both = LOW.replace("max: [200, 100, 100]}", "max: [200, 100, 100], poses: [down]}")
    for pose, clash in (("moving", True), ("up", False)):
        c = parse_contract(both.replace("    mass: 2 kg", "      - " + into % pose))
        assert any("same space" in b.message for b in c.conflicts()) is clash


def test_two_boxes_side_by_side_are_one_space(contract: Contract) -> None:
    """A part across the seam between two boxes is inside, although it fits in neither."""
    whole = "[{min: [-200, -100, 0], max: [200, 100, 100]}]"
    halves = "[{min: [-200, -100, 0], max: [0, 100, 100]}, {min: [0, -100, 0], max: [200, 100, 100]}]"
    assert parse_contract(SMALL.replace(whole, halves)).check("base", base()) == []


def test_keep_out(contract: Contract) -> None:
    a = lifter(contract)
    a.add(Slab(size=(20, 20, 20)), "clip", at=Frame.at(-145, 0, 160))
    b = said(contract.check("lifter", a), "clip is 5.0 mm inside keep-out cable (the cable runs here)")
    assert b.at == pytest.approx((-152.5, 0, 170))


def test_no_space_given_for_a_pose() -> None:
    only_up = SMALL.replace("      - {min: [-200, -100, 100], max: [200, 100, 300]}\n", "")
    c = parse_contract(only_up)
    said(c.check("lifter", lifter(c)), "no space is given for pose 'home'", known=False)
    same_as_home = lifter(c)
    same_as_home.configure("up")
    assert c.check("lifter", same_as_home) == []


@pytest.mark.parametrize(
    ("old", "new", "says"),
    [
        ("mass: 5 kg", "mass: 9 kg", "the mass budgets add up to 11 kg, above the robot's 10 kg"),
        ("current: 60 A", "current: 70 A", "the current budgets add up to 110 A"),
        ("motors: 2", "motors: 4", "the motors budgets add up to 5"),
        ("can_ids: [3]", "can_ids: [2, 3]", "CAN id 2 is given to base and lifter"),
        ("max: [200, 100, 100]", "max: [200, 100, 120]", "same space, 400 x 200 x 20 mm"),
        ("at: [50, 0, 100]", "at: [50, 0, 90]", "10.0 mm outside the space of lifter"),
    ],
)  # fmt: skip
def test_contracts_that_cannot_all_be_kept(old: str, new: str, says: str) -> None:
    assert old in SMALL
    said(parse_contract(SMALL.replace(old, new, 1)).conflicts(), says)


def test_missing_budgets_are_not_silent() -> None:
    c = parse_contract(SMALL.replace("mass: 10 kg, ", "").replace("    motors: 1\n", ""))
    messages = [b.message for b in c.conflicts()]
    assert len(messages) == 2
    assert not any(b.known for b in c.conflicts())
    assert "no mass limit" in messages[0]
    assert "no motors budget for lifter" in messages[1]


def test_keep_out_that_leaves_no_room() -> None:
    corners = "min: [-200, -100, 150]\n    max: [-150, 100, 200]"
    over_mount = parse_contract(SMALL.replace(corners, "min: [0, -100, 50]\n    max: [100, 100, 150]"))
    said(
        over_mount.conflicts(), "mount foot is inside keep-out cable"
    )  # base is allowed there, lifter is not
    over_all = parse_contract(SMALL.replace(corners, "min: [-300, -300, 99]\n    max: [300, 300, 300]"))
    messages = [b.message for b in over_all.conflicts()]
    assert any("covers a whole box of lifter, 400 x 200 x 200 mm" in m for m in messages)


def test_robot_with_a_missing_and_an_unknown_subsystem(contract: Contract) -> None:
    robot = Assembly("robot")
    robot.add(base(), "base", at=Frame.identity())
    robot.add(Slab(size=(10, 10, 10)), "stray", at=Frame.at(z=500))
    messages = [str(b) for b in contract.check_robot(robot)]
    assert len(messages) == 2
    assert "no subassembly named 'lifter'" in messages[0]
    assert "in no contract: stray" in messages[1]


def test_real_motors_and_controllers_against_their_budgets(contract: Contract) -> None:
    """Two NEOs at 60 A and two SPARK MAX: lifter may have one motor, 40 A and one CAN id."""
    a = lifter(contract, kg=0.1)
    for n in range(2):
        a.add(motor("rev.neo-v1-1", current_limit_a=60), f"motor{n}", at=Frame.at(-100 + 100 * n, 50, 230))
        a.add(SparkMax(), f"spark{n}", at=Frame.at(-100 + 100 * n, -50, 230))
    a.nodes["motor1"].item = Mirrored(base=a.nodes["motor1"].item)  # its limit once read as nothing
    messages = "\n".join(b.message for b in contract.check("lifter", a) if b.known)
    assert "has 2 motors, above its budget of 1" in messages
    assert "motor current limits add up to 120 A, above its 40 A" in messages
    assert "has 2 devices that need a CAN id, and 1 ids" in messages


def test_a_motor_with_no_current_limit_is_not_assumed_to_be_fine(contract: Contract) -> None:
    a = lifter(contract, kg=0.1)
    a.add(motor("rev.neo-v1-1"), "motor", at=Frame.at(100, 50, 230))
    unsure = [b for b in contract.check("lifter", a) if not b.known]
    assert any("no current limit is recorded for motor" in b.message for b in unsure)


def drilled_base(*, third: tuple[float, float] = (270, 10), screw: str = "10-32") -> Assembly:
    """A 2 x 3 in tube along X from x = -200, with its top at z = 100, drilled from the outside."""
    tube = RectTube(length=400, width=inch(2), height=inch(3))
    for x, y in ((230, 0), (270, 0), third, (20, 0)):  # the last one is for something else
        tube.drill("top", x, y, Hole(5.0, for_fastener=screw), through="wall")
    a = Assembly("base")
    rail = a.add(tube, "rail", at=Frame.at(-200, 0, 100 - inch(1.5)))
    a.expose("foot", rail["top"].shifted(x=250))
    return a


def wide(contract: str = SMALL) -> Contract:
    return parse_contract(contract.replace("mass: 5 kg", "mass: 50 kg").replace("mass: 10 kg", "mass: 60 kg"))


def test_holes_drilled_in_a_tube_count_as_the_mount() -> None:
    """The mount is at x = 50, which is 250 mm along the tube, so its holes are at 230 and 270."""
    c = wide()
    assert [b for b in c.check("base", drilled_base()) if b.known] == []
    moved = [b for b in c.check("base", drilled_base(third=(270, 12))) if b.known]
    assert "up to 2.00 mm from their agreed places" in moved[0].message
    wrong = [b for b in c.check("base", drilled_base(screw="1/4-20")) if b.known]
    assert "agreed for 10-32 screws, not 1/4-20" in wrong[0].message


def test_a_plate_drilled_from_its_other_side_meets_the_mount() -> None:
    """The plate lies on the mount with its underside down. Its holes were drilled from the top."""
    c = wide()
    for mirrored in (False, True):
        plate = Plate(thickness=inch(0.25), size=(100, 60))
        a = Assembly("lifter")
        seat = c.mount("foot").place(plate.interface("bottom"))
        for x, y in PATTERN:  # from the mount's own frame to the plate's top face
            hx, hy, _ = (seat @ plate.faces()["top"]).inverse().point((50 + x, -y if mirrored else y, 100))
            plate.drill("top", hx, hy, Hole(5.0, for_fastener="10-32"))
        a.expose("foot", a.add(plate, "plate", at=seat)["bottom"])
        found = [b.message for b in c.check("lifter", a) if b.known]
        assert bool(found) is mirrored, found


def test_a_face_with_no_holes_is_told_to_drill_them() -> None:
    a = Assembly("base")
    a.expose("foot", a.add(RectTube(length=400), "rail", at=Frame.at(-200, 0, 74.6))["top"].shifted(x=250))
    [found] = [b for b in wide().check("base", a) if b.known]
    assert "must be a HolePattern" in found.message
    assert "drill the holes" in found.fix


WRIST = """
robot: r
revision: 1
limits: {mass: 50 kg, current: 10 A, motors: 1}
subsystems:
  arm:
    owner: a
    space: [{min: [-500, -500, 0], max: [500, 500, 1000]}]
    mass: 5 kg
    current: 0
    motors: 0
    can_ids: []
  claw:
    owner: b
    space: [{min: [-500, -500, 0], max: [500, 500, 1000]}]
    shares_space_with: [arm]
    mass: 5 kg
    current: 0
    motors: 0
    can_ids: []
mounts:
  wrist: {host: arm, guest: claw, at: [0, 0, 500], z: +Y, KIND: {profile: round, size: 12 mm, length: 60}}
"""


@pytest.mark.parametrize("kind", ["shaft", "bore"])
@pytest.mark.parametrize("way", ["+Y", "-Y"])
@pytest.mark.parametrize(
    ("start", "minor", "says"),
    [
        (0.0, None, ""),
        (20.0, None, ""),
        (200.0, False, "no part of its"),
        (-300.0, False, "no part of its"),
        (56.0, True, "only 4.0 mm of its"),
        (-6.0, True, "of its"),
    ],
)
def test_a_guest_must_reach_the_agreed_shaft_or_bore(
    kind: str, way: str, start: float, minor: bool | None, says: str
) -> None:
    """The mount runs from y = 0 to 60. The guest's bore is 10 mm long and its pin 30 mm, from y = start."""
    terms = parse_contract(WRIST.replace("KIND", kind))
    name, length = ("eye", 10.0) if kind == "shaft" else ("pin", 30.0)
    claw = Assembly("claw")
    at = Frame.looking((0, start if way == "+Y" else start + length, 500), way)
    claw.expose("wrist", claw.add(Slab(size=(10, 10, 10)), "hub", at=at)[name])
    found = terms.check("claw", claw)
    if minor is None:
        assert not found
        return
    breach = said(found, says)
    assert breach.minor is minor
    assert breach.measured == pytest.approx(max(0.0, min(start + length, 60) - max(start, 0)))


def test_a_mirrored_plate_offers_its_holes() -> None:
    """Holes at y = 8 are at y = -8 once the plate is mirrored, which is where this mount has them."""
    terms = parse_contract(SMALL.replace("[[-20, 0], [20, 0], [20, 10]]", "[[-20, -8], [20, -8]]"))
    plate = Plate(thickness=6, size=(100, 50))
    for x in (-20, 20):
        plate.drill("top", x, 8, Hole(5.0, for_fastener="10-32"))
    base = Assembly("base")
    base.expose("foot", base.add(Mirrored(base=plate), "plate", at=Frame.at(50, 0, 94))["top"])
    assert not [b for b in terms.check("base", base) if "mount" in b.message]
