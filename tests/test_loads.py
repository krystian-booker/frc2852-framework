"""Whether motors and brakes can hold what is drawn, against sums done by hand and against the simulation."""

import math
from dataclasses import dataclass

import pytest
import rig

from frccad.calc.loads import Carries
from frccad.calc.motors import MotorCurve
from frccad.calc.shafts import declare
from frccad.checks.context import Context
from frccad.checks.findings import Finding, Severity
from frccad.checks.loads import PER_DEGREE, loads_of
from frccad.checks.suite import validate
from frccad.core.assembly import Assembly, Joint
from frccad.core.frames import Frame
from frccad.core.interfaces import Face, Interface
from frccad.core.part import LOD, Part
from frccad.design import load_design
from frccad.generators.linkage import FourBar, Mass, Which
from frccad.parts.stock import Plate
from frccad.rules.field import game_piece
from frccad.units import STANDARD_GRAVITY as G

ERROR, WARNING, UNRESOLVED, INFO = Severity.ERROR, Severity.WARNING, Severity.UNRESOLVED, Severity.INFO
PUSH = MotorCurve.from_catalog(rig.NEO).torque_at(0, 40)  # N-m of a NEO at 40 A: 0.96
STRENGTH, BRAKE = "power.motor-strength", "power.planetary-brake"


def look(a: Assembly, check: str = STRENGTH, **more) -> list[Finding]:
    return validate(a, only=[check], **more).findings()


def one(found: list[Finding], *severities: Severity) -> Finding:
    (finding,) = [f for f in found if f.severity in severities]
    return finding


def arm_with(kg: float, **more) -> Assembly:
    """The rig's arm with a load at its tip, 600 mm from the axis."""
    a, bar = rig.arm(**more)
    declare(a, Carries(bar["top"].shifted(x=rig.LONG / 2), mass_kg=kg, what="CRATE"))
    return a


# By hand ---------------------------------------------------------------------------------------------------


def test_an_arm_is_weighed_as_it_is_drawn() -> None:
    """0.514 kg at 0.3 m and 5 kg at 0.6 m, level. 25:1 and 3:1, and each of two gear sets passes on 90 %."""
    data = one(look(arm_with(5)), INFO).data
    assert data["load"] == pytest.approx(rig.ARM_KG * G * 0.3 + 5 * G * 0.6, rel=1e-4)  # 30.9 N-m
    assert data["gives"] == pytest.approx(PUSH * 25 * 3 * 0.9**2, rel=1e-6)  # 58 N-m
    assert data["margin"] == pytest.approx(58.1 / 30.9, rel=0.01)
    assert data["motors"] == ["drive_box/motor"]


def test_the_worst_pose_is_found_between_the_ones_with_a_name() -> None:
    """An arm from 20 down to 75 up is worst when it is level, and one from 30 to 75 up is worst at 30."""
    a = arm_with(5, lower=-20, upper=75)
    a.configure("low", swing=-20)
    a.configure("high", swing=75)
    level = one(look(a), INFO)
    assert level.pose is not None
    assert level.pose["swing"] == pytest.approx(0, abs=0.5)
    raised = one(look(arm_with(5, lower=30, upper=75, home=30)), INFO)
    assert raised.pose is not None
    assert raised.pose["swing"] == pytest.approx(30)
    assert raised.data["load"] == pytest.approx(level.data["load"] * math.cos(math.radians(30)), rel=1e-4)


def test_an_elevator_whose_carriage_rises_twice_as_fast() -> None:
    """Pull of the drive chain = (stage + 2 x carriage) x g. Then half a pitch diameter, and 9:1."""
    a = load_design("demo_elevator", {}).assembly
    weight = {1: 0.0, 2: 0.0}  # by how many of the two joints move it
    for p in a.parts():
        if p.moves_with:
            weight[len(p.moves_with)] += p.part.mass_properties().mass.value or 0.0
    data = one(look(a), INFO).data
    assert data["load"] == pytest.approx((weight[1] + 2 * weight[2]) * G, rel=1e-4)  # 105 N
    assert data["not_weighed"]  # two of its parts are not in the catalog, and are not taken for nothing
    push = MotorCurve.from_catalog("rev.neo-vortex").torque_at(0, 40)
    turn = 16 * 0.25 * 25.4 / (2 * math.pi)  # mm of chain for each radian of a 16 tooth sprocket
    assert data["gives"] == pytest.approx(push * 1000 * 9 * 0.9**2 / turn, rel=1e-6)


def test_a_linkage_needs_what_its_own_sums_say() -> None:
    """``FourBar.torque_nm`` gets there from the corners of the linkage, and knows nothing of joints."""
    a = load_design("demo_linkage", {}).assembly
    joints, axes = a.joints(), loads_of(Context(a)).moves.axes
    four = getattr(joints["lift_rocker"], "four", None)
    assert isinstance(four, FourBar)
    (x0, _, z0), (x1, _, _) = axes["lift"].origin, axes["lift_rocker"].origin
    way = math.copysign(1, (x1 - x0) * four.rocker_pivot[0])  # does the drawing's x run forward or back?
    members: dict[str, Which] = {"lift": "crank", "lift_coupler": "coupler", "lift_rocker": "rocker"}
    masses = []
    for p in (p for p in a.parts() if p.moves_with):
        found = p.part.mass_properties()
        x, _, z = p.frame.point(found.center)
        masses.append(Mass(found.mass.require("mass"), way * (x - x0), z - z0, members[p.moves_with[-1]]))
    top = joints["lift"].upper
    most = max(abs(four.torque_nm(masses, top * i / 400)) for i in range(401))
    assert one(look(a), INFO).data["load"] == pytest.approx(most, rel=1e-3)  # 6.9 N-m


def test_a_claw_that_a_chain_keeps_level_weighs_at_its_wrist() -> None:
    """However far it sticks out, a claw that never turns loads the arm as if it hung from its own hinge."""
    a, bar = rig.arm()
    hold = rig.claw(a, bar)
    declare(a, Carries(hold["bottom"].shifted(x=90), mass_kg=3, what="CRATE"))
    data = one(look(a), INFO).data
    on_wrist = 3 + sum(
        p.part.mass_properties().mass.require("mass") for p in a.parts() if p.moves_with == ("swing", "level")
    )
    wrist = (rig.LAST - rig.FIRST) / 1000  # 0.56 m
    assert data["load"] == pytest.approx(rig.ARM_KG * G * 0.3 + on_wrist * G * wrist, rel=1e-4)


def test_a_winch_lifts_what_is_said_to_hang_on_its_rope() -> None:
    a = load_design("demo_linkage:winch", {}).assembly
    planned = one(look(a), INFO)  # the 55 kg that plan_winch was asked for
    assert "winch_rope, with what the winch was planned for, 55 kg, needs 539 N" in planned.message
    drum = 31.75 + 3  # mm: the tube, and half a rope on each side
    assert planned.data["gives"] == pytest.approx(PUSH * 1000 * 20 * 0.9**3 / (drum / 2), rel=1e-6)  # 808 N
    declare(a, Carries(a.nodes["winch_rope"]["load"], mass_kg=50, what="the robot"))
    data = one(look(a), INFO).data
    assert data["load"] == pytest.approx(50 * G)  # what was said takes the place of what was planned
    declare(a, Carries(a.nodes["winch_rope"]["load"], mass_kg=4, what="CRATE"))
    both = one(look(a), INFO)
    assert both.data["load"] == pytest.approx(54 * G)  # and two loads that were said add up
    assert "with the robot, 50 kg and CRATE, 4 kg," in both.message


def test_a_winch_is_planned_with_the_margin_that_the_check_wants() -> None:
    """16:1 lifts 55 kg with 1.20 times what it takes, and moves it in time. It is not the first choice."""
    data = one(look(load_design("demo_linkage:winch", {}).assembly), INFO, WARNING, ERROR).data
    assert data["margin"] == pytest.approx(0.9**3 * PUSH * 20 / (55 * G * 0.03475 / 2), rel=1e-3)  # 1.50
    assert data["margin"] > 1.25


def test_what_a_winch_was_planned_for_does_not_speak_for_a_hook_that_is_drawn() -> None:
    """Nobody can tell whether the hook's own weight is in the 55 kg, so the design is asked."""
    asked = one(look(climber()), UNRESOLVED)
    assert asked.message.startswith("nothing says what rise ")


def climber(*said: tuple[str, float], joint: bool = True) -> Assembly:
    """The demonstration's winch, whose rope pulls a hook plate up. ``said`` is where so many kg hang."""
    a = load_design("demo_linkage:winch", {}).assembly
    rope = a.nodes["winch_rope"]
    end = (a.locate(rope) @ rope["load"].frame).origin
    hook = a.add(Plate(thickness=6.35, size=(100, 100), name="Hook plate"), "hook")
    a.mount(
        hook["bottom"], a.nodes["left_rail"]["top"].shifted(x=100), gap=end[2] - 120, contact="clear",
        joint=Joint("rise", "prismatic", 0, 400) if joint else None,
    )  # fmt: skip
    a.mount(rope["load"], hook["bottom"])
    places = {"rope": rope["load"], "hook": hook["top"]}
    for where, kg in said:
        declare(a, Carries(places[where], mass_kg=kg, what="the robot"))
    return a


def test_a_load_at_the_end_of_a_rope_is_on_what_the_rope_pulls() -> None:
    """The guide says to declare a climber's robot there. A drawn hook must not make that vanish."""
    hook = one(look(climber(("hook", 200))), ERROR)
    for said in ((("rope", 200),), (("rope", 200), ("hook", 0))):
        rope = one(look(climber(*said)), ERROR)
        assert rope.data["load"] == pytest.approx(hook.data["load"], rel=1e-6)  # 200 kg x 9.81, and the hook
        assert rope.data["load"] == pytest.approx((200 + 0.0635 * 2.7) * G, rel=1e-3)
        assert "rise, with the robot, 200 kg," in rope.message
        assert not [f for f in look(climber(*said)) if f.severity is UNRESOLVED]


def test_a_winch_that_carries_nothing_does_not_stop_the_check() -> None:
    a = load_design("demo_linkage:winch", {}).assembly
    declare(a, Carries(a.nodes["winch_rope"]["load"], mass_kg=0, what="nothing"))
    assert "carries nothing" in one(look(a), INFO).message


def test_a_load_on_a_hook_that_cannot_move_hangs_on_the_rope() -> None:
    """The bar that a robot climbs stands still in the drawing. Then the winch lifts what is said."""
    found = one(look(climber(("rope", 200), joint=False)), ERROR)
    assert "winch_rope, with the robot, 200 kg," in found.message


def test_a_load_that_nothing_lifts_is_named() -> None:
    a, bar = rig.arm()
    declare(a, Carries(bar["top"], mass_kg=0, what="nothing"))
    declare(a, Carries(a.nodes["post"]["top"], mass_kg=20, what="CRATE"))
    asked = one(look(a), UNRESOLVED)
    assert asked.message.startswith("CRATE, 20 kg, is declared on post, which nothing moves")
    assert "draw the joint" in asked.fix
    still, hold = rig.post()  # an arm that was drawn without its joint
    flap = still.add(Plate(thickness=6, size=(400, 50)), "flap")
    still.mount(flap["bottom"], hold["top"], gap=20)
    declare(still, Carries(flap["top"], mass_kg=10, what="CRATE"))
    assert "declared on flap" in one(look(still), UNRESOLVED).message


def test_two_motors_that_are_not_alike_give_what_both_can() -> None:
    """A NEO at 40 A and one at 20 A, each through 5:1 and 3:1 with 90 %, on one arm."""

    def pair(*amps: float) -> Finding:
        a, bar = rig.arm(stages=(5,), amps=amps[0])
        wheel = a.add(rig.sprocket(rig.BOLTED), "wheel2")
        a.mount(wheel["mount"], bar["top"].shifted(x=rig.FIRST), gap=20)
        for limit in amps[1:]:
            rig.drive(a, wheel, stages=(5,), amps=limit, name="second")
        declare(a, Carries(bar["top"].shifted(x=300), mass_kg=2.9, what="CRATE"))
        return one(look(a), ERROR, WARNING, INFO)

    both = pair(40, 20)
    curve = MotorCurve.from_catalog(rig.NEO)
    assert both.data["gives"] == pytest.approx((PUSH + curve.torque_at(0, 20)) * 15 * 0.9, rel=1e-6)  # 19.2
    assert both.data["gives"] == pytest.approx(pair(40).data["gives"] + pair(20).data["gives"])
    assert both.severity is WARNING  # 18.6 N-m are needed. It used to say that the motors cannot


# By simulation ---------------------------------------------------------------------------------------------


@pytest.mark.parametrize("swing", [0, 50])
def test_the_simulation_feels_the_same_weight_through_the_same_gears(swing) -> None:
    pytest.importorskip("mujoco", reason="needs `uv sync --extra sim`")
    from frccad.sim.mechanism import mechanism
    from frccad.sim.run import load
    from frccad.sim.scene import NOT_MEASURED, Feel, Scene, Squash, Surface

    a, _ = rig.arm(home=swing)
    m = mechanism(a)
    feel = Feel(squash=Squash(20, 6), bounce=0.3, surfaces={"*": Surface(0.5)}, friction=0.5,
                measured_by=NOT_MEASURED)  # fmt: skip
    model, data = load(Scene(mechanism=m, feel=feel, pose={"swing": swing}, free=["swing"]))
    held = float(data.qfrc_bias[model.joint("swing").dofadr[0]])
    loads = loads_of(Context(a))
    step = loads.drives.step({"swing": swing}, "swing")
    lifts, _ = loads.climb(step)
    assert lifts * PER_DEGREE == pytest.approx(held, rel=1e-4)
    (motor,), (drive,) = m.actuators, loads.drives.motors
    turned = loads.drives.spread(step).motors[drive.motor] * 180 / math.pi
    assert turned == pytest.approx(motor.turns, rel=1e-6)
    assert (drive.efficiency, drive.amps) == (pytest.approx(motor.efficiency), motor.current_limit_a)


# What is wrong, and what is close to wrong ------------------------------------------------------------------


def test_a_gearbox_that_was_chosen_for_a_lighter_arm_is_found() -> None:
    """The rehearsal's fault: 1 kg was typed and 5 kg was drawn."""
    planned = (rig.ARM_KG * 0.3 + 1 * 0.6) * G / 3  # on the gearbox, for the chain's 3:1
    found = one(look(arm_with(5, stages=(4,), load_torque_nm=planned)), ERROR)
    assert found.message.startswith("the motor cannot lift this: swing, with CRATE, 5 kg, needs 30.9 N-m at")
    assert "drive_box/motor gives 10.4 N-m there at 40 A" in found.message
    assert "chosen for 2.5 N-m on its output, and what is drawn puts 10.3 there" in found.message
    assert "it needs 3.7 times as much" in found.fix
    # The old check only compares two numbers that were typed, and has nothing to say.
    assert look(arm_with(5, stages=(4,), load_torque_nm=planned), "power.planetary-torque") == []


@pytest.mark.parametrize(
    ("times", "severity"), [(0.98, ERROR), (1.02, WARNING), (1.24, WARNING), (1.26, INFO)]
)
def test_the_margin_is_the_one_that_the_gearbox_chooser_calls_comfortable(times, severity) -> None:
    gives = PUSH * 25 * 3 * 0.81
    kg = (gives / times / G - rig.ARM_KG * 0.3) / 0.6
    assert one(look(arm_with(kg)), ERROR, WARNING, INFO).severity is severity


def test_a_design_that_says_nothing_about_its_load_is_asked() -> None:
    a, bar = rig.arm()
    asked = one(look(a), UNRESOLVED)
    assert asked.message.startswith("nothing says what swing (room for about 15.4 kg at arm) carries")
    assert "mass_kg=0 when it carries nothing" in asked.fix
    declare(a, Carries(bar["top"], mass_kg=0, what="nothing"))
    assert not [f for f in look(a) if f.severity is UNRESOLVED]


def test_a_game_piece_that_is_drawn_on_the_arm_counts() -> None:
    a, bar = rig.arm()
    tray, ball = Assembly("tray"), game_piece(2026, "FUEL")
    foot = tray.add(Plate(thickness=1, size=(10, 10)), "foot", at=Frame.identity())
    tray.add(ball, "ball", at=Frame.at(z=80))
    tray.expose("foot", foot["bottom"])
    a.mount(a.add(tray, "tray")["foot"], bar["top"].shifted(x=rig.LONG / 2))
    found = one(look(a), INFO, UNRESOLVED)
    assert found.data["carries"] == ["tray/ball, 0.22 kg"]
    kg = ball.mass_properties().mass.require("mass") + 100 * 2700e-9
    assert found.data["load"] == pytest.approx(rig.ARM_KG * G * 0.3 + kg * G * 0.6, rel=1e-3)


def test_a_load_has_to_be_a_number() -> None:
    _, bar = rig.arm()
    with pytest.raises(ValueError, match="mass_kg of CRATE must be zero or more"):
        Carries(bar["top"], mass_kg=-1, what="CRATE")


def test_a_motor_without_a_current_limit_cannot_be_judged() -> None:
    found = look(arm_with(5, amps=None))
    assert [f.severity for f in found] == [UNRESOLVED]
    assert "no current limit is given" in found[0].message


def test_an_arm_that_no_motor_moves_is_reported() -> None:
    a, hold = rig.post()
    bar = a.add(Plate(thickness=6, size=(400, 50)), "flap")
    a.mount(bar["bottom"].shifted(x=-200), hold["top"], gap=20, joint=Joint("flap", "revolute", 0, 60))
    assert "no motor was found that moves flap" in one(look(a), UNRESOLVED).message
    balanced, hold = rig.post()
    bar = balanced.add(Plate(thickness=6, size=(400, 50)), "wheel")
    balanced.mount(bar["bottom"], hold["top"], gap=20, joint=Joint("wheel", "revolute", 0, 60))
    assert look(balanced) == []


# Parts that nobody weighed ----------------------------------------------------------------------------------


@dataclass(eq=False, kw_only=True)
class Lump(Part):
    """A block of who knows what."""

    side: float

    def interfaces(self) -> dict[str, Interface]:
        return {"foot": Interface("foot", Frame.looking((0, 0, 0), "-Z"), Face())}

    def build(self, lod: LOD):
        from build123d import Box, Pos

        return Pos(0, 0, self.side / 2) * Box(self.side, self.side, self.side)


def with_lump(side: float, at: float, **more) -> list[Finding]:
    a, bar = rig.arm(**more)
    declare(a, Carries(bar["top"].shifted(x=rig.LONG / 2), mass_kg=3, what="CRATE"))
    lump = a.add(Lump(side=side), "lump")
    a.mount(lump["foot"], bar["top"].shifted(x=at))
    return look(a)


def test_a_part_without_a_mass_matters_only_when_it_could_change_the_answer() -> None:
    """60 mm of steel is 1.7 kg, and 120 mm is 13.6 kg: with 3 kg of load that is too much for 58 N-m."""
    small = with_lump(60, at=290)
    assert [f.severity for f in small] == [INFO]
    assert small[0].data["not_weighed"] == ["lump"]
    large = one(with_lump(120, at=290), UNRESOLVED)
    assert large.message.startswith("nobody can tell whether the motor lifts this")
    assert large.message.endswith("too little to be sure of lump, whose mass is not known")


def test_a_counterweight_that_nobody_weighed_does_not_turn_into_an_error() -> None:
    """Without it the motor is far too weak. With 13.6 kg on the short side it might not be."""
    sure = with_lump(10, at=290, stages=(3,))
    assert one(sure, ERROR).message.startswith("the motor cannot lift this")
    a, bar = rig.arm(stages=(3,))
    declare(a, Carries(bar["top"].shifted(x=rig.LONG / 2), mass_kg=3, what="CRATE"))
    lump = a.add(Lump(side=140), "lump")
    a.mount(lump["foot"], bar["top"].shifted(x=rig.FIRST - 150))
    maybe = one(look(a), UNRESOLVED)
    assert "nobody can tell" in maybe.message


@dataclass(eq=False, kw_only=True)
class Odd(Part):
    """A part from poor CAD that nobody weighed: ``gaps`` has a loose sheet in it, ``broken`` no shape."""

    kind: str

    def interfaces(self) -> dict[str, Interface]:
        return {"foot": Interface("foot", Frame.looking((0, 0, 0), "-Z"), Face())}

    def build(self, lod: LOD):
        from build123d import Box, Compound, Pos, Shell

        if self.kind == "broken":
            raise ValueError("no such shape")
        box = Pos(0, 0, 30) * Box(60, 60, 60)
        if self.kind == "whole":
            return box
        return Compound([box, Shell((Pos(100, 0, 0) * box).faces()[:5])])  # pyright: ignore


def with_odd(kind: str, **more) -> Assembly:
    """The rig's arm at 64 A with a claw that a chain keeps level, and an odd part halfway along the arm."""
    a, bar = rig.arm(amps=64, **more)
    rig.claw(a, bar)
    lump = a.add(Odd(kind=kind), "lump")
    a.mount(lump["foot"], bar["top"].shifted(x=50))
    return a


@pytest.mark.parametrize("kind", ["whole", "gaps", "broken"])
def test_a_part_of_unknown_shape_on_the_arm_does_not_hide_an_overloaded_level_chain(kind) -> None:
    """The part sits on the arm, and the chain that keeps the claw level does not carry it."""
    found = [f for f in look(with_odd(kind), "power.belt-load") if "level_chain" in f.parts]
    assert [f.severity for f in found] == [ERROR]
    assert "pulls on level_chain with 891 N, and #25 chain may work at 623 N" in found[0].message


@pytest.mark.parametrize("kind", ["gaps", "broken"])
def test_a_part_whose_shape_cannot_be_built_is_named_and_the_rest_is_judged(kind) -> None:
    found = [f for f in look(with_odd(kind)) if "nobody can tell" in f.message]
    assert "too little to be sure of lump, whose mass is not known" in one(found, UNRESOLVED).message


# Brakes ----------------------------------------------------------------------------------------------------


def braked(kg: float, **more) -> list[Finding]:
    return look(arm_with(kg, brake="output_end", use="other", **more), BRAKE)


def test_the_brake_has_to_hold_what_is_drawn() -> None:
    """At the output the brake holds 150 in-lb, 16.9 N-m, which is 50.8 N-m after the chain's 3:1."""
    most = (150 * 0.112985 * 3 / G - rig.ARM_KG * 0.3) / 0.6
    typed = {"load_torque_nm": 5.0}
    assert not [f for f in braked(most * 0.98, **typed) if f.severity is ERROR]
    found = one(braked(most * 1.02, **typed), ERROR)
    assert "it may hold 16.9 N-m" in found.message


def test_what_the_brake_holds_does_not_wait_for_a_current_limit() -> None:
    """0.514 kg at 0.3 m and 20 kg at 0.6 m are 119 N-m, a third of it at the output. The power is off."""
    typed = {"load_torque_nm": 1.0}
    with_limit, without = braked(20, **typed), braked(20, amps=None, **typed)
    says = "the load puts 39.7 N-m on the output"
    assert says in one([f for f in with_limit if says in f.message], ERROR).message
    assert says in one(without, ERROR).message
    assert any("release the brake: no current limit is given" in f.message for f in without)


# The demonstrations ----------------------------------------------------------------------------------------


@pytest.mark.parametrize(
    ("design", "chain"),
    [
        ("demo_intake", "deploy_drive_chain"),
        ("demo_linkage", "lift_drive_chain"),
        ("defects/mid_travel_collision", "arm_drive_chain"),
        ("demo_elevator", ""),  # it has turnbuckles
        ("demo_linkage:winch", ""),
    ],
)
def test_a_demonstration_says_what_it_carries_and_has_a_chain_that_can_be_tightened(
    design: str, chain: str
) -> None:
    robot = load_design(design, {}).assembly
    said = [f for f in look(robot) if f.severity is not INFO]
    assert [f.message for f in said if "nothing says what" in f.message] == []
    assert [f.message for f in said if f.severity in (ERROR, WARNING)] == []
    assert [n for n in robot.notes if "nothing adjusts this chain" in n] == []
    if chain:
        assert f"{chain}_cam" in robot.nodes


def test_the_intake_uses_all_that_its_chain_may_carry_and_no_more() -> None:
    """25:1 at 26 A. Its rollers take 50 A, and the robot's contract gives both together 80 A."""
    robot = load_design("demo_intake", {}).assembly
    asked = one(look(robot), UNRESOLVED)  # nobody has weighed the silicone sleeves
    assert asked.data["margin"] == pytest.approx(1.43, abs=0.01)
    assert asked.message.count("whose mass is not known") == 1
    pulls = [f for f in look(robot, "power.belt-load") if "deploy_drive_chain" in f.message]
    assert [f.severity for f in pulls] == [INFO]
    assert 0.9 < pulls[0].data["pull_n"] / pulls[0].data["rated_n"] < 1
