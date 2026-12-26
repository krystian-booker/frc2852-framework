"""Demonstration E: a whole robot. It is the drivetrain of demonstration D, with the intake of demonstration C
bolted between its side rails, and a hopper behind the front bumper that holds one row of balls.

It is sized for 2026 FUEL. A ball goes from the floor over the bumper into the hopper. Nothing takes it out
again except the intake turning backwards: the indexer and the shooter are other demonstrations, and the
battery stands where they would go.

``demo_robot_contract.yaml`` was written first. It gives each subsystem its space, mass, motors and current,
and the six places where they bolt together. ``docs/guides/integration.md`` explains this way of working.

Two things differ from demonstration D. The mast stands behind the battery, because the intake folds up over
the front half of the robot. And the intake covers the battery while it is folded, so swing it out to change
the battery.

Not drawn: the wires of the intake's two motors, the CAN wires, and all that demonstration D does not draw.
"""

from collections.abc import Iterator
from contextlib import contextmanager
from dataclasses import replace
from pathlib import Path

from designs import demo_drivetrain, demo_intake
from frccad.core.assembly import Assembly, Node, Ref
from frccad.core.contracts import Contract, load_contract
from frccad.core.frames import Frame
from frccad.design import Design
from frccad.generators.bumpers import BumperRules
from frccad.generators.drivetrain import SwerveDrivetrain, swerve_drivetrain
from frccad.generators.electronics import LightBracket, cable
from frccad.generators.fastening import fasten, rivet
from frccad.parts.electrical import Radio, SignalLight
from frccad.parts.spacers import CrushBlock
from frccad.parts.stock import Plate, RectTube
from frccad.rules import load_season
from frccad.rules.robot import Circuit
from frccad.units import inch, to_inch

CONTRACT = Path(__file__).with_name("demo_robot_contract.yaml")
DRIVE_A, STEER_A = 60.0, 30.0  # current limits of the swerve's motors. Our choice, inside the contract
FLANGE = demo_intake.FLANGE  # mm that the flange of a rivet nut holds a part off its tube (estimated)

MAST_Y, RADIO_Z = inch(-3.95), inch(18.85)  # the middle of the mast, and the lower end of the radio
MAST_FOOT = inch(1.95)  # just above the belly pan
BRAIN_Y = -5.3  # inches: where Systemcore's power goes into the hub, past the mast

SHEET = inch(0.125)  # of the hopper's floor and back wall
WALL_X, WALL_TOP = 172.0, 313.0  # mm. In front of the battery's leads, and under the sweep of the rollers
WIDE = 255.0  # mm from the middle to a side of the floor: inside the CANcoders, which stand higher than it
CORNERS = ("front_right", "front_left", "back_right", "back_left")


def design(season: int = 2027) -> Design:
    """The robot, with poses ``starting``, ``driving`` and ``extended``.

    Until a season's manual is out, its bumpers are planning estimates and the boards are marked DO NOT CUT.
    """
    contract = load_contract(CONTRACT)
    robot = Assembly("demonstration robot")
    base = robot.add(drivetrain(contract, season), "drivetrain", at=Frame.identity())
    intake = robot.add(demo_intake.intake(contract.value("frame_width")), "intake")
    hopper = robot.add(_hopper(contract), "hopper")

    # The contract is about the face of the tube. The flange of a rivet nut holds a part off it.
    for side in ("right", "left"):
        intake.item.expose(f"intake_{side}", intake.item.exposed[f"mount_{side}"].shifted(z=FLANGE))
        robot.mount(intake[f"mount_{side}"], base[f"intake_{side}"], gap=FLANGE)
    for corner in CORNERS:
        robot.mount(hopper[f"foot_{corner}"], base[f"hopper_{corner}"], gap=FLANGE)
    for side in ("right", "left"):
        with _only(base.item, f"{side}_rail"):
            demo_intake.bolt_on(robot, {intake[f"mount_{side}"]: base})
    # Long screws through the hopper's floor and its posts. Their heads stand on the floor, but no higher than
    # the bumper that a ball has just crossed.
    with _only(base.item, "front_rail", "crossmember_front"):
        points = _hopper_screws(contract)
        fasten(robot, hopper["floor"], [hopper, base], points=points, into="rivet_nut", reason="hopper")

    for pose, joints in intake.item.configurations.items():
        robot.configure(pose, **{f"intake/{joint}": angle for joint, angle in joints.items()})
    demo_intake.number(robot, "DME")
    circuits = [
        *base.item.circuits("drivetrain"),
        Circuit(feeds={"drivetrain/systemcore": []}, breaker_a=10, wire_awg=18),
        Circuit(feeds={"drivetrain/mast_radio": []}, breaker_a=10, wire_awg=18),
        Circuit(
            feeds={f"drivetrain/{c}/encoder": [] for c in ("fl", "fr", "bl", "br")}, breaker_a=10, wire_awg=18
        ),
        *demo_intake.circuits("intake/"),
    ]
    return Design(robot, season=season, circuits=circuits, contract=contract)


@contextmanager
def _only(assembly: Assembly, *names: str) -> Iterator[None]:
    """Hide all other parts of a subsystem, so that a screw goes into these and not on through the robot."""
    everything = assembly.nodes
    assembly.nodes = {name: everything[name] for name in names}
    try:
        yield
    finally:
        assembly.nodes = everything


def _agreed(assembly: Assembly, face: Ref, contract: Contract, name: str) -> None:
    """Expose the place on ``face`` where the contract puts this mount. A guest's looks at its host."""
    mount, here = contract.mount(name), assembly.locate(face.node) @ face.interface.frame
    frame = mount.frame.flipped() if mount.guest == assembly.name else mount.frame
    assembly.expose(name, replace(face, local=here.inverse() @ frame))


# The drivetrain -------------------------------------------------------------------------------------------


def drivetrain(contract: Contract, season: int) -> SwerveDrivetrain:
    """Demonstration D with its mast behind the battery, and with the six places where the others bolt on."""
    size = contract.value("frame_width")
    rules = BumperRules.from_season(load_season(season), allow_estimates=True)
    base = swerve_drivetrain(
        length=size, width=size, ratio="L2", motor="rev.neo-vortex", bumper_rules=rules,
        current_limit_a=DRIVE_A, steer_current_limit_a=STEER_A,
    )  # fmt: skip
    front, back = (to_inch(base.interface(f"crossmember_{n}_top").frame.origin[0]) for n in ("front", "back"))
    panel = demo_drivetrain._power_panel(base, front, back)
    brain = demo_drivetrain._systemcore(base)
    _mast(base)
    demo_drivetrain._battery_cables(base, panel, back)
    demo_drivetrain._motor_leads(base, panel, front, back)
    _small_wires(base, panel, brain)

    for side in ("right", "left"):
        _agreed(base, base.exposed[f"{side}_inside"], contract, f"intake_{side}")
    for corner in CORNERS:
        rail = "front" if corner.startswith("front") else "crossmember_front"
        _agreed(base, base.exposed[f"{rail}_top"], contract, f"hopper_{corner}")
    base.notes.append(
        "Not drawn, and not in the lists: the wires of the intake's two motors, the network cable from the "
        "radio to Systemcore, the CAN wires, the wires of the CANcoders, and the fuses. The wires to the "
        "arm must bend at its pivot, with a loop that is long enough in every pose."
    )
    return base


def _mast(base: SwerveDrivetrain) -> None:
    """The radio and the signal light on a tube, on the front of the back crossmember.

    ``generators.electronics.radio_mast`` stands on top of a rail, where the motors' wires cross this one.
    """
    radio, light = Radio(), SignalLight()
    size, drop = radio.size(), 13.0  # mm from the top of the tube to the rivets of the light's bracket
    tube = RectTube(
        length=round(RADIO_Z + size[0] + 2 * drop + 4 - MAST_FOOT, 1), width=inch(1), height=inch(2),
        wall=inch(0.0625), name="mast",
    )  # fmt: skip
    rail = base.nodes["crossmember_back"]
    x, _, z = (base.locate(rail) @ rail.item.interface("left").frame).origin
    at = Frame.looking((x + FLANGE + inch(0.5), MAST_Y, MAST_FOOT), "+Y", "+Z")
    mast = base.add(tube, "mast", at=at)
    screws = [(z - MAST_FOOT + up, across) for up in (-10, 10) for across in (-15, 15)]
    fasten(base, mast["left"], [rail], points=screws, into="rivet_nut", crush="sleeve", reason="mast")

    box = base.add(radio, "mast_radio")
    base.mount(box["mount"], mast["right"].shifted(x=RADIO_Z + size[0] / 2 - MAST_FOOT), turn=180)
    bracket = base.add(
        LightBracket(light=light, drop=drop, material="PETG", name="signal light bracket"),
        "mast_light_bracket",
    )
    base.mount(bracket["mount"], mast["left"].shifted(x=tube.length - drop), turn=-90)
    rivet(base, bracket["mount"], [mast], head_on=bracket)
    lamp = base.add(light, "mast_light")
    base.mount(lamp["mount"], bracket["light"])
    base.mount(lamp["behind"], bracket["light"], contact="clear", note="the panel it is mounted in")
    base.notes.append(
        f"{radio.description}: hold it to the mast with two cable ties round the tube, in its own notches. "
        "Its maker wants 12 in of free space round it. The folded intake is nearer than that, so look at the "
        "connection while the robot stands ready to start."
    )


def _small_wires(base: SwerveDrivetrain, panel: Node, brain: Node) -> None:
    """Power for Systemcore and the radio, and the signal light's wire."""
    where, at, channel = demo_drivetrain._where, demo_drivetrain._at, demo_drivetrain._channel
    to_brain, to_radio = channel(base, panel, "left", BRAIN_Y), channel(base, panel, "left", -3.4)
    level = where(base, to_brain)[2]
    socket, light = (brain[n].shifted(z=demo_drivetrain.PLUG_TOP) for n in ("power_bridge", "rsl"))
    x, y, _ = where(base, socket)
    cable(
        base, socket, to_brain, gauge_awg=18, conductors=2, straight=inch(0.9),
        via=[at(x, y, level), at(x - 1.3, BRAIN_Y, level)], name="systemcore_power",
    )  # fmt: skip
    radio = base.nodes["mast_radio"]["ports_end_b"].shifted(x=12)
    x, y, _ = where(base, radio)
    cable(
        base, radio, to_radio, gauge_awg=18, conductors=2, name="radio_power",
        via=[at(x, y, 8), at(x, -3.4, level)],
    )  # fmt: skip
    x, y, _ = where(base, light)
    lamp = base.nodes["mast_light"]["behind"]
    lx, ly, _ = where(base, lamp)
    cable(
        base, light, lamp.shifted(z=inch(1.0)), gauge_awg=22, conductors=2, straight=inch(0.9),
        via=[at(x, y, 5), at(lx, ly, 8)], name="signal_light_wire",
    )  # fmt: skip


# The hopper -----------------------------------------------------------------------------------------------


def _hopper(contract: Contract) -> Assembly:
    """A floor on four posts, level with the top of the bumper, and a wall in front of the battery's leads.

    The arm of the intake is its two sides, and the intake's last roller closes the front. Folded, the arm
    leaves the sides open, so the robot must start with the hopper empty.
    """
    hopper = Assembly("hopper")
    top, front, back = contract.value("floor_top"), 349.0, 108.5
    outline = (
        (front, -WIDE), (front, WIDE), (back, WIDE), (back, WIDE - 80), (WALL_X - 2, WIDE - 80),
        (WALL_X - 2, 80 - WIDE), (back, 80 - WIDE), (back, -WIDE),
    )  # fmt: skip
    floor = hopper.add(
        Plate(thickness=SHEET, outline=outline, material="polycarbonate", name="Hopper floor"), "floor",
        at=Frame.at(z=top - SHEET),
    )  # fmt: skip
    for corner in CORNERS:
        x, y, z = contract.mount(f"hopper_{corner}").at
        post = CrushBlock(length=49, width=25, height=top - SHEET - z - FLANGE, name="Hopper post")
        node = hopper.add(post, f"post_{corner}")
        hopper.mount(node["top"].shifted(x=post.length / 2), floor["bottom"].shifted(x, -y), turn=-90)
        hopper.expose(f"foot_{corner}", node["bottom"].shifted(x=post.length / 2))
        _agreed(hopper, node["bottom"], contract, f"hopper_{corner}")

    hopper.expose("floor", floor["top"])

    high, deep = 45.0, 32.0
    sheet = Plate(thickness=SHEET, size=(WALL_TOP - top, 546), material="polycarbonate", name="Hopper wall")
    wall = hopper.add(
        sheet, "wall",
        at=Frame.looking((WALL_X, 0, (WALL_TOP + top) / 2), "+X", "+Z"),
    )  # fmt: skip
    for name, y in (("right", -215.0), ("left", 215.0)):
        corner = CrushBlock(length=65, width=deep, height=high, name="Hopper corner")
        block, spot = hopper.add(corner, f"corner_{name}"), floor["top"].shifted(WALL_X - deep / 2, y)
        hopper.mount(block["bottom"].shifted(x=corner.length / 2), spot, turn=90)
        fasten(hopper, block["top"], [floor], points=[(12.5, 0), (52.5, 0)])
        low = (WALL_TOP - top - high) / -2  # from the middle of the wall
        fasten(hopper, wall["top"].shifted(low, -y), [block], points=[(0, -10), (0, 10)])
    return hopper


def _hopper_screws(contract: Contract) -> list[tuple[float, float]]:
    mounts = [contract.mount(f"hopper_{corner}") for corner in CORNERS]
    return [m.frame.point((*p, 0))[:2] for m in mounts if m.holes for p in m.holes.points]
