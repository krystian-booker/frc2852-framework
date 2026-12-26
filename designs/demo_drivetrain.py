"""Demonstration D: a complete swerve drivetrain, with bumpers, battery, control system and its main wires.

- **Power panel**, one plate on top of the frame: the SB50 battery plug and the main breaker in line beside
  the battery, and the power distribution hub behind it.
- **Belly pan**, right side: Systemcore.
- **Mast**, on the front crossmember: the radio, away from the motors, and the robot signal light.

The panel puts the plug, breaker and hub level with the tops of the crossmembers, so the wires run straight
over them, and it can be wired on a bench before it goes in. Nothing is above the battery: pull the plug, take
its leads off, open the strap and lift.

The network cable and two CAN buses are drawn as well. Each bus starts at Systemcore and passes through the
controllers and CANcoders of two modules. Each motor's power lead is drawn as far as the hub, and the notes
say which ones need an extension.

The panel, Systemcore, the battery cables and the motor leads come from ``generators.drive_wiring``, so that
any robot on this drivetrain can have them.

Not drawn, because no source says where they connect or how large they are: the power wires of the CANcoders,
the CAN wires of the hub, the resistor at the end of each bus, the fuses, and the cloth of the bumpers.

All positions here are in inches on the robot: +X forward, +Y left, Z up from the floor.
"""

from typing import Literal

from frccad.core.assembly import Node, Ref
from frccad.core.features import MadePart
from frccad.core.frames import Vec3
from frccad.design import Design
from frccad.generators.bumpers import BumperRules
from frccad.generators.drive_wiring import (
    battery_cables,
    crossmembers,
    hub_channel,
    motor_leads,
    power_panel,
    systemcore_on_pan,
)
from frccad.generators.drivetrain import PANEL_FITS, SwerveDrivetrain, swerve_drivetrain
from frccad.generators.electronics import cable, point_in, radio_mast, where_in
from frccad.parts.electrical import Wire
from frccad.parts.stock import RectTube
from frccad.rules import load_season
from frccad.rules.robot import Circuit
from frccad.units import inch, to_inch

WIDTH = 27.5  # inches. In a narrower frame a CAN wire crosses the space for the wires of the hub
MAST_Y = -5.5
PLUG_TOP = 5.5  # mm from a Systemcore socket to the top of its rim. How far a plug stands above is unknown
RJ45_PLUG = inch(1.5)  # our allowance for a network plug and its boot: the maker does not publish it
# Where the CAN wires leave a SPARK Flex, in mm from its power wire. Assumed: no drawing shows them.
CAN_BESIDE, CAN_ABOVE = 3.0, 6.0


def design(
    length: float = inch(27.25),
    width: float = inch(27.5),
    ratio: str = "L2",
    motor: Literal["rev.neo-vortex"] = "rev.neo-vortex",
    season: int = 2027,
) -> Design:
    """A swerve base that is ready to wire. Length runs front to back, width side to side, without bumpers.

    A string round it is 109.5 in. 2026 allows 110, and saw cuts and drill guides may add 0.22 in. For other
    limits, ``docs/guides/integration.md`` has a table of frames.

    Until a season's manual is out, its bumpers are planning estimates and the boards are marked DO NOT CUT.
    """
    shortest, narrowest = PANEL_FITS
    if length < shortest - 0.01 or width < inch(WIDTH) - 0.01:
        raise ValueError(
            f"this demonstration needs a frame at least {to_inch(shortest):g} in long and {WIDTH} in wide, "
            f"not {to_inch(length):g} x {to_inch(width):g} in. In a shorter one the battery does not lie "
            "along the robot. In a narrower one the CAN wire of the back right module crosses the space for "
            "the wires of the hub. The power panel and the main wires alone, from generators.drive_wiring, "
            f"fit from {to_inch(shortest):g} x {to_inch(narrowest):g} in"
        )
    rules = BumperRules.from_season(load_season(season), allow_estimates=True)
    base = swerve_drivetrain(length=length, width=width, ratio=ratio, motor=motor, bumper_rules=rules)
    base.name = "demonstration drivetrain"

    panel = power_panel(base)
    brain = systemcore_on_pan(base)
    rail = base.nodes["crossmember_front"]
    assert isinstance(rail.item, RectTube)
    # The radio's maker wants 12 in between it and other things. The top of a module is the nearest.
    radio_mast(base, rail, at=rail.item.length / 2 - inch(MAST_Y), radio_from=inch(15.1), front="+X")

    battery_cables(base, panel)
    motor_leads(base, panel)
    _small_wires(base, panel, brain)
    _network_cable(base, brain)
    _can_buses(base, brain)
    base.notes.append(
        "Set every rivet before Systemcore, the signal light and the wires go on: they are in the way of the "
        "tool."
    )
    base.notes.append(
        "Not drawn, and not in the lists, because no source gives their place or size: the power wires of "
        "the CANcoders, the CAN wires of the hub, the 120 ohm resistor at the end of each CAN bus, and the "
        "fuses. Leave room for them. Tie every wire down so that it cannot reach a wheel, a sharp edge or "
        "the way the battery comes out."
    )
    _number(base)
    circuits = [
        *base.circuits(),
        Circuit(feeds={"systemcore": []}, breaker_a=10, wire_awg=18),
        Circuit(feeds={"mast_radio": []}, breaker_a=10, wire_awg=18),
        Circuit(feeds={f"{c}/encoder": [] for c in ("fl", "fr", "bl", "br")}, breaker_a=10, wire_awg=18),
    ]
    return Design(base, season=season, circuits=circuits)


def _number(base: SwerveDrivetrain) -> None:
    """Shop numbers for the parts to cut, in the order of assembly. Equal parts share one."""
    numbers: dict[str, str] = {}
    for placed in base.parts():
        part = placed.part
        if isinstance(part, MadePart):
            part.part_id = numbers.setdefault(part.key, f"DMD-{len(numbers) + 1:03}")


# Wires ----------------------------------------------------------------------------------------------------


# The wires that only this robot has ------------------------------------------------------------------------


def _small_wires(base: SwerveDrivetrain, panel: Node, brain: Node) -> None:
    """Power for Systemcore and the radio, and the signal light's wire. The mast's go up beside it."""
    front, _ = crossmembers(base)
    to_brain, to_radio = hub_channel(base, panel, "left", -4.0), hub_channel(base, panel, "left", -3.4)
    level = where_in(base, to_brain)[2]
    socket, light = (brain[n].shifted(z=PLUG_TOP) for n in ("power_bridge", "rsl"))
    x, y, _ = where_in(base, socket)
    cable(
        base, socket, to_brain, gauge_awg=18, conductors=2, straight=inch(0.9),
        via=[point_in(x, y, level), point_in(x - 1.3, -4.0, level)], name="systemcore_power",
    )  # fmt: skip
    radio = base.nodes["mast_radio"]["power_in"]
    x, _, z = where_in(base, radio)
    beside = MAST_Y + 1.4
    cable(
        base, radio, to_radio, gauge_awg=18, conductors=2, name="radio_power",
        via=[
            point_in(x, beside, z - 2), point_in(front, beside, z - 3), point_in(front, beside, 6),
            point_in(front - 1.2, -3.4, level),
        ],
    )  # fmt: skip
    lamp = base.nodes["mast_light"]["terminals"]
    x, y, _ = where_in(base, light)
    lx, ly, _ = where_in(base, lamp)
    cable(
        base, light, lamp, gauge_awg=22, conductors=2,
        straight=inch(0.9), via=[point_in(x, y, 5), point_in(lx, ly, 7)], name="signal_light_wire",
    )  # fmt: skip


def _network_cable(base: SwerveDrivetrain, brain: Node) -> None:
    """From the radio's RIO socket, down the other side of the mast from its power wire, to Systemcore."""
    radio, socket = base.nodes["mast_radio"]["rio"], brain["ethernet"]
    x, _, z = where_in(base, radio)
    to_x, to_y, to_z = where_in(base, socket)
    beside = MAST_Y - 1.5
    node = cable(
        base, radio, socket, ready_made="c2g.cat6-slim-patch-cable", straight=RJ45_PLUG, name="network_cable",
        via=[point_in(x, beside, z - 3), point_in(x, beside, 6), point_in(to_x, to_y, to_z + 2.5)],
    )  # fmt: skip
    assert isinstance(node.item, Wire)
    base.notes.append(
        f"Network cable: {node.item.length():.0f} mm from the radio's RIO socket to Systemcore. The plugs "
        "are drawn as straight cable, because nobody publishes their length. Measure one before you make "
        "anything that closes over them."
    )


def _can_buses(base: SwerveDrivetrain, brain: Node) -> None:
    """Two buses: ``can_s1`` through the front modules and ``can_s0`` through the back ones.

    Both start at Systemcore and go from controller to CANcoder to controller in each module. They run above
    the power wires, so the two never meet. The SPARK Flex has thinner CAN wires of its own, 26 AWG. They are
    drawn as 22 AWG, the size of the wire between them.
    """
    front, back = crossmembers(base)
    lengths: list[str] = []

    def port(corner: str, job: str, side: int) -> Ref:
        return base.nodes[corner][f"{job}_leads"].shifted(x=side * CAN_BESIDE, y=CAN_ABOVE)

    def can(start: Ref, end: Ref, *via: Vec3, name: str) -> None:
        node = cable(
            base, start, end, gauge_awg=22, conductors=2, straight=inch(0.55), via=via, name=f"can_{name}"
        )
        assert isinstance(node.item, Wire)
        lengths.append(f"{name} {to_inch(node.item.length()):.0f} in")

    def from_systemcore(socket: str, end: Ref, *via: Vec3, name: str) -> None:
        x, y, _ = where_in(base, brain[socket])
        start = brain[socket].shifted(z=PLUG_TOP)
        can(start, end, point_in(x, y, 5.0), point_in(x, y - 2.8, 5.0), *via, name=name)

    from_systemcore("can_s1", port("fr", "drive", -1), point_in(front - 0.6, -10.6, 4.9), name="s1_to_fr")
    from_systemcore("can_s0", port("br", "steer", 1), point_in(back + 0.6, -10.6, 4.9), name="s0_to_br")
    right, left = point_in(front + 4.8, -4.6, 5.1), point_in(front + 4.8, 4.6, 5.1)
    can(port("fr", "steer", 1), port("fl", "drive", -1), right, left, name="fr_to_fl")
    behind = to_inch(-base.length / 2) + 2.0  # outside of the hub
    right, left = point_in(behind, -4.6, 5.1), point_in(behind, 4.6, 5.1)
    can(port("br", "drive", 1), port("bl", "steer", -1), right, left, name="br_to_bl")

    for corner in ("fl", "fr", "bl", "br"):
        out = base.nodes[corner]["encoder_leads"]
        # The encoder's wire takes the side of the controller that the bus has left free, and comes
        # down 0.33 in out from the steering axis there, or 0.13 in where the bus is outside of it.
        side, out_by = (-1, 0.13) if corner == "br" else (1, 0.33)
        way = [(-1.7, -0.12, 6.33), (out_by, -5.9, 6.33), (out_by, -5.9, 4.55)]
        way = [_in_module(base, corner, *p) for p in way]
        can(out.shifted(x=-3), port(corner, "drive", side), *way, name=f"{corner}_drive")
        side, out_by = (1, 0.13) if corner == "bl" else (-1, 0.33)
        way = [_in_module(base, corner, *p) for p in ((-5.9, out_by, 6.33), (-5.9, out_by, 4.55))]
        can(out.shifted(x=3), port(corner, "steer", side), *way, name=f"{corner}_steer")
    base.notes.append(
        f"CAN wires, 22 AWG twisted pair, with the wire of each SPARK Flex counted in: {', '.join(lengths)}. "
        "Put a 120 ohm resistor at the far end of each bus: at the fl steering controller and at the bl "
        "drive controller. Systemcore has one built in at its own end."
    )


def _in_module(base: SwerveDrivetrain, corner: str, x: float, y: float, z: float) -> Vec3:
    """A place that is the same in all four modules: inches from the steering axis of ``fl``, turned."""
    return base.locate(base.nodes[corner]).point(point_in(x, y, z))
