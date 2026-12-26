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

Not drawn, because no source says where they connect or how large they are: the power wires of the CANcoders,
the CAN wires of the hub, the resistor at the end of each bus, the fuses, and the cloth of the bumpers.

All positions here are in inches on the robot: +X forward, +Y left, Z up from the floor.
"""

from dataclasses import replace
from typing import Literal

from frccad.catalog.registry import component
from frccad.core.assembly import Node, Ref
from frccad.core.features import MadePart
from frccad.core.frames import Frame, Vec3
from frccad.design import Design
from frccad.generators.bumpers import BumperRules
from frccad.generators.drivetrain import SwerveDrivetrain, swerve_drivetrain
from frccad.generators.electronics import Spot, cable, electronics_plate, fasten_devices, radio_mast
from frccad.generators.fastening import fasten, rivet
from frccad.parts.electrical import PDH, BatteryConnector, MainBreaker, Systemcore, Wire
from frccad.parts.stock import RectTube
from frccad.rules import load_season
from frccad.rules.robot import Circuit
from frccad.units import inch, to_inch

SMALLEST = (27.0, 27.5)  # length and width that this layout fits in
HUB_Y = -1.1  # middle of the hub: off centre, so that its battery cables have room to turn into it
BREAKER = (-2.45, 5.42)
PLUG = (2.64, 4.55)
SYSTEMCORE = (-0.6, -8.2)
MAST_Y = -5.5
MAIN_Y = (5.36, 5.95)  # where the negative and the positive battery cable turn into the hub
LUG = (2.6, 0.9)  # X and Y of the battery's terminals from its middle (assumed: no drawing gives them)
CONTACT = 0.345  # from the middle of an SB50 to each contact: a quarter of its width (estimated)
CAPTIVE = 450.0  # mm of power wire that comes on a SPARK Flex: power_wire in the catalog, from REV
PLUG_TOP = 5.5  # mm from a Systemcore socket to the top of its rim. How far a plug stands above is unknown
RJ45_PLUG = inch(1.5)  # our allowance for a network plug and its boot: the maker does not publish it
# Where the CAN wires leave a SPARK Flex, in mm from its power wire. Assumed: no drawing shows them.
CAN_BESIDE, CAN_ABOVE = 3.0, 6.0
TERMINAL = 7.5  # mm from the middle of the hub's battery input to each terminal: they are 15 mm apart


def design(
    length: float = inch(27.5),
    width: float = inch(27.5),
    ratio: str = "L2",
    motor: Literal["rev.neo-vortex"] = "rev.neo-vortex",
    season: int = 2027,
) -> Design:
    """A swerve base that is ready to wire. Length runs front to back, width side to side, without bumpers.

    Until a season's manual is out, its bumpers are planning estimates and the boards are marked DO NOT CUT.
    """
    if length < inch(SMALLEST[0]) - 0.01 or width < inch(SMALLEST[1]) - 0.01:
        raise ValueError(
            f"this layout needs a frame at least {SMALLEST[0]} in long and {SMALLEST[1]} in wide, not "
            f"{to_inch(length):g} x {to_inch(width):g} in: the hub and its battery cables have to fit "
            "between the modules"
        )
    rules = BumperRules.from_season(load_season(season), allow_estimates=True)
    base = swerve_drivetrain(length=length, width=width, ratio=ratio, motor=motor, bumper_rules=rules)
    base.name = "demonstration drivetrain"
    front, back = (to_inch(base.interface(f"crossmember_{n}_top").frame.origin[0]) for n in ("front", "back"))

    panel = _power_panel(base, front, back)
    brain = _systemcore(base)
    rail = base.nodes["crossmember_front"]
    assert isinstance(rail.item, RectTube)
    # The radio's maker wants 12 in between it and other things. The top of a module is the nearest.
    radio_mast(base, rail, at=rail.item.length / 2 - inch(MAST_Y), radio_from=inch(15.1), front="+X")

    _battery_cables(base, panel, back)
    _motor_leads(base, panel, front, back)
    _small_wires(base, panel, brain, front)
    _network_cable(base, brain)
    _can_buses(base, brain, front, back)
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


def _at(x: float, y: float, z: float) -> Vec3:
    return inch(x), inch(y), inch(z)


def _where(base: SwerveDrivetrain, ref: Ref) -> Vec3:
    """Where a port is on the robot, in inches."""
    x, y, z = (base.locate(ref.node) @ ref.frame).origin
    return to_inch(x), to_inch(y), to_inch(z)


# What holds the devices -----------------------------------------------------------------------------------


def _power_panel(base: SwerveDrivetrain, front: float, back: float) -> Node:
    """One plate on top of the frame that carries the plug, the breaker and the hub.

    It is an L. The long leg lies across both crossmembers, beside the battery. The hub is between the back
    crossmember and the back rail. The corners are cut away over a bumper screw and beside a module.
    """
    x, rail = back - 3.2, to_inch(-base.length / 2)
    west, east, near, far = rail + 0.06, front + 0.52, back + 0.52, x - 2.6
    outline = [
        (far, HUB_Y - 4.85), (back - 0.7, HUB_Y - 4.85), (back - 0.7, -6.35), (near, -6.35), (near, 3.75),
        (east, 3.75), (east, 6.75), (back - 0.52, 6.75), (back - 0.52, 4.1), (west, 4.1), (west, -4.4),
        (far, -4.4),
    ]  # fmt: skip
    plate = electronics_plate(
        {
            "pdh": Spot(PDH(), inch(x), inch(HUB_Y), turn=-90),
            "breaker": Spot(MainBreaker(), inch(BREAKER[0]), inch(BREAKER[1]), turn=180),
            "plug": Spot(BatteryConnector(mated=True), inch(PLUG[0]), inch(PLUG[1])),
        },
        outline=[(inch(a), inch(b)) for a, b in outline],
        name="power panel",
    )
    fasten_devices(plate)
    node = base.add(plate, "power", at=Frame.at(z=base.interface("front_top").frame.origin[2]))
    rivets = {
        "back_rail": [(rail + 0.62, y) for y in (-3.9, -0.1, 3.6)],
        "crossmember_back": [(back, y) for y in (-5.8, 3.6, 6.25)],  # clear of the hub's wires
        "crossmember_front": [(front, y) for y in (5.6, 6.25)],
    }
    for name, places in rivets.items():
        points = [(inch(a), inch(b)) for a, b in places]
        rivet(base, node["top"], [base.nodes[name]], points=points, name=f"power_{name}")
    return node


def _systemcore(base: SwerveDrivetrain) -> Node:
    """Flat on the belly pan, with its sockets up and its nuts under the robot."""
    node, pan = base.add(Systemcore(), "systemcore"), base.nodes["pan"]
    base.mount(node["mount"], pan["top"].shifted(inch(SYSTEMCORE[0]), inch(SYSTEMCORE[1])))
    fasten(base, node["mount"], [pan], head_on=node)
    return node


# Wires ----------------------------------------------------------------------------------------------------


def _battery_cables(base: SwerveDrivetrain, panel: Node, back: float) -> None:
    """6 AWG from the battery to its plug, through the breaker, and to the hub."""
    pair = panel["plug_cable"]
    positive, negative = pair.shifted(x=inch(CONTACT)), pair.shifted(x=-inch(CONTACT))
    cable(base, positive, panel["breaker_battery_stud"], gauge_awg=6, straight=10, name="plug_to_breaker")

    terminals = [panel["pdh_battery_input"].shifted(x=s * TERMINAL) for s in (1, -1)]
    outer, inner = sorted(terminals, key=lambda r: _where(base, r)[0])
    (x_plus, _, z), (x_minus, _, _) = _where(base, outer), _where(base, inner)
    minus, plus = MAIN_Y
    cable(
        base, panel["breaker_load_stud"], outer, gauge_awg=6, straight=inch(0.45), name="breaker_to_hub",
        via=[_at(back - 1.2, plus, z), _at(x_plus, plus, z), _at(x_plus, plus - 1.95, z)],
    )  # fmt: skip
    y = _where(base, negative)[1]
    past = _where(base, panel["breaker_load_stud"])[0] - 0.3  # beyond the end of the breaker
    cable(
        base, negative, inner, gauge_awg=6, name="negative_to_hub",
        via=[_at(past, y, z), _at(back - 1.2, minus, z), _at(x_minus, minus, z)],
    )  # fmt: skip

    # The battery's own two leads come off with its half of the plug. WPILib allows 12 in each.
    size = component("anderson.sb50").get("mated_length")
    for name, side in (("positive", 1), ("negative", -1)):
        far = replace(pair, local=Frame.at(side * inch(CONTACT), 0, -size).flipped())
        place = _at(LUG[0], side * LUG[1], 0.5)
        lug = replace(base.nodes["battery"]["terminals"], local=Frame.looking(place, "+X"))
        x, y, z = _where(base, far)
        lead = cable(
            base, far, lug, gauge_awg=6, straight=inch(1.5), name=f"battery_{name}",
            via=[_at(x + 3.25, y, z)], tags={"battery_lead", "removable"},
        )  # fmt: skip
        assert isinstance(lead.item, Wire)
        base.notes.append(
            f"Battery {name} lead: {to_inch(lead.item.length()):.1f} in of 6 AWG, and 12 in is the most. The "
            "place of the terminals on the battery is assumed. Measure it before you cut the lead."
        )


def _channel(base: SwerveDrivetrain, panel: Node, side: str, y: float) -> Ref:
    """A place on one long side of the hub, at this Y on the robot."""
    zone = panel[f"pdh_wires_{side}"]
    return zone.shifted(x=inch(_where(base, zone)[1] - y))


def _motor_leads(base: SwerveDrivetrain, panel: Node, front: float, back: float) -> None:
    """A red and black pair of 12 AWG from every SPARK Flex to its own channel of the hub."""
    level = _where(base, _channel(base, panel, "left", 0))[2]
    ahead, over = front + 0.95, back + 0.38  # in front of one crossmember, and on top of the other
    behind = back - 3.2 - 2.22 - 1.0  # between the hub and the back rail
    routes: dict[str, tuple[str, float, list[tuple[float, float, float]]]] = {
        # lead: (side of the hub, Y of its channel, the way there)
        "fl_drive": ("left", 2.2, [(10.7, 2.2, 4.3)]),
        "fl_steer": ("left", 2.55, [(ahead, 8.5, 2.5), (ahead, 2.55, 2.5), (ahead, 2.55, 4.35)]),
        "fr_steer": ("left", -2.2, [(10.7, -2.2, 4.3)]),
        "fr_drive": ("left", -2.55, [(ahead, -9.6, 4.1), (ahead, -2.55, 4.3)]),
        "bl_drive": ("left", 2.9, [(over, 9.6, 4.1), (over, 6.4, 5), (over, 4, 5), (over, 2.9, level)]),
        "br_steer": ("left", -4.6, [(over, -9.6, 4.1), (over, -6.3, 4.1), (over, -4.6, level)]),
        "bl_steer": ("right", 2.5, [(behind, 4.2, 4.4), (behind, 2.5, level)]),
        "br_drive": ("right", -3.2, [(behind, -4.9, 4.4), (behind, -3.2, level)]),
    }
    short = []
    for name, (side, y, way) in routes.items():
        corner, _, job = name.partition("_")
        node = cable(
            base, base.nodes[corner][f"{job}_leads"], _channel(base, panel, side, y), gauge_awg=12,
            conductors=2, straight=inch(0.75), via=[_at(*p) for p in way], name=f"{name}_power",
        )  # fmt: skip
        assert isinstance(node.item, Wire)
        if node.item.length() > CAPTIVE:
            short.append(f"{name} ({to_inch(node.item.length() - CAPTIVE):.0f} in)")
    if short:
        base.notes.append(
            f"The SPARK Flex comes with {to_inch(CAPTIVE):.0f} in of power wire. These do not reach the hub, "
            f"so join on 12 AWG wire with proper connectors, at least as long as shown: {', '.join(short)}."
        )


def _small_wires(base: SwerveDrivetrain, panel: Node, brain: Node, front: float) -> None:
    """Power for Systemcore and the radio, and the signal light's wire. The mast's go up beside it."""
    to_brain, to_radio = _channel(base, panel, "left", -4.0), _channel(base, panel, "left", -3.4)
    level = _where(base, to_brain)[2]
    socket, light = (brain[n].shifted(z=PLUG_TOP) for n in ("power_bridge", "rsl"))
    x, y, _ = _where(base, socket)
    cable(
        base, socket, to_brain, gauge_awg=18, conductors=2, straight=inch(0.9),
        via=[_at(x, y, level), _at(x - 1.3, -4.0, level)], name="systemcore_power",
    )  # fmt: skip
    radio = base.nodes["mast_radio"]["power_in"]
    x, _, z = _where(base, radio)
    beside = MAST_Y + 1.4
    cable(
        base, radio, to_radio, gauge_awg=18, conductors=2, name="radio_power",
        via=[
            _at(x, beside, z - 2), _at(front, beside, z - 3), _at(front, beside, 6),
            _at(front - 1.2, -3.4, level),
        ],
    )  # fmt: skip
    lamp = base.nodes["mast_light"]["terminals"]
    x, y, _ = _where(base, light)
    lx, ly, _ = _where(base, lamp)
    cable(
        base, light, lamp, gauge_awg=22, conductors=2,
        straight=inch(0.9), via=[_at(x, y, 5), _at(lx, ly, 7)], name="signal_light_wire",
    )  # fmt: skip


def _network_cable(base: SwerveDrivetrain, brain: Node) -> None:
    """From the radio's RIO socket, down the other side of the mast from its power wire, to Systemcore."""
    radio, socket = base.nodes["mast_radio"]["rio"], brain["ethernet"]
    x, _, z = _where(base, radio)
    to_x, to_y, to_z = _where(base, socket)
    beside = MAST_Y - 1.5
    node = cable(
        base, radio, socket, ready_made="c2g.cat6-slim-patch-cable", straight=RJ45_PLUG, name="network_cable",
        via=[_at(x, beside, z - 3), _at(x, beside, 6), _at(to_x, to_y, to_z + 2.5)],
    )  # fmt: skip
    assert isinstance(node.item, Wire)
    base.notes.append(
        f"Network cable: {node.item.length():.0f} mm from the radio's RIO socket to Systemcore. The plugs "
        "are drawn as straight cable, because nobody publishes their length. Measure one before you make "
        "anything that closes over them."
    )


def _can_buses(base: SwerveDrivetrain, brain: Node, front: float, back: float) -> None:
    """Two buses: ``can_s1`` through the front modules and ``can_s0`` through the back ones.

    Both start at Systemcore and go from controller to CANcoder to controller in each module. They run above
    the power wires, so the two never meet. The SPARK Flex has thinner CAN wires of its own, 26 AWG. They are
    drawn as 22 AWG, the size of the wire between them.
    """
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
        x, y, _ = _where(base, brain[socket])
        start = brain[socket].shifted(z=PLUG_TOP)
        can(start, end, _at(x, y, 5.0), _at(x, y - 2.8, 5.0), *via, name=name)

    from_systemcore("can_s1", port("fr", "drive", -1), _at(front - 0.6, -10.6, 4.9), name="s1_to_fr")
    from_systemcore("can_s0", port("br", "steer", 1), _at(back + 0.6, -10.6, 4.9), name="s0_to_br")
    right, left = _at(front + 4.8, -4.6, 5.1), _at(front + 4.8, 4.6, 5.1)
    can(port("fr", "steer", 1), port("fl", "drive", -1), right, left, name="fr_to_fl")
    behind = to_inch(-base.length / 2) + 2.0  # outside of the hub
    right, left = _at(behind, -4.6, 5.1), _at(behind, 4.6, 5.1)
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
    return base.locate(base.nodes[corner]).point(_at(x, y, z))
