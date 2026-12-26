"""Power, breaker, hub and controller on the standard swerve drivetrain, with the main wires between them.

    from frccad.generators.drive_wiring import (
        battery_cables, hub_channel, motor_leads, power_panel, systemcore_on_pan,
    )

    panel = power_panel(base)              # one plate with plug, breaker and hub. base is a SwerveDrivetrain
    brain = systemcore_on_pan(base)        # on the belly pan, right of the middle
    battery_cables(base, panel)            # 6 AWG: battery, plug, breaker, hub
    motor_leads(base, panel)               # 12 AWG from the eight SPARK Flex, each to its own channel
    cable(base, my_port, hub_channel(base, panel, "left", -3.4), gauge_awg=18, conductors=2, name="mine")

This is one layout with the battery in the middle, so use the functions together.
``designs/demo_drivetrain.py`` and ``designs/demo_robot.py`` do, and each adds its own mast and small wires.
For another layout, use ``generators.electronics`` directly.

**Which frames it fits.** From 26.6 in long and 23.75 in wide, up to 36 in either way, square or not. A
shorter frame has no room for the battery along the robot. In a narrower one the modules stand where the
hub's wires come out. For a frame that is short and wide, make it long and narrow, and turn the whole
drivetrain by 90 degrees. ``docs/guides/integration.md`` has a table by the season's perimeter, and
``generators.drivetrain.largest_frame`` gives the size.

**Channels in use.** ``motor_leads`` takes these Y positions of the hub, in inches: 2.2, 2.55, 2.9, -2.2,
-2.55 and -4.6 on its ``"left"`` side, which looks forward, and 2.5 and -3.2 on its ``"right"`` side. In a
frame narrower than 27.5 in, the two on the right move to the middle with the modules. In one narrower than
26 in the hub moves to the left, by 1.1 in at most, and 2.9 and -4.6 move with it. On the left, -3 is free in
every frame.

All positions here are in inches on the robot: +X forward, +Y left, Z up from the floor.
"""

from __future__ import annotations

import math
from dataclasses import replace

from frccad.catalog.registry import component
from frccad.core.assembly import Node, Ref
from frccad.core.frames import Frame
from frccad.core.interfaces import Zone
from frccad.generators.drivetrain import BESIDE_BOLT, PANEL_FITS, STEP, SwerveDrivetrain
from frccad.generators.electronics import Spot, cable, electronics_plate, fasten_devices, point_in, where_in
from frccad.generators.fastening import fasten, rivet
from frccad.parts.electrical import PDH, BatteryConnector, MainBreaker, Systemcore, Wire
from frccad.units import inch, to_inch

CORNERS = ("fl", "fr", "bl", "br")
HUB_Y = -1.1  # middle of the hub: off centre, so that its battery cables have room to turn into it
BREAKER = (-2.45, 5.42)
PLUG = (2.64, 4.55)
BESIDE_TUBE = 1.96  # from a crossmember to the middle of the breaker, so that its nut goes on beside the tube
SYSTEMCORE = (-0.6, -8.2)
MAIN_Y = (5.36, 5.95)  # where the negative and the positive battery cable turn into the hub
LUG = (2.6, 0.9)  # X and Y of the battery's terminals from its middle (assumed: see battery_cables)
CONTACT = 0.345  # from the middle of an SB50 to each contact: a quarter of its width (estimated)
CAPTIVE = 450.0  # mm of power wire that comes on a SPARK Flex: power_wire in the catalog, from REV
TERMINAL = 7.5  # mm from the middle of the hub's battery input to each terminal: they are 15 mm apart


def _up(base: SwerveDrivetrain) -> float:
    """How far the panel moves to the left in a narrow frame, away from the back right module, in inches.

    A module's motor controller begins 7.43 in from the side of the frame, and the hub's wires need 4.46 in to
    each side of its middle.
    """
    return max(0.0, 7.43 + 4.46 - to_inch(base.width / 2) - HUB_Y)


def _out(base: SwerveDrivetrain) -> float:
    """How much further out the modules are than in a frame 27.5 in wide, in inches. Negative: further in."""
    return to_inch(base.width / 2) - 13.75


def _beside_bumper_screws(base: SwerveDrivetrain) -> tuple[float, float]:
    """The left and the right edge of the panel at the back rail, in inches.

    They leave the bumper screws there open from above, because a hand has to turn them in every match. In a
    narrow frame the screws are nearer to the middle.
    """
    back = [abs(y) for x, y, _ in base.bumper_screws if x < inch(2) - base.length / 2]
    free = to_inch(min(back) - BESIDE_BOLT) if back else math.inf
    return min(4.1, free), -min(4.4, free)


def crossmembers(base: SwerveDrivetrain) -> tuple[float, float]:
    """X of the middle of the front and of the back crossmember, in inches."""
    front, back = (base.interface(f"crossmember_{n}_top").frame.origin[0] for n in ("front", "back"))
    return to_inch(front), to_inch(back)


# What holds the devices -----------------------------------------------------------------------------------


def power_panel(base: SwerveDrivetrain) -> Node:
    """One plate on top of the frame that carries the plug, the breaker and the hub.

    It is an L. The long leg lies across both crossmembers, beside the battery. The hub is between the back
    crossmember and the back rail. The corners are cut away over a bumper screw and beside a module.
    """
    _refuse_small(base)
    x, y, _ = where_in(base, base.nodes["battery"]["mount"])
    if math.hypot(x, y) > 0.01:
        raise ValueError(
            f"this layout needs the battery in the middle of the frame, not at X = {x:.2f}, Y = {y:.2f} in, "
            "because its cables are worked out for there. Leave battery_at out, or lay a plate and cables of "
            "your own with generators.electronics"
        )
    front, back = crossmembers(base)
    up = _up(base)
    x, y, rail = back - 3.2, HUB_Y + up, to_inch(-base.length / 2)
    west, east, near, far = rail + 0.06, front + 0.52, back + 0.52, x - 2.6
    left, right = _beside_bumper_screws(base)
    high = max(left, y + 4.65)
    outline = [
        (far, y - 4.85), (back - 0.7, y - 4.85), (back - 0.7, -6.35), (near, -6.35), (near, 3.75 + up),
        (east, 3.75 + up), (east, 6.75 + up), (back - 0.52, 6.75 + up), (back - 0.52, high),
        *([(far, high), (far, left)] if high > left else []), (west, left), (west, right), (far, right),
    ]  # fmt: skip
    plate = electronics_plate(
        {
            "pdh": Spot(PDH(), inch(x), inch(y), turn=-90),
            "breaker": Spot(
                MainBreaker(), inch(max(BREAKER[0], back + BESIDE_TUBE)), inch(BREAKER[1] + up), turn=180
            ),
            "plug": Spot(BatteryConnector(mated=True), inch(PLUG[0]), inch(PLUG[1] + up)),
        },
        outline=[(inch(a), inch(b)) for a, b in outline],
        name="power panel",
    )
    fasten_devices(plate)
    node = base.add(plate, "power", at=Frame.at(z=base.interface("front_top").frame.origin[2]))
    rivets = {
        "back_rail": [(rail + 0.62, y) for y in (right + 0.5, -0.1, left - 0.5)],
        "crossmember_back": [(back, y) for y in (-5.8, 3.6 + up, 6.25 + up)],  # clear of the hub's wires
        "crossmember_front": [(front, y) for y in (5.6 + up, 6.25 + up)],
    }
    for name, places in rivets.items():
        points = [(inch(a), inch(b)) for a, b in places]
        rivet(base, node["top"], [base.nodes[name]], points=points, name=f"power_{name}")
    return node


def _refuse_small(base: SwerveDrivetrain) -> None:
    """Stop at a frame that the layout does not fit, and name the nearest one that it does."""
    shortest, narrowest = (to_inch(v) for v in PANEL_FITS)
    length, width = to_inch(base.length), to_inch(base.width)
    if length > shortest - 0.01 and width > narrowest - 0.01:
        return
    text = (
        f"the power panel does not fit a frame {length:g} in long and {width:g} in wide. It needs at least "
        f"{shortest:g} in of length, for the battery to lie along the robot, and {narrowest:g} in of width, "
        "for the hub between the modules. "
    )
    if width > shortest - 0.01 and length > narrowest - 0.01:
        raise ValueError(
            f"{text}A swerve drives the same in every direction, so make this one {width:g} in long and "
            f"{length:g} in wide, and turn all of it when you add it to the robot: "
            'robot.add(drive, "drive", at=Frame.identity().turned(90))'
        )
    long = math.ceil(shortest / STEP) * STEP  # a size to cut, in the steps of largest_frame()
    if length + width > long + narrowest - 0.01:
        long = min(max(length, long), length + width - narrowest)
        raise ValueError(
            f"{text}Make it {long:g} in long and {length + width - long:g} in wide, which has the same "
            "perimeter"
        )
    raise ValueError(
        f"{text}The smallest to use is {long:g} x {narrowest:g} in, or {2 * (long + narrowest):g} in all "
        "round. If the rules allow less, lay a plate and cables of your own with generators.electronics. "
        f"Behind the back crossmember there is room for the hub from {narrowest:g} in of width, at any "
        "length. In a short frame the battery lies across the robot: put the plug where both of its leads "
        "reach it, with 12 in at most"
    )


def systemcore_on_pan(base: SwerveDrivetrain) -> Node:
    """Flat on the belly pan, with its sockets up and its nuts under the robot.

    In a narrow frame it stands nearer to the battery, so that the bumper screw beside it can come out.
    """
    node, pan = base.add(Systemcore(), "systemcore"), base.nodes["pan"]
    y = SYSTEMCORE[1] - min(_out(base), 0.0)
    base.mount(node["mount"], pan["top"].shifted(inch(SYSTEMCORE[0]), inch(y)))
    fasten(base, node["mount"], [pan], head_on=node)
    return node


# Wires ----------------------------------------------------------------------------------------------------


def battery_cables(base: SwerveDrivetrain, panel: Node) -> None:
    """6 AWG from the battery to its plug, through the breaker, and to the hub.

    ``LUG`` puts both terminals at the front end of the battery, and that is not what EnerSys shows: layout 2
    in the data sheet of the NP18-12B has one at each end of a long side, without a dimension. From this
    plug, a lead to the far one needs about 13 in. That is a known fault of this layout, in every frame.
    """
    _, back = crossmembers(base)
    pair = panel["plug_cable"]
    positive, negative = pair.shifted(x=inch(CONTACT)), pair.shifted(x=-inch(CONTACT))
    cable(base, positive, panel["breaker_battery_stud"], gauge_awg=6, straight=10, name="plug_to_breaker")

    terminals = [panel["pdh_battery_input"].shifted(x=s * TERMINAL) for s in (1, -1)]
    outer, inner = sorted(terminals, key=lambda r: where_in(base, r)[0])
    (x_plus, _, z), (x_minus, _, _) = where_in(base, outer), where_in(base, inner)
    minus, plus = (y + _up(base) for y in MAIN_Y)
    cable(
        base, panel["breaker_load_stud"], outer, gauge_awg=6, straight=inch(0.45), name="breaker_to_hub",
        via=[point_in(back - 1.2, plus, z), point_in(x_plus, plus, z), point_in(x_plus, plus - 1.95, z)],
    )  # fmt: skip
    y = where_in(base, negative)[1]
    past = where_in(base, panel["breaker_load_stud"])[0] - 0.3  # beyond the end of the breaker
    cable(
        base, negative, inner, gauge_awg=6, name="negative_to_hub",
        via=[point_in(past, y, z), point_in(back - 1.2, minus, z), point_in(x_minus, minus, z)],
    )  # fmt: skip

    # The battery's own two leads come off with its half of the plug. WPILib allows 12 in each.
    size = component("anderson.sb50").get("mated_length")
    for name, side in (("positive", 1), ("negative", -1)):
        far = replace(pair, local=Frame.at(side * inch(CONTACT), 0, -size).flipped())
        place = point_in(LUG[0], side * LUG[1], 0.5)
        lug = replace(base.nodes["battery"]["terminals"], local=Frame.looking(place, "+X"))
        x, y, z = where_in(base, far)
        lead = cable(
            base, far, lug, gauge_awg=6, straight=inch(1.5), name=f"battery_{name}",
            via=[point_in(x + 3.25, y, z)], tags={"battery_lead", "removable"},
        )  # fmt: skip
        assert isinstance(lead.item, Wire)
        base.notes.append(
            f"Battery {name} lead: {to_inch(lead.item.length()):.1f} in of 6 AWG, and 12 in is the most. The "
            "place of the terminals on the battery is assumed. Measure it before you cut the lead."
        )
    base.notes.append(
        "Both terminals are drawn at one end of the battery. The data sheet of the NP18-12B shows one at "
        "each end of a long side, and then one lead is about 13 in long, which is too long. Lay the plug and "
        "both leads out on a real battery before you rivet the power panel down."
    )


def hub_channel(base: SwerveDrivetrain, panel: Node, side: str, y: float) -> Ref:
    """A place on the ``"left"`` or ``"right"`` side of the hub, at this Y on the robot, for one channel."""
    if side not in {"left", "right"}:
        raise ValueError(f'the hub has a "left" side, which looks forward, and a "right" side, not {side!r}')
    zone = panel[f"pdh_wires_{side}"]
    space = zone.interface.spec
    assert isinstance(space, Zone)
    middle, half = where_in(base, zone)[1], to_inch(space.size[0]) / 2
    if abs(y - middle) > half:
        raise ValueError(
            f"Y = {y:g} in is beyond the end of the hub, which reaches from Y = {middle - half:.2f} to "
            f"{middle + half:.2f} in. Channels in use are listed at the top of generators.drive_wiring"
        )
    return zone.shifted(x=inch(middle - y))


def motor_leads(base: SwerveDrivetrain, panel: Node) -> None:
    """A red and black pair of 12 AWG from every SPARK Flex to its own channel of the hub."""
    if bare := [
        f"{c}/{j}" for c in CORNERS for j in ("drive", "steer") if f"{c}_{j}_leads" not in base.exposed
    ]:
        raise ValueError(
            f"these leads start at a SPARK Flex on the back of its NEO Vortex, and there is none on "
            f"{', '.join(bare)}. For other motors, give each a SPARK MAX, for example on an "
            "electronics_plate(), and draw the leads from there with cable()"
        )
    front, back = crossmembers(base)
    level = where_in(base, hub_channel(base, panel, "left", 0))[2]
    ahead, over = front + 0.95, back + 0.38  # in front of one crossmember, and on top of the other
    behind = back - 3.2 - 2.22 - 1.0  # between the hub and the back rail
    up, out = _up(base), _out(base)
    ends, beside = to_inch(base.length / 2) - 2.925, min(out, 0.0)
    down = [(over, 6.4 + up, 5), (over, 4 + up, 5), (over, 2.9 + up, level)]  # over the battery's cables
    if out > up - 1.6:  # where there is room for a flat piece before it climbs
        down.insert(0, (over, 9.6 + out, 4.1))
    routes: dict[str, tuple[str, float, list[tuple[float, float, float]]]] = {
        # lead: (side of the hub, Y of its channel, the way there)
        "fl_drive": ("left", 2.2, [(ends, 2.2, 4.3)]),
        "fl_steer": ("left", 2.55, [(ahead, 8.5 + out, 2.5), (ahead, 2.55, 2.5), (ahead, 2.55, 4.35)]),
        "fr_steer": ("left", -2.2, [(ends, -2.2, 4.3)]),
        "fr_drive": ("left", -2.55, [(ahead, -9.6 - out, 4.1), (ahead, -2.55, 4.3)]),
        "bl_drive": ("left", 2.9 + up, down),
        "br_steer": ("left", -4.6 + up, [
            (over, -9.6 - out, 4.1), (over, -6.3 + up, 4.1), (over, -4.6 + up, level),
        ]),
        "bl_steer": ("right", 2.5 + beside, [(behind, 4.2 + out, 4.4), (behind, 2.5 + beside, level)]),
        "br_drive": ("right", -3.2 - beside, [(behind, -4.9 - beside, 4.4), (behind, -3.2 - beside, level)]),
    }  # fmt: skip
    short = []
    for name, (side, y, way) in routes.items():
        corner, _, job = name.partition("_")
        node = cable(
            base, base.nodes[corner][f"{job}_leads"], hub_channel(base, panel, side, y), gauge_awg=12,
            conductors=2, straight=inch(0.75), via=[point_in(*p) for p in way], name=f"{name}_power",
        )  # fmt: skip
        assert isinstance(node.item, Wire)
        if node.item.length() > CAPTIVE:
            short.append(f"{name} ({math.ceil(to_inch(node.item.length() - CAPTIVE))} in)")
    if short:
        base.notes.append(
            f"The SPARK Flex comes with {to_inch(CAPTIVE):.0f} in of power wire. These do not reach the hub, "
            f"so join on 12 AWG wire with proper connectors, at least as long as shown: {', '.join(short)}."
        )
