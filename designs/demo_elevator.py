"""Demonstration D: a two-stage cascade elevator that lifts a tray with one 2026 FUEL ball in it.

Robot axes: the middle of the elevator's tubes is x = 0 and the floor is z = 0.
"""

import math
from dataclasses import replace

from frccad.core.assembly import Assembly
from frccad.core.frames import Frame
from frccad.design import Design
from frccad.generators.elevator import Lift, elevator
from frccad.generators.fastening import fasten
from frccad.generators.structure import gusset_joint
from frccad.inventory import availability
from frccad.parts.gussets import TubePlug
from frccad.parts.stock import Plate, RectTube
from frccad.rules.field import game_piece
from frccad.rules.robot import Circuit
from frccad.units import inch

THICK = inch(0.25)
RAIL = inch(3)  # middle of the frame tubes above the floor
BEHIND, AHEAD = inch(21), inch(7)  # the frame's ends, from the middle of the elevator
LEGS = inch(2)  # the uprights go on this far below the elevator, to bolt them to the frame
PROP = 460.0  # mm: the props meet the rails this far behind the uprights
ARM = inch(8)
WINDOW = 100.0  # mm across the flats of the hole that the ball sits in


def design(
    width: float = inch(20), travel: float = 1000, seconds: float = 1.2, carried_kg: float = 5
) -> Design:
    """``carried_kg`` allows for a real gripper. The tray and the ball weigh less."""
    robot = Assembly("elevator demo")
    top = RAIL + inch(1)
    lift = elevator(
        robot, width=width, travel=travel, carried_kg=carried_kg, seconds=seconds, legs=LEGS,
        motors=["rev.neo-vortex"], availability=availability, at=Frame.at(z=top),
    )  # fmt: skip
    _frame(robot, lift, width)

    low, high = lift.carriage["bottom_front"], lift.carriage["top_front"]
    apart = high.frame.origin[2] - low.frame.origin[2]
    tray = robot.add(_tray(apart), "tray")
    robot.mount(tray["rear"], low.shifted(y=apart / 2))
    points = [(x, y) for x in (-inch(3.3), inch(3.3)) for y in (-apart / 2, apart / 2)]
    fasten(robot, tray["front"], [lift.carriage], points=points, crush="sleeve", reason="tray")

    robot.configure("starting", elevator=0)
    robot.configure("halfway", elevator=lift.joint.upper / 2)
    robot.configure("extended", elevator=lift.joint.upper)
    motor = "elevator_fixed/drive_gearbox/motor"
    wiring = [Circuit(feeds={f"{motor}/controller": [f"{motor}/motor"]}, breaker_a=40, wire_awg=12)]
    return Design(robot, circuits=wiring)


def _frame(robot: Assembly, lift: Lift, width: float) -> None:
    """Two rails under the uprights, two crossmembers, a foot plate on each side and two props behind."""
    long, half = BEHIND + AHEAD, inch(0.5)
    rail = RectTube(length=long, name="Right rail", part_id="DMD-001")
    cross = RectTube(length=width - inch(2), name="Crossmember", part_id="DMD-002")
    right = robot.add(rail, "right_rail", at=Frame.at(-BEHIND, half - width / 2, RAIL))
    other = replace(rail, name="Left rail", part_id="DMD-009", holes=[])
    left = robot.add(other, "left_rail", at=Frame.at(AHEAD, width / 2 - half, RAIL).turned(180))
    for name, at in (("rear_cross", half), ("front_cross", long - half)):
        tube = robot.add(cross, name)
        gusset_joint(robot, right, tube, at=at)
        gusset_joint(robot, left, tube, at=long - at, end="end")

    foot = Plate(
        thickness=THICK, size=(inch(2), inch(3.9)), material="6061-T6", name="Foot plate", part_id="DMD-003"
    )
    pad = Plate(
        thickness=THICK, size=(inch(2), inch(2)), material="6061-T6", name="Prop pad", part_id="DMD-008"
    )
    # The props bolt to the elevator's side plates, which stand out as far as the pads do from the rails.
    x, _, z = robot.locate(lift.fixed).point(lift.fixed["right_prop"].frame.origin)
    run, rise = x + PROP, z - RAIL
    length = math.hypot(run, rise)
    prop = RectTube(length=length + inch(2), height=inch(1), name="Prop", part_id="DMD-004")
    ends = [(d * run / length, d * rise / length) for d in (-half, half)]
    for side, tube, at in (("right", right, BEHIND), ("left", left, AHEAD)):
        upright, way = lift.fixed[f"{side}_side"], 1 if side == "right" else -1
        plates = []
        for face, where, above in (("right", "outer", inch(1)), ("left", "inner", -inch(1))):
            plates.append(robot.add(foot, f"{side}_{where}_foot"))
            robot.mount(plates[-1]["bottom"], tube[face].shifted(x=at, y=above))
        outer, inner = plates
        low = [(x, y) for x in (-half, half) for y in (-inch(1.45), -half)]
        fasten(robot, outer["top"], [tube, inner], points=low, crush="sleeve", reason="foot")
        high = [(x, y) for x in (half, inch(1.45)) for y in (-half, half)]
        fasten(robot, upright, plates, points=high, head_on=outer, crush="sleeve", reason="foot")

        spacer, node = robot.add(pad, f"{side}_pad"), robot.add(prop, f"{side}_prop")
        under, over = (
            ("bottom", "top") if way > 0 else ("top", "bottom")
        )  # so that both pads are drilled alike
        robot.mount(spacer[under], tube["right"].shifted(x=at - way * PROP))
        turn = math.degrees(math.atan2(rise, way * run))
        robot.mount(node["left"].shifted(x=inch(1)), spacer[over], turn=turn)
        robot.mount(node["left"].shifted(x=length + inch(1)), lift.fixed[f"{side}_prop"], turn=way * turn)
        spots = [(half, 0), (3 * half, 0)]
        fasten(robot, node["right"], [spacer, tube], points=spots, crush="sleeve", reason="prop")
        points = [(x, way * y) for x, y in ends]
        fasten(
            robot, lift.fixed[f"{side}_prop"], [node], points=points, head_on=node, crush="sleeve",
            reason="prop",
        )  # fmt: skip


def _tray(apart: float) -> Assembly:
    """A plate for the front of the carriage with two arms, and on them a shelf that the ball sits in.

    ``apart`` is the distance between the carriage's cross tubes. The plate's middle is on the origin.
    """
    tray = Assembly("tray")
    wide, tall, notch = inch(3.75), apart / 2 + inch(0.75), inch(1)  # the notch clears the chain tab's nuts
    outline = (
        (-wide, -tall), (-notch, -tall), (-notch, -apart / 2 + notch), (notch, -apart / 2 + notch),
        (notch, -tall), (wide, -tall), (wide, tall), (-wide, tall),
    )  # fmt: skip
    back = tray.add(
        Plate(thickness=inch(0.125), outline=outline, name="Tray back", part_id="DMD-005"), "back",
        at=Frame.looking((0, 0, 0), "+X", "+Y"),
    )  # fmt: skip
    arm = RectTube(length=ARM, name="Tray arm", part_id="DMD-006")
    shelf = tray.add(
        Plate(thickness=THICK, size=(ARM, inch(7)), material="polycarbonate", name="Tray shelf",
              part_id="DMD-007", cutouts=(_octagon(WINDOW),)), "shelf",
    )  # fmt: skip
    arms = []
    for label, y in (("right", -inch(3)), ("left", inch(3))):
        node = tray.add(arm, f"{label}_arm")
        tray.mount(node["start"], back["top"].shifted(x=y))
        plug = tray.add(TubePlug.for_tube(arm), f"{label}_plug")
        tray.mount(plug["flush"], node["start"], contact="clear", note="level with the tube's end")
        fasten(tray, plug["left"], [node], only=[0, 2], head="button", reason="tube plug")
        fasten(tray, plug["mount"], [back], reason="tray arm")
        tray.mount(shelf["bottom"].shifted(y=-y), node["top"].shifted(x=ARM / 2))
        arms.append(node)
    corners = [(x, y) for x in (-inch(3), inch(3)) for y in (-inch(3), inch(3))]
    fasten(tray, shelf["top"], arms, points=corners, crush="sleeve", reason="tray shelf")

    ball = game_piece(2026, "FUEL")
    radius = ball.value("diameter").require("diameter", "FUEL") / 2
    x, y, z = tray.locate(shelf).point((0, 0, THICK))
    tray.add(ball, "fuel", at=Frame.at(x, y, z + math.sqrt(radius**2 - (WINDOW / 2) ** 2)))
    tray.expose("rear", back["bottom"])
    tray.expose("front", back["top"])
    return tray


def _octagon(across: float) -> tuple[tuple[float, float], ...]:
    corner = across / 2 / math.cos(math.pi / 8)
    return tuple(
        (corner * math.cos(a), corner * math.sin(a)) for a in (math.pi * (k + 0.5) / 4 for k in range(8))
    )
