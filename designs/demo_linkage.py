"""Demonstration: a four-bar linkage that carries a ball over the bumper, and a climber's winch.

``design`` takes a ball from a low tray inside the frame, leans the tray back so that it keeps the ball
while it rises, and tips it forward at the top so that the ball rolls out in front of the bumper::

    uv run frc-cad validate demo_linkage
    uv run frc-cad validate demo_linkage:winch

Robot axes: the front of the frame is x = 0 and the floor is z = 0. The ball is 2026 FUEL.
"""

import cmath
import math

from frccad.core.assembly import Assembly, Joint, Node
from frccad.core.frames import Frame
from frccad.design import Design
from frccad.generators.electronics import cradle
from frccad.generators.fastening import fasten, mount_and_fasten
from frccad.generators.linkage import (
    FourBar,
    Linkage,
    bars,
    drive_linkage,
    expose_corners,
    linkage,
    plan_linkage_drive,
    room,
)
from frccad.generators.pivots import stop_block
from frccad.generators.structure import brace, gusset_joint
from frccad.generators.winch import plan_winch
from frccad.inventory import availability
from frccad.parts.controllers import SparkMax
from frccad.parts.stock import Plate, RectTube
from frccad.rules.field import game_piece
from frccad.rules.robot import Circuit
from frccad.units import inch

THICK = inch(0.25)
RAIL = inch(3)  # middle of the frame tubes above the floor

# The linkage, found by a search over its corners. The coupler and the rocker never come closer to being in
# line than 45 degrees, and the bars pass each other's axles with room to spare.
PIVOT = (-335.0, 485.0)  # x and z of the crank's axis
CRANK, START, TRAVEL = 335.0, -73.0, 95.0  # its length, and in degrees where it points and how far it turns
PIN = cmath.rect(CRANK, math.radians(START))
TOP = (56.0, 137.0)  # the rocker's pin from the crank's
FOUR = FourBar(
    rocker_pivot=(-6, 192), crank_pin=(PIN.real, PIN.imag), rocker_pin=(PIN.real + TOP[0], PIN.imag + TOP[1])
)
CRANK_WIDTH, ROCKER_WIDTH = 70.0, 50.0

# The tray in its own coordinates: the crank's pin is the origin, and with the tray down x is forward and y
# up.
SIDE = ((-26, -52), (196, -34), (196, 22), (92, 154), (66, 164), (29, 162), (-26, 20))
LEAN = 5.0  # degrees that the floor leans back
DROP = 18.0  # from the crank's pin to the floor, so that the axle passes over it
FLOOR = 88.0  # the middle of the floor, measured along it from below that pin
BALL = 111.0  # the middle of the ball, which rests against the axle through the rocker's pin


def design(width: float = 170.0, seconds: float = 2.0) -> Design:
    """``width`` is the clear width between the tray's sides. ``seconds`` is the time for the whole lift."""
    over = width + 2 * THICK
    apart = room(room(over) + 2 * THICK, driven=True)
    robot = Assembly("linkage demo")
    left, right = _stand(robot, apart)
    made = _hang(robot, left, right, robot.add(_tray(over), "tray"), over)
    masses, _ = made.weigh(robot)  # the ball too
    drive = plan_linkage_drive(
        FOUR, masses, 0, TRAVEL, seconds=seconds, motor_at=(-75, -150), motors=["rev.neo-vortex"],
        availability=availability,
    )  # fmt: skip
    drive_linkage(robot, made, drive, cam=-1, name="lift_drive")
    robot.configure("down", lift=0)
    robot.configure("half", lift=TRAVEL / 2)
    robot.configure("up", lift=TRAVEL)
    return Design(robot, circuits=[_circuit("lift_drive_gearbox/motor")])


def _circuit(motor: str) -> Circuit:
    return Circuit(feeds={f"{motor}/controller": [f"{motor}/motor"]}, breaker_a=40, wire_awg=12)


def _hang(robot: Assembly, left: Node, right: Node, tray: Node, over: float) -> Linkage:
    outer = room(over) + 2 * THICK
    crank = bars(
        FOUR.crank, over=outer, width=CRANK_WIDTH, end=39, name="Crank", part_ids=("DME-001", "DME-002")
    )
    rocker = bars(FOUR.rocker, over=outer, width=ROCKER_WIDTH, name="Rocker", part_ids=("DME-003", "DME-004"))
    made = linkage(
        robot, FOUR, start=left["top"], end=right["bottom"], crank=robot.add(crank, "crank"), coupler=tray,
        rocker=robot.add(rocker, "rocker"), joint=Joint("lift", "revolute", 0, TRAVEL),
    )  # fmt: skip
    # The crank lands on a block at the bottom. At the top the rocker does, because every place that would
    # stop the crank is one that the rocker has to pass on its way up.
    pin, pivot = complex(*FOUR.rocker_pin), complex(*FOUR.rocker_pivot)
    points, top = math.degrees(cmath.phase(pin - pivot)), FOUR.at(TRAVEL + 4).rocker
    for name, bar, way, angle, along, edge in (
        ("down_stop", made.crank, START, -1.5, 170, -CRANK_WIDTH / 2),
        ("up_stop", made.rocker, points, top, 85, ROCKER_WIDTH / 2),
    ):
        spot = complex(along, edge) * cmath.rect(1, math.radians(way))
        facing = way + math.copysign(90, edge)
        stop_block(robot, bar, angle=angle, edge=(spot.real, spot.imag), facing=facing, name=name)
    return made


def _tray(over: float) -> Assembly:
    """Two side plates with a floor between them that carries the ball."""
    tray = Assembly("tray")

    def side(name: str, number: str, z: float) -> Node:
        plate = Plate(thickness=THICK, outline=SIDE, material="polycarbonate", name=name, part_id=number)
        return tray.add(plate, name.rsplit(maxsplit=1)[-1], at=Frame.at(z=z))

    start, end = side("Tray side start", "DME-005", 0), side("Tray side end", "DME-006", over - THICK)
    expose_corners(tray, start["bottom"], end["top"], TOP)

    along, up = cmath.rect(1, math.radians(LEAN)), cmath.rect(1, math.radians(LEAN + 90))

    def lying(s: float, height: float) -> Frame:
        """A place ``height`` over the floor and ``s`` along it. Its x is forward and its z up."""
        spot = s * along + (height - DROP) * up
        middle = (spot.real, spot.imag, over / 2)
        return Frame.looking(middle, (up.real, up.imag, 0), (along.real, along.imag, 0))

    thin, across = inch(0.125), over - 2 * THICK - 56  # narrow enough to clear the screws in the tubes' ends
    floor = tray.add(
        Plate(thickness=thin, size=(214, across), material="polycarbonate", name="Tray floor",
              part_id="DME-007"), "floor", at=lying(FLOOR, -thin),
    )  # fmt: skip
    for name, s in (("rear_cross", 8.0), ("front_cross", 160.0)):
        x, y, _ = lying(s, -thin - inch(0.5)).origin
        tube = brace(tray, start["top"].shifted(x=x, y=y), end["bottom"], turn=90 + LEAN, name=name)
        points = [(s - FLOOR, sign * (across / 2 - 15)) for sign in (-1, 1)]
        fasten(tray, floor["top"], [tube], points=points, crush="sleeve", reason="tray floor")
    ball = game_piece(2026, "FUEL")
    radius = ball.value("diameter").require("diameter", "FUEL") / 2
    tray.add(ball, "ball", at=lying(BALL, radius + 0.5))
    return tray


def _stand(robot: Assembly, apart: float) -> tuple[Node, Node]:
    """Two uprights outside a small tube frame. Their x is forward and their y up, from the crank's axis."""
    long, half = -2 * PIVOT[0], inch(0.5)  # with the uprights halfway along, both rails are one part
    rail = RectTube(length=long, name="Rail", part_id="DME-008")
    cross = RectTube(length=apart - inch(2), name="Crossmember", part_id="DME-009")
    right_rail = robot.add(rail, "right_rail", at=Frame.at(-long, half - apart / 2, RAIL))
    left_rail = robot.add(rail, "left_rail", at=Frame.at(0, apart / 2 - half, RAIL).turned(180))
    for name, at in (("rear_cross", half), ("front_cross", long - half)):
        tube = robot.add(cross, name)
        gusset_joint(robot, right_rail, tube, at=at)
        gusset_joint(robot, left_rail, tube, at=long - at, end="end")

    foot = RAIL - inch(1) - PIVOT[1]
    outline = (
        (-150, foot), (110, foot), (75, -250), (75, 150), (108, 215), (108, 261), (20, 261), (-110, 200),
        (-150, 100),
    )  # fmt: skip

    def upright(name: str, number: str, y: float, tube: Node, face: str) -> Node:
        plate = Plate(thickness=THICK, outline=outline, material="polycarbonate", name=name, part_id=number)
        at = Frame.looking((PIVOT[0], y, PIVOT[1]), "-Y", "+X")
        node = robot.add(plate, name.lower().replace(" ", "_"), at=at)
        across = (RAIL - PIVOT[1]) * (1 if face == "top" else -1)  # a bottom face has its y the other way
        points = [(x, across) for x in (-90, 0, 90)]
        fasten(robot, node[face], [tube], points=points, crush="sleeve", reason="upright")
        return node

    left = upright("Left upright", "DME-010", apart / 2 + THICK, left_rail, "bottom")
    right = upright("Right upright", "DME-011", -apart / 2, right_rail, "top")
    brace(robot, left["top"].shifted(x=-85, y=110), right["bottom"], name="top_cross")
    return left, right


# The winch ------------------------------------------------------------------------------------------------

APART = 150.0  # between the winch's plates: the gussets on the tubes below them need the room
AXIS = 158.0  # height of the drum's axis over the floor
LEFT = 100.0  # rope left between the drum's axis and the hook when the robot is all the way up


def winch(
    mass_kg: float = 55.0, travel: float = 500.0, seconds: float = 3.0, drawn_in: float = 0.0
) -> Design:
    """A climber's winch that lifts the robot by a hook overhead, and holds it with the robot off.

    ``travel`` is how far it lifts ``mass_kg``. ``drawn_in`` is how much of that is done in the drawing.
    """
    plan = plan_winch(mass_kg=mass_kg, travel=travel, seconds=seconds)
    robot = Assembly("winch demo")
    long, half = 380.0, inch(0.5)
    cross = RectTube(length=500, name="Frame tube", part_id="DMF-001")
    front = robot.add(cross, "front_tube", at=Frame.at(long / 2 + half, -250, RAIL).turned(90))
    back = robot.add(cross, "back_tube", at=Frame.at(-long / 2 - half, 250, RAIL).turned(-90))
    rail = RectTube(length=long, name="Winch rail", part_id="DMF-002")
    sides = {}
    for name, sign in (("right", -1), ("left", 1)):
        sides[name] = robot.add(rail, f"{name}_rail")
        off = sign * (APART / 2 - half)
        gusset_joint(robot, back, sides[name], at=250 - off)
        gusset_joint(robot, front, sides[name], at=250 + off, end="end")

    foot = RAIL - inch(1) - AXIS
    outline = ((-90, foot), (90, foot), (90, 45), (-90, 45))

    def plate(name: str, number: str, y: float, face: str) -> Node:
        part = Plate(thickness=THICK, outline=outline, material="polycarbonate", name=name, part_id=number)
        node = robot.add(part, name.lower().replace(" ", "_"), at=Frame.looking((0, y, AXIS), "-Y", "+X"))
        height = (RAIL - AXIS) * (1 if face == "top" else -1)
        points = [(x, height) for x in (-70, 70)]
        below = sides[name.split(maxsplit=1)[0].lower()]
        fasten(robot, node[face], [below], points=points, crush="sleeve", reason="winch plate")
        return node

    right = plate("Right winch plate", "DMF-003", -APART / 2, "top")
    left = plate("Left winch plate", "DMF-004", APART / 2 + THICK, "bottom")
    for name, x in (("rear_brace", -62), ("front_brace", 62)):
        # The y of a bottom face points down.
        brace(robot, right["bottom"].shifted(x=x, y=-10), left["top"], name=name)
    straight_up = plan.drum.diameter_at(1) / 2
    plan.install(
        robot,
        near=right["top"],
        far=left["top"],
        to=(straight_up, LEFT + travel - drawn_in),
        drawn_in=drawn_in,
    )
    motor = "winch_gearbox/motor"
    if f"{motor}/controller" in {p.path for p in robot.parts()}:
        return Design(robot, circuits=[_circuit(motor)])  # a NEO Vortex carries its SPARK Flex
    spark = robot.add(cradle(SparkMax()), "winch_spark")
    outside = left["bottom"].shifted(y=45).turned(90)  # under the drum's shaft, with its nuts above the rail
    mount_and_fasten(robot, spark["mount"], outside, washers="nut", reason="motor controller")
    return Design(robot, circuits=[Circuit(feeds={"winch_spark/device": [motor]}, breaker_a=40, wire_awg=12)])
