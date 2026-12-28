"""Demonstration: a flywheel shooter for 2026 FUEL, with a hood that turns to change the launch angle.

A ball is fed in from the front, under the wheels, and leaves over them. One NEO Vortex turns the wheels and
two brass flywheels through a belt. A NEO 550 turns the hood. Robot axes: the wheels' axis is over x = 0, the
front is +X and the floor is z = 0.
"""

from frccad.calc.loads import Carries
from frccad.calc.shafts import declare
from frccad.core.assembly import Assembly, Node
from frccad.core.frames import Frame
from frccad.design import Design
from frccad.generators.electronics import cradle
from frccad.generators.fastening import fasten, mount_and_fasten
from frccad.generators.pivots import plan_pivot_drive
from frccad.generators.rollers import hang, roller
from frccad.generators.shooter import (
    HoodPath,
    forecast,
    hood_room,
    lane_middle,
    plan_belt,
    swinging_hood,
)
from frccad.generators.structure import brace, gusset_joint
from frccad.inventory import availability
from frccad.parts.controllers import SparkMax
from frccad.parts.stock import Plate, RectTube
from frccad.parts.wheels import Wheel
from frccad.rules.field import game_piece
from frccad.rules.robot import Circuit
from frccad.units import inch

THICK = inch(0.25)
RAIL = inch(3)  # middle of the frame tubes above the floor
AXIS = 350.0  # height of the wheels' axis: the hood swings just clear of the frame
BASE = AXIS - RAIL  # from the axis down to the middle of the rails
MOTOR = (
    150.0,
    6.0,
)  # from the axis, forward and down: over the ball that comes in, clear of the hood's chain
HOOD_MOTOR = (160.0, -105.0)
STOPS = 120.0
BULGE = 5.0  # mm between the ball and the brass, for the bulge of a squeezed ball. Estimated
# Upright, from the axis, forward and down. The hood sticks out behind it.
UPRIGHT = ((-105, -145), (255, -175), (255, 295), (-60, 295), (-60, 45), (-105, -60))


def design(
    lane: float = inch(6.5),
    squeeze: float = inch(0.5),
    exit_speed_m_s: float = 8.0,
    steepest_deg: float = 65.0,
    travel_deg: float = 20.0,
    flywheels: bool = True,
) -> Design:
    """``lane`` is the clear width. The hood launches from ``steepest_deg`` down by ``travel_deg``."""
    wheel = Wheel(component_id="ttb.solid-urethane-wheels", part_number="TTB-0106")
    brass = Wheel(component_id="sds.4in-brass-flywheel")
    ball = game_piece(2026, "FUEL")
    path = HoodPath(
        wheel_diameter=wheel.diameter, piece_diameter=ball.value("diameter").require("diameter", "FUEL"),
        squeeze=squeeze, launch_deg=steepest_deg,
    )  # fmt: skip
    room, middle = hood_room(lane), lane_middle(lane)

    robot = Assembly("shooter demo")
    right, left = _stand(robot, room, -middle)
    drive = plan_belt(
        speed_rpm=3500, ratio=1.5, motor_at=MOTOR, motors=["rev.neo-vortex"], idler=-1,
        availability=availability,
    )  # fmt: skip
    beside = path.clear_beyond(brass.diameter) + BULGE + brass.length / 2  # the ball stays off the brass
    carries = [brass, wheel, wheel, brass] if flywheels else [wheel, wheel]
    at = (
        [-beside, -wheel.length / 2, wheel.length / 2, beside]
        if flywheels
        else [-wheel.length / 2, wheel.length / 2]
    )
    wheels = roller(gap=room, carries=carries, at=[middle + z for z in at], outboard=drive.width)
    shaft = robot.add(wheels, "wheels")
    hang(robot, shaft, right["top"], left["bottom"])
    drive.install(robot, shaft, left["bottom"], name="wheel_drive")

    turning = swinging_hood(robot, path, right["top"], left["bottom"], travel_deg=travel_deg, stops_at=STOPS)
    hood_drive = plan_pivot_drive(
        mass_kg=4, reach=140, travel_deg=travel_deg, seconds=0.4, motor_at=HOOD_MOTOR,
        motors=["rev.neo-550"], availability=availability,
    )  # fmt: skip
    hood_drive.install(robot, turning, left["top"], name="hood_drive")
    declare(robot, Carries(turning.arm["axis_right"], mass_kg=0, what="nothing"))  # balls only roll along it
    robot.configure("starting", hood=0)
    robot.configure("lowest shot", hood=travel_deg)

    ready = forecast(
        wheels, drive.power, exit_speed_m_s=exit_speed_m_s, path=path,
        piece_mass_kg=ball.value("mass_average").require("mass", "FUEL"),
    )  # fmt: skip
    robot.notes.append(ready.text())
    robot.add(ball, "fuel_going_in", at=Frame.at(95, 0, AXIS - path.radius + path.piece_diameter / 2 + 1))

    spark = robot.add(cradle(SparkMax()), "hood_spark")  # on the outside of the right upright
    mount_and_fasten(
        robot, spark["mount"], right["bottom"].shifted(x=95, y=-190), washers="nut", reason="motor controller"
    )
    motors = {
        "wheel_drive_motor/controller": ["wheel_drive_motor/motor"],
        "hood_spark/device": ["hood_drive_gearbox/motor"],
    }
    wiring = [Circuit(feeds={c: m}, breaker_a=40, wire_awg=12) for c, m in motors.items()]
    return Design(robot, circuits=wiring)


def _stand(robot: Assembly, room: float, right: float) -> tuple[Node, Node]:
    """Two uprights on a small tube frame. Their x is forward and their y down, from the wheels' axis.

    ``right`` is the y of the right one's inside face. The ball's lane is in the middle of the robot, and the
    uprights are not, because the hood's chain needs room on the left.
    """
    rail = RectTube(length=390, name="Rail", part_id="DMJ-003")
    cross = RectTube(length=room - 2 * inch(1), name="Crossmember", part_id="DMJ-004")
    rear, half = -130.0, inch(0.5)
    right_rail = robot.add(rail, "right_rail", at=Frame.at(rear, right + half, RAIL))
    left_rail = robot.add(
        rail, "left_rail", at=Frame.at(rear + rail.length, right + room - half, RAIL).turned(180)
    )
    for name, at in (("rear_cross", half), ("front_cross", rail.length - half)):
        tube = robot.add(cross, name)
        gusset_joint(robot, right_rail, tube, at=at)
        gusset_joint(robot, left_rail, tube, at=rail.length - at, end="end")

    lie = Frame.looking((0, 0, AXIS), "+Y", "+X")
    out = []
    for side, number, y, tube, face, sign in (
        ("right", "DMJ-001", right - THICK, right_rail, "bottom", -1),
        ("left", "DMJ-002", right + room, left_rail, "top", 1),
    ):
        plate = Plate(
            thickness=THICK, outline=UPRIGHT, material="polycarbonate", name=f"Upright {side}", part_id=number
        )
        node = robot.add(plate, f"{side}_upright", at=lie.shifted(z=y))
        points = [(x, sign * BASE) for x in (-40, 65, 170)]
        fasten(robot, node[face], [tube], points=points, crush="sleeve", reason="upright")
        out.append(node)
    brace(robot, out[0]["top"].shifted(x=235, y=5), out[1]["bottom"], height=inch(1), name="front_brace")
    return out[0], out[1]
