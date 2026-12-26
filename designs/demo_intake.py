"""Demonstration C: an intake that swings out over the bumper on a chain-driven pivot.

It is sized for 2026 FUEL. Robot axes: the front of the frame is x = 0 and the floor is z = 0.
"""

import math

from frccad.calc.rollers import rpm_for_surface_speed
from frccad.core.assembly import Assembly, Joint, Node
from frccad.core.frames import Frame
from frccad.design import Design
from frccad.generators.fastening import fasten
from frccad.generators.pivots import SIDE_GAP, pivot, plan_pivot_drive, stop_block, uprights_apart
from frccad.generators.rollers import hang, plan_drive, roller
from frccad.generators.structure import brace, gusset_joint
from frccad.inventory import availability
from frccad.parts.spacers import CrushBlock
from frccad.parts.stock import Plate, RectTube
from frccad.parts.wheels import Wheel
from frccad.rules.field import game_piece
from frccad.rules.robot import Circuit
from frccad.units import inch

THICK = inch(0.25)
RAIL = inch(3)  # middle of the frame tubes above the floor
PIVOT = (-110.0, 330.0)  # x and z: a ball on top of the bumper passes under the axle
BUMPER = (inch(3.5), inch(5.75))  # how far it stands out of the frame, and its top (2026 bumper zone)
# How far the wheels press into a ball: on the floor, and against the bumper's top corner. 2 in wheels stand
# only 5/8 in proud of the spacers between them, so a deeper squeeze would rub the ball on those.
SQUEEZE = inch(0.5)
PINCH = inch(0.5)
WHEEL = "REV-21-2029-PK4"
GUIDE = -77.0  # the ball's side of the guide, in the arm plates' own y: a ball on the bumper just clears it
BLOCK = (50.0, 20.0, 28.0)


def design(width: float = inch(16), wheels: int = 5, surface_speed_m_s: float = 3.5) -> Design:
    """``width`` is the clear width between the arm's plates."""
    wheel = Wheel(component_id="rev.compliant-wheels", part_number=WHEEL)
    ball = game_piece(2026, "FUEL")
    radius = ball.value("diameter").require("diameter", "FUEL") / 2
    height = 2 * radius - SQUEEZE + wheel.diameter / 2  # of the roller's axis when deployed
    gap = 2 * radius - PINCH + wheel.diameter / 2  # from the bumper's corner to the roller's axis
    ahead = BUMPER[0] + math.sqrt(gap**2 - (height - BUMPER[1]) ** 2)
    out, down = ahead - PIVOT[0], PIVOT[1] - height
    reach, travel = math.hypot(out, down), 90 + math.degrees(math.atan2(down, out))

    arm = _arm(width, wheel, wheels, reach, surface_speed_m_s)
    robot = Assembly("intake demo")
    wide = width + 2 * THICK
    right, left = _stand(robot, wide)
    node = robot.add(arm, "arm")
    drive = plan_pivot_drive(
        mass_kg=5, reach=reach * 0.6, travel_deg=travel, seconds=0.7, motor_at=(-40, -130),
        motors=["rev.neo-vortex"], availability=availability,
    )  # fmt: skip
    turning = pivot(
        robot, node, start=right["top"], end=left["bottom"], arm_start="pivot_right", arm_end="pivot_left",
        joint=Joint("deploy", "revolute", 0, travel),
    )  # fmt: skip
    drive.install(robot, turning, left["top"], name="deploy_drive")
    robot.configure("starting", deploy=0)
    robot.configure("extended", deploy=travel)

    low, high = _outline(reach)[-1], _outline(reach)[-2]  # the arm's rear edge, which leans back
    lean = math.atan2(high[1] - low[1], high[0] - low[0])
    spot = (low[0] + 0.3 * (high[0] - low[0]), low[1] + 0.3 * (high[1] - low[1]))
    stop_block(robot, turning, angle=-1.5, edge=spot, facing=math.degrees(lean) - 90, name="up_stop")
    stop_block(robot, turning, angle=travel + 1, edge=(85, 40), facing=90, name="down_stop")

    apart = radius + wheel.diameter / 2  # from the ball's middle to the roller's axis as they first touch
    ball_x = ahead + math.sqrt(apart**2 - (height - radius) ** 2) + 2
    robot.add(ball, "fuel_on_floor", at=Frame.at(ball_x, 0, radius + 0.5))

    motors = ["arm/roller_drive_gearbox/motor", "deploy_drive_gearbox/motor"]
    wiring = [Circuit(feeds={f"{m}/controller": [f"{m}/motor"]}, breaker_a=40, wire_awg=12) for m in motors]
    return Design(robot, circuits=wiring)


def _outline(reach: float) -> tuple[tuple[float, float], ...]:
    """Of an arm plate. The pivot is the origin and the roller is at (reach, 0). The motor is behind it."""
    return ((-45, 40), (reach + 20, 40), (reach + 20, -15), (reach - 55, -200), (170, -200), (-45, -40))


def _arm(width: float, wheel: Wheel, wheels: int, reach: float, speed: float) -> Assembly:
    drive = plan_drive(
        speed_rpm=rpm_for_surface_speed(diameter=wheel.diameter, speed_m_s=speed),
        torque_nm=40 * wheel.diameter / 2000,
        motor_at=(-138, 140), kinds=["belt"], motors=["rev.neo-vortex"], availability=availability,
    )  # fmt: skip
    arm = Assembly("arm")
    lie = Frame.looking((0, 0, 0), "+Y", "+X")

    def side(name: str, number: str, y: float) -> Node:
        plate = Plate(
            thickness=THICK, outline=_outline(reach), material="polycarbonate", name=name, part_id=number
        )
        return arm.add(plate, name.lower().replace(" ", "_"), at=lie.shifted(z=y))

    right = side("Arm plate right", "DMC-001", -width / 2 - THICK)
    left = side("Arm plate left", "DMC-002", width / 2)
    front = arm.add(roller(gap=width, carries=[wheel] * wheels, outboard=drive.width), "roller")
    hang(
        arm, front, left["bottom"].shifted(x=reach), right["top"]
    )  # driven on the right, away from the chain
    drive.install(arm, front, right["top"], name="roller_drive")
    brace(
        arm,
        right["top"].shifted(x=reach - 54, y=-125),
        left["bottom"].shifted(x=reach - 54, y=125),
        name="tie",
    )

    guide = arm.add(
        Plate(thickness=inch(0.125), size=(240, width - 2), material="polycarbonate", name="Guide",
              part_id="DMC-005"), "guide",
    )  # fmt: skip
    long, deep, tall = BLOCK
    middle, across = 197.0, width / 2 - tall / 2
    y = GUIDE - inch(0.125) - deep / 2
    # The left blocks are turned end for end, so that all four are the same part.
    for label, plate, face, sign, turn in (
        ("right", right, right["top"], 1, 0), ("left", left, left["bottom"], -1, 180),
    ):  # fmt: skip
        for end, x in (("low", middle - 87), ("high", middle + 87)):
            block = arm.add(
                CrushBlock(length=long, width=deep, height=tall, name="Guide block", part_id="DMC-008"),
                f"guide_{label}_{end}",
            )
            arm.mount(block["bottom"].shifted(x=long / 2), face.shifted(x=x, y=sign * y), turn=turn)
            fasten(arm, block["top"], [plate], points=[(8, 0), (long - 8, 0)], reason="guide block")
            arm.mount(
                guide["top"].shifted(x=x - middle, y=-sign * across),
                block["left"].shifted(x=long / 2),
                turn=turn,
            )
            spot = guide["bottom"].shifted(x=x - middle, y=sign * across)
            fasten(arm, spot, [block], head="button", into="insert", reason="guide")
    arm.expose("pivot_right", right["bottom"])
    arm.expose("pivot_left", left["top"])
    return arm


def _stand(robot: Assembly, wide: float) -> tuple[Node, Node]:
    """Two uprights outside a small tube frame. Their x is up and their y forward, from the pivot."""
    apart = uprights_apart(wide)
    inner = -wide / 2 - SIDE_GAP  # y of the right upright's inside face
    rail = RectTube(length=360, name="Rail", part_id="DMC-006")
    cross = RectTube(length=apart - inch(2), name="Crossmember", part_id="DMC-007")
    half = inch(0.5)
    right_rail = robot.add(rail, "right_rail", at=Frame.at(-rail.length, inner + half, RAIL))
    left_rail = robot.add(rail, "left_rail", at=Frame.at(0, inner + apart - half, RAIL).turned(180))
    for name, at in (("rear_cross", half), ("front_cross", rail.length - half)):
        tube = robot.add(cross, name)
        gusset_joint(robot, right_rail, tube, at=at)
        gusset_joint(robot, left_rail, tube, at=rail.length - at, end="end")

    bottom = RAIL - inch(1) - PIVOT[1]
    outline = ((bottom, -205), (bottom, 100), (-40, 100), (50, 45), (50, -205))
    out = []
    for label, number, y, tube, face, sign in (
        ("right", "DMC-003", inner - THICK, right_rail, "bottom", -1),
        ("left", "DMC-004", inner + apart, left_rail, "top", 1),
    ):
        plate = Plate(
            thickness=THICK,
            outline=outline,
            material="polycarbonate",
            name=f"Upright {label}",
            part_id=number,
        )
        upright = robot.add(plate, f"{label}_upright", at=Frame.looking((PIVOT[0], y, PIVOT[1]), "+Y", "+Z"))
        points = [(RAIL - PIVOT[1], sign * forward) for forward in (-185, -70, 45)]
        fasten(robot, upright[face], [tube], points=points, crush="sleeve", reason="upright")
        out.append(upright)
    return out[0], out[1]
