"""Demonstration D: an indexer that takes balls from a hopper and lifts them up a tower, for 2026 FUEL.

Balls roll down the hopper's floor to the first roller. Three rollers carry them along a flat wall, the last
one turns them up round a curved wall, and a fourth lifts them out at the top. One motor turns all four.
Robot axes: x is forward, and the channel's wall lies ``WALL`` mm above the floor.
"""

import math

from frccad.calc.rollers import rpm_for_surface_speed
from frccad.core.assembly import Assembly, Node
from frccad.core.features import MadePart
from frccad.core.frames import Frame
from frccad.design import Design
from frccad.generators.conveyor import (
    Channel,
    Hopper,
    hopper,
    hopper_lead_in,
    longest_spacing,
    piece_flow,
    plan_link,
    roller_row,
    surface_speed_for,
    wall,
    wall_stiffness,
)
from frccad.generators.rollers import plan_drive
from frccad.inventory import availability
from frccad.parts.stock import Plate
from frccad.parts.wheels import Wheel
from frccad.rules.field import game_piece
from frccad.rules.robot import Circuit
from frccad.units import inch

THICK = inch(0.25)
WALL = inch(5)
# Between the 0.35 and 0.625 in that team 6328 published for this ball (docs/research/07). Try it with real
# balls: the 2 in wheels stand only 5/8 in proud of the spacers between them.
SQUEEZE = inch(0.55)
SLOPE = 50.0  # degrees
BESIDE = 5.0  # mm of air on each side of a ball
WHEELS = (-24.0, 0.0, 24.0)  # places of the wheels on each roller, from the middle of a ball's lane
HEADINGS = (0.0, 0.0, 90.0)


def design(
    lanes: int = 2, most_per_second: float = 16.0, grip_n: float = 60.0, height: float = inch(12.5)
) -> Design:
    """``lanes`` balls fit side by side. ``most_per_second`` is the flow if nothing slips or jams, so real
    flow is lower. ``grip_n`` is the pull of all the wheels together, which nobody has measured for this
    ball."""
    robot = indexer(lanes, most_per_second, grip_n, height)[0]
    motor = "roller_drive_gearbox/motor"
    wiring = [Circuit(feeds={f"{motor}/controller": [f"{motor}/motor"]}, breaker_a=40, wire_awg=12)]
    return Design(robot, circuits=wiring)


def indexer(
    lanes: int, most_per_second: float, grip_n: float, height: float
) -> tuple[Assembly, Channel, Hopper]:
    """The indexer, and the way through it. The tests carry a ball along that way."""
    ball = game_piece(2026, "FUEL")
    piece = ball.value("diameter").require("diameter", "FUEL")
    wheel = Wheel(component_id="rev.compliant-wheels", part_number="REV-21-2029-PK4")
    lane = piece + 2 * BESIDE
    gap = lanes * lane

    speed = surface_speed_for(pieces_per_second=most_per_second, piece=piece, lanes=lanes)
    rpm = rpm_for_surface_speed(diameter=wheel.diameter, speed_m_s=speed)
    drive = plan_drive(
        speed_rpm=rpm, torque_nm=grip_n * wheel.diameter / 2000, motor_at=(0, 95), kinds=["belt"],
        motors=["rev.neo-vortex"], current_limit_a=40, availability=availability,
    )  # fmt: skip
    sizes = {"piece": piece, "squeeze": SQUEEZE, "wheel": wheel.diameter}
    link = plan_link(
        spacing=longest_spacing(**sizes), torque_nm=drive.peak_torque_nm * drive.link.ratio, speed_rpm=rpm,
        availability=availability,
    )  # fmt: skip

    robot = Assembly("indexer demo")
    left, right = _sides(robot, gap, link.spacing, height)
    axis = WALL + wheel.diameter / 2 + piece - SQUEEZE
    row = roller_row(
        robot, left["bottom"].shifted(y=axis), right["top"], link=link, headings=HEADINGS,
        carries=[wheel] * (3 * lanes), at=[(i + 0.5) * lane + w for i in range(lanes) for w in WHEELS],
        drive=drive, driven=2,
    )  # fmt: skip
    channel = Channel(
        row, piece=piece, squeeze=SQUEEZE, lead_in=hopper_lead_in(**sizes, slope=SLOPE), lead_out=45
    )
    sheets = wall(robot, channel)
    feed = hopper(robot, channel, slope=SLOPE, height=height)
    for number, sheet in enumerate([*sheets, feed.floor, feed.front], 3):
        assert isinstance(sheet.item, MadePart)
        sheet.item.part_id = f"DMD-{number:03}"
    for i in range(lanes):
        spot = row.spot(*feed.path[-1]).frame.shifted(z=(i + 0.5) * lane)
        robot.add(ball, f"fuel{i + 1}", at=robot.locate(left) @ spot)

    push = wall_stiffness(thickness=inch(0.125), every=inch(6), piece=piece).require("wall stiffness", "it")
    robot.notes += [
        piece_flow(surface_speed_m_s=speed, piece=piece, lanes=lanes).text(),
        "nobody publishes how hard FUEL pushes back. Halfway between tubes 6 in apart, the flat wall gives "
        f"1 mm for each {push:.0f} N",
    ]
    return robot, channel, feed


def _sides(robot: Assembly, gap: float, spacing: float, height: float) -> tuple[Node, Node]:
    """The side plates. They are also two walls of the hopper."""
    low, high = WALL - inch(2.75), WALL + height + inch(0.25)
    back = -135 - height / math.tan(math.radians(SLOPE))
    front = 2 * spacing + 230
    outline = (
        (back, high), (back, WALL + height - 90), (-140, low), (front - 90, low), (front, low + 90),
        (front, high),
    )  # fmt: skip
    flat = tuple((x, -z) for x, z in outline)
    lie = Frame.looking((0, 0, 0), "+Y", "+X")

    def side(name: str, number: str, y: float) -> Node:
        plate = Plate(
            thickness=THICK, outline=flat, material="polycarbonate", name=f"{name} side", part_id=number
        )  # fmt: skip
        return robot.add(plate, f"{name.lower()}_side", at=lie.shifted(z=y))

    return side("Left", "DMD-001", gap / 2), side("Right", "DMD-002", -gap / 2 - THICK)
