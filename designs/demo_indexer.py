"""Demonstration: an indexer that empties a hopper full of balls up a tower, for 2026 FUEL.

A heap of balls lies on six floor rollers, which carry it to the channel. Three rollers above the balls carry
them on along a flat wall, the last one turns them up round a curved wall, and a fourth lifts them out at the
top. The front wall leans over the heap, and three rollers in it lift the balls that press on it. So the
floor and the front wall both move, and no arch of balls finds two still feet there. One motor turns the four
rollers of the channel. A second one turns the floor and the front wall, the other way.
Robot axes: x is forward, and the channel's wall lies ``WALL`` mm above the floor.
"""

from frccad.calc.rollers import rpm_for_surface_speed
from frccad.core.assembly import Assembly, Node
from frccad.core.features import MadePart
from frccad.core.frames import Frame
from frccad.design import Design
from frccad.generators.conveyor import (
    Channel,
    Hopper,
    driven_hopper,
    floor_rollers,
    front_rollers,
    grip_needed,
    hopper_lead_in,
    longest_spacing,
    piece_flow,
    plan_link,
    roller_row,
    surface_speed_for,
    wall,
    wall_stiffness,
)
from frccad.generators.rollers import Drum, plan_drive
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
SLOPE = 29.0  # degrees, of the line over the floor rollers. Steeper jams more: docs/guides/simulation.md
FLOOR, FRONT = 6, 3  # driven rollers under the heap, and in the front wall
LENGTH = 480.0  # mm from the channel to the hopper's back wall
LEAN = 15.0  # degrees, of the front wall over the heap
BESIDE = 5.0  # mm of air on each side of a ball
PER_LANE = 3  # wheels for each ball's width, evenly spread, so a ball between two lanes is driven as well
HEADINGS = (0.0, 0.0, 90.0)
# From a driven roller to its gearbox, in mm forward and up: the channel's second, and the floor's last.
MOTOR_AT = (0.0, 104.0)
FLOOR_MOTOR_AT = (-64.0, -82.0)


def design(
    lanes: int = 2, most_per_second: float = 16.0, grip_n: float = 60.0, height: float = inch(20)
) -> Design:
    """``lanes`` balls fit side by side. ``most_per_second`` is the flow if nothing slips or jams, so real
    flow is lower. ``grip_n`` is the pull of all the wheels together, which nobody has measured for this
    ball."""
    robot = indexer(lanes, most_per_second, grip_n, height)[0]
    wiring = [
        Circuit(feeds={f"{motor}/controller": [f"{motor}/motor"]}, breaker_a=40, wire_awg=12)
        for motor in ("roller_drive_gearbox/motor", "floor_drive_gearbox/motor")
    ]
    return Design(robot, circuits=wiring)


def indexer(
    lanes: int, most_per_second: float, grip_n: float, height: float
) -> tuple[Assembly, Channel, Hopper]:
    """The indexer, and the way through it. The tests put a heap of balls in it."""
    ball = game_piece(2026, "FUEL")
    piece = ball.value("diameter").require("diameter", "FUEL")
    wheel = Wheel(component_id="rev.compliant-wheels", part_number="REV-21-2029-PK4")
    lane = piece + 2 * BESIDE
    gap, apart = lanes * lane, lane / PER_LANE

    speed = surface_speed_for(pieces_per_second=most_per_second, piece=piece, lanes=lanes)
    rpm = rpm_for_surface_speed(diameter=wheel.diameter, speed_m_s=speed)
    # The floor's surface is as fast as the channel's.
    floor_roller = Drum(length=lane, sleeve=True).touch_diameter
    floor_rpm = rpm_for_surface_speed(diameter=floor_roller, speed_m_s=speed)
    drive, under = (
        plan_drive(
            speed_rpm=turns, torque_nm=grip_n * across / 2000, motor_at=at, kinds=["belt"],
            motors=["rev.neo-vortex"], current_limit_a=40, idler=side, availability=availability,
        )
        for turns, across, at, side in (  # they turn opposite ways, and each idler is on the loose run
            (rpm, wheel.diameter, MOTOR_AT, -1), (floor_rpm, floor_roller, FLOOR_MOTOR_AT, 1),
        )
    )  # fmt: skip
    sizes = {"piece": piece, "squeeze": SQUEEZE, "wheel": wheel.diameter}
    link = plan_link(
        spacing=longest_spacing(**sizes, beside=apart / 2), torque_nm=drive.peak_torque_nm * drive.link.ratio,
        speed_rpm=rpm, availability=availability,
    )  # fmt: skip

    robot = Assembly("indexer demo")
    left, right = _sides(robot, gap, link.spacing, height)
    axis = WALL + wheel.diameter / 2 + piece - SQUEEZE
    row = roller_row(
        robot, left["bottom"].shifted(y=axis), right["top"], link=link, headings=HEADINGS,
        carries=[wheel] * (PER_LANE * lanes), at=[(i + 0.5) * apart for i in range(PER_LANE * lanes)],
        drive=drive, driven=2,
    )  # fmt: skip
    channel = Channel(
        row, piece=piece, squeeze=SQUEEZE, lead_in=hopper_lead_in(**sizes, slope=SLOPE), lead_out=45
    )
    sheets = wall(robot, channel)
    floor = floor_rollers(
        robot, channel, slope=SLOPE, torque_nm=under.peak_torque_nm * under.link.ratio, speed_rpm=floor_rpm,
        count=FLOOR, drive=under, driven=FLOOR, front=True, availability=availability,
    )  # fmt: skip
    front = front_rollers(
        robot, channel, floor, torque_nm=under.peak_torque_nm * under.link.ratio, speed_rpm=floor_rpm,
        lean=LEAN, count=FRONT, availability=availability,
    )  # fmt: skip
    feed = driven_hopper(robot, channel, floor, front=front, length=LENGTH, height=height, lean=LEAN)
    for number, sheet in enumerate([*sheets, *feed.sheets], 3):
        assert isinstance(sheet.item, MadePart)
        sheet.item.part_id = f"DMG-{number:03}"
    for i in range(lanes):
        spot = row.spot(*feed.path[-1]).frame.shifted(z=(i + 0.5) * lane)
        robot.add(ball, f"fuel{i + 1}", at=robot.locate(left) @ spot)

    push = wall_stiffness(thickness=inch(0.125), every=inch(6), piece=piece).require("wall stiffness", "it")
    grip = grip_needed(**sizes, spacing=link.spacing)
    robot.notes += [
        piece_flow(surface_speed_m_s=speed, piece=piece, lanes=lanes).text(),
        "nobody publishes how hard FUEL pushes back. Halfway between tubes 6 in apart, the flat wall gives "
        f"1 mm for each {push:.0f} N",
        f"the wheels and the still wall both need a grip (friction) of about {grip:.2f} on the ball, or a "
        "ball that stops between two rollers stays there. Nobody has measured the grip. Keep the wall clean",
        "the rollers of the floor and of the front wall must turn the other way from the channel's. In "
        "simulation every heap of balls jams when both stand still, and most do when the front ones turn the "
        "wrong way",
        "two lanes, in simulation: all 40 heaps of 16 balls emptied. The hopper holds about 16, or about 26 "
        "when it is 28 in high. Higher heaps stood between walls that only the simulation has, as a harder "
        "test: all 120 of 24 balls emptied, and 118 of 120 of 32. In the hopper 28 in high, 77 of 80 heaps "
        "of 32 or 40 did. The grip and squash were made up, and nobody has built it: see "
        "docs/guides/simulation.md",
    ]
    return robot, channel, feed


def _sides(robot: Assembly, gap: float, spacing: float, height: float) -> tuple[Node, Node]:
    """The side plates. They are also two walls of the hopper."""
    low, high = WALL - inch(2.75), WALL + height + inch(0.25)
    back, front, out = -LENGTH - 130, 2 * spacing + 230, WALL + spacing + 230  # where the balls come out
    outline = (
        (back, high), (back, WALL + 60), (back + 200, low), (front - 90, low), (front, low + 90),
        (front, out), (60, max(high, out)),
    )  # fmt: skip
    flat = tuple((x, -z) for x, z in outline)
    lie = Frame.looking((0, 0, 0), "+Y", "+X")

    def side(name: str, number: str, y: float) -> Node:
        plate = Plate(
            thickness=THICK, outline=flat, material="polycarbonate", name=f"{name} side", part_id=number
        )  # fmt: skip
        return robot.add(plate, f"{name.lower()}_side", at=lie.shifted(z=y))

    return side("Left", "DMG-001", gap / 2), side("Right", "DMG-002", -gap / 2 - THICK)
