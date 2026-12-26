"""Demonstration C: an intake that swings out over the bumper and carries a ball from the floor into a robot.

It is sized for 2026 FUEL. Four equal rollers hang between two side plates, on a curve round the top corner of
the bumper. One motor turns them all, through belts. The ball rolls up a small ramp in front of the bumper, up
the bumper's face, round its corner and over its top, and some roller presses on it all the way.

The rollers' bearing holes lie too far apart for one drill guide, so the distance between two of them may be
1.6 mm off. Each belt is therefore one size longer than its pulleys need, and an idler takes up the rest. Its
screw goes through a hole much wider than itself, so that it can be pushed against the belt and clamped there:
:class:`Tightened`.

:func:`intake` is the whole mechanism on two uprights. They bolt to the inside faces of a frame's side rails,
into rivet nuts, so nothing sticks out behind the bumpers. :func:`design` puts it on a stand of two such
rails.

**Positions** here are (x, z) in mm with the intake swung out: x is 0 at the front of the frame and grows
forward, and z is the height above the floor.
"""

import math
from collections.abc import Callable
from dataclasses import dataclass, field

from frccad.calc.loads import Carries
from frccad.calc.rollers import rpm_for_surface_speed
from frccad.calc.shafts import declare
from frccad.calc.transmission import Wheel, fit_loop
from frccad.core.assembly import Assembly, Contact, Joint, Node, Ref
from frccad.core.features import MadePart
from frccad.core.frames import Frame
from frccad.core.interfaces import Shaft
from frccad.core.part import Part
from frccad.design import Design
from frccad.generators.conveyor import Link, link_rollers, plan_link
from frccad.generators.drives import crossing, flange_thickness
from frccad.generators.fastening import fasten
from frccad.generators.pivots import pivot, plan_pivot_drive, stop_block, uprights_apart
from frccad.generators.rollers import END_ROOM, Drum, hang, plan_drive, roller
from frccad.generators.structure import brace, gusset_joint
from frccad.inventory import availability
from frccad.parts.bearings import Bearing
from frccad.parts.belts import Belt, belt_around
from frccad.parts.fasteners import Nut, Screw, Washer, thread
from frccad.parts.rollers import RollerTube
from frccad.parts.spacers import spacer
from frccad.parts.stock import Plate, RectTube
from frccad.rules.field import game_piece
from frccad.rules.robot import Circuit
from frccad.select.transmission import DriveOption
from frccad.units import inch

Point = tuple[float, float]
Spot = Callable[[Point], Ref]

THICK = inch(0.25)
BUMPER = (inch(3.5), inch(6.625))  # how far it stands out of the frame, and its top: 5 in foam, 2026 zone
BALL = game_piece(2026, "FUEL").value("diameter").require("diameter", "FUEL") / 2  # its radius
# mm that a roller presses into the ball: on the floor and the ramp, and against the bumper, whose foam gives
# way as well. Our choice: try it with real FUEL.
SQUEEZE, SQUEEZE_ON_BUMPER = 14.5, 18.0
SPACING = 101.0  # mm between the rollers, or a little less: whatever a belt on sale gives
SLOPE = 45.0  # degrees of the ramp
LIFT = 4.0  # mm that the ramp is moved up its slope, so that its lower edge keeps off the floor
WALL = inch(1 / 16)  # of the two tubes between the side plates

PAD = (inch(1.25), inch(0.125))  # the square plates that clamp an idler's screw: side and thickness
PLAY = inch(0.5)  # the hole for that screw, which is 0.19 in thick: it can move 3.9 mm each way
IDLER = inch(1)  # aluminium tube whose inside fits a 7/8 in bearing
IDLER_LENGTH = 11.8  # mm: 0.1 less than there is between the flanges of its two bearings
THREAD = inch(1 / 32)  # of a 10-32 screw
CLAMPED = (
    "retained: friction, when the nut of the belt's idler is tight. It slides in its wide hole until then"
)

DRAG = 90.0  # N that all balls together may pull on the rollers at full speed. A guess: nobody measured it

PIVOT = (-199.0, 250.0)
TRAVEL = 98.0  # degrees, from folded to swung out
MOTOR = (175.0, 417.0)  # about where the rollers' gearbox goes
TIE = (85.0, 372.0)
ARM_KG, ARM_REACH = 8.0, 335.0  # its mass and how far that is from the pivot, with room for what is not known
DEPLOY_MOTOR = 130.0  # mm that the arm's gearbox stands behind the pivot
SIDE = (
    (-244, 205), (-244, 300), (-90, 300), (10, 352), (60, 402), (118, 478), (236, 478), (236, 375),
    (244, 300), (273, 190), (273, 135), (172, 14), (97, 14), (97, 176), (-4, 180), (-119, 197), (-199, 205),
)  # fmt: skip
UPRIGHT = (
    (-421, 46.5), (-277, 46.5), (-277, 104), (-200, 160), (-87, 165), (-87, 235), (-140, 300), (-150, 352),
    (-300, 352), (-400, 312), (-421, 250),
)  # fmt: skip
TAB = (inch(-13.75), inch(2.75))  # middle of the part of an upright that lies on its rail
FLANGE = 0.7  # mm that a rivet nut's flange holds the upright off its rail (estimated: see fasten)
SCREWS = tuple((up, along) for up in (-10, 10) for along in (-56, 56))  # from there


def design(frame_width: float = inch(27.5), surface_speed_m_s: float = 3.2) -> Design:
    """The intake on a stand like the front of a robot. ``frame_width`` is over the outsides of its rails.

    ``surface_speed_m_s`` is how fast the rollers' surface moves while balls drag on it. A ball moves at half
    of that.
    """
    robot = intake(frame_width, surface_speed_m_s)
    robot.name = "intake demo"
    _stand(robot, frame_width)
    robot.add(game_piece(2026, "FUEL"), "fuel_on_floor", at=Frame.at(first_touch() + 3, 0, BALL + 0.5))
    number(robot, "DMC")
    return Design(robot, circuits=circuits())


def intake(frame_width: float = inch(27.5), surface_speed_m_s: float = 3.2) -> Assembly:
    """The mechanism with its uprights, and joint ``deploy``. It exposes ``mount_right`` and ``mount_left``.

    Those are the outside faces of the uprights, at the height of the middle of a side rail and
    :data:`TAB` behind the front of the frame, with x up. Bolt them on with :func:`bolt_on`.
    """
    robot = Assembly("intake")
    between = frame_width - 2 * (inch(1) + FLANGE + THICK)
    width = between - uprights_apart(2 * THICK) - 2  # clear width of the arm; 2 mm more beside the chain
    right = _upright(robot, "right", -between / 2 - THICK)
    left = _upright(robot, "left", between / 2)
    node = robot.add(_arm(width, surface_speed_m_s), "arm")

    drive = plan_pivot_drive(  # at 27 A it would pull harder than #25 chain may
        mass_kg=ARM_KG, reach=ARM_REACH, travel_deg=TRAVEL, seconds=1.2, motor_at=(0, -DEPLOY_MOTOR),
        motors=["rev.neo-vortex"], current_limit_a=26, availability=availability,
    )  # fmt: skip
    turning = pivot(
        robot, node, start=right["top"], end=left["bottom"], arm_start="pivot_right", arm_end="pivot_left",
        joint=Joint("deploy", "revolute", 0, TRAVEL),
    )  # fmt: skip
    drive.install(robot, turning, left["bottom"], cam=1, name="deploy_drive")
    declare(robot, Carries(node["pivot_right"], mass_kg=0, what="nothing"))
    robot.notes.append(
        "deploy: run the rollers until they are empty before the arm folds. A ball that is still between "
        "them and the ramp is lifted too, and its weight is not counted"
    )
    # The arm's top edge lands on one block when it folds, and its lower edge on the other when it is out.
    # Both stand a degree past where the software stops the arm.
    for name, corner, share, angle in (("up_stop", 1, 0.85, -1), ("down_stop", 14, 0.9, TRAVEL + 1)):
        spot, facing = _edge(corner, share)
        stop_block(robot, turning, angle=angle, edge=spot, facing=facing, name=name)
    robot.configure("starting", deploy=0)
    robot.configure("driving", deploy=TRAVEL - 3)  # the ramp is off the floor, and no ball can roll out
    robot.configure("extended", deploy=TRAVEL)
    up, ahead = TAB[1] - PIVOT[1], TAB[0] - PIVOT[0]
    robot.expose("mount_right", right["bottom"].shifted(x=up, y=-ahead))
    robot.expose("mount_left", left["top"].shifted(x=up, y=ahead))
    return robot


def circuits(prefix: str = "") -> list[Circuit]:
    """The wires of its two motors, for :class:`frccad.design.Design`."""
    motors = [f"{prefix}{name}/motor" for name in ("arm/roller_drive_gearbox", "deploy_drive_gearbox")]
    return [Circuit(feeds={f"{m}/controller": [f"{m}/motor"]}, breaker_a=40, wire_awg=12) for m in motors]


def number(robot: Assembly, series: str) -> None:
    """Shop numbers for the parts to cut. Equal parts share one."""
    numbers: dict[str, str] = {}
    for placed in robot.parts():
        if isinstance(part := placed.part, MadePart):
            part.part_id = numbers.setdefault(part.key, f"{series}-{len(numbers) + 1:03}")


# Where things go ------------------------------------------------------------------------------------------


def drum(width: float) -> Drum:
    """A roller for a gap ``width`` mm wide. Aluminium, because polycarbonate this long would bow."""
    return Drum(
        length=width - 2 * (flange_thickness() + END_ROOM), tube="wcp.aluminium-roller-tube",
        outside_diameter=inch(1.25), inside_diameter=inch(1.125), sleeve=True,
    )  # fmt: skip


def _touching() -> float:
    """From the middle of a ball that is not squeezed to the axis of a roller that it touches."""
    _, _, sleeve = drum(400).build()
    assert sleeve is not None
    return BALL + sleeve.outside_diameter / 2


def rollers(spacing: float) -> list[Point]:
    """The four axes, from the floor inwards.

    The first presses on the ball in two places: on the floor, and against the bumper's face. The others
    follow a ball that rolls round the bumper's corner, and the last one is over the bumper's flat top.
    """
    (x, z), across = BUMPER, BALL + _touching()
    around = across - SQUEEZE_ON_BUMPER  # from the bumper's corner to the axis of a roller
    first = (x + around, across - SQUEEZE)
    second = _step(first, spacing, (x, z), around)
    third = _step(second, spacing, (x, z), around)
    level = z + around
    return [first, second, third, (third[0] - math.sqrt(spacing**2 - (level - third[1]) ** 2), level)]


def _step(start: Point, length: float, middle: Point, radius: float) -> Point:
    """The next point on a circle, ``length`` away in a straight line, turning left."""
    half = math.asin(length / 2 / radius)
    now = math.atan2(start[1] - middle[1], start[0] - middle[0])
    off = math.dist(start, middle)
    if abs(off - radius) > 1e-6:  # the first roller is not on the circle
        now += math.acos((off**2 + radius**2 - length**2) / (2 * off * radius))
        return middle[0] + radius * math.cos(now), middle[1] + radius * math.sin(now)
    return middle[0] + radius * math.cos(now + 2 * half), middle[1] + radius * math.sin(now + 2 * half)


def ramp() -> Point:
    """The middle of the 1 x 2 tube in front of the bumper. Its wide side is the ramp."""
    a = math.radians(SLOPE)
    (x, z), reach = rollers(SPACING)[0], _touching() - SQUEEZE
    line = x * math.sin(a) + z * math.cos(a) - reach  # the middle of a ball on the ramp stays on this line
    on_floor = ((line - BALL * math.cos(a)) / math.sin(a), BALL)
    on_bumper = (BUMPER[0] + BALL, (line - (BUMPER[0] + BALL) * math.sin(a)) / math.cos(a))
    x, z = ((p + q) / 2 for p, q in zip(on_floor, on_bumper, strict=True))
    under = BALL + inch(0.5)
    return x - under * math.sin(a) - LIFT * math.cos(a), z - under * math.cos(a) + LIFT * math.sin(a)


def first_touch() -> float:
    """x of a ball on the floor as it first touches the first roller."""
    x, z = rollers(SPACING)[0]
    return x + math.sqrt(_touching() ** 2 - (z - BALL) ** 2)


def on_arm(p: Point) -> Point:
    """A position with the intake swung out, as (along, up) from the pivot in the arm's own directions.

    The arm's first direction points straight up when it is folded.
    """
    a = math.radians(90 - TRAVEL)
    x, z = p[0] - PIVOT[0], p[1] - PIVOT[1]
    return x * math.cos(a) + z * math.sin(a), z * math.cos(a) - x * math.sin(a)


def _edge(corner: int, share: float) -> tuple[Point, float]:
    """A point on an arm plate's edge after this corner of SIDE, and the way that edge looks, in degrees.

    Both are in the plate's own x and y, which is down when the arm is out.
    """
    (x0, y0), (x1, y1) = ((x, -y) for x, y in map(on_arm, SIDE[corner : corner + 2]))
    spot = (x0 + share * (x1 - x0), y0 + share * (y1 - y0))
    return spot, math.degrees(math.atan2(y1 - y0, x1 - x0)) - 90


# The arm --------------------------------------------------------------------------------------------------


def _arm(width: float, speed: float) -> Assembly:
    arm = Assembly("arm")
    lie = Frame.looking((0, 0, 0), "+Y", "+X")
    outline = tuple((x, -y) for x, y in map(on_arm, SIDE))

    def side(name: str, y: float) -> Node:
        plate = Plate(thickness=THICK, outline=outline, material="polycarbonate", name=name)
        return arm.add(plate, name.lower().replace(" ", "_"), at=lie.shifted(z=y))

    right = side("Arm plate right", -width / 2 - THICK)
    left = side("Arm plate left", width / 2)

    def on_right(p: Point) -> Ref:
        x, y = on_arm(p)
        return right["top"].shifted(x=x, y=-y)

    def on_left(p: Point) -> Ref:
        x, y = on_arm(p)
        return left["bottom"].shifted(x=x, y=y)

    _rollers(arm, width, speed, on_left, right["top"], left)
    brace(arm, on_right(TIE), left["bottom"], wall=WALL, name="tie")
    brace(arm, on_right(ramp()), left["bottom"], wall=WALL, turn=90 - TRAVEL - SLOPE, name="ramp")
    arm.expose("pivot_right", right["bottom"])
    arm.expose("pivot_left", left["top"])
    return arm


def _rollers(
    arm: Assembly, width: float, speed: float, on_left: Spot, plate: Ref, plate_of_belts: Node
) -> None:
    """Four rollers. The motor turns ``roller``, on the right, and belts on the left turn the rest."""
    grip = drum(width)
    _, _, sleeve = grip.build()
    assert sleeve is not None
    size = sleeve.outside_diameter
    rpm = rpm_for_surface_speed(diameter=size, speed_m_s=speed)
    link = plan_link(spacing=SPACING, torque_nm=2.5, speed_rpm=rpm, kinds=["belt"], availability=availability)
    axes = rollers(link.spacing)
    (x0, y0), (x1, y1) = on_arm(axes[2]), on_arm(MOTOR)
    # The belts between the rollers must survive a jam at this current limit. The motor's own link is a chain,
    # because a belt that strong is wider, and its end would stick out of the frame when the arm is folded.
    drive = plan_drive(
        speed_rpm=rpm, torque_nm=DRAG * size / 2000, motor_at=(x1 - x0, y1 - y0), kinds=["chain"],
        motors=["rev.neo-vortex"], current_limit_a=50, availability=availability,
    )  # fmt: skip
    nodes = []
    for name, lanes in (("low_roller", 1), ("front_roller", 2), ("roller", 2), ("inner_roller", 1)):
        unit = roller(
            gap=width, carries=[grip], start_outboard=link.room(lanes), name=name.replace("_", " "),
            outboard=drive.width if name == "roller" else 0.0,
        )  # fmt: skip
        nodes.append(arm.add(unit, name))
        hang(arm, nodes[-1], on_left(axes[len(nodes) - 1]), plate)
    drive.install(arm, nodes[2], plate, name="roller_drive")
    # The motor pulls on one run of each belt. The idler presses on the other one: on the side away from the
    # ball for the two belts below the driven roller, and towards it for the one above.
    for i, lane, side in ((0, 1, -1), (2, 1, 1), (1, 2, -1)):
        option = Tightened(**vars(link.option), plate=plate_of_belts, side=side)
        link_rollers(arm, nodes[i], nodes[i + 1], Link(option), lane=lane, name=f"belt{i + 1}")
    arm.notes += [
        "belt idlers: put each belt on, loosen the idler's nut, push the idler against the belt, and tighten "
        "the nut. Do it again when a belt has become loose. How tight a belt must be is not in the catalog. "
        "Try it: hold its last roller and turn its first one by hand. The belt must not jump a tooth.",
        "belt idlers: file an end of the short tube until it turns freely with the nut tight. Too long, it "
        "pushes the flanges of its bearings apart.",
    ]


@dataclass(frozen=True)
class Tightened(DriveOption):
    """A belt one size longer than its two pulleys need, over an idler that takes up the slack.

    ``plate`` carries it. ``side`` is 1 for an idler on the left of the way from the first pulley to the
    second, looking at the plate's inside, and -1 for one on the right.
    """

    plate: Node = field(kw_only=True)
    side: int = field(kw_only=True)

    def connect(self, assembly: Assembly, driver: Node, driven: Node, name: str = "") -> Node:
        assert self.loop is not None
        belt = Belt(component_id=self.loop.component_id, teeth=self.loop_teeth)
        longer = min(row["teeth"] for row in belt.component.record.options if row["teeth"] > belt.count)
        inside = self.plate["bottom"]
        here = (assembly.locate(self.plate) @ inside.frame).inverse()
        (x0, y0, z), (x1, y1, _) = (
            (here @ assembly.locate(n)).point(middle_of_teeth(n)) for n in (driver, driven)
        )
        away = math.dist((x0, y0), (x1, y1))
        across = self.side * (y0 - y1) / away, self.side * (x1 - x0) / away
        x, y, start = (x0 + x1) / 2, (y0 + y1) / 2, 10.0  # near enough for the belt to lie on its right side
        wheels = [
            Wheel(x0, y0, self.driver.pitch_diameter / 2),
            Wheel(x + start * across[0], y + start * across[1], IDLER / 2 + belt.back, outside=True),
            Wheel(x1, y1, self.driven.pitch_diameter / 2),
        ]
        off = start + fit_loop(wheels, longer * belt.nominal_length / belt.count, 1, across)
        spot = inside.shifted(x=x + off * across[0], y=y + off * across[1])
        idler = _idler(assembly, spot, self.plate["top"], -z, f"{name}_idler")
        return belt_around(
            assembly, belt.component_id, teeth=longer, on=[driver, idler, driven], outside=[idler], name=name
        )


def middle_of_teeth(pulley: Node) -> tuple[float, float, float]:
    """In the pulley's own coordinates."""
    pitch = pulley["pitch"]
    assert isinstance(pitch.interface.spec, Shaft)
    return pitch.frame.point((0, 0, pitch.interface.spec.length / 2))


def _idler(assembly: Assembly, spot: Ref, outside: Ref, middle: float, name: str) -> Ref:
    """A short tube on two bearings, on a screw through a plate. Returns the face that the belt runs on.

    ``spot`` is on the plate's inside, and ``middle`` is how far the belt's middle is from there. Loosen the
    nut, push the idler against the belt, and tighten the nut again. The pads cover the wide hole, and
    friction between them and the plate holds the screw. A small washer keeps the bearings apart inside the
    tube, so the nut presses on their inner rings only. A wide washer under the nut would rub on the seal.
    """
    plate, (x, y, _), (side, thick) = spot.node.item, spot.local.origin, PAD
    assert isinstance(plate, Plate)
    plate.drill(spot.name, x, y, PLAY, reason=f"{name.replace('_', ' ')}, whose screw moves in it")

    def add(part: Part, label: str, tags: set[str] | None = None) -> Node:
        return assembly.add(part, f"{name}_{label}", tags=tags)

    def pad(label: str, tags: set[str] | None = None) -> Node:
        square = Plate(thickness=thick, size=(side, side), name="Idler pad")
        square.drill("top", 0, 0, thread("10-32").hole("close"), reason="idler screw")
        return add(square, label, tags)

    def bearing() -> Bearing:
        return Bearing(component_id="rev.bearing", part_number="REV-21-3199-PK4")

    between, nut, wide = Washer(style="small"), Nut(), bearing().width
    end = middle + between.thickness / 2 + wide
    under, over = pad("inside_pad", {CLAMPED}), pad("outside_pad")
    assembly.mount(under["bottom"], spot)
    needs = thick + end + nut.height + 2 * THREAD
    screw = add(Screw(length=next(v for v in Screw.lengths("10-32") if v > needs)), "screw")
    assembly.mount(screw["mount"], under["top"])
    assembly.mount(over["bottom"], crossing(assembly, screw["axis"], outside))

    def put(part: Part, label: str, at: float, *, flip: bool = False, contact: Contact = "touch") -> Node:
        """``at`` is measured from the inside of the plate."""
        node = add(part, label)
        assembly.on_shaft(node["bore"], screw["axis"], at=thick + at, flip=flip, contact=contact)
        return node

    out = plate.thickness + thick
    put(spacer(round(2 * middle - end - out, 3)), "spacer", out)
    near = put(bearing(), "near_bearing", 2 * middle - end + wide, flip=True)
    put(between, "washer", 2 * middle - end + wide)
    far = put(bearing(), "far_bearing", end - wide)
    put(nut, "nut", end, contact="thread")
    tube = RollerTube(
        stock_id="wcp.aluminium-roller-tube", outside_diameter=IDLER, inside_diameter=inch(0.875),
        length=IDLER_LENGTH, name="Belt idler",
    )  # fmt: skip
    turning = add(tube, "tube", {"idle"})
    half = (IDLER_LENGTH + between.thickness) / 2  # from a bearing's inner end to the other end of the tube
    assembly.on_shaft(turning["bore"], far["seat"], at=-half)
    assembly.on_shaft(near["seat"], turning["bore"], at=IDLER_LENGTH - half, flip=True)
    return turning["axis"]


# What it stands on ----------------------------------------------------------------------------------------


def _upright(robot: Assembly, side: str, y: float) -> Node:
    """Its own x is up and its y forward, from the pivot."""
    outline = tuple((z - PIVOT[1], x - PIVOT[0]) for x, z in UPRIGHT)
    plate = Plate(thickness=THICK, outline=outline, material="polycarbonate", name=f"Upright {side}")
    return robot.add(plate, f"{side}_upright", at=Frame.looking((PIVOT[0], y, PIVOT[1]), "+Y", "+Z"))


def bolt_on(robot: Assembly, places: dict[Ref, Node]) -> None:
    """Screw each ``mount_...`` to the side rail behind it, into rivet nuts, so that it comes off again."""
    for upright, rail in places.items():
        fasten(robot, upright, [rail], points=SCREWS, into="rivet_nut", reason="intake upright")


def _stand(robot: Assembly, frame_width: float) -> None:
    """Two side rails and two crossmembers, in the places where a 27.5 in drivetrain has them."""
    rail, other = (RectTube(length=inch(19), name="Stand rail") for _ in range(2))
    cross = RectTube(length=frame_width - inch(2), name="Stand crossmember")
    half, front = frame_width / 2 - inch(0.5), TAB[0] + rail.length / 2
    right = robot.add(rail, "right_rail", at=Frame.at(front - rail.length, -half, TAB[1]))
    left = robot.add(other, "left_rail", at=Frame.at(front, half, TAB[1]).turned(180))
    for name, x in (("rear_cross", -inch(4.78)), ("front_cross", inch(4.78))):
        tube = robot.add(cross, name)
        gusset_joint(robot, right, tube, at=rail.length / 2 + x)
        gusset_joint(robot, left, tube, at=rail.length / 2 - x, end="end")
    bolt_on(robot, {robot.exposed["mount_right"]: right, robot.exposed["mount_left"]: left})
