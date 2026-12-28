"""A good robot to spoil: the standard drive base with an arm that swings from straight up to level."""

from frccad.calc.loads import Carries
from frccad.calc.shafts import declare
from frccad.core.assembly import Assembly, Joint, Node
from frccad.core.frames import Frame
from frccad.design import Design
from frccad.generators.bumpers import BumperRules
from frccad.generators.drivetrain import swerve_drivetrain
from frccad.generators.fastening import fasten, rivet
from frccad.generators.pivots import pivot, plan_pivot_drive, stop_block, uprights_apart
from frccad.generators.structure import brace
from frccad.inventory import availability
from frccad.parts.gussets import Gusset
from frccad.parts.stock import Plate, RectTube
from frccad.rules import load_season
from frccad.units import inch

SEASON = 2026
FRAME = inch(27.5)
THICK = inch(0.25)
PIVOT = (215.0, 225.0)  # x and z of the axis: an arm that lies level clears the bumper by 20 mm
WIDE = 174.0  # over the arm's two plates
HALF = 36.0  # half the depth of an arm plate
RIVETS = [0, 6, 16, 8, 9, 10]  # of a T gusset's holes: three along the bar, clear of the bumper bolts


def arm_robot(reach: float = 415.0, brace_at: tuple[float, float] = (60.0, -90.0)) -> Design:
    """``reach`` is from the axis to the arm's tip. ``brace_at`` is where the uprights' brace goes: how far
    above the axis, and how far in front of it."""
    rules = BumperRules.from_season(load_season(SEASON))
    robot = swerve_drivetrain(
        length=FRAME,
        width=FRAME,
        ratio="L2",
        motor="rev.neo-vortex",
        bumper_rules=rules,
        front_bolts=(-90, 90),
        name="arm robot",  # clear of the short tubes under the arm
    )
    apart = uprights_apart(WIDE)
    right, left = _uprights(robot, apart)
    brace(robot, right["top"].shifted(*brace_at), left["bottom"], name="upright_brace")

    drive = plan_pivot_drive(
        mass_kg=1.5, reach=reach * 0.6, travel_deg=90, seconds=0.7, motor_at=(-60, -130),
        motors=["rev.neo-vortex"], availability=availability,
    )  # fmt: skip
    turning = pivot(
        robot, robot.add(_arm(reach), "arm"), start=right["top"], end=left["bottom"],
        arm_start="pivot_right", arm_end="pivot_left", joint=Joint("arm_angle", "revolute", 0, 90),
    )  # fmt: skip
    drive.install(robot, turning, left["top"], cam=1, name="arm_drive")
    declare(robot, Carries(turning.arm["pivot_right"], mass_kg=0, what="nothing"))
    stop_block(robot, turning, angle=-1.5, edge=(75, -HALF), facing=-90, name="up_stop")
    stop_block(robot, turning, angle=91.5, edge=(75, HALF), facing=90, name="down_stop")
    robot.configure("starting", arm_angle=0)
    robot.configure("extended", arm_angle=90)
    return Design(robot, season=SEASON)


def _arm(reach: float) -> Assembly:
    arm = Assembly("arm")
    outline = ((-40, -HALF), (reach, -HALF), (reach, HALF), (-40, HALF))

    def side(name: str, number: str, y: float) -> Node:
        plate = Plate(thickness=THICK, outline=outline, material="polycarbonate", name=name, part_id=number)
        lie = Frame.looking((0, 0, 0), "+Y", "+X")
        return arm.add(plate, name.lower().replace(" ", "_"), at=lie.shifted(z=y))

    right = side("Arm plate right", "DEF-011", -WIDE / 2)
    left = side("Arm plate left", "DEF-012", WIDE / 2 - THICK)
    for name, x in (("tie", 200), ("bar", reach - 20)):
        brace(arm, right["top"].shifted(x=x), left["bottom"], name=name)
    arm.expose("pivot_right", right["bottom"])
    arm.expose("pivot_left", left["top"])
    return arm


def _uprights(robot: Assembly, apart: float) -> tuple[Node, Node]:
    """Plates on short tubes between the front crossmember and the front rail. Their x is up, y forward."""
    cross, front = robot.nodes["crossmember_front"], robot.nodes["front_rail"]
    start, end = (robot.locate(n).origin[0] + s * inch(0.5) for n, s in ((cross, 1), (front, -1)))
    low = robot.locate(cross).origin[2] - PIVOT[1]  # of the tubes' middle, from the axis
    # The foot stands between the gussets, and the rest passes over them.
    outline = ((low - 22, -52), (low - 22, 80), (-92, 80), (-92, 100), (115, 100), (115, -190), (-110, -190),
               (-110, -52))  # fmt: skip
    out = []
    for name, number, sign, face in (("right", "DEF-013", -1, "top"), ("left", "DEF-014", 1, "bottom")):
        y = sign * (apart / 2 + THICK + inch(0.5))
        tube = robot.add(RectTube(length=end - start, name=f"Arm tube {name}"), f"{name}_tube")
        for rail, tip, side in ((cross, "start", "left"), (front, "end", "right")):
            at = robot.locate(rail).inverse().point((0, y, 0))[0]
            robot.mount(tube[tip], rail[side].shifted(x=at))
            gusset = robot.add(Gusset(kind="T-Shape"), f"{name}_{tip}_gusset")
            robot.mount(gusset["mount"], rail["top"].shifted(x=at), turn=0 if tip == "start" else 180)
            rivet(robot, gusset["top"], [rail, tube], only=RIVETS)
        plate = Plate(
            thickness=THICK, outline=outline, material="polycarbonate", name=f"Upright {name}",
            part_id=number,
        )  # fmt: skip
        inner = -apart / 2 - THICK if sign < 0 else apart / 2
        upright = robot.add(
            plate, f"{name}_upright", at=Frame.looking((PIVOT[0], inner, PIVOT[1]), "+Y", "+Z")
        )
        points = [(low, -sign * forward) for forward in (-38, 14, 66)]
        fasten(robot, upright[face], [tube], points=points, crush="sleeve")
        out.append(upright)
    return out[0], out[1]
