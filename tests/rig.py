"""Small mechanisms with round numbers, for tests of what drives them and what they weigh.

Everything hangs on a post that stands along the robot, seen from its right: x is forward and y is up.
"""

from frccad.calc.transmission import chain_center_distance
from frccad.core.assembly import Assembly, Joint, Node
from frccad.core.frames import Frame
from frccad.parts.chain import chain_around
from frccad.parts.planetary import MaxPlanetary
from frccad.parts.sprockets import Sprocket
from frccad.parts.stock import Plate
from frccad.units import inch

NEO = "rev.neo-v1-1"
LONG, WIDE, THICK = 600.0, 50.0, 6.35  # mm, of the arm
ARM_KG = LONG * WIDE * THICK * 2700e-9  # 6061-T6 is 2700 kg/m^3: 0.514 kg
FIRST, LAST = -LONG / 2, LONG / 2 - 40  # on the arm: its axis, and the claw's
BOLTED = {"component_id": "rev.25-sprocket", "part_number": "REV-21-1964"}  # 48 teeth, on a bolt circle
SMALL = {"component_id": "rev.25-sprocket", "part_number": "REV-21-2016"}  # 16 teeth, 1/2 in hex


def post(name: str = "rig") -> tuple[Assembly, Node]:
    """An assembly with a plate to hang things on. Its top faces the robot's right."""
    a = Assembly(name)
    return a, a.add(Plate(thickness=THICK, size=(300, 800)), "post", at=Frame.looking((0, 0, 0), "-Y", "+X"))


def arm(
    *, stages: tuple[int, ...] = (5, 5), amps: float | None = 40, motor: str = NEO, lower: float = -60,
    upper: float = 80, home: float = 0, **gearbox,
) -> tuple[Assembly, Node]:  # fmt: skip
    """A bar on a hinge at one end, level at zero and up at plus. A 16 to 48 tooth chain swings it."""
    a, hold = post()
    swing = a.add(Plate(thickness=THICK, size=(LONG, WIDE), name="Bar"), "arm")
    joint = Joint("swing", "revolute", lower, upper, home)
    a.mount(swing["bottom"].shifted(x=FIRST), hold["top"], gap=60, joint=joint)
    wheel = a.add(Sprocket(**BOLTED), "wheel")
    a.mount(wheel["mount"], swing["bottom"].shifted(x=FIRST), gap=20)
    drive(a, wheel, stages=stages, amps=amps, motor=motor, **gearbox)
    return a, swing


def drive(
    a: Assembly, wheel: Node, *, stages: tuple[int, ...], amps: float | None, motor: str = NEO,
    links: int = 98, name: str = "drive", **gearbox,
) -> Node:  # fmt: skip
    """A MAXPlanetary that turns a sprocket by a chain, from straight below it."""
    pitch = wheel["pitch"]
    apart = chain_center_distance(16, pitch.node.item.count, links, inch(0.25))  # type: ignore[union-attr]
    at = a.locate(wheel) @ pitch.frame
    if at.z_axis[1] < 0:  # the shaft of a motor in front of the post points into it
        at = at.flipped()
    unit = MaxPlanetary(
        motor=motor, stages=stages, current_limit_a=amps, output_shaft=inch(3), **gearbox
    ).assembly()
    x, y, z = at.origin
    box = a.add(unit, f"{name}_box", at=Frame.looking((x, y - 40, z - apart), "+Y", "+X"))
    turning = a.add(Sprocket(**SMALL), f"{name}_pinion")
    teeth = turning.item.interface("pitch").frame.origin[2]
    deep = (a.locate(box) @ box["output"].frame).inverse().point((x, y, z - apart))[2]
    a.on_shaft(turning["bore"], box["output"], at=deep - teeth)
    return chain_around(a, links=links, on=[turning, wheel], name=f"{name}_chain")


def claw(a: Assembly, arm: Node, *, ratio: float = -1.0, teeth: tuple[str, str] | None = None) -> Node:
    """A plate on a hinge at the end of the arm, kept level by a chain from a sprocket that stands still.

    ``ratio`` is what its joint says. ``teeth`` are the part numbers of the still sprocket and the claw's.
    """
    first, second = teeth or (BOLTED["part_number"], BOLTED["part_number"])
    hold = a.add(Plate(thickness=THICK, size=(200, 200), name="Claw"), "claw")
    joint = Joint("level", "revolute", -400, 400, follows="swing", ratio=ratio)
    a.mount(hold["bottom"].shifted(x=-80), arm["top"].shifted(x=LAST), gap=40, joint=joint)
    still = a.add(Sprocket(component_id="rev.25-sprocket", part_number=first), "still")
    turns = a.add(Sprocket(component_id="rev.25-sprocket", part_number=second), "turns")
    a.mount(turns["mount"], hold["bottom"].shifted(x=-80), gap=10)
    # On the post, in line with the other one and with the arm between them.
    x, y, _ = (a.locate(a.nodes["post"]) @ a.nodes["post"]["top"].frame).inverse().point(
        a.locate(turns).origin
    )  # fmt: skip
    across = a.nodes["post"]["top"].shifted(x=x - (LAST - FIRST), y=y)
    height = across.frame.inverse().point(
        a.locate(a.nodes["post"]).inverse().point(a.locate(turns).origin)
    )[2]  # fmt: skip
    a.mount(still["mount"], across, gap=height)
    small, large = still.item.count, turns.item.count  # type: ignore[union-attr]
    links = round(2 * (LAST - FIRST) / inch(0.25) + (small + large) / 2)
    chain_around(a, links=links + links % 2, on=[still, turns], name="level_chain")
    return hold
