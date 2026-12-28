"""Demonstration A: a riveted tube frame with a bolted-on mounting plate."""

from frccad.core.assembly import Assembly
from frccad.core.frames import Frame
from frccad.generators.fastening import fasten
from frccad.generators.structure import gusset_joint
from frccad.parts.stock import Plate, RectTube
from frccad.units import inch

HALF = inch(0.5)  # half of a 1 in tube
HEIGHT = inch(3)  # of the middle of the tubes above the floor


def design(length: float = inch(24), width: float = inch(20)) -> Assembly:
    """Two rails and three crossmembers of 1x2 tube. Sizes are to the outside of the frame."""
    frame = Assembly("structure demo")
    rail = RectTube(length=length, name="Rail", part_id="DMA-001")
    cross = RectTube(length=width - inch(2), name="End crossmember", part_id="DMA-002")
    middle = RectTube(length=width - inch(2), name="Middle crossmember", part_id="DMA-003")

    right = frame.add(rail, "right_rail", at=Frame.at(0, -(width / 2 - HALF), HEIGHT))
    left = frame.add(
        rail, "left_rail", at=Frame.at(length, width / 2 - HALF, HEIGHT).turned(180)
    )  # the same part
    spots = {
        "rear_cross": (cross, HALF),
        "middle_cross": (middle, length / 2),
        "front_cross": (cross, length - HALF),
    }
    for name, (part, at) in spots.items():
        tube = frame.add(part, name)
        gusset_joint(frame, right, tube, at=at)
        gusset_joint(frame, left, tube, at=length - at, end="end")

    plate = frame.add(
        Plate(thickness=inch(0.25), size=(inch(6), inch(3)), material="polycarbonate", name="Mounting plate",
              part_id="DMA-004"), "plate",
    )  # fmt: skip
    frame.mount(plate["bottom"], frame.nodes["middle_cross"]["top"].shifted(x=width / 2 - inch(1)))
    points = [(-inch(2), 0.0), (0.0, 0.0), (inch(2), 0.0)]
    fasten(frame, plate["top"], [frame.nodes["middle_cross"]], points=points, crush="sleeve")
    return frame
