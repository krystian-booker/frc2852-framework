"""A shelf drawn in 3/8 in polycarbonate, which the team does not keep: the rack stops at 1/4 in."""

from designs import demo_structure
from frccad.design import Design
from frccad.generators.fastening import fasten
from frccad.parts.stock import Plate
from frccad.units import inch

GOOD, BAD = inch(0.25), inch(0.375)  # thickness


def design(fault: bool = True) -> Design:
    """The tube frame of demonstration A, with a shelf on its rear crossmember."""
    frame = demo_structure.design()
    tube = frame.nodes["rear_cross"]
    shelf = Plate(
        thickness=BAD if fault else GOOD, size=(inch(6), inch(3)), material="polycarbonate", name="Shelf",
        part_id="DEF-001",
    )  # fmt: skip
    node = frame.add(shelf, "shelf")
    frame.mount(node["bottom"], tube["top"].shifted(x=inch(9)))
    fasten(frame, node["top"], [tube], points=[(-inch(2), 0), (inch(2), 0)], crush="sleeve", only_here=True)
    return Design(frame)
