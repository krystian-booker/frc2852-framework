"""A hole that will break out of its plate: its middle is 0.15 in from the edge."""

from designs import demo_structure
from designs.defects._plant import holes_in
from frccad.core.features import DrilledHole
from frccad.core.interfaces import Hole
from frccad.design import Design
from frccad.units import inch


def design(fault: bool = True, edge: float = inch(0.15)) -> Design:
    """The tube frame of demonstration A, with a hole for a cable tie in its 6 in mounting plate."""
    frame = demo_structure.design()
    hole = DrilledHole(
        "top", inch(3) - (edge if fault else inch(0.6)), inch(0.9), Hole(5.0), reason="open: cable tie"
    )
    holes_in(frame, "plate").append(hole)
    return Design(frame)
