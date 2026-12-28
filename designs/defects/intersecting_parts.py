"""A second brace that runs through the edge of the roller's wheels: it is 18 mm too far forward."""

from designs import demo_roller
from frccad.design import Design
from frccad.generators.structure import brace

GOOD, BAD = 52.0, 70.0  # mm in front of the middle of the plates


def design(fault: bool = True) -> Design:
    """The powered roller of demonstration B, with one more brace low down between wheels and gearbox."""
    good = demo_roller.design()
    right, left = (good.assembly.nodes[n] for n in ("right_plate", "left_plate"))
    spot = right["top"].shifted(x=BAD if fault else GOOD, y=-32)
    brace(good.assembly, spot, left["bottom"], turn=90, name="front_brace")  # flat, under the belt's idler
    return good
