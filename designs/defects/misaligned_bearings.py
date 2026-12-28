"""A roller that will bind: one of its two bearing holes was drilled 0.8 mm out of place."""

from dataclasses import replace

from designs import demo_roller
from designs.defects._plant import holes_in
from frccad.design import Design

ERROR = 0.8  # mm: what careful marking out by hand gives, without a drill guide


def design(fault: bool = True) -> Design:
    """The powered roller of demonstration B."""
    good = demo_roller.design()
    if fault:
        holes = holes_in(good.assembly, "left_plate")
        (bearing,) = (i for i, hole in enumerate(holes) if hole.reason == "roller bearing")
        holes[bearing] = replace(holes[bearing], x=holes[bearing].x + ERROR)
    return good
