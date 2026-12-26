"""A gearbox that cannot be bolted on: the holes for it are on a 1.875 in circle, and it has a 2 in one.

1.875 in is the other common FRC bolt circle, and the angles are right, so the plate looks correct.
"""

from dataclasses import replace

from designs import demo_roller
from designs.defects._plant import holes_in
from frccad.design import Design
from frccad.units import inch

RIGHT, WRONG = inch(2), inch(1.875)


def design(fault: bool = True) -> Design:
    """The powered roller of demonstration B."""
    good = demo_roller.design()
    if fault:
        holes = holes_in(good.assembly, "left_plate")
        shaft = next(hole for hole in holes if hole.reason == "drive shaft")
        for i, hole in enumerate(holes):
            dx, dy = hole.x - shaft.x, hole.y - shaft.y
            if abs(dx**2 + dy**2 - (RIGHT / 2) ** 2) < 1:
                x, y = shaft.x + dx * WRONG / RIGHT, shaft.y + dy * WRONG / RIGHT
                holes[i] = replace(hole, x=x, y=y)
    return good
