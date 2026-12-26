"""A gearbox shaft that carries a tight belt on its free end: nobody drew the outer plate and its bearing."""

from designs import demo_roller
from designs.defects._plant import leave_out
from frccad.design import Design


def design(fault: bool = True) -> Design:
    """The powered roller of demonstration B."""
    good = demo_roller.design()
    if fault:
        leave_out(good.assembly, "drive_outer_plate", "drive_bearing")
    return good
