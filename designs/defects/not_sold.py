"""A belt that nobody sells: 130 teeth fits, but it is to come from a maker whose list has no 130."""

from designs import demo_roller
from designs.defects._plant import change
from frccad.design import Design


def design(fault: bool = True) -> Design:
    """The powered roller of demonstration B."""
    good = demo_roller.design()
    if fault:
        change(good.assembly, "drive_belt", component_id="rev.gt2-3mm-belt", part_number=None)
    return good
