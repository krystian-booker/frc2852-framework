"""A belt that cannot reach round its wheels: 140 teeth where an idler and two pulleys were placed for 150."""

from designs import demo_roller
from designs.defects._plant import change
from frccad.design import Design


def design(fault: bool = True) -> Design:
    """The powered roller of demonstration B."""
    good = demo_roller.design()
    if fault:
        change(good.assembly, "drive_belt", teeth=140)
    return good
