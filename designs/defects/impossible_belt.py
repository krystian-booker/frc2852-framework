"""A belt that cannot reach round its pulleys: 125 teeth between shafts that were placed for 130."""

from designs import demo_roller
from designs.defects._plant import change
from frccad.design import Design


def design(fault: bool = True) -> Design:
    """The powered roller of demonstration B."""
    good = demo_roller.design()
    if fault:
        change(good.assembly, "drive_belt", teeth=125)
    return good
