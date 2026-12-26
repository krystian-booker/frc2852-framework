"""An intake that nothing but software stops at the bottom: the lower stop block was left out."""

from designs import demo_intake
from designs.defects._plant import leave_out
from frccad.design import Design


def design(fault: bool = True) -> Design:
    """The swinging intake of demonstration C."""
    good = demo_intake.design()
    if fault:
        leave_out(good.assembly, "down_stop")
    return good
