"""An arm geared down until it breaks its own gearbox: 81:1 where 9:1 was enough, on the same 80 A limit."""

from designs import demo_intake
from designs.defects._plant import change_gearbox
from frccad.design import Design


def design(fault: bool = True, current_limit_a: float = 80) -> Design:
    """The swinging intake of demonstration C. Lower the limit to see what the report's advice does."""
    good = demo_intake.design()
    if fault:
        change_gearbox(good.assembly, "deploy_drive_gearbox", stages=(9, 9), current_limit_a=current_limit_a)
    return good
