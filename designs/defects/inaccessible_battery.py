"""A battery that cannot come out: a brace between the arm's uprights passes 2 in above it."""

from designs.defects._arm_robot import arm_robot
from frccad.design import Design


def design(fault: bool = True) -> Design:
    """The robot with an arm."""
    return arm_robot(brace_at=(70.0, -155.0)) if fault else arm_robot()
