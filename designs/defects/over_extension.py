"""An arm that reaches 13.2 in past the frame. The 2026 rules allow 12 in."""

from designs.defects._arm_robot import arm_robot
from frccad.design import Design


def design(fault: bool = True, reach: float = 470.0) -> Design:
    """The robot with an arm. ``reach`` is from its axis to its tip."""
    return arm_robot(reach=reach) if fault else arm_robot()
