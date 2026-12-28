"""An arm that is clear at both ends of its travel and hits a brace in between.

Drawings of the arm up and of the arm down both look right, so this fault is easy to miss by eye.
"""

from designs.defects._arm_robot import arm_robot
from frccad.design import Design


def design(fault: bool = True) -> Design:
    """The robot with an arm."""
    return arm_robot(brace_at=(80.0, 74.0)) if fault else arm_robot()
