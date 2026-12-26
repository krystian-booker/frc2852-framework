"""A plate that lies on its tube with nothing to hold it: it was mounted, and nobody bolted it down.

``frc-cad validate`` does NOT report this yet. It counts a part that touches another as held.
"""

from designs import demo_structure
from designs.defects._plant import leave_out
from frccad.design import Design


def design(fault: bool = True) -> Design:
    """The tube frame of demonstration A."""
    frame = demo_structure.design()
    if fault:
        leave_out(frame, "plate_top")  # its screws, washers, sleeves, nuts and holes
    return Design(frame)
