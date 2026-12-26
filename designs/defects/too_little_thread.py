"""Gearbox screws that hold by three threads: 3/8 in long, where the plate alone takes 1/4 in."""

from designs import demo_roller
from designs.defects._plant import change
from frccad.design import Design
from frccad.units import inch


def design(fault: bool = True, length: float = inch(0.375)) -> Design:
    """The powered roller of demonstration B. Its own gearbox screws are 3/4 in long."""
    good = demo_roller.design()
    if fault:
        for i in (1, 2, 3, 4):
            change(good.assembly, f"drive_gearbox_mount_screw_{i}", length=length)
    return good
