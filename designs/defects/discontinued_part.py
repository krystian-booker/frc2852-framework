"""A gearbox with a motor that REV no longer makes: the NEO V1.1, listed as discontinued and out of stock.

``procurement.supply`` reports it as not checked, because the shop may still have one. The buying list of
``frc-cad bom`` says so too.
"""

from designs import demo_roller
from designs.defects._plant import change_gearbox
from frccad.design import Design


def design(fault: bool = True) -> Design:
    """The powered roller of demonstration B."""
    good = demo_roller.design()
    if fault:
        change_gearbox(good.assembly, "drive_gearbox", motor="rev.neo-v1-1", current_limit_a=40)
        good.circuits = []  # its controller goes on a tray, which is not drawn
    return good
