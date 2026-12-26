"""A motor on 14 AWG wire behind a 40 A breaker. The wire can burn before the breaker opens."""

from dataclasses import replace

from designs import demo_roller
from frccad.design import Design


def design(fault: bool = True) -> Design:
    """The powered roller of demonstration B, judged by the 2026 rules."""
    good = demo_roller.design()
    good.season = 2026
    if fault:
        good.circuits = [replace(c, wire_awg=14) for c in good.circuits or ()]
    return good
