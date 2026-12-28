"""What a mechanism carries that is not drawn as a part of it: a game piece in a claw, or a robot on a hook.

The checks weigh every part that is drawn. Say here what else hangs on a mechanism::

    from frccad.calc.loads import Carries
    from frccad.calc.shafts import declare

    declare(robot, Carries(claw["front"].shifted(z=inch(5)), mass_kg=4.1, what="CRATE"))

A game piece that is drawn inside a subassembly that moves counts by itself. Do not declare it again.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from frccad.core.assembly import Ref


@dataclass(frozen=True, slots=True)
class Carries:
    """A mass at a point that moves with a part. Hand it to :func:`frccad.calc.shafts.declare`.

    ``at`` is a face or hole of the part that holds it, shifted to the middle of the thing. ``mass_kg`` of
    zero says that this mechanism carries nothing. At the ``load`` end of a winch's rope it is what hangs
    there, and at the hook of a climber it is the whole robot.

    ``planned`` marks the load that a generator was asked for, such as the one of a winch. It counts until the
    design says what really hangs there, or draws what the rope pulls.
    """

    at: Ref
    mass_kg: float
    what: str
    planned: bool = False

    def __post_init__(self) -> None:
        if not (math.isfinite(self.mass_kg) and self.mass_kg >= 0):
            raise ValueError(f"mass_kg of {self.what} must be zero or more, not {self.mass_kg:g}")
