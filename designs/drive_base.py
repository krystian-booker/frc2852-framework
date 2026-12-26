"""The team's standard drive base: four MK4i modules, a tube frame, a battery and bumpers."""

from typing import Literal

from frccad.design import Design
from frccad.generators.bumpers import BumperRules
from frccad.generators.drivetrain import swerve_drivetrain
from frccad.rules import load_season
from frccad.units import inch


def design(
    length: float = inch(27.25),
    width: float = inch(27.25),
    ratio: str = "L2",
    motor: Literal["rev.neo-vortex", "rev.neo-v1-1"] = "rev.neo-vortex",
    season: int = 2026,
) -> Design:
    """A square swerve base. Length runs front to back, width side to side, both without bumpers.

    A string round it is 109 in, and 2026 allows 110. Saw cuts and drill guides may add 0.22 in
    (``generators.drivetrain.perimeter_margin``), so do not make it 27.5 in square. For another season's
    limit, ``docs/guides/integration.md`` has a table of frames.

    Until a season's manual is out, its bumpers are planning estimates and the boards are marked DO NOT CUT.
    """
    rules = BumperRules.from_season(load_season(season), allow_estimates=True)
    base = swerve_drivetrain(length=length, width=width, ratio=ratio, motor=motor, bumper_rules=rules)
    # A NEO needs a SPARK MAX somewhere on the robot, and this base does not say where, so its wiring is open.
    circuits = base.circuits() if motor == "rev.neo-vortex" else None
    return Design(base, season=season, circuits=circuits)
