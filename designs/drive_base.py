"""The team's standard drive base: four MK4i modules, a tube frame, a battery and bumpers."""

from typing import Literal

from frccad.design import Design
from frccad.generators.bumpers import BumperRules
from frccad.generators.drivetrain import swerve_drivetrain
from frccad.rules import load_season
from frccad.units import inch


def design(
    length: float = inch(27.5),
    width: float = inch(27.5),
    ratio: str = "L2",
    motor: Literal["rev.neo-vortex", "rev.neo-v1-1"] = "rev.neo-vortex",
    season: int = 2026,
) -> Design:
    """A square swerve base. Length runs front to back, width side to side, both without bumpers.

    Until a season's manual is out, its bumpers are planning estimates and the boards are marked DO NOT CUT.
    """
    rules = BumperRules.from_season(load_season(season), allow_estimates=True)
    base = swerve_drivetrain(length=length, width=width, ratio=ratio, motor=motor, bumper_rules=rules)
    return Design(base, season=season)
