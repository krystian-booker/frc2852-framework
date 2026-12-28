"""The examples at the top of the drivetrain, electronics and sensor modules run as they are written."""

import importlib
import re
import textwrap

import pytest

from frccad.core.assembly import Assembly
from frccad.core.frames import Frame
from frccad.parts.stock import Plate

MODULES = [
    "checks.electrical", "generators.bumpers", "generators.drivetrain", "generators.electronics",
    "generators.sensor_mounts", "parts.battery", "parts.electrical", "parts.sensors", "parts.swerve",
]  # fmt: skip


@pytest.mark.parametrize("module", MODULES)
def test_the_example_at_the_top_of_the_module_runs(module):
    """The reader is taken to have a robot with a pan on it, a bracket, and the names used for them."""
    text = importlib.import_module(f"frccad.{module}").__doc__ or ""
    examples = re.findall(r"(?:^ {4}.*\n|^\n(?= {4}))+", text, re.MULTILINE)
    assert examples
    robot = Assembly("robot")
    known = {
        "robot": robot, "pan": robot.add(Plate(thickness=3, size=(400, 400)), "pan", at=Frame.identity()),
        "bracket": Plate(thickness=6, size=(60, 60)), "Frame": Frame, "wheelbase": 500.0, "track": 500.0,
    }  # fmt: skip
    for example in examples:
        exec(textwrap.dedent(example), known)
