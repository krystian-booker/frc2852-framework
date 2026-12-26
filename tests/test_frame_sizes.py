"""Which frames the standard drivetrain and its power panel fit, by the perimeter that a season allows.

    uv run python tests/test_frame_sizes.py        # builds and checks every row, and prints the table

The table is in ``docs/guides/integration.md``, and the tests here compare the two. Each frame has bumpers and
is judged by the rules of 2026, with two changes: the largest perimeter, and no roboRIO.
"""

from copy import deepcopy
from pathlib import Path

import pytest

from frccad.checks.findings import Severity
from frccad.checks.interference import find_overlaps
from frccad.checks.suite import validate
from frccad.core.assembly import Assembly
from frccad.core.frames import Frame
from frccad.generators.bumpers import BumperRules
from frccad.generators.drive_wiring import (
    battery_cables,
    hub_channel,
    motor_leads,
    power_panel,
    systemcore_on_pan,
)
from frccad.generators.drivetrain import (
    PANEL_FITS,
    SwerveDrivetrain,
    largest_frame,
    perimeter_margin,
    swerve_drivetrain,
)
from frccad.generators.electronics import where_in
from frccad.parts.stock import Plate
from frccad.rules import load_season
from frccad.rules.package import Season
from frccad.units import inch, to_inch

GUIDE = Path(__file__).parents[1] / "docs" / "guides" / "integration.md"
LIMITS = (120, 116, 112, 110, 108, 106, 104, 100, 96)  # in all round
HEAD = """\
| Largest perimeter | Frame to build, length x width | Its string, with 0.22 in for the saw | \
Frame, belly pan, battery tray, bumpers | Power panel, Systemcore, main wires |
|---|---|---|---|---|"""


def season_with(limit: float) -> Season:
    """The rules of 2026 with another largest perimeter, in inches."""
    season = deepcopy(load_season(2026))
    rule = season.rules["R104"]
    most = rule.parameters["perimeter_max"].model_copy(update={"value": float(limit)})
    season.rules["R104"] = rule.model_copy(update={"parameters": {**rule.parameters, "perimeter_max": most}})
    del season.rules["R701"]  # it asks for a roboRIO, and from 2027 Systemcore replaces that
    return season


def frame(length: float, width: float) -> SwerveDrivetrain:
    rules = BumperRules.from_season(load_season(2026))
    return swerve_drivetrain(
        length=inch(length), width=inch(width), ratio="L2", motor="rev.neo-vortex", bumper_rules=rules
    )


def wired(length: float, width: float) -> SwerveDrivetrain:
    base = frame(length, width)
    panel = power_panel(base)
    systemcore_on_pan(base)
    battery_cables(base, panel)
    motor_leads(base, panel)
    return base


def errors(robot: Assembly, limit: float, base: SwerveDrivetrain, prefix: str = "") -> list[str]:
    report = validate(robot, season=season_with(limit), circuits=base.circuits(prefix))
    assert not [f.message for f in report.findings() if "saw cuts" in f.message]  # the margin is enough
    return [f.message for f in report.findings(Severity.ERROR)]


def row(limit: float) -> str:
    """One line of the table: builds the frame, checks it, and says what came out."""
    length, width = (to_inch(size) for size in largest_frame(inch(limit)))
    string = 2 * (length + width) + to_inch(perimeter_margin())
    try:
        base = wired(length, width)
        panel = ""
    except ValueError:
        base, panel = frame(length, width), "does not fit"
    found = f"{len(errors(base, limit, base))} errors"
    return f"| {limit} in | {length:g} x {width:g} in | {string:.2f} in | {found} | {panel or found} |"


@pytest.mark.parametrize("limit", LIMITS)
def test_the_table_of_frames_is_what_comes_out(limit):
    text = GUIDE.read_text(encoding="utf-8")
    assert HEAD in text
    assert row(limit) in text, "run: uv run python tests/test_frame_sizes.py"


def test_these_tests_do_see_a_frame_that_is_over_the_limit():
    """The planted fault: 109.5 in all round, where 108 is allowed."""
    base = frame(27.25, 27.5)
    [found] = errors(base, 108, base)
    assert "109.50 in; the maximum is 108.00 in" in found


@pytest.mark.parametrize("size", [(26.6, 23.75), (30, 24), (36.2, 23.75), (26.6, 33.25)])
def test_the_panel_and_the_main_wires_fit_every_frame_that_they_promise(size):
    """The four corners of what they fit. By hand: the last two are 119.9 and 119.7 in all round."""
    base = wired(*size)
    assert errors(base, 120.2, base) == []


@pytest.mark.parametrize("size", [(27.25, 27.5), (26.75, 26), (26.75, 25), (26.6, 23.75), (30, 24)])
def test_a_hand_reaches_every_bumper_screw_and_can_take_it_out(size):
    """The bumpers come off between matches. Each screw is 2 in long. The power panel is 1 in above it."""
    base = wired(*size)
    assert len(base.bumper_screws) == 8
    way_out = Plate(thickness=inch(0.4), size=(inch(1.7), inch(0.4)), material="PETG")
    hand = Plate(thickness=inch(5), size=(inch(0.9), inch(0.4)), material="PETG")
    for i, (x, y, z) in enumerate(base.bumper_screws):
        turn = (0 if x < 0 else 180) if abs(x) > inch(8) else (90 if y < 0 else -90)  # X is inwards
        head = Frame.at(x, y, z).turned(turn)
        base.add(way_out, f"probe_out_{i}", at=head @ Frame.at(inch(1.15), 0, -inch(0.2)))
        base.add(hand, f"probe_hand_{i}", at=head @ Frame.at(inch(0.75), 0, inch(0.3)))
    devices = ("power/", "systemcore", "battery")
    near = [p for p in base.parts() if p.path.startswith((*devices, "probe_"))]
    assert {"power/plate", "power/pdh", "systemcore"} <= {p.path for p in near}
    met = [(o.a, o.b) for o in find_overlaps(near, exact=False)]
    assert [
        pair for pair in met if any(n.startswith("probe_") for n in pair) and not _both_probes(pair)
    ] == []


def _both_probes(pair: tuple[str, str]) -> bool:
    return all(name.startswith("probe_") for name in pair)


def test_a_short_wide_frame_is_built_long_and_turned():
    """The battery has no room along a frame 24 in long, and any side of a swerve can be its front."""
    with pytest.raises(ValueError, match=r"30 in long and 24 in wide.*turned\(90\)"):
        wired(24, 30)
    robot, base = Assembly("robot"), wired(30, 24)
    robot.add(base, "drive", at=Frame.identity().turned(90))
    assert errors(robot, 110, base, "drive") == []


@pytest.mark.parametrize(
    ("size", "told"),
    [
        ((26.5, 26.5), "Make it 26.75 in long and 26.25 in wide, which has the same perimeter"),
        ((30, 22), "Make it 28.25 in long and 23.75 in wide, which has the same perimeter"),
        ((24.75, 25), "The smallest to use is 26.75 x 23.75 in, or 101 in all round"),
    ],
)
def test_a_frame_that_is_too_small_for_the_panel_hears_which_one_is_not(size, told):
    with pytest.raises(ValueError, match="does not fit a frame") as problem:
        power_panel(frame(*size))
    assert told in str(problem.value)


def test_the_largest_frame_keeps_the_margin_and_has_room_for_the_panel():
    """By hand for 108 in: (108 - 0.22) / 2 = 53.89, so 53.75 in for both sides, and 26.75 + 27 is that."""
    assert [to_inch(v) for v in largest_frame(inch(108))] == pytest.approx([26.75, 27])
    assert [to_inch(v) for v in largest_frame(inch(110))] == pytest.approx([27.25, 27.5])
    for limit in range(102, 125):
        length, width = largest_frame(inch(limit))
        assert 0 <= inch(limit) - perimeter_margin() - 2 * (length + width) < inch(0.5)
        assert length >= PANEL_FITS[0]
        assert width >= PANEL_FITS[1]


@pytest.mark.parametrize("limit", [101, 95, 94, 90, 87])
def test_below_the_power_panel_the_largest_frame_still_holds_four_modules(limit):
    length, width = largest_frame(inch(limit))
    assert 0 <= inch(limit) - perimeter_margin() - 2 * (length + width) < inch(0.5)
    frame(to_inch(length), to_inch(width))  # it builds


def test_a_perimeter_that_is_too_small_for_four_modules_gets_no_frame():
    with pytest.raises(ValueError, match=r"no frame .* 80 in. The smallest is 23.5 in long and 19.5 in wide"):
        largest_frame(inch(80))


def test_one_channel_of_the_hub_is_free_in_every_frame():
    """``generators.drive_wiring`` promises -3 in on the left side. A pair of 12 AWG is 0.27 in thick."""
    for width in (23.75, 25, 27.5):
        base = wired(27.25, width)
        hub = base.nodes["power"]
        here = where_in(base, hub_channel(base, hub, "left", -3))
        ends = [
            where_in(base, j.fixed)
            for j in base.joins
            if j.moving.node.name.endswith("_power") and j.moving.name == "end"
        ]
        assert len(ends) == 8
        assert min(abs(y - here[1]) for x, y, _ in ends if abs(x - here[0]) < 0.1) > 0.4


if __name__ == "__main__":
    print(HEAD)
    for limit in LIMITS:
        print(row(limit), flush=True)
