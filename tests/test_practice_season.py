"""A new season with an unusual game piece can be loaded, and a drivetrain judged by it the same evening.

The season is STOCKROOM, the invented practice game in tests/data/practice_2099. Its manual has sections and
no pages, its rules are called R1 to R9, its game piece is a cube, and it says nothing about foam in bumpers.
"""

from __future__ import annotations

import json
import shutil
from pathlib import Path

import pytest
from typer.testing import CliRunner

from frccad.checks.findings import Severity
from frccad.core.assembly import Assembly
from frccad.core.frames import Frame
from frccad.design import load_design
from frccad.generators.bumpers import BumperRules
from frccad.rules import check_manual, compare_manuals, load_season
from frccad.rules.__main__ import app
from frccad.rules.carry import Stop, carry, touched
from frccad.rules.field import field_element, game_piece
from frccad.units import inch, to_inch, to_lb
from frccad.values import MissingDataError

ROOT = Path(__file__).parents[1]
DATA = ROOT / "tests" / "data" / "practice_2099"
MANUAL = DATA / "manual.md"


@pytest.fixture
def at_kickoff(tmp_path, monkeypatch) -> Path:
    """The practice season's folder, beside the real ones, where ``frc-cad`` looks for them."""
    for name in ("seasons", "team"):
        shutil.copytree(ROOT / name, tmp_path / name)
    folder = tmp_path / "seasons" / "2099"
    shutil.copytree(DATA, folder)
    monkeypatch.chdir(tmp_path)
    return folder


def test_the_practice_season_says_that_it_is_invented():
    season = load_season(DATA)
    assert season.year == 2099
    assert "practice" in season.info.game
    for file in DATA.glob("*.*"):
        if file.name != "amendments.yaml":
            assert "invented" in file.read_text(encoding="utf-8")[:700].lower(), file.name
    assert 2099 not in {int(p.name) for p in (ROOT / "seasons").iterdir() if p.is_dir()}


def test_its_game_piece_is_a_cube_with_what_is_not_known(at_kickoff):
    crate = game_piece(2099, "CRATE")
    low, high = crate.bounds()
    assert [to_inch(b - a) for a, b in zip(low, high, strict=True)] == pytest.approx([10, 10, 10])
    assert to_lb(crate.mass_properties().mass.value or 0) == pytest.approx(1.4)
    assert set(crate.unknown) == {"stiffness", "friction"}
    assert to_inch(game_piece(2099, "CRATE", size="largest").bounds()[1][0]) == pytest.approx(5.125)
    low, high = field_element(2099, "RACK").bounds()
    assert to_inch(high[0]) == pytest.approx(7)  # the front edge of both shelves
    assert low[2] == 0


def test_a_crate_on_a_shelf_touches_it_and_one_that_is_too_low_is_found(at_kickoff):
    """The low shelf is 12 in up and its front edge at x = 7. A CRATE is 10 in, so its middle is 17 in up."""
    rack = Assembly("rack")
    rack.add(field_element(2099, "RACK"), "rack", at=Frame.identity())
    crate = game_piece(2099, "CRATE")
    way = [Stop(at=Frame.at(inch(20), z=inch(17))), Stop(at=Frame.at(inch(2), z=inch(17)))]
    assert touched(carry(rack, crate, way)) == {"rack": 0.0}
    lower = [Stop(at=Frame.at(inch(20), z=inch(16.5))), Stop(at=Frame.at(inch(2), z=inch(16.5)))]
    assert touched(carry(rack, crate, lower)) == {"rack": pytest.approx(inch(0.5), abs=0.1)}


def test_bumpers_are_planned_as_last_year_where_the_manual_says_nothing(at_kickoff):
    """R6 gives a height and a place, and no foam, no backing and no depth."""
    for other in at_kickoff.parent.iterdir():  # a season that is added later is not asked instead
        if other.name.isdigit() and 2026 < int(other.name) < 2099:
            shutil.rmtree(other)
    season, last = load_season(2099), BumperRules.from_season(load_season(2026))
    with pytest.raises(MissingDataError, match=r"R6\.padding_depth_min \(2\.25 in, as in 2026\).*allow_est"):
        BumperRules.from_season(season)
    planned = BumperRules.from_season(season, allow_estimates=True)
    assert planned.foam_depth_min == last.foam_depth_min
    assert "R6.padding_depth_min (2.25 in, as in 2026)" in planned.estimates
    assert not any("zone" in e for e in planned.estimates)  # the manual gives these


def test_a_bumper_limit_that_nobody_wrote_down_is_asked_for(at_kickoff):
    rules = at_kickoff / "rules.yaml"
    text = rules.read_text(encoding="utf-8")
    check = "  - {evaluator: bumper_extension, limit: bumper_extension_max}\n"
    assert check in text
    rules.write_text(text.replace(check, ""), encoding="utf-8")
    with pytest.raises(MissingDataError, match=r"write \{unknown: true, unit: in\} in rules\.yaml"):
        BumperRules.from_season(load_season(2099), allow_estimates=True)


def test_the_standard_drivetrain_is_judged_by_the_new_season(at_kickoff):
    """It stopped with "R6.small_gap_max is unknown", so nothing could be judged on the first evening."""
    design = load_design(str(ROOT / "designs" / "drive_base.py"), {"season": "2099"})
    boards = [p.part.description for p in design.assembly.parts() if "bumper board" in p.part.description]
    assert boards
    assert all("DO NOT CUT" in b for b in boards)
    told = [f for f in design.validate(only=["rules"]).findings() if f.message.startswith("R6: ")]
    waiting = " / ".join(f.message for f in told if f.severity is Severity.UNRESOLVED)
    for what in ("the largest gap", "foam depth", "backing height", "bumper depth is", "furthest hard part"):
        assert what in waiting
    assert "the bottom of the bumper foam is 1.62 in" in " / ".join(f.message for f in told)
    assert not [f for f in told if f.severity is Severity.ERROR]
    assert all("ask FIRST in the Q&A" in (f.fix or "") for f in told if "is not known" in f.message)


# The manual -----------------------------------------------------------------------------------------------


def test_a_manual_that_is_a_text_file_is_compared_rule_by_rule(at_kickoff):
    found = check_manual(load_season(2099), MANUAL)
    assert found.ok, found.text()
    assert found.numbered == 12
    assert "every quote is where the package says" in found.text()


def test_an_update_of_a_text_manual_is_found(at_kickoff):
    text = MANUAL.read_text(encoding="utf-8")
    text = text.replace("no longer than 112.0 in", "no longer than 110.0 in").replace(
        "- **R9** The control", "- **R10** A ROBOT has a bell.\n- **R9** The control"
    )
    assert text.count("**G3**") == 1
    text = text.replace("- **G3**", "## 7 Dents\n\n- **G3**")
    changed = at_kickoff / "changed.txt"
    changed.write_text(text, encoding="utf-8")
    found = check_manual(load_season(2099), changed)
    assert not found.ok
    assert set(found.missing) == {"R2"}
    assert found.unlisted == ("R10",)
    assert found.moved == {"G3": "the quote is in section 7, not 5"}
    assert compare_manuals(MANUAL, changed)["R10"] == "new rule: - **R10** A ROBOT has a bell."


def test_a_file_without_rule_numbers_is_not_passed(at_kickoff):
    empty = at_kickoff / "letter.txt"
    empty.write_text("Dear teams", encoding="utf-8")
    found = check_manual(load_season(2099), empty)
    assert not found.ok
    assert "go through the manual by hand" in found.text()


# The commands ---------------------------------------------------------------------------------------------


def test_the_commands_show_the_season_and_its_game_piece(at_kickoff):
    def run(*words: str) -> str:
        done = CliRunner().invoke(app, list(words))
        assert done.exit_code == 0, done.output
        return done.output

    crate = run("show", "2099", "CRATE")
    assert "side: 10 +/- 0.25 in  (section 2)" in crate
    assert "stiffness: unknown  (not published (section 6))" in crate
    assert crate in run("show", "2099")
    assert json.loads(run("show", "2099", "CRATE", "--json"))["values"]["mass"]["tolerance"] == 0.1
    assert "every quote is where" in run("manual", "2099", str(MANUAL))
    wrong = CliRunner().invoke(app, ["show", "2099", "CRAT"])
    assert wrong.exit_code == 2
    assert "R9, G1, G2, G3, CRATE, RACK" in wrong.output
