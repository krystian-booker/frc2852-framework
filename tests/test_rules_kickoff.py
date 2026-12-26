"""The steps in docs/guides/season-updates.md work as printed: a new season at Kickoff, then a Team Update.

After step 5 the new package repeats last year's rules, so last year's package says what must be in it. None
of them counts until somebody has compared it with the new manual.
"""

from __future__ import annotations

import re
import shlex
import shutil
import textwrap
from pathlib import Path

import pytest
from test_rules_robots import build, circuits, provisional

from frccad.checks.findings import Severity
from frccad.generators.bumpers import BumperRules
from frccad.rules import Outcome, Season, SeasonDataError, diff_seasons, judge, load_season
from frccad.rules.package import seasons_dir
from frccad.rules.updates import package_problems, review_problems
from frccad.values import MissingDataError

GUIDE = Path(__file__).parent.parent / "docs" / "guides" / "season-updates.md"


def blocks(language: str, heading: str) -> list[str]:
    """The code blocks under one heading of the guide."""
    section = GUIDE.read_text(encoding="utf-8").partition(f"## {heading}\n")[2].partition("\n## ")[0]
    found = re.findall(rf"^ *```{language}\n(.*?)^ *```$", section, re.MULTILINE | re.DOTALL)
    return [textwrap.dedent(b) for b in found]


def carry_out(line: str, root: Path) -> None:
    """Do what a command of the guide does to files, without a shell, so that this runs on Windows too."""
    match shlex.split(line):
        case ["cp", source, target]:
            shutil.copy(root / source, root / target)
        case ["rm", target]:
            (root / target).unlink()
        case ["sed", "-n", "/^not_covered:/,$p", source, ">>", target]:
            text = (root / source).read_text(encoding="utf-8")
            with (root / target).open("a", encoding="utf-8") as file:
                file.write(text[text.index("\nnot_covered:") + 1 :])


@pytest.fixture
def converted(tmp_path) -> tuple[Season, Path]:
    """A provisional season after steps 3 to 5, and its folder."""
    shutil.copytree(seasons_dir() / "2026", tmp_path / "seasons" / "2026")
    folder = tmp_path / "seasons" / "2027"
    shutil.copytree(Path(provisional().origin), folder)
    # season.yaml comes before the sed command that adds to it; no other order matters.
    for block in blocks("yaml", "A new season at Kickoff"):
        if name := re.match(r"# (seasons/2027/\w+\.yaml)\n", block):
            (tmp_path / name[1]).write_text(block, encoding="utf-8")
        else:
            assert block.startswith("written_so_far: ["), block
    for block in blocks("sh", "A new season at Kickoff"):
        for line in block.splitlines():
            carry_out(line, tmp_path)
    return load_season(folder), folder


def written(folder: Path, line: str) -> Season:
    """The package after ``written_so_far`` is changed to this line. An empty one deletes it."""
    amendments = folder / "amendments.yaml"
    text, n = re.subn(r"(?m)^  written_so_far:[^\]]*\]\n", line, amendments.read_text(encoding="utf-8"))
    assert n == 1
    amendments.write_text(text, encoding="utf-8")
    return load_season(folder)


def first_evening() -> str:
    """The rules that step 6 says to write first, indented as in amendments.yaml."""
    (block,) = (b for b in blocks("yaml", "A new season at Kickoff") if b.startswith("written_so_far"))
    return textwrap.indent(block, "  ")


def test_last_years_rules_say_nothing_about_a_robot_until_they_are_compared(converted):
    season, _ = converted
    assert season.copied == list(season.rules)
    robot = build()
    report = judge(robot, season, circuits=circuits(robot))
    assert not report.ok
    assert not report.with_outcome(Outcome.PASS, Outcome.FAIL, Outcome.WARN, Outcome.PARTLY)
    height = report.rule("R104").first(Severity.UNRESOLVED)
    assert height is not None
    assert "still last year's rule" in height.message
    assert "still last year's" in review_problems(season)[0]
    with pytest.raises(MissingDataError, match=r"R402 \(still last year's\)"):
        BumperRules.from_season(season)


def test_the_first_evening_is_enough_to_judge_a_drivetrain(converted):
    """Step 6: the rules in its list count, and only they do."""
    _, folder = converted
    season = written(folder, first_evening())
    robot, last = build(), load_season(2026)
    report = judge(robot, season, circuits=circuits(robot))
    before = judge(robot, last, circuits=circuits(robot))
    for topic in ("size", "bumpers", "motors"):
        for id in (i for i, r in season.rules.items() if r.topic == topic and i not in season.copied):
            assert report.outcome(id) is before.outcome(id), id
    assert {season.rules[i].topic for i in season.copied} & {"size", "motors"} == set()
    assert BumperRules.from_season(season) == BumperRules.from_season(last)


def test_a_rule_waits_for_the_other_rules_that_it_measures_with(converted):
    """R104 is compared, but the bumper zone that says where the perimeter is, is still last year's."""
    _, folder = converted
    season = written(folder, "  written_so_far: [R104]\n")
    result = judge(build(), season).rule("R104")
    assert result.outcome is Outcome.UNRESOLVED
    assert "needs R101, R405, which is still last year's" in " ".join(f.message for f in result.findings)


def test_a_broken_rule_of_last_year_is_no_error_this_year(converted):
    season, folder = converted
    tall = build(height=40)
    assert judge(tall, load_season(2026)).outcome("R104") is Outcome.FAIL
    assert judge(tall, season).outcome("R104") is Outcome.UNRESOLVED
    assert judge(tall, written(folder, first_evening())).outcome("R104") is Outcome.FAIL


def test_a_package_is_signed_only_when_every_rule_is_written(converted):
    _, folder = converted
    with pytest.raises(SeasonDataError, match=r"which rules\.yaml does not have"):
        written(folder, "  written_so_far: [R999]\n")
    amendments = folder / "amendments.yaml"
    text = amendments.read_text(encoding="utf-8").replace("[R999]", "[R104]")
    signed = text.replace("review: null", "review: {by: Ana, on: 2027-01-10}")
    amendments.write_text(signed, encoding="utf-8")
    with pytest.raises(SeasonDataError, match="delete written_so_far"):
        load_season(folder)


def test_the_kickoff_steps_give_a_package_that_loads_and_judges(converted):
    _, folder = converted
    season = written(folder, "")
    assert season.label == "2027 BIOCORE, manual V0"
    assert sorted(p.name for p in folder.iterdir()) == [
        "amendments.yaml",
        "field.yaml",
        "rules.yaml",
        "season.yaml",
    ]
    last = load_season(2026)
    assert set(season.rules) == set(last.rules)
    assert set(season.info.not_covered) == set(last.info.not_covered)
    assert not [c for c in diff_seasons(last, season) if c.kind != "text"]
    assert package_problems(provisional(), season) == []

    robot = build()
    report = judge(robot, season, circuits=circuits(robot))
    assert report.outcome("R104") is Outcome.PASS  # so the perimeter: lines name real limits
    assert report.outcome("R405") is Outcome.PASS
    # Only the person's signature of step 10 is missing.
    assert review_problems(season) == [
        "the package itself, written from V0, has not been compared with the manual"
    ]
    assert [n.severity for n in report.notices if "no person has compared" in n.message] == [
        Severity.UNRESOLVED
    ]

    (signature,) = re.findall(r"`(review: \{.*?\})`", GUIDE.read_text(encoding="utf-8"))
    amendments = folder / "amendments.yaml"
    text = amendments.read_text(encoding="utf-8")
    amendments.write_text(text.replace("review: null", signature), encoding="utf-8")
    assert review_problems(load_season(folder)) == []


def test_the_team_update_steps_name_what_is_left_to_review(converted):
    _, folder = converted
    before = written(folder, "")
    entry, signed = (b for b in blocks("yaml", "When a Team Update comes out") if "TU05" in b)

    rules = (folder / "rules.yaml").read_text(encoding="utf-8")
    assert rules.count("starting_height_max: {value: 30") == 1
    rules = rules.replace("starting_height_max: {value: 30", "starting_height_max: {value: 28")
    (folder / "rules.yaml").write_text(rules, encoding="utf-8")
    assert len(package_problems(before, load_season(folder))) == 1  # not listed yet

    amendments = (folder / "amendments.yaml").read_text(encoding="utf-8")
    for block, waiting in ((entry, ["R104", "R107"]), (signed, [])):
        updates = "updates:\n" + block.removeprefix("updates:\n")
        (folder / "amendments.yaml").write_text(
            amendments.replace("updates: []\n", updates), encoding="utf-8"
        )
        season = load_season(folder)
        assert package_problems(before, season) == []
        assert [p.split()[-1] for p in review_problems(season)[1:]] == waiting
        assert (judge(build(), season).outcome("R104") is Outcome.UNRESOLVED) is bool(waiting)
