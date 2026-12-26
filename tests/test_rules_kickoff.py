"""The steps in docs/guides/season-updates.md work as printed: a new season at Kickoff, then a Team Update.

After step 5 the new package repeats last year's rules, so last year's package says what must be in it.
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
from frccad.rules import Outcome, Season, diff_seasons, judge, load_season
from frccad.rules.package import seasons_dir
from frccad.rules.updates import package_problems, review_problems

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
        name = re.match(r"# (seasons/2027/\w+\.yaml)\n", block)
        assert name, block
        (tmp_path / name[1]).write_text(block, encoding="utf-8")
    for block in blocks("sh", "A new season at Kickoff"):
        for line in block.splitlines():
            carry_out(line, tmp_path)
    return load_season(folder), folder


def test_the_kickoff_steps_give_a_package_that_loads_and_judges(converted):
    season, folder = converted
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
    # Only the person's signature of step 9 is missing.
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
    before, folder = converted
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
