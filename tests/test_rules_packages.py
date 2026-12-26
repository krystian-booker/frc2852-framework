"""The season data files: what they refuse, how two are compared, and how a Team Update gets reviewed."""

from __future__ import annotations

from datetime import date
from pathlib import Path

import pytest
import yaml
from test_rules_robots import build
from typer.testing import CliRunner

from frccad.checks.findings import Severity
from frccad.rules import Outcome, SeasonDataError, available_seasons, diff_seasons, judge, load_season
from frccad.rules.__main__ import app
from frccad.rules.package import Season, parse_season, seasons_dir
from frccad.rules.updates import (
    ManualText,
    check_manual,
    compare_manuals,
    diff_text,
    package_problems,
    review_problems,
)


def files(year: int) -> dict[str, str]:
    return {p.name: p.read_text() for p in (seasons_dir() / str(year)).glob("*.yaml")}


def changed(year: int, file: str, change) -> Season:
    """The real package of a year after ``change`` has edited one of its files."""
    texts = files(year)
    data = yaml.safe_load(texts[file])
    change(data)
    return parse_season({**texts, file: yaml.safe_dump(data)}, "edited")


def rule(data: dict, id: str) -> dict:
    return next(r for r in data["rules"] if r["id"] == id)


def test_every_package_loads_and_says_where_its_numbers_come_from():
    assert available_seasons() == [2025, 2026, 2027]
    for year in (2025, 2026):
        season = load_season(year)
        assert not season.provisional
        assert all(r.quote and r.page for r in season.rules.values())
        manual = season.info.sources["manual"]
        assert manual.sha256
        assert manual.url.startswith("https://")


def test_2027_cannot_be_mistaken_for_a_manual():
    season = load_season(2027)
    assert season.provisional
    assert {r.standing for r in season.rules.values()} == {"announced", "estimate"}
    assert all(r.id.startswith("EST-") for r in season.rules.values() if r.standing == "estimate")
    with pytest.raises(SeasonDataError, match="marked official, but there is no manual yet"):
        changed(2027, "planning.yaml", lambda d: d["rules"][0].update(standing="official", quote="x"))


# Mistakes in the data ---------------------------------------------------------------------------------


@pytest.mark.parametrize(
    ("id", "edit", "message"),
    [
        ("R104", {"checks": [{"evaluator": "hieght"}]}, "R104: no evaluator 'hieght'; there are: .*height"),
        (
            "R104",
            {"checks": [{"evaluator": "perimeter", "limit": "perimeter"}]},
            "R104 has no parameter 'perimeter'; it has: perimeter_max",
        ),
        ("R104", {"checks": [{"evaluator": "perimeter"}]}, "perimeter also needs limit"),
        ("R104", {"how": "manual"}, "a manual rule cannot list checks"),
        ("R104", {"how": "partial"}, "say in 'person' what a person must check"),
        ("R104", {"page": ""}, "R104 gives no page"),
        ("R104", {"quote": ""}, "give the controlling phrase"),
        ("R104", {"source": "wiki"}, "cites source 'wiki', not listed in season.yaml"),
        ("R104", {"parameters": {"perimeter_max": {"value": 110}}}, "perimeter_max"),
        ("R104", {"colour": "red"}, "colour"),
    ],
)
def test_a_mistake_in_a_rule_is_refused_and_named(id, edit, message):
    with pytest.raises(SeasonDataError, match=message):
        changed(2026, "rules.yaml", lambda d: rule(d, id).update(edit))


def test_a_field_value_without_a_source_is_refused():
    def forget(data):
        data["values"]["length"]["source"] = "my_memory"

    with pytest.raises(SeasonDataError, match="cites source 'my_memory'"):
        changed(2026, "field.yaml", forget)


# Team Updates -----------------------------------------------------------------------------------------


def tighten(data: dict) -> None:
    r = rule(data, "R104")
    r["parameters"]["perimeter_max"]["value"] = 100.0


def test_the_difference_between_two_revisions_names_the_limit():
    new = changed(2026, "rules.yaml", tighten)
    (change,) = diff_seasons(load_season(2026), new)
    assert (change.where, change.kind) == ("R104", "limit")
    assert change.message == "perimeter_max: 110 in -> 100 in"
    assert "perimeter_max: 110 in -> 100 in" in diff_text(load_season(2026), new)
    # Nothing in amendments.yaml explains it.
    assert package_problems(load_season(2026), new) == [
        "R104 changed, but no entry in amendments.yaml lists it"
    ]


def test_the_difference_between_two_seasons_shows_rules_that_come_and_go():
    changes = diff_seasons(load_season(2025), load_season(2026))
    assert {c.where for c in changes if c.kind == "added"} >= {"R106", "R107"}
    text = [c.message for c in changes if c.where == "R104"]
    assert "perimeter_max: 120 in -> 110 in" in text
    assert "starting_height_max: 42 in -> 30 in" in text


def update(**more) -> dict:
    return {"id": "TU99", "date": date(2026, 5, 20), "rules": ["R104", "R107"], **more}


def test_a_rule_changed_by_an_unreviewed_update_is_never_a_pass():
    robot = build()
    assert judge(robot, 2026).outcome("R104") is Outcome.PASS

    waiting = changed(2026, "amendments.yaml", lambda d: d["updates"].append(update()))
    result = judge(robot, waiting).rule("R104")
    assert result.outcome is Outcome.UNRESOLVED
    note = result.first(Severity.UNRESOLVED)
    assert note
    assert "TU99 changed this rule, and no person has reviewed" in note.message
    assert "TU99 of 2026-05-20 changed R107" in review_problems(waiting)

    review = {"by": "Ana", "on": date(2026, 5, 21)}
    reviewed = changed(
        2026, "amendments.yaml", lambda d: d["updates"].append(update(reviews={"R104": review}))
    )
    after = judge(robot, reviewed)
    assert after.outcome("R104") is Outcome.PASS
    assert after.outcome("R107") is Outcome.UNRESOLVED  # each rule needs its own review


def test_a_review_of_a_rule_that_the_update_did_not_change_is_refused():
    wrong = update(reviews={"R501": {"by": "Ana", "on": date(2026, 5, 21)}})
    with pytest.raises(SeasonDataError, match="R501"):
        changed(2026, "amendments.yaml", lambda d: d["updates"].append(wrong))


def test_a_package_that_no_person_has_compared_with_the_manual_says_so():
    report = judge(build(), 2026)
    assert any("no person has compared this package" in n.message for n in report.notices)

    def sign(data):
        data["baseline"]["review"] = {"by": "Ana", "on": date(2026, 5, 21)}

    signed = changed(2026, "amendments.yaml", sign)
    assert review_problems(signed) == []
    assert not any("no person has compared" in n.message for n in judge(build(), signed).notices)


# Reading a manual -------------------------------------------------------------------------------------


def fake_manual(monkeypatch, pages: dict[str, list[str]]) -> None:
    """Stand in for pdftotext, so the test needs neither the program nor a 160 page file."""

    def read(path):
        return ManualText(Path(path), "0" * 64, pages[str(path)])

    monkeypatch.setattr("frccad.rules.updates.read_manual", read)


OLD = "R104 *Size. The perimeter may not be more\n   than 110.0 in.\nR105 *Reach. Not more than 12 in.\n"
NEW = "R104 *Size. The perimeter may not be more\n   than 100.0 in.\nR108 *New. A rule nobody expected.\n"


def test_comparing_two_manuals_finds_changed_added_and_removed_rules(monkeypatch):
    fake_manual(monkeypatch, {"old.pdf": [OLD], "new.pdf": [NEW]})
    found = compare_manuals("old.pdf", "new.pdf")
    assert list(found) == ["R104", "R105", "R108"]
    assert "[-110.0-] [+100.0+]" in found["R104"]
    assert found["R105"].startswith("removed")
    assert found["R108"].startswith("new rule")


def test_checking_a_manual_reports_missing_and_moved_quotes(monkeypatch):
    season = load_season(2026)
    pages = [""] * 200
    for r in season.rules.values():
        pages[int(r.page.partition("-")[0]) - 1] += f"\n{r.id} {r.quote}\n"
    fake_manual(monkeypatch, {"same.pdf": pages})
    good = check_manual(season, "same.pdf")
    assert (good.missing, good.moved, good.unlisted) == ({}, {}, ())
    assert not good.same_file  # the text matches, but it is not the file with the recorded hash
    assert not good.ok

    quote = season.rule("R104").quote
    worse = [p.replace(quote, "may not be larger than 100 in") for p in pages]
    worse[150] = "R105 " + season.rule("R105").quote + "\nR199 A rule from an update.\n"
    worse[78] = worse[78].replace("R105 " + season.rule("R105").quote, "")
    fake_manual(monkeypatch, {"new.pdf": worse})
    bad = check_manual(season, "new.pdf")
    assert list(bad.missing) == ["R104"]
    assert bad.moved == {"R105": "the quote is on page 151, not 79"}
    assert bad.unlisted == ("R199",)


# Commands ---------------------------------------------------------------------------------------------


def run(*arguments: str):
    return CliRunner().invoke(app, list(arguments))


def test_the_commands_answer_in_words_and_exit_codes():
    shown = run("show", "2026", "R104")
    assert shown.exit_code == 0
    assert "perimeter_max: 110 in" in shown.output
    assert "page 79" in shown.output
    assert "PROVISIONAL" in run("show", "2027").output
    assert "starting_height_max: 42 in -> 30 in" in run("diff", "2025", "2026").output
    waiting = run("reviews", "2026")
    assert waiting.exit_code == 1
    assert "has not been compared with the manual" in waiting.output
    assert "one_direction(limit)" in run("evaluators").output
    assert run("show", "2026", "R999").exit_code == 2
    assert run("show", "1999").exit_code == 2
    assert run("diff", "2026@--upload-pack=x", "2026").exit_code == 2
