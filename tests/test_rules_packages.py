"""The season data files: what they refuse, how two are compared, and how a Team Update gets reviewed."""

from __future__ import annotations

import json
import re
from datetime import date
from pathlib import Path

import pytest
import yaml
from test_rules_robots import build, circuits, provisional
from typer.testing import CliRunner

from frccad.checks.findings import Severity
from frccad.rules import Outcome, SeasonDataError, available_seasons, diff_seasons, judge, load_season
from frccad.rules.__main__ import app
from frccad.rules.package import Season, parse_season, seasons_dir
from frccad.rules.schema import Standing
from frccad.rules.updates import (
    ManualText,
    check_manual,
    compare_manuals,
    diff_text,
    package_problems,
    review_problems,
)


def changed(year: int, *edits) -> Season:
    """The real package of a year after each ``file, change`` has edited one of its files."""
    texts = {p.name: p.read_text(encoding="utf-8") for p in (seasons_dir() / str(year)).glob("*.yaml")}
    for file, change in zip(edits[::2], edits[1::2], strict=True):
        data = yaml.safe_load(texts[file])
        change(data)
        texts[file] = yaml.safe_dump(data)
    return parse_season(texts, "edited")


def rule(data: dict, id: str) -> dict:
    return next(r for r in data["rules"] if r["id"] == id)


def test_every_package_loads_and_says_where_its_numbers_come_from():
    assert set(available_seasons()) >= {2025, 2026, 2027}
    for year in available_seasons():
        season = load_season(year)
        if season.provisional:
            assert all(r.id.startswith("EST-") for r in season.rules.values() if r.standing == "estimate")
            continue
        assert {r.standing for r in season.rules.values()} == {"official"}
        assert all(r.quote and r.page for r in season.rules.values())
        manual = season.info.sources["manual"]
        assert manual.sha256
        assert manual.url.startswith("https://") or manual.file  # a practice game has a file and no address


def test_a_season_without_a_manual_cannot_hold_an_official_rule():
    season = provisional()
    assert {r.standing for r in season.rules.values()} == {Standing.ANNOUNCED, Standing.ESTIMATE}
    texts = {p.name: p.read_text(encoding="utf-8") for p in Path(season.origin).glob("*.yaml")}
    data = yaml.safe_load(texts["planning.yaml"])
    data["rules"][0].update(standing="official", quote="x")
    with pytest.raises(SeasonDataError, match="marked official, but there is no manual yet"):
        parse_season({**texts, "planning.yaml": yaml.safe_dump(data)}, "edited")


def test_a_season_without_a_manual_names_every_rule_of_last_year_that_it_does_not_judge():
    for season in map(load_season, available_seasons()):
        if season.provisional:
            last = season.year - 1
            covered = " ".join(r.stands_in_for for r in season.rules.values())
            for id in load_season(last).rules:
                named = {*season.info.not_covered, *re.findall(rf"{last} [A-Z]\d+", covered)}
                assert f"{last} {id}" in named, f"{last} {id} is missing from not_covered"


def test_an_edited_file_is_read_again(tmp_path):
    for p in (seasons_dir() / "2026").glob("*.yaml"):
        (tmp_path / p.name).write_bytes(p.read_bytes())
    assert load_season(tmp_path).rule("R104").parameters["perimeter_max"].value == 110.0
    rules = tmp_path / "rules.yaml"
    text = rules.read_text(encoding="utf-8")
    assert text.count("perimeter_max: {value: 110.0") == 1
    rules.write_text(text.replace("perimeter_max: {value: 110.0", "perimeter_max: {value: 104.0"), "utf-8")
    assert load_season(tmp_path).rule("R104").parameters["perimeter_max"].value == 104.0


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
        "R104 changed, but amendments.yaml has no new entry or new review for it"
    ]


def loosen_bumpers(data: dict) -> None:
    rule(data, "R402")["parameters"]["padding_height_min"]["value"] = 3.0


def listing(*rules: str, **more):
    """An edit that adds a Team Update which changed these rules."""
    return lambda d: d["updates"].append(update(rules=list(rules), **more))


def test_a_rule_that_an_older_update_lists_still_needs_a_new_entry():
    """Team Update 11 lists R402 already, which explains that change and no later one."""
    old = load_season(2026)
    assert any("R402" in u.rules for u in old.amendments.updates)
    silent = [p for p in package_problems(old, changed(2026, "rules.yaml", loosen_bumpers)) if "R402" in p]
    assert silent == ["R402 changed, but amendments.yaml has no new entry or new review for it"]
    both = changed(
        2026, "rules.yaml", loosen_bumpers, "rules.yaml", tighten, "amendments.yaml", listing("R104")
    )
    assert len(package_problems(old, both)) == 1  # R402; the new update explains R104
    listed = changed(2026, "rules.yaml", loosen_bumpers, "amendments.yaml", listing("R402"))
    assert package_problems(old, listed) == []


def test_a_person_can_explain_a_correction_by_a_new_review():
    review = {"by": "Ana", "on": date(2026, 5, 21)}

    def sign(data):
        data["baseline"]["review"] = review

    old = changed(2026, "amendments.yaml", listing("R402", reviews={"R402": review}))
    later = {"by": "Ben", "on": date(2026, 5, 25)}
    again = listing("R402", reviews={"R402": later})
    assert package_problems(old, changed(2026, "rules.yaml", loosen_bumpers, "amendments.yaml", again)) == []
    assert (
        package_problems(
            load_season(2026), changed(2026, "rules.yaml", loosen_bumpers, "amendments.yaml", sign)
        )
        == []
    )


def test_amendments_may_not_hide_an_update():
    """Each of these edits would let a rule skip its review."""
    old = load_season(2026)

    def forget(data):
        entry = next(u for u in data["updates"] if u["id"] == "TU11")
        entry["rules"].remove("R402")

    (gone,) = package_problems(old, changed(2026, "amendments.yaml", forget))
    assert "TU11 no longer lists R402" in gone

    def move(data):
        data["baseline"]["manual_date"] = date(2026, 12, 1)

    (moved,) = package_problems(old, changed(2026, "amendments.yaml", move))
    assert "the baseline moved" in moved

    early = changed(2026, "amendments.yaml", listing("R104", date=date(2026, 5, 7)))
    (backdated,) = package_problems(old, early)
    assert "TU99 is dated 2026-05-07, not after the baseline" in backdated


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


@pytest.mark.parametrize("id", ["R402", "R202"])
def test_an_older_note_does_not_settle_a_rule_that_an_unreviewed_update_changed(id):
    """R402 has checks and R202 is only for people; in both, the note was about the old text."""
    waiting = changed(2026, "amendments.yaml", listing(id))
    for note in ("Ana, 2026-05-01: checked", "Ana, 2026-05-21: checked"):
        report = judge(build(), waiting, confirmed={id: note})
        result = report.rule(id)
        assert result.outcome is Outcome.UNRESOLVED, note
        assert any("no person has reviewed" in f.message for f in result.findings)

    signed = listing(id, reviews={id: {"by": "Ana", "on": date(2026, 5, 21)}})
    reviewed = changed(2026, "amendments.yaml", signed)
    old, new = "Ana, 2026-05-01: checked", "Ana, 2026-05-21: checked"
    assert judge(build(), reviewed, confirmed={id: old}).outcome(id) is Outcome.UNRESOLVED
    assert judge(build(), reviewed, confirmed={id: new}).outcome(id) is Outcome.CONFIRMED


def test_an_update_to_a_rule_that_the_package_lacks_is_unresolved():
    report = judge(build(), changed(2026, "amendments.yaml", listing("R999")))
    assert any("R999" in n.message and n.severity is Severity.UNRESOLVED for n in report.notices)


def test_a_review_that_cannot_be_of_this_update_is_refused():
    for id, day, message in (("R501", 21, "R501"), ("R104", 19, "before")):
        wrong = update(reviews={id: {"by": "Ana", "on": date(2026, 5, day)}})
        with pytest.raises(SeasonDataError, match=message):
            changed(2026, "amendments.yaml", lambda d, wrong=wrong: d["updates"].append(wrong))


def test_a_package_that_no_person_has_compared_with_the_manual_says_so():
    report = judge(build(), 2026)
    (notice,) = [n for n in report.notices if "no person has compared this package" in n.message]
    assert notice.severity is Severity.UNRESOLVED

    def sign(data):
        data["baseline"]["review"] = {"by": "Ana", "on": date(2026, 5, 21)}

    signed = changed(2026, "amendments.yaml", sign)
    assert review_problems(signed) == []
    # With every rule settled, only the missing signature keeps the report from being ok.
    robot = build()
    everything = dict.fromkeys(signed.rules, "Ana, 2026-05-21: checked")
    settled, unsigned = (
        judge(robot, s, circuits=circuits(robot), confirmed=everything) for s in (signed, load_season(2026))
    )
    assert settled.ok, settled.text()
    assert all(r.outcome.settled for r in unsigned.results)
    assert not unsigned.ok


# Reading a manual -------------------------------------------------------------------------------------


def fake_manual(monkeypatch, pages: dict[str, list[str]]) -> None:
    """Stand in for pdftotext, so the test needs neither the program nor a 160 page file."""

    def read(path):
        return ManualText(Path(path), "0" * 64, pages[str(path)])

    monkeypatch.setattr("frccad.rules.updates.read_manual", read)


def test_the_version_is_the_newest_one_in_the_footers():
    """An update changes the footer only on the pages that it touches."""
    pages = ["text\nV0 1 of 160", "text\nTU03 2 of 160", "text\nTU02 3 of 160"]
    assert ManualText(Path("x.pdf"), "", pages).version == "TU03"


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


def test_diff_fails_when_an_edit_would_escape_review(monkeypatch):
    assert run("diff", "2026", "2026").exit_code == 0
    monkeypatch.setattr("frccad.rules.updates.package_problems", lambda old, new: ["R104 changed"])
    found = run("diff", "2026", "2026")
    assert found.exit_code == 1
    assert "PROBLEM: R104 changed" in found.output


def test_every_command_answers_in_json_too():
    def data(*words):
        done = run(*words, "--json")
        return json.loads(done.stdout), done.exit_code

    shown, code = data("show", "2026", "R104")
    assert (shown["id"], shown["parameters"]["perimeter_max"]["value"], code) == ("R104", 110, 0)
    assert "R104" in [r["id"] for r in data("show", "2026")[0]["rules"]]
    changes = data("diff", "2025", "2026")[0]["changes"]
    assert any("starting_height_max" in c["message"] for c in changes)
    waiting, code = data("reviews", "2026")
    assert (len(waiting["to_review"]) > 0, code) == (True, 1)
    assert "one_direction" in [e["name"] for e in data("evaluators")[0]["evaluators"]]
    for words in (["show", "2026", "R999"], ["show", "1999"], ["manual", "2026", "no.pdf"], ["show"]):
        wrong, code = data(*words)
        assert wrong["error"]["message"]
        assert code == 2


def test_the_commands_answer_in_words_and_exit_codes():
    shown = run("show", "2026", "R104")
    assert shown.exit_code == 0
    assert "perimeter_max: 110 in" in shown.output
    assert "page 79" in shown.output
    assert "starting_height_max: 42 in -> 30 in" in run("diff", "2025", "2026").output
    waiting = run("reviews", "2026")
    assert waiting.exit_code == 1
    assert "has not been compared with the manual" in waiting.output
    assert "one_direction(limit)" in run("evaluators").output
    assert run("show", "2026", "R999").exit_code == 2
    assert run("show", "1999").exit_code == 2
    assert run("diff", "2026@--upload-pack=x", "2026").exit_code == 2
