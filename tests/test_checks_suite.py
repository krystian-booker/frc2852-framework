"""The report itself: what it says, in what order, and what it never claims."""

from __future__ import annotations

import json
import math
from dataclasses import replace

import pytest
from test_contracts import SMALL, base, lifter
from test_planted_faults import Block, arm_rig, bolted_plate, lift, robot

from frccad.checks import suite
from frccad.checks.findings import REGISTRY, Finding, Report, Severity
from frccad.checks.suite import BadRequestError, exit_code, not_covered, ranked, summary, to_json, validate
from frccad.core.assembly import Assembly
from frccad.core.contracts import parse_contract
from frccad.core.frames import Frame
from frccad.design import load_design

OURS = ["geometry", "structure", "motion", "robot"]


def test_exit_codes() -> None:
    assert exit_code(validate(robot(), only=OURS)) == suite.CLEAR == 0
    assert exit_code(validate(arm_rig(low_stop=False), only=OURS)) == suite.PROBLEMS == 1
    assert exit_code(validate(robot(ballast_kg=None), only=OURS)) == suite.NOT_CHECKED == 3
    # Nothing in the design for this check to look at, which is not the same as clear.
    assert exit_code(validate(bolted_plate(), only=["motion.travel"])) == suite.NOT_CHECKED


def test_warnings_alone_leave_the_code_at_zero() -> None:
    report = validate(robot(height=350), only=OURS)
    assert report.findings(Severity.WARNING)
    assert exit_code(report) == suite.CLEAR


@pytest.mark.parametrize(
    ("change", "says"),
    [
        ({"only": ["geometri"]}, "no check or category named geometri. Categories: .*geometry"),
        ({"poses": {"up": {"elbow": 3}}}, "elbow"),
        ({"poses": {"home": {"pivot": 80}}}, '"home" is every joint at its own home; give this pose another'),
        ({"contract": "no/such/file.yaml"}, "no/such/file.yaml"),
        ({"subsystem": "base"}, "needs contract="),
        ({"subsystem": "arm", "contract": parse_contract(SMALL)}, "no subsystem 'arm'; it has: base, lifter"),
    ],
)
def test_bad_requests(change: dict, says: str) -> None:
    with pytest.raises(BadRequestError, match=says):
        validate(arm_rig(), **change)


def test_a_configuration_named_home_is_a_bad_request() -> None:
    """It would stand in for the joints' own home, which every motion check starts from."""
    design = arm_rig()
    design.configurations["home"] = {"pivot": 80.0}
    with pytest.raises(BadRequestError, match="set Joint"):
        validate(design)


def test_an_empty_design_is_a_bad_request() -> None:
    with pytest.raises(BadRequestError, match="has no parts in it"):
        validate(Assembly("nothing"))


@pytest.mark.parametrize("build", [robot, arm_rig, bolted_plate])
def test_words_never_claim_that_a_design_is_good(build) -> None:
    text = summary(validate(build(), only=OURS)).lower()
    for claim in ("passed", "all checks", "all good", "design is ok", "no errors found", "success"):
        assert claim not in text
    assert "what this report does not cover" in text
    assert "simplified parts can hide a clash" in text  # the limits of a check that ran
    assert "not asked for: " in text  # the checks that did not run
    assert text.index("looked at") < text.index("does not cover")


def test_unresolved_items_and_idle_checks_are_named() -> None:
    report = validate(robot(ballast_kg=None), only=OURS)
    gaps = not_covered(report)
    assert any("ballast" in row or "Block" in row for row in gaps["unresolved"])
    assert "motion.travel" in {row.partition(":")[0] for row in gaps["nothing_to_look_at"]}
    assert set(gaps["not_run"]) == {i for i, c in REGISTRY.items() if c.category not in OURS}
    text = summary(report)
    assert "NOT CHECKED [robot.mass]" in text
    assert "all 4 motion checks" in text


def test_worst_first() -> None:
    report = validate(arm_rig(low_stop=False, obstacle=True, left_hole=150.5), only=OURS)
    order = [f.severity for f in ranked(report)]
    places = [suite._ORDER.index(s) for s in order]
    assert places == sorted(places)
    checks = [f.check for f in ranked(report) if f.severity is Severity.ERROR]
    assert (
        checks.index("structure.connected")
        < checks.index("motion.travel")
        < checks.index("motion.hard-stops")
    )


def test_repeats_in_subassemblies_are_written_once_but_all_kept_in_the_data() -> None:
    four = Assembly("four")
    for n in range(4):
        four.add(arm_rig(low_stop=False), f"corner{n}", at=Frame.at(1000 * n, 0, 0))
    report = validate(four, only=["motion.hard-stops"])
    assert len(report.findings(Severity.ERROR)) == 4
    text = summary(report)
    assert text.count("ERROR [motion.hard-stops]") == 1
    assert "The same is true in corner1, corner2, corner3." in text
    rows = json.loads(to_json(report))["findings"]
    assert sum(r["severity"] == "error" for r in rows) == 4


def test_the_same_words_twice_are_counted_not_hidden() -> None:
    twice = Finding(Severity.ERROR, "a hole is too close to the edge", check="robot.mass")
    report = replace(validate(robot(), only=["robot.mass"]))
    report = replace(report, results=(replace(report.results[0], findings=(twice, twice, twice)),))
    assert "too close to the edge. Reported 3 times in all." in summary(report)


def with_findings(*found: Finding) -> Report:
    """A report that holds these findings and nothing else."""
    report = validate(robot(), only=["robot.mass"])
    return replace(report, results=(replace(report.results[0], findings=found),))


def edge(n: int, severity: Severity = Severity.WARNING, fix: str = "move the hole") -> Finding:
    words = f"plate{n}: a hole is only {n}.5 mm from the edge"
    return Finding(severity, words, (f"plate{n}",), fix, check="robot.mass")


def test_findings_with_one_fix_are_one_entry_that_names_every_part() -> None:
    report = with_findings(*(edge(n) for n in range(3)), edge(7, fix="use a wider plate"))
    text = summary(report)
    assert "0 errors, 0 things not checked, 2 warnings" in text
    assert "4 findings in all" in text
    first = "1. WARNING [robot.mass] plate0: a hole is only 0.5 mm from the edge.\n"
    assert first + "   Also: plate1: ... 1.5 mm; plate2: ... 2.5 mm.\n   Fix: move the hole." in text
    assert "2. WARNING [robot.mass] plate7: a hole is only 7.5 mm from the edge.\n   Fix: use a wider" in text
    assert len(json.loads(to_json(report))["findings"]) == 4


def test_a_name_and_the_unit_of_a_number_stay_whole() -> None:
    def thin(name: str, mm: float) -> Finding:
        words = f"{name}: the wall beside the bearing is {mm} mm thick"
        return Finding(Severity.WARNING, words, (name,), "make it wider", check="robot.mass")

    text = summary(with_findings(thin("Arm plate right", 4.5), thin("Arm plate left", 5.5)))
    assert "\n   Also: Arm plate left: ... 5.5 mm.\n" in text


def test_a_long_entry_is_cut_with_a_count_unless_it_holds_errors() -> None:
    many = suite.MOST_ALSO + 5
    assert "; and 4 more." in summary(with_findings(*(edge(n) for n in range(many))))
    text = summary(with_findings(*(edge(n, Severity.ERROR) for n in range(many))))
    assert all(f"plate{n}: " in text for n in range(many))


def test_collisions_with_one_fix_get_a_line_each_with_the_worst_first() -> None:
    """Five in one paragraph, with dots for the words they share, hid which number belongs to which pair."""

    def hit(n: int, mm: float) -> Finding:
        words = (
            f"arm{n} hits the left_plate of the frame during travel (swing {n} to {n + 20} deg); {mm} mm deep"
        )
        return Finding(Severity.ERROR, words, fix="move one part", measured=mm, limit=0.0, check="robot.mass")

    text = summary(with_findings(*(hit(n, mm) for n, mm in enumerate((1.5, 9.5, 2.5, 7.5, 3.5, 0.5, 4.5)))))
    lines = text.split("1. ERROR [robot.mass] ")[1].split("   Fix:")[0].splitlines()
    assert [line.split(";")[-1] for line in lines if "hits" in line] == [
        f" {mm} mm deep." for mm in (9.5, 7.5, 4.5, 3.5, 2.5)
    ]
    assert lines[0].startswith("arm1 hits")
    assert lines[2].startswith("   - arm3 hits")
    assert lines[-1] == "   - 2 more: --json lists each"
    assert "..." not in "".join(lines)


def test_a_number_that_json_has_no_word_for_does_not_lose_the_report() -> None:
    odd = Finding(Severity.INFO, "far", measured=math.inf, data={"at": [math.nan, 1.0]}, check="robot.mass")
    (row,) = json.loads(to_json(with_findings(odd)))["findings"]
    assert (row["measured"], row["data"]) == (None, {"at": [None, 1.0]})


def test_severities_are_never_put_together() -> None:
    text = summary(with_findings(edge(1), edge(2, Severity.ERROR), edge(3, Severity.UNRESOLVED)))
    assert "1 error, 1 thing not checked, 1 warning" in text


def test_findings_without_a_fix_are_put_together_only_when_they_say_the_same() -> None:
    other = Finding(Severity.WARNING, "the battery is loose", check="robot.mass")
    assert len(suite.entries([edge(1, fix=""), edge(2, fix=""), other])) == 2


def test_a_check_that_repeats_another_is_named_beside_it() -> None:
    design = robot()
    design.add(Block(kg=None), "box", at=Frame.at(100, 0, 60))
    report = validate(design, only=["robot"])
    text = summary(report)
    assert "NOT CHECKED [robot.mass]" in text
    assert "NOT CHECKED [robot.centre-of-gravity]" not in text
    assert "   Also reported by: robot.centre-of-gravity.\n" in text
    row = next(r for r in json.loads(to_json(report))["checks"] if r["id"] == "robot.centre-of-gravity")
    assert (row["outcome"], row["repeats"]) == ("unresolved", ["robot.mass"])
    alone = summary(validate(design, only=["robot.centre-of-gravity"]))
    assert "NOT CHECKED [robot.centre-of-gravity]" in alone


def test_the_structure_and_motion_of_the_intake_need_no_excuses() -> None:
    """Its washers, spacers, inserts, tube plugs and hard stops used to give 18 false warnings."""
    report = load_design("demo_intake").validate(only=["structure", "motion"])
    assert not report.findings(Severity.ERROR, Severity.UNRESOLVED, Severity.WARNING)
    looked = {r.id: r.examined for r in report.results}
    assert looked["structure.fits"] > 15
    assert looked["structure.contact"] > 15
    assert looked["motion.travel"] == looked["motion.hard-stops"] == 1


def test_every_category_has_a_place_in_the_order() -> None:
    """A check whose category is not listed sorts last, which would hide a serious fault at the bottom."""
    validate(robot(), only=["robot.mass"])  # loads every check
    listed = {name.partition(".")[0] for name in suite._CONSEQUENCE}
    assert {c.category for c in REGISTRY.values()} - listed == set()


def test_a_long_list_is_cut_with_a_count() -> None:
    report = validate(arm_rig(low_stop=False, obstacle=True, left_hole=150.5), only=OURS)
    text = summary(report, most=1)
    assert "\n2. " not in text
    assert "more kinds are not shown: 1 error from" in text


def test_json_holds_everything() -> None:
    data = json.loads(to_json(validate(lift(wrist=True), only=OURS)))
    assert data["exit_code"] == 0
    assert data["counts"]["warning"] == len([f for f in data["findings"] if f["severity"] == "warning"])
    row = next(r for r in data["checks"] if r["id"] == "motion.travel")
    assert (row["outcome"], row["examined"]) == ("pass", 2)
    assert row["limitations"]
    assert data["findings"][0]["check"] == "motion.two-joints"
    assert set(data["not_covered"]) == {"unresolved", "nothing_to_look_at", "not_run", "limits"}


def test_a_check_that_crashes_is_not_a_pass(monkeypatch: pytest.MonkeyPatch) -> None:
    def broken(_):
        raise ZeroDivisionError("oops")

    monkeypatch.setitem(REGISTRY, "robot.mass", replace(REGISTRY["robot.mass"], run=broken))
    report = validate(robot(), only=["robot.mass"])
    assert exit_code(report) == suite.NOT_CHECKED
    assert "the check itself failed: ZeroDivisionError: oops" in summary(report)


def test_contracts_run_with_the_other_checks() -> None:
    contract = parse_contract(SMALL)
    whole = Assembly("robot")
    whole.add(base(), "base", at=Frame.identity())
    whole.add(lifter(contract, kg=2.5), "lifter", at=Frame.identity())
    report = validate(whole, only=["contract"], contract=contract)
    [found] = report.findings(Severity.ERROR)
    assert found.check == "contract.subsystems"
    assert "lifter: weighs 2.50 kg, above its budget of 2.00 kg" in found.message
    alone = validate(base(), only=["contract"], contract=contract, subsystem="base")
    assert exit_code(alone) == suite.CLEAR
    assert exit_code(validate(base(), only=["contract"])) == suite.NOT_CHECKED
