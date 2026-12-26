"""The report itself: what it says, in what order, and what it never claims."""

from __future__ import annotations

import json
from dataclasses import replace

import pytest
from test_contracts import SMALL, base, lifter
from test_planted_faults import arm_rig, bolted_plate, lift, robot

from frccad.checks import suite
from frccad.checks.findings import REGISTRY, Finding, Severity
from frccad.checks.suite import BadRequestError, exit_code, not_covered, ranked, summary, to_json, validate
from frccad.core.assembly import Assembly
from frccad.core.contracts import parse_contract
from frccad.core.frames import Frame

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
