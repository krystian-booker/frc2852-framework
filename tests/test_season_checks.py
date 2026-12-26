"""A robot that breaks a rule must fail in ``validate``, which is the command that people run.

The other rule tests ask ``judge``. These make sure that no topic is lost on the way into a report.
"""

from __future__ import annotations

from collections.abc import Callable
from types import SimpleNamespace

import pytest
from test_contracts import SMALL, base
from test_rules_robots import StandIn, build, circuits, put

from frccad.checks.findings import Severity
from frccad.checks.season import TOPICS
from frccad.checks.suite import validate
from frccad.core.assembly import Assembly
from frccad.core.contracts import parse_contract
from frccad.core.frames import Frame
from frccad.rules import available_seasons, load_season
from frccad.units import inch


def with_ballast() -> Assembly:
    robot = build()
    put(robot, "ballast", (1, 1, 1), (0, 0, 5), pounds=80)
    return robot


def with_other_controller() -> Assembly:
    robot = build()
    robot.add(StandIn(component_id="limelight.systemcore"), "systemcore", at=Frame.at(0, 0, inch(6)))
    return robot


BROKEN: dict[str, tuple[Callable[[], Assembly], str]] = {
    "size": (lambda: build(length=32), "R104"),
    "extension": (lambda: build(arm=25), "R105"),
    "weight": (with_ballast, "R103"),
    "bumpers": (lambda: build(foam_depth=1.9), "R402"),
    "motors": (lambda: build(drive_motors=5), "R502"),
    "power": (build, "R622"),  # its wires are too thin, below
    "control": (with_other_controller, "R701"),
    "fabrication": (build, "R301"),  # its power hub is too expensive, below
}


@pytest.mark.parametrize("topic", BROKEN)
def test_a_broken_rule_fails_the_whole_report(topic: str, monkeypatch: pytest.MonkeyPatch) -> None:
    make, rule = BROKEN[topic]

    def errors(robot: Assembly, awg: float = 12) -> set[str]:
        wiring = circuits(robot, wire_awg=awg)
        report = validate(robot, season=load_season(2026), circuits=wiring, only=[f"rules.{topic}"])
        return {f.data["rule"] for f in report.findings(Severity.ERROR)}

    assert errors(build()) == set()
    if topic == "fabrication":
        price = SimpleNamespace(record=SimpleNamespace(prices=[SimpleNamespace(value=650.0, currency="USD")]))
        monkeypatch.setattr("frccad.rules.evaluators.parts_list.component", lambda _: price)
    assert rule in errors(make(), awg=18 if topic == "power" else 12)


def test_every_topic_that_the_program_judges_is_broken_above() -> None:
    judged = {r.topic for year in available_seasons() for r in load_season(year).rules.values() if r.checks}
    assert judged == set(BROKEN)
    assert judged < set(TOPICS)  # the others hold only rules for a person, and rules.person lists those


def test_contracts_that_contradict_each_other_fail_the_whole_report() -> None:
    def errors(text: str) -> list[str]:
        contract = parse_contract(text)
        report = validate(base(), contract=contract, subsystem="base", only=["contract.agreement"])
        return [f.message for f in report.findings(Severity.ERROR)]

    assert errors(SMALL) == []
    [found] = errors(SMALL.replace("mass: 5 kg", "mass: 9 kg", 1))
    assert "the mass budgets add up to 11 kg" in found
