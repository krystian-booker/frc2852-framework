"""Bought parts that nobody can get, and the same parts when they are on the shelf."""

from __future__ import annotations

from typing import Any

import pytest

from frccad.checks import procurement
from frccad.checks.findings import CheckResult, Severity
from frccad.checks.suite import validate
from frccad.core.assembly import Assembly
from frccad.core.frames import Frame
from frccad.core.part import Mirrored
from frccad.inventory import Inventory
from frccad.inventory.model import Item
from frccad.parts.motors import motor

OLD, SOLD = "rev.neo-v1-1", "rev.neo-2-0"  # REV stopped making the first and sells the second


def bench(*motors: str, mirrored: bool = False) -> Assembly:
    a = Assembly("bench")
    for n, id in enumerate(motors):
        part = motor(id)
        a.add(Mirrored(base=part) if mirrored else part, f"motor{n}", at=Frame.at(150 * n, 0, 0))
    return a


def run(a: Assembly, monkeypatch: pytest.MonkeyPatch, *rows: dict[str, Any]) -> CheckResult:
    shelf = Inventory([Item.model_validate(row) for row in rows])
    monkeypatch.setattr(procurement, "team_inventory", lambda: shelf)
    return validate(a, only=["procurement.supply"]).results[0]


def test_a_discontinued_part_is_one_question_however_many_are_used(monkeypatch: pytest.MonkeyPatch) -> None:
    result = run(bench(OLD, SOLD, OLD), monkeypatch)
    [found] = result.findings
    assert result.examined == 3
    assert found.severity is Severity.UNRESOLVED
    assert found.parts == ("motor0", "motor2")
    assert "REV-21-1650" in found.message
    assert "2 used" in found.message
    assert "discontinued; replaced by NEO 2.0" in found.message
    assert "team/inventory.csv" in found.fix


def test_a_part_that_is_for_sale_is_quiet(monkeypatch: pytest.MonkeyPatch) -> None:
    assert run(bench(SOLD, SOLD), monkeypatch).findings == ()


def test_enough_counted_parts_on_the_shelf_settle_it(monkeypatch: pytest.MonkeyPatch) -> None:
    def shelf(quantity: int) -> dict[str, Any]:
        return {"component_id": OLD, "state": "in_stock_verified_quantity", "quantity": quantity}

    assert run(bench(OLD, OLD), monkeypatch, shelf(2)).findings == ()
    [short] = run(bench(OLD, OLD), monkeypatch, shelf(1)).findings
    assert (short.severity, short.measured, short.limit) == (Severity.UNRESOLVED, 1, 2)


@pytest.mark.parametrize("state", ["unavailable", "prohibited"])
def test_what_the_inventory_rules_out_is_an_error_even_when_shops_sell_it(
    state: str, monkeypatch: pytest.MonkeyPatch
) -> None:
    [found] = run(bench(SOLD), monkeypatch, {"component_id": SOLD, "state": state}).findings
    assert found.severity is Severity.ERROR
    assert state in found.message


def test_mirrored_parts_and_teams_without_an_inventory_are_checked(monkeypatch: pytest.MonkeyPatch) -> None:
    assert run(bench(OLD, mirrored=True), monkeypatch).findings

    def none() -> Inventory:
        raise FileNotFoundError("no team/inventory.csv")

    monkeypatch.setattr(procurement, "team_inventory", none)
    [found] = validate(bench(OLD), only=["procurement.supply"]).findings()
    assert "no inventory record" in found.message
