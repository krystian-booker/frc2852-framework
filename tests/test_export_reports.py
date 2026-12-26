"""The procurement report: what to look for, what to buy, and what must change."""

from __future__ import annotations

import json
from pathlib import Path

import pytest

from frccad.catalog import registry
from frccad.catalog.registry import Component
from frccad.catalog.schema import ComponentRecord
from frccad.core.assembly import Assembly
from frccad.core.frames import Frame
from frccad.export.reports import Need, procurement_report, substitutes, write_reports
from frccad.inventory import Inventory, Item, Rank
from frccad.parts.bought import BoughtPart
from frccad.parts.stock import Plate, RectTube

PRICE = [{"value": 10.0, "high": 10.0, "currency": "CAD"}]
SHAPE = {"value": "test shape", "status": "provisional"}
RECORDS = [
    {"id": "test.hub", "category": "hub", "name": "Hub", "part_number": "H-1", "prices": PRICE},
    {
        "id": "test.belt", "category": "belt", "name": "Belt", "prices": PRICE,
        "values": {"pitch": {"value": 5, "unit": "mm", "status": "provisional"}, "tooth_profile": SHAPE},
        "options": [
            {"part_number": "B-9", "teeth": 100, "width": {"value": 9, "unit": "mm"}},
            {"part_number": "B-15", "teeth": 100, "width": {"value": 15, "unit": "mm"}},
        ],
    },
    {
        "id": "test.other-belt", "category": "belt", "name": "Other belt",
        "values": {"pitch": {"value": 5, "unit": "mm", "status": "provisional"}, "tooth_profile": SHAPE},
        "options": [
            {"part_number": "X-9", "teeth": 100, "width": {"value": 9, "unit": "mm"}},
            {"part_number": "X-?", "teeth": 100},  # its width is not known, so it may not be offered
        ],
    },
    {
        "id": "test.round-tooth-belt", "category": "belt", "name": "Same pitch, other teeth",
        "values": {
            "pitch": {"value": 5, "unit": "mm", "status": "provisional"},
            "tooth_profile": {"value": "another shape", "status": "provisional"},
        },
        "options": [{"part_number": "R-9", "teeth": 100, "width": {"value": 9, "unit": "mm"}}],
    },
    {
        "id": "test.module", "category": "swerve_module", "name": "Module", "part_number": "S-1",
        "prices": PRICE,
    },
]  # fmt: skip


@pytest.fixture(autouse=True)
def small_catalog(monkeypatch):
    made = {
        r["id"]: Component(ComponentRecord.model_validate({"manufacturer": "Acme", **r}), "test")
        for r in RECORDS
    }
    real = registry.catalog()
    monkeypatch.setattr(registry, "catalog", lambda: {**real, **made})


class Thing(BoughtPart):
    def interfaces(self):
        return {}

    def model(self):
        from build123d import Box

        return Box(10, 10, 10)


def robot(quantity: int, component_id: str = "test.hub", part_number: str | None = None) -> Assembly:
    a = Assembly("robot")
    for i in range(quantity):
        a.add(Thing(component_id=component_id, part_number=part_number), f"p{i}", at=Frame.at(x=20 * i))
    return a


def shelf(state: str, quantity: int | None = None, component_id: str = "test.hub", **more) -> Inventory:
    row = {"component_id": component_id, "state": state, "quantity": quantity, **more}
    return Inventory([Item.model_validate(row)])


@pytest.mark.parametrize(
    ("inventory", "need", "missing"),
    [
        (shelf("in_stock_verified_quantity", 3), Need.AVAILABLE, 0),
        (shelf("in_stock_verified_quantity", 3, reserved=1), Need.SHORT, 1),
        (shelf("in_stock_verified_quantity", 0), Need.BUY, 3),
        (shelf("in_stock_unknown_quantity"), Need.CONFIRM, 3),
        (shelf("commonly_stocked"), Need.CONFIRM, 3),
        (shelf("available_to_purchase"), Need.BUY, 3),
        (shelf("special_order"), Need.BUY, 3),
        (shelf("unavailable"), Need.REPLACE, 3),
        (shelf("prohibited"), Need.REPLACE, 3),
        (Inventory(), Need.CONFIRM, 3),
    ],
)
def test_each_state_leads_to_one_action(inventory, need, missing):
    [line] = procurement_report(robot(3), inventory=inventory).lines
    assert (line.need, line.missing) == (need, missing)


def test_only_certain_purchases_are_in_the_cost_to_buy():
    buy = procurement_report(robot(3), inventory=shelf("available_to_purchase"))
    assert buy.cost_to_buy().low == {"CAD": 30.0}
    maybe = procurement_report(robot(3), inventory=shelf("commonly_stocked"))
    assert maybe.cost_to_buy().low == {}
    assert maybe.cost_if_nothing_is_found().low == {"CAD": 30.0}
    short = procurement_report(robot(3), inventory=shelf("in_stock_verified_quantity", 1))
    assert short.cost_to_buy().low == {"CAD": 20.0}


def test_two_robots_need_twice_as_many():
    [line] = procurement_report(robot(3), inventory=shelf("in_stock_verified_quantity", 5), robots=2).lines
    assert (line.needed, line.missing, line.need) == (6, 1, Need.SHORT)


def test_the_teams_own_price_replaces_the_catalogs():
    own = shelf("available_to_purchase", unit_cost=4.0, currency="USD")
    assert procurement_report(robot(3), inventory=own).cost_to_buy().low == {"USD": 12.0}


def test_spares_come_from_the_team_or_a_stated_rule():
    # 5 on the shelf, 3 on the robot, so 2 are left and the row asks for 4.
    report = procurement_report(robot(3), inventory=shelf("in_stock_verified_quantity", 5, min_spares=4))
    assert [line.spares for line in report.spares] == [2]
    assert report.cost_of_spares().low == {"CAD": 20.0}
    [module] = procurement_report(robot(4, "test.module"), inventory=Inventory()).spares
    assert module.spares == 1
    assert module.spares_reason
    assert procurement_report(robot(3), inventory=Inventory()).spares == ()


def test_substitutes_must_match_in_every_size_and_tooth_shape():
    found = substitutes("test.belt", "B-9", inventory=Inventory())
    assert [(s.component_id, s.part_number) for s in found] == [("test.other-belt", "X-9")]
    assert substitutes("test.belt", "B-15", inventory=Inventory()) == []
    assert substitutes("test.hub", inventory=Inventory()) == [], "no rule says which hub sizes matter"
    banned = shelf("prohibited", component_id="test.other-belt")
    assert substitutes("test.belt", "B-9", inventory=banned) == []
    have = shelf("in_stock_verified_quantity", 2, component_id="test.other-belt", part_number="X-9")
    assert substitutes("test.belt", "B-9", inventory=have)[0].rank is Rank.IN_STOCK


def test_raw_stock_is_counted_in_bars_and_sheet_is_not_guessed():
    a = Assembly("frame")
    for i in range(3):
        a.add(RectTube(length=700, name="rail"), f"rail{i}", at=Frame.at(y=100 * i))
    a.add(Plate(thickness=3.175, size=(100, 50)), "plate", at=Frame.at(y=-200))
    lines = {line.component_id: line for line in procurement_report(a, inventory=Inventory()).lines}
    # Two 700 mm rails fit a 72 in (1828.8 mm) bar, so three need two bars.
    assert lines["stock.tube-1x2x0.125-6061-t6"].needed == 2
    sheet = lines["stock.sheet-0.125-6061-t6"]
    assert sheet.needed is None
    assert sheet.need is Need.CONFIRM
    assert sheet.to_dict()["needed"] == "unknown"
    counted = shelf("in_stock_verified_quantity", 9, component_id="stock.sheet-0.125-6061-t6")
    again = {line.component_id: line for line in procurement_report(a, inventory=counted).lines}
    assert again["stock.sheet-0.125-6061-t6"].need is Need.CONFIRM, "nine sheets may still be too few"


def test_text_says_it_is_advice_and_names_what_has_no_price():
    text = procurement_report(robot(2, "test.other-belt", "X-9"), inventory=Inventory()).to_text()
    assert "Nothing was bought or reserved" in text
    assert "1 item has no known price" in text
    assert "Belt [B-9]" in text
    assert "None" not in text


def test_reports_repeat_exactly_and_leave_the_inventory_alone(tmp_path):
    team_file = Path(__file__).parents[1] / "team" / "inventory.csv"
    before = team_file.read_bytes()
    design = robot(3, "test.belt", "B-9")
    first = {p.name: p.read_bytes() for p in write_reports(design, tmp_path / "a")}
    second = {p.name: p.read_bytes() for p in write_reports(design, tmp_path / "b")}
    assert first == second
    lists = {"bom.csv", "cut-list.csv", "print-list.csv", "hardware-list.csv", "mass-by-subsystem.csv"}
    assert set(first) >= lists | {"bom.json", "procurement.csv", "procurement.json", "procurement.txt"}
    assert json.loads(first["procurement.json"])["advice_only"]
    assert team_file.read_bytes() == before


def test_a_report_for_no_robots_is_refused():
    with pytest.raises(ValueError, match="at least 1"):
        procurement_report(robot(1), inventory=Inventory(), robots=0)
