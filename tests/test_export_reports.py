"""The procurement report: what to look for, what to buy, and what must change."""

from __future__ import annotations

import csv
import json
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import pytest

from frccad.catalog import registry
from frccad.catalog.registry import Component
from frccad.catalog.schema import ComponentRecord
from frccad.core.assembly import Assembly
from frccad.core.frames import Frame
from frccad.core.part import Mirrored
from frccad.export.reports import Need, procurement_report, substitutes, write_reports
from frccad.fab import drill_guides, guide_tools
from frccad.inventory import Inventory, Item, Rank
from frccad.parts.bought import BoughtPart
from frccad.parts.elevator import ConnectingLink, Turnbuckle
from frccad.parts.fasteners import Screw
from frccad.parts.stock import Plate, RectTube
from frccad.units import inch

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
        "id": "test.chain", "category": "chain", "name": "Chain", "part_number": "C-10FT", "prices": PRICE,
    },
    {"id": "test.sensor", "category": "sensor", "name": "Range sensor", "part_number": "", "prices": PRICE},
    {
        "id": "test.packed", "category": "wheel", "name": "Packed wheel", "prices": PRICE,
        "options": [{"part_number": "P-1-PK4"}, {"part_number": "P-2"}],
    },
    {
        "id": "test.packed-again", "category": "wheel", "name": "Packed wheel", "prices": PRICE,
        "options": [{"part_number": "P-2"}, {"part_number": "P-3"}],
    },
    {
        "id": "test.sold-out", "category": "motor", "name": "Old motor", "part_number": "O-1",
        "prices": [{"value": 42.5, "currency": "USD", "note": "clearance price, list 50.00, out of stock"}],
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


@dataclass(eq=False, kw_only=True)
class Sensor(Thing):
    """``sees`` is how far a design looks. ``head`` makes another product, but the catalog has no number."""

    sees: float = field(default=100.0, metadata={"buy": False})
    head: str = ""


@dataclass(eq=False, kw_only=True)
class Chain(Thing):
    run: float

    @property
    def nominal_length(self) -> float:
        return self.run


def design(*parts: Any) -> Assembly:
    a = Assembly("robot")
    for i, part in enumerate(parts):
        a.add(part, f"p{i}", at=Frame.at(x=1000 * i))
    return a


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


# One count, one use -----------------------------------------------------------------------------------


def test_how_a_sensor_is_used_does_not_split_its_line():
    parts = [Sensor(component_id="test.sensor", sees=s) for s in (100, 150, 300)]
    own = shelf("in_stock_verified_quantity", 1, "test.sensor")
    [line] = procurement_report(design(*parts), inventory=own).lines
    assert (line.needed, line.free, line.missing, line.need) == (3, 1, 2, Need.SHORT)


def test_lines_that_could_use_the_same_pieces_share_them():
    """Three different heads and three pieces that nobody sorted: two lines may be right, not all four."""
    heads = ("a", "a", "b", "c", "c")
    parts = [Sensor(component_id="test.sensor", head=h) for h in heads]
    own = shelf("in_stock_verified_quantity", 3, "test.sensor")
    lines = procurement_report(design(*parts), inventory=own).lines
    assert sum(line.needed or 0 for line in lines) == 5
    assert sum((line.needed or 0) for line in lines if line.need is Need.CONFIRM) <= 3
    assert sum(line.missing or 0 for line in lines if line.need in {Need.BUY, Need.SHORT}) == 2
    assert any("other lines of this report use them" in line.why for line in lines)


def test_a_number_filed_under_two_components_is_counted_once():
    """The same product listed twice in the catalog is still one box on the shelf."""
    own = shelf("in_stock_verified_quantity", 4, "test.packed", part_number="P-2")
    parts = [Thing(component_id=c, part_number="P-2") for c in ("test.packed", "test.packed-again")] * 3
    lines = procurement_report(design(*parts), inventory=own).lines
    assert [line.needed for line in lines] == [3, 3]
    assert sum(line.missing or 0 for line in lines) == 2
    assert {line.need for line in lines} == {Need.AVAILABLE, Need.SHORT}


def test_spares_of_one_box_are_suggested_once():
    # 7 on the shelf and 6 on the robot leave 1. The row asks for 3, so 2 more.
    own = shelf("in_stock_verified_quantity", 7, "test.packed", part_number="P-2", min_spares=3)
    parts = [Thing(component_id=c, part_number="P-2") for c in ("test.packed", "test.packed-again")] * 3
    assert [line.spares for line in procurement_report(design(*parts), inventory=own).spares] == [2]


# Counts that need care --------------------------------------------------------------------------------


def test_a_counted_family_that_is_too_small_is_short():
    short = procurement_report(robot(4, "test.belt", "B-9"), inventory=shelf(
        "in_stock_verified_quantity", 1, "test.belt"
    )).lines[0]  # fmt: skip
    assert (short.need, short.missing, short.free) == (Need.SHORT, 3, None)
    assert "at most 1 free, 4 needed" in short.why
    enough = shelf("in_stock_verified_quantity", 4, "test.belt")
    [line] = procurement_report(robot(4, "test.belt", "B-9"), inventory=enough).lines
    assert line.need is Need.CONFIRM
    assert "4 of this kind counted, 4 needed; check that they are this exact one" in line.why


def test_rolls_are_not_pieces():
    parts = [Chain(component_id="test.chain", run=r) for r in (1500, 2220, 500)]
    counted = procurement_report(
        design(*parts), inventory=shelf("in_stock_verified_quantity", 9, "test.chain")
    )
    [line] = counted.lines
    assert (line.need, line.needed, line.missing) == (Need.CONFIRM, None, None)
    assert "4.22 m needed in all" in line.why
    assert "9 free;" in line.why
    assert "1 needed" not in line.why
    [none] = procurement_report(
        design(*parts), inventory=shelf("in_stock_verified_quantity", 0, "test.chain"), robots=2
    ).lines
    assert none.need is Need.BUY
    assert "8.44 m needed in all" in none.why
    assert counted.cost_to_buy().low == {}


def test_connecting_links_and_turnbuckles_are_pieces_and_chain_is_not():
    """They are filed with the chain. The links come five to a pack, REV-41-1366-PK5, for 6.00 USD."""
    links = [ConnectingLink() for _ in range(8)]
    report = procurement_report(
        design(*links, Turnbuckle(), Turnbuckle()),
        inventory=shelf("available_to_purchase", component_id="rev.25-chain"),
    )
    by_name = {line.name: line for line in report.lines}
    link, buckle = by_name["#25 connecting link"], by_name["#25 Chain Turnbuckle"]
    assert (link.needed, link.missing, link.order_number) == (8, 8, "REV-41-1366-PK5")
    assert link.to_dict()["packs_to_buy"] == 2
    assert "[REV-41-1366-PK5]: 8 needed, sold in packs of 5;" in report.to_text()
    assert "buy 2 packs of 5 (8 needed) for " in report.to_text()  # who types in 8 gets 40
    assert report.cost_to_buy().low["USD"] >= 12.0
    assert buckle.needed == 2
    assert not any("sold by length" in line.why for line in report.lines)
    [roll] = procurement_report(robot(1, "rev.25-chain"), inventory=Inventory()).lines
    assert roll.needed is None
    assert "sold by length" in roll.why


def test_the_teams_price_for_one_piece_fills_a_pack():
    # Three wheels at 4.00 each still means one pack of four, 16.00.
    own = shelf("available_to_purchase", component_id="test.packed", part_number="P-1-PK4",
                unit_cost=4.0, currency="CAD")  # fmt: skip
    report = procurement_report(robot(3, "test.packed", "P-1-PK4"), inventory=own)
    assert report.cost_to_buy().low == report.cost_to_buy().high == {"CAD": 16.0}
    assert report.lines[0].to_dict()["packs_to_buy"] == 1
    five = procurement_report(robot(5, "test.packed", "P-1-PK4"), inventory=own)
    assert five.cost_to_buy().low == {"CAD": 32.0}


def test_the_other_hand_of_a_bought_part_is_not_on_the_shelf_as_the_first_hand():
    first, second = (Thing(component_id="test.packed", part_number=n) for n in ("P-1-PK4", "P-2"))
    own = shelf("in_stock_verified_quantity", 9, "test.packed", part_number="P-2")
    parts = design(second, Mirrored(base=first), Mirrored(base=second))
    lines = {line.variant: line for line in procurement_report(parts, inventory=own).lines}
    assert lines.pop("").need is Need.AVAILABLE
    assert set(lines) == {"mirror image of P-1-PK4", "mirror image of P-2"}
    for line in lines.values():
        assert (line.need, line.free, line.order_number) == (Need.CONFIRM, None, None)
        assert "check that this hand is sold" in line.why


def test_a_part_that_comes_with_another_is_not_ordered_again():
    class OtherHalf(Thing):
        comes_with = "test.sensor"

    pair = design(Thing(component_id="test.sensor"), OtherHalf(component_id="test.sensor", name="half"))
    [line] = procurement_report(
        pair, inventory=shelf("in_stock_verified_quantity", 1, "test.sensor")
    ).lines  # fmt: skip
    assert (line.needed, line.need) == (1, Need.AVAILABLE)


def test_a_part_that_is_sold_out_is_not_a_plain_purchase():
    report = procurement_report(
        robot(4, "test.sold-out"), inventory=shelf("available_to_purchase", component_id="test.sold-out")
    )
    [line] = report.lines
    assert "out of stock" in line.to_dict()["supply_problem"]
    assert "clearance price, list 50.00" in line.why
    assert "may not be for sale" in report.to_text()
    assert (report.cost_to_buy().low, report.cost_to_buy().high) == ({"USD": 170.0}, {"USD": 200.0})


def test_the_size_in_the_report_can_be_copied_into_the_inventory():
    parts = design(*[Screw(thread="10-32", length=inch(1), head="button")] * 3)
    [line] = procurement_report(parts, inventory=Inventory()).lines
    assert line.variant == "10-32 x 1 in"
    own = shelf("in_stock_verified_quantity", 50, line.component_id, variants=[line.variant])
    report = procurement_report(parts, inventory=own)
    assert [(x.need, x.free) for x in report.lines] == [(Need.AVAILABLE, 50)]
    assert not any("inventory:" in a for a in report.assumptions)
    turned_into_a_date = shelf("in_stock_verified_quantity", 50, line.component_id, variants=["Oct-32"])
    assert any("date" in a for a in procurement_report(parts, inventory=turned_into_a_date).assumptions)


def test_roller_tube_can_be_ordered_from_the_report():
    from frccad.parts.rollers import RollerTube, find_tubes

    size = next(t for t in find_tubes() if t.stock_id == "rev.dead-axle-tube")
    piece = RollerTube(
        length=300, stock_id=size.stock_id, outside_diameter=size.outside_diameter,
        inside_diameter=size.inside_diameter,
    )  # fmt: skip
    record = registry.component(size.stock_id).record
    [line] = procurement_report(design(piece), inventory=Inventory()).lines
    assert (line.order_number, line.supplier) == (record.part_number, record.manufacturer)
    own = shelf("in_stock_verified_quantity", 2, "", description="tube", part_number=record.part_number)
    assert procurement_report(design(piece), inventory=own).lines[0].need is Need.AVAILABLE


# Wheels, pulleys and belts to swap --------------------------------------------------------------------


def test_a_wheel_is_only_swapped_for_the_same_kind_and_hardness(monkeypatch):
    def wheels(id: str, *options: dict[str, Any]) -> dict[str, Any]:
        sizes = {"outside_diameter": 101.6, "width": 25.4, "bore": "hex"}
        rows = [{"part_number": f"{id}-{i}", **sizes, **o} for i, o in enumerate(options)]
        return {"id": id, "category": "wheel", "name": id, "manufacturer": "Acme", "options": rows}

    made = [
        wheels("test.soft", {"durometer": "30A"}, {"durometer": "60A"}, {}),
        wheels("test.also-soft", {"durometer": "30A"}, {"durometer": "60A"}, {}),
        wheels("test.omni", {"durometer": "30A"}),
        wheels("test.no-kind", {"durometer": "30A"}),
    ]
    records = {r["id"]: Component(ComponentRecord.model_validate(r), "test") for r in made}
    monkeypatch.setattr(registry, "catalog", lambda: records)
    from frccad.parts import wheels as real

    kinds = {"test.soft": "compliant", "test.also-soft": "compliant", "test.omni": "omni"}
    monkeypatch.setattr(real, "KINDS", kinds)

    def found(number: str) -> list[str | None]:
        return [s.part_number for s in substitutes("test.soft", number, inventory=Inventory())]

    assert found("test.soft-0") == ["test.also-soft-0"]
    assert found("test.soft-1") == ["test.also-soft-1"]
    assert found("test.soft-2") == [], "a wheel of unknown hardness has no equal"


def test_real_parts_that_do_another_job_are_not_offered():
    from frccad.catalog.registry import component

    omni = substitutes("rev.grip-wheels", "REV-21-2444", inventory=Inventory())
    assert not [s for s in omni if "omni" in s.component_id]
    for id in ("wcp.htd-5m-belt-15mm-rubber-coated", "wcp.htd-5m-belt-15mm"):
        for row in component(id).record.options:
            for s in substitutes(id, row=row, inventory=Inventory()):
                assert ("coated" in s.component_id) == ("coated" in id)


# Several robots ---------------------------------------------------------------------------------------


def test_every_file_for_two_robots_is_for_two_robots(tmp_path):
    rails = [RectTube(length=700, name="rail")] * 3
    screws = [Screw(thread="10-32", length=inch(1))] * 4
    write_reports(design(*rails, *screws), tmp_path, inventory=Inventory(), robots=2)

    def rows(name: str) -> list[dict[str, str]]:
        return list(csv.DictReader((tmp_path / name).read_text().splitlines()))

    cuts = rows("cut-list.csv")
    assert len(cuts) == 6
    assert len({row["bar"] for row in cuts}) == 3  # two 700 mm rails fit a 72 in bar
    [screw] = rows("hardware-list.csv")
    assert screw["quantity"] == "8"
    bought = {row["component_id"]: row for row in rows("procurement.csv")}
    assert bought["stock.tube-1x2x0.125-6061-t6"]["needed"] == "3"
    assert {row["quantity_is_for"] for row in (*cuts, screw)} == {"2 robots"}
    assert {row["quantity_is_for"] for row in rows("bom.csv")} == {"1 robot"}
    assert {row["mass_is_for"] for row in rows("mass-by-subsystem.csv")} == {"1 robot"}


def test_the_report_starts_with_what_is_not_known():
    """It used to end with "To buy: nothing with a known price". That reads as if nothing were to buy."""
    unknown = procurement_report(robot(2, "test.other-belt", "X-9"), inventory=Inventory())
    assert unknown.to_text().splitlines()[1] == (
        "1 item is not confirmed in stock, and 1 of them has no price."
    )
    assert "nothing with a known price" not in unknown.to_text()
    priced = procurement_report(robot(3), inventory=shelf("available_to_purchase"))
    assert "1 item must be bought: " in priced.headline()
    full = procurement_report(robot(3), inventory=shelf("in_stock_verified_quantity", 5))
    assert full.headline() == "Everything is in stock."


def test_the_lists_and_the_report_say_which_settings_were_changed(tmp_path):
    for path in write_reports(robot(3), tmp_path, inventory=Inventory(), settings="length=12in"):
        assert "length=12in" in path.read_text() or "nothing in this list" in path.read_text(), path.name


def test_bushings_and_guide_screws_are_bought_once_and_used_again():
    """Two tubes with three and two holes, and a guide for the top and one for the bottom of each."""
    a = Assembly("a")
    for n, holes in enumerate((3, 2)):
        tube = RectTube(length=inch(12), part_id=f"T-{n}")
        for i in range(holes):
            tube.drill("top", inch(2 + 1.37 * i * (1 + 0.2 * i)), 0, inch(0.196))
        a.add(tube, f"t{n}", at=Frame.at(y=100 * n))
    tools = guide_tools(a)
    report = procurement_report(a, inventory=Inventory(), robots=2, tools=tools)
    [bushing] = [x for x in report.lines if "bushing" in x.name]
    assert (bushing.needed, bushing.used_by) == (3, (("making the parts", 3),))
    assert "All the guides together hold 10" in bushing.why
    said = [text for p in a.parts() for g in drill_guides(p.part) for text in g.hardware()]
    names = {line.name for line in report.lines}
    assert all(any(name in text for name in names) for text in said), "the card and the list say the same"
    assert {"10-32 hex nut"} < names
    assert sum("10-32 x" in name for name in names) == 1
