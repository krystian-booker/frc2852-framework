"""The inventory: what it promises, what it refuses, and what the seeded team file says."""

from __future__ import annotations

import datetime as dt
from pathlib import Path

import pytest

from frccad.catalog import registry
from frccad.catalog.registry import Component
from frccad.catalog.schema import ComponentRecord
from frccad.export.bom import stock_id
from frccad.inventory import (
    Condition,
    FileSource,
    Inventory,
    InventoryError,
    InventorySource,
    Item,
    Rank,
    State,
    availability,
    inventory_from_rows,
    load_inventory,
    save_inventory,
)
from frccad.parts.stock import HexShaft, RectTube
from frccad.units import inch

TEAM_FILE = Path(__file__).parents[1] / "team" / "inventory.csv"


@pytest.fixture(autouse=True)
def small_catalog(monkeypatch):
    """Two made-up families, so that these tests do not depend on real catalog numbers."""
    records = [
        {
            "id": "test.wheel", "category": "wheel", "name": "Wheel", "manufacturer": "Test",
            "options": [{"part_number": "T-1-PK4"}, {"part_number": "T-2"}],
        },
        {
            "id": "test.wheel-again", "category": "wheel", "name": "Wheel", "manufacturer": "Test",
            "options": [{"part_number": "T-1"}, {"part_number": "T-9"}],
        },
        {"id": "test.screw", "category": "fastener", "name": "Screw", "manufacturer": "Test"},
        {"id": "test.hub", "category": "hub", "name": "Hub", "manufacturer": "Test", "part_number": "H-1"},
    ]  # fmt: skip
    made = {r["id"]: Component(ComponentRecord.model_validate(r), "test") for r in records}
    real = registry.catalog()
    monkeypatch.setattr(registry, "catalog", lambda: {**real, **made})


def item(**fields) -> Item:
    return Item.model_validate({"component_id": "test.wheel", "state": "commonly_stocked", **fields})


def counted(quantity: int, **fields) -> Item:
    return item(state="in_stock_verified_quantity", quantity=quantity, **fields)


# Ranking ----------------------------------------------------------------------------------------------


@pytest.mark.parametrize(
    ("state", "rank"),
    [
        ("in stock, unknown quantity", Rank.LIKELY),
        ("commonly stocked", Rank.COMMON),
        ("available to purchase", Rank.PURCHASE),
        ("special order", Rank.SPECIAL_ORDER),
        ("unavailable", Rank.UNAVAILABLE),
        ("prohibited", Rank.PROHIBITED),
        ("unknown", Rank.UNKNOWN),
    ],
)
def test_every_state_has_a_rank_and_can_be_typed_in_plain_words(state, rank):
    assert availability("test.wheel", "T-2", inventory=Inventory([item(state=state)])) is rank


def test_every_brief_state_exists():
    assert len(State) == 8


def test_a_part_nobody_recorded_is_unknown_and_never_in_stock():
    assert availability("test.wheel", "T-2", inventory=Inventory()) is Rank.UNKNOWN


def test_a_count_is_only_enough_for_what_is_free():
    shelf = Inventory([counted(10, part_number="T-2", reserved=4)])
    assert availability("test.wheel", "T-2", quantity=6, inventory=shelf) is Rank.IN_STOCK
    assert availability("test.wheel", "T-2", quantity=7, inventory=shelf) is Rank.PURCHASE
    assert shelf.look_up("test.wheel", "T-2").explain(7) == "only 6 free, 7 needed"


def test_two_boxes_of_one_part_add_up():
    shelf = Inventory(
        [counted(3, part_number="T-2", location="A"), counted(4, part_number="T-2", location="B")]
    )
    assert shelf.look_up("test.wheel", "T-2").counted == 7


def test_damaged_parts_do_not_count():
    shelf = Inventory([counted(5, part_number="T-2", condition="damaged")])
    assert shelf.look_up("test.wheel", "T-2").counted == 0
    assert availability("test.wheel", "T-2", inventory=shelf) is Rank.PURCHASE


def test_a_count_for_a_whole_family_does_not_promise_one_size():
    shelf = Inventory([counted(20)])
    assert shelf.look_up("test.wheel", "T-2").counted is None
    assert availability("test.wheel", "T-2", inventory=shelf) is Rank.COMMON


# Lookup -----------------------------------------------------------------------------------------------


def test_the_most_specific_row_wins():
    shelf = Inventory(
        [
            Item(component_id="category:wheel", state=State.SPECIAL_ORDER),
            item(state="available_to_purchase"),
            counted(2, part_number="T-2"),
        ]
    )
    assert availability("test.wheel", "T-2", inventory=shelf) is Rank.IN_STOCK
    assert availability("test.wheel", "T-1", inventory=shelf) is Rank.PURCHASE
    assert availability("test.wheel-again", "T-9", inventory=shelf) is Rank.SPECIAL_ORDER
    assert availability("test.hub", inventory=shelf) is Rank.UNKNOWN


def test_a_pack_and_a_single_are_the_same_part_even_under_another_component():
    shelf = Inventory([counted(8, part_number="T-1-PK4")])
    assert shelf.look_up("test.wheel", "T-1").counted == 8
    assert shelf.look_up("test.wheel-again", "T-1").counted == 8


def test_a_prohibited_family_cannot_be_unlocked_by_one_row():
    shelf = Inventory([item(state="prohibited"), counted(8, part_number="T-2")])
    assert availability("test.wheel", "T-2", inventory=shelf) is Rank.PROHIBITED


def test_a_row_with_sizes_covers_only_those_sizes():
    shelf = Inventory([item(component_id="test.screw", variants=["10-32"])])
    assert availability("test.screw", variant="thread=10-32, length=25.4", inventory=shelf) is Rank.COMMON
    assert availability("test.screw", variant="thread=1/4-20", inventory=shelf) is Rank.UNKNOWN
    assert availability("test.screw", variant="thread=110-32", inventory=shelf) is Rank.UNKNOWN
    assert availability("test.screw", inventory=shelf) is Rank.UNKNOWN


# Files ------------------------------------------------------------------------------------------------

FULL = Item(
    component_id="test.wheel", part_number="T-2",
    description='4 in, "soft" rouleaux é; 2 colours\nsecond line',
    manufacturer="Test", state=State.IN_STOCK_VERIFIED_QUANTITY, quantity=0, reserved=0, min_spares=0,
    location="shelf 3, bin B", condition=Condition.USED, unit_cost=0.0, currency="CAD", supplier="Shop",
    lead_time_days=0, counted_on=dt.date(2026, 12, 1), note="=not a formula",
)  # fmt: skip


@pytest.mark.parametrize("suffix", [".csv", ".json"])
def test_a_file_keeps_every_field_and_every_zero(tmp_path, suffix):
    before = [FULL, item(component_id="test.screw", variants=["10-32", "1/4-20"]), counted(12, reserved=5)]
    path = save_inventory(Inventory(before), tmp_path / f"stock{suffix}")
    assert list(load_inventory(path)) == before
    first = path.read_bytes()
    assert save_inventory(load_inventory(path), path).read_bytes() == first


def test_a_file_saved_by_a_spreadsheet_still_loads(tmp_path):
    path = tmp_path / "stock.csv"
    path.write_bytes(b"\xef\xbb\xbfComponent_ID,State,Quantity\r\ntest.wheel,Commonly stocked,\r\n,,\r\n")
    assert [i.state for i in load_inventory(path)] == [State.COMMONLY_STOCKED]


def test_bad_csv_rows_are_all_reported_by_line(tmp_path):
    path = tmp_path / "stock.csv"
    path.write_text(
        "component_id,part_number,state,quantity,unit_cost,note\n"  # line 1
        'test.wheel,T-1,commonly_stocked,,,"a note\non two lines"\n'  # lines 2 and 3
        "test.wheel,T-2,in_stok,,,\n"  # line 4
        "test.wheel,T-2,in_stock_verified_quantity,,,\n"  # line 5
        "test.hub,H-1,in_stock_verified_quantity,-3,,\n"  # line 6
        "\n"  # line 7
        "test.hub,H-1,available_to_purchase,,12,\n"  # line 8
        "test.hub,H-1,commonly_stocked,7,,\n"  # line 9
    )
    with pytest.raises(InventoryError) as caught:
        load_inventory(path)
    said = {p.split(":")[0]: p for p in caught.value.problems}
    assert sorted(said) == ["line 4", "line 5", "line 6", "line 8", "line 9"]
    assert "in_stok" in said["line 4"]
    assert "needs a quantity" in said["line 5"]
    assert "currency" in said["line 8"]
    assert "in_stock_verified_quantity" in said["line 9"]


def test_repeated_rows_are_reported_by_line(tmp_path):
    path = tmp_path / "stock.csv"
    path.write_text(
        "component_id,part_number,state\ntest.wheel,T-1,unavailable\n\ntest.wheel,T-1-PK4,unavailable\n"
    )
    with pytest.raises(InventoryError, match=r"line 4 .* repeats line 2"):
        load_inventory(path)


@pytest.mark.parametrize(
    ("text", "said"),
    [
        ("component_id,stat\ntest.wheel,unknown\n", "unknown column 'stat'"),
        ("component_id,state\ntest.wheel,unknown,extra\n", "line 2: more cells than columns"),
        ('component_id,state\n"test.wheel,unknown\n', "line 2"),
        ("", "no 'state' column"),
    ],
)
def test_a_csv_with_the_wrong_layout_says_so(tmp_path, text, said):
    path = tmp_path / "stock.csv"
    path.write_text(text)
    with pytest.raises(InventoryError, match=said):
        load_inventory(path)


def test_bad_json_items_are_reported_by_line(tmp_path):
    path = tmp_path / "stock.json"
    path.write_text(
        '{\n "version": 1,\n "items": [\n'
        '  {"component_id": "test.wheel", "state": "unknown"},\n'  # line 4
        '  {"component_id": "test.wheel",\n   "state": "unknown", "colour": "red"}\n ]\n}\n'  # line 5
    )
    with pytest.raises(InventoryError, match="line 5: colour"):
        load_inventory(path)
    path.write_text('{"version": 1,\n "items": [}\n')
    with pytest.raises(InventoryError, match="line 2"):
        load_inventory(path)


def test_problems_finds_rows_that_can_never_match():
    shelf = Inventory(
        [
            item(component_id="test.whel"),
            item(part_number="T-404"),
            item(component_id="category:wheels"),
            counted(2, part_number="T-2", reserved=3),
            item(component_id="stock.tube-1x2x0.125-6061-t6"),
            Item(description="Box of rollers", state=State.COMMONLY_STOCKED),
        ]
    )
    text = shelf.problems()
    assert [p.split(" ")[1] for p in text] == ["1", "2", "3", "4"]
    assert "did you mean test.wheel" in text[0]


# Another system ---------------------------------------------------------------------------------------


def test_another_system_only_has_to_return_rows():
    class ShopApp:
        name = "shop app"

        def read(self) -> Inventory:
            rows = [{"sku": "test.wheel", "pn": "T-2", "count": 3}]
            return inventory_from_rows(
                (
                    {
                        "component_id": r["sku"], "part_number": r["pn"], "quantity": r["count"],
                        "state": "in_stock_verified_quantity",
                    }
                    for r in rows
                ),
                self.name,
            )  # fmt: skip

    app = ShopApp()
    assert isinstance(app, InventorySource)
    assert availability("test.wheel", "T-2", quantity=3, inventory=app.read()) is Rank.IN_STOCK
    with pytest.raises(InventoryError, match=r"(?s)shop app.*row 1"):
        inventory_from_rows([{"component_id": "test.wheel", "state": "plenty"}], "shop app")


# The team's file --------------------------------------------------------------------------------------


def test_the_team_file_matches_the_catalog_and_claims_no_counts():
    team = FileSource(TEAM_FILE).read()
    assert team.problems() == []
    assert {i.state for i in team} == {State.IN_STOCK_UNKNOWN_QUANTITY, State.COMMONLY_STOCKED}
    assert all(i.quantity is None and i.unit_cost is None and i.min_spares is None for i in team)
    assert all(i.note for i in team), "every row says what the brief does and does not state"


def test_what_the_brief_says_the_team_has_ranks_ahead_of_buying():
    team = load_inventory(TEAM_FILE)
    assert availability("rev.maxplanetary-cartridge", inventory=team) is Rank.LIKELY
    assert availability("sds.4in-brass-flywheel", inventory=team) is Rank.LIKELY
    tube = RectTube(length=100, width=inch(1), height=inch(2), wall=inch(0.125), material="6061-T6")
    on_its_side = RectTube(length=100, width=inch(2), height=inch(1), wall=inch(0.125), material="6061-T6")
    hex_bar = HexShaft(length=100, across_flats=inch(0.5), material="7075-T6")
    for part in (tube, on_its_side, hex_bar):
        assert availability(stock_id(part.stock()), inventory=team) is Rank.COMMON
    other = RectTube(length=100, width=inch(1.5), height=inch(1.5))
    assert availability(stock_id(other.stock()), inventory=team) is Rank.UNKNOWN
