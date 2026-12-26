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
    row = item(state=state, part_number="T-2")
    assert availability("test.wheel", "T-2", inventory=Inventory([row])) is rank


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


def test_an_uncounted_family_does_not_promise_one_size():
    shelf = Inventory([item(state="in stock, unknown quantity")])
    assert availability("test.wheel", "T-2", inventory=shelf) is Rank.COMMON
    assert "check that it has this exact one" in shelf.look_up("test.wheel", "T-2").explain()
    assert availability("test.hub", inventory=Inventory([item(
        component_id="test.hub", state="in stock, unknown quantity"
    )])) is Rank.LIKELY, "one product, so the row can only mean this one"  # fmt: skip


def test_a_counted_family_that_is_too_small_is_not_enough():
    shelf = Inventory([counted(5, reserved=2)])
    stock = shelf.look_up("test.wheel", "T-2")
    assert stock.at_most == 3
    assert stock.rank(3) is Rank.COMMON
    assert stock.rank(4) is Rank.PURCHASE
    assert "at most 3 free, 4 needed" in stock.explain(4)
    # An uncounted box of the same family may hold the rest.
    more = Inventory([counted(5), item(state="in stock, unknown quantity", location="attic")])
    assert more.look_up("test.wheel", "T-2").rank(9) is Rank.COMMON


# Lookup -----------------------------------------------------------------------------------------------


@pytest.mark.parametrize(
    ("component", "number"), [("rev.neo-vortex", "REV-21-1652"), ("rev.maxplanetary-base-kit", None)]
)
def test_extra_items_on_a_page_do_not_hide_a_count_of_the_product_itself(component, number):
    """The Vortex page also lists shafts, and the base kit lists its stage counts. A motor is a motor."""
    assert registry.component(component).record.options, "this test needs an entry with option rows"
    shelf = Inventory([counted(2, component_id=component)])
    stock = shelf.look_up(component, number)
    assert (stock.exact, stock.counted) == (True, 2)
    assert stock.rank(3) is Rank.PURCHASE
    assert shelf.problems() == []


def test_a_count_of_motors_is_not_a_count_of_their_shafts():
    shelf = Inventory([counted(9, component_id="rev.neo-vortex")])
    shaft = next(o for o in registry.component("rev.neo-vortex").record.options if o.get("part_number"))
    assert shelf.look_up("rev.neo-vortex", shaft["part_number"]).rank() is Rank.UNKNOWN


def test_a_count_that_could_be_any_size_is_reported():
    [said] = Inventory([counted(4, component_id="sds.mk4i")]).problems()
    assert "9 versions" in said
    assert "variants" in said
    [said] = Inventory([counted(4)]).problems()
    assert "2 versions; give the part_number" in said


@pytest.mark.parametrize(
    ("component", "row"),
    [
        ("ctre.cancoder", {"part_number": "19-676768"}),
        ("limelight.systemcore", {"variants": ["4 GB RAM (required in FRC in 2027)"]}),
    ],
)
def test_a_design_that_does_not_choose_a_version_still_finds_the_counted_ones(component, row):
    shelf = Inventory([counted(2, component_id=component, **row)])
    assert shelf.problems() == []
    stock = shelf.look_up(component)
    assert stock.rank(2) is Rank.COMMON, "the counted ones may be another version"
    assert stock.rank(3) is Rank.PURCHASE
    assert shelf.look_up(component, "no-such-number").rank() is Rank.UNKNOWN


def test_one_number_for_a_connector_in_many_colours_is_enough():
    shelf = Inventory([counted(4, component_id="anderson.sb50", part_number="992")])
    assert shelf.look_up("anderson.sb50", "992").counted == 4
    assert shelf.problems() == []


def test_one_number_for_belts_of_many_lengths_is_not_enough():
    shelf = Inventory([counted(4, component_id="ttb.htd-5m-belt-9mm", part_number="TTB-0131")])
    stock = shelf.look_up("ttb.htd-5m-belt-9mm", "TTB-0131", variant="60 teeth")
    assert (stock.counted, stock.at_most) == (None, 4)
    assert "44 versions; give the size in variants" in shelf.problems()[0]
    row = counted(4, component_id="ttb.htd-5m-belt-9mm", part_number="TTB-0131", variants=["60 teeth"])
    assert Inventory([row]).look_up("ttb.htd-5m-belt-9mm", "TTB-0131", variant="60 teeth").counted == 4
    assert Inventory([row]).look_up("ttb.htd-5m-belt-9mm", "TTB-0131", variant="80 teeth").rows == ()
    assert Inventory([row]).problems() == []


@pytest.mark.parametrize(
    "written",
    ["10-32 x 1/2 in", '10-32x0.5"', "#10-32 X 1/2 inch", "10-32 x .5 in", "10-32 × 12.7 mm", '10-32 x 1/2"'],
)
def test_one_size_can_be_written_in_many_ways(written):
    shelf = Inventory([counted(50, component_id="test.screw", variants=[written])])
    assert shelf.look_up("test.screw", variant="10-32 x 1/2 in").counted == 50
    assert shelf.look_up("test.screw", variant="10-32 x 1-1/2 in").rank() is Rank.UNKNOWN
    assert shelf.look_up("test.screw", variant="1/4-20 x 1/2 in").rank() is Rank.UNKNOWN


def test_a_short_name_for_a_version_finds_it_but_does_not_promise_it():
    wanted = "ratio L2, drive motor rev.neo-vortex, steer motor rev.neo-vortex, wheel billet"
    shelf = Inventory([counted(4, component_id="sds.mk4i", variants=["L2"])])
    assert shelf.look_up("sds.mk4i", variant=wanted).rank(4) is Rank.COMMON, "with which motor and wheel?"
    assert shelf.look_up("sds.mk4i", variant=wanted).rank(5) is Rank.PURCHASE
    assert shelf.look_up("sds.mk4i", variant=wanted.replace("L2", "L3")).rank() is Rank.UNKNOWN
    all_of_it = Inventory([counted(4, component_id="sds.mk4i", variants=[wanted])])
    assert all_of_it.look_up("sds.mk4i", variant=wanted).counted == 4
    assert shelf.problems() == all_of_it.problems() == []


def test_a_count_for_several_sizes_or_no_length_is_not_a_count_of_one():
    both = Inventory([counted(50, component_id="test.screw", variants=["10-32 x 1 in", "10-32 x 2 in"])])
    assert both.look_up("test.screw", variant="10-32 x 1 in").counted is None
    assert "give each size its own row" in "".join(both.problems())
    loose = Inventory([counted(50, component_id="test.screw", variants=["10-32"])])
    assert loose.look_up("test.screw", variant="10-32 x 1 in").counted is None


@pytest.mark.parametrize(
    "written",
    ["stock.tube-2x1x0.125-6061-t6", "stock.tube-1x2x.125-6061-T6", "stock.tube-1x2x1/8-6061-t6"],
)
def test_a_tube_turned_on_its_side_is_the_same_bar(written):
    rail = RectTube(length=500, width=inch(1), height=inch(2), wall=inch(0.125))
    shelf = Inventory([counted(10, component_id=written)])
    assert shelf.look_up(stock_id(rail.stock())).counted == 10
    assert shelf.problems() == []
    other = RectTube(length=500, width=inch(1), height=inch(2), wall=inch(0.0625))
    assert shelf.look_up(stock_id(other.stock())).rows == ()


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
    assert availability("test.screw", variant="10-32 x 1 in", inventory=shelf) is Rank.COMMON
    assert availability("test.screw", variant="1/4-20 x 1 in", inventory=shelf) is Rank.UNKNOWN
    assert availability("test.screw", variant="110-32 x 1 in", inventory=shelf) is Rank.UNKNOWN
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
        ("component_id;state\ntest.wheel;unknown\n", "save it again with commas"),
        ("component_id\tstate\ntest.wheel\tunknown\n", "split by tabs"),
    ],
)
def test_a_csv_with_the_wrong_layout_says_so(tmp_path, text, said):
    path = tmp_path / "stock.csv"
    path.write_text(text)
    with pytest.raises(InventoryError, match=said):
        load_inventory(path)


@pytest.mark.parametrize("encoding", ["cp1252", "mac_roman", "utf-16"])
def test_a_file_in_another_encoding_says_how_to_save_it(tmp_path, encoding):
    path = tmp_path / "stock.csv"
    path.write_bytes("component_id,state,note\ntest.wheel,unknown,reçu en août\n".encode(encoding))
    with pytest.raises(InventoryError, match=r"stock\.csv(?s:.)*line [12]: .*CSV UTF-8"):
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


@pytest.mark.parametrize(
    ("component", "variants", "said"),
    [
        ("unbrako.socket-head-cap-screw-inch", ["Oct-32"], "looks like a date"),
        ("unbrako.socket-head-cap-screw-inch", ["2026-10-32"], "looks like a date"),
        ("unbrako.socket-head-cap-screw-inch", ["10-33 x 1 in"], "no size 10-33"),
        ("unbrako.socket-head-cap-screw-inch", ["10-32 x 1.07 in"], "not listed in that length"),
        ("unbrako.socket-head-cap-screw-inch", ["10-32"], "which length"),
        ("sds.mk4i", ["L9"], "no size"),
        ("rev.neo-v1-1", ["L2"], "leave variants empty"),
        ("stock.tub-1x2x0.125-6061-t6", [], "did you mean tube"),
        ("stock.tube-1x2-6061-t6", [], "width, height and wall"),
        ("stock.tube-1x2x0.125-6061", [], "temper"),
        ("stock.tube", [], "such as stock.tube-1x2x0.125-6061-t6"),
        ("category:wheel", [], "count each part in its own row"),
    ],
)
def test_a_row_that_cannot_match_says_what_to_write_instead(component, variants, said):
    problems = Inventory([counted(5, component_id=component, variants=variants)]).problems()
    assert len(problems) == 1
    assert said in problems[0]


def test_good_rows_raise_no_problem():
    rows = [
        counted(5, component_id="unbrako.socket-head-cap-screw-inch", variants=["10-32 x 1 in"]),
        item(component_id="unbrako.socket-head-cap-screw-inch", variants=["10-32", "1/4-20"], location="B"),
        counted(2, component_id="stock.sheet-0.125-polycarbonate"),
        counted(2, component_id="stock.hex-0.5-7075-t6"),
        counted(1, component_id="rev.neo-vortex", part_number="REV-21-1652"),
    ]
    assert Inventory(rows).problems() == []


def test_every_size_the_reports_print_can_be_counted():
    """Copying the size from the procurement report into the inventory must name that very part."""
    from frccad.export.bom import variant_of
    from frccad.parts.fasteners import HeatSetInsert, Nut, Screw, Washer
    from frccad.parts.swerve import MK4iBody

    parts = [
        Screw(thread="10-32", length=inch(1)), Screw(thread="M3", length=12),
        Nut(thread="10-32", style="nylon"), Washer(thread="10-32", style="large"),
        HeatSetInsert(thread="10-32", length=inch(0.25)), MK4iBody(ratio="L2"),
    ]  # fmt: skip
    for part in parts:
        size = variant_of(part)
        shelf = Inventory([counted(7, component_id=part.component_id, variants=[size])])
        assert shelf.look_up(part.component_id, variant=size).counted == 7, size
        assert shelf.problems() == [], size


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
    assert availability("rev.maxplanetary-base-kit", inventory=team) is Rank.LIKELY
    # The brief says "nearly all" ratios, so no single ratio is likely to be there.
    assert availability("rev.maxplanetary-cartridge", "REV-21-2103", inventory=team) is Rank.COMMON
    assert availability("sds.4in-brass-flywheel", inventory=team) is Rank.LIKELY
    tube = RectTube(length=100, width=inch(1), height=inch(2), wall=inch(0.125), material="6061-T6")
    on_its_side = RectTube(length=100, width=inch(2), height=inch(1), wall=inch(0.125), material="6061-T6")
    hex_bar = HexShaft(length=100, across_flats=inch(0.5), material="7075-T6")
    for part in (tube, on_its_side, hex_bar):
        assert availability(stock_id(part.stock()), inventory=team) is Rank.COMMON
    other = RectTube(length=100, width=inch(1.5), height=inch(1.5))
    assert availability(stock_id(other.stock()), inventory=team) is Rank.UNKNOWN
