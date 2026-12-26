"""Bill of materials, cut list, print list and hardware list, against small designs added up by hand."""

from __future__ import annotations

import csv
import json
import math
from dataclasses import dataclass, field
from typing import ClassVar

import pytest

from frccad.catalog import registry
from frccad.catalog.registry import Component
from frccad.catalog.schema import ComponentRecord
from frccad.core.assembly import Assembly
from frccad.core.features import Hole
from frccad.core.frames import Frame
from frccad.core.part import MassProperties, Mirrored, Origin, Part
from frccad.export.bom import (
    Cost,
    Price,
    build_bom,
    cut_list,
    hardware_list,
    pack_size,
    price_of,
    print_list,
    stock_id,
)
from frccad.parts.bought import BoughtPart
from frccad.parts.rollers import RollerTube, find_tubes
from frccad.parts.stock import EndCut, HexShaft, Plate, RectTube
from frccad.team.profile import ShaftStock, TubeStock, load_profile
from frccad.units import inch
from frccad.values import Sourced, Status

SOURCES = {"s": {"url": "https://example.com", "retrieved": "2026-01-01"}}
RECORDS = [
    {
        "id": "test.wheel", "category": "wheel", "name": "Wheel", "manufacturer": "Acme", "sources": SOURCES,
        "values": {"mass": {"value": 50, "unit": "g", "status": "measured_from_cad", "source": "s"}},
        "options": [
            {"part_number": "W-2-PK4", "price_usd": 10.0},
            {"part_number": "W-4", "price_usd": 7.5, "price_cad": 9.0},
            {"part_number": "W-6"},
        ],
        "prices": [{"value": 7.5, "currency": "USD", "note": "lowest option"}],
    },
    {
        "id": "test.motor", "category": "motor", "name": "Motor", "manufacturer": "Acme",
        "part_number": "M-1",
        "prices": [{"value": 50.0, "currency": "USD"}, {"value": 70.0, "high": 90.0, "currency": "CAD"}],
    },
    {"id": "test.screw", "category": "fastener", "name": "Button head screw", "manufacturer": "Acme"},
    {
        "id": "test.nut", "category": "nut", "name": "Locknut", "manufacturer": "Acme",
        "options": [{"thread": "10-32"}, {"thread": "1/4-20"}],
    },
    {
        "id": "test.rope", "category": "rope", "name": "Rope", "manufacturer": "Acme", "part_number": "R-1",
        "prices": [{"value": 12.0, "currency": "USD"}],
    },
]  # fmt: skip


@pytest.fixture(autouse=True)
def small_catalog(monkeypatch):
    """Made-up products with round numbers, so nothing here depends on the real catalog's prices."""
    made = {r["id"]: Component(ComponentRecord.model_validate(r), "test") for r in RECORDS}
    real = registry.catalog()
    monkeypatch.setattr(registry, "catalog", lambda: {**real, **made})


@dataclass(eq=False, kw_only=True)
class Thing(BoughtPart):
    """A bought cube. ``thread`` and ``length`` are filled in for screws."""

    thread: str = ""
    length: float | None = None
    reason: str = field(default="", metadata={"key": False})

    def interfaces(self):
        return {}

    def model(self):
        from build123d import Box

        return Box(10, 10, 10)


@dataclass(eq=False, kw_only=True)
class Weight(Part):
    """A block with a stated mass, or none."""

    kg: float | None
    side: float = 10.0
    default_origin: ClassVar[Origin] = Origin.PRINTED

    def interfaces(self):
        return {}

    def build(self, lod):
        from build123d import Box

        return Box(self.side, 20, 30)

    def mass_properties(self):
        mass = Sourced.unknown("not weighed") if self.kg is None else Sourced(self.kg, Status.ESTIMATED)
        return MassProperties(mass, (0, 0, 0), Status.ESTIMATED)


@dataclass(eq=False, kw_only=True)
class GamePiece(Weight):
    default_origin: ClassVar[Origin] = Origin.REFERENCE


def assembly(name: str, **parts) -> Assembly:
    a = Assembly(name)
    for i, (label, item) in enumerate(parts.items()):
        a.add(item, label, at=Frame.at(x=1000 * i))
    return a


# Grouping -----------------------------------------------------------------------------------------------


def test_sections_quantities_and_paths():
    plate = Plate(thickness=5, size=(100, 60), part_id="A-1", name="plate")
    wheel = Thing(component_id="test.wheel", part_number="W-4")
    same_again = Thing(component_id="test.wheel", part_number="W-4")
    arm = assembly("arm", plate=plate, wheel_a=wheel, wheel_b=same_again)
    robot = assembly(
        "robot",
        arm=arm,
        spare=wheel,
        other_hand=Mirrored(base=plate),
        box=Weight(kg=0.1),
        ball=GamePiece(kg=9),
    )
    bom = build_bom(robot)
    assert [(b.name, b.shop_numbers, b.quantity) for b in bom.made] == [
        ("plate", ("A-1",), 1),
        ("plate (mirrored)", ("A-1 (mirrored)",), 1),
    ]
    assert [(b.order_number, b.quantity, b.used_in) for b in bom.bought] == [
        ("W-4", 3, ("arm/wheel_a", "arm/wheel_b", "spare"))
    ]
    assert len(bom.printed) == len(bom.reference) == 1
    assert sum(b.quantity for b in bom.lines) == len(robot.parts())


# Mass ---------------------------------------------------------------------------------------------------


def test_mass_adds_up_and_unknown_is_named_and_not_zero():
    robot = assembly(
        "robot",
        arm=assembly("arm", a=Weight(kg=0.25), b=Weight(kg=0.25), c=Weight(kg=None)),
        wheel=Thing(component_id="test.wheel", part_number="W-4"),  # 50 g
        motor=Thing(component_id="test.motor"),  # no mass in the catalog
        ball=GamePiece(kg=9),
    )
    bom = build_bom(robot)
    assert bom.mass().known_kg == pytest.approx(0.55)
    assert bom.mass().unknown == ("arm/c", "motor")
    assert bom.mass().describe() == "0.550 kg, plus 2 parts whose mass is unknown"
    by = bom.mass_by_subsystem()
    assert by["arm"].known_kg == pytest.approx(0.5)
    assert by["(top level)"].unknown == ("motor",)
    assert build_bom(assembly("a", c=Weight(kg=None))).mass().status == "unknown"


def test_a_drilled_part_is_weighed_from_its_volume():
    from frccad.catalog.materials import density

    plate = Plate(thickness=10, size=(100, 50), material="petg")
    plate.drill("top", 0, hole=Hole(20))
    [line] = build_bom(assembly("a", p=plate, q=plate)).made
    grams_each = (100 * 50 * 10 - math.pi * 100 * 10) * 1e-9 * density("petg").value * 1000
    assert line.total_mass_kg * 1000 == pytest.approx(2 * grams_each, rel=1e-6)


# Price --------------------------------------------------------------------------------------------------


def test_costs_buy_whole_packs_and_keep_currencies_and_gaps_apart():
    cost = Cost.of(
        [
            ("wheels", 5, Price(10, 12, "CAD", pack=4)),  # two packs
            ("belt", 2, Price(3.5, None, "CAD")),  # a "from" price
            ("gear", 1, Price(8, 8, "USD")),
            ("mystery", 1, None),
            ("not needed", 0, Price(99, 99, "CAD")),
        ]
    )
    assert cost.low == {"CAD": 27.0, "USD": 8.0}
    assert cost.high == {"CAD": None, "USD": 8.0}
    assert cost.describe() == "at least 27.00 CAD plus 8.00 USD; 1 item has no known price"


def test_a_price_belongs_to_the_option_that_was_chosen():
    assert price_of("test.wheel", "W-2-PK4") == Price(10, 10, "USD", pack=4)
    assert price_of("test.wheel", "W-4").low == 9  # Canadian price first
    assert price_of("test.wheel", "W-4", currency="USD").low == 7.5
    family = price_of("test.wheel", "W-6")  # only a family price, so W-6 may cost more
    assert (family.low, family.high) == (7.5, None)
    assert (price_of("test.motor").low, price_of("test.motor").high) == (70, 90)
    assert price_of("test.screw") is None
    assert pack_size("test.wheel", "W-2-PK4") == 4
    assert pack_size("test.wheel", "W-4") is None


def test_unknown_prices_are_listed_and_a_roll_is_not_multiplied():
    robot = assembly(
        "robot",
        **{f"w{i}": Thing(component_id="test.wheel", part_number="W-2-PK4") for i in range(5)},
        screw=Thing(component_id="test.screw", thread="10-32", length=25.4),
        rope_a=Thing(component_id="test.rope"),
        rope_b=Thing(component_id="test.rope"),
    )
    cost = build_bom(robot).cost()
    assert cost.low == {"USD": 20.0}  # 5 wheels need two 4-packs
    assert cost.unpriced == ("Button head screw", "Rope")
    rope = next(b for b in build_bom(robot).bought if b.name == "Rope")
    assert any("12.00 USD" in n for n in rope.notes)


def test_a_moving_piece_of_a_bought_unit_is_listed_but_not_ordered():
    @dataclass(eq=False, kw_only=True)
    class InTheUnit(Weight):
        default_origin: ClassVar[Origin] = Origin.BOUGHT
        unit: str = ""

        @property
        def comes_with(self) -> str:
            return self.unit

    wheel = InTheUnit(kg=0.0, name="wheel", unit="test.motor")
    robot = assembly("robot", unit=Thing(component_id="test.motor"), wheel=wheel)
    bom = build_bom(robot)
    assert bom.cost().unpriced == ()
    assert bom.cost().low == {"CAD": 70.0}
    [wheel] = [b for b in bom.bought if b.name == "wheel"]
    assert wheel.to_dict()["order_number"] == ""
    # A bought part nobody has weighed or listed is still a gap.
    [other] = build_bom(assembly("robot", part=InTheUnit(kg=None))).bought
    assert other.to_dict()["order_number"] == "unknown"


def test_roller_tube_bought_by_the_bar_keeps_its_catalog_id_and_sold_length(team):
    size = next(t for t in find_tubes() if registry.component(t.stock_id).value("length").known)
    sold = registry.component(size.stock_id).get("length")
    piece = RollerTube(
        length=sold / 2 - 10,
        stock_id=size.stock_id,
        outside_diameter=size.outside_diameter,
        inside_diameter=size.inside_diameter,
    )
    [stock] = cut_list(assembly("robot", a=piece, b=piece, c=piece), team=team, kerf_mm=3).stock
    assert stock.stock_id == size.stock_id
    assert stock.bar_length == sold
    assert [len(bar.pieces) for bar in stock.bars] == [2, 1]


# Hardware -----------------------------------------------------------------------------------------------


def test_hardware_is_one_line_per_size_over_the_whole_robot():
    def screw(length: float, thread: str = "10-32", reason: str = "") -> Thing:
        return Thing(component_id="test.screw", thread=thread, length=length, reason=reason)

    robot = assembly(
        "robot",
        arm=assembly("arm", a=screw(25.4), b=screw(12.7, reason="short")),
        base=assembly("base", a=screw(25.4), b=screw(25.4), c=screw(20, "M5")),
        nut=Thing(component_id="test.nut", thread="10-32"),
        big=screw(25.4, "1/4-20"),
        wheel=Thing(component_id="test.wheel", part_number="W-4"),
    )
    found = [(h.thread, h.kind, h.length_mm, h.quantity) for h in hardware_list(robot).lines]
    assert found == [  # by diameter: #10 is 4.83 mm, M5 is 5 mm, 1/4 in is 6.35 mm
        ("10-32", "fastener", 12.7, 1),
        ("10-32", "fastener", 25.4, 3),
        ("10-32", "nut", None, 1),
        ("M5", "fastener", 20, 1),
        ("1/4-20", "fastener", 25.4, 1),
    ]
    assert hardware_list(robot).lines[1].by_subsystem == (("arm", 1), ("base", 2))


# Cut list -----------------------------------------------------------------------------------------------


@pytest.fixture
def team():
    """The team profile with one bar of each kind, so lengths are known here."""
    bar = {"width_in": 1, "height_in": 2, "wall_in": 0.125, "length_in": 72, "material": "6061-T6"}
    shaft = {"across_flats_in": 0.5, "length_in": 36, "material": "7075-T6", "confirmed": True}
    real = load_profile()
    stock = real.stock.model_copy(
        update={"tube": [TubeStock.model_validate(bar)], "hex_shaft": [ShaftStock.model_validate(shaft)]}
    )
    return real.model_copy(update={"stock": stock})


def tube(length: float, **more) -> RectTube:
    return RectTube(length=length, width=inch(1), height=inch(2), wall=inch(0.125), **more)


def test_nesting_by_hand(team):
    # A 72 in bar is 1828.8 mm. With a 3 mm kerf: 3 to square the end, then 600 + 3 three times = 1812,
    # which leaves 16.8. The fourth 600 starts a second bar, and the 200 goes there too, because only 16.8
    # is left on the first: 1828.8 - 3 - 603 - 203 = 1019.8.
    long, short = tube(600, name="long"), tube(200, name="short")
    robot = assembly("robot", a=long, b=long, c=long, d=long, e=short)
    [bars] = cut_list(robot, team=team, kerf_mm=3).stock
    assert [[length for _, length in bar.pieces] for bar in bars.bars] == [[600, 600, 600], [600, 200]]
    assert [bar.offcut for bar in bars.bars] == pytest.approx([16.8, 1019.8])


def test_kerf_can_need_another_bar(team):
    half = tube(inch(36))
    [bars] = cut_list(assembly("robot", a=half, b=half), team=team, kerf_mm=3).stock
    assert len(bars.bars) == 2, "two halves of a bar cannot both survive a saw cut"
    [ideal] = cut_list(assembly("robot", a=half, b=half), team=team, kerf_mm=0).stock
    assert len(ideal.bars) == 1


def test_a_whole_bar_is_not_cut_and_a_longer_part_is_reported(team):
    parts = {"whole": HexShaft(length=inch(36), name="whole"), "long": HexShaft(length=950, name="too long")}
    [bars] = cut_list(assembly("robot", **parts), team=team, kerf_mm=3).stock
    assert [bar.pieces for bar in bars.bars] == [(("whole", inch(36)),)]
    assert bars.bars[0].offcut == 0
    assert bars.too_long == ("too long",)


def test_two_robots_share_bars(team):
    robot = assembly("robot", a=tube(500))
    [bars] = cut_list(robot, team=team, kerf_mm=3, robots=3).stock
    assert len(bars.bars) == 1
    assert bars.pieces[0].quantity == 3


def test_stock_the_team_does_not_list_is_named_but_not_nested(team):
    robot = assembly(
        "robot",
        odd=RectTube(length=300, width=inch(1.5), height=inch(1.5)),
        alloy=tube(300, material="6063-T5"),
        plate=Plate(thickness=inch(0.125), size=(100, 40)),
    )
    cuts = cut_list(robot, team=team, kerf_mm=3)
    assert all(s.bars == () and s.bar_length is None and s.notes for s in cuts.stock)
    sheet = next(s for s in cuts.stock if "sheet" in s.stock_id)
    assert (sheet.pieces[0].length, sheet.pieces[0].width) == (100, 40)


def test_the_assumed_kerf_is_reported_and_miters_reach_the_saw(team):
    cuts = cut_list(assembly("robot", a=tube(300, end_cut=EndCut("end", 45, "top"))), team=team)
    assert any("kerf" in a for a in cuts.assumptions)
    assert cuts.stock[0].pieces[0].ends == "end 45 deg miter across the top face"
    measured = cut_list(assembly("r", a=tube(300)), team=team, kerf_mm=2)
    assert not any("kerf" in a for a in measured.assumptions)


def test_a_bar_has_one_id_however_the_alloy_is_written():
    a, b = tube(100, material="6061-T6"), tube(200, material="generic.aluminum-6061-t6")
    assert stock_id(a.stock()) == stock_id(b.stock()) == "stock.tube-1x2x0.125-6061-t6"


# Print list ---------------------------------------------------------------------------------------------


def test_the_print_list_knows_size_volume_and_whether_it_fits(team):
    printer = team.printers[0].model_copy(update={"name": "small", "build_mm": (100, 100, 100)})
    team = team.model_copy(update={"printers": [printer]})
    robot = assembly("robot", fits=Weight(kg=0.01, side=50), big=Weight(kg=0.01, side=150))
    big, fits = sorted(print_list(robot, team=team).lines, key=lambda p: -p.size[0])
    assert fits.size == pytest.approx((50, 20, 30))
    assert fits.volume_cm3 == pytest.approx(30)
    assert fits.printers == ("small",)
    assert big.printers == ()
    assert big.notes


# Files --------------------------------------------------------------------------------------------------


def test_files_spell_out_unknowns_and_repeat_exactly(tmp_path):
    robot = assembly(
        "robot",
        motor=Thing(component_id="test.motor"),
        screw=Thing(component_id="test.screw", thread="10-32", length=25.4),
        part=Weight(kg=None),
    )
    bom = build_bom(robot)
    path = bom.save(tmp_path / "bom.csv")
    rows = {r["name"]: r for r in csv.DictReader(path.read_text().splitlines())}
    assert rows["Button head screw"]["order_number"] == "unknown"
    assert rows["Button head screw"]["pack_price_low"] == "unknown"
    assert rows["Button head screw"]["variant"] == "thread=10-32, length=25.4"
    assert rows["Motor"]["unit_mass_kg"] == "unknown"
    assert rows["Motor"]["pack_price_low"] == "70.0"
    data = json.loads(bom.save(tmp_path / "bom.json").read_text())
    assert data["mass"]["complete"] is False
    assert data["cost_to_buy_everything"]["price_unknown"] == ["Button head screw"]
    assert data["order_number_unknown"] == ["Button head screw"]
    for name in ("bom.csv", "bom.json"):
        first = (tmp_path / name).read_bytes()
        assert build_bom(robot).save(tmp_path / name).read_bytes() == first
