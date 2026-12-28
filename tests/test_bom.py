"""Bill of materials, cut list, print list and hardware list, against small designs added up by hand."""

from __future__ import annotations

import csv
import json
import math
import re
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
    identity,
    is_estimate,
    limit_lines,
    pack_size,
    price_of,
    print_list,
    stock_id,
    supply_warning,
)
from frccad.export.reports import procurement_report
from frccad.fab.steps import plan_work
from frccad.generators.bumpers import BumperBoard
from frccad.generators.winch import DrumHub
from frccad.parts.bought import BoughtPart
from frccad.parts.motors import motor
from frccad.parts.planetary import OUTPUT_SHAFT, PlanetaryShaft
from frccad.parts.rollers import RollerHub, RollerTube, find_tubes
from frccad.parts.spacers import TurnedSpacer
from frccad.parts.stock import EndCut, HexShaft, Plate, RectTube, TappedEnd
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
        "id": "test.belt", "category": "belt", "name": "Belt", "manufacturer": "Acme", "part_number": "B-5",
        "options": [{"teeth": 60, "price_usd": 4.0}, {"teeth": 80, "price_usd": 6.0}],
    },
    {
        "id": "test.old-motor", "category": "motor", "name": "Old motor", "manufacturer": "Acme",
        "prices": [{"value": 42.5, "currency": "USD", "note": "clearance price, list 50.00, out of stock"}],
    },
    {
        "id": "test.cheap-motor", "category": "motor", "name": "Cheap", "manufacturer": "Acme",
        "sources": SOURCES, "prices": [{"value": 20.0, "currency": "USD", "note": "sale price"}],
        "values": {
            "lifecycle": {
                "value": "discontinued", "unit": "text", "status": "manufacturer_verified", "source": "s",
                "note": "replaced by the new one",
            }
        },
    },
    {
        "id": "test.controller", "category": "motor_controller", "name": "Controller", "manufacturer": "Acme",
        "sources": SOURCES,
        "values": {
            "in_stock": {
                "value": False, "unit": "bool", "status": "manufacturer_verified", "source": "s",
                "note": "out of stock, expected early January",
            }
        },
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
        ("plate (mirrored)", ("A-1-M",), 1),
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
        length=sold / 2 - 20,  # two of them and three saw cuts leave 31 mm, more than the reserve
        stock_id=size.stock_id,
        outside_diameter=size.outside_diameter,
        inside_diameter=size.inside_diameter,
    )
    [stock] = cut_list(assembly("robot", a=piece, b=piece, c=piece), team=team, kerf_mm=3).stock
    assert stock.stock_id == size.stock_id
    assert stock.bar_length == sold
    assert [len(bar.pieces) for bar in stock.bars] == [2, 1]


def test_what_a_design_does_with_a_part_does_not_change_what_to_buy():
    @dataclass(eq=False, kw_only=True)
    class Eye(Thing):
        sees: float = field(default=0.0, metadata={"buy": False})
        version: int = 1

    robot = assembly(
        "robot",
        near=Eye(component_id="test.screw", sees=150),
        far=Eye(component_id="test.screw", sees=300),
        other=Eye(component_id="test.screw", sees=300, version=2),
    )
    lines = build_bom(robot).bought
    assert sorted(line.variant for line in lines) == ["1 version", "1 version", "2 version"]
    near, far, other = (next(x for x in lines if x.used_in == (path,)) for path in ("near", "far", "other"))
    assert identity(near) == identity(far) != identity(other)


@pytest.mark.parametrize(
    ("thread", "length", "size"),
    [
        ("10-32", 25.4, "10-32 x 1 in"),
        ("10-32", 31.75, "10-32 x 1-1/4 in"),
        ("1/4-20", 12.7, "1/4-20 x 1/2 in"),
        ("10-32", 20, "10-32 x 20 mm"),  # no fraction of an inch
        ("M5", 25.4, "M5 x 25.4 mm"),
    ],
)
def test_a_screw_size_is_written_as_on_the_bag(thread, length, size):
    screw = Thing(component_id="test.screw", thread=thread, length=length)
    assert build_bom(assembly("robot", a=screw)).bought[0].variant == size


def test_belts_sold_under_one_number_keep_their_teeth():
    @dataclass(eq=False, kw_only=True)
    class Belt(Thing):
        teeth: int

        @property
        def option(self):
            return next(o for o in self.component.record.options if o["teeth"] == self.teeth)

    robot = assembly(
        "robot", a=Belt(component_id="test.belt", teeth=60), b=Belt(component_id="test.belt", teeth=80)
    )
    lines = build_bom(robot).bought
    assert [(b.order_number, b.variant) for b in lines] == [("B-5", "60 teeth"), ("B-5", "80 teeth")]
    assert build_bom(robot).cost().low == {"USD": 10.0}
    assert len({identity(b) for b in lines}) == 2


def test_the_other_hand_of_a_bought_part_is_another_product():
    left = Thing(component_id="test.wheel", part_number="W-4")
    also = Thing(component_id="test.wheel", part_number="W-6")
    robot = assembly("robot", a=left, b=Mirrored(base=left), c=Mirrored(base=also))
    found = {b.used_in[0]: b for b in build_bom(robot).bought}
    assert found["b"].variant == "mirror image of W-4"
    assert found["c"].variant == "mirror image of W-6"
    assert len({identity(b) for b in found.values()}) == 3
    assert found["b"].order_number is None
    assert any("check that this hand is sold" in n for n in found["b"].notes)
    assert build_bom(robot).cost().unpriced == ("Wheel (mirrored)",)


def test_a_sale_price_can_go_back_up_and_empty_shelves_are_named():
    old = price_of("test.old-motor")
    assert (old.low, old.high) == (42.5, 50)
    ends = price_of("test.cheap-motor")
    assert (ends.low, ends.high) == (20, None), "nobody says what it costs after the sale"
    assert "out of stock" in supply_warning("test.old-motor", {}, old)
    assert "replaced by the new one" in supply_warning("test.cheap-motor", {}, ends)
    assert "early January" in supply_warning("test.controller", {})
    assert supply_warning("test.motor", {}, price_of("test.motor")) == ""
    [line] = build_bom(assembly("robot", a=Thing(component_id="test.old-motor"))).bought
    assert any("may not be for sale" in n for n in line.notes)


# Hardware -----------------------------------------------------------------------------------------------


def test_screws_that_come_with_a_bought_unit_are_not_in_the_hardware_list():
    class Fitted(Thing):
        comes_with = "test.motor"

    robot = assembly("robot", a=Fitted(component_id="test.nut"), b=Thing(component_id="test.nut"))
    assert [h.quantity for h in hardware_list(robot).lines] == [1]


def test_every_list_scales_with_the_robots_and_says_so(team):
    robot = assembly(
        "robot", rail=tube(500), nut=Thing(component_id="test.nut", thread="10-32"), box=Weight(kg=0.1)
    )
    assert hardware_list(robot, robots=2).lines[0].to_dict()["quantity"] == 2
    assert hardware_list(robot, robots=2).lines[0].by_subsystem == (("(top level)", 2),)
    assert print_list(robot, team=team, robots=2).lines[0].to_dict()["quantity"] == 2
    cuts = cut_list(robot, team=team, kerf_mm=3, robots=2)
    assert len(cuts.stock[0].bars[0].pieces) == 2
    rows = [
        hardware_list(robot, robots=2).lines[0].to_dict(),
        print_list(robot, team=team, robots=2).lines[0].to_dict(),
        *cuts.to_dict()["cuts"],
    ]
    assert {row["quantity_is_for"] for row in rows} == {"2 robots"}
    assert {b.to_dict()["quantity_is_for"] for b in build_bom(robot).lines} == {"1 robot"}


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
    # A 72 in bar is 1828.8 mm. With a 3 mm kerf: 3 to square the end, then 600 + 3 three times = 1812. That
    # leaves 16.8, less than the reserve of 25.4 mm, so only two go on each bar. The 200 goes on the first:
    # 1828.8 - 3 - 603 - 603 - 203 = 416.8, and 1828.8 - 3 - 603 - 603 = 619.8 on the second.
    long, short = tube(600, name="long"), tube(200, name="short")
    robot = assembly("robot", a=long, b=long, c=long, d=long, e=short)
    [bars] = cut_list(robot, team=team, kerf_mm=3).stock
    assert [[length for _, length in bar.pieces] for bar in bars.bars] == [[600, 600, 200], [600, 600]]
    assert [bar.offcut for bar in bars.bars] == pytest.approx([416.8, 619.8])


def test_no_bar_is_used_to_its_last_millimetre(team):
    """A bar can be a little short, and a cut can go wrong. The rehearsal had 0.043 in left of 72 in."""
    left = inch(72) - 3 * 3 - inch(0.043)
    robot = assembly("robot", a=tube(left / 2, name="a"), b=tube(left / 2, name="b"))
    cuts = cut_list(robot, team=team, kerf_mm=3)
    assert len(cuts.stock[0].bars) == 2
    shared = cut_list(assembly("robot", a=tube(100), b=tube(120)), team=team)
    assert any("1 in of every bar that is shared stays unused" in a for a in shared.assumptions)
    [alone] = cut_list(assembly("robot", a=tube(inch(71.5), name="long")), team=team, kerf_mm=3).stock
    assert len(alone.bars) == 1  # by itself it fits, and the list says to look first
    assert any("measure the bar first" in n and "long" in n for n in alone.notes)


def test_a_part_for_the_lathe_is_sawn_longer_and_the_list_gives_both_lengths(team, tmp_path):
    """The job card and the list used to say different lengths, and neither said that the other did."""
    shaft = HexShaft(length=inch(24.945), part_id="E-35", start_tap=TappedEnd("10-32", inch(0.159), 19))
    spacer = TurnedSpacer(length=inch(1), bore=inch(0.196), part_id="E-36")
    plain = HexShaft(length=inch(10), part_id="E-37")
    path = cut_list(assembly("robot", a=shaft, b=spacer, c=plain), team=team).save(tmp_path / "cuts.csv")
    rows = {row["part"].split()[0]: row for row in csv.DictReader(path.open())}
    assert (rows["E-35"]["length_in"], rows["E-35"]["finished_in"]) == ("25.008", "24.945")
    assert (rows["E-36"]["length_in"], rows["E-36"]["finished_in"]) == ("1.062", "1.0")
    assert (rows["E-37"]["length_in"], rows["E-37"]["finished_in"]) == ("10.0", "10.0")
    [step] = [s for s in plan_work(shaft, [], team).steps if s.title == "Cut it square to length"]
    assert "cut it square, 25.008 in" in step.words
    assert "The lathe takes it down to 24.945 in" in step.words
    assert "Saw off a piece 1.062 in" in plan_work(spacer, [], team).steps[0].words


def test_what_is_only_an_estimate_is_on_no_bar_and_has_no_size(team, tmp_path):
    board = tube(600, name="bumper board (ESTIMATE, DO NOT CUT)", part_id="E-1")
    cuts = cut_list(assembly("robot", a=board, b=tube(500, part_id="E-2")), team=team)
    [[(label, _)]] = [bar.pieces for bar in cuts.stock[0].bars]
    assert label.startswith("E-2")
    *_, row = csv.DictReader(cuts.save(tmp_path / "cuts.csv").open())
    assert row["bar"] == "do not cut yet"
    assert row["length_in"] == row["length_mm"] == row["finished_in"] == ""
    assert "settle it first" in row["notes"]
    [stock] = procurement_report(assembly("robot", a=board), team=team).lines
    assert stock.missing is None
    assert "for 0 pieces, and 1 more whose size is only an estimate, so do not order" in stock.why


def test_an_estimate_never_shares_a_line_with_a_real_part_of_the_same_shape(team, tmp_path):
    real = tube(508, name="Side rail", part_id="R-1")
    guess = tube(508, name="Bumper rail (ESTIMATE, DO NOT CUT)", part_id="R-2")
    for robot in (assembly("robot", a=real, b=guess), assembly("robot", a=guess, b=real)):
        rows = list(csv.DictReader(cut_list(robot, team=team).save(tmp_path / "cuts.csv").open()))
        found = [(row["bar"], row["part"][:3], row["quantity"], row["length_in"]) for row in rows]
        assert found == [("1", "R-1", "1", "20.0"), ("do not cut yet", "R-2", "1", "")]


def test_a_bumper_board_says_with_a_field_that_its_size_is_only_planned(team):
    """Before, only two words in its name said so, and another name would have sent it to the saw."""
    kind = {"thickness": inch(0.75), "size": (600, 100), "material": "plywood", "name": "front board"}
    guess, real = BumperBoard(**kind, estimate=True), BumperBoard(**kind)
    assert is_estimate(guess)
    assert not is_estimate(real)
    [plywood] = cut_list(assembly("robot", a=guess, b=real), team=team).stock
    assert sorted(p.estimate for p in plywood.pieces) == [False, True]


def test_the_parts_list_has_the_current_limit_of_every_motor():
    robot = assembly(
        "robot", arm=motor("rev.neo-vortex", current_limit_a=25), spare=motor("rev.neo-vortex"),
        roller=motor("rev.neo-vortex", current_limit_a=60),
    )  # fmt: skip
    bom = build_bom(robot)
    data = bom.to_dict()
    limits = {path.partition("/")[0]: amps for path, amps in data["current_limits_a"].items()}
    assert limits == {"arm": 25, "roller": 60}  # equal motors are one line, and still have their own limits
    assert [path.partition("/")[0] for path in data["current_limit_unknown"]] == ["spare"]
    [line] = [line for line in bom.bought if any("current limit" in n for n in line.notes)]
    assert "current limit to set in the robot code: 25 A, arm" in "; ".join(line.notes)
    assert limit_lines(bom.current_limits, bom.no_limit)[-1].endswith("Ask a mentor before it runs")


def test_a_mirrored_motor_has_its_current_limit_too():
    """The other side of a robot is often the mirror image of the first, with a limit of its own."""
    left, right = (motor("rev.neo-v1-1", current_limit_a=amps) for amps in (25, 30))
    robot = assembly(
        "robot", left=left, right=Mirrored(base=right), spare=Mirrored(base=motor("rev.neo-v1-1"))
    )
    bom = build_bom(robot)
    assert bom.current_limits == (("left", 25), ("right", 30))
    assert bom.no_limit == ("spare",)
    notes = " ".join(note for line in bom.bought for note in line.notes)
    assert "robot code: 25 A, left" in notes
    assert "robot code: 30 A, right" in notes


def test_the_lists_say_which_settings_were_changed(team, tmp_path):
    robot = assembly("robot", a=tube(500))
    bom = build_bom(robot, settings="length=12in")
    for path in (bom.save(tmp_path / "bom.csv"), cut_list(bom, team=team).save(tmp_path / "cuts.csv")):
        assert next(csv.DictReader(path.open()))["built_with"] == "length=12in"
    assert "built_with" not in next(csv.DictReader(build_bom(robot).save(tmp_path / "b.csv").open()))


def test_a_bought_shaft_says_how_long_it_is():
    row = registry.component(OUTPUT_SHAFT).record.options[0]
    shaft = PlanetaryShaft(part_number=row["part_number"])
    [line] = build_bom(assembly("robot", a=shaft)).bought
    assert line.name == f"1/2in Rounded Hex Shaft, {row['length_in']:g} in long"


def test_the_screws_of_a_roller_hub_are_in_the_hardware_list():
    robot = assembly("robot", a=RollerHub(), b=RollerHub(), c=DrumHub())
    short, kit = sorted(hardware_list(robot, robots=2).lines, key=lambda line: line.length_mm)
    assert (kit.thread, kit.quantity, kit.length_mm) == ("10-32", 8, pytest.approx(inch(0.375)))
    assert "button head screws, from the kit of the hub" in kit.style
    # Longer than 5/16 in reaches the shaft. The catalog lists none of 5/16 in, and the next is 1/4 in.
    assert (short.quantity, short.length_mm) == (4, pytest.approx(inch(0.25)))
    assert short.length_mm <= DrumHub().longest_screw
    assert "Those in its kit are too long" in short.style


def test_the_short_screws_of_a_winch_drum_are_on_the_buying_list(team):
    report = procurement_report(assembly("robot", a=RollerHub(), c=DrumHub()), team=team, robots=2)
    [screw] = [line for line in report.lines if "button head" in line.name]
    assert (screw.name, screw.needed) == ("10-32 x 1/4 in button head screw", 4)
    assert "Those in the kit of the hub are too long" in screw.why


@pytest.mark.parametrize(("each", "bars"), [(35.25, 1), (35.31, 1), (35.32, 2), (35.37, 2)])
def test_the_reserve_is_what_is_left_after_the_last_saw_cut(team, each, bars):
    """72 in less 1 in of reserve and three cuts of 0.126 in leaves 70.622 in for two pieces."""
    [stock] = cut_list(
        assembly("robot", a=tube(inch(each)), b=tube(inch(each))), team=team, kerf_mm=3.2
    ).stock
    assert len(stock.bars) == bars
    assert all(bar.offcut >= inch(1) - 1e-6 for bar in stock.bars)


def test_the_saw_blade_of_the_team_is_used_when_nobody_names_another(team):
    """Four pieces of 17.5 in from a bar of 72 in, and five cuts: one squares the end, one follows each piece.

    A 3.2 mm blade takes 5 x 0.12598 = 0.630 in, which leaves 72 - 70 - 0.630 = 1.370 in. Without a blade it
    would be 2 in. A blade of 5 mm takes 5 x 0.19685 = 0.984 in and leaves 1.016 in.
    """
    robot = assembly("robot", **{f"t{i}": tube(inch(17.5)) for i in range(4)})
    for blade, left in ((3.2, 1.370), (5.0, 1.016)):
        kerf = team.limits["saw_kerf_mm"].model_copy(update={"value": blade})
        own = team.model_copy(update={"limits": {**team.limits, "saw_kerf_mm": kerf}})
        cuts = cut_list(robot, team=own)
        assert cuts.kerf_mm == blade
        [bar] = cuts.stock[0].bars
        assert (len(bar.pieces), bar.offcut / 25.4) == (4, pytest.approx(left, abs=5e-4))
    unknown = team.model_copy(update={"limits": {}})
    assert cut_list(robot, team=unknown).kerf_mm == 3.2  # assumed, and the list says so
    assert any("kerf 3.2 mm is assumed" in a for a in cut_list(robot, team=unknown).assumptions)


def test_kerf_can_need_another_bar(team):
    half = tube(inch(35.45))  # with the reserve of 1 in, two of them leave 0.1 in for the saw
    [bars] = cut_list(assembly("robot", a=half, b=half), team=team, kerf_mm=3).stock
    assert len(bars.bars) == 2, "three saw cuts take 0.35 in"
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
    assert cuts.stock[0].pieces[0].ends.startswith("end 45 deg miter across the top face, long point on the ")
    measured = cut_list(assembly("r", a=tube(300)), team=team, kerf_mm=2)
    assert not any("kerf" in a for a in measured.assumptions)


def _side_of_long_point(solid, faces, end: str) -> set[str]:
    """The faces that hold the outermost corners of one end of a drawn tube."""
    corners = [(v.X, v.Y, v.Z) for v in solid.vertices()]
    last = min(c[0] for c in corners) if end == "start" else max(c[0] for c in corners)
    tips = [c for c in corners if abs(c[0] - last) < 1e-6]
    return {
        name for name, frame in faces.items()
        if all(abs(math.dist(t, frame.origin) ** 2 - _in_plane(t, frame) ** 2) < 1e-4 for t in tips)
    }  # fmt: skip


def _in_plane(point, frame) -> float:
    x, y, _ = frame.inverse().point(point)
    return math.hypot(x, y)


@pytest.mark.parametrize("mirrored", [False, True])
@pytest.mark.parametrize("face", ["top", "left"])
@pytest.mark.parametrize(("start", "end"), [(45, 45), (45, -45), (-30, 30), (-45, -45), (0, 30), (45, 30)])
def test_the_long_point_of_a_miter_is_where_the_solid_has_it(team, face, start, end, mirrored):
    rail = tube(inch(20), start_cut=EndCut("start", start, face), end_cut=EndCut("end", end, face))
    part = Mirrored(base=rail) if mirrored else rail
    text = cut_list(assembly("robot", a=part), team=team, kerf_mm=3).stock[0].pieces[0].ends
    for name, angle in (("start", start), ("end", end)):
        said = re.search(
            rf"{name} {abs(angle)} deg miter across the {face} face, long point on the (\w+)", text
        )
        assert bool(said) == bool(angle)
        if said:
            assert {said[1]} == _side_of_long_point(part.shape(), rail.faces(), name)


def test_two_miters_the_same_length_and_angle_are_told_apart(team):
    # A 2 in tall tube with 45 deg ends loses 2 in at each miter. A brace is 20 in along the bottom and
    # 20 - 2 - 2 = 16 in along the top. With parallel cuts both are 20 - 2 = 18 in.
    brace = tube(inch(20), start_cut=EndCut("start", 45, "left"), end_cut=EndCut("end", 45, "left"))
    link = tube(inch(20), start_cut=EndCut("start", 45, "left"), end_cut=EndCut("end", -45, "left"))

    def ends(part: Part) -> str:
        return cut_list(assembly("robot", a=part), team=team, kerf_mm=3).stock[0].pieces[0].ends

    assert "both long points are on the bottom" in ends(brace)
    assert "parallel" in ends(link)
    assert "bottom 18.000 in, top 18.000 in" in ends(link)
    corners = [(v.X, v.Z) for v in link.shape().vertices()]
    low = min(z for _, z in corners)
    along_the_bottom = [x for x, z in corners if abs(z - low) < 1e-6]
    assert max(along_the_bottom) - min(along_the_bottom) == pytest.approx(inch(18))


def test_a_mirrored_tube_that_cannot_be_worked_out_says_so(team):
    @dataclass(eq=False, kw_only=True)
    class Odd(RectTube):
        def other_hand(self):
            return {}  # forgets to turn the miters over

    odd = Odd(length=300, end_cut=EndCut("end", 45, "top"))
    text = cut_list(assembly("r", a=Mirrored(base=odd)), team=team, kerf_mm=3).stock[0].pieces[0].ends
    assert "not known" in text
    assert "other_hand" in text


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
    assert rows["Button head screw"]["variant"] == "10-32 x 1 in"
    assert rows["Motor"]["unit_mass_kg"] == "unknown"
    assert rows["Motor"]["pack_price_low"] == "70.0"
    data = json.loads(bom.save(tmp_path / "bom.json").read_text())
    assert data["mass"]["complete"] is False
    assert data["cost_to_buy_everything"]["price_unknown"] == ["Button head screw"]
    assert data["order_number_unknown"] == ["Button head screw"]
    for name in ("bom.csv", "bom.json"):
        first = (tmp_path / name).read_bytes()
        assert build_bom(robot).save(tmp_path / name).read_bytes() == first
