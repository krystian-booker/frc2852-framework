"""The order in which a design goes together, and the sheets that show it."""

from __future__ import annotations

from itertools import pairwise
from pathlib import Path
from typing import Any

import numpy as np
import pytest
from test_fab_packages import words

from frccad.checks.context import Context
from frccad.core.assembly import Assembly
from frccad.core.frames import Frame
from frccad.design import load_design
from frccad.fab.assembly_sheets import ASSEMBLY, _shifts, assembly_sheets
from frccad.fab.fits import find_uses
from frccad.fab.order import Move, Order, build_orders
from frccad.fab.pictures import NEW, Item, draw, fit
from frccad.fab.sheets import Sheet
from frccad.generators.fastening import fasten
from frccad.parts.stock import Plate, RectTube
from frccad.units import inch


@pytest.fixture(scope="module")
def roller() -> Context:
    return Context(load_design("demo_roller").assembly)


@pytest.fixture(scope="module")
def structure() -> Context:
    return Context(load_design("demo_structure").assembly)


def before(order: Order, first: str, later: str) -> bool:
    names = [m.name for m in order.moves]
    return names.index(first) < names.index(later)


def test_a_sleeve_goes_into_its_tube_before_the_tube_is_closed(structure: Context) -> None:
    [order] = build_orders(structure)
    assert not order.together
    for i in (1, 2, 3):
        assert before(order, "middle_cross", f"plate_top_sleeve_{i}")
        assert before(order, f"plate_top_sleeve_{i}", "left_rail")
    [sleeve] = [m for m in order.moves if m.name == "plate_top_sleeve_1"]
    assert sleeve.shut_in_by == "plate_top_sleeve_2"
    [last] = [m for m in order.moves if m.name == "plate_top_sleeve_3"]
    assert last.shut_in_by == "left_rail"
    gussets = [m for m in order.moves if m.name.startswith("front_cross_")]
    assert all(before(order, "front_cross", m.name) and m.fasteners for m in gussets)


def test_every_part_and_every_fastener_goes_on_exactly_once(roller: Context) -> None:
    orders = build_orders(roller)
    blocks = {o.path for o in orders}
    parts = [p.path for o in orders for m in o.moves if m.name not in blocks for p in m.parts]
    parts += [p.path for o in orders for f in o.fasteners for p in [f.placed]]
    own = [path for o in orders for f in o.fasteners for path in f.own]
    everything = {p.path for p in roller.parts}
    bought = {p.path for o in orders for m in o.moves if m.name not in blocks for p in m.parts}
    assert everything == {*parts, *own, *bought}
    assert len(parts) == len(set(parts))


def test_a_screw_is_tightened_before_the_part_that_covers_it(roller: Context) -> None:
    whole = build_orders(roller)[-1]
    [held] = [m for m in whole.moves if m.name == "roller"]
    assert "drive_outer_plate" in held.covered_by
    assert before(whole, "roller", "drive_outer_plate")
    assert before(whole, "drive_belt", "drive_driver")  # a belt goes on with one of its pulleys


def test_the_plugs_of_a_tube_go_in_on_the_bench_each_from_its_own_end(roller: Context) -> None:
    whole = build_orders(roller)[-1]
    [tube] = [m for m in whole.moves if m.first]
    assert tube.name == "rear_brace"
    middle = np.array(tube.parts[0].frame.origin)[1]
    assert len(tube.first) == 2
    ways = {np.sign(cap.way[1]) for cap in tube.first if cap.way}
    assert ways == {-1.0, 1.0}, middle
    assert not any(m.name == cap.name for m in whole.moves for cap in tube.first)


def test_a_part_goes_on_where_something_touches_it(roller: Context) -> None:
    """The brace was put on in step 1 between two plates of which only one was there."""
    whole = build_orders(roller)[-1]
    there = {whole.moves[0].name}
    alone = []
    for m in whole.moves[1:]:
        if not whole.touching[m.name] & there:
            alone.append(m.name)
        there.add(m.name)
    # The gearbox hangs on the plate of the roller, which comes next. A belt is loose round its pulley.
    assert alone == ["drive_gearbox", "drive_belt"]


def test_a_long_row_of_pieces_is_not_drawn_far_from_its_place() -> None:
    def cube(at: float) -> list[np.ndarray]:
        return [np.array([[(at, 0.0, 0.0), (at + 10, 10, 0), (at + 10, 0, 10)]])]

    moves = [Move(f"p{i}", (), "", (1.0, 0.0, 0.0), (), (), "", ()) for i in range(20)]
    shifts = [float(s[0]) for s in _shifts(moves, [cube(-10.0 * i) for i in range(20)], 200.0)]
    assert shifts == sorted(shifts)
    assert 95 < max(shifts) < 105  # half of the row's 200 mm


def test_no_label_covers_another_one(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    said: list[tuple[int, bool, float, str]] = []
    text = Sheet.text

    def listen(self: Sheet, x: float, y: float, words: str, **how: Any) -> None:
        if how.get("halo") and how.get("bold"):
            said.append((self.page, how.get("align") == "left", y, words))
        text(self, x, y, words, **how)

    monkeypatch.setattr(Sheet, "text", listen)
    many = Assembly("sixty")
    for i in range(60):
        plate = Plate(thickness=5, size=(40, 40), material="6061-T6", name=f"plate with a long name {i}")
        many.add(plate, f"p{i}", at=Frame.at(x=50 * (i % 10), y=50 * (i // 10)))
    assembly_sheets(Context(many), tmp_path)
    first = [x for x in said if x[0] == 1]
    assert len(first) > 10
    for left in (True, False):
        levels = sorted(y for _, side, y, _ in first if side is left)
        assert all(b - a > 2.6 for a, b in pairwise(levels))  # mm: the height of the letters


def test_parts_that_hold_each_other_get_no_invented_order(tmp_path: Path) -> None:
    def link(name: str) -> Plate:
        window = ((-75.0, -75.0), (75.0, -75.0), (75.0, 75.0), (-75.0, 75.0))
        return Plate(thickness=inch(0.25), size=(200, 200), cutouts=(window,), material="6061-T6", name=name)

    chain = Assembly("two links")
    chain.add(link("first"), "first", at=Frame.identity())
    chain.add(link("second"), "second", at=Frame.at(x=100).turned(90, "+X"))
    [order] = build_orders(Context(chain))
    assert not order.moves
    assert [m.name for m in order.together] == ["first", "second"]
    assembly_sheets(Context(chain), tmp_path)
    assert "The software found no order for these, so ask a mentor: first, second." in words(
        tmp_path / ASSEMBLY
    )


def test_the_sheets_show_numbers_hardware_order_and_reasons(structure: Context, tmp_path: Path) -> None:
    path = assembly_sheets(structure, tmp_path)
    assert path == tmp_path / ASSEMBLY
    text = words(tmp_path / ASSEMBLY)
    assert "Put 3 x #10 spacer inside DMA-003, in line with the holes." in text
    assert "Check that 3 x #10 spacer are in before step 3: DMA-001 will shut them in." in text
    screws = "3 x 10-32 x 3 in socket head screw through washer, DMA-004, DMA-003, #10 spacer, DMA-003, 10-32"
    assert screws in text
    assert "10-32 nylon insert locknut" in text
    assert "DMA-004 Mounting plate 1" in text  # the list of what to collect


def test_the_sheets_put_the_notes_with_the_thing_they_are_about(roller: Context, tmp_path: Path) -> None:
    assembly_sheets(roller, tmp_path)
    text = words(tmp_path / ASSEMBLY)
    about = text.index("About the MAXPlanetary 3:1")
    assert about < text.index("Fit the output shaft and its screw before stacking anything")
    assert "Tighten these before step 3: 130T GT2 3M belt, 60T GT2 3M pulley and drive outer plate" in text
    assert (
        "Slide onto 0.5 in hex shaft from the right, in this order: 1/2 in hex bore flanged bearing" in text
    )


def test_the_same_design_gives_the_same_sheets(structure: Context, tmp_path: Path) -> None:
    first = assembly_sheets(structure, tmp_path / "a")
    again = assembly_sheets(Context(load_design("demo_structure").assembly), tmp_path / "b")
    assert first
    assert again
    assert first.read_bytes() == again.read_bytes()


def test_one_part_alone_needs_no_sheet(tmp_path: Path) -> None:
    (tmp_path / ASSEMBLY).write_text("old")
    alone = Assembly("alone")
    alone.add(Plate(thickness=inch(0.25), size=(100, 50), material="6061-T6"), "plate", at=Frame.identity())
    assert assembly_sheets(Context(alone), tmp_path) is None
    assert not (tmp_path / ASSEMBLY).exists()


def test_a_picture_shows_the_nearest_part_and_can_look_through_it() -> None:
    def square(z: float, half: float) -> Item:
        a, b, c, d = (-half, -half, z), (half, -half, z), (half, half, z), (-half, half, z)
        return Item(np.array([[a, b, c], [a, c, d]], dtype=float), NEW)

    low, high = square(0, 10), square(5, 20)
    view = fit([low.corners, high.corners], (0, 0, 1), (100, 100))
    assert draw([low, high], view).spot(0) is None
    assert draw([low, high], view).spot(1) == pytest.approx((50, 50), abs=2)
    assert draw([low, high], view, through=[0]).spot(0) == pytest.approx((50, 50), abs=2)


# What a part is for -----------------------------------------------------------------------------------


def bolted() -> Assembly:
    robot = Assembly("bolted")
    rail = robot.add(RectTube(length=inch(20), name="Rail", part_id="F-1"), "rail", at=Frame.identity())
    plate = Plate(
        thickness=inch(0.25), size=(inch(6), inch(3)), material="6061-T6", part_id="F-2", name="Top"
    )
    top = robot.add(plate, "plate")
    robot.mount(top["bottom"], rail["top"].shifted(x=inch(10)))
    fasten(robot, top["top"], [rail], points=[(-inch(2), 0), (inch(2), 0)], crush="sleeve")
    return robot


def test_a_hole_says_what_goes_in_it_and_which_part_that_holds() -> None:
    uses = {number: use for (number, _), use in find_uses(Context(bolted())).items()}
    rail, plate = uses["F-1"], uses["F-2"]
    assert rail.places == ("rail",)
    assert all("socket head screw, holds F-2 Top" in h.words for h in rail.holes)
    assert all("socket head screw, holds F-1 Rail" in h.words for h in plate.holes)
    assert plate.holes[0].within == pytest.approx(0.15, abs=0.02)


def test_a_plate_is_drilled_first_and_the_tube_through_it() -> None:
    uses = {number: use for (number, _), use in find_uses(Context(bolted())).items()}
    [rail], [plate] = uses["F-1"].plan, uses["F-2"].plan
    assert (rail.how, rail.other, rail.groups) == ("through", "F-2 Top", ((0, 1),))
    assert (plate.how, plate.other) == ("first", "F-1 Rail")


def test_a_bought_plug_has_threads_so_it_is_tried_and_not_drilled_through(roller: Context) -> None:
    uses = {number: use for (number, _), use in find_uses(roller).items()}
    [plug] = uses["DMB-001"].plan
    assert plug.how == "try"
    assert "REV-21-3613" in plug.other
    assert [t.how for t in uses["DMB-002"].plan] == ["first", "try", "try"]
