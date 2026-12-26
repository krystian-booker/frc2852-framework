"""The order in which a design goes together, and the sheets that show it."""

from __future__ import annotations

from itertools import pairwise
from pathlib import Path
from typing import Any

import numpy as np
import pytest
from test_fab_packages import words

from frccad.checks.context import Context
from frccad.core.assembly import Assembly, Joint
from frccad.core.frames import Frame
from frccad.core.part import Mirrored
from frccad.design import load_design
from frccad.fab.assembly_sheets import ASSEMBLY, _shifts, assembly_sheets
from frccad.fab.assembly_words import Book, Chapter
from frccad.fab.fits import find_uses
from frccad.fab.order import Move, Order, build_orders
from frccad.fab.pictures import NEW, Item, draw, fit
from frccad.fab.sheets import Sheet
from frccad.generators import rollers
from frccad.generators.fastening import fasten
from frccad.generators.structure import gusset_joint
from frccad.parts.rollers import RollerHub, RollerTube, SiliconeSleeve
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

    moves = [Move(f"p{i}", (), "", (1.0, 0.0, 0.0)) for i in range(20)]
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
    assert "Not fastened to the rest: DMA-003, 3 x #10 spacer and DMA-001. Hold or support them." in text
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


def test_the_screws_of_the_hubs_go_in_before_the_sleeve_that_covers_them(tmp_path: Path) -> None:
    """A student who puts the sleeve on first has to pull it off again, or cuts it."""
    unit = rollers.roller(gap=300, carries=[rollers.Drum(length=200, sleeve=True)])
    [(order, alike)] = (book := Book(Context(unit))).orders
    names = [m.name for m in order.moves]
    assert names.index("drum1_sleeve") > max(names.index(f"drum1_{n}") for n in ("hub1", "tube", "hub2"))
    said = [line for step in Chapter(book, order, alike).steps for line in step.lines]
    [screws] = [i for i, line in enumerate(said) if line.startswith("In each Live axle roller hub")]
    [sleeve] = [i for i, line in enumerate(said) if "silicone sleeve" in line]
    assert screws < sleeve
    assembly_sheets(Context(unit), tmp_path)  # two hubs, and two screws in each
    assert "10-32 x 3/8 in button head screws from the kit of the hub 4" in words(tmp_path / ASSEMBLY)


@pytest.mark.parametrize("how", ["at", "mirrored"])
def test_a_sleeve_is_found_by_where_it_lies(how: str) -> None:
    """One that was placed with ``at=`` went on before the hub screws, because nothing named its tube."""
    unit, long = Assembly("by hand"), inch(12)
    body = RollerTube(stock_id="ttb.polycarbonate-tube", length=long, part_id="H-1")
    tube = unit.add(body, "tube", at=Frame.at(z=100))
    sleeve = SiliconeSleeve(over=body.outside_diameter, length=long)
    if how == "at":
        unit.add(sleeve, "grip", at=Frame.at(z=100))
    else:
        grip = unit.add(Mirrored(base=sleeve), "grip")
        unit.on_shaft(grip["bore"], tube["axis"], contact="press")
    for name, more in (("hub_start", {}), ("hub_end", {"at": long, "flip": True})):
        hub = unit.add(RollerHub(), name)
        unit.on_shaft(hub["plug"], tube["bore"], **more)
    [(order, alike)] = Book(Context(unit)).orders
    said = [line for step in Chapter(Book(Context(unit)), order, alike).steps for line in step.lines]
    [screws] = [i for i, line in enumerate(said) if line.startswith("In each")]
    [grip_line] = [i for i, line in enumerate(said) if "silicone sleeve" in line]
    assert screws < grip_line, said


def test_a_part_with_more_pieces_than_the_frame_does_not_hide_what_is_loose() -> None:
    """The list was about the group with the most pieces, so it went away when a tray lay on the frame."""
    said = []
    for tray in (False, True):
        robot = Assembly("frame")
        rail = RectTube(length=inch(20), name="Rail", part_id="T-001")
        right = robot.add(rail, "right_rail", at=Frame.at(0, -inch(7.5), inch(3)))
        left = robot.add(rail, "left_rail", at=Frame.at(inch(20), inch(7.5), inch(3)).turned(180))
        cross = robot.add(RectTube(length=inch(14), name="Crossmember", part_id="T-002"), "cross")
        gusset_joint(robot, right, cross, at=inch(16))
        gusset_joint(robot, left, cross, at=inch(4), end="end")
        if tray:
            size = (inch(8), inch(16))
            plate = Plate(thickness=inch(0.25), size=size, material="polycarbonate", part_id="T-004")
            top = robot.add(plate, "tray_plate", at=Frame.at(inch(6), 0, inch(6.01)))
            for i, x in enumerate((-3, 3)):
                tube = RectTube(length=inch(16), name="Tray tube", part_id="T-003")
                under = Frame.at(inch(6 + x), -inch(8), inch(5.01)).turned(90)
                on = robot.add(tube, f"tray_tube{i}", at=under)
                points = [(inch(x), inch(y)) for y in (-6, 0, 6)]
                fasten(robot, top["top"], [on], points=points, crush="sleeve")
        [(order, alike)] = Book(Context(robot)).orders
        steps = Chapter(Book(Context(robot)), order, alike).steps
        said.append([line for s in steps for line in s.lines if "T-002" in line and "Not fastened" in line])
    assert said[0]
    assert said[0] == said[1]


def test_the_rivet_nuts_that_a_robot_needs_in_the_rail_of_its_drivetrain_are_set(tmp_path: Path) -> None:
    """The pages of the drivetrain do not know of them, so the pages of the robot have to say it."""
    robot, base = Assembly("robot"), Assembly("base")
    rails = [
        base.add(RectTube(length=inch(10), part_id=f"B-{i}"), f"rail{i}", at=Frame.at(y=i * inch(2)))
        for i in range(2)
    ]
    lid = base.add(Plate(thickness=inch(0.25), size=(inch(2), inch(4)), part_id="B-3"), "lid")
    base.mount(lid["bottom"], rails[0]["top"].shifted(x=inch(2), y=inch(1)), gap=0.7)
    fasten(base, lid["top"], rails, points=[(0, -inch(1)), (0, inch(1))], into="rivet_nut", near_wall=True)
    base.expose("rail", rails[0]["top"].shifted(x=inch(7)))
    on = robot.add(base, "base", at=Frame.at())
    top = robot.add(Plate(thickness=inch(0.25), size=(inch(3), inch(1)), part_id="R-1"), "top")
    robot.mount(top["bottom"], on["rail"], gap=0.7)
    points = [(-inch(1), 0), (inch(1), 0)]
    fasten(robot, top["top"], [on["rail"]], points=points, into="rivet_nut", near_wall=True)
    book = Book(Context(robot))
    chapters = [Chapter(book, order, alike) for order, alike in book.orders]
    own, whole = [[line for step in c.steps for line in step.lines] for c in chapters]
    assert own[0] == "First set 10-32 aluminum rivet nut 94020A335 in B-0."
    assert whole[0] == "First set 2 x 10-32 aluminum rivet nut 94020A335 in B-0."
    assembly_sheets(Context(robot), tmp_path)
    text = words(tmp_path / ASSEMBLY)
    assert [text.count(f"10-32 aluminum rivet nut 94020A335 {n}") for n in (2, 4)] == [2, 0]


@pytest.mark.slow
def test_a_frame_whose_corners_reach_round_the_ends_of_its_rails_has_an_order() -> None:
    """The sleeves in a rail cannot leave it while the corners are on, so they go in on the bench."""
    orders = build_orders(Context(load_design("demo_drivetrain").assembly))
    assert not any(order.together for order in orders)
    [front] = [m for order in orders for m in order.moves if m.name.endswith("front_rail")]
    assert len(front.first) == 8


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


def test_the_sheets_are_written_again_when_threadlocker_is_added_or_taken_away(
    tmp_path: Path, saved_long_ago: None
) -> None:
    """It is not in the key of a screw, because the screw stays the same."""

    def sheets(threadlocker: bool) -> str:
        a = Assembly("two")
        rail = a.add(RectTube(length=200, part_id="T-1"), "rail", at=Frame.identity())
        plate = a.add(Plate(thickness=6, size=(80, 25), part_id="P-1"), "plate")
        a.mount(plate["bottom"], rail["top"].shifted(x=100))
        fasten(a, plate["top"], [rail], points=[(-25, 0), (25, 0)], crush="sleeve", threadlocker=threadlocker)
        path = assembly_sheets(Context(a), tmp_path)
        assert path
        return words(path)

    for threadlocker in (False, True, False):
        assert ("with threadlocker" in sheets(threadlocker)) is threadlocker


def test_the_sheets_are_written_again_when_only_a_number_a_name_or_a_joint_changed(
    tmp_path: Path, saved_long_ago: None
) -> None:
    """The parts and their places stay the same, but the sheets show these words."""

    def write(number: str = "S-2", block: str = "bracket", joint: Joint | None = None) -> float:
        inner = Assembly(block)
        base = inner.add(Plate(thickness=6, size=(80, 60), part_id="S-1"), "base", at=Frame.identity())
        top = inner.add(Plate(thickness=6, size=(40, 30), part_id=number), "top")
        inner.mount(top["bottom"], base["top"], joint=joint)
        whole = Assembly("whole")
        whole.add(inner, "inner", at=Frame.identity())
        path = assembly_sheets(Context(whole), tmp_path)
        assert path
        return path.stat().st_mtime_ns

    first = write()
    assert write() == first
    assert write(number="S-3") > first
    first = write()
    assert write(block="shelf") > first
    first = write()
    assert write(joint=Joint("slide", "prismatic", 0, 50)) > first
