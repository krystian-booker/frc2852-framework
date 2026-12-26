"""What holds each part: a loose part is named, and everything that really holds counts."""

from __future__ import annotations

import pytest

from frccad.checks import held  # noqa: F401 - registers the check
from frccad.checks.context import Context
from frccad.checks.findings import Finding, Severity, run_checks
from frccad.core.assembly import Assembly, Joint, Node
from frccad.core.frames import Frame
from frccad.generators.bumpers import BumperFoam
from frccad.generators.fastening import fasten, rivet
from frccad.generators.rollers import hang, roller
from frccad.generators.structure import brace
from frccad.parts.battery import Battery, BatteryBox, BatteryStrap
from frccad.parts.bearings import half_hex_bearing
from frccad.parts.belts import belt_around
from frccad.parts.electrical import Radio, device
from frccad.parts.fasteners import Screw
from frccad.parts.motors import motor
from frccad.parts.planetary import MaxPlanetary
from frccad.parts.pulleys import Pulley
from frccad.parts.stock import HexShaft, Plate, RectTube
from frccad.parts.swerve import mk4i
from frccad.parts.wheels import Wheel
from frccad.units import inch

HEX = "1/2 in hex"
E, U, I = Severity.ERROR, Severity.UNRESOLVED, Severity.INFO  # noqa: E741


def found(a: Assembly, *severities: Severity) -> list[Finding]:
    r = run_checks(Context(a), only=["fastening.held"])
    crashed = [f for f in r.findings(U) if "the check itself failed" in f.message]
    assert not crashed, crashed[0].data
    return r.findings(*severities)


def two(*, material: str = "6061-T6") -> tuple[Assembly, Node, Node]:
    """A plate that was put on a tube, and not fastened."""
    a = Assembly("t")
    tube = a.add(RectTube(length=300), "tube", at=Frame.identity())
    plate = a.add(Plate(thickness=inch(0.25), size=(80, 40), material=material), "plate")
    a.mount(plate["bottom"], tube["top"].shifted(x=100))
    return a, tube, plate


# Loose parts -------------------------------------------------------------------------------------------


def test_a_plate_that_lies_on_a_tube() -> None:
    a, tube, plate = two()
    (f,) = found(a)
    assert f.severity is E
    assert "nothing holds plate to tube" in f.message
    assert f.parts == ("plate",)
    fasten(a, plate["top"], [tube], points=[(-20, 0), (20, 0)], crush="sleeve")
    assert found(a) == []


def test_the_loose_part_is_named_and_not_what_it_lies_on() -> None:
    """The plate was put on the tube, although more parts hang on the plate than on the tube."""
    a, _, plate = two()
    for i in range(3):
        top = a.add(Plate(thickness=3, size=(20, 20)), f"tab{i}")
        a.mount(top["bottom"], plate["top"].shifted(x=30 * (i - 1)))
        rivet(a, top["top"], [plate])
    (f,) = found(a)
    assert "nothing holds plate, with the 3 parts that are fastened to it, to tube" in f.message
    assert set(f.parts) == {"plate", "tab0", "tab1", "tab2"}


def test_each_loose_part_of_a_pile_is_named_with_what_it_lies_on() -> None:
    a, _, plate = two()
    lid = a.add(Plate(thickness=5, size=(80, 40)), "lid")
    a.mount(lid["bottom"], plate["top"])
    assert [f.message.partition(":")[0] for f in found(a, E)] == [
        "nothing holds plate to tube", "nothing holds lid to plate",
    ]  # fmt: skip


def test_a_part_that_is_only_placed_by_numbers() -> None:
    a, tube, plate = two()
    rivet(a, plate["top"], [tube], points=[(-20, 0), (20, 0)])
    a.add(Plate(thickness=5, size=(80, 40)), "stray", at=Frame.at(100, 0, inch(1) + inch(0.25)))
    (f,) = found(a, E)
    assert "nothing holds stray to any other part" in f.message


def test_a_screw_that_only_passes_through_a_big_hole_holds_nothing_there() -> None:
    a = Assembly("t")
    low = a.add(Plate(thickness=6, size=(80, 60)), "low", at=Frame.identity())
    ring = Plate(thickness=6, size=(80, 60))
    ring.drill("top", 0, 0, 12)
    middle = a.add(ring, "ring")
    a.mount(middle["bottom"], low["top"])
    top = a.add(Plate(thickness=6, size=(80, 60)), "top")
    a.mount(top["bottom"], middle["top"])
    fasten(a, top["top"], [middle, low])
    assert [f.message.partition(":")[0] for f in found(a)] == ["nothing holds ring to low"]
    ring.holes = [h for h in ring.holes if h.hole.diameter < 12]
    ring.drill("top", 0, 0, 5.1)
    assert found(a) == []


# Bought parts ------------------------------------------------------------------------------------------


def geared(*, screws: bool) -> Assembly:
    a = Assembly("t")
    plate = a.add(Plate(thickness=inch(0.25), size=(200, 120)), "plate", at=Frame.identity())
    box = a.add(MaxPlanetary(stages=[3], motor="rev.neo-vortex").assembly(), "box")
    a.mount(box["mount"], plate["bottom"])
    if screws:
        fasten(a, box["mount"], [plate])
    return a


def test_a_gearbox_without_screws_is_named_and_not_its_plate() -> None:
    (f,) = found(geared(screws=False))
    assert f.severity is E
    assert "no screw holds box/base_kit, with the" in f.message
    assert "to plate: its mounting holes are not used" in f.message
    assert "plate" not in f.parts
    assert found(geared(screws=True)) == []


def test_a_gearbox_that_hangs_on_its_shaft() -> None:
    """The shaft runs in a bearing in the plate, so it cannot fall, but it turns instead of its shaft."""
    for screws in (False, True):
        a = geared(screws=screws)
        plate, box = a.nodes["plate"], a.nodes["box"]
        assert isinstance(plate.item, Plate)
        plate.item.drill("top", 0, 0, half_hex_bearing().housing_hole(), reason="bearing")
        shaft = a.add(HexShaft(length=80), "shaft")
        a.on_shaft(shaft["axis"], box["output"])
        seat = a.add(half_hex_bearing(), "bearing")
        a.on_shaft(seat["bore"], shaft["axis"], at=20)
        a.mount(seat["mount"], plate["top"])
        errors = found(a)
        assert [f.severity for f in errors] == ([] if screws else [E])
        assert all("no screw holds box/base_kit to plate" in f.message for f in errors)


def test_a_device_that_nobody_measured_is_not_an_error() -> None:
    """fasten() cannot choose its screws, so the report says what to measure."""
    a = Assembly("t")
    pan = a.add(Plate(thickness=3, size=(300, 200)), "pan", at=Frame.identity())
    hub = a.add(device("rev.servo-hub"), "hub")
    a.mount(hub["mount"], pan["top"])
    (f,) = found(a)
    assert f.severity is U
    assert "screw_seat_height" in f.fix


def test_a_part_without_screw_holes_needs_a_word_from_the_design() -> None:
    def radio(**tags) -> Assembly:
        a = Assembly("t")
        tube = a.add(RectTube(length=300), "mast", at=Frame.identity())
        a.mount(a.add(Radio(), "radio", **tags)["mount"], tube["left"].shifted(x=150))
        return a

    (f,) = found(radio())
    assert f.severity is U
    assert "nothing drawn holds radio to mast" in f.message
    (f,) = found(radio(tags={"retained: two cable ties"}))
    assert f.severity is I
    assert "radio (two cable ties)" in f.message
    (f,) = found(radio(tags={"retained"}))
    assert "radio (the design does not say by what)" in f.message


def test_kits_hold_themselves_together() -> None:
    for unit in (motor("rev.neo-vortex"), mk4i(ratio="L2", motor="rev.neo-vortex")):
        assert isinstance(unit, Assembly)
        assert found(unit) == []
        robot = Assembly("robot")
        robot.add(unit, "unit", at=Frame.identity())
        robot.add(Plate(thickness=5, size=(40, 40)), "stray", at=Frame.at(z=300))
        assert len(found(robot, E)) == 1


# Battery and bumpers -----------------------------------------------------------------------------------


def tray(*, strap: bool, side: float = 7.0) -> Assembly:
    a = Assembly("t")
    pan = a.add(Plate(thickness=6, size=(300, 200)), "pan", at=Frame.identity())
    box = BatteryBox()
    base = a.add(box, "tray")
    a.mount(base["mount"], pan["top"])
    fasten(a, base["mount"], [pan], head="button", head_on=base)
    cell = a.add(Battery(), "battery")
    a.mount(cell["mount"], base["seat"])
    if strap:
        belt = BatteryStrap(battery=box.battery, below=box.floor - 0.5 if side else 2.0, side=side)
        a.add(belt, "strap", at=a.locate(cell))
    return a


def test_a_strap_holds_the_battery_to_the_tray_it_goes_round() -> None:
    assert found(tray(strap=True)) == []
    (f,) = found(tray(strap=False))
    assert f.severity is U
    assert "nothing drawn holds battery to tray" in f.message
    (f,) = found(tray(strap=True, side=0.0))  # round the battery only, and not under the tray's floor
    assert "battery" in f.message
    assert "tray" not in f.parts


def test_foam_on_its_board_needs_glue() -> None:
    a = Assembly("t")
    board = a.add(Plate(thickness=19, size=(400, 127), material="plywood"), "board", at=Frame.identity())
    a.mount(a.add(BumperFoam(length=400), "foam", tags={"retained: glued"})["back"], board["top"])
    assert [f.severity for f in found(a)] == [I]
    a.nodes["foam"].tags = frozenset()
    (f,) = found(a)
    assert f.severity is U
    assert "nothing drawn holds foam to board" in f.message


# Shafts, belts and joints ------------------------------------------------------------------------------


def hung(*, braced: bool = True) -> Assembly:
    """A roller between two plates, with a brace."""
    a, thick = Assembly("t"), inch(0.25)
    lie = Frame.looking((0, 0, 0), "+Y", "+X")
    right = a.add(Plate(thickness=thick, size=(200, 120)), "right", at=lie.shifted(z=-thick))
    left = a.add(Plate(thickness=thick, size=(200, 120)), "left", at=lie.shifted(z=200))
    wheel = Wheel(component_id="rev.compliant-wheels", part_number="REV-21-2029-PK4")
    unit = a.add(roller(gap=200, carries=[wheel, wheel]), "roller")
    hang(a, unit, right["top"], left["bottom"])
    if braced:
        brace(a, right["top"].shifted(x=-60), left["bottom"])
    return a


def test_a_roller_is_held_by_its_bearings() -> None:
    assert found(hung()) == []


def test_a_brace_without_screws() -> None:
    a = hung()
    gone = {n for n, node in a.nodes.items() if "mount" in n and isinstance(node.item, Screw)}
    assert len(gone) == 6
    a.nodes = {n: node for n, node in a.nodes.items() if n not in gone}
    a.joins = [j for j in a.joins if not gone & {j.moving.node.name, j.fixed.node.name}]
    (f,) = found(a, E)
    assert "nothing holds brace, with the 2 parts that are fastened to it, to right" in f.message


def test_a_belt_holds_neither_of_its_pulleys() -> None:
    a = Assembly("t")
    for name, x in (("near", 0), ("far", 200)):
        shaft = a.add(HexShaft(length=100), name, at=Frame.at(x))
        wheel = Pulley(component_id="wcp.htd-5m-pulley", teeth=24, bore=HEX, belt_width=9)
        a.on_shaft(a.add(wheel, f"{name}_pulley")["bore"], shaft["axis"], at=30)
    pulleys = [a.nodes["near_pulley"], a.nodes["far_pulley"]]
    belt_around(a, "wcp.htd-5m-belt-9mm", teeth=100, on=pulleys, any_length=True)
    (f,) = found(a, E)
    assert "nothing holds far, with the 1 part that is fastened to it, to any other part" in f.message


@pytest.mark.parametrize(("bore", "aside", "guided"), [(16, 0, True), (30, 0, False), (18, 1.6, False)])
def test_a_joint_needs_something_that_guides_it(bore, aside, guided) -> None:
    """A plate that slides on a shaft: its hole fits, is far too wide, or guides it on one side."""
    a = Assembly("t")
    shaft = a.add(HexShaft(length=300), "shaft", at=Frame.identity())
    ring = Plate(thickness=6, size=(80, 80))
    ring.drill("top", aside, 0, bore)
    slider = a.add(ring, "slider")
    up = Joint("lift", "prismatic", 0, 200)
    a.mount(slider["bottom"], shaft["axis"].shifted(z=20), joint=up, contact="clear")
    errors = found(a)
    assert [f.severity for f in errors] == ([] if guided else [U])
    assert all("nothing drawn keeps slider on the joint 'lift'" in f.message for f in errors)
