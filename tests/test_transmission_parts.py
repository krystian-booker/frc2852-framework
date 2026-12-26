"""Pulleys, belts, sprockets, chain and gears: right size, on the right line, and wrong spacing is caught."""

from __future__ import annotations

import pytest

from frccad.calc.transmission import (
    LoopError,
    belt_center_distance,
    chain_center_distance,
    gear_center_distance,
    pulley_pitch_diameter,
)
from frccad.catalog.registry import CatalogError, component
from frccad.checks.findings import Severity
from frccad.checks.interference import find_overlaps, intended_contacts
from frccad.checks.suite import validate
from frccad.core.assembly import Assembly, AssemblyError, Joint, Node
from frccad.core.frames import Frame
from frccad.core.geometry import mesh
from frccad.core.interfaces import Shaft
from frccad.core.part import Part
from frccad.export.bom import build_bom
from frccad.parts.bearings import Bearing, half_hex_bearing
from frccad.parts.belts import Belt, belt_around
from frccad.parts.chain import Chain, chain_around
from frccad.parts.collars import Spacer
from frccad.parts.gears import Gear, mesh_gears
from frccad.parts.pulleys import Pulley
from frccad.parts.rollers import RollerTube
from frccad.parts.sprockets import Sprocket
from frccad.parts.stock import HexShaft
from frccad.units import inch
from frccad.values import MissingDataError

HEX = "1/2 in hex"


def width_of(part: Part, axis: int = 0) -> float:
    low, high = part.bounds()
    return high[axis] - low[axis]


def htd(teeth: int, width: float = 15) -> Pulley:
    return Pulley(component_id="wcp.htd-5m-pulley", teeth=teeth, bore=HEX, belt_width=width)


def sprocket(teeth: int, **more) -> Sprocket:
    return Sprocket(component_id="rev.25-sprocket", teeth=teeth, bore=HEX, **more)


def on_shafts(*items: tuple[Part, float, float]) -> tuple[Assembly, list[Node]]:
    """Each part on its own fixed shaft at (x, y)."""
    a, nodes = Assembly("drive"), []
    for i, (part, x, y) in enumerate(items):
        shaft = a.add(HexShaft(length=60), f"shaft{i}", at=Frame.at(x, y, 0))
        node = a.add(part, f"wheel{i}")
        a.on_shaft(node["bore"], shaft["axis"], at=20)
        nodes.append(node)
    return a, nodes


# Wheels ---------------------------------------------------------------------------------------------------


def test_part_number_and_description_give_the_same_pulley():
    by_size = Pulley(component_id="rev.rt25-pulley", teeth=12, bore=HEX)
    assert by_size.part_number == "REV-21-2201"
    assert by_size.key == Pulley(component_id="rev.rt25-pulley", part_number="REV-21-2201").key


def test_an_ambiguous_pulley_lists_the_choices():
    with pytest.raises(CatalogError, match=r"REV-21-2205.*REV-21-2206"):
        Pulley(component_id="rev.rt25-pulley", teeth=16, bore=HEX)
    with pytest.raises(CatalogError, match="give belt_width in mm"):
        Pulley(component_id="wcp.htd-5m-pulley", teeth=24, bore=HEX)
    with pytest.raises(CatalogError, match="has no row"):
        htd(25)


@pytest.mark.parametrize(
    ("make", "says"),
    [
        (lambda: Sprocket(component_id="andymark.sprocket", teeth=14, bore=HEX), r"chain='#25'.*chain='#35'"),
        (
            lambda: Pulley(component_id="rev.rt25-pulley", teeth=16, bore=HEX),
            r"belt_width=12.7.*belt_width=25.4",
        ),
        (
            lambda: Pulley(component_id="ttb.htd-5m-pulley", teeth=18, bore=HEX),
            r"belt_width=9.*belt_width=15",
        ),
        (lambda: Gear(component_id="wcp.20dp-gear-half-hex", teeth=40, bore=HEX), "Add material.*steel 4140"),
        (lambda: Spacer(component_id="rev.half-hex-spacer"), "Add width: .*width=6.35"),
        (
            lambda: Sprocket(component_id="rev.25-sprocket", teeth=16, bore="1/2 hex"),
            "write it like '1/2 in hex'",
        ),
    ],
)
def test_the_error_names_the_field_to_add(make, says):
    with pytest.raises((CatalogError, MissingDataError), match=says):
        make()


def test_pulleys_without_their_own_number_stay_apart_in_the_buying_list():
    """The Thrifty Bot's page gives one number, TTB-0435, for a list of eleven different pulleys."""
    a = Assembly("intake")
    sizes = ((11, "15T SplineXS", 15), (18, HEX, 9), (18, HEX, 15), (36, HEX, 15))
    for i, (teeth, bore, wide) in enumerate(sizes):
        p = Pulley(component_id="ttb.htd-5m-pulley", teeth=teeth, bore=bore, belt_width=wide)
        a.add(p, f"p{i}", at=Frame.at(200 * i, 0, 0))
    for i, teeth in enumerate((60, 70)):
        a.add(Belt(component_id="ttb.htd-5m-belt-9mm", teeth=teeth), f"b{i}", at=Frame.at(0, 200 * i, 0))
    lines = [
        line
        for line in build_bom(a).bought
        if line.component_id in ("ttb.htd-5m-pulley", "ttb.htd-5m-belt-9mm")
    ]
    assert len(lines) == 6
    assert {line.order_number for line in lines} == {None}
    assert len({line.variant for line in lines}) == 6


def test_what_is_sold_in_one_version_keeps_its_number():
    assert Bearing(component_id="andymark.fr8zz-hexhd").order_number == "FR8ZZ-HexHD"
    assert sprocket(24).order_number == "REV-21-2017"


def test_the_name_of_a_gear_without_a_number_says_which_gear_it_is():
    """WCP sells the 12T pinion spaced as 12T and as 14T, and the 40T gear in three materials."""
    names = {
        Gear(component_id="wcp.motor-pinion", teeth=12, bore="8 mm keyed", spacing_teeth=n).description
        for n in (12, 14)
    }
    assert {n.split(", ")[-1] for n in names} == {"spaced as 12T", "spaced as 14T"}
    steel = Gear(component_id="wcp.20dp-gear-half-hex", teeth=40, bore=HEX, material="steel 4140, pocketed")
    assert "steel 4140, pocketed" in steel.description


def test_rt25_pulley_is_the_size_of_revs_cad():
    """Measured on REV-21-2205.STEP: teeth 31.73, flange 34.27, 18.69 long, 14.29 between flanges."""
    p = Pulley(component_id="rev.rt25-pulley", part_number="REV-21-2205")
    assert p.outside_diameter == pytest.approx(31.73, abs=0.7)
    assert width_of(p) == pytest.approx(34.27, abs=0.1)
    assert width_of(p, 2) == pytest.approx(18.69, abs=0.7)
    assert p.groove == pytest.approx(14.29, abs=0.15)
    assert p.pitch_diameter == pytest.approx(32.34, abs=0.01)


@pytest.mark.parametrize(("teeth", "over_teeth"), [(16, 35.851), (24, 51.951), (32, 68.087)])
def test_sprockets_are_the_size_of_revs_cad(teeth, over_teeth):
    s = sprocket(teeth, part_number="REV-21-2016" if teeth == 16 else None)
    assert width_of(s) == pytest.approx(over_teeth, abs=0.2)
    assert s.length == pytest.approx(9.525)
    assert s.clearance_diameter > s.outside_diameter


def test_a_double_sprocket_has_two_rows():
    """REV-21-2012.STEP has teeth 4.57 mm either side of the middle."""
    s = Sprocket(component_id="rev.25-sprocket", part_number="REV-21-2012")
    rows = [s.interface(n) for n in ("pitch", "pitch2")]
    first, second = (r.frame.origin[2] for r in rows)
    assert second - first == pytest.approx(9.14, abs=0.5)
    spec = rows[0].spec
    assert isinstance(spec, Shaft)
    assert (first + second + spec.length) / 2 == pytest.approx(s.length / 2)


def test_gears_know_the_ratio_count_and_the_spacing_count():
    pinion = Gear(component_id="rev.neo-pinion", part_number="REV-21-4014")
    assert (pinion.teeth, pinion.spacing) == (10, 12)
    assert pinion.pitch_diameter == pytest.approx(inch(0.6))
    assert width_of(pinion) == pytest.approx(17.6, abs=0.3)  # REV-21-4014.STEP measures 17.4 to 17.8
    with pytest.raises(CatalogError, match="spacing_teeth"):
        Gear(component_id="wcp.motor-pinion", teeth=12, bore="8 mm SplineXS (15T)")


def test_a_wheel_with_guessed_sizes_says_which():
    assert all(": " in g for g in htd(24).guesses())
    assert any("flange" in g for g in htd(24).guesses())


# Belts ----------------------------------------------------------------------------------------------------


def belt_drive(extra: float = 0.0) -> tuple[Assembly, Node]:
    c = belt_center_distance(24, 36, 90, 5) + extra
    a, wheels = on_shafts((htd(24), 0, 0), (htd(36), c * 0.6, c * 0.8))
    return a, belt_around(a, "wcp.htd-5m-belt-15mm", teeth=90, on=wheels)


def test_a_belt_follows_its_pulleys_and_only_touches_them():
    a, belt = belt_drive()
    assert isinstance(belt.item, Belt)
    assert belt.item.tightness == pytest.approx(0, abs=1e-5)
    hits = find_overlaps(a.parts(), intended=intended_contacts(a))
    assert {(h.intended, *sorted((h.a, h.b))) for h in hits} == {
        ("mesh", "belt", "wheel0"),
        ("mesh", "belt", "wheel1"),
    }
    assert max(max(a.claim_error(j)) for j in a.joins) < 1e-5
    assert all(j.fit().ok for j in a.joins)


def test_a_pulley_put_on_upside_down_and_a_drive_on_its_side_still_line_up():
    """The groove is in the middle of the pulley, so a flipped one covers the same space on its shaft."""
    c = belt_center_distance(24, 36, 90, 5)
    a = Assembly("on its side")
    p, q = htd(24), htd(36)
    side = Frame.looking((10, 20, 30), "+Y", "+Z")
    s1, s2 = (
        a.add(HexShaft(length=60), "s1", at=side),
        a.add(HexShaft(length=60), "s2", at=side @ Frame.at(0, c)),
    )
    one, two = a.add(p, "one"), a.add(q, "two")
    a.on_shaft(one["bore"], s1["axis"], at=20)
    a.on_shaft(two["bore"], s2["axis"], at=20 + q.length, flip=True)
    belt = belt_around(a, "wcp.htd-5m-belt-15mm", teeth=90, on=[one, two])
    assert isinstance(belt.item, Belt)
    assert belt.item.tightness == pytest.approx(0, abs=1e-5)
    assert max(max(a.claim_error(j)) for j in a.joins) < 1e-5
    box = belt.item.shape().moved(a.locate(belt).to_location()).bounding_box()
    assert box.size.Y == pytest.approx(15, abs=1e-4)  # the shafts point along Y, so this is the belt's width
    assert box.center().Y == pytest.approx(20 + 20 + p.length / 2)
    hits = find_overlaps(a.parts(), intended=intended_contacts(a))
    assert {h.intended for h in hits} == {"mesh"}
    assert len(hits) == 2


def test_the_belt_is_as_long_and_thick_as_a_real_one():
    """Volume / width / length is the thickness: 3.8 mm for HTD 5M in the Gates manual."""
    _, belt = belt_drive()
    part = belt.item
    assert isinstance(part, Belt)
    assert part.shape().volume / part.band_width / part.nominal_length == pytest.approx(3.8, abs=0.25)
    assert width_of(part, 2) == pytest.approx(15)


def test_a_wrong_center_distance_shows_as_tightness():
    _, belt = belt_drive(extra=1.0)
    assert isinstance(belt.item, Belt)
    assert belt.item.tightness == pytest.approx(2.0, abs=0.01)


def test_moving_a_shaft_after_the_belt_was_made_breaks_its_claim():
    a, _ = belt_drive()
    a.nodes["shaft1"].fixed_at = Frame.at(140, 0, 0)
    assert max(max(a.claim_error(j)) for j in a.joins if not j.places) > 1


def test_a_length_nobody_sells_is_refused_with_the_nearest_ones():
    a, wheels = on_shafts((htd(24), 0, 0), (htd(36), 150, 0))
    with pytest.raises(CatalogError, match="nearest are"):
        belt_around(a, "wcp.htd-5m-belt-15mm", teeth=91, on=wheels)
    assert not Belt(component_id="wcp.htd-5m-belt-15mm", teeth=91).sold


def test_an_idler_presses_on_the_back_of_the_belt():
    roller = RollerTube(stock_id="ttb.polycarbonate-tube", length=20)
    y = -(roller.outside_diameter / 2 + 14)
    a, (p, q, idler) = on_shafts((htd(24), 0, 0), (htd(24), 150, 0), (roller, 75, y))
    belt = belt_around(a, "wcp.htd-5m-belt-15mm", teeth=90, on=[p, idler["axis"], q], outside=[idler["axis"]])
    assert isinstance(belt.item, Belt)
    assert 0 < belt.item.path.wraps[1] < 90
    hits = {frozenset((h.a, h.b)) for h in find_overlaps(a.parts())}
    assert frozenset(("belt", "wheel2")) not in hits  # touching, and not inside each other
    loop, tube = (n.item.shape().moved(a.locate(n).to_location()) for n in (belt, idler))  # type: ignore[union-attr]
    assert loop.distance_to(tube) < 0.01


def test_a_belt_that_fits_either_side_of_an_idler_takes_the_side_that_suits_its_length():
    """The idler is a little above the middle. Over its top the belt would be 0.8 mm longer than 455 mm."""
    bearing = Bearing(component_id="rev.bearing", part_number="REV-21-1915-PK4")
    a, (p, idler, q) = on_shafts((htd(24, 9), 0, 0), (bearing, 80, 0.4386), (htd(24, 9), 160, 0))
    for on in ([p, idler["seat"], q], [q, idler["seat"], p]):
        belt = belt_around(
            a, "wcp.htd-5m-belt-9mm", teeth=91, on=on, outside=[idler["seat"]], any_length=True,
            name=f"from {on[0].name}",
        )  # fmt: skip
        assert isinstance(belt.item, Belt)
        assert belt.item.tightness == pytest.approx(0, abs=0.05)


def test_a_belt_cannot_drive_a_pulley_from_both_sides():
    """One belt round two motors with the flywheel between them."""
    a, wheels = on_shafts((htd(18), -100, 0), (htd(36), 0, 0), (htd(18), 100, 0))
    with pytest.raises(LoopError, match=r"into wheel 2.*2 is wheel1"):
        belt_around(a, "wcp.htd-5m-belt-15mm", teeth=100, on=wheels, any_length=True)


def test_belts_refuse_what_they_cannot_run_on():
    a, (p, q) = on_shafts((htd(24), 0, 0), (htd(36), 150, 0))
    with pytest.raises(AssemblyError, match="not in on="):
        belt_around(a, "wcp.htd-5m-belt-15mm", teeth=90, on=[p, q], outside=[a.nodes["shaft0"]["axis"]])
    with pytest.raises(AssemblyError, match="belt or chain can run on"):
        belt_around(a, "wcp.htd-5m-belt-15mm", teeth=90, on=[p, q["bore"]])


# Chain ----------------------------------------------------------------------------------------------------


def chain_drive(links: int = 60) -> tuple[Assembly, Node]:
    c = chain_center_distance(16, 24, links, inch(0.25))
    a, wheels = on_shafts((sprocket(16, part_number="REV-21-2016"), 0, 0), (sprocket(24), c, 0))
    return a, chain_around(a, "ansi.25-chain", links=links, on=wheels)


def test_chain_has_its_real_outside_size_and_clears_the_sprocket_hubs():
    a, chain = chain_drive()
    part, standard = chain.item, component("ansi.25-chain")
    assert isinstance(part, Chain)
    assert part.tightness == pytest.approx(0, abs=1e-5)
    assert width_of(part, 2) == pytest.approx(standard.get("overall_width_over_pin"))
    large = sprocket(24).pitch_diameter
    assert width_of(part, 1) == pytest.approx(large + standard.get("plate_height"), abs=0.01)
    assert find_overlaps(a.parts()) == []  # the teeth go between the plates


def test_chain_weighs_what_the_maker_says():
    """0.09 lb/ft, and 60 links are 1.25 ft."""
    _, chain = chain_drive()
    assert isinstance(chain.item, Chain)
    assert chain.item.mass().value == pytest.approx(0.09 * 1.25 * 0.4536, rel=0.01)


def test_chain_needs_an_even_count_or_a_half_link():
    a, wheels = on_shafts((sprocket(16, part_number="REV-21-2016"), 0, 0), (sprocket(24), 126, 0))
    with pytest.raises(AssemblyError, match="use 60 or 62"):
        chain_around(a, links=61, on=wheels)
    assert chain_around(a, links=61, half_link=True, on=wheels).item.closes  # type: ignore[union-attr]


def test_heavy_chain_admits_what_it_borrows_from_standard_chain():
    assert Chain(component_id="ansi.25-chain", links=60).guesses() == []
    heavy = Chain(component_id="ansi.25h-chain", links=60)
    assert heavy.component.value("plate_height").known or "#25" in heavy.guesses()[0]


# Gears ----------------------------------------------------------------------------------------------------


def gear(teeth: int) -> Gear:
    return Gear(component_id="rev.20dp-gear-half-hex", teeth=teeth, bore=HEX)


def test_meshing_gears_are_quiet_and_wrong_spacing_is_still_seen():
    c = gear_center_distance(38, 42, 20)
    for extra, expected in ((0.0, 0.0), (1.0, 1.0)):
        a, (one, two) = on_shafts((gear(38), 0, 0), (gear(42), 0, -(c + extra)))
        join = mesh_gears(a, one, two)
        assert a.claim_error(join)[0] == pytest.approx(expected, abs=1e-6)
        hits = find_overlaps(a.parts(), intended=intended_contacts(a))
        assert [h.intended for h in hits] == ["mesh"]


def test_gears_already_placed_may_have_the_clearance_wcp_advises():
    """WCP: 0.0015 to 0.003 in more than the exact distance."""
    c = gear_center_distance(38, 42, 20)
    for extra, wrong in ((0.038, 0.0), (0.0762, 0.0), (0.09, 0.09), (-0.05, 0.05)):
        a, (one, two) = on_shafts((gear(38), 0, 0), (gear(42), c + extra, 0))
        assert a.claim_error(mesh_gears(a, one, two))[0] == pytest.approx(wrong, abs=1e-6)


def test_mesh_gears_can_place_the_second_gear():
    a, (one,) = on_shafts((gear(38), 0, 0))
    two = a.add(gear(42), "two")
    mesh_gears(a, one, two, angle=90, extra=0.05)
    x, y, z = a.locate(two).origin
    assert (x, y) == (pytest.approx(0, abs=1e-9), pytest.approx(50.85))
    assert z == pytest.approx(20)
    with pytest.raises(AssemblyError, match="no effect"):
        mesh_gears(a, one, two, angle=45)


def test_every_catalog_wheel_that_can_be_modelled_has_teeth_over_its_pitch_line_or_under_it():
    """A sweep over the catalog: sprockets and gears stick out past their pitch circle, pulleys do not."""
    checked = 0
    for family, kind, outside in (
        ("rev.25-sprocket", Sprocket, True),
        ("rev.35-sprocket", Sprocket, True),
        ("rev.20dp-gear-half-hex", Gear, True),
        ("rev.rt25-pulley", Pulley, False),
    ):
        for row in component(family).record.options:
            part = kind(component_id=family, part_number=row["part_number"])
            assert (part.outside_diameter > part.pitch_diameter) is outside, part.label
            assert part.clearance_diameter >= part.outside_diameter
            stated = row.get("pitch_diameter_mm") or inch(row.get("pitch_diameter_in", 0))
            assert part.pitch_diameter == pytest.approx(stated, abs=0.02), part.label
            checked += 1
    assert checked > 60
    assert pulley_pitch_diameter(12, 6.35) == pytest.approx(24.25, abs=0.01)  # REV-21-2200 drawing


# Along an arm ---------------------------------------------------------------------------------------------


def along_an_arm(kind: str, *, carried: bool, far: str = "arm") -> tuple[Assembly, Node, Node]:
    """An arm that swings on a fixed shaft, with a wheel on that shaft and an equal one at its other end.

    The second wheel is a part of the arm, or with ``far="robot"`` one that only turns on it.
    """
    part = (lambda: sprocket(24)) if kind == "chain" else (lambda: htd(24))
    apart = 20 * inch(0.25) if kind == "chain" else chosen_belt()[1]
    robot, arm = Assembly("robot"), Assembly("arm")
    shaft = robot.add(HexShaft(length=60), "shaft", at=Frame.identity())
    still = robot.add(part(), "still")
    robot.on_shaft(still["bore"], shaft["axis"], at=20)
    arm.add(half_hex_bearing(), "hub", at=Frame.identity())
    axle = arm.add(HexShaft(length=60), "axle", at=Frame.at(x=apart))
    arm.expose("hub", arm.nodes["hub"]["bore"])
    arm.expose("axle", axle["axis"])
    swinging = robot.add(arm, "arm")
    robot.on_shaft(swinging["hub"], shaft["axis"], joint=Joint("swing", "revolute", 0, 90))
    if far == "arm":
        node = arm.add(part(), "wheel")
        arm.on_shaft(node["bore"], axle["axis"], at=20)
        arm.expose("teeth", node["pitch"])
        ref = swinging["teeth"]
    else:
        node = robot.add(part(), "wheel")
        robot.on_shaft(node["bore"], swinging["axle"], at=20)
        ref = node["pitch"]
    by = swinging if carried else None
    if kind == "chain":
        loop = chain_around(robot, "ansi.25-chain", links=64, on=[still, ref], carried_by=by)
    else:
        teeth = chosen_belt()[0]
        loop = belt_around(robot, "wcp.htd-5m-belt-15mm", teeth=teeth, on=[still, ref], carried_by=by)
    robot.configure("up", swing=90)
    return robot, swinging, loop


def chosen_belt() -> tuple[int, float]:
    """A belt that is sold, and how far apart two 24-tooth pulleys are on it."""
    teeth = 90
    return teeth, belt_center_distance(24, 24, teeth, 5.0)


@pytest.mark.parametrize("far", ["arm", "robot"])
@pytest.mark.parametrize("kind", ["chain", "belt"])
def test_a_loop_along_an_arm_swings_with_it(kind: str, far: str) -> None:
    checks = ["structure.claims", "power.coplanar", f"power.{kind}-length"]
    robot, arm, loop = along_an_arm(kind, carried=True, far=far)
    assert loop.parent is arm.item
    assert [str(f) for f in validate(robot, only=checks).findings(Severity.ERROR)] == []
    # Its far end is up there with the wheel, and not where the arm was.
    wheel = next(p for p in robot.parts("up") if p.path.endswith("wheel"))
    drawn = next(p for p in robot.parts("up") if p.path == f"arm/{kind}")
    ends = drawn.frame.points(mesh(drawn.part).vertices)
    assert ends[:, 1].max() > wheel.frame.origin[1] > 100
    assert ends[:, 0].max() < 30


@pytest.mark.parametrize("kind", ["chain", "belt"])
def test_a_loop_that_nobody_carries_stays_behind_and_is_reported(kind: str) -> None:
    robot, *_ = along_an_arm(kind, carried=False)
    said = [f.message for f in validate(robot, only=["structure.claims"]).findings(Severity.ERROR)]
    assert any(kind in m and "pose up" in m for m in said), said


def test_only_an_assembly_can_carry_a_loop() -> None:
    a, wheels = on_shafts((sprocket(24), 0, 0), (sprocket(24), 20 * inch(0.25), 0))
    with pytest.raises(AssemblyError, match="give the subassembly that moves"):
        chain_around(a, links=64, on=wheels, carried_by=a.nodes["shaft1"])


def test_only_what_somebody_measured_says_where_the_teeth_are():
    """In REV's CAD a roller sits in line with a screw hole, and square to a flat of the hex."""
    from frccad.parts.chain import roller_seat

    plate = Sprocket(component_id="rev.25-sprocket", part_number="REV-21-1964")
    hexed = Sprocket(component_id="rev.25-sprocket", part_number="REV-21-2016")
    splined = Sprocket(component_id="rev.25-sprocket", part_number="REV-21-2019")
    other = Sprocket(component_id="rev.35-sprocket", part_number="REV-21-3707")
    assert [roller_seat(s) for s in (plate, hexed, splined, other)] == [0.0, 0.0, None, None]
    assert plate.interface("mount").spec.points[0][1] == pytest.approx(0)  # and a hole is on the X axis
