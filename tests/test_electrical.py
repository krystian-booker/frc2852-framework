"""Control system parts, wires, the battery and its tray, and printed trays.

Numbers here come from makers' manuals or are worked out by hand, never from the code under test.
"""

import math

import pytest

from frccad.checks.findings import Severity
from frccad.checks.interference import find_overlaps, intended_contacts
from frccad.checks.suite import validate
from frccad.core.assembly import Assembly
from frccad.core.frames import Frame
from frccad.core.interfaces import HolePattern, Port, Zone
from frccad.core.part import LOD, Origin, Part
from frccad.generators.electronics import (
    Spot,
    cradle,
    electronics_plate,
    electronics_tray,
    fasten_devices,
)
from frccad.generators.fastening import fasten
from frccad.parts.battery import Battery, BatteryBox, BatteryStrap
from frccad.parts.controllers import SparkMax
from frccad.parts.electrical import (
    PDH,
    BatteryConnector,
    MainBreaker,
    PowerDistribution,
    Radio,
    SignalLight,
    Systemcore,
    Wire,
    bend_radius_min,
    device,
    screw_for,
)
from frccad.parts.fasteners import Washer
from frccad.parts.stock import Plate
from frccad.units import inch, to_inch


def _part(unit: Assembly, path: str) -> Part:
    return next(p.part for p in unit.parts() if p.path == path)


def _clean(unit: Assembly) -> None:
    for p in unit.parts():
        assert p.part.shape().is_valid, p.path
    assert find_overlaps(unit.parts(), intended=intended_contacts(unit)) == []
    for join in unit.joins:
        assert unit.claim_error(join)[0] < 0.01
        assert join.fit().ok, join


# Devices -------------------------------------------------------------------------------------------------


def test_the_power_hub_has_the_channels_rev_lists():
    # REV-11-1850: 20 high-current, 3 low-current and 1 switched channel
    assert PDH().channels == {"high": 20, "low": 3, "switched": 1}


@pytest.mark.parametrize("id", ["ctre.pdp-2", "andymark.ampd", "thriftybot.power-hub"])
def test_other_power_devices_have_channels_too(id):
    hub = device(id)
    assert isinstance(hub, PowerDistribution)
    assert hub.channels["high"] >= 8


@pytest.mark.parametrize(
    "part",
    [PDH(), Systemcore(), Radio(), MainBreaker(), BatteryConnector(), BatteryConnector(mated=True),
     device("ctre.pigeon-2"), device("rev.mini-power-module"), device("ctre.canivore")],
    ids=lambda p: p.component_id,
)  # fmt: skip
def test_devices_lie_on_z_zero_inside_their_catalog_size(part):
    low, high = part.bounds()
    size = part.size()
    assert low[2] == pytest.approx(0, abs=1e-6)
    assert high[2] == pytest.approx(size[2], abs=0.01)
    assert part.shape().is_valid
    mount, top = part.interface("mount"), part.interface("top")
    assert mount.frame.z_axis == pytest.approx((0, 0, -1))
    assert top.frame.z_axis == pytest.approx((0, 0, 1))
    if isinstance(mount.spec, HolePattern):
        for x, y in mount.spec.points:
            px, py, _ = mount.frame.point((x, y, 0))
            # The middle of the hole is air, and the plastic beside it is not.
            assert not part.shape().is_inside((px, py, size[2] * 0.2))
            r = mount.spec.hole.diameter / 2 + 0.3
            around = [(px + r * math.cos(a), py + r * math.sin(a)) for a in (0.5, 2, 3.6, 5.2)]
            assert all(part.shape().is_inside((*q, 1.0)) for q in around)


def test_systemcore_is_provisional_and_every_plug_needs_the_space_above():
    brain = Systemcore(plug_height=12)
    assert brain.provisional
    ports = {n: i for n, i in brain.interfaces().items() if isinstance(i.spec, Port)}
    assert {f"can_s{i}" for i in range(5)} <= set(ports)
    for i in ports.values():
        assert i.frame.z_axis == pytest.approx((0, 0, 1))
    bare = Systemcore().interfaces()["can_s0"].spec
    plug = ports["can_s0"].spec
    assert isinstance(bare, Port)
    assert isinstance(plug, Port)
    assert plug.clearance == pytest.approx((bare.clearance or 0) + 12)


def test_systemcore_holes_do_not_take_the_teams_usual_screw():
    spec = Systemcore().interface("mount").spec
    assert isinstance(spec, HolePattern)
    assert spec.hole.for_fastener != "10-32"
    assert spec.hole.diameter < 4.826  # a #10 screw is 0.190 in across


@pytest.mark.parametrize(("hole", "screw"), [(3.4, "M3"), (4.5, "8-32"), (5.1, "10-32"), (2.0, None)])
def test_screw_for_a_hole(hole, screw):
    assert screw_for(hole) == screw


def test_the_signal_light_fills_its_hole_and_is_wired_from_below():
    """The data sheet: 48 mm above the panel, and 33 mm below it with the terminal block."""
    light = SignalLight()
    box = light.shape().bounding_box()
    assert (box.min.Z, box.max.Z) == pytest.approx((-33, 48))
    assert light.shape().is_inside((10, 0, -5))
    assert not light.shape().is_inside((11.25, 0, -5))  # it goes through a 22.5 mm hole
    assert light.interface("terminals").frame.origin == pytest.approx((0, 0, -33))
    assert "drawn" in light.guesses()[0]


def test_unknown_sizes_are_asked_for():
    assert SignalLight().shape().is_valid
    assert SignalLight(diameter=70, height=100).shape().bounding_box().size.X == pytest.approx(70)
    bare, plug = PDH().interface("battery_input").spec, Radio().interface("ports_end_a").spec
    assert isinstance(bare, Port)
    assert isinstance(plug, Port)
    assert bare.clearance is not None  # bare 6 AWG wire needs the room of its bend
    assert plug.clearance is None


def test_motors_and_controllers_are_not_made_here():
    with pytest.raises(ValueError, match="SparkMax"):
        device("rev.spark-max")
    with pytest.raises(ValueError, match="did you mean"):
        device("rev.pdhh")


# Wire ----------------------------------------------------------------------------------------------------


def test_wire_length_takes_the_short_way_round_a_corner():
    wire = Wire(gauge_awg=12, path=((0, 0, 0), (100, 0, 0), (100, 80, 0)), bend_radius=20)
    # 180 mm of straight path, less 2 x 20 at the corner, plus a quarter circle of 20 mm: 31.4 mm
    assert wire.length() == pytest.approx(180 - 40 + 31.416, abs=0.001)
    volume = wire.shape().volume
    assert volume == pytest.approx(wire.length() * math.pi / 4 * wire.diameter**2, rel=0.01)


def test_a_corner_with_too_little_room_is_bent_as_tightly_as_it_must_be():
    tight = Wire(gauge_awg=12, path=((0, 0, 0), (10, 0, 0), (10, 80, 0)), bend_radius=20)
    bend = tight.tightest_bend()
    assert bend is not None
    where, radius = bend
    assert where == (10, 0, 0)
    assert radius == pytest.approx(10)  # a square corner uses one radius of each straight part
    assert Wire(gauge_awg=12, path=((0, 0, 0), (50, 0, 0), (90, 0, 0))).tightest_bend() is None


def test_points_on_a_straight_run_change_nothing():
    """6 AWG here is 8.128 mm across, so it bends at 6 x that: 48.77 mm, which fits in a 100 mm run.

    200 mm of path, less 2 x 48.77 at the corner, plus a quarter circle: 76.60 mm. Together 179.07 mm.
    """
    clips = [((40, 0, 0),), ((20, 0, 0), (50, 0, 0), (90, 0, 0)), ((40, 0.05, 0),)]
    for between in ((), *clips):
        path = ((0, 0, 0), *between, (100, 0, 0), (100, 60, 0), (100, 100, 0))
        wire = Wire(gauge_awg=6, path=path)
        bend = wire.tightest_bend()
        assert bend is not None
        assert bend[1] == pytest.approx(48.768, abs=0.05), between
        assert wire.length() == pytest.approx(179.07, abs=0.1), between
        assert wire.shape().is_valid


def test_two_corners_share_the_run_between_them_as_they_need():
    """A 10 degree kink uses r x tan(5) = 0.087 r of a run, and a square corner uses r."""
    kink = math.radians(10)
    run = [(0, 0, 0), (100, 0, 0), (100 + 50 * math.cos(kink), 50 * math.sin(kink), 0)]
    end = (run[2][0] - 100 * math.sin(kink), run[2][1] + 100 * math.cos(kink), 0)
    bend = Wire(gauge_awg=6, path=(*run, end)).tightest_bend()
    assert bend is not None
    assert bend[1] == pytest.approx(50 / (1 + math.tan(kink / 2)), abs=0.01)
    # Two square corners 60 mm apart: 30 mm each, and no more.
    tight = Wire(gauge_awg=6, path=((0, 0, 0), (100, 0, 0), (100, 60, 0), (0, 60, 0))).tightest_bend()
    assert tight is not None
    assert tight[1] == pytest.approx(30)


def test_a_wire_that_doubles_back_is_not_taken_for_straight():
    back = Wire(gauge_awg=18, path=((0, 0, 0), (100, 0, 0), (50, 0, 0))).tightest_bend()
    assert back is not None
    assert back[1] < 1


def test_bundles_and_thicker_wire_are_wider():
    path = ((0, 0, 0), (100, 0, 0))
    one, four = Wire(gauge_awg=18, path=path), Wire(gauge_awg=18, path=path, conductors=4)
    assert four.diameter > 2 * one.diameter  # four round wires pack no tighter than twice as wide
    assert four.mass().require("mass") == pytest.approx(4 * one.mass().require("mass"))
    limits = [bend_radius_min(g).require("bend") for g in (22, 18, 14, 12, 10, 6)]
    assert limits == sorted(limits)
    with pytest.raises(ValueError, match="at least two points"):
        Wire(gauge_awg=18, path=((0, 0, 0),))


NETWORK = "c2g.cat6-slim-patch-cable"


def test_a_ready_made_cable_brings_its_own_size_and_bend():
    """C2G: 3.8 mm outside and four times that, 15.2 mm, to the inside of the bend."""
    net = Wire(ready_made=NETWORK, path=((0, 0, 0), (200, 0, 0), (200, 150, 0)))
    assert net.diameter == pytest.approx(3.8)
    assert net.radius_wanted == net.smallest_bend.value == pytest.approx(15.2)
    assert net.shape().bounding_box().size.Z == pytest.approx(3.8, abs=0.01)
    assert "wire" not in net.description
    assert net.mass().value is None  # nobody publishes it, so it is not taken for nothing


def test_a_ready_made_cable_is_the_shortest_that_reaches():
    def number(run: float) -> str | None:
        return Wire(ready_made=NETWORK, path=((0, 0, 0), (run, 0, 0))).part_number

    assert [number(run) for run in (290, 310, 600, 601)] == ["CG01098", "CG01099", "CG01100", "CG01102"]
    with pytest.raises(ValueError, match="longest listed"):
        number(4000)


@pytest.mark.parametrize(
    ("asked", "message"),
    [
        ({}, "either gauge_awg"),
        ({"gauge_awg": 22, "ready_made": NETWORK}, "either gauge_awg"),
        ({"ready_made": NETWORK, "conductors": 2}, "by itself"),
    ],
)
def test_a_wire_is_one_kind_of_thing(asked, message):
    with pytest.raises(ValueError, match=message):
        Wire(path=((0, 0, 0), (100, 0, 0)), **asked)


def test_the_radio_has_its_rio_socket_beside_the_power_terminal():
    """The maker's photo of end B shows AUX2, RIO and 12 V in a row, so RIO is the middle one."""
    radio = Radio()
    y = {name: radio.interface(name).frame.origin[1] for name in ("ports_end_b", "rio", "power_in")}
    assert y["rio"] == pytest.approx(1.7)
    assert y["power_in"] == pytest.approx(13.8)
    ends = {name: radio.interface(name).frame for name in y}
    assert len({f.origin[0] for f in ends.values()}) == 1
    assert all(f.z_axis == pytest.approx((1, 0, 0)) for f in ends.values())


# Battery -------------------------------------------------------------------------------------------------


def test_battery_is_a_group_22nf_sla():
    """An FRC battery is about 7.1 x 3.0 x 6.6 in and 12.5 to 13 lb."""
    cell = Battery()
    length, width, height = (to_inch(v) for v in cell.size())
    assert length == pytest.approx(7.1, abs=0.2)
    assert width == pytest.approx(3.0, abs=0.1)
    assert height == pytest.approx(6.6, abs=0.3)
    assert cell.mass_properties().mass.require("mass") * 2.2046 == pytest.approx(12.8, abs=0.8)
    path = cell.interface("removal")
    assert isinstance(path.spec, Zone)
    assert path.frame.z_axis == pytest.approx((0, 0, 1))
    assert path.spec.size[2] == pytest.approx(inch(8))


def test_the_battery_stands_in_its_tray_with_the_strap_on():
    cell, box = Battery(), BatteryBox()
    unit = Assembly("power")
    tray = unit.add(box, "tray", at=Frame.identity())
    node = unit.add(cell, "battery")
    unit.mount(node["mount"], tray["seat"])
    side = (box.outside[1] - cell.size()[1]) / 2
    unit.add(
        BatteryStrap(battery=cell, below=box.floor - 0.5, side=side, width=box.strap_width), "strap",
        at=unit.locate(node),
    )  # fmt: skip
    _clean(unit)
    assert box.default_origin is Origin.PRINTED
    # The largest battery the size rule allows still goes in.
    assert box.inside[0] > cell.largest()[0]
    assert box.inside[1] > cell.largest()[1]


def test_screw_heads_in_the_tray_stay_under_the_battery():
    box = BatteryBox()
    shape, (wide, deep) = box.shape(), box.counterbore()
    x, y = box.screw_points()[0]
    assert not shape.is_inside((x + wide / 2 - 0.5, y, box.floor - deep + 0.2))
    assert shape.is_inside((x + wide / 2 - 0.5, y, box.floor - deep - 0.2))
    assert deep > inch(0.101 + 0.03)  # a #10 button head on the thinnest #10 washer
    with pytest.raises(ValueError, match="floor thicker"):
        BatteryBox(floor=6.5, groove=2)


# Trays ---------------------------------------------------------------------------------------------------


def test_tray_holds_each_device_where_it_was_put():
    unit = electronics_tray(
        {
            "brain": Spot(Systemcore(), 0, 50),
            "power": Spot(device("rev.mini-power-module"), -20, -35, turn=180),
        },
        size=(200, 190),
    )
    _clean(unit)
    power = next(p for p in unit.parts() if p.path == "power")
    assert power.frame.origin[:2] == pytest.approx((-20, -35))
    assert power.frame.direction((1, 0, 0)) == pytest.approx((-1, 0, 0), abs=1e-9)
    assert any("provisional" in n for n in unit.notes)
    # Straight through the tray under every hole of Systemcore: air, with a nut pocket round it below.
    tray, brain = _part(unit, "tray"), next(p for p in unit.parts() if p.path == "brain")
    mount = brain.part.interface("mount")
    assert isinstance(mount.spec, HolePattern)
    for x, y in mount.spec.points:
        px, py, _ = brain.frame.point(mount.frame.point((x, y, 0)))
        assert not tray.shape().is_inside((px, py, 11.0))
        assert not tray.shape().is_inside((px + 3.5, py, 2.0))
        assert tray.shape().is_inside((px + 3.5, py, 11.0))


@pytest.mark.parametrize(
    ("spots", "message"),
    [
        ({"a": Spot(Systemcore(), 0, 0), "b": Spot(device("ctre.pigeon-2"), 10, 0)}, "same place"),
        ({"a": Spot(PDH(), 0, 0)}, "hangs over the edge"),
        ({"a": Spot(device("ctre.pigeon-2"), 75, 75)}, "screw"),
        # Its lip ends 4.2 mm from the middle of a screw. A 5/8 in washer needs 7.9 mm, and some play.
        ({"a": Spot(Radio(), 40, -91 + 4.2 + 3.3 + Radio().size()[1] / 2)}, "washer needs 8.1 mm round it"),
    ],
)
def test_impossible_trays_are_refused(spots, message):
    with pytest.raises(ValueError, match=message):
        electronics_tray(spots, size=(200, 200))


@pytest.mark.parametrize(("held", "apart"), [(Radio(), 77.0), (SparkMax(), 44.0)])
def test_ties_run_through_the_makers_notches(held, apart):
    """VH-109's notches are 3.031 in apart, and REV's drawing of the SPARK MAX has them 44.0 mm apart."""
    unit = cradle(held)
    _clean(unit)
    solid = _part(unit, "tray").shape(LOD.MECHANICAL)
    beside = held.bounds()[1][1] + 1.5
    for x in (-apart / 2, apart / 2):
        for y in (-beside, beside):
            assert not solid.is_inside((x, y, 3.5))
            assert not solid.is_inside((x - 2.4, y, 3.5))
            assert not solid.is_inside((x + 2.4, y, 3.5))
    assert not any("cable-tie notches" in n for n in unit.notes)
    mount = unit.interface("mount").spec
    assert isinstance(mount, HolePattern)
    assert len(mount.points) == 2


@pytest.mark.parametrize(
    "make",
    [
        lambda: cradle(Radio()),
        lambda: cradle(SparkMax()),
        lambda: cradle(Radio(), screw="1/4-20"),
        lambda: electronics_tray(  # the example at the top of the module
            {
                "systemcore": Spot(Systemcore(), 0, 45),
                "power": Spot(device("rev.mini-power-module"), 0, -30),
            },
            size=(180, 180),
        ),
    ],
)
def test_the_washers_that_hold_a_tray_down_fit_beside_the_devices(make):
    """The lips of the radio's cradle were cut 0.14 mm by the washer that fasten() itself had chosen."""
    robot = Assembly("robot")
    pan = robot.add(
        Plate(thickness=inch(0.125), size=(400, 300), material="polycarbonate"), "pan", at=Frame.identity()
    )
    tray = make()
    fasten_devices(tray)
    unit = robot.add(tray, "tray")
    robot.mount(unit["mount"], pan["top"])
    fasten(robot, unit["mount"], [pan])
    wide = [p.part for p in robot.parts() if isinstance(p.part, Washer)]
    assert min(w.outer_diameter for w in wide) >= inch(0.62)
    meet = find_overlaps(robot.parts(), intended=intended_contacts(robot))
    assert [o for o in meet if not o.intended] == []  # a screw in its nut is meant


def test_a_plate_has_a_hole_for_each_cable_tie_of_a_device_without_screw_holes():
    """The SPARK MAX is 1.375 in wide, and REV's drawing has its two notches 44.0 mm apart."""
    unit = electronics_plate({"left": Spot(SparkMax(), 10, -5, turn=90)}, size=(120, 120))
    plate = _part(unit, "plate")
    assert isinstance(plate, Plate)
    beside = (inch(1.375) + inch(0.25)) / 2
    want = {(10 + a * beside, -5 + b * 22) for a in (-1, 1) for b in (-1, 1)}
    got = {(h.x, h.y) for h in plate.holes}
    assert all(any(math.dist(w, g) < 0.6 for g in got) for w in want)
    assert len(got) == 4
    assert {(h.hole.diameter, h.reason) for h in plate.holes} == {(inch(0.25), "open: cable tie for left")}
    assert any("four holes beside it" in n for n in unit.notes)
    ours = electronics_plate({"held": Spot(device("brainboxes.sw-005"), 0, 0)}, size=(180, 160))
    assert any("the place of the ties is our choice" in n for n in ours.notes)


L_SHAPE = [(-80, -80), (80, -80), (80, 0), (0, 0), (0, 80), (-80, 80)]


@pytest.mark.parametrize(
    ("spots", "shape", "message"),
    [
        ({"a": Spot(SparkMax(), 50, 0)}, {"size": (100, 76)}, "a hangs over the edge of the plate"),
        ({"a": Spot(device("ctre.pigeon-2"), 45, 0)}, {"size": (100, 76)}, "a hangs over the edge"),
        ({"a": Spot(SparkMax(), 0, 0)}, {"size": (100, 40)}, "no plate for a tie"),
        ({"a": Spot(SparkMax(), 40, 40)}, {"outline": L_SHAPE}, "a hangs over the edge"),
        ({"a": Spot(SparkMax(), -5, -25)}, {"outline": L_SHAPE}, "no plate for a tie"),
        ({"a": Spot(SparkMax(), 0, 20), "b": Spot(SparkMax(), 0, -17)}, {"size": (160, 160)}, "b covers"),
        (  # 35 mm wide and 10 mm apart: the holes are 3.2 mm from each, so they overlap
            {"a": Spot(SparkMax(), 0, 22.5), "b": Spot(SparkMax(), 0, -22.5)},
            {"size": (160, 160)},
            r"for a and b run into each other, or nearly\. Put the two 10 mm further apart",
        ),
    ],
)
def test_a_device_that_a_plate_cannot_hold_is_refused(spots, shape, message):
    with pytest.raises(ValueError, match=message):
        electronics_plate(spots, **shape)


@pytest.mark.parametrize("material", ["polycarbonate", "6061-T6"])
def test_a_plate_that_is_not_refused_has_no_hole_that_the_checks_refuse(material):
    """It drilled the ties of controllers 8 to 14 mm apart into each other, and 9.3 mm from the edge."""

    def row(gap: float, beside: float) -> Assembly:
        spots = {f"m{i}": Spot(SparkMax(), 0, (i - 0.5) * (inch(1.375) + gap)) for i in range(2)}
        return electronics_plate(
            spots, size=(160, 2 * inch(1.375) + gap + 2 * beside), material=material, name="panel"
        )

    accepted = []
    for gap in range(8, 24, 2):
        for beside in (6, 9, 12, 13, 16):
            try:
                panel = row(gap, beside)
            except ValueError:
                continue
            accepted.append((gap, beside))
            found = validate(panel, only=["manufacturing.hole-edge"]).findings()
            assert [f.message for f in found if f.severity is Severity.ERROR] == [], (gap, beside)
    assert min(gap for gap, _ in accepted) == 16  # 2 x 6.35 mm of holes and 1.5 mm between them are 14.2
    assert min(beside for _, beside in accepted) == (16 if material == "polycarbonate" else 13)


def test_a_device_may_fill_one_arm_of_a_plate():
    unit = electronics_plate({"a": Spot(SparkMax(), -5, -40)}, outline=L_SHAPE)
    _clean(unit)


def test_a_tie_position_that_is_our_choice_is_said_so():
    for id, ours in (("brainboxes.sw-005", True), ("limelight.4", False)):  # the camera has screw holes
        unit = electronics_tray({"held": Spot(device(id), 0, 0)}, size=(180, 160))
        assert any("the place of the ties is our choice" in n for n in unit.notes) is ours, id


def test_main_breaker_studs_are_on_the_corners_without_holes():
    breaker = MainBreaker()
    holes = breaker.interface("mount").spec
    assert isinstance(holes, HolePattern)
    corners = {(x > 0, -y > 0) for x, y in holes.points}  # Y reads reversed from below
    studs = {
        (breaker.interface(n).frame.origin[0] > 0, breaker.interface(n).frame.origin[1] > 0)
        for n in ("battery_stud", "load_stud")
    }
    assert len(corners | studs) == 4
