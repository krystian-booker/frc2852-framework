"""Sensors, their printed mounts, and the space they look through."""

import math

import pytest

from frccad.checks.interference import find_overlaps, intended_contacts
from frccad.checks.suite import validate
from frccad.core.assembly import Assembly
from frccad.core.frames import Frame
from frccad.core.interfaces import HolePattern, Port, Shaft, Zone
from frccad.core.part import Part
from frccad.export.reports import procurement_report
from frccad.generators.fastening import FastenError, fasten
from frccad.generators.sensor_mounts import SensorBracket, beam_break, encoder_mount, sensor_bracket
from frccad.inventory import Inventory
from frccad.parts.sensors import (
    BeamBreakHalf,
    CANcoder,
    LimitSwitch,
    RangeSensor,
    ThroughBoreEncoder,
)
from frccad.parts.stock import Plate
from frccad.units import inch
from frccad.values import MissingDataError

BEAM_BREAK = "adafruit.beam-break-5mm"
FOUR = [(-30, -30), (30, -30), (30, 30), (-30, 30)]


def _clean(unit: Assembly) -> None:
    """Every part is one valid solid, no two overlap, and every join is where it says it is."""
    for p in unit.parts():
        assert p.part.shape().is_valid, p.path
        assert len(p.part.shape().solids()) == 1, p.path
    assert find_overlaps(unit.parts(), intended=intended_contacts(unit)) == []
    for join in unit.joins:
        assert unit.claim_error(join)[0] < 0.01
        assert join.fit().ok, join


def _part(unit: Assembly, path: str) -> Part:
    return next(p.part for p in unit.parts() if p.path == path)


# Encoders ------------------------------------------------------------------------------------------------


def test_through_bore_encoder_ears_are_opposite_each_other_at_revs_spacing():
    """REV's drawing: slots for #10 screws, 50.8 mm apart at most and 129 degrees from the connector."""
    spec = ThroughBoreEncoder().interface("mount").spec
    assert isinstance(spec, HolePattern)
    (ax, ay), (bx, by) = spec.points
    assert (ax + bx, ay + by) == pytest.approx((0, 0), abs=1e-9)
    assert math.dist((ax, ay), (bx, by)) == pytest.approx(50.8, abs=0.3)
    # Seen from below Y is reversed, so the ear line is at -129 degrees, which is the line at 51.
    assert math.degrees(math.atan2(ay, ax)) % 180 == pytest.approx(51, abs=0.5)


def test_encoder_versions_are_different_parts_that_fit_the_same_plate():
    one, two = ThroughBoreEncoder(version=1), ThroughBoreEncoder(version=2)
    assert one.component_id != two.component_id
    assert one.interface("mount").spec == two.interface("mount").spec
    with pytest.raises(ValueError, match="version 1 and version 2"):
        ThroughBoreEncoder(version=3)  # pyright: ignore[reportArgumentType]


def test_encoder_mount_lines_up_with_a_half_inch_hex_shaft():
    unit = encoder_mount(ThroughBoreEncoder(), bolts=FOUR)
    _clean(unit)
    bore = unit.interface("bore")
    assert bore.frame.origin[:2] == pytest.approx((0, 0))
    assert bore.frame.z_axis == pytest.approx((0, 0, 1))
    low, high = _part(unit, "plate").bounds()
    # The shaft's corners are 14.66 mm apart. Rays at 7.5 mm from the axis must miss the plate.
    shape = _part(unit, "plate").shape()
    for a in range(0, 360, 30):
        x, y = 7.5 * math.cos(math.radians(a)), 7.5 * math.sin(math.radians(a))
        assert not shape.is_inside((x, y, (low[2] + high[2]) / 2))


def test_an_encoder_plate_on_one_bolt_is_refused():
    with pytest.raises(ValueError, match="turns with the shaft"):
        encoder_mount(ThroughBoreEncoder(), bolts=[(30, 0)])


def test_cancoder_mass_is_not_counted_twice():
    assert CANcoder(included_in="a module").mass_properties().mass.require("mass") == 0
    assert CANcoder().mass_properties().mass.value != 0


# Views ---------------------------------------------------------------------------------------------------


def test_a_view_starts_at_the_lid_and_runs_outwards():
    sensor = RangeSensor(component_id="ctre.canrange", sees=250, beam_width=60)
    view = sensor.interface("sensing")
    assert isinstance(view.spec, Zone)
    assert view.spec.size == (60, 60, 250)
    assert view.frame.z_axis == pytest.approx((0, 0, 1))
    assert view.frame.origin[2] == pytest.approx(sensor.bounds()[1][2])


def test_a_sensor_cannot_see_further_than_its_maker_says():
    with pytest.raises(ValueError, match="at most"):
        RangeSensor(component_id="ctre.canrange", sees=20_000, beam_width=60)
    with pytest.raises(ValueError, match="above zero"):
        RangeSensor(component_id="ctre.canrange", sees=0, beam_width=60)
    with pytest.raises(ValueError, match="reaches at most"):
        BeamBreakHalf(diameter=8, length=20, beam=2_000)


def test_an_unknown_view_angle_is_asked_for_and_never_guessed():
    sensor = RangeSensor(component_id="rev.color-sensor-v3", sees=40)
    if sensor.component.value("field_of_view_max").known:
        pytest.skip("the catalog now has this field of view")
    with pytest.raises(MissingDataError, match="beam_width"):
        sensor.interface("sensing")


def test_sensor_bracket_looks_forward_over_its_own_foot():
    unit = sensor_bracket(RangeSensor(component_id="ctre.canrange", sees=250, beam_width=60), height=50)
    _clean(unit)
    view = unit.interface("sensing")
    assert view.frame.z_axis == pytest.approx((1, 0, 0), abs=1e-9)
    assert view.frame.origin[2] == pytest.approx(50)
    # Nothing of the bracket is in front of the sensor.
    assert _part(unit, "bracket").bounds()[1][0] <= 1e-6 < view.frame.origin[0]
    mount = unit.interface("mount")
    assert mount.frame.z_axis == pytest.approx((0, 0, -1))
    assert mount.frame.origin[2] == pytest.approx(0)


def test_a_turned_sensor_keeps_its_holes_on_the_bracket():
    unit = sensor_bracket(
        RangeSensor(component_id="ctre.canrange", sees=250, beam_width=60), height=50, turn=90
    )
    _clean(unit)
    with pytest.raises(ValueError, match="hit the foot"):
        sensor_bracket(LimitSwitch(), height=5)


def test_limit_switch_bracket_passes_on_the_trigger():
    unit = sensor_bracket(LimitSwitch(component_id="rev.touch-sensor"), height=40)
    _clean(unit)
    assert unit.interface("trigger").frame.z_axis == pytest.approx((1, 0, 0), abs=1e-9)
    port = unit.interface("port").spec
    assert isinstance(port, Port)
    assert port.clearance is None  # nobody has published it, so the connector check will ask


def test_beam_break_halves_face_each_other_along_one_line():
    unit = beam_break(gap=300, diameter=8, length=20, height=40)
    _clean(unit)
    parts = {p.path: p for p in unit.parts()}
    send, take = (parts[n].frame @ parts[n].part.interface("lens").frame for n in ("sender", "receiver"))
    assert send.origin == pytest.approx((-150, 0, 40))
    assert take.origin == pytest.approx((150, 0, 40))
    assert send.z_axis == pytest.approx((1, 0, 0), abs=1e-9)
    assert take.z_axis == pytest.approx((-1, 0, 0), abs=1e-9)
    beam = unit.interface("sensing").spec
    assert isinstance(beam, Zone)
    assert beam.size[2] == 300
    assert "sensing" not in parts["receiver"].part.interfaces()


def test_a_beam_break_is_ordered_once_for_both_halves():
    """Adafruit's product 2168 is two wired modules of 3 g each, for one price."""
    unit = Assembly("intake")
    for i in range(2):
        unit.add(beam_break(gap=300, diameter=8, length=20, height=40), f"gate_{i}", at=Frame.at(y=100 * i))
    [line] = [
        n for n in procurement_report(unit, inventory=Inventory()).lines if n.component_id == BEAM_BREAK
    ]
    assert line.needed == 2
    halves = [p.part for p in unit.parts() if p.part.catalog_id == BEAM_BREAK]
    assert [h.mass_properties().mass.require("mass") for h in halves] == pytest.approx([0.003] * 4)


def test_beam_break_barrel_is_the_measured_size():
    barrel = BeamBreakHalf(diameter=8, length=20).interface("barrel").spec
    assert isinstance(barrel, Shaft)
    assert (barrel.size, barrel.length) == (8, 20)
    with pytest.raises(ValueError, match="measure the sensor"):
        BeamBreakHalf(diameter=0, length=20)
    with pytest.raises(ValueError, match="too low"):
        beam_break(gap=300, diameter=8, length=20, height=5)


def test_cancoder_holes_are_on_a_tilted_line_centred_on_the_magnet():
    """The CTRE drawing gives 0.586 in between holes, and the magnet midway between them."""
    part = CANcoder()
    spec = part.interface("mount").spec
    assert isinstance(spec, HolePattern)
    (ax, ay), (bx, by) = spec.points
    assert math.hypot(bx - ax, by - ay) == pytest.approx(inch(0.586), abs=0.02)
    assert (ax + bx) / 2 == pytest.approx(part.sensing_x, abs=0.01)
    assert (ay + by) / 2 == pytest.approx(0, abs=0.01)
    assert part.interface("magnet").frame.origin[0] == pytest.approx(part.sensing_x)
    assert abs(math.degrees(math.atan2(by - ay, bx - ax))) % 90 == pytest.approx(60, abs=0.5)


def test_cancoder_wires_leave_the_straight_edge_away_from_the_magnet():
    part = CANcoder()
    leads = part.interface("leads").frame
    assert leads.z_axis == pytest.approx((-1, 0, 0))
    # The CTRE drawing gives 0.655 in from the magnet to this edge.
    assert part.sensing_x - leads.origin[0] == pytest.approx(inch(0.655), abs=0.01)


# Holding the mounts ---------------------------------------------------------------------------------------


def _eye(**options: float | str) -> Assembly:
    return sensor_bracket(
        RangeSensor(component_id="ctre.canrange", sees=250, beam_width=60), height=50, **options
    )


@pytest.mark.parametrize(
    ("make", "x"),
    [
        (_eye, 0),
        (lambda: _eye(adjust=4), 0),
        (lambda: _eye(adjust=0), 0),
        (lambda: _eye(turn=90, screw="1/4-20"), 0),
        (lambda: beam_break(gap=300, diameter=8, length=20, height=40), -150),
        (lambda: beam_break(gap=300, diameter=18, length=60, height=40), -150),
        (lambda: encoder_mount(ThroughBoreEncoder(), bolts=FOUR), 0),
    ],
)
def test_every_mount_can_be_screwed_down(make, x):
    """The bracket's own slots were taken for the edge of the part, and washers did not fit on the feet."""
    robot = Assembly("robot")
    plate = Plate(thickness=inch(0.125), size=(500, 300), material="polycarbonate", part_id="P-1")
    pan = robot.add(plate, "pan", at=Frame.at(z=60))
    unit = robot.add(make(), "unit")
    names = [n for n in unit.item.exposed if n.endswith("mount")]
    robot.mount(unit[names[0]], pan["top"].shifted(x))
    for name in names:
        fasten(robot, unit[name], [pan])
    meet = find_overlaps(robot.parts(), intended=intended_contacts(robot))
    assert [o for o in meet if not o.intended] == []  # a screw in its nut is meant
    problems = [f for f in validate(robot).findings() if f.severity.value == "error"]
    about = ("fastening.", "geometry.", "assembly.")
    assert [f.message for f in problems if f.check.startswith(about) and "encoder" not in f.message] == []


def test_the_whole_slot_has_to_be_in_the_part():
    """The screw goes to both ends of a slot, so there has to be plastic beyond each of them."""

    class Short(SensorBracket):
        foot_length = 14.0  # the slot is 10 mm of travel and a 5 mm hole

    robot = Assembly("robot")
    pan = robot.add(Plate(thickness=inch(0.125), size=(300, 300)), "pan", at=Frame.at(z=60))
    sensor = RangeSensor(component_id="ctre.canrange", sees=250, beam_width=60)
    foot = robot.add(Short(sensor=sensor, height=50, material="PETG"), "foot")
    robot.mount(foot["mount"], pan["top"])
    with pytest.raises(FastenError, match="runs into an edge"):
        fasten(robot, foot["mount"], [pan])
