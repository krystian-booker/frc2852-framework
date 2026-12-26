"""Roller assemblies: what is on the shaft and where, the holes in the plates, and the drive."""

import math

import pytest

from frccad.checks.suite import validate
from frccad.core.assembly import Assembly, Joint, Node
from frccad.core.frames import Frame
from frccad.core.part import Part
from frccad.generators.drives import flange_thickness
from frccad.generators.rollers import END_ROOM, Drum, RollerDrive, hang, plan_drive, roller
from frccad.parts.stock import Plate, RectTube
from frccad.parts.wheels import Wheel, WheelHub, find_wheels
from frccad.units import inch

GAP = inch(14)
FLANGE = 1.59  # mm, REV-21-1915's drawing
QUARTER = inch(0.25)


def soft() -> Wheel:
    """A 2 in compliant wheel, 1/2 in wide, with its own 1/2 in hex bore."""
    return next(w for w in find_wheels(kind="compliant", bore="1/2 in hex") if w.label == "REV-21-2029-PK4")


def errors(a: Assembly) -> list[str]:
    return [f.message for f in validate(a).findings() if f.severity.value == "error"]


def plates(a: Assembly, gap: float = GAP, thick: float = QUARTER) -> tuple[Node, Node]:
    def side(name: str) -> Plate:
        return Plate(thickness=thick, size=(420, 400), material="polycarbonate", name=f"{name} plate")

    low = a.add(side("left"), "left", at=Frame.at(z=-thick))
    return low, a.add(side("right"), "right", at=Frame.at(z=gap))


def test_the_stack_between_the_bearings_fills_the_gap_except_for_the_play() -> None:
    unit = roller(gap=GAP, carries=[soft(), Drum(length=80), soft()], play=0.5)
    along = 0.0
    for name, node in unit.nodes.items():
        if name.startswith(("spacer", "wheel")):
            along += node.item.length  # type: ignore[union-attr]
    assert along + 80 == pytest.approx(GAP - 2 * FLANGE - 0.5, abs=0.01)


def test_wheels_go_where_they_are_asked_to() -> None:
    unit = roller(gap=GAP, carries=[soft(), soft()], at=[50, 220])
    for name, middle in (("wheel1", 50), ("wheel2", 220)):
        assert unit.locate(unit.nodes[name]).origin[2] + inch(0.5) / 2 == pytest.approx(middle)


def test_wheels_are_spread_from_plate_to_plate_with_equal_gaps() -> None:
    unit = roller(gap=GAP, carries=[soft()] * 4)
    starts = [unit.locate(unit.nodes[f"wheel{i}"]).origin[2] for i in range(1, 5)]
    assert starts[0] == pytest.approx(FLANGE + 3)
    assert starts[3] + 12.7 == pytest.approx(GAP - FLANGE - 3)
    assert starts[1] - starts[0] == pytest.approx(starts[3] - starts[2])


def test_a_maxspline_wheel_gets_a_hub_in_each_side() -> None:
    wide = next(w for w in find_wheels(kind="compliant") if w.label == "REV-21-2452")
    unit = roller(gap=GAP, carries=[wide])
    hubs = [n for n in unit.nodes.values() if isinstance(n.item, WheelHub)]
    assert hubs
    z = [unit.locate(h).origin[2] for h in hubs]
    ends = [a + h.item.length for a, h in zip(z, hubs, strict=True)]  # type: ignore[union-attr]
    start = unit.locate(unit.nodes["wheel1"]).origin[2]
    assert min(z) == pytest.approx(start)
    assert max(ends) == pytest.approx(start + wide.length)


@pytest.mark.parametrize(
    ("options", "message"),
    [
        ({"carries": []}, "at least one"),
        ({"carries": [soft()] * 30}, "has room for"),
        ({"carries": [soft(), soft()], "at": [50, 55]}, "overlap by 7.7 mm"),
        ({"carries": [soft(), soft()], "at": [50, 63.2]}, "0.50 mm thick"),
        ({"carries": [soft()], "at": [5]}, "clear the bearings"),
        ({"carries": [soft()], "at": [50, 90]}, "2 positions for 1"),
    ],
)
def test_what_does_not_fit_is_refused(options, message) -> None:
    with pytest.raises(ValueError, match=message):
        roller(gap=GAP, **options)


def test_a_hung_roller_passes_and_its_bearing_holes_face_each_other() -> None:
    a = Assembly("idle roller")
    low, high = plates(a)
    r = a.add(roller(gap=GAP, carries=[Drum(length=inch(13))]), "front")
    hang(a, r, low["top"].shifted(x=30, y=-20), high["bottom"])
    holes = []
    for node in (low, high):
        assert isinstance(node.item, Plate)
        (hole,) = node.item.holes
        holes.append((a.locate(node) @ node.item.faces()[hole.face]).point((hole.x, hole.y, 0)))
        assert hole.hole.diameter == pytest.approx(inch(1.125), abs=0.01)
    assert holes[0][:2] == pytest.approx((30, -20))
    assert holes[1][:2] == pytest.approx((30, -20))
    assert [e for e in errors(a) if "turn" not in e] == []  # it has no motor, and says so
    assert any("no motor turns" in e for e in errors(a))


def test_a_gap_that_is_not_the_rollers_is_refused() -> None:
    a = Assembly("wrong gap")
    low, high = plates(a, gap=GAP + 2)
    r = a.add(roller(gap=GAP, carries=[soft()]), "front")
    with pytest.raises(ValueError, match=r"made for a gap of 355\.60 mm"):
        hang(a, r, low["top"], high["bottom"])


def test_side_members_can_be_tube() -> None:
    """1x2 tube on its side: the bearing sits in the inner wall, and the shaft goes on through the outer."""
    a, deep = Assembly("tube frame"), inch(1)
    left = a.add(
        RectTube(length=300, width=deep, height=inch(2), name="left rail"), "left", at=Frame.identity()
    )
    face = a.locate(left) @ left["left"].frame
    right = a.add(RectTube(length=300, width=deep, height=inch(2), name="right rail"), "right")
    a.mount(right["right"], left["left"], gap=GAP, contact="clear")
    r = a.add(roller(gap=GAP, plate=deep, carries=[soft(), soft()]), "front")
    hang(a, r, left["left"].shifted(x=150), right["right"])
    assert (a.locate(r).origin[1] - face.origin[1]) == pytest.approx(0)
    clashes = [e for e in errors(a) if "share space" in e or "bore" in e or "slide" in e]
    assert clashes == []


# The drive ------------------------------------------------------------------------------------------------


def powered(drive: RollerDrive, *, joint: bool = False) -> tuple[Assembly, Node]:
    a = Assembly("powered roller")
    if joint:
        base = a.add(Plate(thickness=5, size=(40, 40), name="base"), "base", at=Frame.at(z=-60))
        low = a.add(Plate(thickness=QUARTER, size=(420, 400), name="left plate"), "left")
        a.mount(low["bottom"], base["top"], gap=30, joint=Joint("pivot", "revolute", 0, 90), contact="clear")
        high = a.add(Plate(thickness=QUARTER, size=(420, 400), name="right plate"), "right")
        a.mount(high["bottom"], low["top"], gap=GAP, contact="clear")
    else:
        low, high = plates(a)
    r = a.add(roller(gap=GAP, carries=[soft(), Drum(length=80), soft()], outboard=drive.width), "front")
    hang(a, r, low["top"].shifted(x=20, y=-10), high["bottom"])
    drive.install(a, r, high["bottom"])
    return a, r


@pytest.mark.parametrize(
    ("motor_at", "ratio", "kind"), [((-100, 60), 1, "belt"), ((90, 0), 1.5, "belt"), ((0, 120), 2, "chain")]
)
def test_a_powered_roller_has_no_errors(motor_at, ratio, kind) -> None:
    drive = plan_drive(
        speed_rpm=1000, torque_nm=1.2, motor_at=motor_at, ratio=ratio, kinds=[kind], current_limit_a=40
    )
    a, _ = powered(drive)
    assert errors(a) == []
    middles = []
    for name in ("drive_driver", "drive_driven"):
        node = a.nodes[name]
        assert isinstance(node.item, Part)
        middles.append(a.locate(node).point((0, 0, node.item.length / 2)))  # type: ignore[attr-defined]
    assert middles[0][2] == pytest.approx(middles[1][2])
    closer = 0.533 if kind == "chain" else 0  # halfway between too tight and too loose
    assert math.dist(middles[0], middles[1]) == pytest.approx(drive.link.center_distance - closer, abs=1e-3)
    assert math.dist(motor_at, drive.motor_at) <= 6 + 1e-6


def test_the_current_limit_is_cut_to_what_the_belt_survives_in_a_jam() -> None:
    job = {"speed_rpm": 1000, "torque_nm": 1.2, "motor_at": (90, 0), "ratio": 1.5, "kinds": ["belt"]}
    drive = plan_drive(**job, motors=["rev.neo-vortex"])
    assert drive.link.utilisation is not None
    assert drive.link.utilisation <= 1
    assert drive.gearbox.current_limit_a < 80
    with pytest.raises(LookupError, match=r"no gearbox and belt .* do this together\. The nearest is"):
        plan_drive(**{**job, "torque_nm": 12})


def test_without_the_outer_plate_the_gearbox_shaft_is_reported() -> None:
    drive = plan_drive(speed_rpm=1000, torque_nm=1.2, motor_at=(-100, 60))
    a, _ = powered(drive)
    a.joins = [j for j in a.joins if a.nodes["drive_bearing"] not in (j.moving.node, j.fixed.node)]
    del a.nodes["drive_bearing"]
    assert any("is held by 1 fixed bearing" in e for e in errors(a))


def test_the_whole_drive_follows_a_plate_that_swings() -> None:
    a, _ = powered(plan_drive(speed_rpm=1000, torque_nm=1.2, motor_at=(-100, 60)), joint=True)
    turned = Frame.identity().turned(90)
    home = {p.path: p.frame for p in a.parts()}
    for p in a.parts({"pivot": 90}):
        if p.path != "base":
            assert p.frame.origin == pytest.approx(turned.point(home[p.path].origin), abs=1e-6), p.path


def test_a_roller_without_room_for_the_drive_is_refused() -> None:
    drive = plan_drive(speed_rpm=1000, torque_nm=1.2, motor_at=(-100, 60))
    a = Assembly("short shaft")
    low, high = plates(a)
    r = a.add(roller(gap=GAP, carries=[soft()]), "front")
    hang(a, r, low["top"], high["bottom"])
    with pytest.raises(ValueError, match="outboard="):
        drive.install(a, r, high["bottom"])


def test_the_planned_drive_reaches_the_speed_that_was_asked_for() -> None:
    drive = plan_drive(speed_rpm=1000, torque_nm=1.2, motor_at=(90, 0), ratio=1.5)
    assert drive.driven_rpm(1.2) >= 1000 * (1.5 / drive.link.ratio) * 0.999
    assert drive.driven_rpm(0.1) > drive.driven_rpm(1.2)


def test_speed_at_the_surface() -> None:
    unit = roller(gap=GAP, carries=[soft(), Drum(length=80)])
    fast, slow = unit.surface_speeds_m_s(1200)
    assert fast == pytest.approx(math.pi * 0.0508 * 20)  # 2 in wheel, 20 turns a second
    assert slow == pytest.approx(math.pi * 0.03175 * 20)  # 1-1/4 in tube
    assert unit.rpm_for(fast) == pytest.approx(1200)


def test_a_drum_may_be_just_as_long_as_the_gap_allows() -> None:
    """Its length comes out of a subtraction, so it can be a hair over."""
    for gap in (596.0, 600.1, 634.1):
        long = gap - 2 * (flange_thickness() + END_ROOM)
        assert roller(gap=gap, carries=[Drum(length=long)]).touch_diameters
    with pytest.raises(ValueError, match="room for"):
        roller(gap=596.0, carries=[Drum(length=596.0 - 2 * (flange_thickness() + END_ROOM) + 0.1)])
