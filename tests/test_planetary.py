"""MAXPlanetary: ratios, REV's chart, torque limits, and geometry checked against REV's own CAD files.

Numbers marked CAD were measured in REV's STEP files (REV-21-2104, 2106, 2128, 2146), not taken from the code.
"""

import itertools
from dataclasses import replace

import pytest

from frccad.catalog.registry import Component, catalog
from frccad.catalog.schema import ComponentRecord
from frccad.checks.interference import find_overlaps, intended_contacts
from frccad.core import geometry
from frccad.core.assembly import Assembly
from frccad.core.frames import Frame
from frccad.core.interfaces import Hole, HolePattern, check_fit
from frccad.parts.planetary import MaxPlanetary, Rating, Use, best_order, ratios_sold
from frccad.parts.stock import HexShaft
from frccad.units import inch
from frccad.values import MissingDataError

MM = {"unit": "mm", "status": "measured_from_cad"}
DEG = {"unit": "deg", "status": "measured_from_cad"}

# Data asked for in the catalog, measured in REV's STEP files. Used here only where the catalog lacks it.
REV_CAD = {
    "rev.maxplanetary-vortex-input-kit": {
        "values": {"input_stage_length": {"value": 7.0, **MM}},
        "interfaces": {
            "motor_mount": ({"kind": "bolt_circle", "count": 4, "hole": "5.0 mm through"},
                            {"diameter": {"value": 50.8, **MM}, "clocking": {"value": 45, **DEG}}),
            "pilot": ({"kind": "bore"}, {"diameter": {"value": 28.575, **MM}}),
        },
    },
    "rev.maxplanetary-universal-input-v1": {
        "interfaces": {"550_mount": ({}, {"clocking": {"value": 0, **DEG}})},
    },
    "rev.maxplanetary-universal-input-v2": {
        "interfaces": {
            "motor_2in": ({"count": 2}, {"clocking": {"value": 45, **DEG}}),
            "motor_550": ({}, {"clocking": {"value": 0, **DEG}}),
            "side_mount": (
                {},
                {"top_x": {"value": [0, 12.7], **MM}, "bottom_x": {"value": [-12.7, 0], **MM}},
            ),
        },
    },
    "rev.maxplanetary-output-stage": {
        "interfaces": {
            "face_mount": ({}, {"max_screw_depth": {"value": 15.0, **MM}}),
            "side_mount": ({"kind": "hole_row", "count": 3, "hole": "10-32 tapped"},
                           {"max_screw_depth": {"value": 8.6, **MM}}),
        },
    },
    "rev.neo-2-0": {"values": {"pilot_height": {"value": 3.5, **MM}, "wire_exit_angle": {"value": 0, **DEG}}},
    "rev.neo-v1-1": {"values": {"wire_exit_angle": {"value": 135, **DEG}}},
    "rev.neo-550": {"values": {"wire_exit_angle": {"value": 45, **DEG}}},
}  # fmt: skip


def with_extra(record: ComponentRecord, extra: dict) -> ComponentRecord:
    """The record with the extra values filled in where it has none."""
    raw = record.model_dump(mode="json")
    link = {"url": "https://www.revrobotics.com/content/cad/", "retrieved": "2026-12-25"}
    raw["sources"].setdefault("cad_check", link)
    for name, value in extra.get("values", {}).items():
        if raw["values"].get(name, {}).get("value") is None:
            raw["values"][name] = {**value, "source": "cad_check"}
    raw["unknown"] = [u for u in raw["unknown"] if u not in raw["values"]]
    for name, (head, values) in extra.get("interfaces", {}).items():
        found = next((i for i in raw["interfaces"] if i["name"] == name), None)
        if found is None:
            found = {"name": name, "kind": "", "values": {}}
            raw["interfaces"].append(found)
        for k, v in head.items():
            if not found.get(k):
                found[k] = v
        for k, v in values.items():
            found["values"].setdefault(k, {**v, "source": "cad_check"})
    return ComponentRecord.model_validate(raw)


@pytest.fixture
def rev_cad(monkeypatch, tmp_path):
    """The catalog with REV's CAD measurements filled in, and a geometry cache that cannot leak out."""
    monkeypatch.setenv("FRCCAD_CACHE", str(tmp_path))
    geometry.forget()
    for id, extra in REV_CAD.items():
        old = catalog()[id]
        monkeypatch.setitem(catalog(), id, Component(with_extra(old.record, extra), old.file))
    yield
    geometry.forget()


VORTEX, NEO, NEO2, NEO550 = "rev.neo-vortex", "rev.neo-v1-1", "rev.neo-2-0", "rev.neo-550"


# Choosing cartridges ---------------------------------------------------------------------------------------


def test_ratio_and_direction():
    assert ratios_sold() == (2, 3, 4, 5, 9)
    assert MaxPlanetary(motor=NEO, stages=(9, 5, 4)).ratio == 180
    assert MaxPlanetary(motor=NEO, stages=(5, 4)).turns_same_way
    assert not MaxPlanetary(motor=NEO, stages=(2, 5)).turns_same_way
    assert MaxPlanetary(motor=NEO, stages=(2, 2)).turns_same_way  # reversed twice


def test_only_what_rev_sells():
    with pytest.raises(ValueError, match="no 7:1"):
        MaxPlanetary(motor=NEO, stages=(7,))
    with pytest.raises(ValueError, match="at most 3"):
        MaxPlanetary(motor=NEO, stages=(5, 5, 5, 5))
    with pytest.raises(ValueError, match="not a motor"):
        MaxPlanetary(motor="rev.spark-max", stages=(5,))
    with pytest.raises(ValueError, match="no tapped shaft"):
        MaxPlanetary(motor=NEO, stages=(5,), output_shaft=100)


def test_order():
    assert best_order(4, 9, 2, 5) == (2, 9, 5, 4)
    assert MaxPlanetary(motor=NEO, stages=(5, 4)).problems() == ()
    wrong = MaxPlanetary(motor=NEO, stages=(4, 5)).problems()
    assert [p.severity for p in wrong] == ["error"]
    assert "stages=(5, 4)" in wrong[0].fix


@pytest.mark.parametrize(
    ("motor", "stages", "rating"),
    [  # read from the chart in REV's manual, not from the catalog
        (NEO, (5, 4), Rating.ALLOWED),
        (NEO, (9, 9), Rating.NOT_RECOMMENDED),
        (NEO, (9, 5, 4), Rating.NOT_ALLOWED),
        (VORTEX, (9, 5, 4), Rating.NOT_ALLOWED),
        (NEO550, (9, 5, 4), Rating.ALLOWED),
        (NEO550, (9, 9, 4), Rating.NOT_ALLOWED),
        (NEO, (2, 5), Rating.NO_DATA),
        (NEO, (9, 9, 9), Rating.NO_DATA),
    ],
)
def test_revs_chart(motor, stages, rating):
    box = MaxPlanetary(motor=motor, stages=stages)
    assert box.rating()[0] is rating
    severities = {p.severity for p in box.problems()}
    want = {"not_allowed": {"error"}, "allowed": set()}.get(rating.value, {"warning"})
    assert severities == want  # having no data is never a pass


@pytest.mark.parametrize("count", [0, 1, 2, 3])
def test_length_is_what_rev_publishes(count):
    """REV's length table: 1.5, 2, 2.5 and 3 in for none to three cartridges."""
    box = MaxPlanetary(motor=NEO, stages=(3,) * count)
    assert box.length.value == pytest.approx(inch(1.5 + 0.5 * count))
    assert box.overall_length.value == pytest.approx(inch(1.5 + 0.5 * count) + 58.25, abs=0.1)


def test_a_motor_shaft_too_long_for_no_cartridges():
    """REV tells you to cut a NEO's 35 mm shaft for a 1:1 gearbox. A NEO 550's is short enough."""
    assert "cut shorter" in MaxPlanetary(motor=NEO, stages=()).problems()[0].message
    assert MaxPlanetary(motor=NEO2, stages=()).problems()
    assert not MaxPlanetary(motor=NEO550, stages=()).problems()


def test_vortex_gearbox_is_shorter(rev_cad):
    """CAD: its input stage is 7.0 mm thick against 19.05 mm for the universal one."""
    assert MaxPlanetary(motor=VORTEX, stages=(5,)).length.value == pytest.approx(19.05 + 12.7 + 7.0)


def test_screws_are_those_in_revs_guide():
    sizes = [MaxPlanetary(motor=NEO, stages=(3,) * n).screws()[0].size for n in range(4)]
    assert [float(s.split(" x ")[1].split()[0]) for s in sizes] == [1.0 / 2, 1.0, 1.5, 2.0]
    longest = MaxPlanetary(motor=NEO, stages=(3, 3, 3), brake="motor_end", use="climber").screws()[0]
    assert not longest.supplied


def test_mass_adds_up():
    """Kit 261 g + cartridges 138 and 133 g + NEO 425 g."""
    assert MaxPlanetary(motor=NEO, stages=(5, 4)).mass().value == pytest.approx(0.957, abs=0.003)
    shaft = MaxPlanetary(motor=NEO, stages=(5, 4), output_shaft=inch(3)).mass().value
    assert shaft is not None
    assert 0.02 < shaft - 0.957 < 0.05


# Torque and brake ------------------------------------------------------------------------------------------


def test_torque_at_each_stage():
    """0.96 N-m into 9:1 then 5:1. REV: the 9:1 fails at 180 N-m, the 5:1 at 240 and the socket at 250."""
    first, second, socket = MaxPlanetary(motor=NEO, stages=(9, 5)).loads(0.96, safety_factor=2)
    assert (first.torque_nm, first.limit_nm) == (pytest.approx(8.64), pytest.approx(90))
    assert (second.torque_nm, second.limit_nm) == (pytest.approx(43.2), pytest.approx(120))
    assert (socket.torque_nm, socket.limit_nm) == (pytest.approx(43.2), pytest.approx(125))
    box = MaxPlanetary(motor=NEO, stages=(9, 9))
    assert box.motor_torque_limit(safety_factor=2) == pytest.approx(90 / 81)
    assert not all(s.ok for s in box.loads(1.2, safety_factor=2))
    with pytest.raises(ValueError, match="below 1"):
        box.loads(1, safety_factor=0.9)


def test_brake_position_changes_what_it_feels():
    """REV's working limit is 150 in-lb = 16.95 N-m at the brake."""
    front = MaxPlanetary(motor=NEO, stages=(5, 4), brake="motor_end", use="climber")
    back = replace(front, brake="output_end")
    assert front.brake_torque(40) == pytest.approx(2)
    assert back.brake_torque(40) == pytest.approx(40)
    assert back.holding_limit(safety_factor=2) == pytest.approx(16.95)
    # At the motor end the 5:1 stage and the socket set the limit instead: 240 / 2 x 4, 270 / 2 and 250 / 2.
    assert front.holding_limit(safety_factor=2) == pytest.approx(125)
    # The motor must give 80 % of the load to unlock, shared by the ratio in front of the brake.
    assert front.release_torque(40) == pytest.approx(0.8 * 40 / 20)
    assert back.release_torque(10) == pytest.approx(0.8 * 10 / 20)
    assert front.stack == ("brake", 5, 4)
    assert front.ratio == 20
    assert MaxPlanetary(motor=NEO, stages=(5,)).holding_limit(safety_factor=2) == 0


def test_brake_is_refused_where_rev_says_so():
    cases: tuple[tuple[Use | None, str], ...] = (
        ("arm", "error"), ("flywheel", "error"), (None, "unresolved")
    )  # fmt: skip
    for use, severity in cases:
        found = MaxPlanetary(motor=NEO, stages=(5,), brake="motor_end", use=use).problems()
        assert [(p.about, p.severity) for p in found] == [("brake", severity)]
    assert not MaxPlanetary(motor=NEO, stages=(5,), brake="motor_end", use="elevator").problems()


# Geometry --------------------------------------------------------------------------------------------------


def test_face_holes_are_four_uneven_points():
    """CAD of the output stage, looking at its face with the two screw ears top right and bottom left."""
    box = MaxPlanetary(motor=NEO, stages=(5,))
    cad = [(25.4, 0), (-17.96, 17.96), (-25.4, 0), (17.96, -17.96)]
    assert sorted(box.face_points) == [pytest.approx(p, abs=0.01) for p in sorted(cad)]
    face = box.assembly().interface("mount")

    def fits(points) -> bool:
        plate = HolePattern(tuple(points), Hole(5.1, for_fastener="10-32"))
        return check_fit(replace(face, name="plate", spec=plate), face).ok

    # The plate's own face looks back at the gearbox, so there Y runs the other way.
    assert fits((x, -y) for x, y in cad)
    # A plate drilled as the mirror image takes the gearbox only when that is turned 45 degrees.
    wrong = cad
    turns = []
    for step in range(8):
        turns += [45 * step] if fits(wrong) else []
        wrong = [((x - y) / 2**0.5, (x + y) / 2**0.5) for x, y in wrong]
    assert turns == [45, 225]


def world(box, name):
    """Holes of one of the gearbox's patterns, in the gearbox frame, rounded to 0.1 mm."""
    i = box.assembly().interface(name)
    assert isinstance(i.spec, HolePattern)
    at = [i.frame.point((x, y, 0)) for x, y in i.spec.points]
    return sorted(tuple(round(v, 1) + 0.0 for v in p) for p in at)


def test_side_holes_match_cad(rev_cad):
    """Output row 12.7 mm behind the face; input row 12.7 mm from the motor, different for each stage."""
    row = (-12.7, 0.0, 12.7)
    neo = MaxPlanetary(motor=NEO, stages=(5,))
    for side, y in (("top", 25.4), ("bottom", -25.4)):
        assert world(neo, side) == sorted((x, y, z) for x in row for z in (-12.7, -38.1))
    neo2 = MaxPlanetary(motor=NEO2, stages=(5,))
    assert {p[0] for p in world(neo2, "top") if p[2] < -20} == {0.0, 12.7}
    assert {p[0] for p in world(neo2, "bottom") if p[2] < -20} == {-12.7, 0.0}
    vortex = MaxPlanetary(motor=VORTEX, stages=(5,))
    assert world(vortex, "top") == sorted((x, 25.4, -12.7) for x in row)  # no row at the motor end


@pytest.mark.parametrize(
    ("motor", "cad"),
    [  # motor screw holes in REV's input stages, in the gearbox frame
        (NEO, [(-21.14, 14.09), (21.14, -14.09)]),
        (NEO2, [(-17.96, 17.96), (17.96, -17.96)]),
        (NEO550, [(-12.5, 0), (12.5, 0)]),
        (VORTEX, [(17.96, 17.96), (-17.96, 17.96), (-17.96, -17.96), (17.96, -17.96)]),
    ],
)
def test_every_motor_turn_puts_motor_holes_behind_the_input_stages_holes(rev_cad, motor, cad):
    base = MaxPlanetary(motor=motor, stages=(5,))
    for turn in base.motor_turns():
        box = replace(base, motor_turn=turn).assembly()
        node = box.nodes["motor"]
        i = node.item.interface("mount")
        assert isinstance(i.spec, HolePattern)
        holes = [(box.locate(node) @ i.frame).point((x, y, 0)) for x, y in i.spec.points]
        for x, y in cad:
            assert min((h[0] - x) ** 2 + (h[1] - y) ** 2 for h in holes) ** 0.5 < 0.05
    with pytest.raises(ValueError, match="do not line up"):
        replace(base, motor_turn=base.motor_turns()[0] + 10).assembly()


def test_outline_and_overlaps(rev_cad):
    bench = Assembly("bench")
    boxes = [
        MaxPlanetary(motor=VORTEX, stages=(5,), output_shaft=inch(3)),
        MaxPlanetary(motor=NEO, stages=(9, 5), brake="motor_end", use="climber"),
        MaxPlanetary(motor=NEO2, stages=(5, 4, 3)),
        MaxPlanetary(motor=NEO550, stages=(5, 5), output_shaft=inch(2)),
    ]
    for n, box in enumerate(boxes):
        bench.add(box.assembly(), f"g{n}", at=Frame.at(0, 150 * n, 0))
    parts = {p.path: p for p in bench.parts()}
    assert find_overlaps(list(parts.values()), intended=intended_contacts(bench)) == []
    low, high = parts["g1/stage2_9to1"].part.bounds()
    assert [b - a for a, b in zip(low, high, strict=True)] == pytest.approx([61.91, 50.8, 12.7], abs=0.05)
    # The stages touch, with no gaps between them.
    faces = sorted(
        round(p.frame.origin[2] + b[2], 2)
        for path, p in parts.items()
        if path.startswith("g2/") and "motor" not in path
        for b in p.part.bounds()
    )
    ends = [a for a, _ in itertools.groupby(faces)]
    assert ends == pytest.approx([-76.2, -57.15, -44.45, -31.75, -19.05, 0], abs=0.1)


def test_your_own_hex_shaft_plugs_in():
    a = Assembly("roller drive")
    box = a.add(MaxPlanetary(motor=NEO, stages=(4,)).assembly(), "gearbox", at=Frame.identity())
    shaft = a.add(HexShaft(length=150), "shaft")
    a.on_shaft(shaft["axis"], box["output"])
    assert -19.05 < a.locate(shaft).origin[2] < -10  # seated inside the socket, not on the face
    assert a.joins[0].fit().ok


def test_unknown_dimensions_stay_unknown(monkeypatch):
    """A length the catalog lacks is reported, never guessed."""
    id = "rev.maxplanetary-vortex-input-kit"
    raw = catalog()[id].record.model_dump(mode="json")
    raw["values"].pop("input_stage_length", None)
    monkeypatch.setitem(catalog(), id, Component(ComponentRecord.model_validate(raw), catalog()[id].file))
    box = MaxPlanetary(motor=VORTEX, stages=(5,))
    assert not box.length.known
    assert not box.overall_length.known
    with pytest.raises(MissingDataError):
        box.assembly()
