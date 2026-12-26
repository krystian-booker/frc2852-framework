"""Choosing a drive: real parts, exact distances, the easiest to get first, and nothing hidden."""

from __future__ import annotations

import math

import pytest

from frccad.calc.transmission import belt_length, chain_length, gear_center_distance
from frccad.catalog.registry import catalog
from frccad.checks.context import Context
from frccad.checks.findings import run_checks
from frccad.core.assembly import Assembly
from frccad.core.frames import Frame
from frccad.core.interfaces import Shaft
from frccad.parts.stock import HexShaft
from frccad.select.transmission import DriveChoice, DriveOption, select_drive
from frccad.units import inch
from frccad.values import MissingDataError


def choose(**changes) -> DriveChoice:
    job = {"ratio": 2.0, "torque_nm": 3.0, "speed_rpm": 1500, "max_shift": 8.0, "limit": 1000}
    return select_drive((0, 0), (120, 40), **{**job, **changes})


@pytest.fixture(scope="module")
def everything() -> DriveChoice:
    return choose()


def test_revs_own_ratio_plate_is_found():
    """REV's 2:1 RT25 plates put 12T and 24T pulleys 4.7259 in apart with a 56T belt."""
    found = select_drive(
        (0, 0), (inch(4.75), 0), ratio=2, torque_nm=2, speed_rpm=1000, kinds=["belt"], limit=99
    )
    option = next(o for o in found.options if (o.driver.teeth, o.driven.teeth, o.loop_teeth) == (12, 24, 56))
    assert option.center_distance == pytest.approx(inch(4.7259), abs=0.003)
    assert option.shift == pytest.approx(inch(4.7259 - 4.75), abs=0.003)
    assert option.driver.part_number == "REV-21-2201"
    assert option.loop is not None
    assert option.loop.part_number == "REV-21-4056"
    assert (option.rating, option.utilisation) == ("no vendor rating", None)


def test_every_option_closes_exactly_and_is_where_it_says(everything):
    assert {o.kind for o in everything.options} >= {"belt", "chain"}
    asked = math.hypot(120, 40)
    for o in everything.options:
        assert math.hypot(*o.new_driven) == pytest.approx(o.center_distance)
        assert o.new_driven[1] / o.new_driven[0] == pytest.approx(40 / 120)
        assert o.shift == pytest.approx(o.center_distance - asked)
        assert abs(o.shift) <= 8
        assert o.ratio == pytest.approx(2, rel=0.0501)
        assert o.ratio == pytest.approx(o.driven.teeth / o.driver.teeth)
        if o.kind == "belt":
            pitch = math.pi * o.driver.pitch_diameter / o.driver.teeth
            assert belt_length(o.driver.teeth, o.driven.teeth, pitch, o.center_distance) == pytest.approx(
                o.loop_teeth * pitch
            )
        if o.kind == "chain":
            pitch = o.driver.pitch_diameter * math.sin(math.pi / o.driver.teeth)
            links = chain_length(o.driver.teeth, o.driven.teeth, pitch, o.center_distance)
            assert links == pytest.approx(o.loop_teeth, abs=1e-6)
            assert o.loop_teeth % 2 == 0


def test_gears_reverse_and_use_the_spacing_teeth():
    found = select_drive(
        (0, 0), (0, inch(1.8)), ratio=6, torque_nm=1, speed_rpm=5000, driver_bore="8 mm keyed",
        kinds=["gear"], max_shift=0.5, limit=99,
    )  # fmt: skip
    ten = [o for o in found.options if (o.driver.teeth, o.driven.teeth) == (10, 60)]
    assert ten, found.report()
    assert ten[0].center_distance == pytest.approx(inch(1.8))  # a 10T NEO pinion is spaced like a 12T
    assert ten[0].center_distance == pytest.approx(gear_center_distance(12, 60, 20))
    assert ten[0].reverses
    assert ten[0].ratio == 6


def test_direction_can_be_asked_for():
    assert {o.kind for o in choose(reverses=False).options} <= {"belt", "chain"}
    assert {o.kind for o in choose(reverses=True).options} <= {"gear"}


def test_what_is_in_stock_comes_first(everything):
    """The callable decides: give everything rank 5, except one belt drive's three parts."""
    wanted = [o for o in everything.options if o.kind == "belt" and o.overloaded is False][-1]
    have = {(i.component_id, i.part_number) for i in wanted.shopping}
    best = choose(availability=lambda c, p: 0 if (c, p) in have else 5).best
    assert {(i.component_id, i.part_number) for i in best.shopping} <= have
    assert best.availability == 0
    assert everything.best.title != best.title or everything.best.shopping == best.shopping


def test_the_real_inventory_can_be_plugged_in():
    from frccad.inventory import availability

    assert choose(availability=availability, limit=3).options


def test_provisional_rows_are_offered_and_marked(monkeypatch):
    base = catalog()["wcp.htd-5m-belt-15mm"]
    rows = [{**r, "status": "provisional"} for r in base.record.options]
    for name in [
        n for n, c in catalog().items() if c.category == "belt" and n != base.id and "rating" not in n
    ]:
        monkeypatch.delitem(catalog(), name)
    changed = type(base)(**{**vars(base), "record": base.record.model_copy(update={"options": rows})})
    monkeypatch.setitem(catalog(), base.id, changed)
    found = choose(kinds=["belt"])
    assert found.options
    assert all(o.provisional for o in found.options)
    assert "PROVISIONAL" in str(found.best)
    assert "PROVISIONAL" in found.report()


def test_the_load_is_compared_with_the_rating(everything):
    chain = next(o for o in everything.options if o.kind == "chain" and o.utilisation)
    pull = 2 * 3000 / chain.driver.pitch_diameter
    assert chain.pull == pytest.approx(pull)
    tripled = choose(torque_nm=9)
    same = next(o for o in tripled.options if o.title == chain.title and o.driver == chain.driver)
    assert chain.utilisation is not None
    assert same.utilisation == pytest.approx(3 * chain.utilisation)
    over = [o for o in choose(torque_nm=60).options if (o.utilisation or 0) > 1]
    assert over
    assert all("times the rating" in " ".join(o.problems) for o in over)


def test_the_room_there_is_limits_the_choice(everything):
    small = choose(max_driven_diameter=60)
    assert 0 < len(small.options) < len(everything.options)
    assert all(o.diameters[1] <= 60 for o in small.options)
    assert small.rejected["a wheel is too large for the space"] > 0


def test_an_empty_answer_says_why():
    nothing = choose(max_shift=0.0001)
    assert not nothing.options
    with pytest.raises(LookupError, match="larger max_shift"):
        _ = nothing.best
    with pytest.raises(MissingDataError):
        choose(driver_bore="SplineXL")
    with pytest.raises(ValueError, match="use belt, chain or gear"):
        choose(kinds=["rope"])


def test_bores_match_both_shafts():
    found = choose(driver_bore="8 mm SplineXS", kinds=["belt", "chain"])
    assert found.options
    for o in found.options:
        assert "spline" in o.driver.bore.lower()
        assert "hex" in o.driven.bore.lower() or o.driven.adapter is not None


def build(o: DriveOption) -> Assembly:
    """Two shafts where the option wants them, and its real parts on them."""
    a, wheels = Assembly("option"), []
    for i, (wheel, at) in enumerate(((o.driver, (0.0, 0.0)), (o.driven, o.new_driven))):
        part = wheel.part()
        shaft = a.add(HexShaft(length=80), f"shaft{i}", at=Frame.at(*at, 0))
        node = a.add(part, f"wheel{i}")
        teeth = part.interface("pitch")
        assert isinstance(teeth.spec, Shaft)
        a.on_shaft(node["bore"], shaft["axis"], at=40 - teeth.frame.origin[2] - teeth.spec.length / 2)
        wheels.append(node)
    o.connect(a, *wheels)
    return a


@pytest.mark.parametrize(("kind", "distance"), [("belt", 120), ("chain", 120), ("gear", 50)])
def test_the_best_options_pass_the_checks_when_built(kind, distance):
    import frccad.checks.power  # noqa: F401

    found = select_drive(
        (0, 0), (0, distance), ratio=2, torque_nm=3, speed_rpm=1500, kinds=[kind], max_shift=12, limit=1000
    )
    plain = [o for o in found.options if o.driver.adapter is None and o.driven.adapter is None]
    assert plain, found.why()
    for option in plain[:2]:
        report = run_checks(Context(build(option)), only=["power"])
        ran = {
            "belt": ("power.belt-length", "power.belt-match"),
            "chain": ("power.chain-length", "power.belt-match"),
            "gear": ("power.gear-spacing",),
        }[kind]
        for check in (*ran, "power.bore-fit"):
            result = next(r for r in report.results if r.id == check)
            assert result.outcome == "pass", (option.title, result.findings)
