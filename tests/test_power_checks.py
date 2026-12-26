"""The power checks: a good drive passes all of them, and each planted fault is caught by the right one.

In the good drive a NEO 2.0 turns a belt, the belt turns shaft s1, a chain turns s2, and a gear pair turns s3.
Two plates hold everything, with a flanged bearing for each shaft in each plate, flanges on the inside.
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import replace

import pytest

import frccad.checks.performance
import frccad.checks.power  # noqa: F401 - registers the checks
from frccad.calc.shafts import PartLoad, ShaftDuty, declare
from frccad.calc.transmission import (
    Adjuster,
    Wheel,
    belt_center_distance,
    chain_center_distance,
    fit_loop,
    gear_center_distance,
)
from frccad.catalog.registry import catalog
from frccad.checks.context import Context
from frccad.checks.findings import CheckResult, Report, Severity, run_checks
from frccad.checks.interference import find_overlaps, intended_contacts
from frccad.checks.power import PowerModel
from frccad.core.assembly import Assembly, Contact, Node
from frccad.core.frames import Frame
from frccad.core.part import Part
from frccad.generators import elevator as elevators
from frccad.parts.bearings import Bearing, half_hex_bearing
from frccad.parts.belts import Belt, belt_around
from frccad.parts.chain import Chain, chain_around
from frccad.parts.collars import Collar, Spacer
from frccad.parts.fasteners import RetainingRing, Screw, Washer
from frccad.parts.gears import Gear, mesh_gears
from frccad.parts.motors import motor
from frccad.parts.planetary import MaxPlanetary
from frccad.parts.pulleys import Pulley
from frccad.parts.rollers import RollerHub, RollerTube
from frccad.parts.sprockets import Sprocket
from frccad.parts.stock import HexShaft, Plate, TappedEnd, TurnedEnd
from frccad.select.fasteners import choose_rivet
from frccad.units import inch

CHECKS = [
    f"power.{name}"
    for name in (
        "belt-path", "coplanar", "belt-length", "chain-length", "wrap", "belt-match", "gear-spacing",
        "shaft-support", "bore-fit", "retention", "torque-path",
    )
]  # fmt: skip
HEX = "1/2 in hex"
APART = 110.0  # mm between the inside faces of the plates
THICK = inch(0.25)
BELOW = 20.0  # mm of shaft under the inside face of the lower plate, and above the upper one


def collar() -> Collar:
    return Collar(component_id="rev.half-hex-shaft-collar", part_number="REV-21-2900-PK4")


def flange_height(bearing: Bearing) -> float:
    return bearing.width - bearing.interface("mount").frame.origin[2]


class Frames:
    """Two plates facing each other, and what the tests put between them."""

    def __init__(self, name: str = "drive") -> None:
        self.a = Assembly(name)
        self.low = self.a.add(Plate(thickness=THICK, size=(700, 400)), "low", at=Frame.at(z=-THICK))
        self.high = self.a.add(Plate(thickness=THICK, size=(700, 400)), "high", at=Frame.at(z=APART))

    def shaft(
        self, name: str, x: float, y: float, *, bearing: Bearing | None = None, ends: str = "ab",
        joined: bool = True, backwards: str = "", below: float = BELOW, **stock,
    ) -> Node:  # fmt: skip
        """A shaft through both plates. ``ends`` says which bearings exist: a is low, b is high."""
        s = self.a.add(HexShaft(length=APART + 2 * below, **stock), name, at=Frame.at(x, y, -below))
        for end, plate, face in (("a", self.low, "top"), ("b", self.high, "bottom")):
            if end not in ends:
                continue
            part = bearing or half_hex_bearing()
            inside, out = below + (0 if end == "a" else APART), flange_height(part)
            b = self.a.add(part, name + end)
            up = end == "a"
            if end in backwards:  # flange in the hole's far side: the body is between the plates
                up = not up
                inside += -THICK if end == "a" else THICK
            self.a.on_shaft(
                b["bore"], s["axis"], at=inside + (out - part.width) * (1 if up else -1), flip=not up
            )
            if end not in backwards:
                plate.item.drill(face, *_spot(plate, face, x, y), part.housing_hole(), reason="bearing")  # type: ignore[union-attr]
            if joined:
                outer = {"top": "bottom", "bottom": "top"}[face] if end in backwards else face
                self.a.mount(b["mount"], plate[outer].shifted(*_spot(plate, outer, x, y)))
        return s

    def stack(self, shaft: Node, start: float, parts: Sequence[Part | Node], names: str) -> float:
        """Put parts end to end on a shaft, ``start`` mm above the lower plate. Returns where they stop."""
        for name, part in zip(names.split(), parts, strict=True):
            node = part if isinstance(part, Node) else self.a.add(part, name)
            assert isinstance(node.item, Part)
            self.a.on_shaft(node["bore"], shaft["axis"], at=BELOW + start)
            start += node.item.interface("bore").spec.length  # type: ignore[union-attr]
        return start


def _spot(plate: Node, face: str, x: float, y: float) -> tuple[float, float]:
    assert plate.fixed_at is not None
    here = (plate.fixed_at @ plate[face].frame).inverse().point((x, y, 0))
    return here[0], here[1]


def drive(
    *, belt_off: float = 0.0, chain_off: float = 0.0, gear_off: float = 0.0, slide: float = 0.0,
    gear_slide: float = 0.0, motor_teeth: int = 24, motor_bore: str = "8 mm SplineXS", s1: dict | None = None,
    low_collar: bool = True, high_collar: bool = True, third_bearing: bool = False, chain: bool = True,
    belt: str = "wcp.htd-5m-belt-15mm", belt_teeth: int = 90, load: bool = True, pinned: bool = True,
    narrow: bool = False,
) -> Assembly:  # fmt: skip
    """The good drive. Every argument plants one fault; ``_off`` is mm added to a centre distance."""
    f = Frames()
    a = f.a
    x1 = belt_center_distance(motor_teeth, 36, 90, 5) + belt_off
    y2 = chain_center_distance(16, 24, 60, inch(0.25)) + chain_off
    x3 = x1 + gear_center_distance(38, 42, 20) + gear_off
    rise = flange_height(half_hex_bearing())
    first = rise + collar().length

    neo = a.add(motor("rev.neo-2-0"), "motor")
    a.mount(neo["mount"], f.low["bottom"])
    f.low.item.drill("top", 0, 0, 25, reason="motor boss and pulley")  # type: ignore[union-attr]
    p1 = a.add(
        Pulley(component_id="wcp.htd-5m-pulley", teeth=motor_teeth, bore=motor_bore, belt_width=15),
        "p1", tags={"retained: a pin"} if pinned else None,
    )  # fmt: skip
    a.on_shaft(p1["bore"], neo["output"], at=THICK + first - 0.4 + slide)  # 0.4 lower, to fit the shaft

    one = f.shaft("s1", x1, 0, **(s1 or {}))
    p2 = Pulley(component_id="wcp.htd-5m-pulley", teeth=36, bore=HEX, belt_width=9 if narrow else 15)
    k1 = Sprocket(component_id="rev.25-sprocket", part_number="REV-21-2016")
    top = f.stack(one, rise, [collar()], "s1_low") if low_collar else first
    row = f.stack(one, top, [p2], "p2")
    f.stack(one, row, [k1, collar()], "k1 s1_mid")
    two = f.shaft("s2", x1, y2)
    k2 = Sprocket(component_id="rev.25-sprocket", teeth=24, bore=HEX)
    g1 = Gear(component_id="rev.20dp-gear-half-hex", teeth=38, bore=HEX)
    f.stack(two, rise, [collar()], "s2_low")
    teeth = f.stack(two, row, [k2], "k2")
    f.stack(two, teeth, [g1, collar()], "g1 s2_mid")
    f.stack(two, row - collar().length, [collar()], "s2_under")
    three = f.shaft("s3", x3, y2)
    g2 = Gear(component_id="rev.20dp-gear-half-hex", teeth=42, bore=HEX)
    f.stack(three, rise, [collar()], "s3_low")
    f.stack(three, teeth + gear_slide - collar().length, [collar(), g2, collar()], "s3_under g2 s3_mid")
    for name, shaft in (("s1", one), ("s2", two), ("s3", three)):
        if high_collar or name != "s1":
            f.stack(shaft, APART - rise - collar().length, [collar()], f"{name}_high")
    if third_bearing:
        extra = a.add(half_hex_bearing(), "extra")
        a.on_shaft(extra["bore"], one["axis"], at=BELOW + 80)
        a.mount(extra["mount"], f.high["bottom"])

    belt_around(a, belt, teeth=belt_teeth, on=[p1, a.nodes["p2"]])
    if chain:
        chain_around(a, "ansi.25-chain", links=60, on=[a.nodes["k1"], a.nodes["k2"]])
    mesh_gears(a, a.nodes["g1"], a.nodes["g2"])
    a.nodes["g2"].tags = frozenset({"load"} if load else ())
    return a


def run(a: Assembly) -> dict[str, CheckResult]:
    """Only the checks of frccad.checks.power: other modules may add their own power checks."""
    return {r.id: r for r in run_checks(Context(a), only=list(CHECKS)).results if r.id in CHECKS}


def severe(results: dict[str, CheckResult]) -> set[str]:
    """Checks that found an error."""
    return {k for k, r in results.items() if any(f.severity is Severity.ERROR for f in r.findings)}


def text(result: CheckResult) -> str:
    return " | ".join(f"{f.severity}: {f.message} -> {f.fix}" for f in result.findings)


# The good drive -------------------------------------------------------------------------------------------


def test_the_good_drive_passes_every_check_and_everything_was_looked_at():
    results = run(drive())
    for r in results.values():
        assert r.examined > 0, r.id
        assert {f.severity for f in r.findings} <= {Severity.UNRESOLVED}, text(r)
    # What is left open is what the suppliers do not say, and never a pass.
    open_questions = [k for k, r in results.items() if r.findings]
    assert set(open_questions) <= {"power.coplanar"}


def test_the_good_drive_is_real_geometry():
    a = drive()
    parts = [p for p in a.parts() if p.path != "low"]  # the motor's screw holes are not drilled here
    hits = find_overlaps(parts, intended=intended_contacts(a))
    assert {h.intended for h in hits} == {"mesh"}, [h for h in hits if not h.intended]


def test_the_same_drive_inside_a_robot_gives_the_same_answers():
    robot = Assembly("robot")
    robot.add(drive(), "intake", at=Frame.at(100, 50, 30).turned(40))
    assert severe(run(robot)) == set()
    robot = Assembly("robot")
    robot.add(drive(high_collar=False), "intake", at=Frame.at(100, 50, 30).turned(40))
    results = run(robot)
    assert severe(results) == {"power.retention"}
    assert "intake/s1" in text(results["power.retention"])


# One fault each -------------------------------------------------------------------------------------------


@pytest.mark.parametrize(
    ("fault", "check", "says"),
    [
        ({"slide": 3.0}, "power.coplanar", "out of line"),
        ({"belt_off": 1.0}, "power.belt-length", "belt is too short"),
        ({"belt_off": -1.0}, "power.belt-length", "belt is too long"),
        ({"chain_off": 2.0}, "power.chain-length", "chain is too short"),
        ({"chain_off": -4.0}, "power.chain-length", "chain is too long"),
        ({"gear_off": -0.5}, "power.gear-spacing", "too close"),
        ({"gear_off": 0.5}, "power.gear-spacing", "too far apart"),
        ({"gear_slide": -6.0}, "power.gear-spacing", "share only"),
        ({"s1": {"ends": "a"}}, "power.shaft-support", "1 fixed bearing"),
        ({"s1": {"joined": False}}, "power.shaft-support", "not joined to a plate"),
        ({"high_collar": False}, "power.retention", "which takes it out of s1a"),
        ({"motor_teeth": 18, "motor_bore": "8 mm keyed"}, "power.bore-fit", "p1 does not fit motor"),
        ({"chain": False}, "power.torque-path", "does not turn any load"),
        ({"narrow": True}, "power.belt-match", "has only"),
    ],
)
def test_a_planted_fault_is_an_error_in_its_own_check(fault, check, says):
    results = run(drive(**fault))
    assert says in text(results[check])
    assert check in severe(results)
    related = {
        "power.bore-fit": {"power.torque-path"},  # a pulley that does not fit does not turn either
        "power.shaft-support": {"power.retention"},  # and a missing bearing no longer stops the shaft
        "power.belt-match": {"power.coplanar"},  # the middle of the narrow pulley is in another place
    }
    assert severe(results) <= {check} | related.get(check, set()), {k: text(r) for k, r in results.items()}


def test_a_shaft_that_can_slide_a_little_is_a_warning():
    """Without its lowest collar the shaft drops until the pulley rests on the bearing, one collar lower."""
    result = run(drive(low_collar=False))["power.retention"]
    assert result.outcome == "warn"
    assert "s1 can slide 6.35 mm" in text(result)


def test_the_fix_gives_the_right_distance():
    exact = belt_center_distance(24, 36, 90, 5)
    fix = text(run(drive(belt_off=1.0))["power.belt-length"])
    assert f"{exact:.2f} mm" in fix
    assert f"{exact + 1:.2f} mm" in fix


def test_small_errors_that_a_real_drive_has_are_allowed():
    assert severe(run(drive(belt_off=-0.3, chain_off=0.3, gear_off=0.05, slide=0.4))) == set()


@pytest.mark.parametrize(("extra", "outcome"), [(0.018, "pass"), (0.020, "fail"), (-0.060, "pass")])
def test_a_chain_at_the_guides_own_number_passes(extra: float, outcome: str) -> None:
    """docs/guides/designing.md says to add 0.018 in to the exact distance, and so it must not fail here."""
    assert run(drive(chain_off=inch(extra)))["power.chain-length"].outcome == outcome


def bearings_of(a: Assembly) -> Report:
    """What both bearing checks and the strength check say once somebody gives the loads on shaft s1."""
    pull = PartLoad("p2", force=(40, 0, 0))
    declare(a, ShaftDuty(shaft="s1", speed_rpm=1000, loads=(pull,), max_deflection_mm=1.0))
    names = ["power.shaft-support", "performance.shaft-support", "performance.shaft-strength"]
    return run_checks(Context(a), only=names)


@pytest.mark.parametrize(
    ("fault", "severity", "again"),
    [
        ({"s1": {"ends": "a"}}, Severity.ERROR, ["performance.shaft-strength", "performance.shaft-support"]),
        ({"third_bearing": True}, Severity.WARNING, ["performance.shaft-support"]),
    ],
)
def test_the_wrong_number_of_bearings_is_reported_once(fault, severity, again):
    report = bearings_of(drive(**fault))
    [found] = [f for f in report.findings() if f.severity is not Severity.INFO]
    assert (found.check, found.severity, found.parts[0]) == ("power.shaft-support", severity, "s1")
    assert [f.check for f in report.repeats()] == again


def test_a_bearing_that_only_one_check_counts_is_still_reported():
    """The third bearing is on the shaft but in no plate, so power.shaft-support does not count it."""
    a = drive()
    a.on_shaft(a.add(half_hex_bearing(), "extra")["bore"], a.nodes["s1"]["axis"], at=BELOW + 80)
    [found] = [f for f in bearings_of(a).findings() if f.severity is not Severity.INFO]
    assert found.check == "performance.shaft-support"
    assert "extra" in found.parts


def test_a_belt_length_that_is_not_sold():
    a = drive()
    belt = a.nodes["belt"].item
    assert isinstance(belt, Belt)
    a.nodes["belt"].item = Belt(component_id=belt.component_id, teeth=91, wheels=belt.wheels)
    result = run(a)["power.belt-length"]
    assert "not sold with 91 teeth" in text(result)
    assert "90" in text(result)


def test_an_odd_chain_cannot_be_closed():
    a = drive()
    chain = a.nodes["chain"].item
    assert isinstance(chain, Chain)
    a.nodes["chain"].item = Chain(component_id=chain.component_id, links=61, wheels=chain.wheels)
    result = run(a)["power.chain-length"]
    assert "61 links cannot be joined" in text(result)
    assert "60 or 62" in text(result)


def test_an_rt25_belt_does_not_run_on_htd_pulleys():
    results = run(drive(belt="rev.rt25-belt", belt_teeth=72))
    assert "rt25" in text(results["power.belt-match"]).lower()
    assert "power.belt-match" in severe(results)
    assert "power.torque-path" in severe(results)


def test_a_small_pulley_has_too_few_teeth_in_the_belt():
    result = run(drive(motor_teeth=12))["power.wrap"]
    assert "p1: 5 teeth" in text(result)
    assert result.outcome == "warn"


def shafts(*wheels: tuple[Part, float, float], size: float = inch(0.5)) -> tuple[Assembly, list[Node]]:
    """Each wheel on a shaft of its own."""
    a, nodes = Assembly("wheels"), []
    for i, (wheel, x, y) in enumerate(wheels):
        s = a.add(HexShaft(length=60, across_flats=size), f"shaft{i}", at=Frame.at(x, y, 0))
        nodes.append(a.add(wheel, f"wheel{i}"))
        a.on_shaft(nodes[-1]["bore"], s["axis"], at=20)
    return a, nodes


def pulley(teeth: int) -> Pulley:
    return Pulley(component_id="wcp.htd-5m-pulley", teeth=teeth, bore=HEX, belt_width=9)


def test_a_belt_through_a_pulley_is_found_in_a_design_that_has_one():
    """Two motors 100 mm either side of a flywheel. The flywheel is moved after the belt was put on.

    Its pitch radius is 36 x 5 / 2 pi = 28.65 mm, those of the small ones 14.32 mm: with the shafts in one
    line the lower run would cut 14.32 mm into it.
    """
    a, nodes = shafts((pulley(18), -100, 0), (pulley(36), 0, 30), (pulley(18), 100, 0))
    belt_around(a, "wcp.htd-5m-belt-9mm", teeth=100, on=nodes, any_length=True)
    assert run(a)["power.belt-path"].outcome == "pass"
    a.nodes["shaft1"].fixed_at = Frame.at(0, 0, 0)
    results = run(a)
    [found] = results["power.belt-path"].findings
    assert found.severity is Severity.ERROR
    assert "14.32 mm into wheel" in found.message
    assert "2 is wheel1" in found.message
    for check in ("power.coplanar", "power.belt-length", "power.wrap"):
        assert results[check].outcome == "unresolved"

    # They wait for the route, so a list of what to do has the belt in it once.
    report = run_checks(Context(a), only=list(CHECKS))
    assert [f.check for f in report.findings() if "belt" in "".join(f.parts)] == ["power.belt-path"]
    alone = run_checks(Context(a), only=["power.belt-length"]).findings()
    assert [f.severity for f in alone] == [Severity.UNRESOLVED]


@pytest.mark.parametrize(("gap", "outcome"), [(4.0, "pass"), (2.6, "pass"), (2.2, "fail")])
def test_belt_teeth_need_room_beside_a_wheel_they_pass(gap, outcome):
    """Three equal pulleys. The middle one is ``gap`` higher, so it is that far above the lower run.

    An HTD 5M belt is 3.81 mm thick and its back is 3.96 / 2 - 0.5715 mm outside the pitch line, says Gates,
    so its teeth reach 2.40 mm inside it.
    """
    a, nodes = shafts((pulley(18), -100, 0), (pulley(18), 0, gap), (pulley(18), 100, 0))
    belt_around(a, "wcp.htd-5m-belt-9mm", teeth=100, on=nodes, any_length=True)
    result = run(a)["power.belt-path"]
    assert result.outcome == outcome, text(result)
    assert not result.findings or result.findings[0].measured == pytest.approx(gap)


def test_an_idler_may_not_press_one_run_onto_the_other():
    """A 91T belt with a bearing at y = 0.44 bends the belt down to -15.25. The lower run is at -19.10."""
    bearing = Bearing(component_id="rev.bearing", part_number="REV-21-1915-PK4")
    a, (p, idler, q) = shafts((pulley(24), 0, 0), (bearing, 80, 0.4386), (pulley(24), 160, 0))
    belt_around(
        a, "wcp.htd-5m-belt-9mm", teeth=91, on=[p, idler["seat"], q], outside=[idler["seat"]], any_length=True
    )
    [found] = run(a)["power.belt-path"].findings
    assert "the part of itself on wheel1" in found.message
    assert found.measured == pytest.approx(19.10 - 15.25, abs=0.01)
    assert found.limit == pytest.approx(2 * 2.40, abs=0.01)  # teeth face teeth


@pytest.mark.parametrize(("belt", "outcome"), [(9, "pass"), (15, "warn")])
def test_a_smooth_idler_must_be_as_wide_as_the_belt_on_it(belt: int, outcome: str) -> None:
    """A tube of 11.79 mm on a belt's back. An edge of a 15 mm belt hangs over each end."""
    tube = RollerTube(
        stock_id="wcp.aluminium-roller-tube", outside_diameter=inch(1), inside_diameter=inch(0.875),
        length=11.79,
    )  # fmt: skip
    a, (first, last) = shafts((pulley(24), 0, 0), (pulley(24), 160, 0))
    idler = a.add(tube, "idler", at=Frame.at(80, 25, 20))
    belt_around(
        a, f"wcp.htd-5m-belt-{belt}mm", teeth=90, on=[first, idler["axis"], last], outside=[idler["axis"]],
        any_length=True,
    )  # fmt: skip
    result = run(a)["power.belt-match"]
    about = [f for f in result.findings if "idler" in f.parts]
    assert [f.severity for f in about] == ([] if outcome == "pass" else [Severity.WARNING]), text(result)
    if about:
        assert "15 mm wide, but idler, which its back runs on, is only 11.79 mm long" in about[0].message


def idler_drive(**tags) -> Assembly:
    """The idler touches the belt over 25 degrees, which is enough to guide it."""
    wheels = [Wheel.pulley(0, 0, 24, 5), Wheel.pulley(163, 0, 24, 5), Wheel.pulley(81.5, 8, 18, 5)]
    up = fit_loop(wheels, 450, 2, (0, 1))
    a, nodes = shafts((pulley(24), 0, 0), (pulley(24), 163, 0), (pulley(18), 81.5, 8 + up))
    nodes[2].tags = frozenset(tags.get("tags", ()))
    belt_around(a, "wcp.htd-5m-belt-9mm", teeth=90, on=nodes)
    return a


def test_an_idler_needs_no_wrap_but_a_driven_pulley_does():
    result = run(idler_drive())["power.wrap"]
    assert result.outcome == "fail"
    assert "25 degrees of wheel2: 1 teeth" in text(result)
    assert "tag it 'idle'" in text(result)
    assert run(idler_drive(tags={"idle"}))["power.wrap"].outcome == "pass"


def test_a_tiny_idler_is_still_a_warning():
    """Gates: an inside idler for HTD 5M has at least 14 grooves."""
    small = Pulley(component_id="wcp.htd-5m-pulley", teeth=12, bore="8 mm keyed", belt_width=9)
    a = Assembly("small")
    nodes = [a.add(pulley(24), "one", at=Frame.identity()), a.add(pulley(24), "two", at=Frame.at(160))]
    nodes.append(a.add(small, "guide", at=Frame.at(80, 12), tags={"idle"}))
    belt_around(a, "wcp.htd-5m-belt-9mm", teeth=90, on=nodes, any_length=True)
    [found] = run(a)["power.wrap"].findings
    assert found.severity is Severity.WARNING
    assert "guide has 12 teeth; Gates gives 14 as the smallest idler" in found.message


def test_a_bearing_with_only_a_belt_round_it_is_not_fixed():
    """An idler: the shaft has one bearing in a plate, and one that only guides the belt."""
    f = Frames("idler")
    s = f.shaft("s", 0, 0, ends="a")
    loose = f.a.add(half_hex_bearing(), "idler")
    f.a.on_shaft(loose["bore"], s["axis"], at=BELOW + 50)
    other = f.shaft("t", 150, 0)
    wheel = f.a.add(Pulley(component_id="wcp.htd-5m-pulley", teeth=24, bore=HEX, belt_width=9), "wheel")
    f.a.on_shaft(wheel["bore"], other["axis"], at=BELOW + 45)
    belt_around(f.a, "wcp.htd-5m-belt-9mm", teeth=80, on=[wheel, loose["seat"]])
    found = text(run(f.a)["power.shaft-support"])
    assert "s is held by 1 fixed bearing (sa); idler is on the shaft but not joined" in found


def test_a_third_bearing_is_a_warning():
    result = run(drive(third_bearing=True))["power.shaft-support"]
    assert result.outcome == "warn"
    assert "3 fixed bearings" in text(result)


def test_calling_a_hex_bearing_a_press_fit_does_not_hold_the_shaft():
    """A hex shaft slides through a hex bearing, whatever the design writes on the join."""
    a = drive(high_collar=False)
    pressed = 0
    for i, join in enumerate(a.joins):
        ends = {n.node.name for n in (join.moving, join.fixed)}
        if join.style == "axis" and "s1" in ends and any(isinstance(a.nodes[n].item, Bearing) for n in ends):
            a.joins[i] = replace(join, contact="press")
            pressed += 1
    assert pressed == 2
    assert "power.retention" in severe(run(a))


def test_a_bearing_put_in_backwards_can_fall_out():
    """With no collars and both flanges outside, nothing stops the bearings or the shaft going outwards."""
    f = Frames("backwards")
    s = f.shaft("s", 0, 0, backwards="ab")
    f.stack(s, 40, [collar()], "middle")
    result = run(f.a)["power.retention"]
    assert "nothing stops s from sliding out towards its start or its end" in text(result)
    assert "nothing stops sb from sliding towards the end of s" in text(result)
    assert "nothing stops sa from sliding towards the start of s" in text(result)


def test_a_motor_pulley_with_no_clip_is_a_warning():
    result = run(drive(pinned=False))["power.retention"]
    assert result.outcome == "warn"
    assert "p1 from coming off motor towards the end" in text(result)


def test_nothing_marked_as_the_load_is_unresolved_and_not_a_pass():
    assert run(drive(load=False))["power.torque-path"].outcome == "unresolved"


# Other ways to hold and turn a shaft ----------------------------------------------------------------------


def turned_shaft(length: float) -> Assembly:
    """Ends turned to 8 mm, in round bearings: the steps are what holds the shaft."""
    f = Frames("turned")
    small = Bearing(component_id="rev.bearing", part_number="REV-21-3294-PK4")
    end = TurnedEnd(8.0, length)
    f.shaft("s", 0, 0, bearing=small, start_turn=end, end_turn=end)
    return f.a


def test_steps_on_a_turned_shaft_hold_it():
    small = Bearing(component_id="rev.bearing", part_number="REV-21-3294-PK4")
    snug = BELOW + flange_height(small)
    results = run(turned_shaft(snug + 0.2))
    assert results["power.retention"].outcome == "pass", text(results["power.retention"])
    assert results["power.bore-fit"].outcome == "pass", text(results["power.bore-fit"])
    loose = run(turned_shaft(snug + 5))["power.retention"]
    assert "can slide 10.00 mm" in text(loose)


@pytest.mark.parametrize(("flanges", "outcome"), [("outside", "pass"), ("inside", "fail")])
def test_shaft_end_screws_hold_a_shaft_only_when_the_flanges_are_outside(flanges, outcome):
    """A screw at each end pulls its bearing inwards. Only a flange on the outside of the plate stops that."""
    part = half_hex_bearing()
    flange = flange_height(part)
    f = Frames("end screws")
    below = THICK + (flange if flanges == "outside" else flange_height(part) + THICK - part.width) - 0.1
    tap = TappedEnd(thread="10-32", diameter=4.04, depth=20)
    s = f.shaft(
        "s", 0, 0, backwards="ab" if flanges == "outside" else "", below=below, start_tap=tap, end_tap=tap
    )
    for end in ("start", "end"):
        screw = f.a.add(Screw(length=inch(0.5), head="shaft_end"), f"{end}_screw")
        f.a.mount(screw["mount"], s[f"{end}_tap"])
    result = run(f.a)["power.retention"]
    assert result.outcome == outcome, text(result)


@pytest.mark.parametrize(("style", "holds"), [("standard", False), ("large", True)])
def test_a_washer_no_wider_than_the_shaft_does_not_hold_it(style, holds):
    """A standard #10 washer is 0.5 in across: exactly what goes through a 1/2 in hex bore."""
    f = Frames("washers")
    tap = TappedEnd(thread="10-32", diameter=4.04, depth=20)
    below = THICK + flange_height(half_hex_bearing())
    s = f.shaft("s", 0, 0, backwards="ab", below=below, start_tap=tap, end_tap=tap)
    for end in ("start", "end"):
        washer = f.a.add(Washer(thread="10-32", style=style), f"{end}_washer")
        f.a.mount(washer["mount"], s[f"{end}_tap"])
        f.a.mount(f.a.add(Screw(length=inch(0.5)), f"{end}_screw")["mount"], washer["top"])
    result = run(f.a)["power.retention"]
    assert ("nothing stops s from sliding out towards its start or its end" not in text(result)) is holds
    assert (result.outcome == "pass") is holds, text(result)


def test_retaining_rings_hold_a_shaft_when_they_sit_in_their_grooves():
    flange = flange_height(half_hex_bearing())
    for drawn_at, outcome in ((0.0, "pass"), (8.0, "fail")):
        f = Frames("rings")
        ring = RetainingRing(shaft_diameter=12.7)
        inside = BELOW + flange + 0.05, BELOW + APART - flange - 0.05
        first = ring.groove(at=inside[0])
        second = ring.groove(at=inside[1] - first.width)
        s = f.shaft("s", 0, 0, grooves=(first, second))
        for name, at in (("r1", first.at + drawn_at), ("r2", second.at - drawn_at)):
            f.a.on_shaft(f.a.add(ring, name)["bore"], s["axis"], at=at)
        result = run(f.a)["power.retention"]
        assert result.outcome == outcome, text(result)


@pytest.mark.parametrize(("spacers", "says"), [(True, ""), (False, "b1, b2 can slide up to 25.40 mm")])
def test_a_roller_on_a_dead_axle_needs_something_beside_its_bearings(spacers, says):
    """The axle is screwed between the plates. Without spacers the roller can go from one to the other."""
    f = Frames("dead axle")
    tap = TappedEnd(thread="10-32", diameter=4.04, depth=20)
    axle = f.a.add(HexShaft(length=APART, start_tap=tap, end_tap=tap), "axle", tags={"dead-axle"})
    f.a.mount(axle["start_tap"], f.low["top"])
    f.a.mount(axle["end_tap"], f.high["bottom"])
    bearing = half_hex_bearing()
    flange = flange_height(bearing)
    gap = inch(0.5)
    long = APART - 2 * (gap + flange)
    tube = f.a.add(RollerTube(stock_id="ttb.polycarbonate-tube", length=long), "tube", tags={"idle"})
    first, second = f.a.add(bearing, "b1"), f.a.add(bearing, "b2")
    f.a.on_shaft(first["bore"], axle["axis"], at=gap + bearing.width, flip=True)
    f.a.on_shaft(second["bore"], axle["axis"], at=APART - gap - bearing.width)
    f.a.mount(tube["start"], first["mount"])
    f.a.mount(second["mount"], tube["end"])
    seat = bearing.width - flange
    f.a.on_shaft(first["seat"], tube["bore"], at=seat, flip=True)
    f.a.on_shaft(second["seat"], tube["bore"], at=long - seat)
    if spacers:
        for name, at in (("s1", 0.0), ("s2", APART - gap)):
            part = Spacer(component_id="rev.half-hex-spacer", width=gap)
            f.a.on_shaft(f.a.add(part, name)["bore"], axle["axis"], at=at)
    results = run(f.a)
    found = results["power.retention"]
    assert found.outcome == ("warn" if says else "pass"), text(found)
    assert says in text(found)
    assert results["power.shaft-support"].outcome == "not_applicable"


def test_rounded_hex_runs_in_round_bearings_and_sharp_hex_does_not():
    round_bearing = Bearing(component_id="rev.bearing", part_number="REV-21-1916-PK4")
    for corner, outcome in ((13.75, "pass"), (None, "fail")):
        f = Frames("hex")
        f.shaft("s", 0, 0, bearing=round_bearing, corner_diameter=corner)
        assert run(f.a)["power.bore-fit"].outcome == outcome


def bore_fit(shaft: Part, *riders: Part) -> CheckResult:
    a = Assembly("fit")
    s = a.add(shaft, "shaft", at=Frame.identity())
    for i, rider in enumerate(riders):
        node = a.add(rider, f"rider{i}")
        a.on_shaft(node["bore"], s["axis" if "axis" in shaft.interfaces() else "output"], at=5 + 15 * i)
    return run(a)["power.bore-fit"]


def test_everything_that_holds_or_grips_a_shaft_has_to_be_snug_on_it():
    """A 3/8 in hex shaft in parts for 1/2 in hex has 3.175 mm of play: it drives nothing and wobbles."""
    parts = (
        Sprocket(component_id="rev.25-sprocket", part_number="REV-21-2016"),
        half_hex_bearing(),
        collar(),
    )
    result = bore_fit(HexShaft(length=80, across_flats=inch(0.375)), *parts)
    assert {f.parts[0] for f in result.findings if f.severity is Severity.ERROR} >= {
        "rider0",
        "rider1",
        "rider2",
    }
    assert bore_fit(HexShaft(length=80), *parts).outcome == "pass"
    assert bore_fit(HexShaft(length=80), RetainingRing(shaft_diameter=12.7)).outcome == "pass"


def test_a_round_bearing_carries_a_keyed_and_a_splined_shaft():
    """8 mm bearings run on the round part of a NEO's keyed shaft and on SplineXS. 3/8 in ones do not."""
    for name in ("rev.neo-v1-1", "rev.neo-2-0"):
        right = Bearing(component_id="rev.bearing", bore="8 mm")
        assert bore_fit(motor(name), right).outcome == "pass"
        loose = bore_fit(motor(name), Bearing(component_id="rev.bearing", part_number="REV-21-2386"))
        assert loose.outcome == "fail", text(loose)


@pytest.mark.parametrize(("extra", "outcome"), [(0.0762, "pass"), (0.3, "fail")])
def test_gears_with_the_clearance_wcp_advises_pass(extra, outcome):
    """WCP: up to 0.003 in more than the exact distance."""
    one, two = (Gear(component_id="rev.20dp-gear-half-hex", teeth=n, bore=HEX) for n in (38, 42))
    a, nodes = shafts((one, 0, 0), (two, inch(80 / 40) + extra, 0))
    mesh_gears(a, *nodes)
    assert run(a)["power.gear-spacing"].outcome == outcome


def test_gears_whose_pressure_angle_is_not_known_are_not_passed(monkeypatch):
    def mesh() -> CheckResult:
        gears = [
            Gear(component_id=c, teeth=40, bore=HEX) for c in ("andymark.20dp-gear", "rev.20dp-gear-half-hex")
        ]
        a, nodes = shafts((gears[0], 0, 0), (gears[1], inch(2), 0))
        mesh_gears(a, *nodes)
        return run(a)["power.gear-spacing"]

    assert mesh().outcome == "pass"
    known = catalog()["andymark.20dp-gear"]
    values = {k: v for k, v in known.record.values.items() if k != "pressure_angle"}
    record = known.record.model_copy(update={"values": values})
    monkeypatch.setitem(catalog(), known.id, type(known)(**{**vars(known), "record": record}))
    result = mesh()
    assert result.outcome == "unresolved"
    assert "add pressure_angle to andymark.20dp-gear" in text(result)


MAKERS_WAY = "retained: two 10-32 x 3/8 in screws in each hub"


def driven_roller(
    tube: Part | None = None, *tags: str, hub: Part | None = None, contact: Contact = "touch"
) -> tuple[Assembly, Node]:  # fmt: skip
    """MAXPlanetary, shaft in its socket, and a roller tube on two hubs."""
    a = Assembly("roller")
    box = a.add(MaxPlanetary(motor="rev.neo-v1-1", stages=(5,)).assembly(), "gearbox", at=Frame.identity())
    s = a.add(HexShaft(length=300), "shaft")
    a.on_shaft(s["axis"], box["output"])
    tube = tube or RollerTube(stock_id="ttb.polycarbonate-tube", length=200)
    roller = a.add(tube, "tube", tags={"load", *tags})
    first, second = a.add(hub or RollerHub(), "hub1"), a.add(hub or RollerHub(), "hub2")
    a.on_shaft(first["bore"], s["axis"], at=50)
    a.on_shaft(roller["bore"], first["plug"], contact=contact)
    a.on_shaft(second["bore"], s["axis"], at=250, flip=True)
    a.on_shaft(second["plug"], roller["bore"], contact=contact)
    return a, s


def test_a_gearbox_holds_one_end_of_a_shaft_and_turns_a_roller():
    """With one bearing at the other end."""
    a, s = driven_roller(None, MAKERS_WAY)
    results = run(a)
    assert "1 fixed bearing (gearbox/base_kit)" in text(results["power.shaft-support"])
    assert results["power.torque-path"].outcome == "pass", text(results["power.torque-path"])
    plate = a.add(Plate(thickness=THICK, size=(80, 80)), "plate", at=a.locate(s) @ Frame.at(z=270))
    b = a.add(half_hex_bearing(), "bearing")
    a.on_shaft(b["bore"], s["axis"], at=270 + THICK + flange_height(half_hex_bearing()), flip=False)
    a.mount(b["mount"], plate["top"])
    assert run(a)["power.shaft-support"].outcome == "pass"


def test_a_roller_tube_that_is_only_slipped_over_its_hubs_is_not_known_to_turn():
    """1.123 in of plug in 1.125 in of tube, and no screw. The hubs turn, and the tube may stand still."""
    result = run(driven_roller()[0])["power.torque-path"]
    (f,) = result.findings
    assert f.severity is Severity.UNRESOLVED
    assert "nothing drawn makes tube turn with hub1, hub2" in f.message
    assert "0.05 mm of room" in f.message
    assert "two 10-32 x 3/8 in button head screws from its kit" in f.fix  # as its maker does it
    assert "a tag on tube:" in f.fix


def test_a_press_fit_with_room_in_it_does_not_turn_a_tube():
    """Its maker says to press the hubs in, but these sizes leave 0.05 mm."""
    (f,) = run(driven_roller(contact="press")[0])["power.torque-path"].findings
    assert f.severity is Severity.UNRESOLVED
    assert "0.05 mm of room, which is no press fit" in f.message


def test_a_tag_on_the_whole_roller_does_not_say_what_turns_its_tube():
    """A tag speaks for the part it is on. On an assembly it says how that was put on its neighbour."""
    unit, _ = driven_roller()
    robot = Assembly("robot")
    robot.add(unit, "unit", at=Frame.identity(), tags={"retained: bolted down"})
    (f,) = run(robot)["power.torque-path"].findings
    assert "nothing drawn makes unit/tube turn" in f.message


@pytest.mark.parametrize("riveted", [False, True])
def test_a_tube_slipped_over_a_driven_one_turns_when_a_drawn_rivet_goes_through_both(riveted):
    a, _ = driven_roller(None, MAKERS_WAY)
    inner = a.nodes["tube"]
    big = RollerTube(
        stock_id="wcp.polycarbonate-round-tube", length=150, outside_diameter=inch(1.5),
        inside_diameter=inch(1.25),
    )  # fmt: skip
    outer = a.add(big, "outer")
    a.on_shaft(outer["bore"], inner["axis"], at=20)
    if riveted:
        pop = choose_rivet(inch(0.1875))
        for tube, x in ((big, 40), (inner.item, 60)):
            tube.drill("side0", x, 0, pop.hole_range[1], through="wall")
        a.add(pop, "rivet", at=a.locate(outer) @ big.faces()["side0"].shifted(x=40).flipped())
    found = text(run(a)["power.torque-path"])
    assert ("nothing drawn makes outer turn with tube" in found) is not riveted, found


def test_a_motor_that_drives_nothing_and_a_roller_that_nothing_drives():
    a = Assembly("parts")
    a.add(motor("rev.neo-2-0"), "motor", at=Frame.identity())
    a.add(collar(), "roller", at=Frame.at(100), tags={"load"})
    found = text(run(a)["power.torque-path"])
    assert "motor does not turn any load" in found
    assert "no motor turns roller" in found
    assert "tags={'idle'}" in found


# Chain that pulls ---------------------------------------------------------------------------------------


def hoist(monkeypatch: pytest.MonkeyPatch, *loads: str, without: str = "", stages: int = 2) -> Assembly:
    """A chain-driven elevator. Its top sprocket is an idler, and the parts named in ``loads`` are the load.

    ``without`` leaves out the claims that hold these tabs to their chain: drive, lift or anchor.
    """
    real = elevators.ride

    def ride(assembly, node, riders, strand):
        if not (without and riders[0].startswith(without)):
            real(assembly, node, riders, strand)

    monkeypatch.setattr(elevators, "ride", ride)
    robot = Assembly("hoist")
    elevators.elevator(
        robot, width=inch(20), travel=800, at=Frame.at(z=inch(2)), carried_kg=5, seconds=1.3,
        motors=["rev.neo-vortex"], stages=stages,
    )  # fmt: skip
    _node(robot, "elevator_fixed/drive_idler_sprocket").tags = frozenset({"idle"})
    for path in loads:
        _node(robot, path).tags |= {"load"}
    return robot


def _node(robot: Assembly, path: str) -> Node:
    outer, inner = path.split("/")
    item = robot.nodes[outer].item
    assert isinstance(item, Assembly)
    return item.nodes[inner]


@pytest.mark.parametrize("stages", [1, 2])
def test_torque_goes_along_a_chain_to_the_carriage_that_is_clamped_to_it(stages, monkeypatch):
    robot = hoist(monkeypatch, "elevator_carriage/top", stages=stages)
    result = run(robot)["power.torque-path"]
    assert result.outcome == "pass", text(result)


@pytest.mark.parametrize("without", ["drive", "lift", "anchor"])
def test_a_carriage_is_not_pulled_when_one_end_of_a_chain_is_loose(without, monkeypatch):
    """Without the drive's tab nothing rises. Without an end of the second chain only the first stage does."""
    result = run(hoist(monkeypatch, "elevator_carriage/top", without=without))["power.torque-path"]
    assert "no motor turns elevator_carriage/top" in text(result)
    assert "does not turn any load" in text(result)


def test_a_chain_does_not_pull_the_frame_that_it_is_anchored_to(monkeypatch):
    """The bearing blocks and the anchor touch the fixed frame, but it stands still."""
    result = run(hoist(monkeypatch, "elevator_carriage/top", "elevator_fixed/base"))["power.torque-path"]
    assert [f.parts for f in result.findings if f.severity is Severity.ERROR] == [("elevator_fixed/base",)]


def test_what_a_chain_wheel_is_mounted_on_is_found_past_its_bearing_and_its_bolt():
    """Each wheel turns on a bearing round a bolt, and the bolt goes through a plate that carries a block."""
    a = Assembly("idlers")
    plate = a.add(Plate(thickness=THICK, size=(300, 100)), "plate", at=Frame.identity())
    a.mount(a.add(Plate(thickness=THICK, size=(40, 40)), "block")["bottom"], plate["bottom"])
    wheels = []
    for n in range(2):
        bolt = a.add(Screw(length=inch(1.5), thread="1/4-20"), f"bolt{n}")
        a.mount(bolt["mount"], plate["top"].shifted(x=-63.5 + 127 * n))
        sprocket = Sprocket(component_id="rev.25-sprocket", part_number="REV-21-2016")
        bearing, wheel = a.add(half_hex_bearing(), f"bearing{n}"), a.add(sprocket, f"wheel{n}")
        a.on_shaft(bearing["bore"], bolt["axis"])
        a.on_shaft(wheel["bore"], bearing["seat"])
        wheels.append(wheel)
    chain_around(a, links=56, on=wheels)
    model = PowerModel(Context(a))
    assert {*model._mounts(model.loops[0])} == {"plate"}


def test_a_roller_that_runs_free_on_the_carriage_still_needs_a_motor(monkeypatch):
    robot = hoist(monkeypatch, "elevator_carriage/top")
    bearing = robot.add(half_hex_bearing(), "bearing")
    robot.mount(bearing["mount"], robot.nodes["elevator_carriage"]["top_front"])
    robot.on_shaft(robot.add(HexShaft(length=60), "roller", tags={"load"})["axis"], bearing["bore"])
    result = run(robot)["power.torque-path"]
    assert [f.parts for f in result.findings if f.severity is Severity.ERROR] == [("roller",)]


# Holes that are drilled by hand ---------------------------------------------------------------------------


def loops_fit(a: Assembly) -> CheckResult:
    name = "power.loop-fit"
    [result] = [r for r in run_checks(Context(a), only=[name]).results if r.id == name]
    return result


def test_a_belt_that_nothing_adjusts_is_a_warning_and_a_chain_in_the_middle_of_its_limits_is_not():
    """At its exact distance a chain is only 0.457 mm from too tight, and one guide may be 0.6 mm off."""
    exact = loops_fit(drive())
    assert exact.examined == 2
    assert [f.severity for f in exact.findings] == [Severity.WARNING] * 2, text(exact)
    assert [round(f.measured or 0, 3) for f in exact.findings] == [0.076, 0.457]
    assert [f.limit for f in exact.findings] == [0.6, 0.6]
    assert "0.08 mm (0.003 in) further apart, and nothing drawn tightens it" in text(exact)

    belt, chain = loops_fit(drive(chain_off=-0.533)).findings
    assert belt.severity is Severity.WARNING
    assert chain.severity is Severity.INFO
    assert chain.measured == pytest.approx(0.99, abs=0.001)
    assert "It fits if one printed guide drills the holes of both shafts" in chain.message


@pytest.mark.parametrize(
    ("travel", "severity"), [(5.0, Severity.INFO), (1.6, Severity.WARNING), (0.5, Severity.WARNING)]
)
def test_an_idler_counts_only_as_far_as_it_reaches(travel, severity):
    """The hole of its own screw may be 0.8 mm off, so that much of its travel is lost."""
    a = idler_drive(tags={"idle"})
    declare(a, Adjuster(a.nodes["wheel2"]["pitch"], travel=travel))
    result = loops_fit(a)
    assert [f.severity for f in result.findings] == [severity], text(result)
    assert "wheel2 takes up no more" in text(result)


def test_an_idler_that_nobody_gave_a_reach_is_not_checked():
    result = loops_fit(idler_drive(tags={"idle"}))
    [found] = result.findings
    assert found.severity is Severity.UNRESOLVED
    assert "how far wheel2 can be moved" in found.message
    assert "Adjuster(wheel, travel=...)" in found.fix


def two_sprockets(apart: float, plates: int = 1) -> Assembly:
    """A shaft for each, held by one plate or each by its own, and 0.533 mm closer than exact."""
    links = 2 * round(apart / inch(0.25)) + 16
    apart = chain_center_distance(16, 16, links, inch(0.25)) - 0.533
    a, wheels = Assembly("chain"), []
    middles = [apart / 2] if plates == 1 else [0, apart]
    long = apart + 100 if plates == 1 else 90
    held = [
        a.add(Plate(thickness=THICK, size=(long, 100)), f"plate{i}", at=Frame.at(x))
        for i, x in enumerate(middles)
    ]
    for i, x in enumerate((0, apart)):
        shaft = a.add(HexShaft(length=60), f"shaft{i}", at=Frame.at(x))
        bearing, sprocket = (
            half_hex_bearing(),
            Sprocket(component_id="rev.25-sprocket", part_number="REV-21-2016"),
        )
        rise = flange_height(bearing)
        node = a.add(bearing, f"bearing{i}")
        a.on_shaft(node["bore"], shaft["axis"], at=THICK + rise - bearing.width)
        a.mount(node["mount"], held[min(i, plates - 1)]["top"].shifted(x=x - middles[min(i, plates - 1)]))
        wheels.append(a.add(sprocket, f"wheel{i}"))
        a.on_shaft(wheels[-1]["bore"], shaft["axis"], at=THICK + rise)
    chain_around(a, "ansi.25-chain", links=links, on=wheels)
    return a


def test_two_shafts_that_no_guide_can_hold_together_are_a_warning():
    near = loops_fit(two_sprockets(150))
    assert [f.severity for f in near.findings] == [Severity.INFO], text(near)
    far = loops_fit(two_sprockets(300))
    assert [f.severity for f in far.findings] == [Severity.WARNING]
    assert "too far apart for one printed guide" in text(far)
    apart = loops_fit(two_sprockets(150, plates=2))
    assert [f.severity for f in apart.findings] == [Severity.WARNING], text(apart)
    assert "No one part holds both shafts" in text(apart)


def test_an_empty_design_is_not_applicable_and_not_a_pass():
    a = Assembly("plate only")
    a.add(Plate(thickness=6, size=(50, 50)), "plate", at=Frame.identity())
    results = run(a)
    assert set(results) == set(CHECKS)
    assert {r.outcome for r in results.values()} == {"not_applicable"}
