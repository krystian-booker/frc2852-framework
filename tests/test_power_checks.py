"""The power checks: a good drive passes all of them, and each planted fault is caught by the right one.

In the good drive a NEO 2.0 turns a belt, the belt turns shaft s1, a chain turns s2, and a gear pair turns s3.
Two plates hold everything, with a flanged bearing for each shaft in each plate, flanges on the inside.
"""

from __future__ import annotations

from collections.abc import Sequence

import pytest

import frccad.checks.power  # noqa: F401 - registers the checks
from frccad.calc.transmission import belt_center_distance, chain_center_distance, gear_center_distance
from frccad.checks.context import Context
from frccad.checks.findings import CheckResult, Severity, run_checks
from frccad.checks.interference import find_overlaps, intended_contacts
from frccad.core.assembly import Assembly, Node
from frccad.core.frames import Frame
from frccad.core.part import Part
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
from frccad.units import inch

CHECKS = [
    f"power.{name}"
    for name in (
        "coplanar", "belt-length", "chain-length", "wrap", "belt-match", "gear-spacing", "shaft-support",
        "bore-fit", "retention", "torque-path",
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
        "p1", tags={"retained"} if pinned else None,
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


def test_a_gearbox_holds_one_end_of_a_shaft_and_turns_a_roller():
    """MAXPlanetary, shaft in its socket, one bearing, and a roller tube on two hubs."""
    a = Assembly("roller")
    box = a.add(MaxPlanetary(motor="rev.neo-v1-1", stages=(5,)).assembly(), "gearbox", at=Frame.identity())
    s = a.add(HexShaft(length=300), "shaft")
    a.on_shaft(s["axis"], box["output"])
    tube = a.add(RollerTube(stock_id="ttb.polycarbonate-tube", length=200), "tube", tags={"load"})
    first, second = a.add(RollerHub(), "hub1"), a.add(RollerHub(), "hub2")
    a.on_shaft(first["bore"], s["axis"], at=50)
    a.on_shaft(tube["bore"], first["plug"])
    a.on_shaft(second["plug"], tube["bore"], at=200, flip=True)
    results = run(a)
    assert "1 fixed bearing (gearbox/base_kit)" in text(results["power.shaft-support"])
    assert results["power.torque-path"].outcome == "pass", text(results["power.torque-path"])
    plate = a.add(Plate(thickness=THICK, size=(80, 80)), "plate", at=a.locate(s) @ Frame.at(z=270))
    b = a.add(half_hex_bearing(), "bearing")
    a.on_shaft(b["bore"], s["axis"], at=270 + THICK + flange_height(half_hex_bearing()), flip=False)
    a.mount(b["mount"], plate["top"])
    assert run(a)["power.shaft-support"].outcome == "pass"


def test_a_motor_that_drives_nothing_and_a_roller_that_nothing_drives():
    a = Assembly("parts")
    a.add(motor("rev.neo-2-0"), "motor", at=Frame.identity())
    a.add(collar(), "roller", at=Frame.at(100), tags={"load"})
    found = text(run(a)["power.torque-path"])
    assert "motor does not turn any load" in found
    assert "no motor turns roller" in found


def test_an_empty_design_is_not_applicable_and_not_a_pass():
    a = Assembly("plate only")
    a.add(Plate(thickness=6, size=(50, 50)), "plate", at=Frame.identity())
    results = run(a)
    assert set(results) == set(CHECKS)
    assert {r.outcome for r in results.values()} == {"not_applicable"}
