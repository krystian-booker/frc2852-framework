"""The motion search against hand-worked positions, brute force and the assembly's own positions."""

from __future__ import annotations

import re
from collections.abc import Mapping
from dataclasses import dataclass
from typing import Any

import numpy as np
import pytest
from test_planted_faults import Arm, Block, Rod, lift

from frccad.checks import motion  # noqa: F401 - registers the checks
from frccad.checks.context import Context
from frccad.checks.findings import CheckResult, Finding, Severity, run_checks
from frccad.checks.geometry import Model, parts_at
from frccad.checks.interference import find_overlaps
from frccad.checks.motion import Kinematics, Searcher
from frccad.checks.suite import validate
from frccad.core.assembly import Assembly, AssemblyError, Joint
from frccad.core.frames import Frame
from frccad.core.interfaces import Bore, Face, Hole, Interface, Profile
from frccad.core.part import LOD, Part
from frccad.parts.bearings import half_hex_bearing
from frccad.parts.elevator import BLOCK
from frccad.parts.planetary import MaxPlanetary
from frccad.parts.stock import HexShaft, Plate, RectTube
from frccad.team.profile import load_profile
from frccad.units import inch

ERROR, WARNING, INFO = Severity.ERROR, Severity.WARNING, Severity.INFO


@dataclass(eq=False, kw_only=True)
class Disc(Rod):
    """A disc 20 mm thick whose middle sits on whatever it is mounted to."""

    length: float = 20.0

    def interfaces(self) -> Mapping[str, Interface]:
        return {"under": Interface("under", Frame.looking((0, 0, 10), "-Z"), Face(10, 10))}


def run(assembly: Assembly, check: str = "motion.travel") -> CheckResult:
    return run_checks(Context(assembly, team=load_profile()), [check]).results[0]


def slider(wall: Block, at: Frame, *, home: float = 0.0, upper: float = 500.0) -> Assembly:
    """A 20 mm cube on a plate whose top is z = 0. It slides up, so at v it fills z = v to v + 20."""
    a = Assembly("slider")
    base = a.add(Block(size=(20, 20, 10)), "base", at=Frame.at(z=-10))
    cube = a.add(Block(size=(20, 20, 20)), "cube")
    a.mount(cube["bottom"], base["top"], joint=Joint("up", "prismatic", 0, upper, home=home))
    a.add(wall, "wall", at=at)
    return a


def test_finds_a_wall_thinner_than_any_step_and_says_where() -> None:
    """A 1 mm sheet from z = 200 to 201 meets the cube from 180 to 201 mm of travel."""
    found = [f for f in run(slider(Block(size=(60, 60, 1)), Frame.at(z=200))).findings if f.severity is ERROR]
    assert len(found) == 1
    span = re.search(r"up ([\d.]+) to ([\d.]+) mm", found[0].message)
    assert span is not None
    assert float(span[1]) == pytest.approx(180, abs=0.3)
    assert float(span[2]) == pytest.approx(201, abs=0.3)


@pytest.mark.parametrize(("gap", "warns"), [(0.8, True), (60.0, False)])
def test_near_miss_beside_the_path(gap: float, warns: bool) -> None:
    result = run(slider(Block(size=(20, 20, 20)), Frame.at(20 + gap, 0, 200)))
    close = [f for f in result.findings if f.severity is WARNING]
    assert bool(close) is warns
    if warns:
        assert close[0].measured == pytest.approx(gap, abs=0.02)
        assert set(close[0].parts) == {"cube", "wall"}
    assert not [f for f in result.findings if f.severity is ERROR]


# Near misses and hard stops ---------------------------------------------------------------------------------


@dataclass(eq=False, kw_only=True)
class MotorBlock(Block):
    """A block that the catalog knows as a motor."""

    component_id: str = "rev.neo-v1-1"

    @property
    def catalog_id(self) -> str:
        return self.component_id


def capped(*, cap: Block | None = None, past: float = 1.0) -> Assembly:
    """The cube of ``slider`` rises 100 mm, to z = 120. Its stop is ``past`` mm further up."""
    return slider(cap or Block(size=(20, 20, 20)), Frame.at(z=120 + past), upper=100)


def tight(assembly: Assembly) -> list[Finding]:
    return [f for f in run(assembly).findings if f.severity is WARNING]


@pytest.mark.parametrize("past", [0.0, 1.0])
def test_a_hard_stop_is_no_near_miss(past: float) -> None:
    design = capped(past=past)
    assert not tight(design)
    [said] = [f for f in run(design, "motion.hard-stops").findings if f.severity is INFO]
    assert "cube meets wall" in said.message
    assert "wall" in said.parts


def test_what_is_beside_the_stop_is_still_a_near_miss() -> None:
    """Both blocks are over the cube. The cube meets the wall first, so the sensor is not the stop."""
    design = capped(past=0.0)
    design.add(Block(size=(10, 10, 5)), "sensor", at=Frame.at(14.5, 0, 121))
    [found] = tight(design)
    assert {"cube", "sensor"} == {*found.parts}
    assert found.measured == pytest.approx(1.0, abs=0.02)


def test_a_near_miss_on_the_way_to_the_stop_is_still_reported() -> None:
    design = capped()
    design.add(Block(size=(20, 20, 20)), "post", at=Frame.at(20.8, 0, 50))
    [found] = tight(design)
    assert {"cube", "post"} == {*found.parts}
    assert found.measured == pytest.approx(0.8, abs=0.02)


def test_a_motor_is_not_a_hard_stop() -> None:
    design = capped(cap=MotorBlock(size=(20, 20, 20)))
    [near] = tight(design)
    assert {"cube", "wall"} == {*near.parts}
    [found] = [f for f in run(design, "motion.hard-stops").findings if f.severity is WARNING]
    assert {"cube", "wall"} == {*found.parts}
    assert "That is no hard stop" in found.message


def test_every_near_miss_is_named_in_one_finding() -> None:
    """Six posts beside the path. The report used to name three and say nothing of the rest."""
    design = capped()
    for n in range(6):
        design.add(Block(size=(5, 5, 5)), f"post{n}", at=Frame.at(13.3 + 0.1 * n, 0, 30 + 10 * n))
    [found] = tight(design)
    assert {*found.parts} == {"cube", *(f"post{n}" for n in range(6))}
    assert found.measured == pytest.approx(0.8, abs=0.02)
    assert [row[1] if row[0] == "cube" else row[0] for row in found.data["near_misses"]] == [
        f"post{n}" for n in range(6)
    ]


def test_all_the_parts_that_meet_at_the_end_are_named() -> None:
    design = capped()
    design.add(Block(size=(5, 5, 5)), "bumper", at=Frame.at(11, 0, 121))
    [said] = [f for f in run(design, "motion.hard-stops").findings if f.severity is INFO]
    assert {"cube", "wall", "bumper"} <= {*said.parts}


def test_a_roller_needs_no_hard_stop_but_a_slide_does() -> None:
    a = Assembly("rollers")
    base = a.add(Block(size=(20, 20, 10)), "base", at=Frame.identity())
    a.mount(a.add(Block(), "roller")["bottom"], base["top"], joint=Joint("spin", "revolute", -180, 180))
    assert not [f for f in run(a, "motion.hard-stops").findings if f.severity is ERROR]
    missing = run(slider(Block(), Frame.at(300, 0, 0)), "motion.hard-stops").findings
    assert [f.message.split(" of ")[0] for f in missing if f.severity is ERROR] == [
        "nothing stops up at its upper limit"
    ]


def test_joint_with_no_end_is_not_passed_over() -> None:
    """Nothing could search it, draw it or put it in a file, so the joint itself refuses it."""
    with pytest.raises(AssemblyError, match="give finite limits"):
        slider(Block(), Frame.at(300, 0, 0), upper=float("inf"))


def test_positions_agree_with_the_assembly_at_random_poses() -> None:
    """Three joints, one of them on another and one that follows. Mixed-up axes or signs would show here."""
    a = lift(wrist=True)
    model = Model(Context(a))
    moves = Kinematics(model)
    random = np.random.default_rng(4)
    for _ in range(20):
        free = {"height": float(random.uniform(0, 540)), "wrist": float(random.uniform(-90, 90))}
        real = {p.path: p.frame for p in parts_at(a, a.pose(free))}
        for p in model.at("home"):
            assert moves.place(p, moves.values(free)).frame.is_close(real[p.path], 1e-6, 1e-6)


def test_search_agrees_with_brute_force() -> None:
    """Thirty blocks at random around a turning arm: the search must find exactly what 1,440 poses find."""
    random = np.random.default_rng(7)
    a = Assembly("arm among blocks")
    post = a.add(Rod(length=30), "post", at=Frame.identity())
    arm = a.add(Arm(length=300), "arm")
    a.on_shaft(arm["bore"], post["axis"], joint=Joint("turn", "revolute", 0, 180), contact="clear")
    for n in range(30):
        r, angle = random.uniform(120, 330), random.uniform(0, 360)
        x, y = r * np.cos(np.radians(angle)), r * np.sin(np.radians(angle))
        size = tuple(float(v) for v in random.uniform(1, 25, 3))
        a.add(
            Block(size=(size[0], size[1], size[2])), f"block{n}", at=Frame.at(x, y, random.uniform(-25, 25))
        )
    context = Context(a, team=load_profile())
    model = Model(context)
    searcher = Searcher(model, 2.5)
    assert not searcher.home_clashes()
    found = {name for pair in searcher.single("turn").clashes for name in pair} - {"arm"}

    parts = {p.path: p for p in model.at("home")}
    swept: set[str] = set()
    for value in np.linspace(0, 180, 1441):
        moved = searcher.moves.place(parts["arm"], searcher.moves.values({"turn": float(value)}))
        low, high = (model.boxes([moved])[0, k : k + 3] for k in (0, 3))
        for name, p in parts.items():
            box = model.boxes([p])[0]
            near = (box[:3] < high).all() and (box[3:] > low).all()
            new = name.startswith("block") and name not in swept and near
            if new and model.overlap(moved, p, exact=False) is not None:
                swept.add(name)
    assert found == swept
    assert 5 < len(swept) < 25  # some are hit and some are missed, so the comparison means something


@pytest.mark.parametrize("shaft", [101.6, 102.6])
def test_round_faces_of_one_size_turn_without_a_clash(shaft: float) -> None:
    """A 4 in disc in a 4 in hole is contact, although the facets of the two circles cut into each other."""
    a = Assembly("turntable")
    plate = Plate(thickness=inch(0.25), size=(150, 150))
    plate.drill("top", 0, 0, Hole(inch(4)))
    ring = a.add(plate, "ring", at=Frame.identity())
    disc = a.add(Disc(diameter=shaft), "disc")
    a.mount(disc["under"], ring["top"], joint=Joint("turn", "revolute", -180, 180, home=3), contact="clear")
    report = run_checks(Context(a), ["motion.travel", "geometry.interference"])
    assert bool(report.findings(ERROR)) is (shaft > inch(4))


# Shafts that turn in their bearings -------------------------------------------------------------------------


@dataclass(eq=False, kw_only=True)
class HexArm(Part):
    """A bar along +X with a 1/2 in hex bore at its origin."""

    def interfaces(self) -> Mapping[str, Interface]:
        bore = Bore(Profile.HEX, inch(0.5), 20, drives=True)
        return {
            "bore": Interface("bore", Frame.identity(), bore),
            "top": Interface("top", Frame.at(z=20), Face(40, 40)),
            "under": Interface("under", Frame.looking((0, 0, 0), "-Z", "+X"), Face(40, 40)),
        }

    def build(self, lod: LOD) -> Any:
        from build123d import Box, Pos, RegularPolygon, extrude

        hole = extrude(RegularPolygon(inch(0.25), 6, major_radius=False, rotation=30), 22)
        return Pos(80, 0, 10) * Box(220, 40, 20) - Pos(0, 0, -1) * hole


def hex_pivot(contact: Any = "touch", *, off: float = 0.0, post: float | None = None) -> Assembly:
    """A 1/2 in hex shaft along Y at z = 300 in two hex-bore bearings, with an arm on it. It turns 0 to 90."""
    a, b = Assembly("pivot"), half_hex_bearing()
    bearings = []
    for name, y, way, x in (("left", 50, "+Y", 0.0), ("right", -50, "-Y", off)):
        plate = Plate(thickness=6.35, size=(120, 80))
        plate.drill("top", x, 0, b.housing_hole(), reason="bearing")
        held = a.add(plate, name, at=Frame.looking((0, y, 300), way, "+X"))
        bearings.append(a.add(half_hex_bearing(), f"bearing_{name}"))
        a.mount(bearings[-1]["mount"], held["top"].shifted(x=x))
    shaft = a.add(HexShaft(length=132.7), "shaft")
    turn = Joint("arm", "revolute", 0, 90)
    a.on_shaft(shaft["axis"], bearings[0]["bore"], at=-116.35, joint=turn, contact=contact)
    a.on_shaft(shaft["axis"], bearings[1]["bore"], contact=contact)
    a.on_shaft(a.add(HexArm(), "arm")["bore"], shaft["axis"], at=56)
    if post is not None:
        a.add(Block(size=(20, 20, 20)), "post", at=Frame.at(post, 0, 200))
    a.configure("half way", arm=37)
    return a


def test_a_hex_shaft_turns_with_the_inner_race_of_its_bearings() -> None:
    """Drawn without its race, the hex bore stands still, and every corner of the shaft would hit it."""
    report = validate(hex_pivot(), only=["motion.travel", "geometry"])
    assert not report.findings("error", "warning", "unresolved")


def test_other_clashes_of_a_shaft_in_bearings_are_still_found() -> None:
    [hit] = [f for f in run(hex_pivot(post=80)).findings if f.severity is ERROR]
    assert set(hit.parts) == {"arm", "post"}


def test_a_shaft_beside_the_line_of_its_bearing_is_not_excused() -> None:
    """The right bearing is 0.5 mm off the shaft's line, so the shaft does not go in, at any angle."""
    report = validate(hex_pivot(off=0.5), only=["motion.travel", "geometry.interference"])
    assert {p for f in report.findings("error") for p in f.parts} == {"shaft", "bearing_right"}


def test_a_hex_bore_that_turns_on_a_fixed_hex_shaft_jams() -> None:
    a = Assembly("dead axle")
    axle = a.add(HexShaft(length=100), "axle", at=Frame.identity())
    turn = Joint("arm", "revolute", 0, 90)
    a.on_shaft(a.add(HexArm(), "arm")["bore"], axle["axis"], at=30, joint=turn)
    [jam] = [f for f in run(a).findings if f.severity is ERROR]
    assert set(jam.parts) == {"axle", "arm"}
    assert "between the shaft and its bearing" in jam.fix


@pytest.mark.parametrize(
    ("second", "bad"),
    [
        (None, False),
        ({"joint": "same"}, False),
        ({"turn": 60, "joint": "same"}, False),
        ({"turn": 17, "joint": "same"}, True),  # no hex shaft fits both bores
        ({"joint": "other"}, True),  # two arms on one hex shaft cannot move apart
        ({}, True),  # this one stands still while the shaft has to turn
    ],
)
def test_a_joint_on_the_arm_turns_the_shaft_only_when_all_on_it_agrees(second: Any, bad: bool) -> None:
    a = Assembly("pivot")
    bearing = a.add(half_hex_bearing(), "bearing", at=Frame.at(z=200))
    shaft = a.add(HexShaft(length=150), "shaft")
    a.on_shaft(shaft["axis"], bearing["bore"], at=-2)
    arm = a.add(HexArm(), "arm")
    a.on_shaft(arm["bore"], shaft["axis"], at=30, joint=Joint("arm", "revolute", 0, 50))
    if second is not None:
        joint, turn = second.get("joint"), second.get("turn", 0)
        other = a.add(HexArm(), "other")
        if joint == "same":
            a.mount(other["under"], arm["top"], turn=turn)
        else:
            swing = Joint("other", "revolute", 0, 50) if joint else None
            a.on_shaft(other["bore"], shaft["axis"], at=80, joint=swing)
    report = validate(a, only=["motion.travel", "geometry.interference"])
    assert bool([f for f in report.findings("error") if "shaft" in f.parts]) is bad


def test_a_shaft_in_the_socket_of_a_gearbox_turns() -> None:
    a = Assembly("drive")
    box = MaxPlanetary(motor="rev.neo-v1-1", stages=(5, 5)).assembly()
    socket = a.add(box, "gearbox", at=Frame.at(z=200))["output"]
    shaft = a.add(HexShaft(length=150), "shaft")
    a.on_shaft(shaft["axis"], socket, joint=Joint("arm", "revolute", 0, 90))
    a.configure("half way", arm=40)
    report = validate(a, only=["motion.travel", "geometry.interference"])
    assert not [f for f in report.findings("error") if "shaft" in f.parts]


# Turrets ----------------------------------------------------------------------------------------------------


def turret(low: float, high: float) -> Assembly:
    """A tube 250 mm long that tilts on a turret. Turned back and level, it goes through the mast."""
    a = Assembly("turret")
    base = a.add(Plate(thickness=12.7, size=(600, 80)), "base", at=Frame.at(z=100))
    head = a.add(RectTube(length=60), "head")
    tube = a.add(RectTube(length=250, width=25.4, height=25.4), "launcher")
    a.mount(head["bottom"].shifted(x=30), base["top"], joint=Joint("turret", "revolute", low, high))
    tilt = Joint("tilt", "revolute", -90, 0, home=-90)
    a.mount(tube["left"].shifted(x=15), head["left"].shifted(x=30, y=-12), joint=tilt)
    a.add(RectTube(length=120), "mast", at=Frame.looking((-200, 0, 112.7), "+X", "+Z"))
    return a


@pytest.mark.parametrize("span", [170, 180, 270, 720])
def test_a_turret_is_searched_together_with_what_it_carries(span: float) -> None:
    """Turned to 170 and level, the launcher is in the mast. Straight up, as at home, it clears everything."""
    design = turret(-span, span)
    parts = {p.path: p for p in design.parts({"turret": 170, "tilt": 0})}
    assert find_overlaps([parts["launcher"], parts["mast"]])
    [hit] = [f for f in run(design, "motion.two-joints").findings if f.severity is WARNING]
    assert set(hit.parts) == {"launcher", "mast"}
    assert not [f for f in run(design).findings if f.severity is ERROR]


def test_what_is_said_about_the_stops_of_a_turret() -> None:
    """Under a full circle a stop is needed. At one it may turn for ever. Over one, contact cannot tell."""

    def said(low: float, high: float) -> list[Severity]:
        found = run(turret(low, high), "motion.hard-stops").findings
        return [f.severity for f in found if "turret" in f.message and "tilt" not in f.message]

    assert said(-170, 170) == [ERROR, ERROR]
    assert said(-180, 180) == [INFO]
    assert said(-270, 270) == [Severity.UNRESOLVED]


@pytest.mark.parametrize(("turns", "hits"), [(1, False), (3, True)])
def test_a_crank_with_several_turns_is_searched_to_its_end(turns: int, hits: bool) -> None:
    """The slide goes 72 mm for each turn, and the wall is 150 mm away."""
    a = Assembly("screw")
    base = a.add(Block(size=(20, 20, 10)), "base", at=Frame.identity())
    crank = Joint("crank", "revolute", 0, 360 * turns)
    a.mount(a.add(Block(), "wheel")["bottom"], base["top"], joint=crank)
    end = Joint("slide", "prismatic", 0, 72 * turns, follows="crank", ratio=0.2)
    far = a.add(Block(size=(20, 20, 10)), "rail", at=Frame.at(100, 0, 0))
    a.mount(a.add(Block(), "nut")["bottom"], far["top"], joint=end)
    a.add(Block(), "wall", at=Frame.at(100, 0, 170))
    found = [f for f in run(a).findings if f.severity is ERROR]
    assert bool(found) is hits
    assert all({"nut", "wall"} == {*f.parts} for f in found)


def test_a_round_roller_is_left_out_and_named() -> None:
    a = turret(-170, 170)
    a.mount(a.add(Disc(), "roller")["under"], a.nodes["mast"]["end"], joint=Joint("roll", "revolute", 0, 360))
    found = run(a, "motion.two-joints").findings
    assert [f for f in found if f.severity is INFO and f.message.endswith("its own axis: roll")]
    assert not [f for f in run(a, "motion.hard-stops").findings if "roll" in f.message]


# The nearest approach ---------------------------------------------------------------------------------------


@pytest.mark.parametrize("seed", range(6))
def test_nearest_approach_agrees_with_brute_force(seed: int) -> None:
    """A bar turns near three posts. The gap to each is measured at every half degree."""
    rng = np.random.default_rng(seed)
    a = Assembly("arm")
    base = a.add(Plate(thickness=12.7, size=(60, 60)), "base", at=Frame.at(z=100))
    arm = a.add(RectTube(length=float(rng.uniform(150, 350))), "arm")
    low = float(rng.uniform(-150, 60))
    high = low + float(rng.uniform(40, 90))
    a.mount(arm["bottom"].shifted(x=10), base["top"], joint=Joint("pivot", "revolute", low, high, home=low))
    for n in range(3):
        out, way = rng.uniform(80, 400), rng.uniform(0, 2 * np.pi)
        at = (out * np.cos(way), out * np.sin(way), 0)
        a.add(RectTube(length=200), f"post{n}", at=Frame.looking(at, "+X", "+Z"))
    model = Model(Context(a))
    searcher = Searcher(model, 2.5)
    result = searcher.search(("pivot",), 0.25, set())
    hit = {path for pair in (*result.clashes, *searcher.home_clashes()) for path in pair}
    parts = {p.path: p for p in model.at("home")}
    best = np.inf
    for post in (p for path, p in parts.items() if path.startswith("post") and path not in hit):
        poses = [searcher.moves.values({"pivot": float(v)}) for v in np.arange(low, high + 0.25, 0.5)]
        gaps = [model.distance(searcher.moves.place(parts["arm"], pose), post) for pose in poses]
        if min(gaps[0], gaps[-1]) > 0.5 and max(gaps) - min(gaps) > 3:  # else a stop, or always beside it
            best = min(best, *gaps)
    found = searcher.closest(result)
    assert (np.inf if found is None else found[0]) == pytest.approx(best, abs=0.6)


def test_nearest_approach_in_the_middle_of_travel_is_reported() -> None:
    """A bar whose tip is 290 mm from its pivot passes a 40 mm post that stands 340 mm away, at 45 degrees."""
    a = Assembly("arm")
    base = a.add(Plate(thickness=12.7, size=(60, 60)), "base", at=Frame.at(z=100))
    arm = a.add(Plate(thickness=10, size=(300, 20)), "arm")
    a.mount(arm["bottom"].shifted(x=-140), base["top"], joint=Joint("pivot", "revolute", 0, 90))
    way = np.radians(45)
    x, y = 340 * np.cos(way), 340 * np.sin(way)
    a.add(Rod(length=200, diameter=40), "post", at=Frame.at(float(x), float(y), 0))
    [said] = [f.message for f in run(a).findings if f.severity is INFO and "closest approach" in f.message]
    number = re.search(r"closest approach is ([\d.]+) mm", said)
    assert number is not None
    assert float(number[1]) == pytest.approx(340 - 20 - 290, abs=0.2)  # the middle of the tip faces the post


# Parts that run side by side ------------------------------------------------------------------------------


def beside(gap: float, wall: Part | None = None) -> Assembly:
    """The cube of ``slider`` rises 300 mm along a wall 400 mm high that is ``gap`` mm from it."""
    a = slider(Block(size=(5, 5, 5)), Frame.at(z=320), upper=300)
    a.add(wall or Block(size=(20, 20, 400)), "rail", at=Frame.at(20 + gap, 0, 0))
    return a


@pytest.mark.parametrize(("gap", "says"), [(0.0, "touching it"), (0.8, "only 0.8 mm from it")])
def test_a_part_that_rubs_along_another_all_the_way_is_reported(gap: float, says: str) -> None:
    design = beside(gap)
    [found] = tight(design)
    assert {*found.parts} == {"cube", "rail"}
    assert "through the whole travel of up" in found.message
    assert says in found.message
    assert found.measured == pytest.approx(gap, abs=0.02)


def test_a_part_that_keeps_its_distance_all_the_way_is_quiet() -> None:
    assert tight(beside(3.0)) == []


def test_two_parts_that_a_join_puts_together_are_meant_to_run_along_each_other() -> None:
    design = beside(0.8)
    design.mount(design.nodes["rail"]["bottom"], design.nodes["cube"]["bottom"], contact="clear")
    assert tight(design) == []


@dataclass(eq=False, kw_only=True)
class Slide(Block):
    """A block that the catalog knows as something that runs along a tube."""

    @property
    def catalog_id(self) -> str:
        return BLOCK


def test_a_bearing_block_is_made_to_run_along_another_part() -> None:
    assert tight(beside(0.4, Slide(size=(20, 20, 400)))) == []


def test_every_part_that_rubs_is_in_one_finding() -> None:
    design = beside(0.5)
    design.add(Block(size=(20, 20, 400)), "guard", at=Frame.at(-20.2, 0, 0))
    [found] = tight(design)
    assert {*found.parts} == {"cube", "rail", "guard"}
    assert found.measured == pytest.approx(0.2, abs=0.02)  # the nearest comes first
    assert "So does cube along rail (0.5 mm)" in found.message


@pytest.mark.parametrize("on_axis", [True, False])
def test_neighbours_on_one_pivot_may_be_close_but_a_plate_under_the_arm_may_not(on_axis: bool) -> None:
    """The arm turns on a post, 0.6 mm over a second arm on the same post, or over a wide plate."""
    a = Assembly("pivot")
    post = a.add(Rod(length=60), "post", at=Frame.identity())
    arm = a.add(Arm(length=300), "arm")
    a.on_shaft(arm["bore"], post["axis"], at=30, joint=Joint("turn", "revolute", 0, 90))
    low = float(Model(Context(a)).boxes([p for p in a.parts() if p.path == "arm"])[0, 2])
    if on_axis:
        under = a.add(Arm(length=300), "under", at=Frame.at(z=30))
        high = float(Model(Context(a)).boxes([p for p in a.parts() if p.path == "under"])[0, 5])
        under.fixed_at = Frame.at(z=30 + low - 0.6 - high)
    else:
        a.add(Block(size=(900, 900, 5)), "under", at=Frame.at(400, 0, low - 5.6))
    assert [{*f.parts} for f in tight(a)] == ([] if on_axis else [{"arm", "under"}])


# Two joints that must not meet ----------------------------------------------------------------------------


def keep_out(design: Assembly) -> list[Finding]:
    return [f for f in run(design, "motion.two-joints").findings if f.severity is WARNING]


def test_the_warning_for_two_joints_is_a_rule_that_a_programmer_can_write() -> None:
    """The wrist hangs 140 mm below its pivot when it points straight down, and the base is 110 mm lower."""
    [found] = keep_out(lift(wrist=True))
    (low, high), (down, up) = found.data["keep_out"]
    assert found.data["joints"] == ["height", "wrist"]
    assert (low, down) == (0, -90)
    assert high == pytest.approx(110, abs=2)
    assert (
        f"height is from 0 to {np.ceil(high):g} mm and wrist is from -90 to {np.ceil(up):g} deg"
        in found.message
    )
    assert f"while height is from 0 to {np.ceil(high):g} mm, keep wrist above {np.ceil(up):g}" in found.fix


@pytest.mark.parametrize("design", [lambda: lift(wrist=True), lambda: turret(-170, 170)])
def test_nothing_collides_outside_the_ranges_that_are_given(design: Any) -> None:
    """Every pose of a fine grid, compared with the boxes."""
    a = design()
    model = Model(Context(a, team=load_profile()))
    searcher = Searcher(model, 2.5)
    found = keep_out(a)
    names, parts = found[0].data["joints"], {p.path: p for p in searcher.parts}
    values = [np.linspace(searcher.moves.joints[n].lower, searcher.moves.joints[n].upper, 46) for n in names]
    inside, hits = 0, 0
    for x in values[0]:
        for y in values[1]:
            pose = searcher.moves.values({names[0]: float(x), names[1]: float(y)})
            one, two = (searcher.moves.place(parts[p], pose) for p in found[0].parts[:2])
            boxes = [f.data["keep_out"] for f in found]
            safe = not any(lo[0] <= x <= lo[1] and hi[0] <= y <= hi[1] for lo, hi in boxes)
            if model.overlap(one, two, exact=False) is not None:
                hits += 1
                inside += not safe
    assert hits > 10
    assert inside == hits


def test_two_separate_places_are_two_warnings() -> None:
    """A second mast on the other side is met at the other end of the turret's travel."""
    a = turret(-120, 120)
    a.nodes["mast"].fixed_at = Frame.looking((-100, 173, 112.7), "+X", "+Z")
    other = RectTube(length=120)
    a.add(other, "other_mast", at=Frame.looking((-100, -173, 112.7), "+X", "+Z"))
    found = keep_out(a)
    assert sorted(({*f.parts} - {"launcher"}).pop() for f in found) == ["mast", "other_mast"]
    spans = sorted(f.data["keep_out"][0] for f in found)
    assert spans[0][1] < 0 < spans[1][0]


def test_a_missing_hard_stop_names_the_parts_that_the_joint_moves() -> None:
    """So the viewer has something to show."""
    [found] = [
        f for f in run(slider(Block(), Frame.at(300)), "motion.hard-stops").findings if f.severity is ERROR
    ]
    assert found.parts == ("cube",)
