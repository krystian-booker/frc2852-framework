"""The motion search against hand-worked positions, brute force and the assembly's own positions."""

from __future__ import annotations

import re
from collections.abc import Mapping
from dataclasses import dataclass

import numpy as np
import pytest
from test_planted_faults import Arm, Block, Rod, lift

from frccad.checks import motion  # noqa: F401 - registers the checks
from frccad.checks.context import Context
from frccad.checks.findings import CheckResult, Severity, run_checks
from frccad.checks.geometry import Model, parts_at
from frccad.checks.motion import Kinematics, Searcher
from frccad.core.assembly import Assembly, Joint
from frccad.core.frames import Frame
from frccad.core.interfaces import Face, Hole, Interface
from frccad.parts.stock import Plate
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
    endless = slider(Block(), Frame.at(300, 0, 0), upper=float("inf"))
    assert [f.severity for f in run(endless).findings] == [Severity.UNRESOLVED]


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
