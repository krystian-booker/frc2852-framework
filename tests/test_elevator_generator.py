"""The elevator generator: hand calculations, geometry at every height, planted faults, the demonstration."""

import math
import re
from dataclasses import replace

import numpy as np
import pytest

from frccad.checks.findings import Severity
from frccad.checks.suite import validate
from frccad.core.assembly import Assembly, Joint, Node, Ref
from frccad.core.features import MadePart
from frccad.core.frames import Frame
from frccad.core.geometry import mesh
from frccad.design import Design, load_design
from frccad.export.bom import build_bom
from frccad.generators import elevator as made
from frccad.generators.elevator import Lift, bearing_blocks, elevator, slide, stage
from frccad.parts.elevator import ChainTab, ConnectingLink, ElevatorBlock, LiftChain, StopPuck, Turnbuckle
from frccad.parts.stock import RectTube
from frccad.units import inch

PITCH = inch(0.25)  # of #25 chain
G = 9.80665


def build(travel: float = 800, width: float = inch(20), **options) -> tuple[Assembly, Lift]:
    robot = Assembly("test")
    options = {"carried_kg": 5, "seconds": 1.3, "motors": ["rev.neo-vortex"]} | options
    lift = elevator(robot, width=width, travel=travel, at=Frame.at(z=inch(2)), **options)
    robot.configure("starting", elevator=0)
    robot.configure("extended", elevator=lift.joint.upper)
    return robot, lift


def inside(robot: Assembly, name: str) -> Assembly:
    item = robot.nodes[name].item
    assert isinstance(item, Assembly)
    return item


def errors(robot: Assembly, *only: str) -> list[str]:
    found = validate(robot, only=only).findings()
    return [f"{f.check}: {f.message}" for f in found if f.severity.value == "error"]


@pytest.fixture(scope="module")
def two() -> tuple[Assembly, Lift]:
    return build()


def heights(robot: Assembly, pose: float) -> dict[str, float]:
    return {
        name: robot.locate(node, robot.pose({"elevator": pose})).origin[2]
        for name, node in robot.nodes.items()
    }


# Parts ----------------------------------------------------------------------------------------------------


def test_the_block_touches_the_next_tube_with_all_its_rollers() -> None:
    """The numbers read from REV's CAD have to agree with REV's own 1/2 in gap between 1 in wide tubes."""
    block = ElevatorBlock()
    assert ElevatorBlock.gap() == pytest.approx(inch(0.5))
    front = block.dim("face_roller_height") - block.dim("face_roller_diameter") / 2
    assert front == pytest.approx(0, abs=0.01)  # level with the face that the block itself sits on
    side = block.dim("side_roller_offset") + block.dim("side_roller_diameter") / 2
    assert side == pytest.approx(inch(0.5 + 0.5), abs=0.02)


@pytest.mark.parametrize("part", [ElevatorBlock(), StopPuck(), ChainTab(), ConnectingLink(), Turnbuckle()])
def test_every_part_is_one_sound_solid(part) -> None:
    assert len(part.shape().solids()) == 1
    assert part.shape().is_valid


def test_a_chain_tab_takes_the_place_of_whole_links() -> None:
    tab = ChainTab(pitches=8)
    pins = [h.y for h in tab.holes if h.hole.diameter < 3]
    assert max(pins) - min(pins) == pytest.approx(8 * PITCH)
    # By hand: the 0.091 in pin shears out two strips, from its hole to the plate's edge. 6061-T6 breaks at
    # 262 MPa at least, and at 0.6 of that in shear.
    strip = (PITCH - inch(0.237) / 2 - 0.2 - inch(0.091) / 2) * inch(0.125)
    strength = tab.strength_n().require("strength", "chain tab")
    assert strength == pytest.approx(2 * strip * 0.6 * 262, rel=0.03)
    assert strength > 3 * 623  # three times the working load of #25 chain, 140 lbf
    with pytest.raises(ValueError, match="at least 7"):
        ChainTab(pitches=6)


# Motion and forces ----------------------------------------------------------------------------------------


def test_the_carriage_rises_twice_as_far_as_the_first_stage(two) -> None:
    robot, lift = two
    down, up = heights(robot, 0), heights(robot, lift.joint.upper)
    assert up["elevator_stage"] - down["elevator_stage"] == pytest.approx(400)
    assert up["elevator_carriage"] - down["elevator_carriage"] == pytest.approx(800)
    assert up["elevator_fixed"] == down["elevator_fixed"]


def test_the_chain_pulls_the_first_stage_once_and_the_carriage_twice(two) -> None:
    """Virtual work: the carriage goes twice as fast as the chain, so it counts double, and four times to
    speed up."""
    robot, lift = two
    first, last = (s.mass_kg for s in lift.model.stages)
    weights = {
        name: sum(p.part.mass_properties().mass.value or 0 for p in robot.parts() if p.path.startswith(name))
        for name in ("elevator_stage", "elevator_carriage")
    }
    assert first == pytest.approx(weights["elevator_stage"])
    assert last == pytest.approx(weights["elevator_carriage"] + 5)
    felt = lift.model.phases()[0]
    assert felt.rope_force_n == pytest.approx((first + 2 * last) * G, rel=1e-4)
    assert felt.rope_mass_kg == pytest.approx(first + 4 * last)


def test_the_move_takes_as_long_as_a_hand_calculation_says(two) -> None:
    """Speed up at the current limit, run at the speed the motor reaches under this load, then slow down."""
    _, lift = two
    felt, ratio = lift.model.phases()[0], lift.drive.gearbox.gearbox.ratio
    radius = PITCH / math.sin(math.pi / 16) / 2000  # of a 16 tooth sprocket, in metres
    jam = lift.drive.peak_torque_nm / radius
    assert jam == pytest.approx(lift.drive.link.pull, rel=1e-3)
    kept = 0.9**2  # of the torque, after the two gear sets in the 9:1. None of it is taken off in a jam
    pull = kept * jam
    up = (pull - felt.rope_force_n) / felt.rope_mass_kg
    down = (pull + felt.rope_force_n) / felt.rope_mass_kg
    assert ratio == 9
    # REV's figures for a NEO Vortex are 6784 rpm free and 3.6 N-m stalled.
    share = felt.rope_force_n * radius / ratio / kept / 3.6
    speed = 6784 * (1 - share) / ratio * 2 * math.pi / 60 * radius
    even = 0.4 - speed**2 / 2 / up - speed**2 / 2 / down
    assert even > 0
    assert lift.seconds == pytest.approx(speed / up + even / speed + speed / down, rel=0.05)
    assert any("inertia" in note for note in lift.notes)  # which nobody publishes, so it is slower than this


# Geometry at every height ---------------------------------------------------------------------------------


@pytest.mark.parametrize("share", [0, 0.37, 1])
def test_the_bearing_blocks_stay_eight_inches_apart(two, share) -> None:
    """Rule ELV-01: a stage that is held over less than 8 in rocks."""
    robot, lift = two
    parts = {p.path: p for p in robot.parts({"elevator": share * lift.joint.upper})}
    for side in ("right", "left"):
        fixed = [p.frame.origin[2] for n, p in parts.items() if n.startswith(f"elevator_fixed/{side}_inner")
                 and isinstance(p.part, ElevatorBlock)]  # fmt: skip
        moving = [p.frame.origin[2] for n, p in parts.items() if n.startswith(f"elevator_stage/{side}_outer")
                  and isinstance(p.part, ElevatorBlock)]  # fmt: skip
        assert (len(fixed), len(moving)) == (2, 2)
        assert min(fixed) - max(moving) >= inch(8) - 1e-6


@pytest.mark.parametrize("stages", [1, 2])
def test_only_the_rollers_touch_the_tubes_of_the_next_stage(stages) -> None:
    """No screw, stop or link comes within 2 mm of an upright that moves past it, at any height."""
    robot, lift = build(stages=stages)
    names = [lift.fixed.name, *(s.name for s in lift.stages)]
    for pose in np.linspace(0, lift.joint.upper, 9):
        parts = [p for p in robot.parts({"elevator": pose}) if not isinstance(p.part, ElevatorBlock)]
        tubes = [p for p in parts if p.path.split("/")[1] in {"right", "left"}]
        for tube in tubes:
            assert isinstance(tube.part, RectTube)
            into = tube.frame.inverse()
            size = np.array([tube.part.length, tube.part.width, tube.part.height]) / 2
            for p in parts:
                mine, other = names.index(tube.path.split("/")[0]), names.index(p.path.split("/")[0])
                if mine == other or abs(tube.frame.origin[1] - p.frame.origin[1]) > 120:
                    continue
                points = (into @ p.frame).points(mesh(p.part).vertices) - [size[0], 0, 0]
                gap = np.linalg.norm(np.maximum(np.abs(points) - size, 0), axis=1).min()
                assert gap > 2, (tube.path, p.path, pose)


def on_strand(robot: Assembly, rider: tuple[str, str], strand: tuple[str, str], pose: float) -> tuple:
    """How far a tab, link or turnbuckle is from a strand, and how much chain is left beyond its two ends."""
    values = robot.pose({"elevator": pose})

    def where(node: str, name: str) -> tuple:
        ref: Ref = robot.nodes[node][name]
        return robot.locate(robot.nodes[node], values) @ ref.frame, ref.interface.spec

    line, run = where(*strand)
    here, body = where(*rider)
    into = line.inverse()
    ends = [into.point(here.point((0, 0, z))) for z in (0, body.length)]
    off = max(math.hypot(x, y) for x, y, _ in ends)
    along = [z for _, _, z in ends]
    return off, min(along), run.length - max(along)


@pytest.mark.parametrize("travel", [500, 800, 1234])
def test_everything_pinned_to_a_chain_stays_on_its_straight_run(travel) -> None:
    robot, lift = build(travel)
    runs = {
        ("elevator_stage", "drive_"): ("elevator_fixed", "drive_chain_up"),
        ("elevator_carriage", "lift_"): ("elevator_stage", "cascade_chain_up"),
        ("elevator_fixed", "anchor_"): ("elevator_stage", "cascade_chain_down"),
    }
    for (node, start), strand in runs.items():
        riders = [n for n in inside(robot, node).exposed if n.startswith(start) and "chain" not in n]
        assert len(riders) == (3 if start == "lift_" else 5)
        for pose in np.linspace(0, lift.joint.upper, 5):
            for name in riders:
                off, low, high = on_strand(robot, (node, name), strand, pose)
                assert off < 0.01, name
                assert min(low, high) > 0, (name, pose)


@pytest.mark.parametrize("travel", [500, 800, 1234])
def test_the_chain_is_cut_to_whole_links_that_a_connecting_link_can_join(travel) -> None:
    """Measured from pin to pin on the finished model. A connecting link needs an inner link on both sides."""
    robot, lift = build(travel)

    def pin(node: str, tab: str, name: str) -> float:
        frame = inside(robot, node)
        part = frame.nodes[tab]
        return (robot.locate(robot.nodes[node]) @ frame.locate(part) @ part[name].frame).origin[2]

    def wheel(node: str, name: str) -> float:
        frame = inside(robot, node)
        return (robot.locate(robot.nodes[node]) @ frame.locate(frame.nodes[name])).origin[2]

    top, low = wheel("elevator_stage", "high_idler_sprocket"), wheel("elevator_stage", "low_idler_sprocket")
    over = (
        2 * top
        - pin("elevator_carriage", "lift_tab", "high_pin")
        - pin("elevator_fixed", "anchor_tab", "high_pin")
    )
    under = (
        pin("elevator_carriage", "lift_tab", "low_pin")
        + pin("elevator_fixed", "anchor_tab", "low_pin")
        - 2 * low
    )
    round_wheel = 8  # links: half of a 16 tooth sprocket
    upper, lower = lift.strands["cascade_chain"]
    assert over / PITCH + round_wheel == pytest.approx(upper + 2, abs=1e-3)  # with two connecting links
    assert under / PITCH + round_wheel == pytest.approx(lower + 3 + 8, abs=1e-3)  # three, and the turnbuckle
    assert all(n % 2 == 1 for pieces in lift.strands.values() for n in pieces)


def test_the_papers_say_how_long_to_cut_each_chain(two) -> None:
    """In links and in inches, in the notes of the design and on the buying list."""
    robot, lift = two
    (drive,), (over, under) = lift.strands["drive_chain"], lift.strands["cascade_chain"]
    loop = inside(robot, "elevator_fixed").nodes["drive_chain"].item
    assert isinstance(loop, LiftChain)
    assert drive == loop.links - 8 - 8 - 3  # a tab, a turnbuckle and three connecting links
    notes = " ".join(robot.notes)
    assert (
        f"elevator: cut the drive chain to {drive} links ({drive / 4:g} in, {drive * 6.35:.0f} mm)" in notes
    )
    assert f"cut the cascade chain to {over} links ({over / 4:g} in" in notes
    assert f" and {under} links ({under / 4:g} in" in notes
    assert f"the cascade piece of {over} links goes over the top sprocket" in notes
    lines = {line.name: line for line in build_bom(robot).lines if line.component_id == "ansi.25-chain"}
    for name, pieces in ((f"cut to {drive} links", [drive]), (f"cut to {over} links", [over, under])):
        (line,) = [line for text, line in lines.items() if name in text]
        assert f"{sum(pieces) * PITCH / 1000:.2f} m in all" in " ".join(line.notes)
        assert line.unit_mass.value == pytest.approx(sum(pieces) * PITCH / 304.8 * 0.09 * 0.45359, rel=1e-3)


def test_a_chain_that_nobody_measured_says_so(two) -> None:
    chain = inside(two[0], "elevator_fixed").nodes["drive_chain"].item
    assert isinstance(chain, LiftChain)
    loop = replace(chain, pieces=())
    assert loop.description == f"#25 chain, loop of {chain.links} links, length to cut unknown"


# The whole thing, and faults that must be found -----------------------------------------------------------


@pytest.mark.parametrize("stages", [1, 2])
def test_nothing_hangs_below_the_uprights_as_it_comes(stages) -> None:
    robot = Assembly("test")
    lift = elevator(robot, width=inch(20), travel=800, carried_kg=5, seconds=1.2, stages=stages)
    lowest = min(p.frame.point(tuple(v))[2] for p in robot.parts() for v in mesh(p.part).vertices)
    assert lowest == pytest.approx(0, abs=0.01)
    assert "gearbox plate reaches" not in " ".join(lift.notes)


def test_an_elevator_without_legs_says_how_far_its_gearbox_hangs_down() -> None:
    robot, lift = build(stages=1, legs=0)
    plate = next(p for p in robot.parts() if p.path == "elevator_fixed/gearbox_plate")
    low = min(plate.frame.point(tuple(v))[2] for v in mesh(plate.part).vertices) - inch(2)
    assert low < -10
    assert f"the gearbox plate reaches {math.ceil(-low)} mm below the lower end of the uprights" in " ".join(
        lift.notes
    )


@pytest.mark.parametrize(("stages", "travel"), [(1, 500), (2, 800)])
def test_legs_that_are_longer_by_what_the_note_says_are_long_enough(stages: int, travel: float) -> None:
    def said(legs: float) -> list[str]:
        robot = Assembly("lift")
        elevator(robot, width=508, travel=travel, carried_kg=5, seconds=1.2, stages=stages, legs=legs)
        return re.findall(r"gearbox plate reaches (\d+) mm below", " ".join(robot.notes))

    (short,) = said(0)
    assert said(int(short) - 1) == ["1"]
    assert said(int(short)) == []


def test_two_elevators_that_differ_share_no_name() -> None:
    """Nobody may make the upright of one in place of the upright of the other."""
    robot = Assembly("two lifts")
    job = {"carried_kg": 5, "seconds": 1, "motors": ["rev.neo-vortex"]}
    elevator(robot, width=406, travel=400, name="scorer", **job)
    elevator(robot, width=381, travel=300, name="rear_lift", stages=1, at=Frame.at(x=400), **job)
    assert errors(robot, "manufacturing.part-names") == []
    made_here = [p.part for p in robot.parts() if isinstance(p.part, MadePart)]
    assert {"Scorer fixed upright", "Rear lift fixed upright", "Rear lift gearbox plate"} <= {
        part.description for part in made_here
    }
    numbers = {part.part_id for part in made_here if part.part_id}
    assert {"SCORER-11", "REAR_LIFT-11"} <= numbers
    assert not any(number.startswith("ELV") for number in numbers)


@pytest.mark.parametrize(
    "options",
    [
        {},
        {"width": inch(15), "travel": 400, "motors": None, "hold_unpowered": True},
        {"stages": 1, "width": inch(14), "travel": 700},
        {"stages": 1, "width": inch(24), "legs": 100},
    ],
)
def test_a_bare_elevator_has_no_errors(options) -> None:
    robot, _ = build(**options)
    assert errors(robot) == []


def test_the_stop_pucks_meet_first_at_the_top(two) -> None:
    robot, _ = two
    said = " ".join(f.message for f in validate(robot, only=["motion.hard-stops"]).findings())
    assert "right_stop meets elevator_fixed/right_stop" in said
    assert re.search("elevator_stage/right (meets|against) elevator_fixed/base", said)


@pytest.mark.parametrize("stages", [1, 2])
def test_the_tube_that_a_stage_lands_on_is_called_a_stop(stages: int) -> None:
    """The uprights rest on it, so it is one. A tube that nothing lands on is not."""
    robot, _ = build(stages=stages)
    found = validate(robot, only=["motion.hard-stops"]).findings(Severity.WARNING, Severity.ERROR)
    assert [f.message for f in found] == []
    named = {p.path: p.part.name for p in robot.parts() if p.path.endswith(("/base", "/bottom", "/top"))}
    landing = {path for path, name in named.items() if name.endswith("lower stop")}
    assert landing == {"elevator_fixed/base", *(["elevator_stage/bottom"] if stages > 1 else [])}


def test_a_missing_stop_is_found(monkeypatch) -> None:
    monkeypatch.setattr(made, "stop_pucks", lambda *_, **__: None)
    robot, _ = build(stages=1)
    found = errors(robot, "motion.hard-stops")
    assert len(found) == 1
    assert "upper" in found[0]


def test_a_tab_beside_its_chain_is_found(monkeypatch) -> None:
    real = made.chain_tab
    monkeypatch.setattr(made, "chain_tab", lambda f, t, face, y, **k: real(f, t, face, y + 3, **k))
    robot, _ = build()
    assert any("tab" in e for e in errors(robot, "structure.claims"))


def test_a_pull_that_dents_the_bearings_is_found() -> None:
    robot, lift = build(current_limit_a=80, travel=1200)
    assert lift.drive.link.pull > 550
    assert any("dented" in e for e in errors(robot, "performance"))


def test_a_stage_that_does_not_fit_is_refused() -> None:
    robot = Assembly("test")
    outer = stage("outer", outside=400, length=600, crosses={"low": 25.4})
    outer.expose("landing", outer.nodes["low"]["top"])
    inner = stage("inner", outside=330, length=600, crosses={"low": 25.4})
    bearing_blocks(inner, 20, inward=False)
    base: Node = robot.add(outer, "outer", at=Frame.identity())
    with pytest.raises(ValueError, match=r"make it 323\.8 mm wide"):
        slide(robot, robot.add(inner, "inner"), base["landing"], joint=Joint("up", "prismatic", 0, 100))


@pytest.mark.parametrize(
    ("change", "says"),
    [
        ({"stages": 3}, "1 or 2 moving stages"),
        ({"width": inch(14)}, "use 381 mm or more"),
        ({"width": 300}, "too narrow for the chains"),
        ({"travel": 0}, "more than zero"),
        ({"carried_kg": 0}, "more than zero"),
    ],
)
def test_what_it_cannot_build_is_refused(change, says) -> None:
    with pytest.raises(ValueError, match=says):
        build(**change)


# The demonstration ----------------------------------------------------------------------------------------


@pytest.mark.parametrize("settings", [{}, {"width": "24in", "travel": "600"}])
def test_the_demonstration_has_no_errors(settings) -> None:
    found = load_design("demo_elevator", settings).validate().findings()
    assert [f"{f.check}: {f.message}" for f in found if f.severity.value == "error"] == []


@pytest.fixture(scope="module")
def demo() -> Design:
    return load_design("demo_elevator", {})


def test_the_ball_is_lifted_a_metre_and_touches_only_its_tray(demo: Design) -> None:
    """A ball of 5.91 in sits in the tray's hole at every height, and nothing else comes within 3 mm of it."""
    robot, radius = demo.assembly, inch(5.91) / 2
    top = robot.joints()["elevator"].upper
    middles = []
    for pose in np.linspace(0, top, 6):
        parts = robot.parts({"elevator": pose})
        middle = np.array(next(p for p in parts if p.path == "tray/fuel").frame.origin)
        middles.append(middle)
        for p in parts:
            if p.path in {"tray/fuel", "tray/shelf"}:
                continue
            near = np.linalg.norm(p.frame.points(mesh(p.part).vertices) - middle, axis=1).min()
            assert near > radius + 3, (p.path, pose)
    assert middles[-1][2] - middles[0][2] == pytest.approx(1000)
    assert np.ptp([m[:2] for m in middles], axis=0) == pytest.approx([0, 0], abs=1e-6)
    shelf = next(p for p in robot.parts() if p.path == "tray/shelf")
    points = shelf.frame.points(mesh(shelf.part).vertices)
    assert np.linalg.norm(points - middles[0], axis=1).min() == pytest.approx(radius, abs=5)
