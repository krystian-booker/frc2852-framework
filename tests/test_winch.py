"""The winch, against sums worked by hand, and with faults put in on purpose."""

import math

import pytest

from frccad.calc.rope import Rope
from frccad.checks.suite import validate
from frccad.core.assembly import Assembly, Node
from frccad.core.frames import Frame
from frccad.core.geometry import mesh
from frccad.export.bom import build_bom, hardware_list
from frccad.generators.winch import WinchPlan, WoundRope, plan_winch
from frccad.parts.stock import Plate, RectTube
from frccad.units import inch
from frccad.values import Sourced, Status

THICK = inch(0.25)


@pytest.fixture(scope="module")
def climb() -> WinchPlan:
    """A 55 kg robot, half a metre up in three seconds."""
    return plan_winch(mass_kg=55, travel=500, seconds=3)


def between_plates(plan: WinchPlan, spare: float = 0.0, **settings) -> tuple[Assembly, Node, Node, Node]:
    """The winch between two plates that stand along X and look along Y."""
    robot = Assembly("two plates")
    plates = []
    for name, y in (("near", 0.0), ("far", plan.gap + spare + THICK)):
        part = Plate(thickness=THICK, size=(150, 120), material="6061-T6", name=name)
        plates.append(robot.add(part, name, at=Frame.looking((0, y, 200), "-Y", "+X")))
    near, far = plates
    settings = {"to": (plan.drum.diameter_at(1) / 2, plan.travel + 100), **settings}
    rope = plan.install(robot, near=near["top"], far=far["top"], **settings)
    return robot, near, far, rope


# The sums -------------------------------------------------------------------------------------------------


def test_the_forces_are_what_a_sum_by_hand_gives(climb: WinchPlan) -> None:
    assert climb.load_n == pytest.approx(55 * 9.80665)
    box = climb.gearbox.gearbox
    assert (box.motor, box.stages, climb.gearbox.current_limit_a) == ("rev.neo-v1-1", (5, 4), 40)
    # REV: 2.6 N-m at 105 A and 1.8 A with no load. In a jam, friction in the gearbox takes none of it.
    motor = 2.6 * (40 - 1.8) / (105 - 1.8)
    pull = motor * 20 / ((31.75 + 3) / 2000)
    assert climb.pull_at_limit_n == pytest.approx(pull, rel=0.01)
    # Each 3 mm of tube, 1.5875 mm thick, holds the pull of one turn on either side of the drum.
    assert climb.crush_mpa == pytest.approx(pull / (3 * 1.5875), rel=0.01)


def test_the_rope_is_judged_with_its_knot(climb: WinchPlan) -> None:
    # REV sells the cord as "1500 lb+"; a knot leaves 40 % of it.
    assert climb.breaks_at_n.value == pytest.approx(0.4 * 1500 * 4.44822, rel=0.001)
    assert not climb.breaks_at_n.status.is_firm


def test_the_turns_and_the_length_add_up(climb: WinchPlan) -> None:
    around = math.pi * 34.75
    assert climb.turns_at(0) == pytest.approx(8)
    assert climb.turns_at(500) == pytest.approx(8 + 500 / around)
    assert climb.on_drum == pytest.approx(8 * around + 500)
    assert climb.wrap_deg == 8 * 360
    assert climb.turns_at(500) <= 0.8 * climb.drum.turns_per_layer  # rope guided by hand lies loosely


def test_a_second_layer_takes_the_rest_on_a_bigger_circle() -> None:
    plan = plan_winch(mass_kg=20, travel=2500, seconds=5, layers=2)
    per_layer, first, second = plan.drum.turns_per_layer, math.pi * 34.75, math.pi * 40.75
    left = 8 * first + 2500 - per_layer * first
    assert left > 0
    assert plan.turns_at(2500) == pytest.approx(per_layer + left / second)
    assert any("dig in" in p for p in plan.problems)
    one = plan_winch(mass_kg=20, travel=2500, seconds=5)
    assert plan.drum.width < one.drum.width
    # The gearbox has to lift from the outer layer, where the rope pulls on a longer lever.
    assert plan.gearbox.gearbox.load_torque_nm == pytest.approx(plan.load_n * 0.04075 / 2)


def test_it_says_which_knots_hold_and_what_the_simple_one_leaves(climb: WinchPlan) -> None:
    """RYA: a simple overhand knot can take 80 % of the strength. US Sailing: a plain bowline slips."""
    robot, *_ = between_plates(climb)
    left = 0.2 * 1500 * 4.44822
    assert left < climb.safety_factor * climb.load_n  # so the margin that the plan asks for would be gone
    for said in (climb.text(), " ".join(robot.notes)):
        assert "a figure 8 or a water bowline" in said
        assert f"overhand knot: the rope may then break at {left:.0f} N, 2.5 times the load" in said
        assert "Not a plain bowline: it slips" in said


def test_what_the_gearbox_selection_warns_of_is_passed_on() -> None:
    plan = plan_winch(mass_kg=55, travel=500, seconds=3, motors=["rev.neo-550"])
    slow, weak = plan.gearbox.warnings
    assert "in hand" in slow
    assert "1.02 times what holds the load still" in weak  # power.motor-strength wants 1.25
    robot, *_ = between_plates(plan)
    for warned in (slow, weak):
        assert warned in plan.text().splitlines()
        assert f"winch: {warned}" in robot.notes


def test_the_brake_holds_more_than_the_load(climb: WinchPlan) -> None:
    assert climb.gearbox.gearbox.brake != "none"
    assert climb.gearbox.gearbox.load_torque_nm == pytest.approx(climb.load_n * 0.03475 / 2)
    assert "no brake" not in climb.text()


# The rope as a part ---------------------------------------------------------------------------------------


@pytest.mark.parametrize("wound", ["ccw", "cw"])
@pytest.mark.parametrize("turns", [3.0, 12.5, 20.0])
def test_the_rope_leaves_the_drum_along_a_tangent_and_reaches_the_hook(climb, wound, turns) -> None:
    drum = plan_winch(mass_kg=20, travel=2500, seconds=5, layers=2).drum if turns > 16 else climb.drum
    rope = WoundRope(drum=drum, turns=turns, to=(-120, 250), wound=wound)
    (x, y), z = rope.leaves
    dx, dy = rope.run
    assert math.hypot(x, y) == pytest.approx(drum.diameter_at(rope.layer) / 2)
    assert x * dx + y * dy == pytest.approx(0, abs=1e-6)  # square to the radius
    assert (x + dx, y + dy) == pytest.approx((-120, 250))
    turning = x * dy - y * dx  # above zero when the rope goes on round to the left
    assert (turning > 0) is (wound == "ccw")
    assert 0 < z < drum.width


def test_rope_that_does_not_fit_is_refused(climb: WinchPlan) -> None:
    with pytest.raises(ValueError, match="do not fit"):
        WoundRope(drum=climb.drum, turns=climb.drum.layers * climb.drum.turns_per_layer + 1, to=(0, 200))
    with pytest.raises(ValueError, match="outside the drum's flanges"):
        WoundRope(drum=climb.drum, turns=8, to=(0, 20))


# Building it ----------------------------------------------------------------------------------------------


def errors(robot: Assembly, *only: str) -> list[str]:
    found = validate(robot, only=only).findings()
    return [f.message for f in found if f.severity.value == "error"]


@pytest.mark.slow
@pytest.mark.parametrize(
    ("job", "settings"),
    [
        ({"mass_kg": 55, "travel": 500, "seconds": 3}, {}),
        ({"mass_kg": 55, "travel": 500, "seconds": 3}, {"wound": "ccw", "to": (0, -300), "drawn_in": 500}),
        ({"mass_kg": 20, "travel": 2500, "seconds": 5, "layers": 2}, {"drawn_in": 2500, "turn": 90}),
    ],
)
def test_it_fits_between_two_plates_at_their_least_distance(job, settings) -> None:
    robot, *_ = between_plates(plan_winch(**job), **settings)
    # The two plates hang in the air here, so what holds the whole thing together is not judged.
    assert errors(robot, "geometry", "power", "performance", "fastening", "manufacturing") == []


def along(robot: Assembly, name: str) -> tuple[float, float]:
    """From where to where a part of the winch reaches along the shaft."""
    part = next(p for p in robot.parts() if p.path == name)
    ys = [part.frame.point(tuple(v))[1] for v in mesh(part.part).vertices]
    return min(ys), max(ys)


@pytest.mark.parametrize("job", [{}, {"mass_kg": 20, "travel": 2500, "seconds": 5, "layers": 2}])
def test_no_screw_of_a_hub_can_be_under_the_rope(climb: WinchPlan, job) -> None:
    """The threads are somewhere in the plug, and nobody publishes where. So no plug may reach the rope."""
    plan = plan_winch(**job) if job else climb
    robot, *_ = between_plates(plan, drawn_in=plan.travel)
    near, far = along(robot, "winch_near_hub"), along(robot, "winch_far_hub")
    rope, tube = along(robot, "winch_rope"), along(robot, "winch_drum")
    assert near[1] < rope[0]
    assert rope[1] < far[0]
    assert far[0] - near[1] > plan.drum.width  # also where the rope could wander to
    # The tube covers both plugs, all but their flanges, and the collars cover the tube.
    assert (tube[0] - near[0], far[1] - tube[1]) == pytest.approx((0.083 * 25.4, 0.083 * 25.4), abs=0.01)
    assert along(robot, "winch_near_flange")[0] == pytest.approx(tube[0], abs=0.01)
    assert along(robot, "winch_far_flange")[1] == pytest.approx(tube[1], abs=0.01)


def test_the_screws_of_the_hubs_are_asked_for_and_not_called_checked(climb: WinchPlan) -> None:
    robot, *_ = between_plates(climb)
    notes = " ".join(robot.notes)
    assert "does not say how far the holes are from the flange, so mark them from the hub" in notes
    # 1/16 in of tube, and 0.27 in from the 1.123 in plug to the corners of a 0.504 in hex: 0.333 in.
    # The kit's screws are 3/8 in, so nobody may be told to use those.
    assert "two 10-32 x 1/4 in button head screws, through" in notes
    assert "Do not use the 3/8 in screws from its kit" in notes
    assert notes.count("3/8") == notes.count("Do not use the 3/8 in screws")
    found = validate(robot, only=["robot.representation", "fastening.held"]).findings()
    unknown = " ".join(f.message for f in found if f.severity.value == "unresolved")
    assert "threaded holes: not drawn; mark them from the hub itself" in unknown
    # The job card of the tube shows no hole. It has the part's name on top of every page.
    assert robot.nodes["winch_drum"].item.name == "Winch drum (drill it from its hubs)"
    held = " ".join(f.message for f in found if f.check == "fastening.held")
    assert "winch_drum, winch_near_flange, winch_far_flange (two 10-32 x 1/4 in button head screws" in held
    (screws,) = [h for h in hardware_list(robot).lines if "hub of the drum" in h.style]
    assert (screws.thread, screws.length_mm, screws.quantity) == ("10-32", pytest.approx(inch(1 / 4)), 4)


def test_the_rope_starts_through_the_near_flange_and_its_knot_has_a_place(climb: WinchPlan) -> None:
    robot, *_ = between_plates(climb)
    near, far = (
        next(p for p in robot.parts() if p.path == f"winch_{end}_flange").part.shape()
        for end in ("near", "far")
    )
    (told,) = [n for n in robot.notes if "starts through the notch in the near flange" in n]
    assert "no hub screw is in that slot before you drill the collar" in told
    rope = climb.rope.diameter
    # On the tube, where the rope lies: through the disc of the near flange, and into the slot behind it.
    on_tube = 31.75 / 2 + rope / 2 + 0.2
    assert not near.is_inside((on_tube, 0, 2.5))
    assert not near.is_inside((on_tube, 2 * rope, 12))
    assert far.is_inside((on_tube, 0, 2.5))
    assert far.is_inside((on_tube, 0, 12))


@pytest.mark.parametrize("drawn_in", [0.0, 500.0])
def test_the_rope_stays_between_the_flanges(climb: WinchPlan, drawn_in: float) -> None:
    robot, *_ = between_plates(climb, drawn_in=drawn_in)
    near, far, rope = (along(robot, f"winch_{name}") for name in ("near_flange", "far_flange", "rope"))
    assert near[1] - 0.01 <= rope[0]
    assert rope[1] <= far[0] + 0.01
    assert rope[1] - rope[0] == pytest.approx(climb.turns_at(drawn_in) * 3, abs=0.01)


@pytest.mark.parametrize("drawn_in", [0.0, 500.0])
def test_it_says_how_much_rope_to_cut(climb: WinchPlan, drawn_in: float) -> None:
    """The same rope whichever moment is drawn: eight turns, half a metre, and 100 mm up to the hook."""
    height = 100 + 500 - drawn_in
    robot, *_ = between_plates(climb, to=(34.75 / 2, height), drawn_in=drawn_in)
    length = 8 * math.pi * 34.75 + 500 + 100
    asked = f"{length:.0f} mm ({length / 25.4:.1f} in)"
    assert any(f"cut the rope {asked} long" in note for note in robot.notes)
    assert any("up to the point" in note and "add the rope from the pulley" in note for note in robot.notes)
    (line,) = [line for line in build_bom(robot).lines if line.component_id == "rev.uhmwpe-cord"]
    assert asked in line.name
    assert f"{length / 1000:.2f} m in all" in " ".join(line.notes)


def test_rope_past_a_pulley_is_counted(climb: WinchPlan) -> None:
    """A pulley 200 mm above the drum, and the hook 700 mm from it before the winch draws in 500."""
    robot, _, _, rope = between_plates(climb, to=(34.75 / 2, 200), beyond=700)
    length = 8 * math.pi * 34.75 + 200 + 700
    assert isinstance(rope.item, WoundRope)
    assert rope.item.nominal_length == pytest.approx(length)
    assert any(f"cut the rope {length:.0f} mm" in note for note in robot.notes)
    assert any("200 mm to the pulley, and 700 mm from there to the load" in note for note in robot.notes)
    with pytest.raises(ValueError, match="450 mm from the pulley and the winch still draws in 500 mm"):
        between_plates(climb, to=(34.75 / 2, 200), beyond=450)
    between_plates(climb, to=(34.75 / 2, 200), beyond=450, drawn_in=100)


def test_a_rope_shorter_than_what_the_winch_winds_in_is_refused(climb: WinchPlan) -> None:
    """The parts list said to cut 1073 mm, and the drum winds in 1373."""
    with pytest.raises(ValueError, match="ends 200 mm from the drum and the winch still draws in 500 mm"):
        between_plates(climb, to=(34.75 / 2, 200))
    for drawn_in in (0.0, 300.0):
        robot, *_, rope = between_plates(climb, to=(34.75 / 2, 501 - drawn_in), drawn_in=drawn_in)
        assert isinstance(rope.item, WoundRope)
        assert rope.item.nominal_length == pytest.approx(climb.on_drum + 1)
        assert any("with all 500 mm wound in, the load is 1 mm from the drum" in n for n in robot.notes)


def test_the_length_of_a_rope_counts_each_layer_at_its_own_diameter() -> None:
    drum = plan_winch(mass_kg=20, travel=2500, seconds=5, layers=2).drum
    turns = drum.turns_per_layer + 2.5
    rope = WoundRope(drum=drum, turns=turns, to=(40.75 / 2, 300))
    wound = math.pi * (drum.turns_per_layer * 34.75 + 2.5 * 40.75)
    assert rope.nominal_length == pytest.approx(wound + 300)


@pytest.mark.slow
def test_two_winches_that_differ_share_no_name() -> None:
    """Nobody may make the flange of one in place of the flange of the other."""
    robot = Assembly("two winches")
    for y, name, job in ((0, "left", (55, 500, 3, 1)), (600, "right", (20, 2500, 5, 2))):
        mass, travel, seconds, layers = job
        plan = plan_winch(mass_kg=mass, travel=travel, seconds=seconds, layers=layers)
        plates = []
        for side, at in (("near", y), ("far", y + plan.gap + THICK)):
            part = Plate(thickness=THICK, size=(150, 120), material="6061-T6", name=f"{name} {side} plate")
            frame = Frame.looking((0, at, 200), "-Y", "+X")
            plates.append(robot.add(part, f"{name}_{side}", at=frame)["top"])
        to = (plan.drum.barrel, travel + 100)
        plan.install(robot, near=plates[0], far=plates[1], to=to, name=f"{name}_winch")
    assert errors(robot, "manufacturing.part-names") == []
    names = {p.part.description for p in robot.parts()}
    assert {"Left winch flange, near", "Right winch flange, near", "Right winch drum core"} <= names


@pytest.mark.parametrize("wound", ["ccw", "cw"])
def test_the_rope_goes_where_it_was_sent(climb: WinchPlan, wound) -> None:
    """``to`` and ``wound`` are as seen from outside the near plate, which here looks along -Y."""
    robot, _, _, rope = between_plates(climb, to=(-60, 600), wound=wound)
    end = robot.locate(rope) @ rope["load"].frame
    assert (end.origin[0], end.origin[2]) == pytest.approx((-60, 200 + 600))
    cord = rope.item
    assert isinstance(cord, WoundRope)
    (x, y), z = cord.leaves
    left = robot.locate(rope).point((x, y, z))
    dx, dz = end.origin[0] - left[0], end.origin[2] - left[2]
    # From -Y, x runs to the right and z up, so a turn from x to z is counter-clockwise.
    assert (left[0] * dz - (left[2] - 200) * dx > 0) is (wound == "ccw")


def test_the_shaft_is_loaded_with_the_whole_pull(climb: WinchPlan) -> None:
    """Between the gearbox and the bearing, the far hub's push splits by the lever rule."""
    robot, *_ = between_plates(climb)
    found = validate(robot, only=["performance.shaft-strength"]).findings()
    judged = [f for f in found if "stress_mpa" in f.data]
    assert len(judged) == 2  # all of it at one hub, and then all at the other
    for f in judged:
        assert sum(s["load_n"] for s in f.data["supports"].values()) == pytest.approx(
            climb.pull_at_limit_n, rel=0.01
        )


# Faults ---------------------------------------------------------------------------------------------------


def test_a_load_too_heavy_for_the_rope_is_refused() -> None:
    with pytest.raises(ValueError, match=r"may carry 890 N .* load is 981 N: use thicker rope"):
        plan_winch(mass_kg=100, travel=500, seconds=5)


def test_a_motor_that_could_break_the_rope_gets_a_lower_limit(monkeypatch) -> None:
    thin = Rope("thin cord", 3.0, Sourced(2000.0, Status.ESTIMATED))  # 800 N with a knot in it
    monkeypatch.setattr(Rope, "of", lambda *_: thin)
    job = {"mass_kg": 45, "travel": 500, "seconds": 5, "motors": ["rev.neo-v1-1"], "safety_factor": 1.5}
    plan = plan_winch(**job)
    assert 441 < plan.pull_at_limit_n <= 800  # N: more than the load, and no more than the rope takes
    assert plan.gearbox.current_limit_a < 40


def test_rope_with_unknown_strength_is_not_trusted() -> None:
    with pytest.raises(Exception, match="working load"):
        plan_winch(mass_kg=20, travel=500, seconds=3, rope=("ttb.dyneema-rope", None))


def test_too_few_turns_on_the_drum_are_refused() -> None:
    with pytest.raises(ValueError, match="at least 3 turns"):
        plan_winch(mass_kg=55, travel=500, seconds=3, spare_turns=1)


def test_a_winch_without_a_brake_says_that_it_lets_go() -> None:
    plan = plan_winch(mass_kg=55, travel=500, seconds=3, hold_unpowered=False, motors=["rev.neo-v1-1"])
    assert plan.gearbox.gearbox.brake == "none"
    assert "comes down when the power goes off" in plan.text()


def test_a_drum_that_the_rope_would_crush_is_named(climb: WinchPlan) -> None:
    assert climb.problems == []
    job = {"mass_kg": 60, "travel": 500, "seconds": 5, "motors": ["rev.neo-vortex"]}
    said = next(p for p in plan_winch(**job).problems if "squeezes the drum's wall" in p)
    limit = int(said.split("current_limit_a=")[1])
    assert plan_winch(**job, current_limit_a=limit).problems == []


@pytest.mark.parametrize(("kg", "tight"), [(61, False), (64, True)])
def test_an_advised_limit_does_not_crush_the_drum_and_says_when_little_is_left(
    kg: float, tight: bool
) -> None:
    """It once said that no limit helps when one did, and skipped the better of two."""
    job = {"mass_kg": kg, "travel": 500, "seconds": 5}
    plan = plan_winch(**job)
    advised = plan_winch(**job, current_limit_a=plan.eased_a).problems
    assert not [p for p in advised if "squeezes" in p]
    assert bool([p for p in advised if p.startswith("tight")]) is tight
    assert ("has little to spare" in " ".join(plan.problems)) is tight


def test_plates_too_close_together_are_refused(climb: WinchPlan) -> None:
    with pytest.raises(ValueError, match=r"are 99\.6 mm apart inside, and this winch needs 104\.6 mm"):
        between_plates(climb, spare=-5)


def test_a_tube_cannot_be_the_near_plate(climb: WinchPlan) -> None:
    robot = Assembly("tube")
    tube = robot.add(RectTube(length=200), "tube")
    far = robot.add(Plate(thickness=THICK, size=(150, 120), material="6061-T6"), "far", at=Frame.at(z=100))
    with pytest.raises(TypeError, match="face of a Plate"):
        climb.install(robot, near=tube["top"].shifted(x=100), far=far["bottom"], to=(0, 600))
