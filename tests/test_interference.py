"""Real collisions must be found, and parts that only touch must not be reported."""

import math
import time
from dataclasses import dataclass

import pytest

from frccad.checks.context import Context
from frccad.checks.geometry import DEEPEST_INTENDED, Model
from frccad.checks.interference import find_overlaps, intended_contacts, motion_overlaps, near_pairs, sweep
from frccad.core.assembly import Assembly, Joint
from frccad.core.frames import Frame
from frccad.core.part import Part
from frccad.parts.stock import HexShaft, Plate, RectTube, TurnedEnd
from frccad.units import inch


def overlaps(*placed, **options):
    a = Assembly("t")
    for i, (part, frame) in enumerate(placed):
        a.add(part, f"p{i}", at=frame)
    return find_overlaps(a.parts(), **options)


def drilled_plate(diameter):
    plate = Plate(thickness=12, size=(60, 60))
    plate.drill("top", 0, 0, diameter)
    return plate


def test_touching_faces_are_not_a_collision() -> None:
    tube = RectTube(length=200)
    assert overlaps((tube, Frame.identity()), (RectTube(length=200), Frame.at(z=inch(2)))) == []


def test_real_overlap_has_the_right_volume_and_depth() -> None:
    a, b = Plate(thickness=10, size=(50, 50)), Plate(thickness=10, size=(50, 50))
    (hit,) = overlaps((a, Frame.identity()), (b, Frame.at(z=9)))
    assert hit.exact
    assert hit.volume == pytest.approx(2500)
    assert hit.depth == pytest.approx(2 * 2500 / (2 * 2500 + 200), rel=1e-6)
    assert hit.at == pytest.approx((0, 0, 9.5))


@pytest.mark.parametrize("turn", [0, 3.7, 11])
def test_shaft_seated_in_a_same_size_bore_is_contact(turn) -> None:
    shaft = HexShaft(length=60, start_turn=TurnedEnd(12, 30))
    assert overlaps((drilled_plate(12), Frame.identity()), (shaft, Frame.at(z=-5).turned(turn))) == []


@pytest.mark.parametrize("bore", [11.0, 11.6])
def test_shaft_in_an_undersized_bore_is_a_collision(bore) -> None:
    shaft = HexShaft(length=60, start_turn=TurnedEnd(12, 30))
    (hit,) = overlaps((drilled_plate(bore), Frame.identity()), (shaft, Frame.at(z=-5)))
    assert hit.volume == pytest.approx(math.pi / 4 * (12**2 - bore**2) * 12, rel=1e-3)
    assert hit.depth == pytest.approx((12 - bore) / 2, rel=0.05)


def test_a_zero_from_the_kernel_does_not_clear_a_real_overlap(monkeypatch) -> None:
    """Open CASCADE was measured returning zero, with no error, for parts that do intersect."""
    from frccad.checks import interference

    monkeypatch.setattr(interference, "exact_overlap", lambda a, b: (0.0, 0.0, (0.0, 0.0, 0.0)))
    a, b = Plate(thickness=10, size=(50, 50)), Plate(thickness=10, size=(50, 50))
    (hit,) = overlaps((a, Frame.identity()), (b, Frame.at(z=9)))
    assert not hit.exact
    assert hit.volume == pytest.approx(2500)
    shaft = HexShaft(length=60, start_turn=TurnedEnd(12, 30))
    assert overlaps((drilled_plate(12), Frame.identity()), (shaft, Frame.at(z=-5).turned(7))) == []


def test_small_interference_is_found() -> None:
    shaft = HexShaft(length=60, start_turn=TurnedEnd(12, 30))
    (hit,) = overlaps((drilled_plate(11.9), Frame.identity()), (shaft, Frame.at(z=-5)))
    assert hit.depth == pytest.approx(0.05, rel=0.1)


def test_part_floating_inside_a_tube_is_not_a_collision() -> None:
    inner = HexShaft(length=100, across_flats=10)
    assert overlaps((RectTube(length=200), Frame.identity()), (inner, Frame.looking((50, 0, 0), "+X"))) == []


def test_declared_press_fit_is_listed_with_its_reason_and_not_hidden() -> None:
    def build(contact):
        a = Assembly("press")
        plate = a.add(drilled_plate(11.6), "plate", at=Frame.identity())
        shaft = a.add(HexShaft(length=60, start_turn=TurnedEnd(12, 30)), "shaft")
        a.mount(shaft["axis"], plate["top"], contact=contact)
        return find_overlaps(a.parts(), intended=intended_contacts(a))

    (pressed,), (undeclared,) = build("press"), build("touch")
    assert (pressed.intended, undeclared.intended) == ("press", "")
    assert pressed.volume == pytest.approx(undeclared.volume, rel=0.1)  # mesh result against exact


def test_near_pairs_matches_brute_force() -> None:
    import numpy as np

    rng = np.random.default_rng(1)
    low = rng.uniform(0, 100, (300, 3))
    boxes = np.hstack([low, low + rng.uniform(1, 12, (300, 3))])
    brute = {
        (i, j)
        for i in range(300)
        for j in range(i + 1, 300)
        if (boxes[i, :3] <= boxes[j, 3:]).all() and (boxes[j, :3] <= boxes[i, 3:]).all()
    }
    found = list(near_pairs(boxes))
    assert set(found) == brute
    assert len(found) == len(brute)


def swinging_arm() -> Assembly:
    a = Assembly("arm")
    post = a.add(RectTube(length=100), "post", at=Frame.identity())
    wall = a.add(Plate(thickness=5, size=(20, 200)), "wall", at=Frame.at(x=120, y=150))
    arm = a.add(Plate(thickness=5, size=(180, 20)), "arm")
    a.mount(
        arm["bottom"].shifted(x=-80), post["top"].shifted(x=50), joint=Joint("swing", "revolute", -90, 90)
    )
    assert wall.is_placed
    return a


def test_collision_partway_through_travel_is_found() -> None:
    a = swinging_arm()
    a.nodes["wall"].fixed_at = Frame.at(x=170, y=0, z=25.4)
    results = motion_overlaps(a, sweep(a, "swing", steps=13))
    hits = [name for name, found in results.items() if found]
    assert hits
    assert "swing=-90.0" not in hits
    assert "swing=90.0" not in hits
    assert "swing=0.0" in hits


@pytest.mark.slow
def test_large_assembly_is_checked_quickly() -> None:
    a = Assembly("rack")
    tube = RectTube(length=300)
    for i in range(12):
        tube.drill("top", 12 + 25 * i, 0, 5)
    for i in range(1000):
        a.add(tube, f"t{i}", at=Frame.at(x=310 * (i % 5), y=25.4 * (i // 5 % 20), z=50.8 * (i // 100)))
    a.add(Plate(thickness=5, size=(40, 40)), "bad", at=Frame.at(x=100, y=50, z=25))
    started = time.perf_counter()
    found = find_overlaps(a.parts())
    seconds = time.perf_counter() - started
    assert {o.a for o in found} | {o.b for o in found} >= {"bad"}
    assert all("bad" in (o.a, o.b) for o in found)
    assert seconds < 30, f"took {seconds:.1f} s"


# A clash beside a long fit ----------------------------------------------------------------------------------


@dataclass(eq=False, kw_only=True)
class Sleeve(Part):
    """A 2 in tube with a 1.6 mm wall."""

    length: float

    def interfaces(self):
        return {}

    def build(self, lod):
        from build123d import Cylinder, Pos

        return Pos(0, 0, self.length / 2) * (Cylinder(25.4, self.length) - Cylinder(23.8, self.length))


@dataclass(eq=False, kw_only=True)
class Core(Part):
    """Fills the sleeve. A key 6 x 6 mm stands out of the middle of it, into the wall."""

    length: float
    proud: float

    def interfaces(self):
        return {}

    def build(self, lod):
        from build123d import Box, Cylinder, Pos

        body = Pos(0, 0, self.length / 2) * Cylinder(23.8, self.length)
        if self.proud:
            body += Pos(22.8 + self.proud / 2, 0, self.length / 2) * Box(self.proud + 2, 6, 6)
        return body


@pytest.mark.parametrize(("length", "proud"), [(100, 1.5), (350, 1.5), (150, 0.5), (900, 1.0)])
def test_a_clash_is_not_hidden_by_a_long_fit(length: float, proud: float) -> None:
    """The key shares 6 x 6 x proud mm with the wall, whatever the length of the fit around it."""
    (hit,) = overlaps(
        (Core(length=length, proud=proud), Frame.identity()), (Sleeve(length=length), Frame.identity())
    )
    assert hit.volume == pytest.approx(36 * proud, rel=0.15)
    assert hit.depth == pytest.approx(2 * 36 * proud / (72 + 24 * proud), rel=0.25)
    assert abs(hit.at[2] - length / 2) < 3


@pytest.mark.parametrize("turn", [0, 7])
def test_a_long_fit_alone_is_contact(turn: float) -> None:
    core = Core(length=900, proud=0)
    assert overlaps((core, Frame.identity()), (Sleeve(length=900), Frame.identity().turned(turn))) == []


def test_a_press_fit_explains_only_a_press_fit() -> None:
    """The same key, on a join that says press: reported, because 0.25 mm of press does not explain 1.5 mm."""
    a = Assembly("t")
    a.add(Core(length=350, proud=1.5), "core", at=Frame.identity())
    a.add(Sleeve(length=350), "sleeve", at=Frame.identity())
    model = Model(Context(a))
    hit = model.overlap(*model.at("home"), "press")
    assert hit is not None
    assert hit.depth > DEEPEST_INTENDED["press"]
