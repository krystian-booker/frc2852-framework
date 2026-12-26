"""What a part is: its key, its cached geometry, and its other hand. Each test repeats a fault that a
reviewer proved."""

import subprocess
import sys

import pytest

from frccad.core.assembly import Assembly, AssemblyError, Joint
from frccad.core.features import EndCut, made
from frccad.core.frames import Frame
from frccad.core.interfaces import Bore, Interface, Profile, Shaft, check_fit
from frccad.core.part import Mirrored
from frccad.parts.stock import HexShaft, Plate, RectTube
from frccad.units import inch
from frccad.values import MissingDataError


def test_whole_and_decimal_lengths_are_one_part_number() -> None:
    assert RectTube(length=300).key == RectTube(length=300.0).key
    assert RectTube(length=0.1 + 0.2).key == RectTube(length=0.3).key  # rounding noise is not a new part
    assert RectTube(length=300).key != RectTube(length=301).key
    assert RectTube(length=300).key != RectTube(length=300.001).key


def test_a_hole_on_the_middle_line_is_one_part_however_zero_was_worked_out() -> None:
    def drilled(y: float) -> str:
        plate = Plate(thickness=6.35, size=(100, 50))
        plate.drill("top", 10, y, 5)
        return plate.key

    assert drilled(0.0) == drilled(-0.0) == drilled(1e-15)
    assert drilled(0.0) != drilled(0.001)


PART = """
from dataclasses import dataclass
from frccad.parts.stock import Plate
{more}
@dataclass(eq=False, kw_only=True)
class SidePlate(Plate):
    thickness: float = 3.0
    size: tuple[float, float] | None = ({size}, 20.0)
    def build(self, lod):
        from build123d import Box, Pos
        return Pos(0, 0, 1.5) * Box({size}, 20, 3)
"""


def test_two_designs_may_use_the_same_class_name(tmp_path, monkeypatch) -> None:
    (tmp_path / "intake_x.py").write_text(PART.format(size=40, more=""))
    (tmp_path / "climber_x.py").write_text(PART.format(size=40, more=""))
    monkeypatch.syspath_prepend(str(tmp_path))
    import climber_x  # type: ignore[import-not-found]
    import intake_x  # type: ignore[import-not-found]

    assert intake_x.SidePlate().key != climber_x.SidePlate().key


def test_geometry_follows_edits_to_a_mirrored_part_and_to_a_helper_file(tmp_path) -> None:
    script = (
        "import design_y; from frccad.core.part import Mirrored; p = design_y.SidePlate();"
        "print(round(p.shape().volume), round(Mirrored(base=p).shape().volume))"
    )

    def volumes(size: int) -> str:
        (tmp_path / "sizes_y.py").write_text(f"LONG = {size}\n")
        (tmp_path / "design_y.py").write_text(
            PART.format(size="LONG", more="from sizes_y import LONG").replace(
                "= (LONG, 20.0)", "= (90.0, 20.0)"
            )
        )
        done = subprocess.run(
            [sys.executable, "-B", "-c", script], cwd=tmp_path, capture_output=True, text=True, check=True
        )
        return done.stdout.strip()

    assert volumes(40) == f"{40 * 60} {40 * 60}"
    assert volumes(55) == f"{55 * 60} {55 * 60}"  # only the helper file changed


def _left_rail() -> RectTube:
    rail = RectTube(length=300, end_cut=EndCut("end", 30), part_id="RAIL-L", name="left rail")
    rail.drill("top", 50, 5, 5.0, reason="a")
    rail.drill("left", 100, 10, 6.0, through="wall", reason="b")
    rail.drill("bottom", 200, -4, 7.0, through="wall", reason="c")
    return rail


def _gusset() -> Plate:
    plate = Plate(thickness=6, outline=((0, 0), (80, 0), (0, 50)), cutouts=(((10, 10), (20, 10), (10, 20)),))
    plate.drill("top", 40, 8, 5.0)
    plate.drill("bottom", 6, -30, 4.0)
    return plate


def _shaft() -> HexShaft:
    shaft = HexShaft(length=100)
    shaft.drill("flat1", 30, 2, 3.0, through="wall")
    return shaft


@pytest.mark.parametrize("base", [_left_rail(), _gusset(), _shaft()], ids=["tube", "plate", "shaft"])
def test_the_other_hand_is_a_real_part_with_every_hole_moved(base) -> None:
    twin = made(Mirrored(base=base))
    assert twin is not None
    assert type(twin) is type(base)
    assert len(twin.holes) == len(base.holes)
    ours, theirs = twin.shape(), Mirrored(base=base).shape()
    assert ours.volume == pytest.approx(theirs.volume)
    assert (ours - theirs).volume == pytest.approx(0, abs=0.01)


def test_the_other_hand_has_its_own_number_and_swapped_faces() -> None:
    twin = made(Mirrored(base=_left_rail()))
    assert twin is not None
    assert twin.part_id == "RAIL-L-M"
    assert [h.face for h in twin.holes] == ["top", "right", "bottom"]
    named = made(Mirrored(base=_left_rail(), part_id="RAIL-R", name="right rail"))
    assert named is not None
    assert (named.part_id, named.description) == ("RAIL-R", "right rail")


def test_two_mirrors_give_the_part_itself() -> None:
    plate = _gusset()
    assert made(Mirrored(base=Mirrored(base=plate))) is plate


def test_a_shape_with_a_hidden_left_and_right_is_refused() -> None:
    class Lopsided(Plate):
        def build(self, lod):
            from build123d import Box, Pos

            return super().build(lod) - Pos(0, 12, 0) * Box(5, 5, 50)

    with pytest.raises(MissingDataError, match="other_hand"):
        made(Mirrored(base=Lopsided(thickness=3, size=(50, 40))))


def test_plates_do_not_care_which_way_round_their_points_go() -> None:
    square, window = ((0, 0), (200, 0), (200, 200), (0, 200)), ((50, 50), (80, 50), (80, 80), (50, 80))
    for outline in (square, square[::-1]):
        for cutout in (window, window[::-1]):
            plate = Plate(thickness=6, outline=outline, cutouts=(cutout,))
            assert plate.shape().volume == pytest.approx((200 * 200 - 30 * 30) * 6)
            assert plate.bounds()[0][2] == pytest.approx(0)
    with pytest.raises(ValueError, match="not on one line"):
        Plate(thickness=6, outline=((0, 0), (1, 1), (2, 2)))


def _fit(shaft: Shaft, bore: Bore):
    return check_fit(Interface("s", Frame.identity(), shaft), Interface("b", Frame.identity(), bore))


def test_a_small_hex_shaft_does_not_drive_a_bigger_hex_bore() -> None:
    bore = Bore(Profile.HEX, inch(0.5), 20, drives=True)
    assert _fit(Shaft(Profile.HEX, inch(0.5), 50), bore).ok
    assert not _fit(Shaft(Profile.HEX, inch(0.375), 50), bore).ok


def test_a_round_bearing_fits_on_the_outside_of_a_keyed_shaft() -> None:
    motor = Shaft(Profile.KEYED, 8.0, 30)
    assert _fit(motor, Bore(Profile.ROUND, 8.0, 7)).ok
    assert not _fit(motor, Bore(Profile.ROUND, 8.0, 7, drives=True)).ok
    assert not _fit(motor, Bore(Profile.ROUND, 7.0, 7)).ok


def test_a_round_spacer_slides_over_a_rounded_hex_shaft() -> None:
    shaft = Shaft(Profile.ROUNDED_HEX, inch(0.5), 50)  # corners not given, so they are taken as sharp
    assert _fit(shaft, Bore(Profile.ROUND, 15.0, 5)).ok
    assert not _fit(shaft, Bore(Profile.ROUND, 14.0, 5)).ok
    assert not _fit(shaft, Bore(Profile.ROUND, 15.0, 5, drives=True)).ok


def test_home_cannot_be_redefined() -> None:
    with pytest.raises(AssemblyError, match="Joint\\(home="):
        Assembly("arm").configure("home", pivot=80)


def test_a_module_cannot_be_placed_by_its_own_moving_end() -> None:
    module = Assembly("gearbox")
    housing = module.add(Plate(thickness=5, size=(50, 50)), "housing", at=Frame.identity())
    hub = module.add(Plate(thickness=5, size=(20, 20)), "hub")
    module.mount(hub["bottom"], housing["top"], joint=Joint("spin", "revolute", -180, 180))
    module.expose("output", hub["top"])
    module.expose("base", housing["bottom"])

    robot = Assembly("robot")
    wall = robot.add(Plate(thickness=5, size=(90, 90)), "wall", at=Frame.identity())
    placed = robot.add(module, "gearbox")
    with pytest.raises(AssemblyError, match="own joint gearbox/spin"):
        robot.mount(placed["output"], wall["top"])
    robot.mount(placed["base"], wall["top"])
