"""What validate and the job card advise for a belt or a chain that may not fit, when somebody does it.

Each design here is two shafts in a plate, with a belt or a chain between them. The advice is read from the
report, the design is drawn again as it says, and then the report and the card must have nothing to say.
"""

from __future__ import annotations

import re

import pytest
from test_fab_packages import guides_and_plan

from frccad.calc.transmission import CHAIN_CLOSER, chain_center_distance, even_links
from frccad.checks.context import Context
from frccad.checks.findings import Severity, run_checks
from frccad.core.assembly import Assembly, Node
from frccad.core.frames import Frame
from frccad.core.interfaces import Hole, Shaft
from frccad.core.part import Part
from frccad.fab.fits import find_uses
from frccad.generators.cams import chain_cam
from frccad.generators.conveyor import plan_link
from frccad.generators.idlers import Side, Tightened
from frccad.generators.rollers import plan_drive
from frccad.generators.shooter import plan_belt
from frccad.parts.bearings import half_hex_bearing
from frccad.parts.chain import Chain, chain_around
from frccad.parts.sprockets import Sprocket
from frccad.parts.stock import HexShaft, Plate
from frccad.select.transmission import DriveOption
from frccad.units import inch

THICK, ABOVE = inch(0.25), 10.0  # mm: the plate, and the room between a bearing and its wheel
CHAIN = "ansi.25-chain"


def in_plates(apart: float, wheels: tuple[Part, Part], plates: int = 1) -> tuple[Assembly, Node, list[Node]]:
    """Two shafts in bearings, with a wheel on each: in one large plate, or each in a plate of its own."""
    a, on = Assembly("two shafts"), []
    middles = (apart / 2,) * 2 if plates == 1 else (0.0, apart)
    held = []
    for i in range(plates):
        size = (apart + 160 if plates == 1 else apart - 10, 240)
        plate = Plate(thickness=THICK, size=size, material="polycarbonate", part_id=f"X-{i}")
        held.append(a.add(plate, f"plate{i}", at=Frame.at(middles[i])))
    for i, wheel in enumerate(wheels):
        x, side = i * apart - middles[i], held[i % plates]
        shaft, bearing = a.add(HexShaft(length=60), f"shaft{i}", at=Frame.at(i * apart)), half_hex_bearing()
        rise = bearing.width - bearing.interface("mount").frame.origin[2]
        node = a.add(bearing, f"bearing{i}")
        a.on_shaft(node["bore"], shaft["axis"], at=THICK + rise - bearing.width)
        a.mount(node["mount"], side["top"].shifted(x=x))
        assert isinstance(side.item, Plate)
        side.item.drill("top", x, 0, Hole(inch(1.125)))
        on.append(a.add(wheel, f"wheel{i}"))
        a.on_shaft(on[-1]["bore"], shaft["axis"], at=THICK + rise + ABOVE)
    return a, held[0], on


def chained(apart: float, *, cam: int = 0, plates: int = 1, links: int = 0) -> Assembly:
    """Two sprockets with 16 teeth. Without ``links``, the chain is one that is slack there, if possible."""
    wheels = tuple(Sprocket(component_id="rev.25-sprocket", part_number="REV-21-2016") for _ in range(2))
    a, plate, on = in_plates(apart, (wheels[0], wheels[1]), plates)
    links = links or even_links(2 * (apart + CHAIN_CLOSER) / inch(0.25) + 16)
    if not cam:
        chain_around(a, CHAIN, links=links, on=on)
        return a
    pitch, chain = on[1]["pitch"], Chain(component_id=CHAIN, links=links)
    assert isinstance(pitch.interface.spec, Shaft)
    middle = (a.locate(on[1]) @ pitch.frame).point((0, 0, pitch.interface.spec.length / 2))[2]
    rim = chain_cam(
        a, chain, line=a.nodes["shaft1"]["axis"], plate=plate, driver=on[0], driven=on[1], middle=middle,
        side=cam, name="chain",
    )  # fmt: skip
    chain_around(a, CHAIN, links=links, on=[on[0], rim, on[1]], outside=[rim], name="chain")
    return a


def belted(option: DriveOption, apart: float, *, idler: Side = 0, plates: int = 1) -> Assembly:
    a, plate, on = in_plates(apart, (option.driver.part(), option.driven.part()), plates)
    link = Tightened.of(option, plate=plate, side=idler) if idler else option
    link.connect(a, *on, name="belt")
    return a


def advice(a: Assembly) -> str:
    """What validate says to do about the loop, and "" when it has no warning."""
    found = run_checks(Context(a), only=["power.loop-fit"]).findings()
    assert all(f.severity in (Severity.WARNING, Severity.INFO) for f in found), [str(f) for f in found]
    return "".join(f.fix for f in found if f.severity is Severity.WARNING)


def on_the_card(a: Assembly) -> list[str]:
    """The reasons on the job card of the first plate not to make it yet."""
    [use] = [u for (part_id, *_), u in find_uses(Context(a)).items() if part_id == "X-0"]
    plate = a.nodes["plate0"].item
    assert isinstance(plate, Plate)
    return guides_and_plan(plate.as_cut(), use)[1].stop


def distances(words: str) -> list[float]:
    return [float(v) for v in re.findall(r"([\d.]+) mm \([\d.]+ in\) apart", words)]


def right(apart: float) -> float:
    """The distance nearest to ``apart`` for a chain of an even number of links, as the generators draw it."""
    links = even_links(2 * apart / inch(0.25) + 16)
    return chain_center_distance(16, 16, links, inch(0.25)) - CHAIN_CLOSER


def test_a_chain_at_its_exact_distance_is_told_to_move_closer() -> None:
    exact = right(150) + CHAIN_CLOSER
    first = chained(exact)
    [works] = distances(advice(first))
    assert works == pytest.approx(right(150), abs=0.02)
    assert "cam" not in advice(first)
    [card] = on_the_card(first)
    assert f"{works:.2f} mm" in card
    then = chained(works)
    assert advice(then) == ""
    assert on_the_card(then) == []


@pytest.mark.parametrize("apart", [230, 270, 330, 420])
def test_a_long_chain_is_told_to_be_shorter_or_to_have_a_cam_that_reaches(apart: float) -> None:
    long = chained(right(apart))
    words, [card] = advice(long), on_the_card(long)
    if words:  # up to 256 mm only the card knows that no guide holds both
        assert words in card
    assert "idler" not in card
    assert "within 7.5 in of each other" in card
    assert "a third shaft between them, with a chain to each" in card
    for near in (200, apart / 2):
        then = chained(right(near))
        assert (advice(then), on_the_card(then)) == ("", [])
    for works in distances(card.split("chain to each")[-1]):
        then = chained(works, cam=1)
        assert (advice(then), on_the_card(then)) == ("", [])


@pytest.mark.parametrize("apart", [330, 600])
def test_a_cam_that_reaches_too_little_is_not_answered_with_a_cam_in_the_same_place(apart: float) -> None:
    """At 600 mm no cam reaches far enough, wherever the sprockets are drawn. At 330 mm one does."""
    long = chained(right(apart), cam=1)
    words, [card] = advice(long), on_the_card(long)
    assert words in card
    assert "takes up no more" in card
    assert "within 7.5 in of each other" in card
    assert ("printed cam" in words) == (apart == 330)
    for works in distances(words):
        assert right(apart) - works > 0.5
        then = chained(works, cam=1)
        assert (advice(then), on_the_card(then)) == ("", [])


def test_a_cam_without_room_says_what_works() -> None:
    with pytest.raises(ValueError, match="a cam cannot tighten chain") as refused:
        chained(right(330) - 1.8, cam=1)
    [works] = [float(v) for v in re.findall(r"Put them ([\d.]+) mm apart", str(refused.value))]
    then = chained(works, cam=1)
    assert (advice(then), on_the_card(then)) == ("", [])
    with pytest.raises(ValueError, match="Put a third shaft between them"):
        chained(right(600) - 1.8, cam=1)


@pytest.mark.parametrize("apart", [90, 150, 240, 330])
def test_a_belt_without_an_idler_is_told_where_one_works(apart: float) -> None:
    link = plan_link(spacing=apart, torque_nm=1, speed_rpm=600, kinds=["belt"])
    first = belted(link.option, link.spacing)
    words, [card] = advice(first), on_the_card(first)
    assert words in card
    assert words.startswith("give it an idler that can move (idler=1 or -1 in plan_link, plan_drive or plan")
    [works] = distances(words)
    if apart < 200:
        assert abs(works - link.spacing) < 25
    then = belted(link.option, works, idler=1)
    assert (advice(then), on_the_card(then)) == ("", [])
    # The same through plan_link, which may choose other pulleys, and then the distance is a little less.
    again = plan_link(spacing=works, torque_nm=1, speed_rpm=600, kinds=["belt"], idler=-1)
    assert works - 8 <= again.spacing <= works
    then = belted(again.option, again.spacing, idler=again.idler)
    assert (advice(then), on_the_card(then)) == ("", [])


def test_a_belt_whose_idler_reaches_too_little_is_never_told_to_get_an_idler() -> None:
    """36 teeth of 5 mm. From 210 to 240 mm its idler makes up for 0.7 to 1.6 mm, and no guide is so long."""
    option = plan_link(spacing=200, torque_nm=2.5, speed_rpm=600, kinds=["belt"], idler=1).option
    told = 0
    for apart in range(206, 330, 6):
        try:
            a = belted(option, apart, idler=1)
        except ValueError:
            continue  # it reaches less than any holes need, so nobody can draw it
        for words in [*on_the_card(a), *filter(None, [advice(a)])]:
            told += 1
            assert "give it an idler" not in words
            assert "where its idler reaches far enough" in words
            works = distances(words.split("The designer has to")[-1])[0]
            then = belted(option, works, idler=1)
            assert (advice(then), on_the_card(then)) == ("", [])
    assert told


@pytest.mark.parametrize("kind", ["belt", "chain"])
def test_shafts_in_two_plates_are_told_to_share_one(kind: str) -> None:
    if kind == "chain":
        a = chained(right(150), plates=2)
        words, [card] = advice(a), on_the_card(a)
        assert words.startswith("hold both of its shafts in one plate, ")
        then = chained(distances(words)[0])
    else:
        link = plan_link(spacing=150, torque_nm=1, speed_rpm=600, kinds=["belt"])
        a = belted(link.option, link.spacing, plates=2)
        words, [card] = advice(a), on_the_card(a)
        assert words.startswith("give it an idler that can move")
        then = belted(link.option, distances(words)[0], idler=1, plates=2)
    assert words in card
    assert "one of its shafts sits in another part" in card
    assert (advice(then), on_the_card(then)) == ("", [])


ASKED = {
    "plan_link": lambda apart: (
        plan_link(spacing=apart, torque_nm=2.5, speed_rpm=600, kinds=["belt"], idler=1).spacing
    ),
    "plan_drive": lambda apart: (
        plan_drive(
            speed_rpm=600, torque_nm=3, kinds=["belt"], motor_at=(-apart, 0), idler=1
        ).link.center_distance
    ),
    "plan_belt": lambda apart: (
        plan_belt(
            speed_rpm=3500, ratio=1.5, motors=["rev.neo-vortex"], motor_at=(apart, 0), idler=1
        ).link.center_distance
    ),
}


@pytest.mark.parametrize("ask", ASKED)
@pytest.mark.parametrize("apart", [45, 50, 230, 320])
def test_the_distance_that_an_error_names_works(ask: str, apart: float) -> None:
    """Whoever asks again there gets other pulleys to choose from, and they need an idler as well."""
    with pytest.raises(LookupError, match="can have an idler that reaches far enough") as refused:
        ASKED[ask](apart)
    [works] = map(float, re.findall(r"shafts (\d+) mm apart: there it can", str(refused.value)))
    assert ASKED[ask](works) == pytest.approx(works, abs=10)
