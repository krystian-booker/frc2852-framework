"""Game pieces of shapes that no season here has yet. Sizes and volumes are worked out by hand, in inches."""

from __future__ import annotations

import math
import re
from pathlib import Path

import pytest
import yaml

from frccad.core.assembly import Assembly
from frccad.core.frames import Frame
from frccad.export.glb import scene_data
from frccad.rules import SeasonDataError
from frccad.rules import field as fields
from frccad.rules.field import GamePiece, game_piece
from frccad.rules.package import parse_season
from frccad.sim.mechanism import FIXED, Link, Mechanism
from frccad.sim.scene import NOT_MEASURED, Feel, Piece, Scene, Squash, Surface
from frccad.sim.shapes import Box
from frccad.units import inch, lb
from frccad.values import MissingDataError

DATA = Path(__file__).parent / "data" / "practice_2099"


def size(value: float, tolerance: float | None = None) -> dict:
    return {"value": value, "unit": "in", "section": "2"} | ({"tolerance": tolerance} if tolerance else {})


@pytest.fixture
def season_with(monkeypatch):
    """Makes a season whose only game piece has these values and solids, and gives that piece."""

    def make(values: dict, solids: list, which: str = "nominal") -> GamePiece:
        texts = {p.name: p.read_text(encoding="utf-8") for p in DATA.glob("*.yaml")}
        data = yaml.safe_load(texts["field.yaml"])
        data["game_pieces"] = [{"id": "THING", "values": values, "solids": solids}]
        season = parse_season({**texts, "field.yaml": yaml.safe_dump(data)}, "made up")
        monkeypatch.setattr(fields, "load_season", lambda year: season)
        return game_piece(2099, "THING", size=which)  # type: ignore[arg-type]

    return make


def spans(piece: GamePiece) -> list[float]:
    low, high = piece.bounds()
    return [(b - a) / 25.4 for a, b in zip(low, high, strict=True)]


def cubic_inches(piece: GamePiece) -> float:
    return piece.shape().volume / 25.4**3


def test_a_ring_of_foam_like_that_of_2024(season_with):
    """14 in outside and 10 in inside: a bar of 2 in on a circle of 12 in, so 2 pi^2 x 6 x 1^2 = 118.4 in3."""
    ring = season_with({"outer": size(14, 0.1), "inner": size(10, 0.1)}, [{"ring": ["outer", "inner"]}])
    assert spans(ring) == pytest.approx([14, 14, 2], abs=0.01)
    assert cubic_inches(ring) == pytest.approx(2 * math.pi**2 * 6, rel=1e-3)


def test_the_largest_ring_has_the_smallest_hole(season_with):
    ring = {"outer": size(14, 0.1), "inner": size(10, 0.1)}
    largest = season_with(ring, [{"ring": ["outer", "inner"]}], "largest")
    assert spans(largest) == pytest.approx([14.1, 14.1, 2.1], abs=0.01)  # (14.1 - 9.9) / 2
    smallest = season_with(ring, [{"ring": ["outer", "inner"]}], "smallest")
    assert spans(smallest) == pytest.approx([13.9, 13.9, 1.9], abs=0.01)


def test_a_cone_on_a_square_foot_is_one_solid(season_with):
    """Like the traffic cone of 2023. Foot 8 x 8 x 0.5 = 32, cone pi 12/12 (6^2 + 6 x 2 + 2^2) = 163.4 in3."""
    foot = {"box": [8, 8, 0.5], "at": [0, 0, -6]}
    cone = {"cone": [6, 2, "height"], "at": [0, 0, 0.25]}
    mass = {"unit": "lb", "status": "unknown", "note": "not published"}
    piece = season_with({"height": size(12), "mass": mass}, [foot, cone])
    assert spans(piece) == pytest.approx([8, 8, 12.5])
    assert len(piece.shape().solids()) == 1
    assert cubic_inches(piece) == pytest.approx(32 + 52 * math.pi, rel=1e-3)
    assert not piece.mass_properties().mass.known
    assert piece.mass_properties().center[2] < 0  # the heavy end is down


def test_the_example_in_the_guide_is_a_cone_on_a_foot(season_with):
    guide = Path(__file__).parents[1] / "docs" / "guides" / "season-updates.md"
    (block,) = re.findall(r"```yaml\n(game_pieces:.*?)```", guide.read_text(encoding="utf-8"), re.DOTALL)
    (cone,) = yaml.safe_load(block)["game_pieces"]
    values = cone["values"]
    assert spans(season_with(values, cone["solids"])) == pytest.approx([8, 8, 12.5])
    known = {name: v for name, v in values.items() if "tolerance" in v or "value" not in v}
    assert set(known) == {"height", "stiffness"}
    assert set(season_with(values, cone["solids"]).unknown) == {"stiffness"}


@pytest.mark.parametrize("along", ["Y", "Z"])
def test_a_wedge_is_a_prism(season_with, along):
    """A triangle of 6 x 4 in, 10 in long: 120 in3. Along Y its points are (x, z)."""
    wedge = {"prism": [[-3, -2], [3, -2], [-3, 2]], "length": "long", "along": along}
    piece = season_with({"long": size(10)}, [wedge])
    assert spans(piece) == pytest.approx([6, 10, 4] if along == "Y" else [6, 4, 10])
    assert cubic_inches(piece) == pytest.approx(120)


def test_a_piece_without_a_tolerance_has_no_largest_one(season_with):
    with pytest.raises(MissingDataError, match=r"how much it differs .*largest"):
        season_with({"side": size(10)}, [{"box": ["side", "side", "side"]}], "largest").bounds()


def test_a_piece_that_nobody_has_weighed_can_be_drawn(season_with):
    piece = season_with({"side": size(10)}, [{"box": ["side", "side", "side"]}])
    assert not piece.mass_properties().mass.known
    assert piece.unknown == {"mass": "field.yaml gives no mass for it"}
    scene = Assembly("scene")
    scene.add(piece, "thing", at=Frame.identity())
    assert [p["path"] for p in scene_data(scene)["parts"]] == ["thing"]


def test_a_weight_between_two_numbers_counts_as_the_middle_one(season_with):
    values = {"side": size(10), "mass": {"range": [1.0, 2.0], "unit": "lb", "section": "2"}}
    mass = season_with(values, [{"box": ["side", "side", "side"]}]).mass_properties().mass
    assert mass.value == pytest.approx(lb(1.5))
    assert "the middle of 1 to 2 lb" in mass.note


@pytest.mark.parametrize(
    ("values", "solids", "message"),
    [
        ({"side": size(10)}, [{"box": ["side", "side", "hight"]}], r"uses 'hight', which is not one of its"),
        ({"side": size(10)}, [{"box": ["side", 10]}], "box"),
        ({"side": size(10)}, [{"box": ["side", 10, 0]}], "every size of a solid is more than 0"),
        ({"side": size(10)}, [{"box": [1, 1, 1], "sphere": 3}], "give exactly one of"),
        ({"two": {"value": [3, 4], "unit": "in", "section": "2"}}, [{"sphere": "two"}], "not one length"),
        ({"mass": {"value": 3, "unit": "lb", "section": "2"}}, [{"sphere": "mass"}], "not one length"),
        ({"side": {**size(10), "range": [9, 11]}}, [], "a value or a range, not both"),
        ({"side": {"value": 10, "unit": "in", "section": 8.1}}, [], r"section: '8\.1'.*8\.10"),
    ],
)
def test_a_mistake_in_a_game_piece_is_refused_and_named(season_with, values, solids, message):
    with pytest.raises(SeasonDataError, match=message):
        season_with(values, solids)


@pytest.mark.parametrize(
    ("source", "message"),
    [
        ({"url": "www.example.com/manual.pdf"}, r"must start with https://.*write file: its name"),
        ({"url": "https://example.com/a", "file": "a.pdf"}, "and not both"),
        ({"file": "manual.md"}, "needs its sha256"),
    ],
)
def test_a_document_has_an_address_or_a_file_that_can_be_recognized(source, message):
    texts = {p.name: p.read_text(encoding="utf-8") for p in DATA.glob("*.yaml")}
    data = yaml.safe_load(texts["season.yaml"])
    data["sources"]["manual"] = {"title": "A manual", "retrieved": "2026-12-26", **source}
    with pytest.raises(SeasonDataError, match=message):
        parse_season({**texts, "season.yaml": yaml.safe_dump(data)}, "made up")


def test_a_cube_slides_in_the_simulator_as_a_sum_by_hand_says(season_with):
    """On a slope of 35 degrees with friction 0.3: a = g (sin 35 - 0.3 cos 35) = 3.215 m/s2. A ball rolls."""
    pytest.importorskip("mujoco", reason="needs `uv sync --extra sim`")
    from frccad.sim.run import simulate

    values = {"side": size(10), "mass": {"value": 1.4, "unit": "lb", "section": "2"}}
    cube = season_with(values, [{"box": ["side", "side", "side"]}])
    slope, g = math.radians(35), 9.80665
    scene = Scene(
        mechanism=Mechanism("nothing", (Link(FIXED),)),
        feel=Feel(
            squash=Squash(20, 6),
            bounce=0.35,
            surfaces={"*": Surface(0.3)},
            friction=0.6,
            measured_by=NOT_MEASURED,
        ),
        pieces=[Piece(cube, (0, 0, inch(5)))],
        obstacles={"floor": Box(Frame.at(0, 0, -50), (20000, 20000, 100))},
        gravity_m_s2=(g * math.sin(slope), 0, -g * math.cos(slope)),
    )
    slid = simulate(scene, 1.0)
    assert slid.speed_m_s[-1, 0, 0] == pytest.approx(g * (math.sin(slope) - 0.3 * math.cos(slope)), rel=0.02)
