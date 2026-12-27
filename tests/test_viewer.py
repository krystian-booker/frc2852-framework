"""The viewer's server and data, and pictures checked by where coloured parts appear in them."""

import hashlib
import http.client
import json
import re
import struct
import time
import urllib.error
import urllib.request
from collections.abc import Callable
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
from http import HTTPStatus
from pathlib import Path
from typing import Any

import numpy as np
import pytest
from build123d import Box, Cone, Cylinder, GeomType, Plane, Pos, RegularPolygon, extrude
from PIL import Image
from typer.testing import CliRunner

from frccad.checks.findings import error, unresolved
from frccad.checks.interference import find_overlaps
from frccad.cli.main import _boxes, app
from frccad.core.assembly import Assembly, Joint
from frccad.core.features import MadePart
from frccad.core.frames import Frame
from frccad.core.interfaces import Interface, Zone
from frccad.core.part import Part
from frccad.design import Design, load_design
from frccad.export.glb import write_glb
from frccad.parts.fasteners import Screw, Washer
from frccad.parts.stock import HexShaft, Plate, RectTube
from frccad.units import inch
from frccad.viewer import headless as r
from frccad.viewer.browser import Browser, BrowserError, BrowserNotFoundError, find_browser
from frccad.viewer.overlays import Overlay, viewer_extras, zones
from frccad.viewer.server import STATIC, ViewerServer, _Handler

RED, GREEN, BLUE, YELLOW = "#ff0000", "#00ff00", "#0000ff", "#ffff00"
CYAN, MAGENTA = "#00ffff", "#ff00ff"


def block(color: str, size: float = 40) -> Plate:
    return Plate(thickness=size, size=(size, size), color=color, name=color)


def markers() -> Assembly:
    """A grey cube with a differently coloured cube on each side, so every view is recognisable."""
    a = Assembly("markers")
    a.add(block("#888888", 80), "middle", at=Frame.at(z=-40))
    for name, color, (x, y, z) in (
        ("forward", RED, (100, 0, 0)), ("back", CYAN, (-100, 0, 0)), ("left", GREEN, (0, 100, 0)),
        ("right", MAGENTA, (0, -100, 0)), ("up", BLUE, (0, 0, 100)), ("down", YELLOW, (0, 0, -100)),
    ):  # fmt: skip
        a.add(block(color), name, at=Frame.at(x, y, z - 20))
    return a


def arm() -> Assembly:
    """Two rails, a slide, and a second slide that follows it at twice the speed."""
    a = Assembly("arm")
    base = RectTube(length=300, name="Base rail", part_id="ARM-001")
    for i in range(5):
        base.drill("top", 50 + 50 * i, 0, 6)
    b = a.add(base, "base", at=Frame.at(-150))
    one = a.add(RectTube(length=120, height=25.4), "one")
    two = a.add(block(RED), "two")
    a.mount(one["bottom"].shifted(x=60), b["top"].shifted(x=230), joint=Joint("lift", "prismatic", 0, 100))
    a.mount(
        two["bottom"],
        one["top"].shifted(x=60),
        joint=Joint("lift2", "prismatic", 0, 200, follows="lift", ratio=2),
    )
    inner = Assembly("inner")
    hub = inner.add(HexShaft(length=100), "hub", at=Frame.identity())
    paddle = inner.add(block(BLUE), "paddle")
    inner.mount(paddle["bottom"], hub["axis"].shifted(z=100).turned(30))
    inner.expose("base", hub["axis"])
    node = a.add(inner, "inner")
    a.mount(node["base"], b["left"].shifted(x=250), joint=Joint("swing", "revolute", -90, 90))
    a.configure("raised", lift=80, swing=45)
    return a


# Without a browser ----------------------------------------------------------------------------------------


def test_vendored_files_are_the_ones_listed() -> None:
    folder = STATIC / "vendor" / "three"
    table = (folder / "VENDORED.md").read_text("utf-8")
    listed = re.findall(r"^\| `([^`]+)` \|.*\| `([0-9a-f]{64})` \|$", table, re.M)
    assert len(listed) == 4
    for name, digest in listed:
        assert hashlib.sha256((folder / name).read_bytes()).hexdigest() == digest, name


def fetch(url: str, **headers: str) -> tuple[int, str, bytes]:
    try:
        with urllib.request.urlopen(urllib.request.Request(url, headers=headers), timeout=5) as answer:
            return answer.status, answer.headers["Content-Type"], answer.read()
    except urllib.error.HTTPError as refused:
        return refused.code, "", refused.read()


def test_server_gives_out_only_the_viewer_and_the_model(tmp_path) -> None:
    model = tmp_path / "a.glb"
    server = ViewerServer(model)
    try:
        assert server.server_address[0] == "127.0.0.1"
        assert fetch(server.url)[:2] == (200, "text/html; charset=utf-8")
        assert fetch(server.url + "app.js")[1].startswith("text/javascript")
        assert fetch(server.url + "model.glb")[0] == 404
        model.write_bytes(b"data")
        assert fetch(server.url + "model.glb")[2] == b"data"
        assert fetch(server.url + "..%2f..%2fserver.py")[0] == 404
        assert fetch(server.url + "model.glb", Host="evil.example:80")[0] == 403
    finally:
        server.close()


def test_a_page_gets_all_its_files_from_a_busy_computer(tmp_path, monkeypatch) -> None:
    """With a short queue the system drops some of a browser's requests, and then the page never starts."""
    accept = ViewerServer.get_request

    def late(self: ViewerServer):
        time.sleep(0.02)
        return accept(self)

    monkeypatch.setattr(ViewerServer, "get_request", late)
    server = ViewerServer(tmp_path / "a.glb")
    try:
        with ThreadPoolExecutor(40) as browser:
            answers = [browser.submit(fetch, server.url + "icon.svg") for _ in range(40)]
            assert [a.result()[0] for a in answers] == [200] * 40
    finally:
        server.close()


def test_a_closed_server_answers_nobody(tmp_path) -> None:
    first = ViewerServer(tmp_path / "a.glb")
    kept = http.client.HTTPConnection("127.0.0.1", first.server_port, timeout=10)
    kept.request("GET", "/")
    assert kept.getresponse().read()
    first.close()
    kept.request("GET", "/events")  # on the connection that is still open
    with pytest.raises((http.client.RemoteDisconnected, ConnectionResetError)):
        kept.getresponse()


def test_server_announces_each_new_version(tmp_path) -> None:
    model = tmp_path / "a.glb"
    model.write_bytes(b"one")
    server = ViewerServer(model)
    try:
        with urllib.request.urlopen(server.url + "events", timeout=5) as events:
            first = [events.readline() for _ in range(3)][1]
            model.write_bytes(b"second")
            second = [events.readline() for _ in range(3)][1]
        assert first.startswith(b"data: ")
        assert second.startswith(b"data: ")
        assert first != second
    finally:
        server.close()


def test_server_tells_the_page_what_happens_to_the_model(tmp_path) -> None:
    server = ViewerServer(tmp_path / "a.glb")

    def told() -> dict:
        event, data, _ = [events.readline().decode() for _ in range(3)]
        assert event == "event: state\n"
        return json.loads(data.removeprefix("data: "))

    try:
        server.status = "building", "Building arm with length=12in."
        with urllib.request.urlopen(server.url + "events", timeout=5) as events:
            first = told()
            assert (first["phase"], first["version"]) == ("building", "")
            assert first["message"] == "Building arm with length=12in."
            server.status = "failed", "no length"
            assert (told()["phase"], server.state()["message"]) == ("failed", "no length")
    finally:
        server.close()


def test_missing_browser_says_what_to_install(monkeypatch) -> None:
    monkeypatch.delenv("FRCCAD_BROWSER", raising=False)
    monkeypatch.setattr("frccad.viewer.browser._candidates", lambda: iter(()))
    with pytest.raises(BrowserNotFoundError, match=r"Chrome.*Fedora.*FRCCAD_BROWSER"):
        find_browser()


def test_section_text() -> None:
    assert r.Section.parse("y") == r.Section("y")
    assert r.Section.parse("Z = -12.5") == r.Section("z", -12.5)
    with pytest.raises(ValueError, match="cannot read section"):
        r.Section.parse("diagonal")


def test_findings_and_overlays_are_stored_in_the_file(tmp_path) -> None:
    class Battery(Plate):
        def interfaces(self):
            zone = Zone((100, 60, 200), "battery removal")
            return {**super().interfaces(), "out": Interface("out", Frame.at(z=6), zone)}

    a = Assembly("a")
    a.add(Battery(thickness=6, size=(50, 50)), "battery", at=Frame.at(x=10))
    limit = Overlay("height", (-300, -300, 0), (300, 300, 500))
    extras = viewer_extras([unresolved("no mass", "battery", fix="weigh it")], [limit, *zones(a)])
    data = write_glb(a, tmp_path / "a.glb", extras=extras).read_bytes()
    size = struct.unpack_from("<I", data, 12)[0]
    stored = json.loads(data[20 : 20 + size])["scenes"][0]["extras"]["frccad"]
    assert stored["findings"][0]["severity"] == "unresolved"
    keep_out = stored["overlays"][1]
    assert (keep_out["kind"], keep_out["part"]) == ("keep_out", "battery")
    assert (keep_out["min"], keep_out["max"]) == ([-50, -30, 0], [50, 30, 200])
    with pytest.raises(ValueError, match="below"):
        Overlay("flat", (0, 0, 0), (1, 1, 0))


def test_no_check_results_differ_from_no_findings() -> None:
    assert "findings" not in viewer_extras()
    assert viewer_extras([])["findings"] == []
    assert "checks" not in viewer_extras([])  # a plain list does not say what was looked at
    a = arm()
    stored = viewer_extras(Design(a).validate(only=["procurement"]), settings={"length": "12in"})
    assert list(stored["checks"]["ran"]) == ["procurement.supply"]
    assert "geometry.interference" in stored["checks"]["not_run"]
    assert stored["settings"] == {"length": "12in"}


# Pictures -------------------------------------------------------------------------------------------------


@pytest.fixture(scope="module")
def can_render():
    try:
        find_browser()
    except BrowserNotFoundError as missing:
        pytest.skip(str(missing))
    yield
    r.stop_rendering()


def pixels(path: Path) -> np.ndarray:
    return np.asarray(Image.open(path).convert("RGB")).astype(int)


def blob(image: np.ndarray, color: str, heading: int = 60) -> tuple[float, float, int]:
    """Centre (x, y) and size of the area with this hue. Shading changes brightness but not hue."""
    want = np.array([int(color[i : i + 2], 16) for i in (1, 3, 5)]) / 255
    top = image.max(axis=2)
    level = image / np.maximum(top, 1)[..., None]
    mask = (top > 90) & (np.abs(level - want) < 0.35).all(axis=2)
    mask[:heading], mask[-80:] = False, False  # the heading, axes and scale bar
    rows, columns = np.nonzero(mask)
    return (float(columns.mean()), float(rows.mean()), len(rows)) if len(rows) > 150 else (0, 0, 0)


@pytest.fixture(scope="module")
def six_views(can_render, tmp_path_factory) -> dict[str, np.ndarray]:
    folder = tmp_path_factory.mktemp("views")
    paths = r.render(markers(), r.VIEWS, folder, size=(600, 500))
    assert [p.stem for p in paths] == list(r.VIEWS)
    return {p.stem: pixels(p) for p in paths}


@pytest.mark.browser
@pytest.mark.parametrize(
    ("view", "near", "far", "right", "left", "above", "below"),
    [
        ("front", RED, CYAN, GREEN, MAGENTA, BLUE, YELLOW),
        ("back", CYAN, RED, MAGENTA, GREEN, BLUE, YELLOW),
        ("left", GREEN, MAGENTA, CYAN, RED, BLUE, YELLOW),
        ("right", MAGENTA, GREEN, RED, CYAN, BLUE, YELLOW),
        ("top", BLUE, YELLOW, RED, CYAN, GREEN, MAGENTA),
        ("bottom", YELLOW, BLUE, RED, CYAN, MAGENTA, GREEN),
    ],
)
def test_standard_views_show_each_side_in_the_right_place(
    six_views, view, near, far, right, left, above, below
) -> None:
    image = six_views[view]
    x, y, seen = blob(image, near)
    assert seen, "the side facing the viewer is missing"
    assert not blob(image, far)[2], "the far side shows through"
    assert blob(image, right)[0] > x + 100
    assert 0 < blob(image, left)[0] < x - 100
    assert 0 < blob(image, above)[1] < y - 100
    assert blob(image, below)[1] > y + 100


@pytest.mark.browser
def test_iso_looks_from_the_front_right_above(six_views) -> None:
    seen = {c: blob(six_views["iso"], c) for c in (RED, MAGENTA, BLUE, GREEN, CYAN)}
    assert seen[RED][0] > seen[MAGENTA][0] > 0
    assert seen[BLUE][1] < seen[RED][1]
    assert seen[RED][2] > seen[CYAN][2]
    assert seen[MAGENTA][2] > seen[GREEN][2]


@pytest.mark.browser
def test_nothing_is_cut_off_and_heading_axes_and_scale_are_present(six_views) -> None:
    for name, image in six_views.items():
        paper = image[250, 2]
        used = (np.abs(image - paper) > 25).any(axis=2)
        assert not used[:, :5].any(), f"{name} touches the left edge"
        assert not used[:, -5:].any(), f"{name} touches the right edge"
        assert used[5:30, 10:200].any(), f"{name} has no heading"
        assert used[-70:-5, 10:90].any(), f"{name} has no axes"
        assert used[-25:-5, 400:].any(), f"{name} has no scale bar"
        assert used[60:-80].any(axis=1).mean() > 0.6, f"{name} is drawn too small"


@pytest.mark.browser
def test_moving_parts_match_the_assembly(can_render, tmp_path) -> None:
    a = arm()
    for pose in ("raised", {"lift": 100, "swing": -60}):
        r.render(a, ["iso"], tmp_path, pose=pose, size=(300, 240))
        drawn = r._shared_studio().browser.evaluate("frccad.stage.model.parts.map(p => p.matrix.elements)")
        for matrix, real in zip(drawn, a.parts(pose), strict=True):
            assert np.allclose(np.reshape(matrix, (4, 4)).T, real.frame.matrix, atol=1e-4), real.path


@pytest.mark.browser
def test_a_four_bar_linkage_is_drawn_where_it_really_is(can_render, tmp_path) -> None:
    """Its bars follow through a formula that the browser cannot call, so the file carries a table."""
    lift = load_design("demo_linkage", {}).assembly
    top = lift.joints()["lift"].upper
    for value in (top / 3, top):
        r.render(lift, ["left"], tmp_path, pose={"lift": value}, size=(300, 240))
        drawn = r._shared_studio().browser.evaluate("frccad.stage.model.parts.map(p => p.matrix.elements)")
        for matrix, real in zip(drawn, lift.parts({"lift": value}), strict=True):
            assert np.allclose(np.reshape(matrix, (4, 4)).T, real.frame.matrix, atol=0.05), real.path


@pytest.mark.browser
def test_travel_keeps_one_scale(can_render, tmp_path) -> None:
    sheet = pixels(r.travel(arm(), "lift", tmp_path / "t.png", steps=3, view="right", size=(400, 400)))
    heights = [blob(sheet[:, 400 * i : 400 * (i + 1)], RED, heading=45) for i in range(3)]
    first, second = heights[0][1] - heights[1][1], heights[1][1] - heights[2][1]
    assert first == pytest.approx(second, abs=1.5)  # equal steps up the page
    assert first > 40
    assert heights[0][2] == pytest.approx(heights[2][2], rel=0.05)


@pytest.mark.browser
@pytest.mark.parametrize(
    ("tilt", "about", "best"), [(90, "+Y", "front"), (90, "+X", "right"), (0, "+X", "top")]
)
def test_travel_looks_along_the_axis_and_fades_what_stands_still(
    can_render, tmp_path, tilt, about, best
) -> None:
    a = Assembly("wheel")
    base = a.add(block(MAGENTA), "base", at=Frame.identity())
    hand = a.add(Plate(thickness=10, size=(150, 20), color=RED), "hand")
    a.mount(hand["bottom"], base["top"].shifted(z=5), joint=Joint("turn", "revolute", 0, 90))
    robot = Assembly("robot")
    robot.add(a, "arm", at=Frame.identity().turned(tilt, about))
    look = {"steps": 2, "size": (400, 400)}
    made = r.travel(robot, "arm/turn", tmp_path / "a.png", **look)
    asked = r.travel(robot, "arm/turn", tmp_path / "b.png", view=best, **look)
    assert made.read_bytes() == asked.read_bytes()
    sheet = pixels(made)
    assert blob(sheet, MAGENTA)[2] == 0  # the base stands still, so it is pale
    first, last = sheet[45:330, :400], sheet[45:330, 400:]  # without the heading and the axes
    red = [(i[..., 0] > 150) & (i[..., 1] < 90) for i in (first, last)]
    spans = [(np.ptp(np.nonzero(m)[1]), np.ptp(np.nonzero(m)[0])) for m in red]
    assert max(spans[0]) > 3 * min(spans[0])
    assert spans[0] == pytest.approx(spans[1][::-1], abs=4)  # a quarter turn, seen face on


HEADING = "document.fillTextCalls"
LISTEN = """(() => {
  document.fillTextCalls = [];
  const draw = CanvasRenderingContext2D.prototype.fillText;
  CanvasRenderingContext2D.prototype.fillText = function (words, ...rest) {
    document.fillTextCalls.push(words);
    return draw.call(this, words, ...rest);
  };
})()"""


@pytest.fixture(scope="module")
def heading(can_render, tmp_path_factory):
    """The text in a picture, with its heading, for a call that draws one."""
    folder = tmp_path_factory.mktemp("headings")
    browser = r._shared_studio().browser
    browser.evaluate(LISTEN)

    def read(draw: Callable[..., object], *what: object, **look) -> str:
        browser.evaluate(f"{HEADING}.length = 0")
        draw(*what, folder / "x.png" if draw is not r.render else folder, **look)
        return " | ".join(browser.evaluate(HEADING))

    return read


@pytest.mark.browser
def test_heading_lists_only_the_joints_that_are_away_from_home(heading) -> None:
    a = Assembly("robot")
    base = a.add(block("#888888"), "base", at=Frame.identity())
    for i in range(8):
        hand = a.add(block(RED), f"hand{i}")
        a.mount(hand["bottom"], base["top"].shifted(x=60 * i), joint=Joint(f"j{i}", "revolute", -90, 90))
    small: dict[str, Any] = {"size": (900, 400)}
    assert "every joint at home" in heading(r.render, a, ["iso"], **small)
    said = heading(r.render, a, ["iso"], pose={"j6": 45, "j7": 100}, **small)
    assert "j7 100.0° OUTSIDE LIMITS, j6 45.0°" in said
    assert "j0" not in said
    many = heading(r.render, a, ["iso"], pose={f"j{i}": 10 + i for i in range(7)}, **small)
    assert "j4 14.0° and 2 more joints away from home" in many
    assert "the other joints at home" in heading(r.travel, a, "j3", steps=2, **small)
    assert "· j5 20.0°" in heading(r.travel, a, "j3", steps=2, pose={"j5": 20}, **small).replace("  ", " ")


def steering(skirt: bool = True) -> Assembly:
    """A wheel under a round cover, in one corner of a robot: from above nothing changes when it steers."""
    a = Assembly("robot")
    a.add(Plate(thickness=5, size=(1500, 1500), color="#888888"), "frame", at=Frame.at(z=100))
    module = Assembly("module")
    seat = module.add(block("#888888", 20), "seat", at=Frame.at(z=70))
    cover = module.add(Plate(thickness=30, size=(120, 120), corner_radius=59.99, color=BLUE), "cover")
    module.mount(cover["top"], seat["bottom"], joint=Joint("steer", "revolute", -180, 180))
    if skirt:
        wheel = module.add(Plate(thickness=20, size=(110, 20), color=RED), "wheel")
        module.mount(wheel["top"], cover["bottom"])
    a.add(module, "fl", at=Frame.at(600, 600))
    return a


@pytest.mark.browser
def test_travel_shows_what_moves_when_it_is_small_and_hidden_from_above(heading, tmp_path) -> None:
    small = {"steps": 3, "size": (400, 400)}
    said = heading(r.travel, steering(), "fl/steer", **small)
    assert "bottom view" in said
    assert "close to what moves" in said
    sheet = pixels(r.travel(steering(), "fl/steer", tmp_path / "a.png", **small))
    assert blob(sheet[:, :400], RED)[2] > 1500  # of 160,000: it was about 60 when the whole robot was drawn
    asked = heading(r.travel, steering(), "fl/steer", view="top", **small)
    assert "top view" in asked
    assert "the bottom view shows it better" in asked
    assert "looks the same in every position" in heading(r.travel, steering(False), "fl/steer", **small)


@pytest.mark.browser
def test_travel_looks_along_the_axis_where_another_joint_has_carried_it(heading) -> None:
    a = Assembly("wrist")
    base = a.add(RectTube(length=200), "base", at=Frame.at(-100, 0, 200))
    tube = a.add(RectTube(length=300), "arm")
    swing = Joint("arm", "revolute", -100, 100, home=-90)
    a.mount(tube["left"].shifted(x=20), base["right"].shifted(x=100), joint=swing)
    hand = a.add(Plate(thickness=10, size=(200, 30), color=RED), "hand")
    a.mount(hand["bottom"], tube["end"], joint=Joint("roll", "revolute", 0, 90))
    small = {"steps": 2, "size": (400, 400)}
    assert "top view" in heading(r.travel, a, "roll", **small)
    assert "front view" in heading(r.travel, a, "roll", pose={"arm": 0}, **small)


@pytest.mark.browser
def test_section_removes_the_near_half_and_fills_the_cut(can_render, tmp_path) -> None:
    a = Assembly("cut")
    a.add(RectTube(length=200, width=60, height=60, wall=10, color=GREEN), "tube", at=Frame.at(-100))
    a.add(block(RED), "near", at=Frame.at(y=-80))
    whole = pixels(r.render(a, ["right"], tmp_path, size=(600, 500))[0])
    cut = pixels(r.render(a, ["right"], tmp_path, size=(600, 500), section="y=0")[0])
    assert blob(whole, RED)[2]
    assert not blob(cut, RED)[2]
    middle = cut[:, 300]
    paper = cut[250, 2]
    solid = (np.abs(middle - paper) > 25).any(axis=1)[60:-80]
    # Walls 10 mm thick with a hollow between: the wall is lighter than the far inside face behind it.
    rows = np.nonzero(solid)[0] + 60
    wall = middle[rows[0] + 3 : rows[0] + 3 + len(rows) // 10]
    assert wall[:, 0].mean() > middle[rows[len(rows) // 2]][0] + 40


@pytest.mark.browser
def test_overlap_shows_in_a_section_and_contact_does_not(can_render, tmp_path) -> None:
    def pair(gap: float) -> Assembly:
        a = Assembly("pair")
        a.add(block(RED), "a", at=Frame.identity())
        a.add(block(BLUE), "b", at=Frame.at(x=40 + gap))
        return a

    clash, touch = pair(-10), pair(0)
    problem = find_overlaps(clash.parts())[0]
    sheet = pixels(r.close_up(clash, problem, tmp_path / "clash.png", size=(400, 300)))
    assert blob(sheet[300:, :400], "#ffd400")[2]
    fine = pixels(r.render(touch, ["right"], tmp_path, section="y", size=(400, 300))[0])
    assert not blob(fine, "#ffd400")[2]


@pytest.mark.browser
def test_a_cut_beside_everything_is_refused(can_render, tmp_path) -> None:
    small: dict[str, Any] = {"size": (400, 300)}
    with pytest.raises(BrowserError, match=r"x = 200\.5 mm misses .* from -120\.0 to 120\.0 mm"):
        r.render(markers(), ["right"], tmp_path, section="x=200.5", **small)
    with pytest.raises(BrowserError, match="misses everything"):
        r.render(markers(), ["right"], tmp_path, section="y=0", isolate=["left"], **small)
    # The slide passes this height only when it is up.
    r.travel(arm(), "lift", tmp_path / "t.png", steps=2, section="z=200", isolate=["two"], **small)
    with pytest.raises(BrowserError, match="misses everything"):
        r.render(arm(), ["right"], tmp_path, section="z=200", isolate=["two"], **small)
    turned = Assembly("turned")
    turned.add(block(RED), "a", at=Frame.identity().turned(45))
    turned.add(Plate(thickness=5, size=(10, 10)), "b", at=Frame.identity().turned(45).shifted(30, 30))
    with pytest.raises(BrowserError, match=r"to 49\.5 mm"):  # the box round the turned plate goes further
        r.render(turned, ["right"], tmp_path, section="y=60", **small)


@pytest.mark.browser
def test_a_wrong_value_is_refused_and_does_not_spoil_the_next_picture(can_render, tmp_path) -> None:
    look: dict[str, Any] = {"size": (400, 300)}
    before = r.render(markers(), ["iso"], tmp_path, **look)[0].read_bytes()
    mistakes: list[dict[str, Any]] = [
        {"style": "wire"}, {"show": ["axis"]}, {"explode": -1}, {"explode": float("nan")}, {"size": (0, 300)},
        {"section": "y=nan"}, {"pose": {"lift": float("inf")}},
    ]  # fmt: skip
    for wrong in mistakes:
        with pytest.raises(ValueError, match=r"no style|no extra|explode|width|section|needs a number"):
            r.render(arm(), ["iso"], tmp_path, **{**look, **wrong})
    with pytest.raises(ValueError, match="no section axis 'q'"):
        r.Section("q")  # type: ignore[arg-type]
    with pytest.raises(ValueError, match="no direction to look from"):
        r.View("nowhere", (0, 0, 0))
    with pytest.raises(ValueError, match="no configuration 'rised'; use one of home, raised"):
        r.travel(arm(), "lift", tmp_path / "t.png", pose="rised", **look)
    assert r.render(markers(), ["iso"], tmp_path, **look)[0].read_bytes() == before


@pytest.mark.browser
def test_a_close_up_without_its_parts_is_refused(heading, tmp_path) -> None:
    problem = error("too close", "one", "inner/hub", at=(0, 0, 60))
    small: dict[str, Any] = {"size": (400, 300)}
    with pytest.raises(r.NotShownError, match="one and inner/hub would not be in the picture"):
        r.close_up(arm(), problem, tmp_path / "a.png", isolate=["base"], **small)
    said = heading(r.close_up, arm(), problem, hide=["inner"], **small)
    assert "| one |" in said
    assert "inner/hub (not shown)" in said


@pytest.mark.browser
def test_legend_says_that_it_does_not_name_every_part(heading) -> None:
    a = Assembly("row")
    for i in range(8):
        a.add(block("#888888"), f"p{i}", at=Frame.at(x=60 * i))
    small: dict[str, Any] = {"size": (800, 400)}
    said = heading(r.render, a, ["top"], highlight=[f"p{i}" for i in range(8)], **small)
    assert "p3 | and 4 more. Some share a colour" in said
    assert (
        "| and 1 more |"
        in heading(r.render, a, ["top"], highlight=[f"p{i}" for i in range(5)], **small) + " |"
    )
    assert "more" not in heading(r.render, a, ["top"], highlight=["p0", "p1"], **small)


@pytest.mark.browser
def test_isolate_hide_highlight_and_their_mistakes(can_render, tmp_path) -> None:
    a = markers()
    small: dict[str, Any] = {"size": (400, 340)}
    only = pixels(r.render(a, ["iso"], tmp_path / "1", isolate=["up", "forward"], hide=["for*"], **small)[0])
    assert blob(only, BLUE)[2]
    assert not blob(only, RED)[2]
    marked = pixels(r.render(a, ["front"], tmp_path / "2", highlight=["left"], **small)[0])
    assert not blob(marked, GREEN)[2]
    with pytest.raises(BrowserError, match=r'matches "upp"; top level: middle, forward'):
        r.render(a, ["iso"], tmp_path, isolate=["upp"])
    with pytest.raises(BrowserError, match="nothing is left"):
        r.render(a, ["iso"], tmp_path, isolate=["up"], hide=["up"])
    with pytest.raises(ValueError, match="no view named 'side'"):
        r.render(a, ["side"], tmp_path)
    with pytest.raises(BrowserError, match='follows "lift"'):
        r.render(arm(), ["iso"], tmp_path, pose={"lift2": 5})


@pytest.mark.browser
def test_close_up_without_a_position_and_every_option_together(can_render, tmp_path) -> None:
    a = arm()
    problem = error("too weak", "inner/hub", pose=a.pose("raised"))
    assert Image.open(r.close_up(a, problem, tmp_path / "c.png", size=(400, 300))).size == (400, 300)
    limit = Overlay("limit", (-200, -200, -50), (200, 200, 300))
    path = r.contact_sheet(
        a, tmp_path / "all.png", ["iso", r.View("under", (1, 1, -1))], size=(400, 300), dark=True,
        section=r.Section("z", 10, "-"), explode=0.5, overlays=[limit], style="xray", perspective=True,
        show=["axes", "boxes", "interfaces", "mass"],
    )  # fmt: skip
    image = pixels(path)
    assert image.shape == (300, 800, 3)
    assert image[-3, 200].max() < 60  # dark background


# The interactive page -------------------------------------------------------------------------------------


HELPERS = """
function middle(selector) {
  const e = document.querySelector(selector);
  e.scrollIntoView({ block: "nearest" });
  const b = e.getBoundingClientRect();
  return [b.x + b.width / 2, b.y + b.height / 2];
}
function onPage(path, x, y, z) {
  const { stage, model } = viewer;
  const p = stage.project(stage.target.clone().set(x, y, z).applyMatrix4(model.byPath.get(path).drawn()));
  const b = document.getElementById("gl").getBoundingClientRect();
  return [p.x + b.x, p.y + b.y];
}
function worstContrast() {
  const parse = (color) => color.match(/[\\d.]+/g).map(Number);
  const linear = (v) => (v <= 0.04045 ? v / 12.92 : ((v + 0.055) / 1.055) ** 2.4);
  const light = (color) => {
    const [r, g, b] = parse(color).map((v) => linear(v / 255));
    return 0.2126 * r + 0.7152 * g + 0.0722 * b;
  };
  const behind = (e) => {
    const color = getComputedStyle(e).backgroundColor;
    return (parse(color)[3] ?? 1) > 0 ? color : behind(e.parentElement);
  };
  const words = "h1, h2, p, dt, dd, small, b, footer span, button:not(:disabled), .label, .count, .limits";
  return [...document.querySelectorAll(`${words}, .badge`)]
    .filter((e) => e.offsetParent && e.textContent.trim())
    .map((e) => {
      const [high, low] = [light(getComputedStyle(e).color), light(behind(e))].sort((x, y) => y - x);
      return [(high + 0.05) / (low + 0.05), e.textContent.slice(0, 40)];
    })
    .sort((x, y) => x[0] - y[0])[0];
}
"""


class Page:
    """The viewer in a hidden browser, used with real mouse and keyboard events."""

    def __init__(self, folder: Path) -> None:
        self.glb = folder / "arm.glb"
        self.server = ViewerServer(self.glb)
        self.browser = Browser()
        self.run = self.browser.evaluate
        self.browser.send(
            "Emulation.setDeviceMetricsOverride", width=1280, height=800, deviceScaleFactor=1, mobile=False
        )
        reduced = {"name": "prefers-reduced-motion", "value": "reduce"}
        self.browser.send("Emulation.setEmulatedMedia", features=[reduced])

    def start(self, assembly: Assembly, findings=None, overlays=()) -> None:
        """Load the page anew with this assembly. A new server has a new address, so nothing is remembered."""
        assert not self.browser.page_errors
        self.assembly = assembly
        self.write(findings, overlays)
        self.server.close()
        self.server = ViewerServer(self.glb)
        self.browser.open(self.server.url, ready="window.viewer && viewer.model")
        self.run(HELPERS)

    def write(self, findings=None, overlays=()) -> None:
        write_glb(self.assembly, self.glb, extras=viewer_extras(findings, overlays))

    def show(self, findings, overlays=(), settings=None) -> None:
        """Give the page a new version of the file, and wait until it is drawn."""
        write_glb(self.assembly, self.glb, extras=viewer_extras(findings, overlays, settings=settings))
        self.wait(lambda: self.run("viewer.version") == self.server.version())

    def wait(self, done: Callable[[], bool]) -> None:
        deadline = time.monotonic() + 10
        while not done():
            assert time.monotonic() < deadline, self.run("document.body.innerText")
            time.sleep(0.02)

    def until(self, selector: str, words: str) -> None:
        self.wait(lambda: words in self.text(selector))

    def slide(self, selector: str, value: float) -> None:
        self.run(
            f"(() => {{ const e = document.querySelector({selector!r}); e.value = {value};"
            " e.dispatchEvent(new Event('input')); })()"
        )

    def click(self, x: float, y: float) -> None:
        for kind in ("mouseMoved", "mousePressed", "mouseReleased"):
            self.browser.send("Input.dispatchMouseEvent", type=kind, x=x, y=y, button="left", clickCount=1)

    def press(self, selector: str) -> None:
        self.click(*self.run(f"middle({selector!r})"))

    def key(self, key: str) -> None:
        self.browser.send("Input.dispatchKeyEvent", type="keyDown", key=key)
        self.browser.send("Input.dispatchKeyEvent", type="keyUp", key=key)

    def where(self, path: str, x: float, y: float, z: float) -> list[float]:
        """Where a point of a part is on the page."""
        return self.run(f"onPage({path!r}, {x}, {y}, {z})")

    def text(self, selector: str) -> str:
        return self.run(f"document.querySelector({selector!r}).innerText")

    def selected(self) -> list[str]:
        return self.run("[...viewer.stage.selected].map(p => p.path)")


@pytest.fixture(scope="module")
def tab(can_render, tmp_path_factory):
    """One hidden browser for all tests of the page. To start one takes longer than to load the page."""
    tab = Page(tmp_path_factory.mktemp("page"))
    yield tab
    tab.browser.close()
    tab.server.close()


@pytest.fixture
def bench(tab):
    """The page, for tests that bring their own assembly to ``bench.start``."""
    yield tab
    assert not tab.browser.page_errors


THIN = error("too thin", "base", at=(0.0, 0.0, 25.4), fix="use thicker tube")


@pytest.fixture
def page(bench):
    """The page as it opens with an arm and one finding. No test sees what another one did to it."""
    bench.start(arm(), [THIN])
    return bench


@pytest.mark.browser
def test_page_selects_in_the_picture_and_in_the_tree(page) -> None:
    page.click(*page.where("base", 20, 0, 25.4))
    assert page.selected() == ["base"]
    assert "ARM-001" in page.text("#details")
    assert page.run("document.querySelector('.row[aria-selected=true] .label').textContent") == "base"
    page.press(".row:nth-of-type(5) .label")
    assert page.selected() == ["inner/hub", "inner/paddle"]
    page.key("i")
    assert page.run("viewer.stage.visibleParts().length") == 2
    page.press("#showall")
    page.key("Escape")
    assert page.run("[viewer.stage.visibleParts().length, viewer.stage.selected.size]") == [5, 0]


@pytest.mark.browser
def test_page_measures_hole_spacing(page) -> None:
    page.key("5")  # top
    page.key("m")
    for x in (50, 150):
        page.click(*page.where("base", x + 3, 0, 25.4))  # on the rim, not at the centre
    assert page.text("#distance") == "3.937 in (100.00 mm)"
    page.press("#measure")
    assert not page.run("viewer.measuring.on")


def drilled(length: float = 200, turned: float = 0) -> Assembly:
    """A 1 x 2 in tube along X, with three holes through both walls and one in the lower wall only."""
    a = Assembly("drilled")
    tube = RectTube(length=length)
    for x in (40, 100, 160):
        tube.drill("top", x, 0, 5, reason="open: for the test")
    tube.drill("bottom", 46, 0, 4, through="wall", reason="open: for the test")
    a.add(tube, "tube", at=Frame.identity().turned(turned))
    return a


def measured(page) -> str:
    return page.text("#measured").replace("\n\n", "\n")


@pytest.mark.browser
@pytest.mark.parametrize("perspective", [False, True])
@pytest.mark.parametrize(("key", "up"), [("5", 1), ("6", -1), ("7", 1)])  # top, bottom, iso
def test_measure_takes_the_hole_in_the_face_that_was_clicked(bench, key, up, perspective) -> None:
    """In a square view the holes of both walls lie behind each other. A student drills to this number."""
    side, way = ("top", "up") if up > 0 else ("bottom", "down")
    bench.start(drilled())
    if perspective:
        bench.press("#perspective")
    bench.key(key)
    bench.key("m")
    for x, beside in ((40, (2, 2.5)), (100, (0.5, -0.5)), (160, (-2, -2.5))):
        bench.click(*bench.where("tube", x + beside[0], beside[1], up * 25.4))
        values = "[pick.kind, ...pick.local.toArray(), pick.diameter]"
        pick = bench.run(f"(pick => {values})(viewer.measuring.picks.at(-1))")
        assert pick[0] == "hole centre"
        assert pick[1:] == pytest.approx([x, 0, up * 25.4, 5], abs=0.02)
        if x == 100:
            face = f"in the {side} face of tube (faces {way}, at Z = {up}.000 in ({up * 25.4:.2f} mm))"
            assert bench.text("#distance") == "2.362 in (60.00 mm)"
            assert measured(bench).count(f"hole centre, Ø 0.197 in (5.00 mm), {face}") == 2


PROBE = """
async function prober() {
  const [{ snap }, { stage, model }] = [await import("/measure.js"), viewer];
  const vector = (v) => stage.target.clone().set(...v);
  const page = (x, y, p) => { const s = stage.project(p); return Math.hypot(s.x - x, s.y - y); };
  /** A place at a distance and an angle from the middle of a round edge, in its plane. */
  const beside = ([place, way], reach, angle) => {
    const axis = vector(way);
    const u = vector(Math.abs(axis.x) < 0.9 ? [1, 0, 0] : [0, 1, 0]).cross(axis).normalize();
    const w = axis.clone().cross(u);
    const [a, b] = [reach * Math.cos(angle), reach * Math.sin(angle)];
    return vector(place).addScaledVector(u, a).addScaledVector(w, b);
  };
  return {
    beside,
    /** Show one part alone. */
    alone(path) {
      stage.only = new Set([model.byPath.get(path)]);
      stage.update();
    },
    /** Look at a place from a direction, so that `mm` there are `pixels` on the page. */
    aim(place, from, mm, pixels, perspective) {
      const d = vector(from).normalize();
      stage.setPerspective(perspective);
      stage.target.set(...place);
      stage.aim(d, vector(Math.abs(d.z) < 0.9 ? [0, 0, 1] : [1, 0, 0]), (stage.height * mm) / pixels);
    },
    /** Click at a place: where on the page, the first surface there, and what Measure takes. */
    click(place) {
      const { x, y } = stage.project(place);
      const [hit, pick] = [stage.pick(x, y), snap(stage, x, y)];
      const at = pick && pick.local.clone().applyMatrix4(pick.part.matrix).toArray();
      return { x, y, hit: hit?.point.toArray(), kind: pick?.kind, at, wide: pick?.diameter };
    },
    /** Pixels from a page position to a round edge or its middle, or to a corner, which has no radius. */
    distance(x, y, [place, way, radius]) {
      const rim = Array.from({ length: radius ? 90 : 0 }, (_, i) => beside([place, way], radius, i / 14.3));
      return Math.min(...[vector(place), ...rim].map((p) => page(x, y, p)));
    },
  };
}
"""

HOLES = """(async () => {
  const [probe, { stage }] = [await prober(), viewer];
  const out = [];
  for (const [path, mouths, rivals] of PARTS) {
    probe.alone(path);
    const visit = (view, i, reaches) => {
      const mouth = mouths[i];
      for (const reach of reaches) for (const angle of [0.4, 2.5, 4.6]) {
        const click = probe.click(probe.beside(mouth, reach, angle));
        const pixels = (edge) => probe.distance(click.x, click.y, edge);
        const outside = reach > mouth[2];
        const nearer = rivals[i].filter((r) => outside && pixels(r) < pixels(mouth) + 0.5).map((r) => r[0]);
        out.push([path, view, i, outside, click.hit, click.kind, click.at, nearer]);
      }
    };
    const reaches = (r, pixel) => [r + 3 * pixel, Math.max(r - 2 * pixel, 0.6 * r), 0.4 * r];
    stage.setPerspective(false);
    for (const view of ["front", "back", "left", "right", "top", "bottom", "iso"]) {
      document.querySelector(`[data-view=${view}]`).click();
      await new Promise((done) => requestAnimationFrame(() => requestAnimationFrame(done)));
      const [{ x, y, z }, pixel] = [stage.pointOfView().direction, stage.pixelSize];
      mouths.forEach(([, way, radius], i) => {
        if (way[0] * x + way[1] * y + way[2] * z > 0.3) visit(view, i, reaches(radius, pixel));
      });
    }
    mouths.forEach(([place, way, radius], i) => [8, 30, 80].forEach((pixels, k) => {
      const turn = (i + k) % 4; // square on or leaning, each with and without perspective
      const from = turn < 2 ? way : way.map((v, axis) => v + 0.6 * way[(axis + 1) % 3]);
      probe.aim(place, from, radius, pixels, turn % 2 === 1);
      visit(`${pixels} pixels, way ${turn}`, i, reaches(radius, radius / pixels));
    }));
  }
  return out;
})()"""


Mouth = tuple[list[float], list[float], float]


def mouths(placed) -> tuple[list[Mouth], list[list[float] | None]]:
    """Where each hole of a part comes out of it, as the design says: middle, way out and radius. Then the
    middle of its flat floor, if it has one."""
    faces, found, floors = placed.part.faces(), [], []
    turn, move = placed.frame.matrix[:3, :3], placed.frame.matrix[:3, 3]
    for drilled in placed.part.holes:
        near = faces[drilled.face].shifted(drilled.x, drilled.y)
        ends = [(near.origin, near.z_axis)]
        for far in faces.values() if drilled.through == "all" and drilled.hole.depth is None else ():
            if np.dot(far.z_axis, near.z_axis) < -0.9999:
                depth = np.dot(np.subtract(far.origin, near.origin), far.z_axis)
                ends.append((tuple(near.origin + depth * np.array(far.z_axis)), far.z_axis))
        radius, depth = drilled.hole.diameter / 2, drilled.hole.depth
        found += [((turn @ place + move).tolist(), (turn @ way).tolist(), radius) for place, way in ends]
        floors += [
            None if depth is None else (turn @ (np.array(p) - depth * np.array(w)) + move).tolist()
            for p, w in ends
        ]

    def swallowed(a) -> bool:
        """Whether a hole comes out inside a wider one, and so has no edge of its own there."""
        near = [b for b in found if b[2] > a[2] and np.dot(a[1], b[1]) > 0.9999]
        return any(np.linalg.norm(np.subtract(a[0], b[0])) < a[2] + b[2] for b in near)

    kept = [i for i, a in enumerate(found) if not swallowed(a)]
    return [found[i] for i in kept], [floors[i] for i in kept]


def rivals(placed, mouth: Mouth) -> list[tuple[list[float], list[float], float]]:
    """The corners and round edges that the exact solid has in the face of a hole, close to the hole. They
    look like a mouth, and a corner has no radius."""
    turn, move = placed.frame.matrix[:3, :3], placed.frame.matrix[:3, 3]
    middle, way, radius = mouth
    rounds = [e for e in placed.part.shape().edges() if e.geom_type == GeomType.CIRCLE and e.is_closed]
    seams = {tuple(np.round(tuple(e @ 0), 3)) for e in rounds}
    corners = [tuple(v) for v in placed.part.shape().vertices()]
    out = [(turn @ p + move, 0) for p in corners if tuple(np.round(p, 3)) not in seams]
    out += [(turn @ tuple(e.arc_center) + move, e.radius) for e in rounds]
    return [
        (p.tolist(), way, r)
        for p, r in out
        if abs(np.dot(p - middle, way)) < 0.02 and np.linalg.norm(p - middle) < radius + r + 10
    ]


@pytest.mark.browser
@pytest.mark.parametrize("design", ["demo_elevator", "defects/mid_travel_collision"])
def test_measure_agrees_with_the_design_at_every_hole_of_its_made_parts(bench, design) -> None:
    """Beside each hole and in it, from far away and from close by. Something else may be taken only when the
    exact solid has it in the same face, and nearer to the pointer."""
    assembly = load_design(design, {}).assembly
    bench.start(assembly)
    made = {p.part.key: p for p in assembly.parts() if isinstance(p.part, MadePart) and p.part.holes}
    known = {p.path: mouths(p) for p in made.values()}
    parts = [
        (p.path, ends, [rivals(p, m) for m in ends]) for p in made.values() for ends, _ in [known[p.path]]
    ]
    bench.run(PROBE)
    clicks = bench.run(HOLES.replace("PARTS", json.dumps(parts)))
    wrong = []
    for path, view, i, beside, hit, kind, place, nearer in clicks:
        (middle, way, _), floor = (known[path][k][i] for k in (0, 1))
        on_floor = floor and not beside and abs(np.dot(np.subtract(hit, floor), way)) < 0.02
        right = [floor] if on_floor else [middle, *nearer]
        if not any(np.linalg.norm(np.subtract(place or [1e9] * 3, p)) < 0.03 for p in right):
            wrong.append((path, view, i, beside, kind, place, right))
    assert not wrong
    assert len(clicks) > 10_000


@dataclass(eq=False, kw_only=True)
class Opening(Part):
    """A thin plate with a round opening, 120 mm wide."""

    def interfaces(self):
        return {}

    def build(self, lod):
        return Box(200, 200, 5) - Cylinder(60, 5)


@dataclass(eq=False, kw_only=True)
class Stepped(Part):
    """A plate 200 x 80 x 20 mm, with its top at z=0 and a hole of each kind in it."""

    def interfaces(self):
        return {}

    def build(self, lod):
        plate = Pos(0, 0, -10) * Box(200, 80, 20)
        plate -= Pos(-70, 0, -4) * Cylinder(8, 8) + Pos(-70, 0, 0) * Cylinder(4, 60)  # a counterbore
        plate -= Pos(-30, 0, -5) * Cylinder(5, 10)  # a hole with a flat floor
        plate -= Pos(10, 0, -2) * Cone(3, 7, 4) + Pos(10, 0, 0) * Cylinder(3, 60)  # a countersink
        return plate - Pos(60, 0, -3) * Cylinder(25, 6) - Pos(60, 0, 0) * Cylinder(20, 60)  # a bearing seat


STEPS = """(async () => {
  const probe = await prober();
  const out = [];
  probe.alone("part");
  for (const [x, z, reach, radius] of CLICKS) for (let i = 0; i < 12; i++) {
    const [pixels, way] = [[8, 30, 80][i % 3], i % 4];
    const lean = way < 2 ? 0 : 0.1;
    probe.aim([x, 0, z], [lean, lean, 1], radius, pixels, way % 2 === 1);
    for (const angle of [0.4, 2.5, 4.6]) {
      const { kind, at, wide } = probe.click(probe.beside([[x, 0, z], [0, 0, 1]], reach, angle));
      out.push([x, z, reach, pixels, way, kind, at, wide]);
    }
  }
  return out;
})()"""


@pytest.mark.browser
def test_measure_takes_the_step_of_a_hole_that_was_clicked(bench) -> None:
    """The depth of a counterbore or a bearing seat is what somebody drills or prints to."""
    a = Assembly("a")
    a.add(Stepped(), "part", at=Frame.identity())
    bench.start(a)
    bench.run(PROBE)
    clicks = {  # hole, height of the edge, distance from the axis, radius: the right height and diameter
        (-70, 0, 8.5, 8): (0, 16), (-70, -8, 6, 8): (-8, None), (-70, -8, 2, 4): (-8, 8),
        (-30, 0, 5.5, 5): (0, 10), (-30, -10, 2, 5): (-10, 10),
        (10, 0, 7.4, 7): (0, 14), (10, 0, 5, 7): (0, 14), (10, 0, 1, 7): (0, 14),
        (60, 0, 25.8, 25): (0, 50), (60, -6, 22.5, 25): (-6, None), (60, -6, 12, 20): (-6, 40),
    }  # fmt: skip
    done = bench.run(STEPS.replace("CLICKS", json.dumps(list(clicks))))
    wrong = []
    for x, z, reach, *how, kind, place, wide in done:
        height, diameter = next(v for k, v in clicks.items() if k[:3] == (x, z, reach))
        right = kind == "hole centre" and place == pytest.approx([x, 0, height], abs=0.03)
        if not right or (diameter and wide != pytest.approx(diameter, abs=0.03)):
            wrong.append((x, z, reach, *how, kind, place, wide))
    assert not wrong
    assert len(done) == 11 * 36


@pytest.mark.browser
def test_measure_gives_the_depth_of_a_counterbore(bench) -> None:
    a = Assembly("a")
    a.add(Stepped(), "part", at=Frame.identity())
    bench.start(a)
    bench.key("5")
    bench.key("m")
    bench.click(*bench.where("part", -70, 8.6, 0))
    bench.click(*bench.where("part", -70, 6, -8))
    assert "Between faces\n0.315 in (8.00 mm)" in measured(bench)


@pytest.mark.browser
def test_measure_looks_through_an_opening_whose_middle_is_out_of_the_picture(bench) -> None:
    a = Assembly("a")
    tube = RectTube(length=200)
    tube.drill("top", 20, 0, 5, reason="open: for the test")
    a.add(tube, "tube", at=Frame.at(z=-100))
    a.add(Opening(), "opening", at=Frame.at(60, 0, 0))
    bench.start(a)
    bench.run(PROBE)
    look = """(async () => {
      const probe = await prober();
      const hole = [[20, 0, -74.6], [0, 0, 1]];
      probe.aim(...hole, 2.5, PIXELS, false);
      const { at, wide } = probe.click(probe.beside(hole, 2.7, 1));
      return [wide, ...at];
    })()"""
    # As long as the middle of the opening is in sight, a click in it means the opening.
    assert bench.run(look.replace("PIXELS", "10")) == pytest.approx([120, 60, 0, 2.5], abs=0.01)
    assert bench.run(look.replace("PIXELS", "80")) == pytest.approx([5, 20, 0, -74.6], abs=0.01)


WAYS = [(1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1)]  # front, back, left and so on
PITS = [(-7.313, 4.127), (9.561, -3.389)]


@dataclass(eq=False, kw_only=True)
class Pitted(Part):
    """A cube of 60 mm with two blind holes in each side, 4 mm wide and 6.3 mm deep, at uneven places."""

    def interfaces(self):
        return {}

    def build(self, lod):
        cube = Box(60, 60, 60)
        for way in WAYS:
            side = Plane(tuple(np.multiply(way, 30)), z_dir=way)
            for x, y in PITS:
                cube -= side * Pos(x, y, 0) * Cylinder(2, 12.6)
        return cube


@pytest.mark.browser
def test_measure_takes_the_middle_of_a_blind_hole_in_every_view_and_place(bench) -> None:
    """In a square view the edge of the floor lies exactly behind the edge of the hole, and rounding must not
    decide which of them is in sight."""
    a = Assembly("a")
    a.add(Pitted(), "part", at=Frame.at(-259.347, 113.902, 82.561))
    bench.start(a)
    bench.run(PROBE)
    move = np.array(a.parts()[0].frame.origin)
    pits = [[Plane((0, 0, 0), z_dir=way) * Pos(x, y, 23.7) for x, y in PITS] for way in WAYS]
    floors = [[(move + tuple(pit.position)).tolist() for pit in pair] for pair in pits]
    look = """(async () => {
      const [probe, { stage }, out] = [await prober(), viewer, []];
      for (const perspective of [false, true]) for (const [i, floors] of FLOORS.entries()) {
        stage.setPerspective(perspective);
        document.querySelectorAll("#views button")[i].click();
        await new Promise(requestAnimationFrame);
        const { direction, up } = stage.pointOfView();
        for (let n = 0; n < 60; n++) {
          const [floor, shift] = [floors[n % 2], [0.618, 0.414, 0.732].map((k) => 8 * ((k * n) % 1) - 4)];
          stage.target.set(...floor.map((v, axis) => v + shift[axis]));
          stage.aim(direction, up, (stage.height * 2) / [8, 15, 30, 60][n % 4]);
          const place = probe.beside([floor, direction.toArray()], [0.4, 1.2, 1.9][n % 3], n);
          const { hit, kind, at } = probe.click(place);
          out.push([perspective, i, n, hit, kind, at]);
        }
      }
      return out;
    })()"""
    clicks = bench.run(look.replace("FLOORS", json.dumps(floors)))
    wrong = []
    for perspective, i, n, hit, *pick in clicks:
        floor, way = floors[i][n % 2], WAYS[i]
        on_floor = abs(np.dot(np.subtract(hit, floor), way)) < 0.02
        assert on_floor or perspective  # which shows the wall of the hole too
        if pick[1] != pytest.approx(floor if on_floor else np.add(floor, np.multiply(6.3, way)), abs=0.02):
            wrong.append((perspective, i, n, hit, *pick))
    assert not wrong
    assert len(clicks) == 2 * 6 * 60


INTO = """(async () => {
  const [probe, out] = [await prober(), []];
  for (const [name, place, way, radius, reaches] of PLACES) for (const pixels of [8, 15, 30, 60]) {
    for (const perspective of [false, true]) for (const reach of reaches) {
      probe.aim(place, way, radius, pixels, perspective);
      for (let angle = 0.2; angle < 6; angle += 0.9) {
        const { hit, kind, at, wide } = probe.click(probe.beside([place, way], reach, angle));
        out.push([name, pixels, perspective, reach, angle, hit, kind, at, wide]);
      }
    }
  }
  return out;
})()"""  # looks into each hole and clicks in it: name, middle, way out, radius, distances from the axis


@pytest.mark.browser
def test_measure_takes_the_middle_of_a_hole_with_something_in_it(bench) -> None:
    """The corners of a screw's socket or a hex shaft are beside the middle. A student drills to this."""
    a = Assembly("a")
    plate = Plate(thickness=20, size=(200, 80))
    plate.drill("top", 60, 0, 10, reason="open: for the test")  # a plain hole with a sunk screw
    plate.drill("top", 20, 0, 16, reason="open: for the test")  # a wide one with a sunk hex shaft
    a.add(plate, "plate", at=Frame.at(z=-20))
    a.add(Stepped(), "stepped", at=Frame.at(y=100))
    down = Frame.rotation("+X", 180)
    screw = Screw(thread="1/4-20", length=inch(1))
    a.add(screw, "sunk", at=Frame.at(60, 0, -3 - screw.head_height) @ down)
    a.add(screw, "bored", at=Frame.at(-70, 100, -8) @ down)
    a.add(HexShaft(length=30), "shaft", at=Frame.at(20, 0, -32))
    bench.start(a)
    bench.run(PROBE)
    up, key, head = (0, 0, 1), screw.key_size / 2, screw.head_diameter / 2
    places = {
        "socket": ((60, 0, 0), up, 5, [0.3 * key, 0.9 * key]),
        "socket in a counterbore": ((-70, 100, 0), up, 8, [0.3 * key, 0.9 * key]),
        "top of a head": ((60, 0, 0), up, 5, [1.25 * key, 0.9 * head]),
        "top of a head in a counterbore": ((-70, 100, 0), up, 8, [1.25 * key, 0.9 * head]),
        "floor of the counterbore": ((-70, 100, 0), up, 8, [6, 7.5]),
        "hex shaft": ((20, 0, 0), up, 8, [1, 6]),
        "floor beside the hex shaft": ((20, 0, 0), up, 8, [7.7]),
    }
    # Height, or None for that of the clicked place, and width, which only a round edge has.
    right = {
        "socket": (None, None), "top of a head": (-3, 2 * head), "hex shaft": (-2, None),
        "socket in a counterbore": (None, None), "floor of the counterbore": (-8, None),
        "top of a head in a counterbore": (screw.head_height - 8, 2 * head),
        "floor beside the hex shaft": (0, 16),
    }  # fmt: skip
    clicks = bench.run(INTO.replace("PLACES", json.dumps([[name, *v] for name, v in places.items()])))
    wrong = []
    for name, *how, hit, _, place, wide in clicks:
        height, width = right[name]
        middle = [*places[name][0][:2], hit[2] if height is None else height]
        if place != pytest.approx(middle, abs=0.03) or (width and wide != pytest.approx(width, abs=0.03)):
            wrong.append((name, *how, place, wide))
    assert not wrong


@pytest.mark.browser
def test_measure_looks_through_a_washer_at_its_screw_in_the_exploded_view(bench) -> None:
    """The page draws the whole screw below its washer then, but on the robot it goes through it."""
    a = Assembly("a")
    screw, washer = Screw(thread="1/4-20", length=inch(2)), Washer(thread="1/4-20")
    a.add(washer, "washer", at=Frame.at(60, 0, 40))
    a.add(screw, "screw", at=Frame.at(60, 0, 40 + washer.thickness) @ Frame.rotation("+X", 180))
    a.add(Plate(thickness=5, size=(200, 100)), "plate", at=Frame.at(z=-60))
    bench.start(a)
    bench.run(PROBE)
    look = """(async () => {
      const [probe, { stage, model }] = [await prober(), viewer];
      stage.explode = 0.9;
      stage.update();
      const [washer, screw] = ["washer", "screw"].map((path) => model.byPath.get(path));
      const middle = washer.center(washer.drawn()).toArray();
      const out = [screw.corners().every(({ z }) => z < middle[2])];
      for (const pixels of [8, 15, 30, 60]) for (const reach of [0.8, 2]) {
        probe.aim(middle, [0, 0, 1], 3.2, pixels, false);
        for (let angle = 0.2; angle < 6; angle += 0.9) {
          out.push(probe.click(probe.beside([middle, [0, 0, 1]], reach, angle)));
        }
      }
      return out;
    })()"""
    below, *clicks = bench.run(look)
    assert below
    assert not [c for c in clicks if c["at"][:2] != pytest.approx([60, 0], abs=0.03)]


@pytest.mark.browser
def test_measure_gives_the_spacing_of_holes_with_screws_in_them_on_a_whole_robot(bench) -> None:
    """The screws of a swerve module, seen from below."""
    robot = load_design("drive_base", {}).assembly
    screws = [next(p for p in robot.parts() if p.path == f"fl_screw_y{i}").frame.origin for i in (2, 3)]
    bench.start(robot)
    bench.key("6")
    bench.key("m")
    middle = np.mean(screws, axis=0).tolist()
    for pixels in (8, 15, 30, 60):
        bench.run(f"""(() => {{
          const {{ stage, draw }} = viewer;
          const {{ direction, up }} = stage.pointOfView();
          stage.target.set(...{middle});
          stage.aim(direction, up, (stage.height * 4.2) / {pixels});
          draw();
        }})()""")
        for (x, y, _), across, along in zip(screws, (0.5, -0.6), (1.2, -1.3), strict=True):
            bench.click(
                *bench.where("fl/body", *robot_point(robot, "fl/body", (x + across, y + along, 36.5)))
            )
        assert bench.text("#distance") == "1.000 in (25.40 mm)", pixels
        assert "corner" not in measured(bench)


def robot_point(robot: Assembly, path: str, place: tuple[float, float, float]) -> tuple[float, ...]:
    """A place on the robot as one of its parts sees it."""
    return next(p for p in robot.parts() if p.path == path).frame.inverse().point(place)


@pytest.mark.browser
def test_measure_takes_a_small_hole_behind_a_wide_opening(bench) -> None:
    """With the middle of the opening in the picture or not, and with something behind the hole or not."""
    a = Assembly("a")
    a.add(Opening(), "opening", at=Frame.at(60, 0, 0))
    plate = Plate(thickness=5, size=(70, 80))  # with nothing behind its holes
    for x, y in ((40, 0), (40, 25.4), (1, 0)):
        plate.drill("top", x - 20, y, 5, reason="open: for the test")
    a.add(plate, "plate", at=Frame.at(20, 0, -80))
    tube = RectTube(length=60)  # with its lower wall behind the holes
    for x in (60, 90):
        tube.drill("top", x - 56, 0, 5, through="wall", reason="open: for the test")
    a.add(tube, "tube", at=Frame.at(56, 0, -100.4))
    bench.start(a)
    bench.run(PROBE)
    small = [(40, 0, -75), (40, 25.4, -75), (90, 0, -75), (60, 0, -75)]  # the last in line with the opening
    places = [[i, middle, (0, 0, 1), 2.5, [0.5, 2.3]] for i, middle in enumerate(small)]
    clicks = bench.run(INTO.replace("PLACES", json.dumps(places)))
    assert not [c for c in clicks if [*c[-2], c[-1]] != pytest.approx([*small[c[0]], 5], abs=0.03)]

    bench.run("viewer.stage.setPerspective(false)")
    bench.key("5")
    bench.key("m")
    for y in (0, 25.4):
        bench.click(*bench.where("plate", 20.4, y + 0.3, 5))
    assert bench.text("#distance") == "1.000 in (25.40 mm)"
    bench.click(*bench.where("plate", -18, 0, 5))  # the opening hides part of the edge of the third hole
    assert "The page cannot tell which hole you mean" in measured(bench)
    assert "1.000" not in measured(bench)  # the length before is not that of this click


@pytest.mark.browser
def test_measure_takes_the_front_one_of_two_holes_for_one_screw(bench) -> None:
    """A clearance hole over a tapped one. How much of the tapped one is in sight changes nothing, and one of
    them is 0.3 mm out of line, as when two plates do not quite fit."""
    a = Assembly("a")
    for name, z, wide, off in (("front", 0, 6.8, 0), ("back", -10, 5.1, 0.3)):
        plate = Plate(thickness=6, size=(80, 40))
        for x in (-12.7, 12.7 + off):
            plate.drill("top", x, 0, wide, reason="open: for the test")
        a.add(plate, name, at=Frame.at(z=z))
    bench.start(a)
    bench.run(PROBE)
    places = [[x, (x, 0, 6), (lean, 0, 1), 3.4, [0.5, 2]] for x in (-12.7, 12.7) for lean in (0, 0.05, 0.2)]
    clicks = bench.run(INTO.replace("PLACES", json.dumps(places)))
    assert not [c for c in clicks if [*c[-2], c[-1]] != pytest.approx([c[0], 0, 6, 6.8], abs=0.03)]


@dataclass(eq=False, kw_only=True)
class Slotted(Part):
    """A block with its top at z=0 and two holes that have no round floor: one ends halfway in a slot from the
    side, and the other in a pocket for a nut."""

    def interfaces(self):
        return {}

    def build(self, lod):
        block = Pos(0, 0, -20) * Box(120, 60, 40) - Pos(-30, 30, -10) * Box(30, 60, 10)
        block -= Pos(-30, 0, -4) * Cylinder(5, 8) + Pos(-30, 0, -7) * Cylinder(5, 2)
        return block - Pos(30, 0, -2) * Cylinder(9, 4) - Pos(30, 0, -10) * extrude(RegularPolygon(7, 6), 10)


@pytest.mark.browser
def test_measure_gives_the_middle_and_the_depth_of_a_floor_that_is_not_round(bench) -> None:
    a = Assembly("a")
    a.add(Slotted(), "part", at=Frame.identity())
    bench.start(a)
    bench.run(PROBE)
    look = """(async () => {
      const [probe, out] = [await prober(), []];
      for (const [x, y, z] of [[-30.4, -1, -8], [-30, -4.7, -8], [31, 1, -10]]) {
        for (const pixels of [8, 30, 120]) for (const from of [[0, 0, 1], [0.05, 0.02, 1]]) {
          probe.aim([x, y, z], from, 5, pixels, false);
          const place = probe.beside([[x, y, z], [0, 0, 1]], 0, 0);
          const { at, wide } = probe.click(place);
          out.push([[Math.round(x / 30) * 30, 0, z], pixels, at, wide]);
        }
      }
      return out;
    })()"""
    clicks = bench.run(look)
    assert not [c for c in clicks if c[2] != pytest.approx(c[0], abs=0.02)]
    assert {c[3] for c in clicks} == {None}  # the page does not know how wide the hole is there


@dataclass(eq=False, kw_only=True)
class Recessed(Part):
    """A block with its top at z=0 and a round recess in it, 80 mm wide. On its floor stand two square bosses
    and a rib from wall to wall, and none of them is in the middle."""

    def interfaces(self):
        return {}

    def build(self, lod):
        block = Pos(0, 0, -15) * Box(120, 120, 30) - Pos(0, 0, -8) * Cylinder(40, 16)
        block += Pos(-20, 0, -11) * Box(12, 12, 10) + Pos(20, 0, -11) * Box(12, 12, 10)
        return block + (Pos(0, -20, -11) * Box(120, 6, 10) & Pos(0, 0, -11) * Cylinder(41, 10))


@pytest.mark.browser
def test_measure_takes_what_stands_in_a_recess_where_it_was_clicked(bench) -> None:
    """The middle of the recess is in the air there, and two bosses would be 0 mm apart."""
    a = Assembly("a")
    a.add(Recessed(), "part", at=Frame.identity())
    bench.start(a)
    bench.run(PROBE)
    places = [
        [name, (x, y, -6), (0, 0, 1), 5, [0]]
        for name, x, y in (("a", -19, 1), ("b", 21, -1), ("rib", 2, -20))
    ]
    clicks = bench.run(INTO.replace("PLACES", json.dumps(places)))
    clicked = [c for c in clicks if c[1] >= 30]  # where no corner is within reach
    assert not [c for c in clicked if c[-2] != pytest.approx(c[-4], abs=0.02)]
    assert not [c for c in clicks if c[-2][2] != pytest.approx(-6, abs=0.02)]


@pytest.mark.browser
@pytest.mark.parametrize("off", [0, 1])
def test_measure_takes_the_corner_of_a_small_part_behind_a_wide_opening(bench, off) -> None:
    """It is not in the opening as a screw is in its hole. So its corners count, also in line with it."""
    a = Assembly("a")
    a.add(Opening(), "opening", at=Frame.at(80 + off, 10, 0))
    a.add(Plate(thickness=5, size=(30, 20)), "plate", at=Frame.at(80, 10, -60))
    bench.start(a)
    bench.key("5")
    bench.key("m")
    for x in (-14.7, 14.7):
        bench.click(*bench.where("plate", x, 9.7, 5))
    assert bench.text("#distance") == "1.181 in (30.00 mm)"


@pytest.mark.browser
def test_measure_takes_the_near_end_of_a_hole_whose_middle_is_just_outside_the_picture(bench) -> None:
    """In perspective the middle of the far end is still in the picture then."""
    a = Assembly("a")
    plate = Plate(thickness=6, size=(100, 100))
    plate.drill("top", 0, 0, 20, reason="open: for the test")
    a.add(plate, "plate", at=Frame.at(z=-6))
    bench.start(a)
    bench.run(PROBE)
    look = """(async () => {
      const [probe, { stage }] = [await prober(), viewer];
      probe.aim([-(stage.height / 2 + 5) / 10, 0, 0], [0, 0, 1], 1, 10, true); // X points up on the page
      const vector = (x, z) => stage.target.clone().set(x, 0, z);
      const inside = (z) => stage.project(vector(0, z)).y >= 0;
      return [inside(0), inside(-6), probe.click(vector(-7, 0)).at];
    })()"""
    near, far, at = bench.run(look)
    assert (near, far) == (False, True)
    assert at == pytest.approx([0, 0, 0], abs=0.02)


@pytest.mark.browser
def test_measure_takes_only_what_a_section_leaves(bench) -> None:
    """The cut face is a rectangle 25.4 x 50.8 mm, and its corners are where a student would measure it."""
    bench.start(drilled())
    bench.press("[data-axis=x]")
    bench.slide("#cutat", 70)
    bench.key("1")  # from the front, where the removed half was
    bench.key("m")
    for z in (25.4, -25.4):
        bench.click(*bench.where("tube", 70, 12, z * 0.98))
    assert bench.text("#distance") == "2.000 in (50.80 mm)"
    assert bench.run("viewer.measuring.picks.map(p => Math.round(p.local.x * 100))") == [7000, 7000]
    assert measured(bench).count("corner of the cut face of tube") == 2
    bench.slide("#cutat", 90)  # the places on the cut face are gone
    assert bench.run("viewer.measuring.picks.length") == 0
    assert "Click the first point" in measured(bench)


@pytest.mark.browser
def test_a_measurement_ends_with_the_part_that_it_was_taken_on(bench) -> None:
    bench.start(drilled())
    bench.key("5")
    bench.key("m")

    def take() -> None:
        for x in (0.3, 199.7):
            bench.click(*bench.where("tube", x, 12.4, 25.4))
        assert bench.text("#distance") == "7.874 in (200.00 mm)"

    take()
    bench.show(None, settings={"nothing": "that matters"})  # built again, and still the same
    assert bench.text("#distance") == "7.874 in (200.00 mm)"
    bench.assembly = drilled(150)
    bench.show(None)
    assert bench.run("viewer.measuring.picks.length") == 0
    assert "The measurement was cleared: tube has changed." in measured(bench)
    assert "7.874" not in bench.run("document.body.innerText")

    bench.assembly = drilled()
    bench.show(None)
    take()
    bench.press(".row .label")
    bench.key("h")
    assert bench.run("viewer.measuring.picks.length") == 0
    bench.key("a")


def printed(length: float) -> Assembly:
    """A part whose length is in its code and not in a parameter, as when somebody edits the design."""

    @dataclass(eq=False, kw_only=True)
    class Bracket(Part):
        def interfaces(self):
            return {}

        def build(self, lod):
            return Box(length, 30, 10)

    a = Assembly("a")
    a.add(Bracket(), "bracket", at=Frame.identity())
    return a


@pytest.mark.browser
def test_a_measurement_ends_when_only_the_code_of_a_part_changes(bench) -> None:
    long, same, short = printed(100), printed(100), printed(80)
    assert len({a.parts()[0].part.key for a in (long, same, short)}) == 1
    bench.start(long)
    bench.key("5")
    bench.key("m")
    for x in (-49.7, 49.7):
        bench.click(*bench.where("bracket", x, 14.7, 5))
    assert bench.text("#distance") == "3.937 in (100.00 mm)"
    bench.assembly = same
    bench.show(None)
    assert bench.text("#distance") == "3.937 in (100.00 mm)"
    bench.assembly = short
    bench.show(None)
    assert "The measurement was cleared: bracket has changed." in measured(bench)
    assert "3.937" not in bench.run("document.body.innerText")


@pytest.mark.browser
def test_a_measurement_says_where_a_corner_is_that_was_clicked_from_outside(bench) -> None:
    """Three of the four sides of an outer corner are beside the part, so such clicks are common."""

    def outside(part: str, x: float, y: float, z: float) -> None:
        across, down = bench.where(part, x, y, z)
        bench.click(across + np.sign(x) * 3, down - np.sign(y) * 3)

    slanted, unknown = (
        "so this is the slanted distance",
        "does not know whether the two places are in one face",
    )
    bench.start(lifted())
    bench.key("5")
    bench.key("m")
    bench.click(*bench.where("load", 19.5, 19.5, 40))
    outside("base", 40, 40, 80)
    said = measured(bench)
    assert bench.text("#distance") == "1.929 in (48.99 mm)"  # 20, 20 and 40 mm
    assert slanted in said
    assert (
        "corner of base (at X = 1.575 in (40.00 mm), Y = 1.575 in (40.00 mm), Z = 3.150 in (80.00 mm))"
        in said
    )
    for y, says_unknown in ((40, False), (-40, True)):  # along the edge, then across the face
        outside("base", 40, 40, 80)
        outside("base", -40, y, 80)
        assert (unknown in measured(bench)) == says_unknown
        assert slanted not in measured(bench)
    bench.click(*bench.where("base", 39.5, 39.5, 80))
    outside("base", -40, -40, 80)  # it is in the face of the first place
    assert "slanted" not in measured(bench)


@pytest.mark.browser
def test_measure_says_when_nothing_is_there(bench) -> None:
    bench.start(lifted())
    bench.key("5")
    bench.key("m")
    bench.click(*bench.where("base", 39.5, 39.5, 80))
    bench.click(*bench.where("base", 55, 0, 80))
    assert "There is nothing to measure at that place." in measured(bench)
    assert bench.run("viewer.measuring.picks.length") == 1
    bench.click(*bench.where("base", -39.5, 39.5, 80))
    assert bench.text("#distance") == "3.150 in (80.00 mm)"


@pytest.mark.browser
def test_measure_finds_a_round_edge_that_is_partly_out_of_the_picture(bench) -> None:
    """Close to an edge of 50 mm, the ends of its pieces are far away, cut off or behind the eye."""
    a = Assembly("a")
    a.add(Stepped(), "part", at=Frame.identity())
    bench.start(a)
    bench.run(PROBE)
    clicks = bench.run("""(async () => {
      const [probe, { stage }] = [await prober(), viewer];
      const [hole, out] = [[[60, 0, 0], [0, 0, 1]], []];
      for (const cut of [null, { axis: "x", at: 60.5, flip: false }]) for (const pixels of [300, 4000]) {
        stage.cut = cut;
        probe.alone("part");
        for (const perspective of [false, true]) for (let angle = 3.15; angle < 6.3; angle += 0.07) {
          const place = probe.beside(hole, 25 + 25 / pixels, angle); // in the half that the section leaves
          probe.aim(place.toArray(), [0.3, -0.2, 0.2], 25, pixels, perspective);
          out.push([Boolean(cut), pixels, perspective, angle, probe.click(place).at]);
        }
      }
      return out;
    })()""")
    assert not [c for c in clicks if c[-1] != pytest.approx([60, 0, 0], abs=0.03)]


@pytest.mark.browser
def test_measure_never_takes_what_is_behind_the_eye(bench) -> None:
    """In perspective, a corner behind the eye also has a position on the page, perhaps in the empty sky."""
    a = Assembly("a")
    a.add(Stepped(), "part", at=Frame.identity())
    bench.start(a)
    bench.run(PROBE)
    eye, corner, sky = bench.run("""(async () => {
      const [probe, { stage }] = [await prober(), viewer];
      const tall = 2 * 50 * Math.tan((14 * Math.PI) / 180); // mm on the page, so that the eye is at x=50
      probe.aim([100, 0, 5], [-1, 0, 0], tall, stage.height, true);
      const places = [[-100, 40, 0], [200, -40, 10]]; // a corner, and the place opposite to it
      return [stage.camera.position.x, ...places.map((p) => probe.click(stage.target.clone().set(...p)))];
    })()""")
    assert eye == pytest.approx(50, abs=0.01)
    assert (corner["x"], corner["y"]) == pytest.approx((sky["x"], sky["y"]))
    assert sky["at"] is None


@pytest.mark.browser
def test_a_measurement_follows_a_joint(bench) -> None:
    """From the block on the slide to the block below it, whichever way the slide goes."""
    bench.start(lifted())
    bench.key("1")
    bench.key("m")
    bench.click(*bench.where("load", 20, 19.5, 39.5))
    bench.click(*bench.where("base", 40, 39.5, 0.5))
    assert "Along Z\n4.724 in (120.00 mm)" in measured(bench)
    bench.slide("[data-joint=lift] input", 50)
    assert "Along Z\n6.693 in (170.00 mm)" in measured(bench)


@pytest.mark.browser
def test_a_measurement_says_when_it_is_slanted_or_only_about_right(bench) -> None:
    a = drilled()
    round_corner = Plate(thickness=40, size=(100, 100), corner_radius=30)
    a.add(round_corner, "plate", at=Frame.at(0, -200, 0))
    bench.start(a)
    bench.key("5")
    bench.key("m")
    bench.click(*bench.where("tube", 0.3, 12.4, 25.4))
    bench.click(*bench.where("tube", 199.7, 12.4, 25.4))
    assert "Along the faces" not in measured(bench)  # in one face there is nothing to tell apart
    bench.key("3")
    bench.click(*bench.where("tube", 0.3, 12.7, 25))
    bench.key("4")
    bench.click(*bench.where("tube", 199.7, -12.7, 25))
    said = measured(bench)
    assert "Between faces\n1.000 in (25.40 mm)" in said
    assert "Along the faces\n7.874 in (200.00 mm)" in said
    assert "in different faces, so this is the slanted distance" in said
    assert "about" not in said
    bench.key("7")
    for _ in range(2):
        bench.click(*bench.where("plate", 41.2, -41.2, 20))
    assert bench.text("#distance") == "about 0.000 in (0.00 mm)"
    assert "point on a curved face of plate" in measured(bench)


@pytest.mark.browser
def test_page_gives_the_real_size_of_what_is_selected(bench) -> None:
    """The box round a turned tube is not the turned box round it."""
    bench.start(drilled(turned=30))
    bench.press(".row .label")
    assert "7.874 × 1.000 × 2.000 in" in bench.text("#details")
    a = drilled(turned=30)
    a.add(block(RED), "block", at=Frame.at(0, 0, 60))
    bench.start(a)
    shift = "new MouseEvent('click', { bubbles: true, shiftKey: true })"
    for name in ("tube", "block"):
        bench.run(f"[...document.querySelectorAll('.row .label')].find(e => e.textContent === {name!r})"
                  f".dispatchEvent({shift})")  # fmt: skip
    wide = 20 + 200 * np.cos(np.pi / 6) + 12.7 * np.sin(np.pi / 6)  # the block, then the tube
    assert bench.selected() == ["tube", "block"]
    assert f"Overall size\nabout {wide / 25.4:.2f} × " in bench.text("#details").replace("\n\n", "\n")


@pytest.mark.browser
def test_page_measures_between_parallel_faces(page) -> None:
    page.key("4")  # right
    page.key("m")
    page.click(*page.where("base", 280, -12.7, 0))
    page.key("3")  # left
    page.click(*page.where("base", 20, 12.7, 0))
    assert "Between faces\n1.000 in (25.40 mm)" in page.text("#measured").replace("\n\n", "\n")


@pytest.mark.browser
def test_page_moves_joints_and_shows_findings_and_sections(page) -> None:
    page.key("1")
    page.press("[data-joint=lift] input")
    assert page.run("viewer.model.pose") == {"lift": 50, "lift2": 100, "swing": 0}
    assert page.run("document.querySelector('[data-joint=lift2] input').disabled")
    page.press("#configurations button:nth-child(2)")
    assert page.run("viewer.model.pose") == {"lift": 80, "lift2": 160, "swing": 45}
    page.press("[data-axis=y]")
    assert page.run("viewer.stage.cut.axis") == "y"
    page.press("[data-axis='']")
    page.press(".finding")
    assert page.run("[...viewer.stage.marked.keys()].map(p => p.path)") == ["base"]
    page.key("Escape")
    assert page.run("viewer.stage.marked.size") == 0


@pytest.mark.browser
def test_page_says_when_masses_are_missing(page) -> None:
    unknown = [p for p in page.assembly.parts() if p.part.mass_properties().mass.value is None]
    assert page.run("viewer.model.massOf().missing") == len(unknown)
    if unknown:
        assert "not known" in page.text("#mass")
    else:
        assert "centre of mass" in page.text("#mass")


@pytest.mark.browser
def test_page_reloads_and_keeps_the_view(page) -> None:
    page.key("7")  # iso
    page.click(*page.where("two", 0, 0, 40))
    page.key("h")
    state = (
        "JSON.stringify([viewer.stage.pointOfView(), viewer.model.pose,"
        " [...viewer.stage.hidden].map(p => p.path)])"
    )
    before = page.run(state)
    assert '["two"]' in before
    page.assembly.add(block(CYAN), "new", at=Frame.at(y=200))
    page.write([THIN])
    deadline = time.monotonic() + 5
    while page.run("viewer.model.parts.length") != 6:
        assert time.monotonic() < deadline, "the page did not reload"
        time.sleep(0.02)
    assert page.run(state) == before


@pytest.mark.browser
def test_page_measures_the_robot_and_not_the_exploded_view(page) -> None:
    page.key("5")  # top
    page.key("m")
    page.click(*page.where("base", 53, 0, 25.4))
    page.click(*page.where("two", 0, 0, 40))
    assembled = page.text("#distance")
    page.slide("#explode", 1)
    assert page.text("#distance") == assembled
    assert "distances when assembled" in page.text("#measured")


@pytest.mark.browser
def test_page_shows_a_finding_on_the_assembled_robot(page) -> None:
    page.slide("#explode", 1)
    page.press(".finding")
    assert page.run("viewer.stage.explode") == 0
    assert page.text("#explodevalue") == "off"


def lifted() -> Assembly:
    """A block on a slide, and one on an arm. Neither limit is a whole number of steps of its slider."""
    a = Assembly("lifted")
    base = a.add(block("#888888", 80), "base", at=Frame.identity())
    load = a.add(block(RED), "load")
    a.mount(load["bottom"], base["top"], joint=Joint("lift", "prismatic", 0, 90.1))
    bar = a.add(Plate(thickness=10, size=(200, 20), color=BLUE), "bar")
    a.mount(bar["bottom"], base["top"].shifted(y=150), joint=Joint("swing", "revolute", -10.2, 45.3))
    a.configure("up", lift=80, swing=30)
    return a


@pytest.mark.browser
def test_page_marks_a_finding_only_in_the_pose_that_it_is_about(bench) -> None:
    """A mark on empty space sends somebody to the wrong screw."""
    top = (0.0, 0.0, 120.0)
    bench.start(
        lifted(), [error("no pose", "load", at=top), error("lifted", "load", at=top, pose={"lift": 50.0})]
    )
    bench.run(LISTEN)

    def marks() -> bool:
        bench.run(f"{HEADING}.length = 0")
        bench.run("viewer.draw()")
        return "error" in bench.run(HEADING)

    bench.press("#configurations button:nth-child(2)")
    bench.press(".finding")  # without a pose, so about the robot at home
    assert bench.run("viewer.model.pose") == {"lift": 0, "swing": 0}
    assert marks()
    bench.slide("[data-joint=lift] input", 40)
    assert not marks()
    assert bench.run("viewer.stage.marked.size") == 1  # its part keeps its colour
    bench.slide("[data-joint=lift] input", 0)
    assert marks()
    bench.press(".finding:last-child")
    assert bench.run("viewer.model.pose.lift") == 50
    assert marks()


@pytest.mark.browser
def test_page_survives_a_fit_with_nothing_to_show(bench) -> None:
    bench.start(lifted())
    bench.press(".row .label")
    for key in ("i", "h", "f", "1"):  # isolate, hide, fit, front
        bench.key(key)
    assert bench.run("viewer.stage.visibleParts().length") == 0
    bench.key("a")
    bench.key("f")
    view = bench.run("viewer.stage.pointOfView()")
    assert view["direction"] == pytest.approx({"x": 1, "y": 0, "z": 0}, abs=1e-6)
    assert view["height"] == pytest.approx(180, abs=60)
    assert bench.run("viewer.stage.pick(...onPage('base', 0, 40, 40).map((v, i) => v - middle('#gl')[i] + "
                     "[viewer.stage.width, viewer.stage.height][i] / 2))?.part.path") == "base"  # fmt: skip


@pytest.mark.browser
def test_page_moves_a_joint_to_both_of_its_limits(bench) -> None:
    bench.start(lifted())
    for joint, low, high in (("lift", 0, 90.1), ("swing", -10.2, 45.3)):
        for asked, reached in ((999, high), (-999, low)):
            bench.slide(f"[data-joint={joint}] input", asked)
            assert bench.run(f"viewer.model.pose.{joint}") == pytest.approx(reached)
            assert "beyond" not in bench.text(f"[data-joint={joint}] output")


@pytest.mark.browser
def test_page_wraps_a_long_name_in_a_finding(bench) -> None:
    bench.start(lifted(), [error(f"{'elevator_carriage_' * 6}screw is in the way", "load")])
    box = "document.querySelector('.finding')"
    assert bench.run(f"{box}.scrollWidth <= {box}.clientWidth")


@pytest.mark.browser
def test_page_shows_size_limits_when_asked_and_says_when_there_are_none(bench) -> None:
    label = "document.getElementById('limits').parentElement.textContent.trim()"
    drawn = "viewer.stage.shownOverlays().map(o => o.name)"
    zone = Overlay("removal", (0, 0, 0), (50, 50, 50), kind="keep_out")
    bench.start(lifted(), None, [zone, Overlay("height", (-300, -300, 0), (300, 300, 500))])
    assert bench.run(label) == "Size limits"
    assert bench.run(drawn) == ["removal"]
    bench.run("document.getElementById('limits').click()")
    assert bench.run(drawn) == ["removal", "height"]
    bench.start(lifted(), None, [zone])
    assert bench.run(label) == "Size limits: none in this model"
    assert bench.run("document.getElementById('limits').disabled")


@pytest.mark.browser
def test_page_can_cut_a_part_that_a_joint_has_raised(page) -> None:
    page.press("[data-axis=z]")
    page.slide("[data-joint=lift] input", 0)
    low = page.run("Number(document.getElementById('cutat').max)")
    page.slide("[data-joint=lift] input", 100)
    top = page.run("viewer.stage.bounds(viewer.stage.visibleParts()).max.z")
    assert page.run("Number(document.getElementById('cutat').max)") == pytest.approx(top, abs=1) != low


@pytest.mark.browser
def test_page_hides_the_zone_of_a_hidden_part(page) -> None:
    zone = Overlay("removal", (0, 0, 0), (50, 50, 50), kind="keep_out", part="two")
    page.show([], [zone, Overlay("height", (-300, -300, 0), (300, 300, 500))])
    drawn = "viewer.stage.shownOverlays().map(o => o.name)"
    page.run("document.getElementById('limits').click()")
    assert page.run(drawn) == ["removal", "height"]
    boxes = page.run("viewer.stage.layers.extras.children.length")
    page.run("viewer.stage.selected = new Set([viewer.model.byPath.get('two')])")
    page.key("h")
    assert page.run(drawn) == ["height"]
    assert page.run("viewer.stage.layers.extras.children.length") == boxes / 2


@pytest.mark.browser
def test_page_says_what_was_checked_and_with_which_settings(page) -> None:
    page.show(None)
    assert page.text("#findings") == "Not checked. No checks were run on this version."
    assert page.run("document.getElementById('settings').hidden")  # the file does not say
    page.show([], settings={})
    assert "does not show that the design works" in page.text("#findings")
    assert "does not say which checks ran" in page.text("#findings")
    assert page.text("#settings") == "normal values"
    page.show(Design(page.assembly).validate(only=["geometry.interference"]), settings={"length": "12in"})
    assert "checks ran: geometry.interference. Nothing else was checked." in page.text("#findings")
    assert re.search(r"Only 1 of \d+ checks ran", page.text("#findings"))
    assert page.text("#settings") == "length=12in"
    assert page.run("document.title") == "arm, length=12in"


@pytest.mark.browser
def test_page_says_that_a_newer_version_is_being_built_or_is_broken(page) -> None:
    page.server.status = "building", "arm.py changed. Building arm."
    page.until("#live", "Building…")
    assert page.text("#message") == "arm.py changed. Building arm.\nWhat you see is the version before."
    assert page.text("#findingshead") == "Findings of the version before"
    page.server.status = "failed", "no interface 'botom'"
    page.until("#live", "Build failed")
    assert "no interface 'botom'\nWhat you see is the version before." in page.text("#message")
    page.server.status = "ready", ""
    page.until("#live", "Built ")
    assert page.run("document.getElementById('message').hidden")
    assert page.text("#findingshead") == "Findings"
    page.glb.write_bytes(b"not a model")
    page.until("#message", "The new model could not be shown.")
    page.show([])
    page.until("#live", "Built ")


@pytest.mark.browser
def test_page_opens_in_the_pose_of_the_file_and_waits_for_the_first_model(can_render, tmp_path) -> None:
    server = ViewerServer(tmp_path / "late.glb")
    server.status = "building", "Building arm."
    try:
        with Browser() as b:
            b.open(server.url, ready="window.viewer && document.getElementById('message').innerText")
            assert b.evaluate("document.getElementById('message').innerText") == "Building arm."
            assert b.evaluate("document.querySelector('h1').innerText") == "No model yet"
            assert b.evaluate("document.querySelectorAll('[inert]').length") == 3  # nothing to click yet
            write_glb(arm(), tmp_path / "late.glb", pose="raised")
            server.status = "ready", ""
            deadline = time.monotonic() + 10
            while not b.evaluate("viewer.version"):
                assert time.monotonic() < deadline
                time.sleep(0.02)
            assert b.evaluate("viewer.model.pose") == {"lift": 80, "lift2": 160, "swing": 45}
            assert b.evaluate("document.querySelectorAll('[inert]').length") == 0
            assert not b.page_errors
    finally:
        server.close()


def in_time(b: Browser, done: str) -> None:
    deadline = time.monotonic() + 30  # a browser waits some seconds before it asks a lost server again
    while not b.evaluate(done):
        assert time.monotonic() < deadline, b.evaluate("document.body.innerText")
        time.sleep(0.02)


@pytest.mark.browser
def test_page_that_cannot_start_says_so_and_starts_when_loaded_again(
    can_render, tmp_path, monkeypatch
) -> None:
    lost, send = [True], _Handler._send_static

    def lose_one(self: _Handler, path: str) -> None:
        if path == "/tree.js" and lost:
            lost.pop()
            self._send(HTTPStatus.INTERNAL_SERVER_ERROR, b"", "text/plain")
        else:
            send(self, path)

    monkeypatch.setattr(_Handler, "_send_static", lose_one)
    write_glb(arm(), tmp_path / "arm.glb")
    server = ViewerServer(tmp_path / "arm.glb")
    try:
        with Browser() as b:
            b.send("Page.navigate", url=server.url)
            in_time(b, "document.getElementById('broken')?.hidden === false")
            assert "did not arrive" in b.evaluate("document.getElementById('broken').innerText")
            b.evaluate("document.querySelector('#broken button').click()")
            in_time(b, "Boolean(window.viewer?.model) && document.getElementById('broken').hidden")
    finally:
        server.close()


@pytest.mark.browser
def test_page_says_why_it_cannot_draw(can_render, tmp_path) -> None:
    server = ViewerServer(tmp_path / "arm.glb")
    try:
        with Browser() as b:
            no_graphics = "HTMLCanvasElement.prototype.getContext = () => null"
            b.send("Page.addScriptToEvaluateOnNewDocument", source=no_graphics)
            b.send("Page.navigate", url=server.url)
            in_time(b, "document.getElementById('broken')?.hidden === false")
            assert "WebGL" in b.evaluate("document.getElementById('broken').innerText")
    finally:
        server.close()


@pytest.mark.browser
def test_page_left_open_starts_again_with_the_next_viewer(can_render, tmp_path) -> None:
    write_glb(arm(), tmp_path / "arm.glb")
    first = ViewerServer(tmp_path / "arm.glb")
    with Browser() as b:
        b.open(first.url, ready="window.viewer && viewer.model")
        b.evaluate("viewer.stage.target.set(5000, 0, 0)")
        first.close()
        in_time(b, "document.getElementById('live').innerText === 'Viewer stopped'")
        second = ViewerServer(tmp_path / "markers.glb", first.server_port)
        try:
            second.status = "building", "Building markers."
            in_time(b, "document.getElementById('message').innerText === 'Building markers.'")
            assert b.evaluate("[document.querySelector('h1').innerText, Boolean(viewer.model)]") == [
                "No model yet", False,
            ]  # fmt: skip
            write_glb(markers(), tmp_path / "markers.glb")
            second.status = "ready", ""
            in_time(b, "Boolean(viewer.model)")
            assert b.evaluate("viewer.model.name") == "markers"
            assert abs(b.evaluate("viewer.stage.target.x")) < 200  # looking at this one
        finally:
            second.close()


@pytest.mark.browser
def test_page_names_the_design_and_shows_what_it_says(page) -> None:
    page.show([])
    assert page.run("document.getElementById('design').hidden")
    assert page.run("document.getElementById('notes').hidden")
    page.assembly.notes += ["DO NOT MAKE: wrong on purpose", "Grease the slide"]
    write_glb(page.assembly, page.glb, extras=viewer_extras([], design="defects/arm"))
    page.until("#design", "defects/arm · DO NOT MAKE")
    page.until("#live", "Built ")
    assert page.text("#forbidden") == "DO NOT MAKE: wrong on purpose"
    assert page.text("#notes summary") == "What the design says to its builder: 1 note"
    assert page.run("document.getElementById('said').textContent") == "Grease the slide"
    assert page.run("document.title") == "arm, defects/arm"


@pytest.mark.browser
@pytest.mark.parametrize("theme", ["light", "dark"])
def test_page_text_is_readable_in_both_themes(page, theme) -> None:
    if page.run("document.documentElement.dataset.theme") != theme:
        page.press("#theme")
    page.server.status = "building", "arm.py changed. Building arm."
    page.until("#live", "Building…")
    page.until("#findings", "too thin")
    page.press(".finding")
    worst = page.run("worstContrast()")
    assert worst[0] >= 4.5, worst


def test_a_misspelled_option_is_refused(tmp_path) -> None:
    from frccad.viewer.headless import _checked

    with pytest.raises(TypeError, match="no option sectoin"):
        _checked({"sectoin": "y"})  # type: ignore[typeddict-unknown-key]


# The command ----------------------------------------------------------------------------------------------


def test_the_viewer_gets_the_limits_of_the_season_that_a_design_names() -> None:
    boxes = _boxes(load_design("drive_base", {}))
    assert any(b.name.startswith("R104 starting height") for b in boxes if b.kind == "envelope")
    assert any(b.kind == "keep_out" for b in boxes)
    roller = load_design("demo_roller", {})
    assert not [b for b in _boxes(roller) if b.kind == "envelope"]  # it names no season
    assert not [b for b in _boxes(roller, 2026) if b.kind == "envelope"]  # it does not stand on the floor


@pytest.mark.parametrize(
    ("words", "said"),
    [
        (["--pose", "turn=nan"], "cannot read --pose turn=nan"),
        (["--section", "y=inf"], "cannot read section 'y=inf'"),
        (["--explode", "-1"], "--explode"),
        (["--problems", "-1"], "--problems"),
    ],
)
def test_render_refuses_values_that_make_no_picture(words, said) -> None:
    done = CliRunner().invoke(app, ["render", "demo_roller", "--json", *words])
    assert done.exit_code == 2
    assert said in done.output


def test_render_says_what_it_leaves_out_of_close_ups(tmp_path, monkeypatch) -> None:
    def close_up(source, problem, out, **look):
        assert not {"pose", "section", "explode"} & look.keys()
        raise r.NotShownError("the shaft would not be in the picture")

    monkeypatch.setattr("frccad.viewer.headless.close_up", close_up)
    monkeypatch.setattr("frccad.viewer.headless.contact_sheet", lambda source, out, **look: out)
    words = ["render", "defects/hole_near_edge", "--problems", "1", "--section", "y", "--explode", "0.5"]
    done = CliRunner().invoke(app, [*words, "--json", "--out", str(tmp_path)])
    assert done.exit_code == 0, done.output
    assert json.loads(done.stdout)["warnings"] == [
        "close-ups have a pose and cuts of their own, without --section, --explode",
        "no picture of problem 1 with this --isolate and --hide: the shaft would not be in the picture",
    ]
