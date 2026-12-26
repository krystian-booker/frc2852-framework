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
from http import HTTPStatus
from pathlib import Path

import numpy as np
import pytest
from PIL import Image

from frccad.checks.findings import error, unresolved
from frccad.checks.interference import find_overlaps
from frccad.core.assembly import Assembly, Joint
from frccad.core.frames import Frame
from frccad.core.interfaces import Interface, Zone
from frccad.design import Design, load_design
from frccad.export.glb import write_glb
from frccad.parts.stock import HexShaft, Plate, RectTube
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
    table = (folder / "VENDORED.md").read_text()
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
    small = {"size": (900, 400)}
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
def test_isolate_hide_highlight_and_their_mistakes(can_render, tmp_path) -> None:
    a = markers()
    small = {"size": (400, 340)}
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
        self.assembly = arm()
        self.glb = folder / "arm.glb"
        self.write()
        self.server = ViewerServer(self.glb)
        self.browser = Browser()
        self.run = self.browser.evaluate
        self.browser.send(
            "Emulation.setDeviceMetricsOverride", width=1280, height=800, deviceScaleFactor=1, mobile=False
        )
        reduced = {"name": "prefers-reduced-motion", "value": "reduce"}
        self.browser.send("Emulation.setEmulatedMedia", features=[reduced])
        self.browser.open(self.server.url, ready="window.viewer && viewer.model")
        self.run(HELPERS)

    def write(self) -> None:
        place = (0.0, 0.0, 25.4)
        extras = viewer_extras([error("too thin", "base", at=place, fix="use thicker tube")])
        write_glb(self.assembly, self.glb, extras=extras)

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
def page(can_render, tmp_path_factory):
    page = Page(tmp_path_factory.mktemp("page"))
    yield page
    page.browser.close()
    page.server.close()
    assert not page.browser.page_errors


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


@pytest.mark.browser
def test_page_measures_between_parallel_faces(page) -> None:
    page.key("4")  # right
    page.key("m")
    page.click(*page.where("base", 280, -12.7, 0))
    page.key("3")  # left
    page.click(*page.where("base", 20, 12.7, 0))
    assert "Between faces\n1.000 in (25.40 mm)" in page.text("#measured").replace("\n\n", "\n")
    page.key("Escape")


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
    page.write()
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
    page.key("Escape")
    page.slide("#explode", 0)


@pytest.mark.browser
def test_page_shows_a_finding_on_the_assembled_robot(page) -> None:
    page.slide("#explode", 1)
    page.press(".finding")
    assert page.run("viewer.stage.explode") == 0
    assert page.text("#explodevalue") == "off"
    page.key("Escape")


@pytest.mark.browser
def test_page_can_cut_a_part_that_a_joint_has_raised(page) -> None:
    page.press("[data-axis=z]")
    page.slide("[data-joint=lift] input", 0)
    low = page.run("Number(document.getElementById('cutat').max)")
    page.slide("[data-joint=lift] input", 100)
    top = page.run("viewer.stage.bounds(viewer.stage.visibleParts()).max.z")
    assert page.run("Number(document.getElementById('cutat').max)") == pytest.approx(top, abs=1) != low
    page.press("[data-axis='']")


@pytest.mark.browser
def test_page_hides_the_zone_of_a_hidden_part(page) -> None:
    zone = Overlay("removal", (0, 0, 0), (50, 50, 50), kind="keep_out", part="two")
    page.key("a")
    page.show([], [zone, Overlay("height", (-300, -300, 0), (300, 300, 500))])
    drawn = "viewer.stage.shownOverlays().map(o => o.name)"
    assert page.run(drawn) == ["removal", "height"]
    boxes = page.run("viewer.stage.layers.extras.children.length")
    page.run("viewer.stage.selected = new Set([viewer.model.byPath.get('two')])")
    page.key("h")
    assert page.run(drawn) == ["height"]
    assert page.run("viewer.stage.layers.extras.children.length") == boxes / 2
    page.key("a")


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
    page.assembly.notes.clear()
    page.show([])


@pytest.mark.browser
@pytest.mark.parametrize("theme", ["light", "dark"])
def test_page_text_is_readable_in_both_themes(page, theme) -> None:
    if page.run("document.documentElement.dataset.theme") != theme:
        page.press("#theme")
    page.write()
    page.server.status = "building", "arm.py changed. Building arm."
    page.until("#live", "Building…")
    page.until("#findings", "too thin")
    page.press(".finding")
    worst = page.run("worstContrast()")
    page.key("Escape")
    page.server.status = "ready", ""
    assert worst[0] >= 4.5, worst


def test_a_misspelled_option_is_refused(tmp_path) -> None:
    from frccad.viewer.headless import _checked

    with pytest.raises(TypeError, match="no option sectoin"):
        _checked({"sectoin": "y"})  # type: ignore[typeddict-unknown-key]
