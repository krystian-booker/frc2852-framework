"""Maker CAD files: fetching, refusing, checking and placing them. No test uses the internet.

Files are served by a small web server on this computer, or made here with build123d.
"""

import hashlib
import json
import threading
import warnings
import zipfile
from http.server import BaseHTTPRequestHandler, HTTPServer
from pathlib import Path

import pytest
from build123d import Box, Compound, Cylinder, Pos, export_brep, export_step, import_brep

from frccad.catalog import assets, download
from frccad.catalog.assets import AssetError, AssetState, check_assets, local_cad, measure
from frccad.catalog.download import CadSource, cad_sources, direct_link, require_allowed, use_file
from frccad.catalog.registry import catalog, component
from frccad.core import geometry
from frccad.core.part import LOD
from frccad.parts.electrical import PDH
from frccad.parts.sensors import ThroughBoreEncoder

HUB = "rev.pdh"


@pytest.fixture(scope="module")
def step(tmp_path_factory) -> Path:
    """A 40 x 20 x 10 mm box with its corner at the origin."""
    path = tmp_path_factory.mktemp("made") / "box.step"
    export_step(Pos(20, 10, 5) * Box(40, 20, 10), str(path))
    return path


@pytest.fixture(autouse=True)
def folder(tmp_path, monkeypatch) -> Path:
    monkeypatch.setenv("FRCCAD_VENDOR_CAD", str(tmp_path / "vendor_cad"))
    assets._index.cache_clear()
    return tmp_path / "vendor_cad"


@pytest.fixture
def listed(monkeypatch):
    """Replace what the catalog says about one component's CAD links, and how its file lies on the part."""
    monkeypatch.delitem(assets._PLACEMENTS, HUB)

    def set_source(url="https://example.test/box.step", data: bytes | None = None, name="box"):
        checks = {} if data is None else {"bytes": len(data), "sha256": _sha(data)}
        monkeypatch.setattr(
            download, "cad_sources", lambda id: [CadSource(id, name, url, **checks)] if id == HUB else []
        )

    return set_source


def _sha(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


@pytest.fixture
def server(monkeypatch):
    """A web server on this computer. ``pages`` maps a path to bytes, or to an address to send people to."""
    pages: dict[str, bytes | str] = {}

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            page = pages.get(self.path)
            if isinstance(page, bytes):
                self.send_response(200)
                self.end_headers()
                self.wfile.write(page)
            elif page:
                self.send_response(302)
                self.send_header("Location", page)
                self.end_headers()
            else:
                self.send_error(404)

        def log_message(self, format, *args):
            pass

    web = HTTPServer(("127.0.0.1", 0), Handler)
    threading.Thread(target=lambda: web.serve_forever(0.02), daemon=True).start()
    monkeypatch.setattr(download, "allowed_hosts", lambda: frozenset({"127.0.0.1"}))
    yield f"http://127.0.0.1:{web.server_port}", pages
    web.shutdown()
    web.server_close()


# Links ---------------------------------------------------------------------------------------------------


@pytest.mark.parametrize(
    "url",
    [
        "file:///etc/passwd",
        "ftp://www.revrobotics.com/a.step",
        "https://not-in-the-catalog.example/a.step",
        "https://www.revrobotics.com@evil.example/a.step",
        "https://user:pw@www.revrobotics.com/a.step",
    ],
)
def test_only_plain_links_to_hosts_in_the_catalog_are_used(url):
    with pytest.raises(AssetError, match="refused"):
        require_allowed(url)


def test_every_step_link_in_the_catalog_is_allowed_and_has_a_direct_form():
    links = [s for id in catalog() for s in cad_sources(id)]
    assert len(links) > 20
    for source in links:
        require_allowed(source.url)
        require_allowed(direct_link(source.url))


@pytest.mark.parametrize("path", ["file/d/1AbCdEfGhIjKlMn/view?usp=sharing", "open?id=1AbCdEfGhIjKlMn"])
def test_google_drive_share_links_become_download_links(path):
    link = direct_link(f"https://drive.google.com/{path}")
    assert link.startswith("https://drive.usercontent.google.com/download?id=1AbCdEfGhIjKlMn&")


def test_a_google_drive_folder_is_refused():
    with pytest.raises(AssetError, match="not to a folder"):
        direct_link("https://drive.google.com/drive/folders/")


# Fetching ------------------------------------------------------------------------------------------------


def test_download_checks_and_records_the_file(server, listed, step, folder):
    base, pages = server
    data = step.read_bytes()
    pages["/start"], pages["/box.step"] = f"{base}/box.step", data
    listed(f"{base}/start", data)
    got = download.download(HUB)
    assert got.path.read_bytes() == data
    assert got.path.is_relative_to(folder)
    entry = json.loads((folder / "index.json").read_text())[HUB]
    assert entry["sha256"] == _sha(data)
    assert entry["matches_catalog"] is True
    assert "commit" in entry["licence"].lower()
    assert check_assets([HUB])[0].state is AssetState.OK
    pages.clear()  # a second call must not need the server
    assert download.download(HUB).path == got.path
    assert not list(folder.glob(".incoming-*"))


def test_a_redirect_to_another_host_is_refused(server, listed):
    base, pages = server
    pages["/start"] = "http://localhost:1/box.step"
    listed(f"{base}/start")
    with pytest.raises(AssetError, match="refused localhost"):
        download.download(HUB)


def test_a_dead_link_says_how_to_go_on(server, listed):
    listed(f"{server[0]}/gone.step")
    with pytest.raises(AssetError, match="use_file"):
        download.download(HUB)


def test_a_file_far_larger_than_recorded_is_stopped(server, listed, step, folder):
    base, pages = server
    pages["/box.step"] = step.read_bytes() + b" " * 3_000_000
    listed(f"{base}/box.step", step.read_bytes())
    with pytest.raises(AssetError, match="stopped at"):
        download.download(HUB)
    assert local_cad(HUB) is None


def test_no_link_is_a_plain_message(listed):
    listed()
    with pytest.raises(AssetError, match="no STEP link"):
        download.download("rev.spark-max")


# Files given by hand ---------------------------------------------------------------------------------------


def test_a_changed_file_is_refused_until_accepted(listed, step):
    listed(data=step.read_bytes() + b"\n")
    with pytest.raises(AssetError, match="new revision"):
        use_file(HUB, step)
    assert local_cad(HUB) is None
    use_file(HUB, step, accept_changed=True)
    assert check_assets([HUB])[0].state is AssetState.CHANGED


@pytest.mark.parametrize(
    ("data", "message"),
    [
        (b"<!DOCTYPE html><title>Sign in</title>", "web page"),
        (b"solid not a step file", "not a STEP file"),
        (b"ISO-10303-21;\nHEADER;", "cut short"),
    ],
)
def test_files_that_are_not_whole_step_files_are_refused(listed, tmp_path, data, message):
    listed()
    path = tmp_path / "x.step"
    path.write_bytes(data)
    with pytest.raises(AssetError, match=message):
        use_file(HUB, path)


def _zip(path: Path, **files: bytes) -> Path:
    with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as z:
        for name, data in files.items():
            z.writestr(name, data)
    return path


def test_one_step_file_is_taken_from_a_zip(listed, step, tmp_path):
    listed()
    data = step.read_bytes()
    both = _zip(tmp_path / "two.zip", **{"a/One.step": data, "a/Two.STEP": data, "read me.txt": b"hi"})
    with pytest.raises(AssetError, match=r"2 STEP files .*One.step"):
        use_file(HUB, both)
    assert use_file(HUB, both, inside="Two.STEP").path.read_bytes() == data
    assert check_assets([HUB])[0].state is AssetState.UNVERIFIED


@pytest.mark.parametrize("name", ["../../evil.step", "/tmp/evil.step", "..\\evil.step"])
def test_a_zip_that_reaches_outside_its_folder_is_refused(listed, step, tmp_path, name):
    listed()
    with pytest.raises(AssetError, match="outside"):
        use_file(HUB, _zip(tmp_path / "bad.zip", **{name: step.read_bytes()}))


def test_a_zip_that_unpacks_to_far_too_much_is_refused(listed, tmp_path, monkeypatch):
    listed()
    monkeypatch.setattr(download, "MAX_BYTES", 1_000_000)
    bomb = _zip(tmp_path / "bomb.zip", **{"a.step": b"ISO-10303-21;" + b" " * 5_000_000})
    assert bomb.stat().st_size < 100_000
    with pytest.raises(AssetError, match="MB"):
        use_file(HUB, bomb)
    assert local_cad(HUB) is None


def test_a_bad_name_in_the_catalog_stays_inside_the_folder(listed, step, folder):
    listed(name="../../../tmp/evil")
    assert use_file(HUB, step).path.resolve().is_relative_to(folder.resolve())


# After the download ----------------------------------------------------------------------------------------


def test_damaged_and_lost_files_are_noticed(listed, step):
    listed(data=step.read_bytes())
    path = use_file(HUB, step).path
    path.write_bytes(path.read_bytes().replace(b"10.", b"11."))
    assert check_assets([HUB])[0].state is AssetState.DAMAGED
    path.unlink()
    found = check_assets([HUB])[0]
    assert found.state is AssetState.LOST
    assert "download(" in found.message
    assert local_cad(HUB) is None


def test_an_index_that_points_outside_the_folder_is_refused(folder):
    folder.mkdir()
    (folder / "index.json").write_text(json.dumps({HUB: {"file": "../../secret.step", "sha256": "0"}}))
    with pytest.raises(AssetError, match="outside"):
        local_cad(HUB)


def test_the_shape_is_converted_once_and_a_broken_copy_is_made_again(
    listed, step, folder, monkeypatch, saved_long_ago
):
    listed()
    cad = use_file(HUB, step)
    assert cad.body().volume == pytest.approx(40 * 20 * 10)
    [fast] = (folder / "brep").iterdir()
    monkeypatch.setattr("build123d.import_step", lambda path: pytest.fail("the STEP file was read again"))
    assert cad.body().volume == pytest.approx(8000)
    monkeypatch.undo()
    monkeypatch.setenv("FRCCAD_VENDOR_CAD", str(folder))
    good = fast.read_bytes()
    for damaged in (b"broken", b"", good[: len(good) // 2], good.replace(b"40", b"41", 1)):
        assert damaged != good
        fast.write_bytes(damaged)
        assert cad.body().volume == pytest.approx(8000)
        assert fast.read_bytes() == good


def test_a_copy_from_other_code_is_not_used(listed, step, folder, monkeypatch, saved_long_ago):
    listed()
    cad = use_file(HUB, step)
    cad.body()
    [fast] = (folder / "brep").iterdir()
    monkeypatch.setattr(assets.sources, "libraries", lambda: ("build123d-99.dist-info",))
    cad.body()
    [other] = (folder / "brep").iterdir()  # and the old copy is gone
    assert other.name != fast.name


def test_a_file_that_was_changed_is_not_kept_under_the_name_of_the_download(listed, step, folder):
    listed()
    cad = use_file(HUB, step)
    cad.path.write_bytes(step.read_bytes().replace(b"40.", b"41."))
    with pytest.raises(AssetError, match="altered after the download"):
        cad.body()
    assert not (folder / "brep").exists()


def test_a_fingerprint_changes_with_the_file_and_with_how_it_lies(listed, step, monkeypatch):
    listed()
    monkeypatch.setattr(assets, "_PLACEMENTS", {})
    plain = use_file(HUB, step)
    assets.place_cad(HUB, origin=(100, 0, 0), z="+X", x="+Y")
    placed = local_cad(HUB)
    assert placed is not None
    assert plain.sha256 == placed.sha256
    assert plain.fingerprint != placed.fingerprint
    assert placed.fingerprint == local_cad(HUB).fingerprint


def test_the_kept_shape_follows_how_the_file_lies(listed, step, monkeypatch, saved_long_ago):
    listed()
    monkeypatch.setattr(assets, "_PLACEMENTS", {})
    use_file(HUB, step)

    def low() -> float:
        geometry.forget()
        return PDH().shape(LOD.DETAILED).bounding_box().min.X

    first = low()
    assets.place_cad(HUB, origin=(100, 0, 0))
    assert low() != pytest.approx(first)


def test_placement_turns_the_file_onto_the_part(listed, step, monkeypatch):
    """The file's X runs along our Y and its Z along our X; its origin lands at (100, 0, 0)."""
    listed()
    monkeypatch.setattr(assets, "_PLACEMENTS", {})
    assets.place_cad(HUB, origin=(100, 0, 0), z="+X", x="+Y")
    box = use_file(HUB, step).body().bounding_box()
    # z cross x: the file's Y is our Z. So 40 along Y, 20 along Z and 10 along X.
    assert [*box.min, *box.max] == pytest.approx([100, 0, 0, 110, 40, 20], abs=1e-3)


def test_pieces_inside_moved_groups_keep_their_place(listed, tmp_path):
    listed()
    ball, block = Cylinder(1, 2), Pos(5, 0, 0) * Box(2, 2, 2)
    ball.label, block.label = "pin", "block"
    group = Compound(label="group", children=[ball, block]).moved(Pos(0, 30, 0))
    whole = Compound(label="whole", children=[group])
    path = tmp_path / "nested.step"
    export_step(whole, str(path))
    where = {name: piece.center() for name, piece in use_file(HUB, path).labelled_bodies()}
    assert tuple(where["block"]) == pytest.approx((5, 30, 0), abs=1e-3)
    assert tuple(where["pin"]) == pytest.approx((0, 30, 0), abs=1e-3)


@pytest.mark.parametrize(("extra", "agrees"), [(0.0, True), (5.0, False)])
def test_measure_compares_with_the_catalog_whatever_way_the_part_lies(listed, tmp_path, extra, agrees):
    listed()
    length, width, height = (component(HUB).get(n) for n in ("length", "width", "height"))
    path = tmp_path / "hub.step"
    export_step(Box(height, length + extra, width), str(path))
    use_file(HUB, path)
    found = measure(HUB)
    assert found.agrees is agrees
    assert sorted(found.size) == pytest.approx(sorted((length + extra, width, height)), abs=0.01)


def test_measure_before_downloading_says_what_to_run():
    with pytest.raises(AssetError, match="run download"):
        measure(HUB)


def test_every_part_with_a_mapping_is_told_how_its_file_lies():
    """REV draws these parts on edge. Each mapping must stand the part's base on z = 0 with its lid up.

    The numbers are bounding boxes measured on REV's and Grapple's STEP files, so a lost or changed mapping
    is found without the files.
    """
    assert ThroughBoreEncoder  # importing the module registers the mappings
    boxes = {
        # file's (low, high) corner -> height of the part above z = 0
        "rev.radio-power-module": ((-42.86, 0, -15.88), (42.86, 22.25, 15.88), 22.25),
        "rev.color-sensor-v3": ((-20.75, 0, -7.5), (20.75, 16.8, 7.5), 16.8),
        "rev.touch-sensor": ((-23, -5.8, -7.5), (23, 10.1, 7.5), 15.9),
        "rev.magnetic-limit-switch": ((-20.75, 0, 12.5), (20.75, 17, 27.5), 17.0),
        "grapple.lasercan": ((120, -125, -1.8), (145, -100, 3.4), 5.2),
    }
    for id, (low, high, height) in boxes.items():
        frame = assets._PLACEMENTS[id]
        corners = [frame.point((x, y, z)) for x in (low[0], high[0]) for y in (low[1], high[1])
                   for z in (low[2], high[2])]  # fmt: skip
        for axis in (0, 1):  # centred
            values = [c[axis] for c in corners]
            assert max(values) == pytest.approx(-min(values), abs=0.02), id
        assert min(c[2] for c in corners) == pytest.approx(0, abs=0.02), id
        assert max(c[2] for c in corners) == pytest.approx(height, abs=0.02), id


def test_the_hub_s_file_is_turned_so_that_its_battery_terminals_meet_our_port():
    """In REV's STEP file the hub runs from z = -112.7 to 114.4 mm. The terminals make the longer end."""
    frame = assets._PLACEMENTS[HUB]
    x, y, z = frame.point((0, 0, 114.4))
    port = PDH().interfaces()["battery_input"].frame
    assert x == pytest.approx(port.origin[0], abs=0.1)
    assert (y, z) == pytest.approx((0, 0))
    assert frame.point((0, 39.7, 0)) == pytest.approx((0, 0, 39.7))  # the lid is up


def test_a_file_that_lies_differently_from_our_part_gives_a_warning(listed, tmp_path):
    """The simplified hub lies on z = 0. The same box standing on its end is not where the part is."""
    listed()
    hub = PDH()
    length, width, height = (component(HUB).get(n) for n in ("length", "width", "height"))
    path = tmp_path / "hub.step"
    export_step(Pos(0, 0, height / 2) * Box(length, width, height), str(path))
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")  # the plain case has no terminals, so its size differs a little
        use_file(HUB, path)
        assert hub.shape(LOD.DETAILED).volume == pytest.approx(length * width * height)
    export_step(Pos(0, 0, length / 2) * Box(height, width, length), str(path))
    use_file(HUB, path)
    with pytest.warns(UserWarning, match="place_cad"):
        PDH().shape(LOD.DETAILED)


def test_a_mended_piece_keeps_its_size_and_survives_saving(tmp_path):
    """One connector in REV's hub file turned faulty each time it was saved, so the hub could not be used."""
    piece = Cylinder(2, 5) - Cylinder(1, 5)
    mended = assets._mended(piece.solids()[0])
    assert mended.volume == pytest.approx(piece.volume, rel=1e-6)
    for _ in range(2):
        export_brep(mended, str(tmp_path / "piece.brep"))
        mended = import_brep(tmp_path / "piece.brep")
        assert mended.is_valid
