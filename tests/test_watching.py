"""The viewer of one design: it follows the files, and always says which version it shows."""

import json
import os
import re
import signal
import struct
import subprocess
import sys
import time
from collections.abc import Callable
from pathlib import Path

import pytest

from frccad.cli.watching import _so_far, watch
from frccad.viewer.server import ViewerServer

RAIL = '''
from frccad.core.assembly import Assembly
from frccad.core.frames import Frame
from frccad.parts.stock import RectTube


def design(length: float = 300.0):
    """One tube."""
    a = Assembly("rail")
    a.add(RectTube(length=length), "rail", at=Frame.identity())
    return a
'''


@pytest.fixture
def project(tmp_path: Path, monkeypatch) -> Path:
    (tmp_path / "designs").mkdir()
    (tmp_path / "designs" / "rail.py").write_text(RAIL)
    (tmp_path / "team").symlink_to(Path(__file__).resolve().parents[1] / "team")
    monkeypatch.chdir(tmp_path)
    return tmp_path


class Viewer:
    """``frc-cad viewer`` without its page."""

    def __init__(self, folder: Path, *settings: str, check: bool = False) -> None:
        folder.mkdir()
        self.server = ViewerServer(folder / "model.glb")
        self.thread = watch(self.server, "rail", settings, check=check)

    def wait(self, seen: Callable[[], bool], what: str) -> None:
        end = time.monotonic() + 60
        while not seen():
            assert time.monotonic() < end, f"never {what}: {self.server.status}"
            time.sleep(0.02)

    def until(self, phase: str) -> str:
        self.wait(lambda: self.server.status[0] == phase, phase)
        return self.server.status[1]

    def model(self) -> dict:
        assert self.server.model
        data = self.server.model.read_bytes()
        start = 20 + struct.unpack_from("<I", data, 12)[0]
        return json.loads(data[20:start])["scenes"][0]["extras"]["frccad"]

    def close(self) -> None:
        self.server.close()
        self.thread.join(20)
        assert not self.thread.is_alive()


def test_the_viewer_says_what_it_is_doing_and_never_passes_an_old_model_off_as_new(project, capsys) -> None:
    viewer, file = Viewer(project / "one"), project / "designs" / "rail.py"
    try:
        assert viewer.until("building") == "Building rail."
        assert viewer.server.version() == ""  # nothing is shown before this run has built it
        viewer.until("ready")
        first = viewer.server.state()
        assert viewer.model()["name"] == "rail"
        assert first["built"] == pytest.approx(time.time(), abs=60)

        file.write_text(RAIL.replace("Assembly(", "Asembly("))
        assert viewer.until("building") == "rail.py changed. Building rail."
        said = viewer.until("failed")
        assert re.search(r"does not build: NameError: name 'Asembly' .*\n  at .*rail\.py:9$", said, re.S)
        assert viewer.server.version() == first["version"]

        file.write_text(RAIL.replace('Assembly("rail")', 'Assembly("long rail")'))
        viewer.until("ready")
        assert viewer.model()["name"] == "long rail"  # the name of the assembly may change
        assert viewer.server.version() != first["version"]
    finally:
        viewer.close()
    assert "long rail: 1 part. No checks were run" in capsys.readouterr().out


ENDLESS = "\nwhile True:\n    pass\n"


@pytest.mark.parametrize("helper", [False, True])
def test_a_design_that_never_ends_is_given_up_when_it_is_corrected(project, monkeypatch, helper) -> None:
    """The endless loop is in the design, or in a file that the design uses."""
    monkeypatch.setattr("frccad.cli.watching._so_far", lambda seconds: f" {seconds:.0f} s.")
    file = project / "designs" / "rail.py"
    if helper:
        file.write_text("from designs import sizes\n" + RAIL)
        file = project / "designs" / "sizes.py"
    good = "WIDTH = 1\n" if helper else RAIL
    file.write_text(good)
    viewer = Viewer(project / "one")
    try:
        viewer.until("ready")
        file.write_text(good + ENDLESS)
        viewer.wait(lambda: viewer.server.status[1].endswith("Building rail. 1 s."), "said how long it takes")
        (project / "designs" / "other.py").write_text("SIZE = 2\n")  # somebody else is at work
        viewer.wait(
            lambda: viewer.server.status[1].endswith(" 3 s."), "went on after a change that is not its own"
        )
        saved = time.monotonic()
        file.write_text(good)
        viewer.until("ready")
        assert time.monotonic() - saved < 30
        assert viewer.model()["name"] == "rail"
    finally:
        viewer.close()


def test_the_page_hears_how_long_a_build_takes_and_what_to_do_about_it() -> None:
    assert _so_far(19) == ""
    assert _so_far(45) == " It has taken 40 s so far."
    assert "If the design never ends, correct it and save it" in _so_far(65)


def test_two_viewers_of_one_design_keep_their_own_settings(project) -> None:
    short, long = Viewer(project / "a", "length=12in"), Viewer(project / "b", "length=30in", check=True)
    try:
        assert short.server.status[1] == "Building rail with length=12in."
        for viewer in (short, long):
            viewer.until("ready")
        assert short.model()["settings"] == {"length": "12in"}
        assert "findings" not in short.model()
        assert long.model()["settings"] == {"length": "30in"}
        assert long.model()["checks"]["not_run"] == []
        assert not (project / "out").exists()  # nothing that another command writes or reads
    finally:
        short.close()
        long.close()


def test_a_viewer_that_is_closed_stops_its_build(project) -> None:
    viewer = Viewer(project / "one")
    viewer.until("building")
    viewer.close()
    assert not (project / "one" / "model.glb").exists()


@pytest.mark.skipif(sys.platform == "win32", reason="Windows ends a program without asking it")
def test_a_viewer_that_another_program_stops_leaves_nothing_behind(project) -> None:
    (project / "temporary").mkdir()
    command = [sys.executable, "-m", "frccad.cli.main", "viewer", "rail", "--no-browser", "--port", "0"]
    own = {**os.environ, "TMPDIR": str(project / "temporary")}
    with subprocess.Popen(command, stdout=subprocess.PIPE, text=True, env=own) as viewer:
        assert viewer.stdout
        while "Viewer: http://127.0.0.1:" not in (line := viewer.stdout.readline()):
            assert line, "it stopped by itself"
        assert list((project / "temporary").glob("frccad-viewer-*"))
        viewer.terminate()
        assert viewer.wait(30) == 0
    assert not list((project / "temporary").glob("frccad-viewer-*"))


@pytest.mark.skipif(sys.platform == "win32", reason="Windows ends a program without asking it")
def test_a_command_that_another_program_stops_ends_tidily(project) -> None:
    """The viewer stops a build that is out of date, and its helpers must not go on by themselves."""
    (project / "designs" / "slow.py").write_text("""
import time
from pathlib import Path


def design():
    try:
        Path("started").touch()
        time.sleep(60)
    finally:
        Path("tidy").touch()
""")
    with subprocess.Popen([sys.executable, "-m", "frccad.cli.main", "build", "slow", "--json"]) as build:
        end = time.monotonic() + 30
        while not (project / "started").exists():
            assert time.monotonic() < end
            time.sleep(0.05)
        build.terminate()
        assert build.wait(20) == 128 + signal.SIGTERM
    assert (project / "tidy").exists()


def test_a_build_that_breaks_down_is_a_failure_and_not_an_endless_wait(project, monkeypatch) -> None:
    monkeypatch.setattr("frccad.cli.watching.sys.executable", "/no/such/python")
    viewer = Viewer(project / "one")
    try:
        said = viewer.until("failed")
        assert "/no/such/python" in said or "WinError 2" in said  # Windows does not say which file is missing
    finally:
        viewer.close()
