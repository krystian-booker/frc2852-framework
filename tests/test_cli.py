"""The frc-cad command: what it prints, what it writes, and its exit codes."""

import json
import os
import subprocess
import sys
from pathlib import Path

import pytest
from typer.testing import CliRunner

from frccad.cli.main import app
from frccad.design import DesignError, arguments, available, load_design, output_folder

SHELF = '''
"""A shelf."""
from frccad.core.assembly import Assembly
from frccad.core.frames import Frame
from frccad.design import Design
from frccad.parts.stock import RectTube


def design(width: float = 300.0, gap: float = 50.0, holes: int = 2, label: str = "a", tall: bool = False):
    """Two tubes, one above the other."""
    print("a design may print")
    a = Assembly("shelf")
    tube = RectTube(length=width)
    for i in range(holes):
        tube.drill("top", 40.0 + 30 * i, 0, 5.0, reason="open: for the test")
    a.add(tube, "low", at=Frame.at(0, 0, 50))
    a.add(tube, "high", at=Frame.at(0, 0, 100.8 + gap))
    return Design(a)


def overlapping():
    return design(gap=-20.0)


def broken():
    return 1 / 0


def nothing():
    return Assembly("empty")


def number():
    return 5
'''


@pytest.fixture
def project(tmp_path: Path, monkeypatch) -> Path:
    root = Path(__file__).resolve().parents[1]
    (tmp_path / "designs").mkdir()
    (tmp_path / "designs" / "test-shelf.py").write_text(SHELF)
    (tmp_path / "team").symlink_to(root / "team")
    monkeypatch.chdir(tmp_path)
    return tmp_path


def run(*words: str):
    return CliRunner().invoke(app, list(words))


def answer(*words: str) -> dict:
    done = run(*words, "--json")
    return json.loads(done.stdout)


def test_designs_are_listed_with_their_parameters(project) -> None:
    found = answer("designs")["designs"]
    assert [d["name"] for d in found] == ["test-shelf"]
    assert "width: float = 300.0" in found[0]["parameters"]
    assert found[0]["about"] == "Two tubes, one above the other."


def test_a_design_that_does_not_load_is_listed_as_broken(project) -> None:
    (project / "designs" / "bad.py").write_text("import nothing_like_this\n\ndef design():\n    pass\n")
    found = {d["name"]: d["about"] for d in answer("designs")["designs"]}
    assert "DOES NOT LOAD" in found["bad"]
    assert "DOES NOT LOAD" not in found["test-shelf"]


def test_build_writes_a_model_in_the_folder_of_the_design(project) -> None:
    data = answer("build", "test-shelf")
    assert data["parts"] == 2
    assert data["different_parts"] == 1
    assert data["exit_code"] == 0
    assert [Path(f).parent for f in data["files"]] == [project / "out" / "test-shelf"]
    assert Path(data["files"][0]).read_bytes()[:4] == b"glTF"


def test_two_functions_of_one_file_write_to_different_folders(project) -> None:
    assert output_folder("test-shelf") != output_folder("designs/test-shelf.py:overlapping")
    assert output_folder("test-shelf") == output_folder("designs/test-shelf.py:design")


def test_validate_exit_codes_tell_an_overlap_from_an_unchecked_thing(project) -> None:
    only = ("--only", "geometry.interference")
    assert run("validate", "test-shelf", *only).exit_code == 0
    done = run("validate", "designs/test-shelf.py:overlapping", *only)
    assert done.exit_code == 1
    assert "low" in done.stdout
    saved = json.loads((project / "out" / "test-shelf-overlapping" / "validation.json").read_text())
    assert saved["counts"]["error"] == 1


def test_an_unknown_check_is_a_bad_request_and_not_a_pass(project) -> None:
    done = run("validate", "test-shelf", "--only", "no.such-check")
    assert done.exit_code == 2


@pytest.mark.parametrize(
    ("words", "says"),
    [
        (["build", "nosuch"], "Designs here: test-shelf"),
        (["build", "test-shelf", "--set", "widht=3"], "this design has: width, gap"),
        (["build", "test-shelf", "--set", "width"], "write --set width=value"),
        (["build", "test-shelf", "--set", "width=wide"], "width is a number"),
        (["build", "test-shelf:missing"], "has no function 'missing'"),
        (["build", "test-shelf:number"], "return an Assembly or a Design"),
        (["build", "test-shelf:nothing"], "nothing in it"),
        (["build", "test-shelf:broken"], "ZeroDivisionError"),
        (["inspect", "test-shelf", "middle"], "no part at 'middle'"),
        (["export", "test-shelf", "--to", "dwg"], "no format dwg"),
        (["components", "show", "rev.neo-vortx"], "did you mean rev.neo-vortex"),
        (["components", "download"], "name the components"),
    ],
)
def test_wrong_requests_say_what_to_change(project, words, says) -> None:
    done = run(*words)
    assert done.exit_code == 2
    assert says in done.stderr
    data = answer(*words)
    assert says in data["error"]["message"]


def test_an_error_in_a_design_names_its_file_and_line(project) -> None:
    where = answer("build", "test-shelf:broken")["error"]["where"]
    line = SHELF.splitlines().index("    return 1 / 0") + 1
    assert where.endswith(f"test-shelf.py:{line}")


def test_another_projects_designs_do_not_hide_these(project, tmp_path_factory, monkeypatch) -> None:
    other = tmp_path_factory.mktemp("other")
    (other / "designs").mkdir()
    (other / "designs" / "__init__.py").write_text("")
    (project / "designs" / "bench.py").write_text(SHELF)
    monkeypatch.setattr(sys, "path", [str(other), *sys.path])
    for name in [n for n in sys.modules if n.partition(".")[0] == "designs"]:
        monkeypatch.delitem(sys.modules, name)
    assert load_design("designs/bench.py").name == "shelf"


def test_a_syntax_error_names_the_line_in_the_design(project) -> None:
    (project / "designs" / "typo.py").write_text("x = 1\ndef design(:\n    pass\n")
    error = answer("build", "designs/typo.py")["error"]
    assert error["where"].endswith("designs/typo.py:2")
    assert error["message"].startswith("SyntaxError")


def test_the_drive_base_gives_every_made_part_a_package(tmp_path) -> None:
    root = Path(__file__).resolve().parents[1]
    done = run(
        "package", str(root / "designs/drive_base.py"), "--no-pictures", "--out", str(tmp_path), "--json"
    )
    packages = json.loads(done.stdout)["packages"]
    boards = [p for p in packages if "side-bumper-board" in p["folder"]]
    assert len(boards) == 2
    assert all(Path(p["job_card"]).stat().st_size for p in packages)


def test_inspect_finds_a_part_by_enough_of_its_name_and_measures(project) -> None:
    part = answer("inspect", "test-shelf", "hig", "--set", "holes=3")
    assert part["path"] == "high"
    assert [h["x_mm"] for h in part["holes"]] == [40, 70, 100]
    gap = answer("inspect", "test-shelf", "low", "--to", "high", "--set", "gap=12.5")
    assert gap["gap_mm"] == pytest.approx(12.5, abs=0.01)
    assert "low" in run("inspect", "test-shelf").stdout


def test_bom_and_export_write_what_they_say(project) -> None:
    lists = answer("bom", "test-shelf")
    assert all(Path(f).stat().st_size for f in lists["files"])
    empty = next(Path(f) for f in lists["files"] if f.endswith("print-list.csv"))
    assert empty.read_text() == "nothing in this list\n"
    assert {Path(f).name for f in lists["files"]} >= {"bom.csv", "cut-list.csv", "procurement.txt"}
    files = answer("export", "test-shelf", "--to", "step,parts")["files"]
    assert len(files) == 2
    assert all(Path(f).read_text().startswith("ISO-10303-21") for f in files)


def test_printing_in_a_design_does_not_spoil_the_json(project) -> None:
    """In a real process, where the kernel can write to the terminal without asking Python."""
    done = subprocess.run(
        [sys.executable, "-m", "frccad.cli.main", "build", "test-shelf", "--json"],
        capture_output=True, text=True, env=os.environ, check=True,
    )  # fmt: skip
    assert json.loads(done.stdout)["parts"] == 2
    assert "a design may print" in done.stderr


def test_components_can_be_searched_shown_and_verified(project) -> None:
    found = answer("components", "search", "neo", "vortex", "--category", "motor")["components"]
    assert "rev.neo-vortex" in [c["id"] for c in found]
    assert answer("components", "show", "rev.neo-vortex")["values"]
    assert run("components", "show", "rev.neo-vortex").exit_code == 0
    assert answer("components", "verify", "rev.neo-vortex")["components"] == 1
    assert "motor" in answer("components", "search")["categories"]


def test_typed_values_follow_the_parameter() -> None:
    def f(
        width: float = 1.0,
        count: int = 1,
        name: str = "x",
        on: bool = False,
        any=None,
        size: float | None = 2.0,
    ):
        pass

    typed = {"width": "16in", "count": "4", "name": "12", "on": "yes", "any": "L2", "size": "none"}
    assert arguments(f, typed) == {
        "width": 406.4,
        "count": 4,
        "name": "12",
        "on": True,
        "any": "L2",
        "size": None,
    }
    assert arguments(f, {"width": '1.5"', "size": "3"}) == pytest.approx({"width": 38.1, "size": 3.0})
    with pytest.raises(DesignError, match="true or false"):
        arguments(f, {"on": "maybe"})


def test_every_design_in_this_repository_builds() -> None:
    root = Path(__file__).resolve().parents[1]
    names = available(root)
    assert "drive_base" in names
    for path in names.values():
        assert load_design(str(path)).assembly.parts()
