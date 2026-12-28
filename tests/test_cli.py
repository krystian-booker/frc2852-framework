"""The frc-cad command: what it prints, what it writes, and its exit codes."""

import importlib
import json
import os
import struct
import subprocess
import sys
from pathlib import Path

import pytest
import typer
from typer.testing import CliRunner

from frccad.checks.findings import Finding
from frccad.cli import benchmarks
from frccad.cli.main import app
from frccad.cli.output import Answer, respond
from frccad.design import DesignError, arguments, available, load_design, output_folder
from frccad.values import MissingDataError

SHELF = '''
"""A shelf."""
from typing import Literal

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


def narrow(width: float = 300.0, kind: Literal["low", "high"] = "low"):
    if width < 100:
        raise ValueError("too narrow")
    return design(width)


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
    assert found[0]["about"] == "A shelf."


def test_designs_that_are_wrong_on_purpose_are_listed_apart(project) -> None:
    (project / "designs" / "defects").mkdir()
    (project / "designs" / "defects" / "loose.py").write_text(SHELF.replace("A shelf.", "A loose shelf."))
    data = answer("designs")
    assert [d["name"] for d in data["designs"]] == ["test-shelf"]
    assert [d["name"] for d in data["wrong_on_purpose"]] == ["defects/loose"]
    good, _, wrong = run("designs").stdout.partition("Do not build or copy these")
    assert "test-shelf" in good
    assert "loose" not in good
    assert "loose" in wrong
    assert "defects" not in run("build", "nosuch").stderr  # nor is one offered to a person who mistyped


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
    saved = json.loads((project / "out" / "test-shelf@overlapping" / "validation.json").read_text())
    assert saved["counts"]["error"] == 1


def test_an_unknown_check_is_a_bad_request_and_not_a_pass(project) -> None:
    done = run("validate", "test-shelf", "--only", "no.such-check")
    assert done.exit_code == 2


@pytest.mark.parametrize(
    ("words", "says"),
    [
        (["build", "nosuch"], "Designs here: test-shelf"),
        (["build"], "say which design. Designs here: test-shelf"),
        (["validate", "testshelf"], "did you mean test-shelf?"),
        (["validate", "designs/test_shelf.py"], "did you mean test-shelf?"),
        (["build", "test-shelf:narrow", "--set", "kind=tall"], "kind is one of low, high, not 'tall'"),
        (["build", "test-shelf:narrow", "--set", "width=16"], "For inches, write width=16in"),
        (["build", "test-shelf", "--out", "designs/test-shelf.py/x"], "Choose another --out"),
        (["test"], "there is no tests folder"),
        (["build", "test-shelf", "--set", "widht=3"], "this design has: width, gap"),
        (["build", "test-shelf", "--set", "width"], "write --set width=value"),
        (["build", "test-shelf", "--set", "width=wide"], "width is a number"),
        (["build", "test-shelf", "--set", "width=16cm"], "400 is mm, and 16in is inches"),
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
    # Nor when the other one was imported already, and for designs that import each other.
    (project / "designs" / "two.py").write_text("from designs.bench import design\n")
    (other / "designs" / "bench.py").write_text("raise RuntimeError('the wrong bench')\n")
    for name in [n for n in sys.modules if n.partition(".")[0] == "designs"]:
        monkeypatch.delitem(sys.modules, name)
    assert importlib.import_module("designs").__file__ == str(other / "designs" / "__init__.py")
    assert load_design("two").name == "shelf"
    assert load_design("designs.two").name == "shelf"


def test_a_design_named_like_a_library_hides_nothing(project, monkeypatch) -> None:
    monkeypatch.setattr(sys, "path", [p for p in sys.path if p != str(project)])
    (project / "random.py").write_text(SHELF)
    assert load_design(str(project / "random.py")).name == "shelf"
    monkeypatch.delitem(sys.modules, "random")
    assert hasattr(importlib.import_module("random"), "randint")


@pytest.mark.parametrize(
    "target", [r"C:\robots\claw.py", r"C:\robots\claw.py:lift", "c:/robots/claw.py:lift"]
)
def test_the_drive_of_a_windows_path_is_part_of_the_file(project, target) -> None:
    file = target.removesuffix(":lift")
    message = answer("build", target)["error"]["message"]
    assert message.startswith(f"there is no file {file}. Designs here")


def test_a_syntax_error_names_the_line_in_the_design(project) -> None:
    (project / "designs" / "typo.py").write_text("x = 1\ndef design(:\n    pass\n")
    error = answer("build", "designs/typo.py")["error"]
    assert error["where"].replace("\\", "/").endswith("designs/typo.py:2")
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


def test_lists_and_packages_name_the_settings_and_package_says_how_far_it_is(project) -> None:
    """The rehearsal waited for five minutes with an empty screen."""
    made = run("package", "test-shelf", "--no-pictures", "--set", "gap=12.5")
    assert "1 of 1: 1 x 2 x 0.125 in tube" in made.stderr
    assert "1 of 1: " not in made.stdout
    quiet = run("package", "test-shelf", "--no-pictures", "--set", "gap=12.5", "--json")
    assert "1 of 1: " not in quiet.stderr
    bought = run("bom", "test-shelf", "--set", "gap=12.5").stdout
    assert "Built with gap=12.5" in bought


def test_package_says_which_part_must_not_be_made_yet(project) -> None:
    (project / "designs" / "far-motor.py").write_text(
        "from frccad.core.assembly import Assembly\n"
        "from frccad.core.frames import Frame\n"
        "from frccad.generators.fastening import fasten\n"
        "from frccad.parts.motors import motor\n"
        "from frccad.parts.stock import Plate\n\n\n"
        "def design(size: float = 900):\n"
        "    robot = Assembly('far motor')\n"
        "    sheet = Plate(thickness=6.35, size=(size, size), material='polycarbonate', part_id='M-1')\n"
        "    plate = robot.add(sheet, 'plate', at=Frame.identity())\n"
        "    drive = robot.add(motor('rev.neo-550', current_limit_a=20), 'motor')\n"
        "    robot.mount(drive['mount'], plate['bottom'])\n"
        "    fasten(robot, drive['mount'], [plate])\n"
        "    return robot\n"
    )
    said = run("package", "far-motor", "--no-pictures")
    assert said.exit_code == 1
    assert "DO NOT MAKE M-1 YET: Do not make A1 to A4 by hand marks alone" in said.stdout
    asked = run("package", "far-motor", "--no-pictures", "--json")
    assert asked.exit_code == 1
    [stop] = json.loads(asked.stdout)["packages"][0]["stop"]
    assert "to where a common clamp reaches" in stop
    fine = run("package", "far-motor", "--no-pictures", "--set", "size=130", "--json")
    assert fine.exit_code == 0
    assert json.loads(fine.stdout)["packages"][0]["stop"] == []


def test_bom_prints_the_current_limits_and_what_the_design_says() -> None:
    said = run("bom", "demo_roller").stdout
    assert "Set these current limits in the robot code:\n  drive_gearbox/motor/motor: 80 A" in said
    assert "note: drive_gearbox: set the current limit in the motor controller to 80 A" in said


def test_printing_in_a_design_does_not_spoil_the_json(project) -> None:
    """In a real process, where the kernel can write to the terminal without asking Python."""
    done = subprocess.run(
        [sys.executable, "-m", "frccad.cli.main", "build", "test-shelf", "--json"],
        capture_output=True, text=True, env=os.environ, check=True,
    )  # fmt: skip
    assert json.loads(done.stdout)["parts"] == 2
    assert "a design may print" in done.stderr


def test_a_new_design_passes_its_checks_and_is_never_overwritten(project) -> None:
    path = Path(answer("new", "climber_hook")["files"][0])
    assert path == project / "designs" / "climber_hook.py"
    report = answer("validate", "climber_hook")
    assert report["exit_code"] == 0
    assert report["counts"]["error"] == report["counts"]["unresolved"] == 0
    before = path.read_text()
    assert "is there already" in run("new", "climber_hook").stderr
    assert path.read_text() == before


@pytest.mark.parametrize(
    ("name", "better"),
    [("my hook", "my_hook"), ("2hook", "climber_hook"), ("class", "climber_hook"), ("a/b", "a_b")],
)
def test_a_new_design_needs_a_name_that_python_can_import(project, name, better) -> None:
    done = run("new", name)
    assert done.exit_code == 2
    assert f"such as {better}" in done.stderr
    assert [p.name for p in (project / "designs").iterdir()] == ["test-shelf.py"]


NOTED = '''
from frccad.core.assembly import Assembly
from frccad.core.frames import Frame
from frccad.parts.stock import RectTube


def design():
    """Two arms that say the same thing, inside a robot that says something else."""
    robot = Assembly("robot")
    robot.notes.append("measure the bumper")
    for side in ("left", "right"):
        arm = Assembly("arm")
        arm.add(RectTube(length=100), "tube", at=Frame.identity())
        arm.notes.append("drill by hand")
        robot.add(arm, side, at=Frame.at(z=50 if side == "left" else 150))
    return robot
'''


@pytest.mark.parametrize("command", ["build", "validate", "inspect", "package"])
def test_what_a_sub_assembly_says_is_printed_once_with_its_place(project, command) -> None:
    (project / "designs" / "noted.py").write_text(NOTED)
    extra = ["--no-pictures"] if command == "package" else []
    text = run(command, "noted", *extra).stdout
    assert text.count("drill by hand") == 1
    assert "left, right: drill by hand" in text
    assert "measure the bumper" in text
    data = answer(command, "noted", *extra)
    notes = data["design_notes" if command == "validate" else "notes"]
    assert {"text": "drill by hand", "said_by": ["left", "right"]} in notes


TURNTABLE = """
from frccad.core.assembly import Assembly, Joint
from frccad.core.frames import Frame
from frccad.parts.stock import Plate


def design():
    robot = Assembly("turntable")
    base = robot.add(Plate(thickness=6, size=(200, 200)), "base", at=Frame.at(z=50))
    top = robot.add(Plate(thickness=6, size=(100, 100)), "top")
    robot.mount(top["bottom"], base["top"].shifted(z=1), joint=Joint("turn", "revolute", -720, 720))
    return robot
"""


def test_simulate_writes_its_files_without_mujoco_and_promises_nothing(project, monkeypatch) -> None:
    (project / "designs" / "turntable.py").write_text(TURNTABLE)
    monkeypatch.setitem(sys.modules, "mujoco", None)  # as if it were not installed
    done = run("simulate", "turntable")
    assert done.exit_code == 0, done.stderr
    assert "compared with a real robot" in done.stdout
    data = answer("simulate", "turntable")
    assert data["compared_with_a_real_robot"] is False
    assert "turn" in data["joints"]
    assert {Path(f).name for f in data["files"]} >= {"turntable.xml"}
    assert "<mujoco" in Path(data["files"][0]).read_text()
    assert any((Path(f) / "config.json").is_file() for f in data["files"][1:])
    asked = run("simulate", "turntable", "--speed", "turn=10", "--seconds", "1")
    assert asked.exit_code == 2
    assert "mujoco" in asked.stderr.lower()


def test_simulate_runs_a_joint_at_the_speed_asked(project) -> None:
    pytest.importorskip("mujoco", reason="needs `uv sync --extra sim`")
    (project / "designs" / "turntable.py").write_text(TURNTABLE)
    run_ = answer("simulate", "turntable", "--speed", "turn=20", "--seconds", "1")["run"]
    assert run_["joints"]["turn"]["end"] == pytest.approx(120, rel=0.03)  # 20 rpm is 120 degrees in a second
    assert "no joint 'trun'; known: turn" in run("simulate", "turntable", "--speed", "trun=20").stderr


def test_components_can_be_searched_shown_and_verified(project) -> None:
    found = answer("components", "search", "neo", "vortex", "--category", "motor")["components"]
    assert "rev.neo-vortex" in [c["id"] for c in found]
    assert answer("components", "show", "rev.neo-vortex")["values"]
    assert run("components", "show", "rev.neo-vortex").exit_code == 0
    assert answer("components", "verify", "rev.neo-vortex")["components"] == 1
    assert "motor" in answer("components", "search")["categories"]


PAIR = """
from frccad.core.assembly import Assembly
from frccad.core.frames import Frame
from frccad.core.part import Mirrored
from frccad.parts.stock import Plate


def design():
    a = Assembly("pair")
    side = Plate(thickness=6.35, size=(100, 60), material="6061-T6", name="side plate", part_id="P-001")
    side.drill("top", 40, 20, 12, reason="open: big")
    side.drill("top", -40, 20, 6, reason="open: small")
    a.add(side, "left", at=Frame.at(0, 50, 0))
    a.add(Mirrored(base=side), "right", at=Frame.at(0, -50, 0))
    return a
"""


def test_inspect_measures_a_plate_from_the_edges_that_the_job_card_uses(project) -> None:
    (project / "designs" / "pair.py").write_text(PAIR)
    left = answer("inspect", "pair", "left")["holes"]
    assert [(h["hole"], h["from_end_mm"], h["end"], h["from_side_mm"], h["side"]) for h in left] == [
        ("A1", 10, "left edge", 50, "lower edge"),
        ("B1", 90, "left edge", 50, "lower edge"),
    ]
    said = run("inspect", "pair", "left").stdout
    assert "From left edge" in said
    assert "3.543 in (90.00 mm)  1.969 in (50.00 mm), lower edge" in said
    assert "start end" not in said


def test_inspect_gives_a_mirrored_part_its_own_number_and_holes(project) -> None:
    (project / "designs" / "pair.py").write_text(PAIR)
    right = answer("inspect", "pair", "right")
    assert right["parameters"]["part_id"] == "P-001-M"
    assert [(h["x_mm"], h["y_mm"], h["from_side_mm"], h["side"]) for h in right["holes"]] == [
        (-40, -20, 10, "lower edge"),
        (40, -20, 10, "lower edge"),
    ]


def test_inspect_says_when_the_holes_of_a_mirrored_part_are_not_known(project, monkeypatch) -> None:
    (project / "designs" / "pair.py").write_text(PAIR)

    def unknown(part):
        raise MissingDataError("the mirror image of Plate", part.description)

    monkeypatch.setattr("frccad.cli.inspecting.made", unknown)
    right = answer("inspect", "pair", "right")
    assert right["holes"] is None
    assert "of the other hand" in right["parameters_note"]
    assert "Holes: NOT KNOWN" in run("inspect", "pair", "right").stdout


def stored(path: str | Path) -> dict:
    """What a GLB file says about its design."""
    data = Path(path).read_bytes()
    return json.loads(data[20 : 20 + struct.unpack_from("<I", data, 12)[0]])["scenes"][0]["extras"]["frccad"]


def model_in(files: list[str]) -> dict:
    return stored(next(f for f in files if f.endswith(".glb")))


def test_a_model_says_which_settings_it_has_and_which_checks_ran(project) -> None:
    built = model_in(answer("build", "test-shelf", "--set", "gap=-20")["files"])
    assert "findings" not in built  # not checked is not the same as nothing found
    assert built["settings"] == {"gap": "-20"}
    assert "findings" not in model_in(answer("export", "test-shelf", "--to", "glb")["files"])
    one = model_in(answer("validate", "test-shelf", "--only", "procurement")["files"])
    assert list(one["checks"]["ran"]) == ["procurement.supply"]
    assert "geometry.interference" in one["checks"]["not_run"]
    assert one["settings"] == {}
    every = answer("validate", "test-shelf", "--set", "gap=-20")
    assert every["settings"] == {"gap": "-20"}
    assert model_in(every["files"])["checks"]["not_run"] == []
    assert run("validate", "test-shelf", "--set", "gap=-20").stdout.startswith("With gap=-20\n")


def test_every_command_takes_home_and_warns_about_a_pose_beyond_the_limits(project) -> None:
    (project / "designs" / "turntable.py").write_text(TURNTABLE)
    for words in (["inspect"], ["export", "--to", "glb,step"], ["simulate"]):
        command, *more = words
        assert "warnings" not in answer(command, "turntable", *more, "--pose", "home")
        far = answer(command, "turntable", *more, "--pose", "turn=980")
        assert far["exit_code"] == 0
        assert far["warnings"] == ["turn is at 980 deg, but its limits are -720 to 720 deg"]
    assert "WARNING: turn is at 980 deg" in run("inspect", "turntable", "--pose", "turn=980").stdout
    assert "known: home" in run("inspect", "turntable", "--pose", "hoem").stderr


def test_export_writes_the_model_in_the_pose_that_was_asked_for(project) -> None:
    (project / "designs" / "turntable.py").write_text(TURNTABLE)
    files = answer("export", "turntable", "--to", "glb", "--pose", "turn=90")["files"]
    assert model_in(files)["pose"] == {"turn": 90}


@pytest.mark.parametrize(
    "words",
    [
        ["validate", "test-shelf", "--most", "abc"],
        ["render", "test-shelf", "--explode", "abc"],
        ["viewer", "test-shelf"],
        ["viewer", "test-shelf", "--port", "99999"],
        ["nosuch"],
        ["rules", "show", "abc"],
        ["rules", "show", "1999"],
    ],
)
def test_a_mistyped_command_is_answered_in_json_too(project, words) -> None:
    done = run(*words, "--json")
    assert done.exit_code == 2
    assert json.loads(done.stdout)["error"]["message"]


def test_a_port_that_does_not_exist_is_a_bad_request(project) -> None:
    done = run("viewer", "test-shelf", "--no-browser", "--port", "99999")
    assert done.exit_code == 2
    assert "less than or equal to 65535" in " ".join(done.stderr.split())


def test_an_answer_that_json_cannot_hold_is_an_error_and_not_a_crash(capsys) -> None:
    with pytest.raises(typer.Exit) as done:
        respond(True, lambda: Answer({"limit": float("inf")}, "x"))
    assert done.value.exit_code == 2
    assert "error" in json.loads(capsys.readouterr().out)


@pytest.fixture
def bench(tmp_path, monkeypatch) -> dict[str, float]:
    """The times that the benchmark will measure, and how busy the computer is."""
    now = {"a": 1.0, "b": 2.0, "load": 0.1}
    monkeypatch.setattr(benchmarks, "measure", lambda: {n: s for n, s in now.items() if n != "load"})
    monkeypatch.setattr(benchmarks, "_load", lambda: now["load"])
    monkeypatch.setenv("FRCCAD_CACHE", str(tmp_path))
    return now


def test_a_benchmark_without_saved_times_says_that_it_compared_nothing(bench) -> None:
    first = run("benchmark")
    assert first.exit_code == 3
    assert "NOT COMPARED: no times are saved on this computer. Run it once with --save" in first.stdout
    assert run("benchmark", "--save").exit_code == 0
    assert run("benchmark").exit_code == 0
    bench["b"], bench["c"] = 9.0, 1.0
    slower = run("benchmark")
    assert slower.exit_code == 1
    assert "SLOWER: b" in slower.stdout
    assert "NOT COMPARED: no time is saved for c" in slower.stdout


def test_a_benchmark_sees_that_short_work_takes_twice_as_long(bench) -> None:
    bench["a"] = 0.025
    run("benchmark", "--save")
    bench["a"] = 0.05
    assert "SLOWER: a took 0.05 s, was 0.03 s" in run("benchmark").stdout


def test_a_slower_time_is_not_saved_over_the_good_one(bench, tmp_path) -> None:
    run("benchmark", "--save")
    bench["b"] = 9.0
    again = run("benchmark", "--save")
    assert again.exit_code == 1
    assert "NOT SAVED: the slower times" in again.stdout
    assert str(tmp_path / "benchmark.json") in again.stdout.replace("\n", "")
    assert run("benchmark").exit_code == 1
    (tmp_path / "benchmark.json").unlink()
    assert run("benchmark", "--save").exit_code == 0
    assert run("benchmark").exit_code == 0


def test_times_from_a_busy_computer_prove_nothing(bench, tmp_path) -> None:
    bench["load"] = 3.3
    assert "busy now, with 3.3 programs for each core" in run("benchmark", "--save").stdout
    about = json.loads((tmp_path / "benchmark.json").read_text())
    assert about["load"] == 3.3
    assert set(about) == {"seconds", "load", "day", "commit"}
    bench["load"] = 0.1
    unsure = run("benchmark")
    assert unsure.exit_code == 3
    assert "NOT SURE: the computer was busy when those times were saved" in unsure.stdout
    assert about["commit"] in unsure.stdout
    run("benchmark", "--save")
    assert run("benchmark").exit_code == 0


@pytest.mark.parametrize("text", ['{"start', "", "[]", '{"a": 1.0}', '{"seconds": 3, "load": 0}'])
def test_a_damaged_file_of_saved_times_is_named_and_replaced(bench, tmp_path, text) -> None:
    file = tmp_path / "benchmark.json"
    file.write_text(text)
    damaged = run("benchmark")
    assert damaged.exit_code == 3
    assert f"NOT COMPARED: {file} is damaged" in damaged.stdout
    assert run("benchmark", "--save").exit_code == 0
    assert run("benchmark").exit_code == 0


def test_the_best_of_several_tries_counts_and_each_starts_afresh(monkeypatch) -> None:
    clock, said = iter([0, 0.3, 1, 1.1, 2, 2.4, 3, 3.3]), []
    monkeypatch.setattr(benchmarks.time, "perf_counter", lambda: next(clock))
    best = benchmarks._seconds(lambda: said.append("work"), before=lambda: said.append("before"))
    assert best == pytest.approx(0.1)
    assert said == ["before", "work"] * 4  # until it took a second in all


def test_maker_cad_that_is_not_here_is_said(project, monkeypatch) -> None:
    monkeypatch.setenv("FRCCAD_VENDOR_CAD", str(project / "vendor_cad"))
    root = Path(__file__).resolve().parents[1]
    (project / "designs/demo_structure.py").write_bytes((root / "designs/demo_structure.py").read_bytes())
    said = answer("export", "demo_structure", "--to", "glb", "--maker-cad")["warnings"]
    assert "maker CAD is here for 0 of 128 bought parts" in said[0]
    assert "frc-cad components download --design demo_structure" in said[0]
    assert "warnings" not in answer("export", "demo_structure", "--to", "glb")


def test_the_view_also_counts_for_the_travel_of_a_joint(project, monkeypatch) -> None:
    (project / "designs" / "turntable.py").write_text(TURNTABLE)
    asked = []

    def travel(assembly, joint, out, *, view=None, **look):
        asked.append((view, Path(out).name))
        return Path(out)

    monkeypatch.setattr("frccad.viewer.headless.travel", travel)
    assert run("render", "turntable", "--travel", "turn").exit_code == 0
    assert run("render", "turntable", "--travel", "turn", "--view", "bottom").exit_code == 0
    assert run("render", "turntable", "--travel", "turn", "--view", "top", "--view", "iso").exit_code == 0
    assert asked == [
        (None, "travel-turn.png"), ("bottom", "travel-turn.png"),
        ("top", "travel-turn-top.png"), ("iso", "travel-turn-iso.png"),
    ]  # fmt: skip


def test_pictures_name_the_settings_and_a_close_up_keeps_the_pose_of_its_finding(
    project, monkeypatch
) -> None:
    looks = {}

    def draw(source, *rest, **look):
        looks["close-up" if isinstance(rest[0], Finding) else "sheet"] = look
        return project / "x.png"

    monkeypatch.setattr("frccad.viewer.headless.contact_sheet", draw)
    monkeypatch.setattr("frccad.viewer.headless.close_up", draw)
    assert run("render", "test-shelf", "--set", "gap=-20", "--section", "y").exit_code == 0
    assert (looks["sheet"]["about"], looks["sheet"]["section"]) == ("test-shelf, gap=-20", "y")
    done = run(
        "render", "test-shelf", "--set", "gap=-20", "--problems", "1", "--pose", "home", "--hide", "low"
    )
    assert done.exit_code == 0
    assert looks["close-up"] == {"about": "test-shelf, gap=-20", "hide": ["low"]}


def test_designs_with_one_name_in_different_folders_never_share_a_folder(project) -> None:
    for folder in ("mech", "mech2", "designs/mech"):
        (project / folder).mkdir()
        (project / folder / "arm.py").write_text(SHELF)
    names = [output_folder(t).name for t in ("mech/arm.py", "mech2/arm.py", "designs/mech/arm.py")]
    assert len(set(names)) == 3
    assert output_folder("mech/arm.py") == output_folder(str(project / "mech" / "arm.py"))
    assert output_folder("test-shelf").name == "test-shelf"  # the usual place keeps its short name


def test_two_designs_inside_designs_never_share_a_folder(project) -> None:
    home = project / "designs"
    (home / "claw" / "wide").mkdir(parents=True)
    for file in (
        "claw/design.py",
        "claw/lift.py",
        "claw/wide-jaw.py",
        "claw/wide/jaw.py",
        "claw/wide_jaw.py",
    ):
        (home / file).write_text(SHELF + "\n\ndef lift():\n    return design()\n")
    targets = (
        "claw",
        "claw:lift",
        "claw/lift",
        "claw/lift:lift",
        "claw/wide-jaw",
        "claw/wide/jaw",
        "claw/wide_jaw",
    )
    folders = [output_folder(t) for t in targets]
    assert len(set(folders)) == len(targets)
    assert {f.parent for f in folders} == {project / "out"}
    assert [f.name for f in folders[:3]] == ["claw", "claw@lift", "claw-lift"]
    (home / "claw" / "Wide-Jaw2.py").write_text(SHELF)
    (home / "claw" / "wide").mkdir(exist_ok=True)
    (home / "claw" / "wide" / "jaw2.py").write_text(SHELF)
    # A Mac and Windows would put both in one folder.
    alike = [output_folder(t).name.casefold() for t in ("claw/Wide-Jaw2", "claw/wide/jaw2")]
    assert len(set(alike)) == 2
    (home / "claw.py").write_text(SHELF)
    assert output_folder("claw.py") != output_folder("claw") == output_folder("claw/design.py")
    assert {"claw", "claw.py"} <= set(available(project))


def test_a_design_knows_what_to_type_for_it(project) -> None:
    (project / "designs" / "defects").mkdir()
    (project / "designs" / "defects" / "loose.py").write_text(SHELF)
    assert load_design(str(project / "designs" / "test-shelf.py")).target == "test-shelf"
    assert (
        load_design("designs/test-shelf.py:narrow", {"width": "200"}).label == "test-shelf:narrow, width=200"
    )
    assert load_design("defects/loose").label == "DO NOT MAKE, defects/loose"
    model = Path(answer("build", "defects/loose")["files"][0]).read_bytes()
    size = struct.unpack_from("<I", model, 12)[0]
    stored = json.loads(model[20 : 20 + size])["scenes"][0]["extras"]["frccad"]
    assert stored["design"] == "defects/loose"
    assert stored["notes"][0].startswith("DO NOT MAKE: ")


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


def test_a_value_that_may_be_none_is_read_like_the_plain_type() -> None:
    def f(guard: bool | None = None, count: int | None = None, x: float | None = None, wheels=4):
        pass

    given = arguments(f, {"guard": "false", "count": "4", "x": "1in", "wheels": "6"})
    assert given == {"guard": False, "count": 4, "x": 25.4, "wheels": 6}
    assert type(given["count"]) is type(given["wheels"]) is int
    assert arguments(f, {"guard": "none"}) == {"guard": None}


@pytest.mark.parametrize(
    ("name", "text", "says"),
    [
        ("count", "4.9", "count is a whole number, not '4.9'"),
        ("count", "2in", "count is a whole number, not '2in'. For a length, write count: float"),
        ("count", "none", "count is a whole number"),
        ("maybe", "6.7", "maybe is a whole number"),
        ("x", "abc", "x is a number"),
        ("size", "3,4", "size cannot be given with --set"),
    ],
)
def test_a_value_of_the_wrong_kind_is_refused_and_not_changed(name, text, says) -> None:
    def f(
        count: int = 4, maybe: int | None = None, x: float | None = None, size: tuple[float, float] = (1, 2)
    ):
        pass

    with pytest.raises(DesignError) as refused:
        arguments(f, {name: text})
    assert says in str(refused.value)


def test_every_design_in_this_repository_builds() -> None:
    root = Path(__file__).resolve().parents[1]
    names = available(root)
    assert "drive_base" in names
    for path in names.values():
        assert load_design(str(path)).assembly.parts()
