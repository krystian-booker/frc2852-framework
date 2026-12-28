"""What is kept for the next time gets a new name whenever the code or the data changed.

Most tests start new processes in a small project, because that is how people meet an old shape.
"""

from __future__ import annotations

import os
import py_compile
import shutil
import subprocess
import sys
import time
from pathlib import Path
from typing import ClassVar

import pytest

from frccad.core import geometry, sources
from frccad.core.part import LOD
from frccad.parts.stock import Plate

BOSS = """
from pathlib import Path
from frccad.core.assembly import Assembly
from frccad.core.frames import Frame
from frccad.parts.stock import Plate
{top}

class Boss(Plate):
    def build(self, lod):
        from build123d import Box
        {inside}
        return Box(60, 40, {tall})
"""
DESIGN = """
from frccad.core.assembly import Assembly
from frccad.core.frames import Frame
from frccad.parts.stock import Plate
from designs import own, helper, nested, table, numbers, shared, data, by_name

def design():
    a = Assembly("bosses")
    for i, module in enumerate((own, helper, nested, table, numbers, shared, data, by_name)):
        boss = module.Boss(thickness=10, size=(60, 40), part_id=f"B-{i}")
        a.add(boss, module.__name__.rpartition(".")[2], at=Frame.at(x=100 * i))
    a.add(Plate(thickness=6, size=(80, 60), part_id="C-1"), "plate", at=Frame.at(z=100))
    return a
"""
SHOW = """
from frccad.core import geometry
from frccad.design import load_design
parts = load_design("bosses").assembly.parts()
print(*(f"{p.path}={round(p.part.shape().bounding_box().size.Z, 2)}" for p in parts))
print("built", geometry.stats["built"])
"""
# Where each boss finds its height, and how it is written there.
HEIGHTS = {
    "own": ("designs/own.py", "TALL = {}\n"),
    "helper": ("designs/helper_size.py", "def tall(): return {}\n"),
    "nested": ("designs/parts/deeper/nested_size.py", "TALL = {}\n"),
    "table": ("designs/parts/table.csv", "{}\n"),
    "numbers": ("designs/numbers.yaml", "tall: {}\n"),
    "shared": ("workshop/sizes.py", "TALL = {}\n"),
    "data": ("data/tall.csv", "{}\n"),
    "by_name": ("store/sizes.py", "TALL = {}\n"),
}


def run(project: Path, code: str, *, path: Path | None = None) -> list[str]:
    if (
        sys.platform == "linux"
    ):  # it rounds the start of a process down to a second, which may be before a save
        time.sleep(1.1)
    env = {**os.environ, "FRCCAD_CACHE": str(project / "cache"), "PYTHONDONTWRITEBYTECODE": "1"}
    if path is not None:
        env["PYTHONPATH"] = str(path)
    done = subprocess.run(
        [sys.executable, "-c", code], cwd=project, env=env, capture_output=True, text=True, check=False
    )
    assert done.returncode == 0, done.stderr
    return done.stdout.splitlines()


def write(project: Path, name: str, height: float) -> None:
    file, text = HEIGHTS[name]
    (project / file).parent.mkdir(parents=True, exist_ok=True)
    before = BOSS.format(top="", inside="pass", tall="TALL") if name == "own" else ""
    (project / file).write_text(before + text.format(height))


@pytest.fixture
def project(tmp_path: Path) -> Path:
    for name in HEIGHTS:
        write(tmp_path, name, 10.0)
    designs = tmp_path / "designs"
    data = "Path(__file__).parent"
    for name, inside, tall in (
        ("helper", "from designs.helper_size import tall", "tall()"),
        ("nested", "from .parts.deeper import nested_size", "nested_size.TALL"),
        ("table", f'text = ({data} / "parts/table.csv").read_text()', "float(text)"),
        ("numbers", f'text = ({data} / "numbers.yaml").read_text()', "float(text.split()[1])"),
        ("shared", "import workshop.sizes", "workshop.sizes.TALL"),
        ("data", 'text = (Path(__file__).parents[1] / "data/tall.csv").read_text()', "float(text)"),
        ("by_name", 'import importlib; m = importlib.import_module("store.sizes")', "m.TALL"),
    ):
        (designs / f"{name}.py").write_text(BOSS.format(top="", inside=inside, tall=tall))
    (designs / "bosses.py").write_text(DESIGN)
    return tmp_path


def test_a_shape_follows_every_file_that_its_code_can_read(project: Path) -> None:
    def expected(**tall: float) -> str:
        return " ".join(f"{name}={tall.get(name, 10.0)}" for name in HEIGHTS) + " plate=6.0"

    assert run(project, SHOW) == [expected(), "built 9"]
    assert run(project, SHOW) == [expected(), "built 0"]
    changed = {}
    for name in HEIGHTS:
        write(project, name, 24.0)
        changed[name] = 24.0
        assert run(project, SHOW) == [expected(**changed), "built 8"], name  # and not the plate of frccad


@pytest.mark.parametrize("when", ["inside", "top"])
def test_a_module_outside_the_project_counts(project: Path, when: str) -> None:
    elsewhere = project.parent / f"{project.name}-elsewhere"
    elsewhere.mkdir()
    load = f"import sys; sys.path.append({str(elsewhere)!r}); import importlib; "
    load += "m = importlib.import_module('sizes_of_others')"
    lines = {"top": "", "inside": "pass", when: load}
    (project / "designs/own.py").write_text(BOSS.format(**lines, tall="m.TALL"))
    for tall in (10.0, 24.0):
        (elsewhere / "sizes_of_others.py").write_text(f"TALL = {tall}\n")
        for _ in range(2):
            assert f"own={tall}" in run(project, SHOW)[0]


def test_a_design_that_is_saved_twice_within_a_second_is_read_again(tmp_path: Path) -> None:
    """It has no class of its own, so only its length changes, and its shapes are not in question."""
    design = tmp_path / "designs/rail.py"
    design.parent.mkdir()
    second = 1_700_000_000 * 10**9
    show = "from frccad.design import load_design\n"
    show += "print(load_design('rail').assembly.parts()[0].part.length)"
    env = {**os.environ, "PYTHONDONTWRITEBYTECODE": ""}
    for length in (300, 500):
        design.write_text(
            "from frccad.core.assembly import Assembly\nfrom frccad.core.frames import Frame\n"
            "from frccad.parts.stock import RectTube\n"
            "def design():\n    a = Assembly('rail')\n"
            f"    a.add(RectTube(length={length}, part_id='R-1'), 'rail', at=Frame.identity())\n"
            "    return a\n"
        )
        os.utime(design, ns=(second, second))  # also as when a copy keeps the time of the file
        for _ in range(2):
            out = subprocess.check_output([sys.executable, "-c", show], cwd=tmp_path, env=env, text=True)
            assert float(out) == length


SAVE = """
from pathlib import Path
def save(name, tall):
    file = Path({file!r})
    file.write_text(file.read_text().replace("10.0", str(tall)).replace("24.0", str(tall)))
"""


@pytest.mark.parametrize("name", ["own", "helper"])
@pytest.mark.parametrize("when", ["after it was read", "before the second shape"])
def test_a_file_that_is_saved_while_a_command_runs_leaves_no_old_shape(
    project: Path, name: str, when: str
) -> None:
    """The command goes on with what it has read. Nothing of that may be there for the next command."""
    save = SAVE.format(file=HEIGHTS[name][0]) + "save(None, 24.0)\n"
    lines = SHOW.splitlines(keepends=True)
    if when == "after it was read":
        lines.insert(4, save)  # the design is loaded, and no shape has been asked for
    else:
        lines.insert(4, "next(p for p in parts if p.path == 'plate').part.shape()\n" + save)
    run(project, "".join(lines))
    [heights, _] = run(project, SHOW)
    assert f"{name}=24.0" in heights
    write(project, name, 10.0)
    [heights, _] = run(project, SHOW)
    assert f"{name}=10.0" in heights


# frccad itself ---------------------------------------------------------------------------------------------


@pytest.fixture
def copy(tmp_path: Path) -> Path:
    """A frccad that a test may change."""
    shutil.copytree(
        sources.FRAMEWORK, tmp_path / "copy/frccad", ignore=shutil.ignore_patterns("__pycache__", "static")
    )
    shutil.copytree(sources.FRAMEWORK.parents[1] / "team", tmp_path / "team")
    return tmp_path / "copy"


def edit(copy: Path, file: str, old: str, new: str) -> None:
    text = (copy / "frccad" / file).read_text("utf-8")
    assert text.count(old) == 1, f"{file} no longer has {old!r}, so this test changes nothing"
    (copy / "frccad" / file).write_text(text.replace(old, new), "utf-8")


PULLEY = """
import frccad
from frccad.core import geometry
from frccad.parts.pulleys import Pulley
part = Pulley(component_id="vex.htd-5m-pulley", part_number="217-3225")
low, high = part.bounds()
print(round(high[0] - low[0], 2), geometry.stats["built"])
"""


def test_a_corrected_formula_gives_a_new_shape(copy: Path, tmp_path: Path) -> None:
    assert run(tmp_path, PULLEY, path=copy) == ["32.65 1"]
    assert run(tmp_path, PULLEY, path=copy) == ["32.65 0"]
    edit(copy, "calc/transmission.py", "return teeth * pitch / math.pi", "return teeth * pitch / 3.0")
    assert run(tmp_path, PULLEY, path=copy) == ["34.0 1"]


CARDS = """
from pathlib import Path
from frccad.checks.context import Context
from frccad.core.assembly import Assembly
from frccad.core.frames import Frame
from frccad.fab import part_package
from frccad.fab.assembly_sheets import assembly_sheets
from frccad.parts.stock import Plate, RectTube
tube = RectTube(length=300, part_id="T-1")
a = Assembly("two")
a.add(tube, "tube", at=Frame.identity())
a.add(Plate(thickness=6, size=(80, 60), part_id="P-1"), "plate", at=Frame.at(z=40))
sheets = Path("shop/ASSEMBLY.pdf")
before = sheets.stat().st_mtime_ns if sheets.exists() else 0
print(part_package(tube, Path("shop"), pictures=False).rebuilt)
assembly_sheets(Context(a), Path("shop"))
print(sheets.stat().st_mtime_ns != before)
"""


@pytest.mark.slow
def test_papers_are_written_again_after_any_change_that_can_reach_them(copy: Path, tmp_path: Path) -> None:
    new, old = ["True", "True"], ["False", "False"]
    assert run(tmp_path, CARDS, path=copy) == new
    assert run(tmp_path, CARDS, path=copy) == old
    edit(copy, "export/bom.py", "FACING_MM = inch(1 / 16)", "FACING_MM = inch(1 / 4)")
    assert run(tmp_path, CARDS, path=copy) == new
    edit(copy, "viewer/headless.py", "from __future__ import annotations\n", "")
    assert run(tmp_path, CARDS, path=copy) == new
    assert run(tmp_path, CARDS, path=copy) == old


def test_all_code_and_data_of_frccad_count() -> None:
    every = {f for f in sources.FRAMEWORK.rglob("*") if f.suffix in {".py", ".yaml"}}
    apart = {name: {f for f in every if sources.FRAMEWORK / name in f.parents} for name in ("cli", "viewer")}
    shapes, papers = (set(sources._framework_files(without)) for without in (("cli", "viewer"), ("cli",)))
    assert every - shapes == apart["cli"] | apart["viewer"]
    assert every - papers == apart["cli"]
    assert {f.name for f in shapes - every} == {"profile.yaml", "py.typed"} | {
        f.name for f in Path("seasons").glob("*/*.yaml")
    }


def test_nothing_in_frccad_uses_a_design() -> None:
    """So a change in a design cannot change the shape of a catalog part, which is therefore kept."""
    for file in sources.FRAMEWORK.rglob("*.py"):
        assert sources._imported(file).isdisjoint({"designs", "team", "tests"}), file


# What cannot be known --------------------------------------------------------------------------------------


@pytest.fixture
def file(tmp_path: Path) -> Path:
    path = tmp_path / "sizes.py"
    path.write_text("LONG = 40\n")
    return path


def test_the_same_files_have_the_same_version(file: Path, saved_long_ago: None) -> None:
    first = sources.read({file: "sizes.py"})
    assert first == sources.read({file: "sizes.py"})
    assert first.holds()
    file.write_text("LONG = 55\n")
    assert not first.holds()
    assert sources.read({file: "sizes.py"}).name != first.name


def test_a_file_that_was_saved_after_the_start_has_no_version(file: Path) -> None:
    first, second = sources.read({file: "sizes.py"}), sources.read({file: "sizes.py"})
    assert first.name != second.name
    assert not first.holds()


@pytest.mark.skipif(sys.platform == "win32", reason="Windows does not say when a file was moved")
def test_an_old_file_that_is_moved_here_counts_as_new(file: Path) -> None:
    os.utime(file, (1e9, 1e9))
    assert not sources.read({file: "sizes.py"}).holds()


def test_python_does_not_go_on_with_an_older_text(file: Path, saved_long_ago: None) -> None:
    """Two saves of one size within one second look the same to Python, which then does not read it again."""

    def shown(before: str = "pass") -> str:
        code = f"{before}; import sizes; print(sizes.LONG)"
        return subprocess.check_output([sys.executable, "-c", code], cwd=file.parent, text=True).strip()

    second = 1_700_000_000 * 10**9
    os.utime(file, ns=(second, second))
    py_compile.compile(str(file))
    assert sources.read({file: "sizes.py"}).holds()
    file.write_text("LONG = 55\n")
    os.utime(file, ns=(second + 20, second + 20))
    assert shown() == "40"  # this is Python, and not frccad
    for _ in range(2):
        assert not sources.read({file: "sizes.py"}).holds()  # this process may have run it
    assert shown() == "55"

    py_compile.compile(str(file))
    file.write_text("LONG = 70\n")
    os.utime(file, ns=(second + 40, second + 40))
    drop = "from pathlib import Path; from frccad.core.sources import drop_old_bytecode"
    assert shown(f"{drop}; drop_old_bytecode([Path({str(file)!r})])") == "70"


def test_a_save_after_the_first_look_counts_whatever_the_clock_says(file: Path, saved_long_ago: None) -> None:
    sources.before_import([file])
    assert sources.read({file: "sizes.py"}).holds()
    file.write_text("LONG = 55\n")
    assert not sources.read({file: "sizes.py"}).holds()


def test_a_folder_that_links_back_to_itself_is_read_once(tmp_path: Path) -> None:
    (tmp_path / "designs/parts").mkdir(parents=True)
    (tmp_path / "designs/parts/back").symlink_to(tmp_path)
    (tmp_path / "designs/one.py").write_text("")
    for hidden in ("out/one.csv", ".venv/one.py", "env/pyvenv.cfg", "env/one.py", "notes.md"):
        (tmp_path / hidden).parent.mkdir(exist_ok=True)
        (tmp_path / hidden).write_text("")
    assert list(sources._project_files(tmp_path)) == [(tmp_path / "designs/one.py").resolve()]


def test_classes_that_a_function_makes_do_not_share_a_shape(saved_long_ago: None) -> None:
    def boss(tall: float) -> Plate:
        class Boss(Plate):
            def build(self, lod: LOD):
                from build123d import Box

                return Box(60, 40, tall)

        return Boss(thickness=10, size=(60, 40))

    heights = [round(boss(tall).shape().bounding_box().size.Z, 3) for tall in (10, 24)]
    assert heights == [10, 24]


class Traced(Plate):
    """A part that is drawn from a file, and says so as :meth:`geometry_inputs` asks."""

    drawing: ClassVar[Path]

    def geometry_inputs(self) -> str:
        return self.drawing.read_text()

    def build(self, lod: LOD):
        from build123d import Box

        tall = float(self.drawing.read_text())
        self.drawing.write_text("24")  # somebody replaces the file at this moment
        return Box(60, 40, tall)


def test_a_file_that_is_replaced_during_the_work_leaves_no_old_shape(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, saved_long_ago: None
) -> None:
    monkeypatch.setenv("FRCCAD_CACHE", str(tmp_path / "cache"))
    monkeypatch.setattr(Traced, "drawing", tmp_path / "drawing.txt", raising=False)
    for text in ("10", "24", "10"):
        Traced.drawing.write_text(text)
        geometry.forget()
        assert Traced(thickness=10, size=(60, 40)).shape().volume == pytest.approx(60 * 40 * float(text))
    kept = list((tmp_path / "cache/brep").iterdir())
    assert len(kept) == 1  # the one of 24, during which the file stayed as it was


def test_a_part_inside_the_fields_of_another_counts(saved_long_ago: None) -> None:
    plate = Plate(thickness=10, size=(60, 40))
    assert geometry._classes([{"a": (plate,)}]) == geometry._classes(plate)
    assert Plate in geometry._classes({"a": [plate]})
