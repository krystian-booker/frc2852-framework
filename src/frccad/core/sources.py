"""Which version of the code and the data this process runs on.

Shapes and job cards are kept for the next time under the name of a :class:`Version`, so that none is used
again after a change. Nobody can say which line matters for which shape. So every file counts that could: all
of frccad, the numbers of the team and the season, and for a class of a design the whole project, the folder
that the class is in, and whatever is imported from anywhere else. A file outside the project that a class
reads by itself has to be in :meth:`~frccad.core.part.Part.geometry_inputs`: nobody can see it from here.

Python reads a file once, and somebody may save it a moment later. The file would then give the name of the
new code to the work of the old code. Whenever that is possible there is doubt: the name is one that nobody
else has, and nothing is kept.
"""

from __future__ import annotations

import ast
import contextlib
import hashlib
import inspect
import os
import struct
import sys
import sysconfig
import uuid
from collections.abc import Iterable, Mapping
from dataclasses import dataclass, field
from functools import cache
from importlib.metadata import distribution
from importlib.util import cache_from_source, find_spec
from pathlib import Path

import psutil

from frccad.core.kept import cache_dir

# In ns. Everything was read after this. Linux may say it up to a second too early, which only costs time.
START = int(psutil.Process().create_time() * 1e9)
FRAMEWORK = Path(__file__).resolve().parent.parent
_OF_A_DESIGN = frozenset({
    ".py", ".yaml", ".yml", ".csv", ".json", ".toml", ".txt",
    ".step", ".stp", ".stl", ".brep", ".dxf", ".svg",
})  # fmt: skip

_NOT_DESIGN = frozenset({"out", "tests", "docs", "node_modules"})  # at the top of a project
_LARGE = 1_000_000  # bytes. Maker CAD takes long to read, so its times and its size stand for it.
_LIBRARY = tuple(Path(sysconfig.get_path(p)).resolve() for p in ("stdlib", "platstdlib"))

_HAD_OLD_BYTECODE: set[Path] = set()

Stamp = tuple[int, int, int, int]
_FIRST: dict[Path, Stamp | None] = {}  # as it was just before this process read it


@dataclass(frozen=True)
class Version:
    """Some files as this process read them. ``name`` changes with every one of them."""

    name: str
    files: Mapping[Path, Stamp | None] = field(default_factory=dict, repr=False)  # empty when in doubt
    of_design: bool = False

    def holds(self) -> bool:
        """Whether work may be kept under this name now.

        Nobody has saved any of the files since, and a class of a design has not imported others.
        """
        if self.of_design and not _imported_here().keys() <= self.files.keys():
            return False
        return bool(self.files) and all(_stamp(f) == stamp for f, stamp in self.files.items())


def version_of(classes: frozenset[type]) -> Version:
    """What the shape of a part depends on, beside its parameters, when it is made by these classes."""
    return _version(_own(classes), ("cli", "viewer"), os.getcwd())


def version_of_papers() -> Version:
    """What drawings and job cards depend on, beside the part. The viewer draws their pictures."""
    return _version(frozenset(), ("cli",), os.getcwd())


@cache
def _own(classes: frozenset[type]) -> frozenset[type]:
    """These classes and what they are made from, without those of frccad, Python and other libraries."""
    return frozenset(b for c in classes for b in c.__mro__ if not _is_library(b.__module__))


def _is_library(name: str) -> bool:
    """By where the module is, because a design may be in a file with the name of one of Python's."""
    file = _file_of(sys.modules.get(name))
    return _is_installed(file) if file else name.partition(".")[0] in sys.stdlib_module_names


@cache
def _version(own: frozenset[type], without: tuple[str, ...], _here: str) -> Version:
    starts: dict[Path, str] = {}
    for one in own:
        if "<locals>" in one.__qualname__:
            return _doubt()  # made by a function, whose arguments may differ each time
        try:
            file = Path(inspect.getfile(one)).resolve()
        except (TypeError, OSError):
            return _doubt()  # typed in a console
        starts[file] = one.__module__.partition(".")[0]
    files = _framework_files(without)
    return read(files | _design_files(starts), of_design=True) if starts else read(files)


def _doubt() -> Version:
    return Version(uuid.uuid4().hex[:16])


def read(files: Mapping[Path, str], *, of_design: bool = False) -> Version:
    """The version of these files, each given with a name that is the same on every computer."""
    digest = hashlib.sha256("\n".join(libraries()).encode())
    stamps = {f: _stamp(f) for f in files}
    for file, name in sorted(files.items(), key=lambda item: (item[1], item[0])):
        try:
            large = (stamp := stamps[file]) is not None and stamp[2] > _LARGE
            content = repr(stamp).encode() if large else file.read_bytes()
            digest.update(name.encode() + b"\0" + hashlib.sha256(content).digest())
        except OSError:  # somebody is replacing it at this moment
            return _doubt()
    drop_old_bytecode(files)
    if not _HAD_OLD_BYTECODE.isdisjoint(files):
        return _doubt()
    found = Version(digest.hexdigest()[:16], stamps, of_design)
    # The second time of a stamp also changes when an old file is moved here. The first look at a file helps
    # when somebody has set the clock back.
    late = any(
        stamp is None or max(stamp[:2]) > START or _FIRST.get(file, stamp) != stamp
        for file, stamp in stamps.items()
    )
    return _doubt() if late or not found.holds() else found


@cache
def libraries() -> tuple[str, ...]:
    """Python and every installed library, each with its version."""
    installed = Path(str(distribution("build123d").locate_file("")))
    return (sys.version, *sorted(p.name for p in installed.glob("*.dist-info")))


def _stamp(file: Path) -> Stamp | None:
    try:
        now = file.stat()
    except OSError:
        return None
    return now.st_mtime_ns, now.st_ctime_ns, now.st_size, now.st_ino


def before_import(files: Iterable[Path]) -> None:
    """Call this before a design is imported, so that Python reads it, and what it needs, as they are now."""
    every = {*files, *_project_files(_root())}
    for file in every:
        _FIRST.setdefault(file, _stamp(file))
    drop_old_bytecode(every)


def drop_old_bytecode(files: Iterable[Path]) -> None:
    """Remove the bytecode that Python would take for a file that has changed.

    Python takes it for up to date when the file has the same size and was saved in the same second. So a
    design that is saved, run, and saved again within a second would go on as it was for good.
    """
    for file in (f for f in files if f.suffix == ".py"):
        bytecode = Path(cache_from_source(file))
        written, saved = _stamp(bytecode), _stamp(file)
        if written is None or saved is None or written[0] > max(saved[:2]):
            continue
        with contextlib.suppress(OSError):
            second, size = saved[0] // 10**9 & 0xFFFFFFFF, saved[2] & 0xFFFFFFFF
            if bytecode.read_bytes()[4:16] == struct.pack("<III", 0, second, size):
                _HAD_OLD_BYTECODE.add(file)  # this process may have run it
                bytecode.unlink()


# Which files count ------------------------------------------------------------------------------------------


def _root(start: Path | None = None) -> Path:
    from frccad.design import project_root

    return project_root(start)


def _files(folder: Path, name: str, without: frozenset[str] = frozenset()) -> dict[Path, str]:
    """Every file in a folder, however deep, also behind links.

    Without hidden ones, bytecode, installed libraries, what is kept, and frccad itself.
    """
    out: dict[Path, str] = {}
    apart = {FRAMEWORK, cache_dir().resolve()} - {folder.resolve()}
    seen: set[Path] = set()  # a link may lead back to a folder above it
    for here, folders, names in os.walk(folder, followlinks=True):
        at = Path(here).resolve()
        if at in seen or at in apart or "pyvenv.cfg" in names:
            folders.clear()
            continue
        seen.add(at)
        skipped = {"__pycache__", *(without if len(seen) == 1 else ())}
        folders[:] = [f for f in folders if not f.startswith(".") and f not in skipped]
        parts = (name, *Path(here).relative_to(folder).parts)
        out |= {f: "/".join((*parts, n)) for n in names if not n.startswith(".") and (f := at / n).is_file()}
    return out


@cache
def _project_files(root: Path) -> dict[Path, str]:
    """What a design in this project may read. Empty when the folder is no project."""
    if not any((root / folder).is_dir() for folder in ("designs", "team")):
        return {}
    return {f: name for f, name in _files(root, ".", _NOT_DESIGN).items() if f.suffix != ".md"}


def _framework_files(without: tuple[str, ...]) -> dict[Path, str]:
    skipped = tuple(f"frccad/{name}/" for name in without)
    files = {f: name for f, name in _files(FRAMEWORK, "frccad").items() if not name.startswith(skipped)}
    for folder in ("team", "seasons"):  # not the inventory, which no part of frccad asks for its shape
        found = _files(_root() / folder, folder)
        files |= {f: name for f, name in found.items() if f.suffix == ".yaml"}
    return files


def _design_files(starts: Mapping[Path, str]) -> dict[Path, str]:
    """What the code in these files may use. Each is given with the top name of its module."""
    files = _imported_here()
    for start in starts:
        files |= _project_files(_root(start.parent))
        for near in ("*", "*/*"):  # no deeper, because this may be somebody's home folder
            found = [f for f in start.parent.glob(near) if f.suffix.lower() in _OF_A_DESIGN and f.is_file()]
            files |= {f: f.relative_to(start.parent).as_posix() for f in found}
    waiting: list[str | Path] = [*starts, *starts.values()]
    done: set[str | Path] = {"__main__"}
    while waiting:
        item = waiting.pop()
        if item in done:
            continue
        done.add(item)
        if isinstance(item, Path):
            waiting += _imported(item)
        else:
            found = _module_files(item)
            files = found | files
            waiting += [f for f in found if f.suffix == ".py"]
    return files


def _imported_here() -> dict[Path, str]:
    """The files that this process has imported, without those of frccad, Python and other libraries.

    Also without the script that was started, which has another name in a helper process.
    """
    modules = [(n, m) for n, m in list(sys.modules.items()) if n not in ("__main__", "__mp_main__")]
    found = {file.resolve(): name for name, module in modules if (file := _file_of(module))}
    return {file: name for file, name in found.items() if not _is_installed(file)}


def _file_of(module: object) -> Path | None:
    file = getattr(module, "__dict__", {}).get("__file__")
    return Path(file) if isinstance(file, str) else None


def _imported(file: Path) -> set[str]:
    """The top names of the modules that a file imports anywhere, also inside a function."""
    try:
        tree = ast.parse(file.read_bytes())
    except (OSError, SyntaxError, ValueError):
        return set()  # nobody can import it as it is
    out: set[str] = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            out |= {a.name.partition(".")[0] for a in node.names}
        elif isinstance(node, ast.ImportFrom) and node.module and not node.level:
            out.add(node.module.partition(".")[0])
    return out


def _module_files(name: str) -> dict[Path, str]:
    """The files of a module or package, unless it is frccad, part of Python, or installed."""
    module = sys.modules.get(name)
    try:
        spec = None if module else find_spec(name)
    except (ImportError, ValueError):
        return {}
    folders = getattr(module, "__path__", None) or (spec and spec.submodule_search_locations) or ()
    file = getattr(module, "__file__", None) or (spec and spec.origin)
    found: dict[Path, str] = {}
    for folder in map(Path, folders):
        if not _is_installed(folder):
            found |= _files(folder, name)
    if not found and file and Path(file).is_file() and not _is_installed(Path(file)):
        found[Path(file).resolve()] = Path(file).name
    return found


def _is_installed(path: Path) -> bool:
    """Whether it belongs to frccad, to Python or to a library. Their versions count in other ways."""
    if not {"site-packages", "dist-packages"}.isdisjoint(path.parts):
        return True
    return any(path.is_relative_to(home) for home in (FRAMEWORK, *_LIBRARY))
