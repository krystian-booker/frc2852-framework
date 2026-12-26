"""Which version of the code and the data this process runs on.

Shapes and job cards are kept for the next time under the name of a :class:`Version`, so that none is used
again after a change. Nobody can say which line matters for which shape. So every file counts that could: all
of frccad, the numbers of the team and the season, and for a class of a design the whole ``designs`` folder,
the folder that the class is in, and whatever these import from anywhere else.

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
import uuid
from collections.abc import Iterable, Mapping
from dataclasses import dataclass, field
from functools import cache
from importlib.metadata import distribution
from importlib.util import cache_from_source, find_spec
from pathlib import Path

import psutil

# In ns. Everything was read after this. Linux may say it up to a second too early, which only costs time.
START = int(psutil.Process().create_time() * 1e9)
FRAMEWORK = Path(__file__).resolve().parent.parent
_OF_A_DESIGN = frozenset({
    ".py", ".yaml", ".yml", ".csv", ".json", ".toml", ".txt",
    ".step", ".stp", ".stl", ".brep", ".dxf", ".svg",
})  # fmt: skip

_HAD_OLD_BYTECODE: set[Path] = set()

Stamp = tuple[int, int, int, int]


@dataclass(frozen=True)
class Version:
    """Some files as this process read them. ``name`` changes with every one of them."""

    name: str
    files: Mapping[Path, Stamp | None] = field(default_factory=dict, repr=False)  # empty when in doubt

    def holds(self) -> bool:
        """Whether work may be kept under this name now: nobody has saved any of the files since."""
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
    known = {"frccad", *sys.stdlib_module_names}
    return frozenset(b for c in classes for b in c.__mro__ if b.__module__.partition(".")[0] not in known)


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
        if not _is_installed(file):
            starts[file] = one.__module__.partition(".")[0]
    files = _framework_files(without)
    return read(files | _design_files(starts) if starts else files)


def _doubt() -> Version:
    return Version(uuid.uuid4().hex[:16])


def read(files: Mapping[Path, str]) -> Version:
    """The version of these files, each given with a name that is the same on every computer."""
    digest = hashlib.sha256("\n".join(libraries()).encode())
    stamps = {f: _stamp(f) for f in files}
    for file, name in sorted(files.items(), key=lambda item: (item[1], item[0])):
        try:
            digest.update(name.encode() + b"\0" + hashlib.sha256(file.read_bytes()).digest())
        except OSError:  # somebody is replacing it at this moment
            return _doubt()
    drop_old_bytecode(files)
    if not _HAD_OLD_BYTECODE.isdisjoint(files):
        return _doubt()
    found = Version(digest.hexdigest()[:16], stamps)
    # The second time of a stamp also changes when an old file is moved here.
    late = any(stamp is None or max(stamp[:2]) > START for stamp in stamps.values())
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


def drop_old_bytecode(files: Iterable[Path]) -> None:
    """Call this before an import, so that Python reads the files as they are now.

    Python takes its bytecode for up to date when the file has the same size and was saved in the same second.
    So a design that is saved, run, and saved again within a second would go on as it was for good.
    """
    for file in (f for f in files if f.suffix == ".py"):
        bytecode = Path(cache_from_source(file))
        written, saved = _stamp(bytecode), _stamp(file)
        if written is None or saved is None or written[0] > saved[0]:
            continue
        with contextlib.suppress(OSError):
            second, size = saved[0] // 10**9 & 0xFFFFFFFF, saved[2] & 0xFFFFFFFF
            if bytecode.read_bytes()[4:16] == struct.pack("<III", 0, second, size):
                _HAD_OLD_BYTECODE.add(file)  # this process may have run it
                bytecode.unlink()


# Which files count ------------------------------------------------------------------------------------------


def _files(folder: Path, name: str) -> dict[Path, str]:
    """Every file in a folder, however deep, but no hidden ones and no bytecode."""
    folder, out = folder.resolve(), {}
    for file in folder.rglob("*"):
        parts = file.relative_to(folder).parts
        if "__pycache__" not in parts and not any(p.startswith(".") for p in parts) and file.is_file():
            out[file] = "/".join((name, *parts))
    return out


def _framework_files(without: tuple[str, ...]) -> dict[Path, str]:
    from frccad.design import project_root

    skipped = tuple(f"frccad/{name}/" for name in without)
    files = {f: name for f, name in _files(FRAMEWORK, "frccad").items() if not name.startswith(skipped)}
    for folder in ("team", "seasons"):  # not the inventory, which no part of frccad asks for its shape
        found = _files(project_root() / folder, folder)
        files |= {f: name for f, name in found.items() if f.suffix == ".yaml"}
    return files


def _design_files(starts: Mapping[Path, str]) -> dict[Path, str]:
    """What the code in these files may use. Each is given with the top name of its module."""
    from frccad.design import project_root

    files: dict[Path, str] = {}
    for start in starts:
        for folder in ("designs", "team", "seasons"):
            files |= _files(project_root(start.parent) / folder, folder)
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
    if name == "frccad" or name in sys.stdlib_module_names:
        return {}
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
    return not {"site-packages", "dist-packages"}.isdisjoint(path.parts)
