"""A design file: one Python function that returns an assembly, and what the checks need to know about it.

``designs/roller.py``::

    from frccad.core.assembly import Assembly
    from frccad.design import Design

    def design(width: float = 400.0) -> Design:
        a = Assembly("roller")
        ...
        return Design(a, season=2026, circuits=[...])

A function may also return the bare :class:`Assembly`. Every ``frc-cad`` command takes the same target:
``roller``, ``designs/roller.py``, ``designs/roller.py:other_function`` or ``package.module:function``.
"""

from __future__ import annotations

import contextlib
import difflib
import hashlib
import importlib
import importlib.util
import inspect
import re
import sys
from collections.abc import Callable, Iterable, Mapping, Sequence
from dataclasses import dataclass, field
from itertools import chain
from pathlib import Path
from types import ModuleType, NoneType, UnionType
from typing import TYPE_CHECKING, Any, Literal, Union, get_args, get_origin, get_type_hints

from frccad.core.assembly import Assembly
from frccad.core.sources import before_import
from frccad.units import inch

if TYPE_CHECKING:
    from frccad.checks.findings import Report, Runner
    from frccad.core.contracts import Contract
    from frccad.rules.robot import Circuit
    from frccad.team.profile import TeamProfile

DEFAULT_FUNCTION = "design"
FAULTY = "defects/"  # the names of designs that are wrong on purpose, to test the checks
FORBIDDEN = "DO NOT MAKE"  # a note that starts with this is also shown at the top of the page and of pictures


class DesignError(ValueError):
    """The design file, its function or a parameter is wrong. The message says what to change."""


@dataclass(slots=True)
class Design:
    """An assembly with the facts that a solid model cannot show.

    ``season`` picks the rules to judge it by. ``circuits`` is the wiring. ``contract`` is a subsystem
    contract file, and ``subsystem`` names this design in it when it is not the whole robot. ``confirmed``
    maps a rule number to who checked it by hand and when. ``poses`` adds named joint values to look at.
    :func:`load_design` fills in what somebody typed: the ``target``, and the parameters in ``settings``. It
    also notes in ``files`` which versions of the project's files it found.
    """

    assembly: Assembly
    season: int | None = None
    circuits: Sequence[Circuit] | None = None
    contract: Contract | str | Path | None = None
    subsystem: str | None = None
    confirmed: Mapping[str, str] | None = None
    motor_limit: int | None = None
    poses: Mapping[str, Mapping[str, float]] = field(default_factory=dict)
    settings: Mapping[str, str] = field(default_factory=dict)
    target: str = ""
    files: Mapping[Path, tuple[int, ...]] = field(default_factory=dict, repr=False)

    @property
    def name(self) -> str:
        return self.assembly.name

    @property
    def changed(self) -> str:
        """The settings in words: ``length=12in, wheels=6``. Empty when nothing was changed."""
        return ", ".join(f"{name}={text}" for name, text in self.settings.items())

    @property
    def label(self) -> str:
        """What a picture has to say, because two designs can hold an assembly of one name."""
        forbidden = any(note.startswith(FORBIDDEN) for note in self.assembly.notes)
        return ", ".join(filter(None, [FORBIDDEN if forbidden else "", self.target, self.changed]))

    def validate(
        self,
        *,
        only: Iterable[str] = (),
        season: int | None = None,
        team: TeamProfile | None = None,
        run: Runner | None = None,
    ) -> Report:
        """Run the checks with everything this design declares. ``season`` replaces the design's own.

        :func:`frccad.checks.parallel.validate` does the same in several processes.
        """
        from frccad.checks.findings import run_each
        from frccad.checks.suite import validate
        from frccad.rules import load_season

        year = self.season if season is None else season
        return validate(
            self.assembly, team, None if year is None else load_season(year), self.poses, only=only,
            contract=self.contract, subsystem=self.subsystem, circuits=self.circuits,
            motor_limit=self.motor_limit, confirmed=self.confirmed, run=run or run_each,
        )  # fmt: skip


def load_design(target: str, settings: Mapping[str, str] | None = None) -> Design:
    """Import the target, call its function with ``settings``, and return the design.

    Setting values are text, as typed on a command line: ``400``, ``16in``, ``true``, ``L2``.
    """
    if not target:
        raise DesignError(f"say which design{_known(project_root())}")
    files = stamp(target)  # before any of them is read
    before_import(files)
    function, settings = find_function(target), settings or {}
    given = arguments(function, settings)
    try:
        made = function(**given)
    except ValueError as problem:
        for name, text in settings.items():
            if isinstance(given[name], float) and re.fullmatch(r"[\d.]+", text):
                problem.add_note(f"{name}={text} is mm. For inches, write {name}={text}in")
        raise
    if isinstance(made, Assembly):
        made = Design(made)
    if not isinstance(made, Design):
        raise DesignError(f"{target} returned {type(made).__name__}; return an Assembly or a Design")
    if not made.assembly.nodes:
        raise DesignError(f"{target} returned an assembly with nothing in it")
    made.target, made.settings, made.files = short_name(target), dict(settings), files
    if (path := _path_of(_split(target)[0])) and path.parent.name == "defects":
        note = f"{FORBIDDEN}: this design has a mistake in it on purpose, to test the checks"
        made.assembly.notes.insert(0, f"{note}. See docs/guides/defective-designs.md")
    return made


def available(root: Path | None = None) -> dict[str, Path]:
    """Every design in the ``designs`` folder, by the short name the commands accept."""
    folder = (root or project_root()) / "designs"
    out = {}
    for path in sorted(folder.rglob("*.py")):
        if path.name.startswith("_") or not re.search(
            r"^def design\(", path.read_text("utf-8"), re.MULTILINE
        ):
            continue
        out[_name_of(path, folder)] = path
    return out


def _split(target: str) -> tuple[str, str]:
    """The file or name, and the function after its colon. The colon of ``C:\\`` belongs to the file."""
    drive = target[:2] if re.match(r"[A-Za-z]:[\\/]", target) else ""
    where, _, function = target.removeprefix(drive).partition(":")
    return drive + where, function


def _name_of(path: Path, folder: Path) -> str:
    """``claw`` for ``claw/design.py`` or ``claw.py``. When both are there, the second keeps its ``.py``."""
    name = path.relative_to(folder).with_suffix("")
    if name.name == DEFAULT_FUNCTION and len(name.parts) > 1:
        name = name.parent
    elif (folder / name / f"{DEFAULT_FUNCTION}.py").is_file():
        name = path.relative_to(folder)
    return name.as_posix()


def project_root(start: Path | None = None) -> Path:
    """The nearest folder, here or above, that holds ``designs`` or ``team``."""
    here = (start or Path.cwd()).resolve()
    return next((f for f in (here, *here.parents) if (f / "designs").is_dir() or (f / "team").is_dir()), here)


def short_name(target: str) -> str:
    """The shortest thing to type for this design: ``roller`` for ``/home/me/robots/designs/roller.py``."""
    where, function = _split(target)
    path, root = _path_of(where), project_root()
    if path is not None and path.is_relative_to(root / "designs"):
        where = _name_of(path, root / "designs")
    elif path is not None and path.is_relative_to(root):
        where = path.relative_to(root).as_posix()
    return where if function in ("", DEFAULT_FUNCTION) else f"{where}:{function}"


def output_folder(target: str) -> Path:
    """``out/<design>`` in the project. Named after the target, so that two designs never share a folder.

    Another function of a file adds ``@function``. A design outside ``designs``, or one whose plain name
    another design there has too, gets six more characters.
    """
    where, function = _split(target)
    path, root = _path_of(where), project_root()
    home, name = root / "designs", where
    if path is not None:
        inside = next((f for f in (home, root) if path.is_relative_to(f)), path.anchor)
        name = _name_of(path, Path(inside))
    near = path is None or path.is_relative_to(root)
    folder = _plain(name if near else name.rpartition("/")[2])
    others = {_name_of(f, home) for f in home.rglob("*.py")} - {name}
    same = {_plain(o).casefold() for o in others}  # a Mac and Windows do not tell capitals from small letters
    if folder.casefold() in same or (path is not None and not path.is_relative_to(home)):
        folder += f"-{hashlib.sha256(name.encode()).hexdigest()[:6]}"
    if function and function != DEFAULT_FUNCTION:
        folder += f"@{function}"  # a mark that a plain name never has
    return root / "out" / folder


def _plain(name: str) -> str:
    """A name as one folder that every system accepts."""
    return re.sub(r"[^\w.-]+", "-", name)


def stamp(target: str) -> dict[Path, tuple[int, ...]]:
    """Which version there is now of each file that decides what a design is and what the checks say.

    Two stamps that are equal mean that nobody saved a file in between.
    """
    path, root = None, project_root()
    with contextlib.suppress(DesignError):  # a file that was deleted is a change too
        path = _path_of(_split(target)[0])
    found = [f.rglob for f in (root / "designs", root / "team", root / "seasons", Path(__file__).parent)]
    kinds = [look(kind) for kind in ("*.py", "*.yaml", "*.csv") for look in found]
    if path is not None:  # its own folder, but no deeper, because that may be somebody's home folder
        kinds += [path.parent.glob(f"{d}*.{kind}") for d in ("", "*/") for kind in ("py", "yaml", "csv")]
    out = {}
    for file in chain(*kinds):
        with contextlib.suppress(OSError):  # an editor may replace it at this moment
            now = file.stat()
            out[file] = now.st_mtime_ns, now.st_size, now.st_ino
    return out


def find_function(target: str) -> Callable[..., Any]:
    where, name = _split(target)
    path = _path_of(where)
    module = _import_file(path) if path else _import_name(where)
    name = name or DEFAULT_FUNCTION
    found = getattr(module, name, None)
    if not callable(found):
        own = [
            n for n, f in vars(module).items()
            if inspect.isfunction(f) and f.__module__ == module.__name__ and not n.startswith("_")
        ]  # fmt: skip
        raise DesignError(
            f"{where} has no function {name!r}; it has: {', '.join(own) or 'none'}. Write {where}:function, "
            f"or name the function {DEFAULT_FUNCTION}"
        )
    return found


def _path_of(where: str) -> Path | None:
    root = project_root()
    choices = [Path(where), root / where, root / "designs" / where, root / "designs" / f"{where}.py"]
    choices += [root / "designs" / where / f"{DEFAULT_FUNCTION}.py"]
    choices += [root / f"{where.replace('.', '/')}.py"]  # designs.roller, as Python writes it
    for path in choices:
        if path.suffix == ".py" and path.is_file():
            return path.resolve()
        if path.is_dir() and (path / f"{DEFAULT_FUNCTION}.py").is_file():
            return (path / f"{DEFAULT_FUNCTION}.py").resolve()
    if where.endswith(".py") or "/" in where:
        raise DesignError(f"there is no file {where}{_known(root, Path(where).stem)}")
    return None


def how_to_start(root: Path) -> str:
    """What to do in a folder without designs."""
    if (root / "designs").is_dir() or (root / "team").is_dir():
        return f"There are no designs in {root / 'designs'}. Start one with frc-cad new <name>"
    return f"{root} is not in the repository: it has no designs folder. Go to the repository first"


def _known(root: Path, wanted: str = "") -> str:
    """The end of a message about a design that is not there."""
    names = [n for n in available(root) if not n.startswith(FAULTY)] if (root / "designs").is_dir() else []
    if not names:
        return f". {how_to_start(root)}"
    near = difflib.get_close_matches(wanted, names, n=1)
    guess = f"; did you mean {near[0]}?" if near else "."
    return f"{guess} Designs here: {', '.join(names)}. frc-cad new <name> starts another"


def _import_file(path: Path) -> ModuleType:
    """Import by dotted name when the file is in a folder of the project, so designs can import each other.

    A file that stands alone is loaded by its path, because it may be called ``random.py``.
    """
    root = project_root(path.parent)
    parts = path.relative_to(root).with_suffix("").parts
    if str(root) not in sys.path:
        sys.path.append(str(root))  # last, so that a file here never hides a library
    if len(parts) > 1 and all(p.isidentifier() for p in parts):
        importlib.invalidate_caches()
        _claim(parts[0], root)
        return importlib.import_module(".".join(parts))
    return _load("design_file_" + re.sub(r"\W", "_", path.stem), path)


def _load(name: str, path: Path, folder: list[str] | None = None) -> ModuleType:
    spec = importlib.util.spec_from_file_location(name, path, submodule_search_locations=folder)
    assert spec is not None
    assert spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


def _claim(package: str, root: Path) -> None:
    """Make ``package`` mean this project's folder, and drop one that was imported from anywhere else.

    Without this, a ``designs`` that is installed or in another project could hide this one: Python takes the
    first on its path, and prefers a folder with an ``__init__.py``, wherever it is.
    """
    here = str(root / package)
    loaded = sys.modules.get(package)
    if loaded is not None and list(getattr(loaded, "__path__", ()))[:1] == [here]:
        return
    for name in [n for n in sys.modules if n == package or n.startswith(f"{package}.")]:
        del sys.modules[name]
    start = root / package / "__init__.py"
    if start.is_file():
        _load(package, start, [here])
    else:
        folder = sys.modules[package] = ModuleType(package)
        folder.__path__ = [here]


def _import_name(name: str) -> ModuleType:
    try:
        return importlib.import_module(name)
    except ModuleNotFoundError as problem:
        if problem.name and name.startswith(problem.name):
            raise DesignError(f"there is no design named {name}{_known(project_root(), name)}") from None
        raise  # the design exists, and something it imports does not


# Parameters from text ------------------------------------------------------------------------------------


def arguments(function: Callable[..., Any], settings: Mapping[str, str]) -> dict[str, Any]:
    """Turn typed text into the arguments of ``function``, following its annotations and defaults."""
    accepted = inspect.signature(function).parameters
    if wrong := set(settings) - set(accepted):
        raise DesignError(
            f"no parameter {', '.join(sorted(wrong))}; this design has: {', '.join(accepted) or 'none'}"
        )
    hints: dict[str, Any] = {}
    with contextlib.suppress(NameError, TypeError):
        hints = get_type_hints(function)
    out = {}
    for name, text in settings.items():
        default = accepted[name].default
        kind = hints.get(name, type(default) if isinstance(default, (bool, float, str)) else None)
        kinds = get_args(kind) if get_origin(kind) in (Union, UnionType) else (kind,)
        may_be_none = default is None or kind is None or NoneType in kinds
        if may_be_none and text.strip().lower() in ("none", "null"):
            out[name] = None
            continue
        kinds = [k for k in kinds if k is not NoneType]
        out[name] = _value(name, text, kinds[0] if len(kinds) == 1 and kinds[0] is not Any else None)
    return out


def _value(name: str, text: str, kind: Any) -> Any:
    """``text`` as ``kind``, or as what it looks like when ``kind`` is None. Never only something near it."""
    known = text.strip().lower()
    if get_origin(kind) is Literal:
        choices = {str(c): c for c in get_args(kind)}
        if text not in choices:
            raise DesignError(f"{name} is one of {', '.join(choices)}, not {text!r}")
        return choices[text]
    if kind is str:
        return text
    if kind in (bool, None) and known in ("true", "false"):
        return known == "true"
    if kind is bool:
        if known in ("yes", "1", "no", "0"):
            return known in ("yes", "1")
        raise DesignError(f"{name} is true or false, not {text!r}")
    if kind not in (int, float, None):
        wanted = kind.__name__ if isinstance(kind, type) else kind
        raise DesignError(f"{name} cannot be given with --set, because the design wants {wanted} there")
    m = re.fullmatch(r"([-+]?(?:\d+\.?\d*|\.\d+)(?:e[-+]?\d+)?)\s*(mm|in|\")?", known)
    if m is None and kind is None:
        return text
    if kind is int and (m is None or m[2] or not float(m[1]).is_integer()):
        more = f". For a length, write {name}: float in the design" if m and m[2] else ""
        raise DesignError(f"{name} is a whole number, not {text!r}{more}")
    if m is None:
        raise DesignError(f"{name} is a number: 400 is mm, and 16in is inches. {text!r} is neither")
    number = inch(float(m[1])) if m[2] in ("in", '"') else float(m[1])
    return int(number) if kind is int or (kind is None and re.fullmatch(r"[-+]?\d+", known)) else number
