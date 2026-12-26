"""``frc-cad new``: a small design that passes its checks, to change into the real one."""

from __future__ import annotations

import keyword
from pathlib import Path

from frccad.design import DEFAULT_FUNCTION, FAULTY, DesignError, project_root

START = '''"""{title}: write here what it has to do, and what you only assume."""

from frccad.core.assembly import Assembly
from frccad.core.frames import Frame
from frccad.design import Design
from frccad.generators.fastening import fasten
from frccad.parts.stock import Plate, RectTube
from frccad.units import inch


def design(length: float = inch(12)) -> Design:
    """A plate bolted on top of a tube. Bare numbers are mm; +X is forward, +Y left, and z=0 is the floor."""
    robot = Assembly("{title}")

    # The first part gets a fixed place. Every later part is joined to one that is there.
    tube = RectTube(length=length, name="{title} rail", part_id="{number}-001")
    rail = robot.add(tube, "rail", at=Frame.at(x=-length / 2, z=inch(3)))
    plate = Plate(
        thickness=inch(0.25),
        size=(inch(6), inch(3)),
        material="polycarbonate",
        name="{title} plate",
        part_id="{number}-002",
    )
    top = robot.add(plate, "plate")
    robot.mount(top["bottom"], rail["top"].shifted(x=length / 2))

    # This drills both parts and picks real screws, nuts and washers. The sleeves keep the tube from crushing.
    fasten(robot, top["top"], [rail], points=[(-inch(2), 0), (inch(2), 0)], crush="sleeve")
    return Design(robot)
'''


def start_design(name: str) -> Path:
    """Write ``designs/<name>.py`` and return its path. It never replaces a file."""
    name = name.removesuffix(".py").removeprefix("designs/")
    plain = "".join(c if c.isalnum() else "_" for c in name).strip("_").lower()
    if not name.isidentifier() or keyword.iskeyword(name) or name in (DEFAULT_FUNCTION, FAULTY.rstrip("/")):
        better = plain if plain.isidentifier() and plain != name else "climber_hook"
        raise DesignError(
            f"{name!r} cannot be the name of a design. Use letters, numbers and _, such as {better}"
        )
    root = project_root()
    folder = root / "designs"
    if not folder.is_dir() and not (root / "team").is_dir():
        raise DesignError(f"there is no designs folder in {root} or above it. Go to the repository first")
    path = folder / f"{name}.py"
    if path.exists():
        raise DesignError(f"{path} is there already. Choose another name, or change that file")
    folder.mkdir(exist_ok=True)
    title = name.replace("_", " ").strip()
    path.write_text(START.format(title=title, number=name.strip("_").upper().replace("_", "-")), "utf-8")
    return path
