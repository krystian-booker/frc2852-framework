"""Pictures of an assembly without a person at the screen.

Four functions cover the ways an agent looks at its own work::

    render(robot, ["iso", "front"], Path("out"))              # one picture per view
    contact_sheet(robot, Path("out/sheet.png"))               # several views in one picture
    travel(robot, "arm/pivot", Path("out/pivot.png"))         # one joint moving through its range
    close_up(robot, finding, Path("out/clash.png"))           # one problem, from outside and cut open

The first call starts a hidden browser, which later calls reuse. It stops when Python exits.
"""

from __future__ import annotations

import atexit
import base64
import json
import math
import threading
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Literal, TypedDict, Unpack, get_args

from frccad.checks.findings import Finding
from frccad.checks.interference import Overlap
from frccad.core.assembly import Assembly
from frccad.core.frames import Vec3
from frccad.core.part import LOD
from frccad.export.glb import write_glb, write_whole
from frccad.viewer.browser import Browser
from frccad.viewer.overlays import Overlay
from frccad.viewer.server import ViewerServer

VIEWS = ("iso", "front", "back", "left", "right", "top", "bottom", "iso_back")
Axis = Literal["x", "y", "z"]
Style = Literal["shaded", "xray", "lines"]
Extra = Literal["axes", "boxes", "interfaces", "mass"]
Pose = str | Mapping[str, float]
Source = Assembly | Path | str


@dataclass(frozen=True, slots=True)
class View:
    """A view that is not one of :data:`VIEWS`. ``eye`` points from the model towards the viewer."""

    name: str
    eye: Vec3
    up: Vec3 = (0, 0, 1)

    def __post_init__(self) -> None:
        if not any(self.eye) or not all(map(math.isfinite, (*self.eye, *self.up))):
            raise ValueError(f"view {self.name!r}: eye={self.eye}, up={self.up} is no direction to look from")


@dataclass(frozen=True, slots=True)
class Section:
    """Cut the model open at ``at`` mm along ``axis``; the middle of the visible parts when not given.

    The half nearest the viewer is removed. Set ``remove`` to choose the side yourself.
    """

    axis: Axis
    at: float | None = None
    remove: Literal["+", "-"] | None = None

    def __post_init__(self) -> None:
        _one_of("section axis", self.axis, get_args(Axis))
        _one_of("side to remove", self.remove, ("+", "-", None))
        if self.at is not None and not math.isfinite(self.at):
            raise ValueError(f"a section needs a position in mm, not {self.at}")

    @classmethod
    def parse(cls, text: str) -> Section:
        """Read ``"y"`` or ``"y=25.4"``."""
        axis, _, at = text.replace(" ", "").lower().partition("=")
        try:
            if axis in ("x", "y", "z"):
                return cls(axis, float(at) if at else None)
        except ValueError:
            pass
        raise ValueError(
            f"cannot read section {text!r}; write an axis and a position in mm, such as 'y=25.4'"
        )


class Look(TypedDict, total=False):
    """What every rendering function accepts. Name parts by path, subassembly path or ``*`` pattern."""

    size: tuple[int, int]  # pixels; for a sheet, the size of each picture in it
    pose: Pose | None  # a configuration name, or joint values; home when not given
    isolate: Sequence[str]  # show only these
    hide: Sequence[str]
    section: Section | str | None
    explode: float  # 0 is assembled; 1 doubles every part's distance from the middle
    highlight: Sequence[str]  # each entry gets its own colour, and everything else fades
    overlays: Sequence[Overlay] | None  # replaces the overlays stored in the GLB
    style: Style
    show: Sequence[Extra]
    perspective: bool  # off by default, because the scale bar is exact only without it
    dark: bool
    about: str  # more for the first line of the heading, such as the settings of the design
    lod: LOD  # MECHANICAL, or DETAILED for the maker's own CAD; only when ``source`` is an assembly


class NotShownError(ValueError):
    """``isolate`` and ``hide`` leave out what the picture is about."""


def _one_of(what: str, value: object, known: Sequence[object]) -> None:
    if value not in known:
        raise ValueError(f"no {what} {value!r}; use one of {', '.join(map(str, known))}")


def _checked(look: Look) -> Look:
    """A misspelled option would otherwise be ignored, and the picture would show something else."""
    if wrong := set(look) - set(Look.__annotations__):
        raise TypeError(f"no option {', '.join(sorted(wrong))}; use {', '.join(Look.__annotations__)}")
    _one_of("style", look.get("style", "shaded"), get_args(Style))
    for extra in look.get("show", ()):
        _one_of("extra to show", extra, get_args(Extra))
    if min(size := look.get("size", (1, 1))) < 1:
        raise ValueError(f"a picture needs a width and a height in pixels, not {size}")
    if not 0 <= look.get("explode", 0) < math.inf:
        raise ValueError(f"explode is 0 or more, not {look.get('explode')}")
    if isinstance(pose := look.get("pose"), Mapping) and (
        wrong := [j for j, v in pose.items() if not math.isfinite(v)]
    ):
        raise ValueError(f"joint {', '.join(wrong)} needs a number")
    return look


class _Studio:
    """The hidden browser, the server that feeds it, and the model it holds."""

    def __init__(self) -> None:
        self.lock = threading.RLock()
        self.server = ViewerServer()
        self.loaded = ""
        self.info: dict[str, Any] = {}
        try:
            self.browser = Browser()
            self.browser.open(self.server.url + "render.html", ready="window.frccad")
        except BaseException:
            self.close()
            raise

    def close(self) -> None:
        if browser := getattr(self, "browser", None):
            browser.close()
        self.server.close()

    def load(self, source: Source, look: Look) -> dict[str, Any]:
        _checked(look)
        if isinstance(source, Assembly):
            path = write_glb(source, self.browser.folder / "model.glb", lod=look.get("lod", LOD.MECHANICAL))
        elif "lod" in look:
            raise ValueError("lod= needs the assembly itself; a GLB file already holds one level of detail")
        elif not (path := Path(source)).is_file():
            raise FileNotFoundError(f"there is no GLB file at {path}")
        self.server.model = path.resolve()
        version = f"{self.server.model} {self.server.version()}"
        if version != self.loaded:
            self.loaded = ""
            self.info = self.browser.evaluate("frccad.load('/model.glb')")
            self.loaded = version
        return self.info

    def draw(self, tiles: list[dict[str, Any]], out: Path, size: tuple[int, int], columns: int = 1) -> Path:
        job = {"width": size[0], "height": size[1], "columns": columns, "tiles": tiles}
        data = self.browser.evaluate(f"frccad.draw({json.dumps(job)})")
        return write_whole(out, base64.b64decode(data))


_studio: _Studio | None = None
_studio_lock = threading.Lock()


def _shared_studio() -> _Studio:
    global _studio  # noqa: PLW0603 - one browser per process is the point
    with _studio_lock:
        if _studio is not None and not _studio.browser.alive:
            _stop_studio()
        if _studio is None:
            _studio = _Studio()
        return _studio


def _stop_studio() -> None:
    global _studio  # noqa: PLW0603
    if _studio is not None:
        _studio.close()
        _studio = None


@atexit.register
def stop_rendering() -> None:
    """Close the hidden browser now, rather than when Python exits."""
    with _studio_lock:
        _stop_studio()


def _tile(view: str | View, look: Look, **more: Any) -> dict[str, Any]:
    """One picture's description, as ``static/render.js`` reads it."""
    if isinstance(view, str) and view not in VIEWS:
        raise ValueError(f"no view named {view!r}; use one of {', '.join(VIEWS)}, or a View")
    section = look.get("section")
    if isinstance(section, str):
        section = Section.parse(section)
    overlays, pose = look.get("overlays"), look.get("pose")
    return {
        "view": view if isinstance(view, str) else {"name": view.name, "from": view.eye, "up": view.up},
        "pose": pose if isinstance(pose, str) else dict(pose or {}),
        "pose_name": pose if isinstance(pose, str) else "",
        "isolate": list(look.get("isolate", ())),
        "hide": list(look.get("hide", ())),
        "highlight": list(look.get("highlight", ())),
        "cut": section
        and {
            "axis": section.axis,
            "at": section.at,
            "flip": None if section.remove is None else section.remove == "-",
        },
        "explode": look.get("explode", 0.0),
        "overlays": None if overlays is None else [o.to_dict() for o in overlays],
        "style": look.get("style", "shaded"),
        "show": list(look.get("show", ())),
        "perspective": look.get("perspective", False),
        "dark": look.get("dark", False),
        "about": look.get("about", ""),
        "focus": None,
        "moving": None,
        "frame_poses": [],
        "title": None,
        "note": "",
        **more,
    }


def render(source: Source, views: Sequence[str | View], out_dir: Path, **look: Unpack[Look]) -> list[Path]:
    """Write one PNG per view, named after the view. ``source`` is an assembly or a GLB file."""
    studio = _shared_studio()
    with studio.lock:
        studio.load(source, look)
        size = look.get("size", (1200, 900))
        return [
            studio.draw([_tile(v, look)], Path(out_dir) / f"{v if isinstance(v, str) else v.name}.png", size)
            for v in views
        ]


def contact_sheet(
    source: Source,
    out: Path,
    views: Sequence[str | View] = ("iso", "front", "right", "top"),
    **look: Unpack[Look],
) -> Path:
    """Write one PNG that holds several labelled views."""
    if not views:
        raise ValueError("a contact sheet needs at least one view")
    studio = _shared_studio()
    with studio.lock:
        studio.load(source, look)
        return studio.draw([_tile(v, look) for v in views], Path(out), *_sheet_size(look, len(views)))


def _sheet_size(look: Look, tiles: int) -> tuple[tuple[int, int], int]:
    return look.get("size", (800, 600)), math.ceil(math.sqrt(tiles))


def travel(
    source: Source,
    joint: str,
    out: Path,
    *,
    steps: int = 6,
    view: str | View | None = None,
    **look: Unpack[Look],
) -> Path:
    """Write one PNG that shows a joint at evenly spaced positions, all at the same scale.

    Without a ``view`` it looks along the axis of a joint that turns, and from the side of one that slides,
    from whichever end or side shows the movement. What does not move fades, unless ``highlight`` says
    otherwise. When what moves is small, the picture shows only the space around it.
    """
    studio = _shared_studio()
    with studio.lock:
        info = studio.load(source, look)
        if joint not in info["joints"]:
            raise KeyError(f"no joint named {joint!r}; known: {', '.join(info['joints']) or 'none'}")
        limits, pose = info["joints"][joint], look.get("pose")
        if isinstance(pose, str):
            _one_of("configuration", pose, ("home", *info["configurations"]))
            base = info["configurations"].get(pose, {})
        else:
            base = dict(pose or {})
        count = max(steps, 2)
        values = [
            limits["lower"] + (limits["upper"] - limits["lower"]) * i / (count - 1) for i in range(count)
        ]
        poses = [{**_free(info, base), joint: v} for v in values]
        unit = "°" if limits["kind"] == "revolute" else " mm"
        # Tried at uneven steps, because a wheel looks the same after half a turn.
        tries = [
            {**_free(info, base), joint: limits["lower"] + (limits["upper"] - limits["lower"]) * part}
            for part in (0, 0.13, 0.37)
        ]
        view, note = _side_to_see(studio, joint, limits["kind"], tries, look, view)
        tiles = [
            _tile(view, {**look, "pose": p}, title=f"{joint} = {v:.1f}{unit}", frame_poses=poses,
                  moving=joint, note=note)
            for p, v in zip(poses, values, strict=True)
        ]  # fmt: skip
        size, _ = _sheet_size(look, count)
        return studio.draw(tiles, Path(out), size, min(count, 3))


# The views worth trying for a joint along X, Y or Z, the usual one first.
_ALONG = (("front", "back"), ("right", "left"), ("top", "bottom"))
_BESIDE = (
    ("right", "left", "top", "bottom"),
    ("front", "back", "top", "bottom"),
    ("right", "left", "front", "back"),
)
_STILL = 0.001  # the share of a picture that may change while nobody sees anything move


def _side_to_see(
    studio: _Studio,
    joint: str,
    kind: str,
    poses: list[dict[str, float]],
    look: Look,
    asked: str | View | None,
) -> tuple[str | View, str]:
    """The view that shows a joint's motion, or the one that was asked for, and what to say about it.

    It draws small pictures and counts what changes, because the axis alone does not tell what is in front.
    """
    axis = studio.browser.evaluate(f"frccad.axis({json.dumps(joint)}, {json.dumps(poses[0])})")
    nearest = max(range(3), key=lambda i: abs(axis[i]))
    sides = list((_ALONG if kind == "revolute" else _BESIDE)[nearest])
    choices = sides if asked is None else [asked, *(s for s in sides if s != asked)]
    rows = [[_tile(c, {**look, "pose": p}, frame_poses=poses, moving=joint) for p in poses] for c in choices]
    seen = studio.browser.evaluate(f"frccad.motion({json.dumps(rows)})")
    best = seen.index(max(seen))
    if seen[best] < _STILL:
        return choices[0], "what moves looks the same in every position"
    if seen[best] < 4 * seen[0]:
        return choices[0], ""
    return (choices[best], "") if asked is None else (asked, f"the {choices[best]} view shows it better")


def close_up(source: Source, problem: Finding | Overlap, out: Path, **look: Unpack[Look]) -> Path:
    """Write one PNG of a finding or an overlap: from outside, then cut open along X, Y and Z.

    The parts involved are coloured and the rest fade. A finding's own pose is used unless ``pose`` is given.
    When ``isolate`` or ``hide`` leaves all of them out, it raises :class:`NotShownError`.
    """
    studio = _shared_studio()
    with studio.lock:
        info = studio.load(source, look)
        if isinstance(problem, Overlap):
            parts, label = (problem.a, problem.b), f"{problem.depth:.2f} mm deep"
            note = f"{problem.a} and {problem.b} overlap by {problem.volume:.0f} mm³"
        else:
            parts, label, note = problem.parts, problem.severity.value, problem.message
            if problem.pose and look.get("pose") is None:
                look["pose"] = _free(info, problem.pose)
        about = [list(parts), list(look.get("isolate", ())), list(look.get("hide", ()))]
        if parts and not studio.browser.evaluate(f"frccad.shown(...{json.dumps(about)})"):
            raise NotShownError(f"{' and '.join(parts[:3])} would not be in the picture")
        look = {"highlight": parts, **look}
        focus = {"at": problem.at, "label": label, "parts": list(parts)}
        tiles = [_tile("iso", look, focus=focus, title="CLOSE-UP", note=note)]
        cuts: tuple[tuple[str, Axis, int], ...] = (("front", "x", 0), ("right", "y", 1), ("top", "z", 2))
        for view, axis, i in cuts:
            if problem.at is not None:
                cut: Look = {**look, "section": Section(axis, problem.at[i])}
                tiles.append(_tile(view, cut, focus=focus, title=f"CUT {axis.upper()}"))
        return studio.draw(tiles, Path(out), *_sheet_size(look, len(tiles)))


def _free(info: Mapping[str, Any], pose: Mapping[str, float]) -> dict[str, float]:
    """The joints that can be set. A pose also lists followers, whose values are calculated."""
    return {k: v for k, v in pose.items() if k not in info["joints"] or not info["joints"][k]["follows"]}
