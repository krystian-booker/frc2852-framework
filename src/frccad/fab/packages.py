"""Everything needed to make one part, in one folder.

::

    from frccad.fab import part_package, part_packages

    package = part_package(tube, Path("out/parts"), name="Left intake support", quantity=2)
    print(package.index, package.revision, package.rebuilt)

    part_packages(robot, Path("out/parts"))     # every made part of an assembly, with its count

The folder ``out/parts/INT-003`` then holds::

    INT-003.pdf             the job card: start here
    INT-003-drawing.pdf     dimensioned drawing
    INT-003-template.pdf    1:1 paper template
    INT-003-top-start.stl   one file per printed guide, turned the right way up
    INT-003.png             the finished part, and one picture per guide position
    package.json            versions, revision history, and what was not checked

``part_packages`` also writes ``READ-FIRST.pdf`` beside those folders: what the design says to whoever builds
it, such as how long to cut each chain and rope, which are bought and so have no package.

A package is written again only when the part, the team profile, the catalog or this code has changed. A
changed part gets the next revision letter, and files of the old revision are removed.

A mirrored part gets a package of its own, with ``-M`` after the id of the part it mirrors. Printed parts get
none, because there is nothing to cut: ``frc-cad export --to stl`` writes them.
"""

from __future__ import annotations

import hashlib
import json
import re
import shutil
import tempfile
from collections.abc import Sequence
from dataclasses import dataclass, field, replace
from functools import cache
from pathlib import Path
from typing import Any

import frccad
from frccad.checks.context import Context
from frccad.checks.findings import Severity, run_checks
from frccad.checks.manufacturing import hole_name
from frccad.core import geometry
from frccad.core.assembly import Assembly
from frccad.core.features import MadePart, made
from frccad.core.frames import Frame
from frccad.core.part import LOD, Origin, Part
from frccad.fab.drawings import drawing, hole_cells, stock_lines, view_frame
from frccad.fab.fixtures import MiterGuide, miter_guide
from frccad.fab.guides import DrillGuide, Setup, ShaftGuide, Style, TubeGuide
from frccad.fab.planning import drill_guides
from frccad.fab.sheets import GREY, MARGIN, Sheet, line_step, look, wrap
from frccad.fab.shop import (
    FabError,
    HoleWithoutBushingError,
    as_drilled,
    datum,
    hole_table,
    is_drilled_on_lathe,
    is_drilled_with_guide,
    refuse_to_make,
    stamp,
    tag_list,
)
from frccad.fab.steps import Step, WorkPlan, plan_work
from frccad.fab.templates import has_template, paper_template
from frccad.fab.validate import check_guides
from frccad.parts.stock import HexShaft, RectTube
from frccad.team.profile import TeamProfile, load_profile
from frccad.values import MissingDataError

MANIFEST = "package.json"
READ_FIRST = "READ-FIRST.pdf"
Tool = DrillGuide | MiterGuide


@dataclass(frozen=True, slots=True)
class PartPackage:
    """What was written, or found up to date."""

    folder: Path
    index: Path  # the job card
    revision: str
    version: str
    rebuilt: bool
    files: tuple[str, ...]
    notes: tuple[str, ...] = field(default=())  # problems and things that were not checked


class PackagesError(FabError):
    """Some parts have no package. The others were written, and are in ``packages``."""

    def __init__(self, packages: list[PartPackage], failed: dict[str, str]) -> None:
        self.packages, self.failed = packages, failed
        words = "\n".join(f"  {label}: {why}" for label, why in failed.items())
        super().__init__(f"packages written: {len(packages)}, but these parts have none:\n{words}")


def part_package(
    part: Part,
    folder: Path,
    *,
    name: str = "",
    quantity: int = 1,
    team: TeamProfile | None = None,
    style: Style = "clip_on",
    base_url: str = "",
    pictures: bool = True,
    force: bool = False,
) -> PartPackage:
    """Write the package of one part into ``folder/<part id>``, or keep it when nothing has changed.

    ``base_url`` is where the parent folder will be reachable, such as a shared drive or a web server. The
    QR code points there. Without it the code holds a path relative to that folder, which a phone can show
    but not open. ``pictures=False`` skips the rendered PNG files; the card then uses line drawings.
    """
    team = team or load_profile()
    part = _shop_part(part)
    name = name or part.name or part.description
    label = part.part_id or _slug(part.description)
    home = folder / _slug(label)
    digest = _digest(part, name, quantity, team, style, base_url, pictures)
    old = _read(home / MANIFEST)
    if not force and old.get("digest") == digest and all((home / f).exists() for f in old["files"]):
        return PartPackage(
            home, home / old["index"], old["revision"], old["version"], False, tuple(old["files"]),
            tuple(old["notes"]),
        )  # fmt: skip
    revision, history = _revision(old, part)
    folder.mkdir(parents=True, exist_ok=True)
    work = Path(tempfile.mkdtemp(prefix=".making-", dir=folder))
    try:
        writer = _Writer(part, work, label, name, revision, quantity, team, style, base_url, pictures)
        index, notes = writer.write()
        files = sorted(p.name for p in work.iterdir())
        manifest = {
            "part_id": part.part_id, "name": name, "quantity": quantity, "revision": revision,
            "version": stamp(part), "key": part.key, "digest": digest, "index": index, "files": files,
            "guides": writer.guide_facts(), "notes": notes, "history": history,
        }  # fmt: skip
        (work / MANIFEST).write_text(json.dumps(manifest, indent=2) + "\n")
        _install(work, home, old)
    finally:
        shutil.rmtree(work, ignore_errors=True)
    return PartPackage(home, home / index, revision, stamp(part), True, tuple(files), tuple(notes))


def part_packages(
    assembly: Assembly, folder: Path, *, team: TeamProfile | None = None, **options: Any
) -> list[PartPackage]:
    """A package for every different made part in an assembly, each with the number to make.

    Bought and printed parts have none. A part that fails does not stop the others: they are written first,
    and then :class:`PackagesError` says what went wrong with each part that has no package. An assembly with
    a note that starts with ``DO NOT MAKE`` gets none at all.
    """
    refuse_to_make(assembly)
    read_first(assembly, folder)
    failed: dict[str, str] = {}
    counts: dict[tuple[str, str], list[Any]] = {}
    for p in assembly.parts():
        try:
            part = made(p.part)
        except MissingDataError as missing:
            failed[p.path] = str(missing)
            continue
        if part is not None and part.origin is not Origin.PRINTED:
            part = part.as_cut()
            counts.setdefault((part.part_id, part.key), [part, 0])[1] += 1
    folders = [_clean(part.part_id or part.description) for part, _ in counts.values()]
    out = []
    for place, (part, n) in zip(folders, counts.values(), strict=True):
        try:
            if folders.count(place) > 1:
                raise FabError("different parts share this id; give each its own part_id")
            out.append(part_package(part, folder, quantity=n, team=team, **options))
        except Exception as problem:  # whatever is wrong with one part, the others go on
            old = " (an old package is still there)" if (folder / place / MANIFEST).exists() else ""
            failed[part.part_id or part.description] = f"{problem or type(problem).__name__}{old}"
    if failed:
        raise PackagesError(out, failed)
    return out


def read_first(assembly: Assembly, folder: Path) -> Path | None:
    """The notes of the design on paper, with a box to tick for each. None when it has no notes."""
    path, notes = folder / READ_FIRST, assembly.all_notes()
    if not notes:
        path.unlink(missing_ok=True)
        return None
    s = Sheet(path, f"{assembly.name}: read this first")
    s.text(MARGIN, s.top - 10, "Read this first", size=22, bold=True)
    words = f"What the design of {assembly.name} says to whoever builds it. Tick what is done or clear."
    y = s.paragraph(MARGIN, s.top - 19, words, s.right - MARGIN, size=10) - 3
    for note in map(str, notes):
        if y - line_step(10) * len(wrap(note, s.right - MARGIN - 7, 10)) < MARGIN + 3:
            s.next_page()
            y = s.top - 14
        s.box(MARGIN, y - 0.5, 3, 3)
        y = s.paragraph(MARGIN + 7, y, note, s.right - MARGIN - 7, size=10) - 2
    s.save()
    return path


def _shop_part(part: Part) -> MadePart:
    """The part to make, as it lies on the bench. A mirrored part becomes the real part of the other hand."""
    try:
        out = made(part)
    except MissingDataError as missing:
        raise FabError(f"{part.description} cannot be mirrored for the shop: {missing}") from missing
    if out is None:
        raise FabError(f"{part.description} is bought, not made, so it has no package")
    if out.origin is Origin.PRINTED:
        raise FabError(f"{part.description} is printed; write its STL file with: frc-cad export --to stl")
    return out.as_cut()


# Versions ---------------------------------------------------------------------------------------------


def _clean(text: str) -> str:
    return re.sub(r"[^A-Za-z0-9._-]+", "-", text).strip("-.")


def _slug(text: str) -> str:
    out = _clean(text)
    if not out:
        raise FabError("the part needs a part_id, such as 'INT-003'")
    return out


@cache
def _code() -> str:
    """Changes when this code, the shapes or the catalog change."""
    root = Path(frccad.__file__).parent
    digest = hashlib.sha256()
    files = [*root.glob("fab/*.py"), *root.glob("core/*.py"), *root.glob("catalog/data/*.yaml")]
    files += [*root.glob("parts/*.py"), root / "checks/manufacturing.py", root / "units.py"]
    for path in sorted(files):
        digest.update(path.read_bytes())
    return digest.hexdigest()


def _digest(part: MadePart, *settings: Any) -> str:
    shape = geometry.cache_name(part, LOD.MECHANICAL)  # changes with the file that the part's class is in
    words = [part.key, part.part_id, _code(), shape]
    words += [s.model_dump_json() if isinstance(s, TeamProfile) else repr(s) for s in settings]
    return hashlib.sha256("\n".join(words).encode()).hexdigest()[:20]


def _read(path: Path) -> dict[str, Any]:
    try:
        found = json.loads(path.read_text())
    except (OSError, ValueError):
        return {}
    wanted = {"digest", "files", "index", "revision", "version", "notes", "key", "history"}
    return found if isinstance(found, dict) and wanted <= set(found) else {}


def _revision(old: dict[str, Any], part: MadePart) -> tuple[str, list[dict[str, str]]]:
    """The same letter for the same part, and the next one after a design change."""
    history = list(old.get("history", []))
    if not old:
        return "A", [{"revision": "A", "version": stamp(part)}]
    if old["key"] == part.key:
        return old["revision"], history
    letter = next_letter(old["revision"])
    return letter, [*history, {"revision": letter, "version": stamp(part)}]


def next_letter(letter: str) -> str:
    """A, B, ... Z, AA, AB, ..."""
    head, last = letter[:-1], letter[-1]
    if last != "Z":
        return head + chr(ord(last) + 1)
    return (next_letter(head) if head else "A") + "A"


def _install(work: Path, home: Path, old: dict[str, Any]) -> None:
    """Swap in the new files. Only files listed in the old manifest are removed."""
    home.mkdir(parents=True, exist_ok=True)
    for name in old.get("files", []):
        if Path(name).name == name:
            (home / name).unlink(missing_ok=True)
    for path in sorted(work.iterdir(), key=lambda p: p.name == MANIFEST):  # the manifest goes last
        path.replace(home / path.name)


# Writing ----------------------------------------------------------------------------------------------


@dataclass
class _Writer:
    part: MadePart
    folder: Path
    label: str
    name: str
    revision: str
    quantity: int
    team: TeamProfile
    style: Style
    base_url: str
    pictures: bool
    tools: list[tuple[str, Tool]] = field(default_factory=list)
    notes: list[str] = field(default_factory=list)
    problems: list[str] = field(default_factory=list)  # reasons not to make the part yet

    @property
    def stem(self) -> str:
        return _slug(self.label)

    def write(self) -> tuple[str, list[str]]:
        """Write every file. Returns the job card's name and the notes."""
        self._check_part()
        self._make_tools()
        for n, tool in self.tools:
            tool.write_stl(self.folder / f"{self.stem}-{n}.stl")
        path = self.folder / f"{self.stem}-drawing.pdf"
        drawing(
            self.part, path, name=self.name, revision=self.revision, quantity=self.quantity, team=self.team
        )
        if has_template(self.part):
            paper_template(self.part, self.folder / f"{self.stem}-template.pdf")
        if self.pictures:
            self._render()
        plan = plan_work(self.part, self.tools, self.team)
        index = f"{self.stem}.pdf"
        _JobCard(self, plan, self.folder / index).write()
        return index, [*self.problems, *self.notes]

    def guide_facts(self) -> list[dict[str, Any]]:
        return [
            {
                "file": f"{self.stem}-{n}.stl", "material": t.material, "made_for": t.made_for,
                "description": t.description, "why": t.why,
            }
            for n, t in self.tools
        ]  # fmt: skip

    def _check_part(self) -> None:
        bench = Assembly(self.label)
        bench.add(self.part, "part", at=Frame.identity())
        report = run_checks(Context(bench, team=self.team), only=["manufacturing"])
        errors, others = [], []
        for f in report.findings():
            if f.severity is Severity.ERROR:
                errors.append(f.message)
            elif f.check == "manufacturing.drill-reach" and f.severity is Severity.UNRESOLVED:
                others.append("drill lengths are not in the catalog; see that each drill reaches through")
            elif f.severity in {Severity.WARNING, Severity.UNRESOLVED}:
                others.append(f.message)
        self.problems += _in_card_words(self.part, errors)
        self.notes += _in_card_words(self.part, others)

    def _make_tools(self) -> None:
        """Guides that pass their own checks. A guide with an error never leaves this function."""
        drills, saws = [], []
        holes = [h for h in self.part.holes if not is_drilled_on_lathe(self.part, h)]
        if any(is_drilled_with_guide(h) for h in holes):
            drills = self._drill_guides()
        if isinstance(self.part, RectTube):
            for end, cut in (("start", self.part.start_cut), ("end", self.part.end_cut)):
                if cut and cut.angle:
                    saws.append(miter_guide(self.part, end))
        names: dict[str, int] = {}
        for tool in [*self._good("drill guide", drills), *self._good("saw guide", saws)]:
            base = _tool_name(tool)
            names[base] = names.get(base, 0) + 1
            self.tools.append((base if names[base] == 1 else f"{base}-{names[base]}", tool))

    def _good(self, kind: str, tools: Sequence[Tool]) -> list[Tool]:
        """These tools, or none when one fails its checks, because guides are pinned to each other's holes."""
        if not tools:
            return []
        said: dict[str, tuple[float, str]] = {}  # the worst case of each thing there is to say
        for f in check_guides(self.part, tools, self.team).findings():
            if f.severity is Severity.ERROR:
                self.notes.append(f"No {kind}: it failed its own check {f.check}: {f.message}")
                return []
            if f.severity in {Severity.WARNING, Severity.UNRESOLVED}:
                about, size = f.message.partition(";")[0], f.measured or 0.0
                if f.check == "fixture.accuracy":
                    about = f.check  # the least accurate guide speaks for them all
                if about not in said or size > said[about][0]:
                    said[about] = (size, f"Guides: {f.message}")
        self.notes += [text for _, text in said.values()]
        return list(tools)

    def _drill_guides(self) -> list[DrillGuide]:
        """Guides for as many holes as possible. A hole that no bushing suits is marked from paper."""
        skip: list[str] = []
        style = self.style
        while True:
            try:
                return drill_guides(self.part, skip=skip, style=style, team=self.team)
            except MissingDataError as missing:
                if style == "corner" or self.part.stock().get("form") != "rectangular tube":
                    self.notes.append(f"No drill guide: {missing}")
                    return []
                style = "corner"  # it has no clamp side, so it fits a tube of any size
                self.notes.append(
                    f"The guides have no clamp screws, because one number is missing: {missing}"
                )
            except HoleWithoutBushingError as problem:
                self.notes.append(f"Not in a guide: {str(problem).partition(';')[0]}")
                skip.append(problem.tag)
            except FabError as problem:
                self.notes.append(f"No drill guide: {problem}")
                return []

    def _render(self) -> None:
        from frccad.viewer import render
        from frccad.viewer.browser import BrowserError

        try:
            scene = Assembly(self.label)
            scene.add(self.part, "part", at=view_frame(self.part).inverse())
            made = render(scene, ["iso"], self.folder, size=(1000, 620))
            made[0].replace(self.folder / f"{self.stem}.png")
            for n, tool in self.tools:
                for i in range(len(tool.setups) if isinstance(tool, DrillGuide) else 1):
                    self._render_tool(f"{n}-{i + 1}", tool, i)
        except BrowserError as problem:
            self.notes.append(f"No pictures were made: {str(problem).splitlines()[0]}")
            for left in self.folder.glob("*.png"):
                left.unlink()

    def _render_tool(self, name: str, tool: Tool, setup: int) -> None:
        from frccad.viewer import View, render

        scene, at = on_short_stock(self.part, tool, setup)
        if isinstance(tool, TubeGuide):
            side = 1.0 if tool.datum_wall == "+Y" else -1.0
        elif isinstance(tool, MiterGuide):
            side = float(tool.long_side)
        else:
            side = -1.0
        view = View(name, eye=at.direction((-0.55, 0.75 * side, 0.9)), up=at.z_axis)
        made = render(scene, [view], self.folder, size=(900, 600))
        made[0].replace(self.folder / f"{self.stem}-{name}.png")


def _in_card_words(part: MadePart, messages: list[str]) -> list[str]:
    """Findings for the job card: holes by their label, and the same trouble at many holes said once."""
    labels = {hole_name(h): r.tag for r in hole_table(part) for h in part.holes if r.is_for(part, h)}
    said: dict[str, list[str]] = {}
    for message in messages:
        text = message.removeprefix(f"{part.description}: ")
        name = next((n for n in labels if n in text), "")
        tags = said.setdefault(text.replace(name, "", 1).strip() if name else text, [])
        if name and labels[name] not in tags:
            tags.append(labels[name])
    out = []
    for text, tags in said.items():
        if not tags:
            out.append(text[:1].upper() + text[1:])
        elif len(tags) == 1:
            out.append(f"{tags[0]} {text}")
        else:
            out.append(f"{tag_list(tags)}: each {text}")
    return out


def _tool_name(tool: Tool) -> str:
    if isinstance(tool, MiterGuide):
        return f"saw-{tool.end}"
    s = tool.setups[0]
    faces = "-".join(dict.fromkeys(x.face for x in tool.setups))
    if isinstance(tool, (TubeGuide, ShaftGuide)):
        ends = "-".join(dict.fromkeys(x.end for x in tool.setups)) if s.locate == "stop" else "middle"
        return f"{faces}-{ends}"
    return faces


def on_short_stock(part: MadePart, tool: Tool, setup: int = 0, room: float = 60.0) -> tuple[Assembly, Frame]:
    """A guide on the part for a picture, with a long part cut short so that the guide is easy to see.

    Returns the assembly and where the guide is in it.
    """
    if isinstance(tool, MiterGuide):
        where, span, bushings = tool.place(part), tool.run + 60.0, ()
        end, shift = tool.end, 0.0
    else:
        s: Setup = tool.setups[setup]
        where, bushings = tool.place(part, s), tool.stations
        span, end, shift = float(getattr(tool, "span", 0.0)), s.end, s.shift
    part, low = as_drilled(part), 0.0
    if isinstance(part, (RectTube, HexShaft)):
        near, far = (
            (shift, shift + span) if end == "start" else (part.length - shift - span, part.length - shift)
        )
        low = max(0.0, near - room) if near - room > 40 else 0.0
        high = min(part.length, far + room) if part.length - far - room > 40 else part.length
        axis = next(iter(part.faces().values())).x_axis
        part = _between(part, low, high)
        where = Frame.at(-low * axis[0], -low * axis[1], -low * axis[2]) @ where
    scene = Assembly("guide")
    scene.add(part, "work", at=Frame.identity())
    scene.add(tool, "guide", at=where)
    for i, b in enumerate(bushings, 1):
        assert isinstance(tool, DrillGuide)
        scene.add(b.part, f"bushing{i}", at=where @ tool.pocket(b))
    return scene, where


def _between(part: RectTube | HexShaft, low: float, high: float) -> MadePart:
    """The stretch of a tube or shaft between two distances from its start."""
    holes = [replace(h, x=h.x - low) for h in part.holes if low < h.x < high]
    whole_start, whole_end = low == 0.0, high == part.length
    if isinstance(part, RectTube):
        return replace(part, length=high - low, holes=holes)
    return replace(
        part, length=high - low, holes=holes,
        start_turn=part.start_turn if whole_start else None,
        start_tap=part.start_tap if whole_start else None,
        end_turn=part.end_turn if whole_end else None, end_tap=part.end_tap if whole_end else None,
        grooves=tuple(replace(g, at=g.at - low) for g in part.grooves if low < g.at < high - g.width),
    )  # fmt: skip


# The job card -----------------------------------------------------------------------------------------


@dataclass
class _JobCard:
    job: _Writer
    plan: WorkPlan
    path: Path

    def write(self) -> None:
        j = self.job
        s = Sheet(self.path, f"{j.label} job card, revision {j.revision}", foot=f"Version {stamp(j.part)}")
        y = self._head(s)
        y = self._facts(s, y)
        y = self._stop(s, y)
        y = self._lists(s, y)
        y = self._safety(s, y)
        if s.page == 1 or y < s.height * 0.45:
            s.next_page()
            y = s.top - 14
        y = self._steps(s, y - 4)
        y = self._holes(s, y)
        self._inspect(s, y)
        s.save()

    # Page one

    def _head(self, s: Sheet) -> float:
        j, size = self.job, 30.0
        s.text(MARGIN, s.top - 10, j.label, size=26 if len(j.label) < 16 else 16, bold=True)
        y = s.paragraph(MARGIN, s.top - 18, j.name, s.right - MARGIN - size - 6, size=13)
        s.text(MARGIN, y - 1, f"Revision {j.revision}", size=11, bold=True)
        on = ", engraved on every guide" if j.tools else ""
        s.text(MARGIN + 28, y - 1, f"version {stamp(j.part)}{on}", size=10)
        data = f"{_slug(j.label)}/{self.path.name}"
        data = f"{j.base_url.rstrip('/')}/{data}" if j.base_url else data
        s.qr(data, s.right - size, s.top - size, size)
        words = "Scan for this card" if j.base_url else data
        s.text(s.right - 2, s.top - size - 2, words, size=6.5, align="right", color=GREY)
        low = min(y - 5, s.top - size - 5)
        s.line([(MARGIN, low), (s.right, low)], width=0.4)
        return low - 3

    def _facts(self, s: Sheet, y: float) -> float:
        """What it is made of, beside what it looks like."""
        j, wide, tall = self.job, 92.0, 62.0
        rows = [("Make", str(j.quantity)), *stock_lines(j.part)]
        extra = " Printing is extra." if self.plan.printed else ""
        rows.append(("Time", f"about {self.plan.minutes} min each. A rough estimate, not measured.{extra}"))
        at = y - 5
        for head, words in rows:
            s.text(MARGIN, at, head, size=9, color=GREY)
            at = s.paragraph(MARGIN + 23, at, words, wide - 23, size=9.5) - 1.2
        x = MARGIN + wide + 6
        picture = j.folder / f"{j.stem}.png"
        if picture.exists():
            s.image(picture, x, y - tall, s.right - x, tall)
        else:
            _sketch(s, j.part, (x, y - tall), (s.right - x, tall))
        s.text((x + s.right) / 2, y - tall - 3, "the finished part", size=8, align="center", color=GREY)
        return min(at, y - tall - 6) - 2

    def _stop(self, s: Sheet, y: float) -> float:
        """Errors from the manufacturing checks, before anybody cuts metal."""
        if not self.job.problems:
            return y
        shown = self.job.problems[:5]
        if more := len(self.job.problems) - len(shown):
            shown.append(f"... and {more} more, listed in {MANIFEST}")
        lines = [t for p in shown for t in wrap(p, s.right - MARGIN - 8, 9)]
        tall = line_step(9) * len(lines) + 10
        s.box(MARGIN, y - tall, s.right - MARGIN, tall, width=0.8)
        s.text(MARGIN + 3, y - 5.5, "Do not make this part yet", size=11, bold=True)
        at = y - 10.5
        for t in lines:
            s.text(MARGIN + 3, at, t, size=9)
            at -= line_step(9)
        return y - tall - 4

    def _lists(self, s: Sheet, y: float) -> float:
        p, j = self.plan, self.job
        half = (s.right - MARGIN - 6) / 2
        files = [f"{j.stem}-drawing.pdf: every dimension"]
        if (j.folder / f"{j.stem}-template.pdf").exists():
            files.append(f"{j.stem}-template.pdf: full-size, for marking by hand")
        left = self._list(s, MARGIN, y, half, "Tools", p.tools)
        right = self._list(s, MARGIN + half + 6, y, half, "Drills and taps", [*p.drills, *p.taps] or ["none"])
        right = self._list(s, MARGIN + half + 6, right - 2, half, "In this folder", files)
        y = min(left, right) - 2
        if p.printed:
            names = [f"{j.stem}-{t}" for t in p.printed]
            y = self._list(s, MARGIN, y, s.right - MARGIN, "Print these guides first", names) - 2
        return y

    def _list(self, s: Sheet, x: float, y: float, width: float, title: str, items: Sequence[str]) -> float:
        first = 10 + line_step(9) * len(wrap(items[0], width - 5, 9))
        if y - first < MARGIN + 3:
            s.next_page()
            y = s.top - 10
        s.text(x, y - 4.5, title, size=11, bold=True)
        y -= 10
        for item in items:
            if y - line_step(9) * len(wrap(item, width - 5, 9)) < MARGIN + 1:
                s.next_page()
                y = s.top - 14
            s.box(x, y - 0.4, 2.6, 2.6, width=0.2)
            y = s.paragraph(x + 5, y, item, width - 5, size=9) - 0.6
        return y

    def _safety(self, s: Sheet, y: float) -> float:
        lines = [wrap(t, s.right - MARGIN - 12, 9.5) for t in self.plan.safety]
        tall = sum(len(t) for t in lines) * line_step(9.5) + 11 + 0.8 * len(lines)
        if y - tall < MARGIN + 3:
            s.next_page()
            y = s.top - 14
        s.box(MARGIN, y - tall, s.right - MARGIN, tall, width=0.6)
        s.text(MARGIN + 3, y - 6, "Safety", size=11, bold=True)
        at = y - 11.5
        for t in lines:
            for i, words in enumerate(t):
                s.text(MARGIN + 3, at, "-" if i == 0 else "", size=9.5)
                s.text(MARGIN + 6, at, words, size=9.5)
                at -= line_step(9.5)
            at -= 0.8
        return y - tall - 4

    # Later pages

    def _steps(self, s: Sheet, y: float) -> float:
        s.text(MARGIN, y, "What to do", size=13, bold=True)
        y -= 7
        for n, step in enumerate(self.plan.steps, 1):
            y = self._step(s, n, step, y)
        return y

    def _step(self, s: Sheet, n: int, step: Step, y: float) -> float:
        j = self.job
        picture = j.folder / f"{j.stem}-{step.picture}.png"
        shown = bool(step.picture) and picture.exists()
        wide = s.right - MARGIN - 12 - (70 if shown else 0)
        lines = wrap(step.words, wide, 9.5)
        tall = max(6 + len(lines) * line_step(9.5), 46.0 if shown else 0.0) + 3
        if y - tall < MARGIN + 3:
            s.next_page()
            y = s.top - 14
        s.box(MARGIN, y - 3.6, 4.2, 4.2, width=0.3)
        s.text(MARGIN + 7, y - 3, f"{n}. {step.title}", size=10.5, bold=True)
        at = y - 8.2
        for words in lines:
            s.text(MARGIN + 7, at, words, size=9.5)
            at -= line_step(9.5)
        if shown:
            s.image(picture, s.right - 68, y - 45, 68, 45)
        s.line([(MARGIN, y - tall), (s.right, y - tall)], width=0.1, color=GREY)
        return y - tall - 2.5

    def _holes(self, s: Sheet, y: float) -> float:
        rows = hole_table(self.job.part)
        if not rows:
            return y
        if y - 40 < MARGIN:
            s.next_page()
            y = s.top - 14
        s.text(MARGIN, y - 4, "Holes", size=13, bold=True)
        heads, body, _ = hole_cells(rows, datum(self.job.part, rows[0].face).end)
        return s.table(MARGIN, y - 7, heads, body, [11, 13, 33, 49, 54, 33.9], size=8) - 4

    def _inspect(self, s: Sheet, y: float) -> None:
        checks = self.plan.checks
        if y - 14 - 7 * min(len(checks), 8) < MARGIN + 20:
            s.next_page()
            y = s.top - 14
        s.text(MARGIN, y - 4, "Check the finished part", size=13, bold=True)
        body = [[a, b, "", ""] for a, b in checks]
        y = s.table(MARGIN, y - 7, ["Check", "Must be", "Measured", "OK"], body, [48, 96, 36, 13.9], size=9)
        if y - 16 < MARGIN + 3:
            s.next_page()
            y = s.top - 10
        y -= 11
        for i, words in enumerate(("Made by", "Checked by", "Date")):
            x = MARGIN + i * 65
            wide = s.text(x, y, words, size=9)
            s.line([(x + wide + 2, y - 0.5), (x + 60, y - 0.5)], width=0.2)
        self._limits(s, y - 9)

    def _limits(self, s: Sheet, y: float) -> None:
        """What a mentor should know: warnings, and what the software could not check."""
        if not self.job.notes:
            return
        for i, note in enumerate(self.job.notes):
            lines = wrap(note, s.right - MARGIN - 4, 8.5)
            if y - 6 - line_step(8.5) * (len(lines) + 1) < MARGIN + 3:
                s.next_page()
                y = s.top - 14
            if i == 0:
                s.text(MARGIN, y, "For the mentor: warnings, and what was not checked", size=10.5, bold=True)
                y -= 6
            s.text(MARGIN, y, "-", size=8.5)
            for words in lines:
                s.text(MARGIN + 3, y, words, size=8.5)
                y -= line_step(8.5)
            y -= 0.8


def _sketch(s: Sheet, part: MadePart, at: tuple[float, float], room: tuple[float, float]) -> None:
    """A line drawing of the part, for when no picture could be rendered."""
    first = view_frame(part)
    eye = first.direction((0.45, -0.7, 0.6))
    view = look(part, eye, first.z_axis)
    left, low, right, high = view.limits()
    scale = min(room[0] / (right - left), room[1] / (high - low)) * 0.95
    x = at[0] + (room[0] - scale * (right + left)) / 2
    y = at[1] + (room[1] - scale * (high + low)) / 2
    s.draw(view, (x, y), scale, hidden=False, width=0.3)


__all__ = [
    "PackagesError",
    "PartPackage",
    "next_letter",
    "on_short_stock",
    "part_package",
    "part_packages",
    "read_first",
]
