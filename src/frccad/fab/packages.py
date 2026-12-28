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

``part_packages`` also writes two papers beside those folders. ``READ-FIRST.pdf`` lists every part with a
picture, and what the design says to whoever builds it, such as how long to cut each chain and rope.
``ASSEMBLY.pdf`` shows how the parts go together. The job card of a part then also says where it goes, what
goes in each hole, and which holes are drilled through another part.

A package is written again only when the part, the team profile, the catalog or this code has changed. A
changed part gets the next revision letter, and files of the old revision are removed. Packages of parts that
the design no longer has are moved to ``OLD-DO-NOT-MAKE``.

A mirrored part gets a package of its own, with ``-M`` after the id of the part it mirrors. Printed parts get
none, because there is nothing to cut: ``frc-cad export --to stl`` writes them.
"""

from __future__ import annotations

import hashlib
import itertools
import json
import math
import pickle
import re
import shutil
import tempfile
from collections import Counter
from collections.abc import Callable, Iterator, Sequence
from concurrent.futures import ProcessPoolExecutor, as_completed
from concurrent.futures.process import BrokenProcessPool
from dataclasses import dataclass, field, replace
from pathlib import Path
from typing import Any

from numpy.typing import NDArray

from frccad.checks.context import Context
from frccad.checks.findings import Severity, run_checks
from frccad.checks.manufacturing import hole_name
from frccad.core import geometry
from frccad.core.assembly import Assembly, Placed
from frccad.core.features import MadePart, made
from frccad.core.frames import Frame
from frccad.core.part import LOD, Origin, Part
from frccad.core.sources import version_of_papers
from frccad.export.bom import is_estimate
from frccad.export.reports import ToolPart
from frccad.fab.assembly_sheets import ASSEMBLY, assembly_sheets
from frccad.fab.drawings import drawing, hole_cells, stock_lines, view_frame
from frccad.fab.fits import Loop, PartUse, find_uses, part_key, tags_of
from frccad.fab.fixtures import MiterGuide, miter_guide
from frccad.fab.guides import DrillGuide, PlateGuide, Setup, ShaftGuide, Style, TubeGuide
from frccad.fab.index import Entry, Pictures, read_first
from frccad.fab.planning import (
    drill_guides,
    drilled_by,
    group_error,
    group_guides,
    not_drilled,
    shafts_error,
)
from frccad.fab.sheets import GREY, MARGIN, Sheet, line_step, look, wrap
from frccad.fab.shop import (
    FabError,
    HoleWithoutBushingError,
    as_drilled,
    code_version,
    datum,
    face_limits,
    hole_table,
    is_drilled_on_lathe,
    is_drilled_with_guide,
    place_list,
    refuse_to_make,
    stamp,
    tag_list,
)
from frccad.fab.steps import Step, WorkPlan, drilled_through, must_fit, plan_work, shop_notes
from frccad.fab.templates import has_template, paper_template
from frccad.fab.validate import NOT_DRILLED, DrillPath, check_guides
from frccad.parts.bought import BoughtPart
from frccad.parts.stock import HexShaft, RectTube
from frccad.team.profile import Accuracy, TeamProfile, load_profile
from frccad.values import MissingDataError

MANIFEST = "package.json"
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
    was: str = ""  # what the package was for until now, when its number went to a part with another name
    stop: tuple[str, ...] = ()  # why the job card says not to make the part yet


@dataclass(frozen=True, slots=True)
class OnRobot:
    """What a job card can say only when the design is known that the part is in."""

    use: PartUse
    where: NDArray[Any]  # a picture of the robot with this part in orange
    settings: str = ""  # those that somebody changed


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
    about: OnRobot | None = None,
) -> PartPackage:
    """Write the package of one part into ``folder/<part id>``, or keep it when nothing has changed.

    ``base_url`` is where the parent folder will be reachable, such as a shared drive or a web server. The
    QR code points there. Without it the code holds a path relative to that folder, which a phone can show
    but not open. ``pictures=False`` skips the rendered PNG files; the card then uses line drawings.
    ``about`` comes from :func:`part_packages`, which knows what the part is bolted to.
    """
    team = team or load_profile()
    part = _shop_part(part)
    name = name or part.name or part.description
    label = part.part_id or _slug(part.description)
    home = folder / _slug(label)
    if not home.exists() and (folder / ASIDE / home.name).exists():
        (folder / ASIDE / home.name).rename(home)
    digest = _digest(part, name, quantity, team, style, base_url, pictures, about)
    old = _read(home / MANIFEST)
    if not force and old.get("digest") == digest and all((home / f).exists() for f in old["files"]):
        return PartPackage(
            home, home / old["index"], old["revision"], old["version"], False, tuple(old["files"]),
            tuple(old["notes"]), stop=tuple(old.get("stop", ())),
        )  # fmt: skip
    revision, history = _revision(old, part)
    folder.mkdir(parents=True, exist_ok=True)
    work = Path(tempfile.mkdtemp(prefix=".making-", dir=folder))
    try:
        writer = _Writer(part, work, label, name, revision, quantity, team, style, base_url, pictures, about)
        index, notes = writer.write()
        files = sorted(p.name for p in work.iterdir())
        manifest = {
            "part_id": part.part_id, "name": name, "quantity": quantity, "revision": revision,
            "version": stamp(part), "key": part.key, "digest": digest if _may_be_kept(part) else "",
            "index": index, "files": files,
            "guides": writer.guide_facts(), "stop": writer.stop, "notes": notes, "history": history,
        }  # fmt: skip
        (work / MANIFEST).write_text(json.dumps(manifest, indent=2) + "\n", "utf-8")
        _install(work, home, old)
    finally:
        shutil.rmtree(work, ignore_errors=True)
    was = old.get("name", name)
    return PartPackage(
        home,
        home / index,
        revision,
        stamp(part),
        True,
        tuple(files),
        tuple(notes),
        "" if was == name else was,
        tuple(writer.stop),
    )


def part_packages(
    assembly: Assembly, folder: Path, *, team: TeamProfile | None = None, settings: str = "",
    workers: int = 1, told: Callable[[str], None] = lambda words: None, **options: Any,
) -> list[PartPackage]:  # fmt: skip
    """A package for every different made part in an assembly, each with the number to make.

    Bought and printed parts have none. A part that fails does not stop the others: they are written first,
    and then :class:`PackagesError` says what went wrong with each part that has no package. An assembly with
    a note that starts with ``DO NOT MAKE`` gets none at all.

    ``settings`` are those that somebody changed, for the papers. ``workers`` is the number of processes that
    share the work; a script that asks for more than one needs ``if __name__ == "__main__":``. ``told`` is
    called with a line of text whenever something is finished.
    """
    refuse_to_make(assembly)
    ctx = Context(assembly, team=team)
    jobs, failed, without = _jobs(ctx, folder, settings)
    places = [_clean(j.part.part_id or j.part.description) for j in jobs]
    cards = []

    def refuse(part: MadePart, why: str) -> None:
        old = (
            " (an old package is still there)" if (folder / _clean(_label(part)) / MANIFEST).exists() else ""
        )
        failed[_label(part)] = f"{why}{old}"

    for j, place in zip(jobs, places, strict=True):
        if j.part.origin is Origin.PRINTED:
            continue
        if places.count(place) > 1:
            refuse(j.part, "different parts share this id; give each its own part_id")
            continue
        given = {"quantity": j.quantity, "team": team, "about": j.about, **options}
        cards.append((j.part, folder, given))
    out: list[PartPackage] = []
    results = _share(cards, workers, told)
    next(results)  # the other processes have started
    try:
        sheets = assembly_sheets(ctx, folder, settings=settings)
    except Exception as problem:
        sheets = None
        (folder / ASSEMBLY).unlink(missing_ok=True)
        failed[ASSEMBLY] = f"{problem or type(problem).__name__}"
    told(ASSEMBLY if sheets else f"no {ASSEMBLY}")
    for (part, _, _), result in zip(cards, results, strict=True):
        if isinstance(result, PartPackage):
            out.append(result)
        else:
            refuse(part, result)
    if old := _set_aside(
        folder, {_clean(_label(j.part)) for j in jobs if j.part.origin is not Origin.PRINTED}
    ):
        told(f"moved to {ASIDE}, because the design no longer has these parts: {', '.join(old)}")
    entries = [
        Entry(j.part, j.quantity, j.about.use if j.about else None, j.picture)
        for j in jobs if _label(j.part) not in failed
    ]  # fmt: skip
    not_yet = {p.folder.name: f"its job card says why. {p.stop[0]}" for p in out if p.stop}
    not_yet |= without | {name: why for name, why in failed.items() if name != ASSEMBLY}
    read_first(assembly, folder, entries, settings=settings, sheets=sheets is not None, without=not_yet)
    if failed:
        raise PackagesError(out, failed)
    return out


@dataclass(slots=True)
class _Job:
    part: MadePart
    quantity: int = 0
    placed: list[Placed] = field(default_factory=list)
    about: OnRobot | None = None
    picture: NDArray[Any] | None = None


def _label(part: MadePart) -> str:
    return part.part_id or part.description


def _jobs(ctx: Context, folder: Path, settings: str) -> tuple[list[_Job], dict[str, str], dict[str, str]]:
    """What to make, what is wrong with the rest, and which parts are only an estimate, each with why."""
    failed: dict[str, str] = {}
    without: dict[str, str] = {}
    jobs: dict[tuple[str, str], _Job] = {}
    for p in ctx.assembly.parts():
        try:
            part = made(p.part)
            if part is None:
                continue
            part = part.as_cut()
        except MissingDataError as missing:
            failed[p.path] = str(missing)
            continue
        if is_estimate(part):
            without[_label(part)] = f"{part.name or part.description}. {ESTIMATE}"
            _forget(folder / _clean(_label(part)))
            continue
        job = jobs.setdefault((part.part_id, part.key), _Job(part))
        job.quantity += 1
        job.placed.append(p)
    try:
        uses, pictures = find_uses(ctx), Pictures(ctx)
        for job in jobs.values():
            job.picture = pictures.alone(job.placed[0])
            if use := uses.get(part_key(job.part)):
                job.about = OnRobot(use, pictures.where(job.placed), settings)
    except Exception as problem:  # the cards are still worth having
        failed["where each part goes"] = f"{problem or type(problem).__name__}"
    return list(jobs.values()), failed, without


ASIDE = "OLD-DO-NOT-MAKE"
ESTIMATE = "Its size is an estimate, so it has no job card. Settle the size in the design first"


def _set_aside(folder: Path, wanted: set[str]) -> list[str]:
    """Move the packages of parts that the design no longer has, so that nobody makes them.

    They are kept, because a part that comes back goes on with its next revision letter.
    """
    old = [f for f in folder.iterdir() if (f / MANIFEST).is_file() and f.name not in wanted]
    for home in old:
        (folder / ASIDE).mkdir(exist_ok=True)
        names = (home.name + "-old" * n for n in itertools.count())  # nothing there is ever written over
        home.rename(next(to for name in names if not (to := folder / ASIDE / name).exists()))
    return sorted(home.name for home in old)


def _forget(home: Path) -> None:
    """Remove the package of a part that nobody should make now."""
    for name in _read(home / MANIFEST).get("files", []):
        if Path(name).name == name:
            (home / name).unlink(missing_ok=True)
    (home / MANIFEST).unlink(missing_ok=True)
    if home.is_dir() and not any(home.iterdir()):
        home.rmdir()


Card = tuple[MadePart, Path, dict[str, Any]]


def _share(cards: Sequence[Card], workers: int, told: Callable[[str], None]) -> Iterator[Any]:
    """The package of each card, or in words why there is none, in order. First None, once work has begun."""
    done = 0

    def tell(card: Card) -> None:
        nonlocal done
        done += 1
        told(f"{done} of {len(cards)}: {_label(card[0])}")

    found: dict[int, PartPackage | str | None] = {}
    if min(workers, len(cards)) > 1:
        with ProcessPoolExecutor(min(workers, len(cards))) as pool:
            waiting = {}
            for i, card in enumerate(cards):
                try:
                    waiting[pool.submit(_make, pickle.dumps(card))] = i
                except (pickle.PicklingError, AttributeError, TypeError):
                    continue  # a class that another process cannot look up: its card is made here
            yield None
            for future in as_completed(waiting):
                i = waiting[future]
                try:
                    found[i] = future.result()
                except BrokenProcessPool:  # that process is gone, so the card is made here
                    continue
                if found[i] is not None:
                    tell(cards[i])
    else:
        yield None
    for i, card in enumerate(cards):
        if found.get(i) is None:
            found[i] = _try(card)
            tell(card)
        yield found[i]


def _make(data: bytes) -> PartPackage | str | None:
    """In another process. None when the part's class cannot be found from there."""
    try:
        card = pickle.loads(data)
    except (ImportError, AttributeError):
        return None
    return _try(card)


def _try(card: Card) -> PartPackage | str:
    part, folder, given = card
    try:
        return part_package(part, folder, **given)
    except Exception as problem:  # whatever is wrong with one part, the others go on
        return f"{problem or type(problem).__name__}"


def _later(part: MadePart, use: PartUse | None, team: TeamProfile) -> list[str]:
    """The holes that are drilled through another part."""
    later = {t for x in drilled_through(part, use, team) for t in x.later}
    return [r.tag for r in hole_table(part) if r.tag in later]


def _plan_guides(
    part: MadePart, use: PartUse | None, team: TeamProfile, style: Style = "clip_on"
) -> tuple[list[DrillGuide], list[str]]:
    """Guides for as many holes as possible, and notes. A hole that no bushing suits is marked from paper."""
    if not any(is_drilled_with_guide(h) and not is_drilled_on_lathe(part, h) for h in part.holes):
        return [], []
    skip = _later(part, use, team)
    guides, notes = _edge_guides(part, skip, team, style)
    if use is None or part.stock().get("form") != "sheet":
        return guides, notes
    # A bolt pattern that must fit bought threads, and that no guide from the edges drills in one go.
    far, near = list[list[str]](), list[str]()
    for room, tags, _, _ in must_fit(part, use):
        if group_error(part, guides, tags, team) > max(room, team.accuracy[Accuracy.GUIDE].value):
            far.append(tags)
        else:
            near += tags
    groups = _together(part, use, guides, far, skip, team)
    # A guide with a LINE takes no hole out of a pattern that is fine.
    leave = set(near).difference(*(g.tags for g in groups))
    by_line = _by_line(part, groups, [*skip, *leave], team)
    if by_line:
        made = [t for g in by_line for s in g.setups for t, _ in drilled_by(part, g, s)]
        guides, notes = _edge_guides(part, [*skip, *made], team, style)
    return [*guides, *by_line], notes


@dataclass(frozen=True, slots=True)
class _Group:
    """Holes that one guide with a LINE drills. ``pin`` is a hole of another group that it is put on."""

    tags: frozenset[str]
    pin: str = ""


def _by_line(
    part: MadePart, groups: Sequence[_Group], skip: Sequence[str], team: TeamProfile
) -> list[PlateGuide]:  # fmt: skip
    return group_guides(
        part, [sorted(g.tags) for g in groups], pins=[g.pin for g in groups], skip=skip, team=team
    )


def _together(
    part: MadePart, use: PartUse, guides: Sequence[DrillGuide], far: Sequence[list[str]], skip: list[str],
    team: TeamProfile,
) -> list[_Group]:  # fmt: skip
    """What each guide with a LINE drills: the groups ``far`` from every edge, and what must fit beside them.

    That is the posts of a gearbox's outer plate, which has a bearing for the same shaft, and the other shaft
    of a belt or a chain. Each joins a group where one guide can still be made. A row of rollers that is
    longer than one guide gets more of them, each put on the last hole of the one before it.
    """
    rows, groups = hole_table(part), [_Group(frozenset(tags)) for tags in far]
    places = [{tag for tag, _ in drilled_by(part, g, s)} for g in guides for s in g.setups]
    placed = set[str]().union(*places)
    posts = {holes: held for t in use.plan for holes, (_, held) in zip(t.groups, t.outer, strict=False)}

    def joined(more: Sequence[int]) -> tuple[_Group, list[PlateGuide]]:
        whole = frozenset(tags_of(part, rows, more))
        new = _Group(whole.union(*(g.tags for g in groups if g.tags & whole)))
        return new, _by_line(part, [new], skip, team)

    def keep(new: _Group) -> None:
        groups[:] = [*(g for g in groups if not g.tags & new.tags), new]

    for holes, held in posts.items():
        if any(g.tags & set(tags_of(part, rows, holes)) for g in groups):
            whole, guide = joined([*holes, *held])
            if guide:
                keep(whole)
    apart = list[tuple[Loop, frozenset[str], frozenset[str]]]()
    # The longest first: one guide holds only its two shafts, and a short one can start from either.
    long = sorted((x for x in use.loops if x.needs and len(x.shafts) == 2), key=lambda x: -_length(part, x))
    for loop in long:
        a, b = (frozenset(tags_of(part, rows, s)) for s in loop.shafts)
        if any(place >= a | b for place in [*places, *(g.tags for g in groups)]):
            continue
        both = [i for s in loop.shafts for i in s]
        for more in ([*both, *(i for s in loop.shafts for i in posts.get(s, ()))], both):
            whole, guide = joined(more)
            # Guides from the edges stay, unless this one makes the belt or the chain right.
            if guide and (
                not placed >= a | b or shafts_error(part, guide, a, b, team) <= min(loop.low, loop.high)
            ):
                keep(whole)
                break
        else:
            apart.append((loop, a, b))
    for loop, a, b in apart:
        planned = [*guides, *_by_line(part, groups, skip, team)]  # a hole in both is drilled with the second
        if shafts_error(part, planned, a, b, team) > min(loop.low, loop.high):
            groups = _pinned(part, groups, loop, (a, b), skip, team)
    return groups


def _length(part: MadePart, loop: Loop) -> float:
    """Between the middles of the holes for its two shafts, in mm."""
    spots = [[(part.holes[i].x, part.holes[i].y) for i in shaft] for shaft in loop.shafts]
    return math.dist(*([sum(v) / len(v) for v in zip(*s, strict=True)] for s in spots))


def _pinned(
    part: MadePart, groups: list[_Group], loop: Loop, shafts: tuple[frozenset[str], frozenset[str]],
    skip: Sequence[str], team: TeamProfile,
) -> list[_Group]:  # fmt: skip
    """The groups, with that of one shaft put on the hole of the other, where this makes a loop fit.

    A group that is too large for that gets a small guide before it, for the hole of its shaft alone.
    """
    a, b = shafts
    for alone in (False, True):
        for first, second in ((a, b), (b, a)):
            there = next((g for g in groups if g.tags >= second), _Group(second))
            if len(first) > 1 or there.pin or there.tags & first or (alone and len(second) > 1):
                continue
            rest, pinned = [g for g in groups if g is not there], [replace(there, pin=min(first))]
            if alone:
                pinned = [_Group(second, min(first)), _Group(there.tags - second, min(second))]
            found = _in_turn([*rest, *pinned])
            made = _by_line(part, found, skip, team)
            if len(made) == len(rest) + len(pinned) and (
                shafts_error(part, made, a, b, team) <= min(loop.low, loop.high)
            ):
                return found
    return groups


def _in_turn(groups: Sequence[_Group]) -> list[_Group]:
    """Each group after the one that its pin is in. Those that wait for each other are left out."""
    out, left = list[_Group](), list(groups)
    while ready := [g for g in left if not g.pin or any(g.pin in o.tags for o in out)]:
        out += ready
        left = [g for g in left if g not in ready]
    return out


def _edge_guides(
    part: MadePart, skip: list[str], team: TeamProfile, style: Style
) -> tuple[list[DrillGuide], list[str]]:
    """The guides that are pushed against an end or an edge, or pinned to the holes of one that was."""
    notes, skip = list[str](), list(skip)
    while True:
        try:
            return drill_guides(part, skip=skip, style=style, team=team), notes
        except MissingDataError as missing:
            if style == "corner" or part.stock().get("form") != "rectangular tube":
                return [], [*notes, f"No drill guide: {missing}"]
            style = "corner"  # it has no clamp side, so it fits a tube of any size
            notes.append(f"The guides have no clamp screws, because one number is missing: {missing}")
        except HoleWithoutBushingError as problem:
            notes.append(f"Not in a guide: {str(problem).partition(';')[0]}")
            skip.append(problem.tag)
        except FabError as problem:
            return [], [*notes, f"No drill guide: {problem}"]


def guide_tools(assembly: Assembly, *, team: TeamProfile | None = None) -> list[ToolPart]:
    """What to buy for the printed drill guides of a design: bushings, clamp screws and nuts.

    The number of each is the most that one guide holds, because they can move on to the next guide.
    """
    team, parts, seen = team or load_profile(), dict[str, BoughtPart](), set[str]()
    most, total = Counter[str](), Counter[str]()
    try:
        uses = find_uses(Context(assembly, team=team))
    except Exception:  # then the guides get every hole, also those that are drilled through another part
        uses = {}
    for p in assembly.parts():
        try:
            part = made(p.part)
            part = part and part.as_cut()
        except MissingDataError:
            continue  # `package` says why it has no card
        if part is None or part.key in seen or part.origin is Origin.PRINTED or is_estimate(part):
            continue
        seen.add(part.key)
        for guide in _plan_guides(part, uses.get(part_key(part)), team)[0]:
            fittings = guide.fittings()
            parts |= {p.key: p for p in fittings}
            held = Counter(p.key for p in fittings)
            most, total = most | held, total + held
    note = (
        "for the printed drill guides, not for the robot. No guide holds more than {}, so use the same ones "
    )
    note += "in the next guide. All the guides together hold {}"
    return [ToolPart(parts[key], n, note.format(n, total[key])) for key, n in most.items()]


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
    if is_estimate(out):
        raise FabError(f"{out.name or out.description}. {ESTIMATE}")
    return out.as_cut()


# Versions ---------------------------------------------------------------------------------------------


def _clean(text: str) -> str:
    return re.sub(r"[^A-Za-z0-9._-]+", "-", text).strip("-.")


def _slug(text: str) -> str:
    out = _clean(text)
    if not out:
        raise FabError("the part needs a part_id, such as 'INT-003'")
    return out


def _may_be_kept(part: MadePart) -> bool:
    """Not when somebody saved some of the code or the data while the package was written."""
    return version_of_papers().holds() and geometry.version_for(part).holds()


def _digest(part: MadePart, *settings: Any) -> str:
    shape = geometry.cache_name(part, LOD.MECHANICAL)  # changes with the files that the part's class uses
    words = [part.key, part.part_id, part.color, code_version(), shape, *shop_notes(part)]
    for s in settings:
        if isinstance(s, OnRobot):
            words += [repr(s.use), s.settings, hashlib.sha256(s.where.tobytes()).hexdigest()]
        else:
            words.append(s.model_dump_json() if isinstance(s, TeamProfile) else repr(s))
    return hashlib.sha256("\n".join(words).encode()).hexdigest()[:20]


def _read(path: Path) -> dict[str, Any]:
    try:
        found = json.loads(path.read_text("utf-8"))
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
    about: OnRobot | None = None
    tools: list[tuple[str, Tool]] = field(default_factory=list)
    notes: list[str] = field(default_factory=list)
    problems: list[str] = field(default_factory=list)  # errors from the manufacturing checks
    stop: list[str] = field(default_factory=list)  # every reason not to make the part yet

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
            self.part, path, name=self.name, revision=self.revision, quantity=self.quantity, team=self.team,
            use=self.use,
        )  # fmt: skip
        if has_template(self.part):
            paper_template(self.part, self.folder / f"{self.stem}-template.pdf")
        if self.pictures:
            self._render()
        plan = plan_work(self.part, self.tools, self.team, self.use)
        self.stop = [*plan.stop, *self.problems]
        index = f"{self.stem}.pdf"
        _JobCard(self, plan, self.folder / index).write()
        return index, [*self.problems, *self.notes]

    @property
    def use(self) -> PartUse | None:
        return self.about.use if self.about else None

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
        if self.later:
            self.notes.append(
                f"{tag_list(self.later)}: a guide is not good enough for these, so the card says to drill "
                "them through the part that is bolted on there"
            )

    def _make_tools(self) -> None:
        """Guides that pass their own checks. A guide with an error never leaves this function."""
        saws: list[MiterGuide] = []
        drills, notes = _plan_guides(self.part, self.use, self.team, self.style)
        self.notes += notes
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
        """These tools without those that fail their checks.

        Guides are pinned to each other's holes, so one that fails takes the others along. Only a guide that
        is put on a hole of its own, and turned to a line, has nothing to do with the rest.
        """
        if not tools:
            return []
        said: dict[str, tuple[float, str]] = {}  # the worst case of each thing there is to say
        for f in check_guides(self.part, tools, self.team).findings():
            if f.severity is Severity.ERROR:
                self.notes.append(f"No {kind}: it failed its own check {f.check}: {f.message}")
                bad = tools[int(re.findall(r"guide(\d+)_", f.parts[0])[0]) - 1]
                alone = _is_alone(bad)
                return self._good(kind, [t for t in tools if t is not bad and (alone or _is_alone(t))])
            if f.message.startswith(NOT_DRILLED) and self.later:
                left = [
                    p for p in not_drilled(self.part, _drilled(self.part, tools)) if p[0] not in self.later
                ]
                if left:
                    self.notes.append(f"Guides: {NOT_DRILLED} {place_list(left)}")
            elif f.severity in {Severity.WARNING, Severity.UNRESOLVED}:
                about, size = f.message.partition(";")[0], f.measured or 0.0
                if f.check == "fixture.accuracy":
                    about = f.check  # the least accurate guide speaks for them all
                if about not in said or size > said[about][0]:
                    said[about] = (size, f"Guides: {f.message}")
        self.notes += [text for _, text in said.values()]
        return list(tools)

    @property
    def later(self) -> list[str]:
        return _later(self.part, self.use, self.team)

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


def _drilled(part: MadePart, tools: Sequence[Tool]) -> set[tuple[str, str]]:
    return {d for g in tools if isinstance(g, DrillGuide) for s in g.setups for d in drilled_by(part, g, s)}


def _is_alone(tool: Tool) -> bool:
    return isinstance(tool, DrillGuide) and tool.setups[0].locate == "hole"


def _tool_name(tool: Tool) -> str:
    if isinstance(tool, MiterGuide):
        return f"saw-{tool.end}"
    s = tool.setups[0]
    faces = "-".join(dict.fromkeys(x.face for x in tool.setups))
    if _is_alone(tool):
        return f"{faces}-line"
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
    if isinstance(tool, PlateGuide) and tool.line is not None:  # the line that the student draws
        limits = face_limits(part, tool.setups[0].face)
        start = [tool.corner[0], tool.corner[1]]
        start[1 - tool.line], far = limits[1 - tool.line]
        way = (0.0, 1.0, 0.0) if tool.line == 0 else (1.0, 0.0, 0.0)
        drawn = DrillPath(diameter=1.5, length=far - start[1 - tool.line])
        scene.add(drawn, "line", at=where @ Frame.looking((start[0], start[1], 0.0), way))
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
        built = f". Built with {j.about.settings}" if j.about and j.about.settings else ""
        title = f"{j.label} job card, revision {j.revision}"
        s = Sheet(self.path, title, foot=f"Version {stamp(j.part)}{built}")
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
        """What it is made of, beside what it looks like and where it goes."""
        j, wide = self.job, 92.0
        tall = 44.0 if j.about else 62.0
        rows = [("Make", str(j.quantity)), *stock_lines(j.part)]
        if j.about:
            rows.insert(1, ("Place", _places(j.about.use.places)))
            rows += [("Built with", j.about.settings)] if j.about.settings else []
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
        words = "the finished part"
        if j.use and j.use.marked:
            words += ", without the holes for the hub screws"
        s.text((x + s.right) / 2, y - tall - 3, words, size=8, align="center", color=GREY)
        low = y - tall - 6
        if j.about:
            h, w = j.about.where.shape[:2]
            high = (s.right - x) * h / w
            s.pixels(j.about.where, x, low - high, s.right - x, high)
            words = "in orange: where it goes, seen from the front left"
            s.text((x + s.right) / 2, low - high - 3, words, size=8, align="center", color=GREY)
            low -= high + 6
        return min(at, low) - 2

    def _stop(self, s: Sheet, y: float) -> float:
        """Holes that nothing here can place, and errors from the manufacturing checks, before any cut."""
        if not (problems := self.job.stop):
            return y
        shown = problems[:5]
        if more := len(problems) - len(shown):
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
        if p.said:
            y = (
                self._list(s, MARGIN, y, s.right - MARGIN, "What the designer says about this part", p.said)
                - 2
            )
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
        part, use = self.job.part, self.job.use
        heads, body, _ = hole_cells(
            rows, datum(part, rows[0].face).end, use.by_label(part, rows) if use else None
        )
        return s.table(MARGIN, y - 7, heads, body, [11, 12, 32, 37, 44, 57.9], size=8) - 4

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


def _places(paths: Sequence[str]) -> str:
    """Where the copies go: ``left rail`` or ``arm: right plate``."""
    names = [p.replace("_", " ").replace("/", ": ") for p in paths]
    return ", ".join(names if len(names) < 7 else [*names[:5], f"and {len(names) - 5} more"])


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
    "OnRobot",
    "PackagesError",
    "PartPackage",
    "next_letter",
    "on_short_stock",
    "part_package",
    "part_packages",
    "read_first",
]
