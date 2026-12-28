"""ASSEMBLY.pdf: how the parts go together, step by step, with pictures.

::

    from frccad.fab.assembly_sheets import assembly_sheets

    assembly_sheets(Context(robot), Path("out/parts"))

Each subassembly that is built apart gets its own pages, and the whole comes last. The first page shows what
it looks like when it is done, what to collect, and what the design says about it. Then each step shows the
new parts in orange, with their shop numbers, moved out along the way that they go in.

The order comes from :mod:`frccad.fab.order`, which takes the design apart. So it is an order that works on
paper, for rigid parts that move in straight lines. Nobody has tried it with their hands.
"""

from __future__ import annotations

import dataclasses
import hashlib
from collections import Counter
from collections.abc import Iterable, Iterator, Sequence
from pathlib import Path
from typing import Any

import numpy as np
from numpy.typing import NDArray

from frccad.checks.context import Context
from frccad.checks.fastening import _Fastener
from frccad.core import geometry
from frccad.core.assembly import Assembly, Placed
from frccad.core.frames import Vec3
from frccad.core.part import LOD
from frccad.core.sources import version_of_papers
from frccad.export.bom import hub_screws
from frccad.export.step import shop_number
from frccad.fab.assembly_words import LABEL, Book, Chapter, Step, hub_of, is_block
from frccad.fab.fits import whole
from frccad.fab.order import PRESSED_IN, Move, between, on_shaft
from frccad.fab.pictures import NEW, OLD, SCREW, Item, Picture, View, draw, fit, look_at
from frccad.fab.sheets import GREY, MARGIN, Sheet, has_mark, line_step, spread, text_width, wrap
from frccad.fab.shop import code_version
from frccad.parts.fasteners import HARDWARE

ASSEMBLY = "ASSEMBLY.pdf"
DOTS = 7.0  # pixels for each mm of paper: about 180 for each inch
SIDE = LABEL + 3  # mm beside a picture, for the numbers
EYES: tuple[Vec3, ...] = (
    (1, 1, 0.75), (1, -1, 0.75), (-1, 1, 0.75), (-1, -1, 0.75),
    (1, 1, -0.75), (1, -1, -0.75), (-1, 1, -0.75), (-1, -1, -0.75),
)  # fmt: skip


def assembly_sheets(ctx: Context, folder: Path, *, settings: str = "") -> Path | None:
    """Write the sheets of a design, or keep them when nothing has changed.

    None when there is nothing to put together. ``settings`` are those that somebody changed.
    """
    path, mark = folder / ASSEMBLY, _mark(ctx, settings)
    if has_mark(path, mark):
        return path
    book = Book(ctx)
    if not book.orders:
        path.unlink(missing_ok=True)
        return None
    foot = f"Built with {settings}" if settings else ""
    s = Sheet(path, f"{book.root.name}: how it goes together", landscape=True, foot=foot, mark=mark)
    for i, (order, alike) in enumerate(book.orders):
        if i:
            s.next_page("")
        book.first_page |= dict.fromkeys(alike, s.page)
        _Pages(Chapter(book, order, alike), s).write()
    if not version_of_papers().holds():
        s.pdf.setSubject("")  # somebody has saved some of the code since, so this one is not kept
    s.save()
    return path


def _mark(ctx: Context, settings: str) -> str:
    """Changes when a part, its number, its place, what it is mounted on, a note or this code changes."""
    words = [code_version(), settings, repr(ctx.team), *map(str, ctx.assembly.all_notes())]
    words += _told(ctx.assembly)
    for p in ctx.parts:
        words += [p.path, geometry.cache_name(p.part, LOD.MECHANICAL), repr(sorted(p.tags))]
        # Every field: some are not in the key of a part because they do not change it, such as threadlocker.
        words += [repr([(f.name, getattr(p.part, f.name)) for f in dataclasses.fields(p.part)])]
        words += [shop_number(p.part), repr(p.frame.rounded(4)), on_shaft(p) or ""]
    return hashlib.sha256("\n".join(words).encode()).hexdigest()


def _told(assembly: Assembly) -> Iterator[str]:
    """What the assemblies say beside their parts: their names, and what is mounted on what."""
    yield assembly.name
    yield repr(assembly.exposed)
    for join in assembly.joins:
        yield repr((join, *(f.rounded(4) for f in (join.moving.local, join.fixed.local, join.link))))
    for node in assembly.nodes.values():
        if isinstance(node.item, Assembly):
            yield from _told(node.item)


class _Pages:
    """The pages of one subassembly."""

    def __init__(self, chapter: Chapter, sheet: Sheet) -> None:
        self.chapter, self.sheet = chapter, sheet
        self.book, self.order, self.steps = chapter.book, chapter.order, chapter.steps

    def _corners(self, p: Placed) -> NDArray[Any]:
        mesh = self.book.study.scene.mesh(p)
        return p.frame.points(mesh.vertices)[mesh.faces]

    def write(self) -> None:
        s = self.sheet
        self._first_page()
        wide, tall = (s.right - MARGIN - 6) / 2, (s.top - 10 - MARGIN - 4) / 2
        eye = EYES[0]
        for i, step in enumerate(self.steps):
            if i % 4 == 0:
                last = min(i + 4, len(self.steps))
                title = self.book.title(self.order)
                which = f"step {last}" if last == i + 1 else f"steps {i + 1} to {last}"
                s.next_page(f"{title[:1].upper()}{title[1:]}: {which}")
            x = MARGIN + (i % 2) * (wide + 6)
            y = s.top - 9 - (i % 4 // 2) * (tall + 3)
            eye = self._step(step, (x, y), (wide, tall), eye)

    # The first page

    def _first_page(self) -> None:
        s, book = self.sheet, self.book
        title = book.title(self.order)
        s.text(MARGIN, s.top - 7, title[:1].upper() + title[1:], size=20, bold=True)
        y = s.top - 13
        if len(self.chapter.alike) > 1:
            y = s.paragraph(
                MARGIN,
                y,
                f"Build {len(self.chapter.alike)} of these: {', '.join(self.chapter.alike)}.",
                150,
                size=10,
            )
        wide = 150.0
        parts = [p for m in self.chapter.moves for p in m.parts]
        corners = [self._corners(p) for p in parts]
        hardware = [self._corners(p) for f in self.order.fasteners for p in self._all_of(f)]
        tall = min(112.0, _height([*corners, *hardware], EYES[0], wide - 2 * SIDE) + 12)
        view = fit([*corners, *hardware], EYES[0], _pixels(wide, tall), sides=SIDE / wide)
        items = [Item(c, OLD) for c in corners] + [Item(c, SCREW) for c in hardware]
        picture = draw(items, view)
        labels: dict[str, list[list[int]]] = {}
        at = 0
        for m in self.chapter.moves:
            labels.setdefault(book.label(m), []).append(list(range(at, at + len(m.parts))))
            at += len(m.parts)
        self._picture(picture, (MARGIN, y - tall), (wide, tall), labels, most=1)
        s.text(MARGIN, y - tall - 3, f"Finished. {_seen_from(EYES[0])}.", size=8, color=GREY)
        words = (
            "Start all the screws of a step before you tighten any. "
            "The software found this order, and nobody has tried it. If yours is better, tell the designer."
        )
        s.text(MARGIN, MARGIN + 0.5, words, size=8, color=GREY)
        x = MARGIN + wide + 6
        self._collect(x, s.top - 3, s.right - x)
        self._read(y - tall - 9, wide)

    def _all_of(self, f: _Fastener) -> list[Placed]:
        """A fastener with its nut and washers. Rivet nuts, and washers between parts, went in before it."""
        own = f.own - {p.path for p in between(f)}
        parts = [p for p in self.book.study.parts if p.path in own and not isinstance(p.part, PRESSED_IN)]
        return [f.placed, *parts]

    def _collect(self, x: float, y: float, width: float) -> None:
        """What to have on the bench: pieces by number, and the hardware."""
        s, book = self.sheet, self.book
        moves = [part for m in self.chapter.moves for part in (m, *(cap.parts[0] for cap in m.first))]
        moves = [m for m in moves if isinstance(m, Placed) or not isinstance(m.parts[0].part, HARDWARE)]
        pieces = Counter((book.label(m), book.name(m)) for m in moves)
        numbers = {shop_number(whole(p.part)) for m in self.chapter.moves for p in m.parts}
        rows = sorted(pieces.items(), key=lambda r: (r[0][0] not in numbers, r[0]))
        body = [["" if name.startswith(label) else label, name, str(n)] for (label, name), n in rows]
        heads = ["Label", "Collect these", "How many"]
        y = s.table(x, y, heads, body, [24, width - 40, 16], size=8) - 4
        small = self._hardware()
        if small:
            body = [[name, str(n)] for name, n in sorted(small.items())]
            s.table(x, y, ["Screws, rivets, nuts and washers", "How many"], body, [width - 16, 16], size=8)

    def _hardware(self) -> Counter[str]:
        """How many of each screw, rivet, nut, washer and insert, with those of the kits of the hubs."""
        small = Counter(p.part.description for f in self.order.fasteners for p in self._all_of(f))
        small += Counter(p.part.description for m in self.chapter.moves for _, p in self.chapter.inserts(m))
        small += Counter(
            m.parts[0].part.description for m in self.chapter.moves if isinstance(m.parts[0].part, HARDWARE)
        )
        for _, hubs, _ in self.chapter.hubs():
            kit = hub_screws(hub_of(hubs[0]))
            of_kit = kit.words.partition(",")[0].removeprefix("two ").replace("its kit", "the kit of the hub")
            name = kit.buy.description if kit.buy else of_kit
            small[name] += 2 * len(hubs)
        return small

    def _read(self, y: float, width: float) -> None:
        """The notes of the design that are about this, by what they are about."""
        s, path = self.sheet, self.order.path
        chapters = [o.path for o, _ in self.book.orders if o.path != path and o.path.startswith(path)]
        mine: dict[str, list[str]] = {}
        for note in self.book.notes:
            for by in note.said_by:
                ours = by == path or by.startswith(f"{path}/" if path else "")
                if ours and not any(by == p or by.startswith(f"{p}/") for p in chapters):
                    mine.setdefault("" if by == path else self.book.node_name(by), []).append(note.text)
                    break
        if not mine:
            return
        if s.page != self.book.first_page[path]:
            y = s.top - 14
        for about, notes in sorted(mine.items()):
            for i, text in enumerate(notes):
                lines = len(wrap(text, width - 5, 8.5)) + (3 if i == 0 else 0)
                if y - line_step(8.5) * lines < MARGIN + 2:
                    s.next_page()
                    y, width = s.top - 12, s.right - MARGIN
                if i == 0:
                    s.text(
                        MARGIN, y, f"About the {about}" if about else "Read this first", size=10, bold=True
                    )
                    y -= 5.5
                s.box(MARGIN, y - 0.4, 2.6, 2.6)
                y = s.paragraph(MARGIN + 5, y, text, width - 5, size=8.5) - 1.2
            y -= 2

    # A step

    def _step(self, step: Step, at: tuple[float, float], room: tuple[float, float], eye: Vec3) -> Vec3:
        s, (x, y), (wide, tall) = self.sheet, at, room
        s.box(x, y - tall, wide, tall, width=0.25, color=GREY)
        lines = [wrap(("- " if len(step.lines) > 1 else "") + t, wide - 6, 8.5) for t in step.lines]
        count = sum(map(len, lines))
        words = count * line_step(8.5) + 2
        high = max(tall - words - 6, 30.0)
        size = 8.5 if words + 36 <= tall else 7.0
        if size < 8.5:
            lines = [wrap(("- " if len(step.lines) > 1 else "") + t, wide - 6, size) for t in step.lines]
            high = max(tall - sum(map(len, lines)) * line_step(size) - 8, 30.0)
        eye = self._scene(step, (x + 0.5, y - high - 1), (wide - 1, high), eye)
        s.text(x + 3, y - 8, str(step.number), size=22, bold=True, halo=True)
        s.text(x + wide - 2, y - high + 1, _seen_from(eye), size=7, align="right", color=GREY, halo=True)
        low = y - high - 4.5
        for item in lines:
            for i, line in enumerate(item):
                s.text(x + 3 + (1.6 if i and len(step.lines) > 1 else 0), low, line, size=size)
                low -= line_step(size)
        return eye

    def _scene(self, step: Step, at: tuple[float, float], room: tuple[float, float], eye: Vec3) -> Vec3:
        book = self.book
        before = [m for other in self.steps[: step.number - 1] for m in other.moves]
        old = [self._corners(p) for m in before for p in m.parts]
        old += [self._corners(p) for m in before for f in m.screws for p in self._all_of(f)]
        placed = [[self._corners(p) for p in m.parts] for m in step.moves]
        everything = np.concatenate([c.reshape(-1, 3) for c in [*old, *(c for m in placed for c in m)]])
        size = float(np.linalg.norm(everything.max(axis=0) - everything.min(axis=0)))
        shifts = (
            _shifts(step.moves, placed, size)
            if before or len(step.moves) > 1
            else [np.zeros(3)] * len(placed)
        )
        new: list[tuple[Move, NDArray[Any]]] = []
        lines = []  # from each piece to its place
        for m, d in zip(step.moves, shifts, strict=True):
            inside = {p.path for x in m.first for p in x.parts}
            own = (p for p in m.parts if p.path not in inside)
            for x, parts in ((m, own), *((x, x.parts) for x in m.first)):
                new.append((x, np.concatenate([self._corners(p) + d for p in parts])))
            if np.linalg.norm(d) > 1.0:
                points = new[-1 - len(m.first)][1].reshape(-1, 3)
                middle = (points.max(axis=0) + points.min(axis=0)) / 2
                lines.append(np.array([middle, middle - d]))
        gap = max(6.0, 0.05 * size)
        small = [
            self._corners(p) + d + _out(f, p) * gap
            for m, d in zip(step.moves, shifts, strict=True) for f in m.screws for p in self._all_of(f)
        ]  # fmt: skip
        items = [Item(c, OLD) for c in old] + [Item(c, NEW) for _, c in new] + [Item(c, SCREW) for c in small]
        about = [c for _, c in new] + small + [c for m in placed for c in m]
        pixels = _pixels(*room)
        sides = SIDE / room[0]
        eye = _best_eye(items, range(len(old), len(old) + len(new)), about, eye, sides)
        view, whole = fit(about, eye, pixels, sides), fit([everything[None]], eye, pixels, sides)
        if view.scale > 3.0 * whole.scale:  # so close that nobody could tell where it is
            view = View(eye, view.center, 3.0 * whole.scale, pixels)
        elif view.scale < 1.35 * whole.scale and old:
            view = fit([*(i.corners for i in items)], eye, pixels, sides)
        fresh = range(len(old), len(old) + len(new))
        hidden = [i for i, share in zip(fresh, _shares(items, fresh, view), strict=True) if share < 0.4]
        picture = draw(items, view, through=hidden)
        labels: dict[str, list[list[int]]] = {}
        for i, (m, _) in enumerate(new, len(old)):
            labels.setdefault(book.label(m), []).append([i])
        self._picture(picture, at, room, labels, most=4, lines=[view.project(x)[:, :2] for x in lines])
        return eye

    def _picture(
        self, picture: Picture, at: tuple[float, float], room: tuple[float, float],
        labels: dict[str, list[list[int]]], *, most: int, lines: Sequence[NDArray[Any]] = (),
    ) -> None:  # fmt: skip
        """The picture, and beside it the labels with a line to each piece that one can see."""
        s, (x, y), (wide, tall) = self.sheet, at, room
        s.pixels(picture.pixels, x, y, wide, tall)
        h, w = picture.shown.shape

        def page(spot: Sequence[float]) -> tuple[float, float]:
            return x + spot[0] / w * wide, y + tall - spot[1] / h * tall

        for a, b in lines:
            s.line([page(a), page(b)], width=0.2, dash=(1.0, 0.8), color=GREY)
        moves = (m for m in self.chapter.moves if is_block(m) or shop_number(whole(m.parts[0].part)))
        made = {self.book.label(m) for m in moves}
        areas = np.bincount(picture.shown[picture.shown >= 0], minlength=1 + int(picture.shown.max()))
        found = []
        for words, pieces in labels.items():
            best = [
                max((i for i in items if i < len(areas)), key=lambda i: areas[i], default=0)
                for items in pieces
            ]
            seen = sorted((i for i in best if areas[i] >= 12), key=lambda i: -areas[i])
            spots = [page(p) for i in seen[:most] if (p := picture.spot(i))]
            if spots:
                many = f" ({len(pieces)}x)" if len(pieces) > 1 else ""
                area = sum(int(areas[i]) for i in seen)
                found.append((wrap(words + many, SIDE - 3, 7.5, bold=True), spots, words not in made, -area))
        # As many as fit without covering each other: what this team makes, and then what one sees best.
        found = sorted(found, key=lambda f: f[2:])
        gap = 3.1 * max((len(f[0]) for f in found), default=1) + 1.0
        found = found[: 2 * int((tall - 16) / gap + 1)]
        found.sort(key=lambda f: sum(p[0] for p in f[1]) / len(f[1]))
        half = (len(found) + 1) // 2
        for group, left in ((found[:half], True), (found[half:], False)):
            wanted = [sum(p[1] for p in f[1]) / len(f[1]) for f in group]
            low, high = y + (4 if left else 7), y + tall - (12 if left else 9)
            for (lines_, spots, *_), level in zip(group, spread(wanted, gap, low, high), strict=True):
                long = max(text_width(t, 7.5, bold=True) for t in lines_)
                edge = x + 2 + long + 0.8 if left else x + wide - 2 - long - 0.8
                for spot in spots:
                    s.line([(edge, level), spot], width=0.18)
                    s.circle(spot[0], spot[1], 0.5, fill=True)
                for i, line in enumerate(lines_):
                    up = (len(lines_) / 2 - 0.5 - i) * 3.1 - 0.9
                    s.text(
                        x + 2 if left else x + wide - 2, level + up, line,
                        size=7.5, bold=True, align="left" if left else "right", halo=True,
                    )  # fmt: skip


def _pixels(wide: float, tall: float) -> tuple[int, int]:
    return round(wide * DOTS), round(tall * DOTS)


def _out(f: _Fastener, p: Placed) -> NDArray[Any]:
    """The way that a screw or a nut comes out of its hole."""
    head = -np.array(f.placed.frame.z_axis)
    if p is f.placed:
        return 1.6 * head
    washer = next((a for w, (a, _) in f.washers if w is p), None)
    if washer is not None and washer < 0.05:
        return head
    return -head if washer is not None else -1.6 * head


def _shifts(moves: Sequence[Move], placed: Sequence[list[NDArray[Any]]], size: float) -> list[NDArray[Any]]:
    """How far each piece is drawn from its place, so that one sees it and the way that it goes in.

    No farther than half the size of them all together, or the parts would be too small to recognize.
    """
    gap = max(4.0, 0.035 * size)
    every = np.concatenate([c.reshape(-1, 3) for corners in placed for c in corners])
    most = max(2.5 * gap, float(np.linalg.norm(every.max(axis=0) - every.min(axis=0))) / 2)
    lines: list[tuple[float, ...]] = []
    ends: dict[tuple[float, ...], float] = {}  # by the way out and the line: where the last one ends
    far: dict[tuple[float, ...], float] = {(): most}  # and how far that one is from its place
    out = []
    for m, corners in zip(moves, placed, strict=True):
        if m.way is None:
            out.append(np.zeros(3))
            lines.append(())
            continue
        way = np.array(m.way)
        points = np.concatenate([c.reshape(-1, 3) for c in corners])
        along = points @ way
        middle = (points.max(axis=0) + points.min(axis=0)) / 2
        line = tuple(np.round(np.append(way, middle - way * (middle @ way)) / 2.0) + 0.0)
        shift = max(2.5 * gap, ends[line] + gap - float(along.min())) if line in ends else 2.5 * gap
        ends[line] = float(along.max()) + shift
        out.append(way * shift)
        far[line] = shift
        lines.append(line)
    return [way * min(1.0, most / far[line]) for way, line in zip(out, lines, strict=True)]


def _shares(items: Sequence[Item], new: Iterable[int], view: View) -> NDArray[Any]:
    """How much of each new piece one sees, from 0 to 1."""
    new = list(new)
    shown, alone = look_at(items, view), look_at([items[i] for i in new], view)
    seen = np.bincount(shown[shown >= 0], minlength=len(items))[new]
    full = np.bincount(alone[alone >= 0], minlength=len(new))
    return np.minimum(seen / np.maximum(full, 1), 1.0)


def _best_eye(
    items: Sequence[Item], new: Iterable[int], about: Sequence[NDArray[Any]], last: Vec3, sides: float
) -> Vec3:
    """The corner that shows most of the new pieces. It stays the same, and above, when that costs little."""
    new, best, score = list(new), last, -1.0
    for eye in EYES:
        share = float(np.mean(_shares(items, new, fit(about, eye, (200, 120), sides))))
        value = share + (0.08 if eye == last else 0.0) + (0.12 if eye[2] > 0 else 0.0)
        if value > score + 1e-9:
            best, score = eye, value
    return best


def _height(corners: Sequence[NDArray[Any]], eye: Vec3, wide: float) -> float:
    """How tall a picture of this width has to be."""
    seen = np.concatenate([c.reshape(-1, 3) for c in corners]) @ View(eye, (0, 0, 0), 1.0, (0, 0)).axes().T
    room = np.maximum(seen.max(axis=0) - seen.min(axis=0), 1.0)
    return float(room[1] / room[0] * wide)


def _seen_from(eye: Vec3) -> str:
    where = f"{'front' if eye[0] > 0 else 'back'} {'left' if eye[1] > 0 else 'right'}"
    return f"Seen from the {where}, {'above' if eye[2] > 0 else 'BELOW'}"


__all__ = ["ASSEMBLY", "assembly_sheets"]
