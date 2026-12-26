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

import hashlib
import string
from collections import Counter
from collections.abc import Iterable, Mapping, Sequence
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np
from numpy.typing import NDArray

from frccad.checks.context import Context
from frccad.checks.fastening import _Fastener, _study
from frccad.core import geometry
from frccad.core.assembly import Assembly, Placed
from frccad.core.frames import Vec3
from frccad.core.part import LOD, Origin, Part
from frccad.export.step import shop_number
from frccad.fab.fits import whole
from frccad.fab.order import Move, Order, build_orders, on_shaft
from frccad.fab.pictures import NEW, OLD, SCREW, Item, Picture, View, draw, fit, look_at
from frccad.fab.sheets import GREY, MARGIN, Sheet, has_mark, line_step, spread, text_width, wrap
from frccad.fab.shop import code_version
from frccad.parts.bearings import Bearing
from frccad.parts.belts import Belt
from frccad.parts.chain import Chain
from frccad.parts.fasteners import HARDWARE, Nut, Screw

ASSEMBLY = "ASSEMBLY.pdf"
MOST = 14  # pieces in one step
DOTS = 7.0  # pixels for each mm of paper: about 180 for each inch
SIDE = 30.0  # mm beside a picture, for the numbers
EYES: tuple[Vec3, ...] = (
    (1, 1, 0.75), (1, -1, 0.75), (-1, 1, 0.75), (-1, -1, 0.75),
    (1, 1, -0.75), (1, -1, -0.75), (-1, 1, -0.75), (-1, -1, -0.75),
)  # fmt: skip


@dataclass(slots=True)
class _Step:
    number: int
    moves: list[Move] = field(default_factory=list)
    lines: list[str] = field(default_factory=list)


def assembly_sheets(ctx: Context, folder: Path, *, settings: str = "") -> Path | None:
    """Write the sheets of a design, or keep them when nothing has changed.

    None when there is nothing to put together. ``settings`` are those that somebody changed.
    """
    path, mark = folder / ASSEMBLY, _mark(ctx, settings)
    if has_mark(path, mark):
        return path
    book = _Book(ctx)
    if not book.chapters:
        path.unlink(missing_ok=True)
        return None
    book.write(path, settings, mark)
    return path


def _mark(ctx: Context, settings: str) -> str:
    """Changes when a part, its place, a note or this code changes."""
    words = [code_version(), settings, ctx.assembly.name, *map(str, ctx.assembly.all_notes())]
    for p in ctx.parts:
        words += [p.path, geometry.cache_name(p.part, LOD.MECHANICAL), p.part.name, repr(sorted(p.tags))]
        words += [repr(p.frame.rounded(4)), on_shaft(p) or ""]
    return hashlib.sha256("\n".join(words).encode()).hexdigest()


class _Book:
    def __init__(self, ctx: Context) -> None:
        self.root, self.study = ctx.assembly, _study(ctx)
        self.notes = ctx.assembly.all_notes()
        self.letters = self._letters()
        self.first_page: dict[str, int] = {}
        self.chapters: list[tuple[Order, list[str]]] = []  # each with the paths of all that are built like it
        known: dict[Any, list[str]] = {}
        for order in build_orders(ctx):
            if len(order.parts) < 2:
                continue
            alike = tuple(
                (m.group.removeprefix(order.path), *(p.part.key for p in m.parts)) for m in order.moves
            )
            if order.path and alike in known:
                known[alike].append(order.path)
                continue
            known[alike] = [order.path]
            self.chapters.append((order, known[alike]))

    def title(self, order: Order) -> str:
        return self.root.name if not order.path else self._node_name(order.path)

    def _node_name(self, path: str) -> str:
        item = self.root.find(path).item
        assert isinstance(item, Assembly)
        return item.name or path.rpartition("/")[2]

    def write(self, path: Path, settings: str, mark: str) -> None:
        foot = f"Built with {settings}" if settings else ""
        s = Sheet(path, f"{self.root.name}: how it goes together", landscape=True, foot=foot, mark=mark)
        for i, (order, alike) in enumerate(self.chapters):
            if i:
                s.next_page("")
            self.first_page |= dict.fromkeys(alike, s.page)
            _Chapter(self, order, alike, s).write()
        s.save()

    # Names

    def _letters(self) -> dict[str, str]:
        """By part, a letter that tells it from other parts whose short names are the same."""
        named: dict[str, dict[str, str]] = {}
        for p in self.study.parts:
            if not isinstance(p.part, HARDWARE) and not shop_number(whole(p.part)):
                named.setdefault(_short_part(p.part), {})[p.part.description] = p.part.key
        several = (sorted(kinds) for kinds in named.values() if len(kinds) > 1)
        return {
            words: f" {string.ascii_uppercase[i % 26]}" for kinds in several for i, words in enumerate(kinds)
        }

    def label(self, piece: Move | Placed) -> str:
        """What is written beside a piece in a picture: its shop number, or a short name."""
        if isinstance(piece, Move) and self.is_block(piece):
            return _short(self._node_name(piece.name))
        part = piece.parts[0].part if isinstance(piece, Move) else piece.part
        return shop_number(whole(part)) or _short_part(part) + self.letters.get(part.description, "")

    def name(self, piece: Move | Placed) -> str:
        """The whole name, without the number."""
        if isinstance(piece, Move) and self.is_block(piece):
            page = self.first_page.get(piece.name)
            return f"{self._node_name(piece.name)}{f' (page {page})' if page else ''}"
        part = piece.parts[0].part if isinstance(piece, Move) else piece.part
        return part.name or part.description

    def full(self, piece: Move | Placed) -> str:
        """The number and the name, or only the name."""
        label, name = self.label(piece), self.name(piece)
        if isinstance(piece, Move) and self.is_block(piece):
            return f"the {name}"
        part = piece.parts[0].part if isinstance(piece, Move) else piece.part
        return f"{label} {name}" if shop_number(whole(part)) and name != label else label

    @staticmethod
    def is_block(m: Move) -> bool:
        """Whether a piece is a subassembly. An insert that sits in a part does not make it one."""
        return m.name != m.parts[0].path

    def corners(self, p: Placed) -> NDArray[Any]:
        mesh = self.study.scene.mesh(p)
        return p.frame.points(mesh.vertices)[mesh.faces]


def _short(words: str) -> str:
    """The first words of a description, up to a comma or a bracket, that fit on two lines of a label."""
    out = words.partition(",")[0].partition("(")[0].strip()
    while len(wrap(out, SIDE - 3, 7.5, bold=True)) > 2 and " " in out:
        out = out.rpartition(" ")[0]
    return out


def _short_part(part: Part) -> str:
    material = str(getattr(part, "material", "") or "")
    out = _short(part.description.replace(f" {material}", "", 1) if material else part.description)
    return out if not isinstance(part, Bearing) or "bearing" in out else f"{out} bearing"


def _words(items: Sequence[str]) -> str:
    return items[0] if len(items) == 1 else f"{', '.join(items[:-1])} and {items[-1]}" if items else ""


def _counted(names: Iterable[str]) -> list[str]:
    return [f"{n} x {name}" if n > 1 else name for name, n in Counter(names).items()]


class _Chapter:
    """The pages of one subassembly."""

    def __init__(self, book: _Book, order: Order, alike: list[str], sheet: Sheet) -> None:
        self.book, self.order, self.alike, self.sheet = book, order, alike, sheet
        self.placed = {p.path: p for p in order.parts}
        self.steps = _steps(order, self.placed)
        self.when = {m.name: step.number for step in self.steps for m in step.moves}
        self.owner = {p.path: m for step in self.steps for m in step.moves for p in m.parts}
        for step in self.steps:
            step.lines = self._say(step)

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

    # The words of a step

    def _say(self, step: _Step) -> list[str]:
        out, book = [], self.book
        at_once = {m.name for m in self.order.together}
        if step.moves[0].name in at_once:
            names = _counted(book.label(m) for m in step.moves if m.name in at_once)
            out.append(
                f"The software found no order for these, so ask a mentor: {', '.join(names)}. Taken one by "
                "one, each is held by another. They go on at the same time, or something has to bend."
            )
        rows: list[list[Move]] = []
        for m in step.moves:
            if len(m.parts) > 1 and not book.is_block(m):  # rivet nuts and other inserts
                inserts = _counted(p.part.description for p in m.parts[1:])
                out.append(f"First set {_words(inserts)} in {book.label(m)}.")
            if m.name in at_once:
                continue
            if rows and self._where(m, step) == self._where(rows[-1][0], step):
                rows[-1].append(m)
            else:
                rows.append([m])
        out += [self._put(row, step) for row in rows]
        fasteners = Counter(self._fastener(f) for m in step.moves for f in m.fasteners)
        out += [f"{n} x {words}." for words, n in fasteners.items()]
        for m in step.moves:
            if not book.is_block(m):
                held = sorted(
                    t.removeprefix("retained:").strip() for t in m.parts[0].tags if t[:9] == "retained:"
                )
                out += [f"Hold {book.label(m)} with {words}." for words in held]
        return [*dict.fromkeys(out), *self._why_now(step)]

    def _put(self, row: list[Move], step: _Step) -> str:
        """One sentence for pieces that go to the same place, one after the other."""
        names = [self.book.label(m) for m in row]
        words = _words(_counted(names)) if len(set(names)) < 3 else ", ".join(names)
        if len(row) == 1:
            words = self.book.full(row[0])
        where = self._where(row[0], step)
        if len(row) == 1 and "," in words:
            words += ","
        if where.startswith("onto") and len(set(names)) > 1:
            return f"Slide {where}, in this order: {', '.join(names)}."
        verb = "Start with" if row[0] is self._moves()[0] else "Slide" if where.startswith("onto") else "Put"
        return f"{verb} {words} {where}".rstrip(" ,") + "."

    def _where(self, m: Move, step: _Step) -> str:
        """The place of a piece, from what is there when it goes on."""
        moves = self._moves()
        if m is moves[0]:
            return ""
        if isinstance(m.parts[0].part, (Belt, Chain)):
            return f"around its {'pulleys' if isinstance(m.parts[0].part, Belt) else 'sprockets'}"
        book, there = self.book, moves[: moves.index(m)]
        for on in _under(m, self.placed):
            carrier = self.owner.get(on)
            if carrier in there:
                return f"onto {book.label(self.placed[on])}"
        through = [x for x in there if self._shaft(x) == m.parts[0].path and self.when[x.name] < step.number]
        if through:
            return f"through {_words(_counted(map(book.label, through)))}"
        screw = next((f for f in self.order.fasteners if f.path == self._shaft(m)), None)
        if screw:
            return self._between(m, screw)
        near = [x for x in there if self._touch(m, x)]
        return (
            f"against {_words(_counted(sorted(map(book.label, near))))}" if 0 < len(near) < 4 else "in place"
        )

    def _between(self, m: Move, screw: _Fastener) -> str:
        """Where a spacer on a screw goes: inside a tube, or between two parts."""
        own = next((n for n in screw.layers if n.placed.path == m.parts[0].path and n.walls), None)
        if own is None:
            return "in place"
        middle = (own.walls[0][0] + own.walls[-1][1]) / 2
        walls = [
            (a, b, self._part_label(n.placed)) for n in screw.layers for a, b in n.walls
            if n is not own and n.placed.path in self.owner
        ]  # fmt: skip
        over = max((w for w in walls if w[1] <= middle), default=None, key=lambda w: w[1])
        under = min((w for w in walls if w[0] >= middle), default=None)
        if over and under:
            at = f"inside {over[2]}" if over[2] == under[2] else f"between {over[2]} and {under[2]}"
            return f"{at}, in line with the holes"
        return f"on {(over or under or ('', '', 'the screw'))[2]}, in line with the hole"

    def _touch(self, m: Move, other: Move) -> bool:
        scene = self.book.study.scene
        for p in m.parts:
            for q in other.parts:
                (low, high), (low2, high2) = (scene.boxes([x])[0].reshape(2, 3) for x in (p, q))
                if np.all(low <= high2 + 0.3) and np.all(low2 <= high + 0.3):
                    a, b = scene._manifold(p), scene._manifold(q)
                    if a is not None and b is not None and a.min_gap(b, 1.0) < 0.3:
                        return True
        return False

    def _fastener(self, f: _Fastener) -> str:
        """A screw with what goes under its head, what it goes through, and what holds it."""
        out = f.item.description
        near = [p for p, (a, _) in f.washers if a < 0.05]
        far = [p for p, (a, _) in f.washers if a >= 0.05]
        parts = [n.placed for n in f.layers if n.walls and n.placed.path in self.owner]
        names = list(dict.fromkeys(map(self._part_label, parts)))
        steps = [*(["washer"] if near else []), *names, *(["washer"] if far else [])]
        nut = next((h for h in f.holders if isinstance(self.book.root.find(h.path).item, Nut)), None)
        if nut:
            steps.append(getattr(self.book.root.find(nut.path).item, "description", "nut"))
        if steps:
            out += f" through {', '.join(steps)}" if nut or len(steps) > 1 else f" into {steps[0]}"
        if isinstance(f.item, Screw) and f.item.threadlocker:
            out += ", with threadlocker"
        return out

    def _part_label(self, p: Placed) -> str:
        """A part inside a subassembly has its own number. A bought unit goes by the name of the whole."""
        m = self.owner[p.path]
        bought = all(q.part.origin is Origin.BOUGHT for q in m.parts)
        return self.book.label(m if bought else p)

    def _shaft(self, m: Move) -> str | None:
        return on_shaft(m.parts[0]) if not self.book.is_block(m) else None

    def _why_now(self, step: _Step) -> list[str]:
        """What goes wrong for whoever does a later step first, as the search for the order found out."""
        out, mine = [], {m.name for m in step.moves}
        covers = [n for m in step.moves for n in m.covered_by if self.when.get(n, 0) > step.number]
        if covers:
            first = min(self.when[n] for n in covers)
            out.append(f"Tighten these before step {first}. {self._named(covers)} will cover them.")
        shut = {
            n for m in step.moves for n in m.shut_in_by
            if n not in mine and self.when.get(n, 0) > step.number and self._line(n) != self._line(m.name)
            and self._size(n) >= self._size(m.name)
        }  # fmt: skip
        if shut:
            first = min(self.when[n] for n in shut)
            soon = [n for n in shut if self.when[n] == first]
            out.append(
                f"Check that all of this is in before step {first}: {self._named(soon)} will shut it in."
            )
        loose = [m for m in step.moves if not m.fasteners and (n := self._held_later(m)) and n > step.number]
        if loose:
            when = max(self._held_later(m) for m in loose)
            verb = "stay" if len(loose) > 1 else "stays"
            out.append(f"{_words(_counted(map(self.book.label, loose)))} {verb} loose until step {when}.")
        return out

    def _named(self, names: Iterable[str]) -> str:
        moves = {m.name: m for step in self.steps for m in step.moves}
        words = _words(list(dict.fromkeys(self.book.label(moves[n]) for n in sorted(names))))
        return words[:1].upper() + words[1:]

    def _size(self, name: str) -> float:
        """The diagonal of a piece. What is smaller goes in or on a part and does not shut it in."""
        parts = next(m.parts for m in self._moves() if m.name == name)
        boxes = self.book.study.scene.boxes(list(parts))
        return float(np.linalg.norm(boxes[:, 3:].max(axis=0) - boxes[:, :3].min(axis=0)))

    def _line(self, name: str) -> str | None:
        """The shaft that a piece is on, or is."""
        moves = {m.name: m for step in self.steps for m in step.moves}
        return self._shaft(moves[name]) or name if name in moves else None

    def _held_later(self, m: Move) -> int:
        """The first step whose fasteners hold a piece, or 0."""
        paths = {p.path for p in m.parts}
        for step in self.steps:
            for other in step.moves:
                for f in other.fasteners:
                    if paths & {n.placed.path for n in f.layers if n.walls}:
                        return step.number
        return 0

    # The first page

    def _first_page(self) -> None:
        s, book = self.sheet, self.book
        title = book.title(self.order)
        s.text(MARGIN, s.top - 7, title[:1].upper() + title[1:], size=20, bold=True)
        y = s.top - 13
        if len(self.alike) > 1:
            y = s.paragraph(
                MARGIN, y, f"Build {len(self.alike)} of these: {', '.join(self.alike)}.", 150, size=10
            )
        wide = 150.0
        parts = [p for m in self._moves() for p in m.parts]
        corners = [book.corners(p) for p in parts]
        hardware = [book.corners(p) for f in self.order.fasteners for p in self._all_of(f)]
        tall = min(112.0, _height([*corners, *hardware], EYES[0], wide - 2 * SIDE) + 12)
        view = fit([*corners, *hardware], EYES[0], _pixels(wide, tall), sides=SIDE / wide)
        items = [Item(c, OLD) for c in corners] + [Item(c, SCREW) for c in hardware]
        picture = draw(items, view)
        labels: dict[str, list[list[int]]] = {}
        at = 0
        for m in self._moves():
            labels.setdefault(book.label(m), []).append(list(range(at, at + len(m.parts))))
            at += len(m.parts)
        self._picture(picture, (MARGIN, y - tall), (wide, tall), labels, most=1)
        s.text(MARGIN, y - tall - 3, f"Finished. {_seen_from(EYES[0])}.", size=8, color=GREY)
        words = (
            "The software found this order, and nobody has tried it. If yours is better, tell the designer."
        )
        s.text(MARGIN, MARGIN + 0.5, words, size=8, color=GREY)
        x = MARGIN + wide + 6
        self._collect(x, s.top - 3, s.right - x)
        self._read(y - tall - 9, wide)

    def _moves(self) -> list[Move]:
        return [*self.order.together, *self.order.moves]

    def _all_of(self, f: _Fastener) -> list[Placed]:
        nuts = [p for p in self.book.study.parts if p.path in f.own]
        return [f.placed, *nuts]

    def _collect(self, x: float, y: float, width: float) -> None:
        """What to have on the bench: pieces by number, and the hardware."""
        s, book = self.sheet, self.book
        pieces = Counter((book.label(m), book.name(m)) for m in self._moves())
        numbers = {shop_number(whole(p.part)) for m in self._moves() for p in m.parts}
        rows = sorted(pieces.items(), key=lambda r: (r[0][0] not in numbers, r[0]))
        body = [["" if name.startswith(label) else label, name, str(n)] for (label, name), n in rows]
        heads = ["Label", "Collect these", "How many"]
        y = s.table(x, y, heads, body, [24, width - 40, 16], size=8) - 4
        small = Counter(p.part.description for f in self.order.fasteners for p in self._all_of(f))
        small += Counter(
            p.part.description for m in self._moves() if not book.is_block(m) for p in m.parts[1:]
        )
        if small:
            body = [[name, str(n)] for name, n in sorted(small.items())]
            s.table(x, y, ["Screws, rivets, nuts and washers", "How many"], body, [width - 16, 16], size=8)

    def _read(self, y: float, width: float) -> None:
        """The notes of the design that are about this, by what they are about."""
        s, path = self.sheet, self.order.path
        chapters = [o.path for o, _ in self.book.chapters if o.path != path and o.path.startswith(path)]
        mine: dict[str, list[str]] = {}
        for note in self.book.notes:
            for by in note.said_by:
                ours = by == path or by.startswith(f"{path}/" if path else "")
                if ours and not any(by == p or by.startswith(f"{p}/") for p in chapters):
                    mine.setdefault("" if by == path else self.book._node_name(by), []).append(note.text)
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

    def _step(self, step: _Step, at: tuple[float, float], room: tuple[float, float], eye: Vec3) -> Vec3:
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

    def _scene(self, step: _Step, at: tuple[float, float], room: tuple[float, float], eye: Vec3) -> Vec3:
        book = self.book
        before = [m for other in self.steps[: step.number - 1] for m in other.moves]
        old = [book.corners(p) for m in before for p in m.parts]
        old += [book.corners(p) for m in before for f in m.fasteners for p in self._all_of(f)]
        placed = [[book.corners(p) for p in m.parts] for m in step.moves]
        everything = np.concatenate([c.reshape(-1, 3) for c in [*old, *(c for m in placed for c in m)]])
        size = float(np.linalg.norm(everything.max(axis=0) - everything.min(axis=0)))
        shifts = (
            _shifts(step.moves, placed, size)
            if before or len(step.moves) > 1
            else [np.zeros(3)] * len(placed)
        )
        new = [(m, np.concatenate(c) + d) for m, c, d in zip(step.moves, placed, shifts, strict=True)]
        gap = max(6.0, 0.05 * size)
        small = [
            book.corners(p) + d + _out(f, p) * gap
            for m, d in zip(step.moves, shifts, strict=True) for f in m.fasteners for p in self._all_of(f)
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
        lines = []
        for (m, c), d in zip(new, shifts, strict=True):
            del m
            if np.linalg.norm(d) > 1.0:
                middle = (c.reshape(-1, 3).max(axis=0) + c.reshape(-1, 3).min(axis=0)) / 2
                lines.append(view.project(np.array([middle, middle - d]))[:, :2])
        self._picture(picture, at, room, labels, most=4, lines=lines)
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
                found.append((wrap(words + many, SIDE - 3, 7.5, bold=True), spots))
        found.sort(key=lambda f: sum(p[0] for p in f[1]) / len(f[1]))
        half = (len(found) + 1) // 2
        for group, left in ((found[:half], True), (found[half:], False)):
            wanted = [sum(p[1] for p in spots) / len(spots) for _, spots in group]
            low, high = y + (5 if left else 9), y + tall - (12 if left else 4)
            gap = min(7.5, (high - low) / max(1, len(group)))
            for (lines_, spots), level in zip(group, spread(wanted, gap, low, high), strict=True):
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


def _steps(order: Order, placed: Mapping[str, Placed]) -> list[_Step]:
    """Moves that belong together: one mechanism, or a row of parts on one shaft."""
    out: list[_Step] = []
    if order.together:
        out.append(_Step(1, list(order.together)))
    for m in order.moves:
        step = out[-1] if out else None
        if step is None or not _joins(
            step, m, placed, first=len(out) == 1 and step.moves[0] is order.moves[0]
        ):
            step = _Step(len(out) + 1)
            out.append(step)
        step.moves.append(m)
    return out


def _joins(step: _Step, m: Move, placed: Mapping[str, Placed], *, first: bool) -> bool:
    if len(step.moves) >= MOST:
        return False
    if first and len(step.moves) == 1:
        return True  # nothing happens in a step with only the first part
    last = step.moves[-1]
    row = {last.parts[0].path, *_under(last, placed)}
    return m.group == last.group or not row.isdisjoint(_under(m, placed))


def _under(m: Move, placed: Mapping[str, Placed]) -> list[str]:
    """What a piece is on, and what that is on: a sleeve is on a tube, on a hub, on a shaft."""
    out: list[str] = []
    at: Placed | None = m.parts[0] if m.name == m.parts[0].path else None
    while at is not None and (on := on_shaft(at)) and on in placed and on not in out:
        out.append(on)
        at = placed[on]
    return out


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
    """How far each piece is drawn from its place, so that one sees it and the way that it goes in."""
    gap = max(4.0, 0.035 * size)
    ends: dict[tuple[float, ...], float] = {}  # by the way out and the line: where the last one ends
    out = []
    for m, corners in zip(moves, placed, strict=True):
        if m.way is None:
            out.append(np.zeros(3))
            continue
        way = np.array(m.way)
        points = np.concatenate([c.reshape(-1, 3) for c in corners])
        along = points @ way
        middle = (points.max(axis=0) + points.min(axis=0)) / 2
        line = tuple(np.round(np.append(way, middle - way * (middle @ way)) / 2.0) + 0.0)
        shift = max(2.5 * gap, ends[line] + gap - float(along.min())) if line in ends else 2.5 * gap
        ends[line] = float(along.max()) + shift
        out.append(way * shift)
    return out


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
