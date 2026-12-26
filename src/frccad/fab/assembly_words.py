"""What the assembly sheets say: the steps, and each sentence of a step.

A student does what the paper says. So a sentence is written only when the model proves it: a hole that the
screw really passes through, an end from which the part really goes on, a part that is really there in that
step. Where the software cannot know, the sheet shows the picture, names the parts and the screws, and says to
ask a mentor. ``tests/test_fab_sentences.py`` reads the sentences of every demonstration and compares them
with the solids.
"""

from __future__ import annotations

import re
import string
from collections import Counter
from collections.abc import Iterable, Iterator, Mapping, Sequence
from dataclasses import dataclass, field
from itertools import groupby
from typing import Any

import manifold3d
import numpy as np

from frccad.checks.context import Context
from frccad.checks.fastening import LOOSE, _Fastener, _study
from frccad.core.assembly import Assembly, Placed
from frccad.core.frames import Vec3
from frccad.core.part import Origin, Part
from frccad.export.bom import hub_screws
from frccad.export.step import shop_number
from frccad.fab.fits import whole
from frccad.fab.order import TOUCH, Move, Order, between, build_orders, gripped, on_shaft, put_on, wheels_of
from frccad.fab.sheets import wrap
from frccad.generators.winch import WoundRope
from frccad.parts.battery import BatteryStrap
from frccad.parts.bearings import Bearing
from frccad.parts.belts import LoopPart
from frccad.parts.electrical import Wire
from frccad.parts.fasteners import HARDWARE, Nut, Screw
from frccad.parts.rollers import RollerHub, RollerTube

MOST = 14  # pieces in one step
LABEL = 27.0  # mm of paper for a label beside a picture
AT_END = 5.0  # mm: what is so near to the end of a wire is what the wire goes to
HELD = "retained:"  # a tag of the design that says what holds a part, when no fastener of the model does
AS_SHOWN = "where the picture shows it"
SLIDES = ("onto", "into", "through")


@dataclass(slots=True)
class Step:
    number: int
    moves: list[Move] = field(default_factory=list)
    lines: list[str] = field(default_factory=list)


class Book:
    """The orders of a design, and the names that its sheets use."""

    def __init__(self, ctx: Context) -> None:
        self.root, self.study = ctx.assembly, _study(ctx)
        self.notes = ctx.assembly.all_notes()
        self.letters = self._letters()
        self.first_page: dict[str, int] = {}
        self.orders: list[tuple[Order, list[str]]] = []  # each with the paths of all that are built like it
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
            self.orders.append((order, known[alike]))

    def title(self, order: Order) -> str:
        return self.root.name if not order.path else self.node_name(order.path)

    def node_name(self, path: str) -> str:
        item = self.root.find(path).item
        assert isinstance(item, Assembly)
        return item.name or path.rpartition("/")[2]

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
        if isinstance(piece, Move) and is_block(piece):
            return _short(self.node_name(piece.name))
        part = piece.parts[0].part if isinstance(piece, Move) else piece.part
        return shop_number(whole(part)) or _short_part(part) + self.letters.get(part.description, "")

    def name(self, piece: Move | Placed) -> str:
        """The whole name, without the number."""
        if isinstance(piece, Move) and is_block(piece):
            page = self.first_page.get(piece.name)
            return f"{self.node_name(piece.name)}{f' (page {page})' if page else ''}"
        part = piece.parts[0].part if isinstance(piece, Move) else piece.part
        return part.name or part.description

    def full(self, piece: Move) -> str:
        """The number and the name, or only the name."""
        label, name = self.label(piece), self.name(piece)
        if is_block(piece):
            return f"the {name}"
        return f"{label} {name}" if shop_number(whole(piece.parts[0].part)) and name != label else label


def is_block(m: Move) -> bool:
    """Whether a piece is a subassembly. An insert that sits in a part does not make it one."""
    return m.name != m.parts[0].path


def _is_bought(m: Move) -> bool:
    return all(q.part.origin is Origin.BOUGHT for q in m.parts)


def _short(words: str) -> str:
    """The first words of a description, up to a comma or a bracket, that fit on two lines of a label."""
    out = words.partition(",")[0].partition("(")[0].strip()
    while len(wrap(out, LABEL, 7.5, bold=True)) > 2 and " " in out:
        out = out.rpartition(" ")[0]
    return out


def _short_part(part: Part) -> str:
    material = str(getattr(part, "material", "") or "")
    out = _short(part.description.replace(f" {material}", "", 1) if material else part.description)
    return out if not isinstance(part, Bearing) or "bearing" in out else f"{out} bearing"


def _words(items: Sequence[str]) -> str:
    return items[0] if len(items) == 1 else f"{', '.join(items[:-1])} and {items[-1]}" if items else ""


def _times(n: int, name: str) -> str:
    """``3 x DMA-001``. Beside a name such as ``1 x 2 in tube`` one more ``x`` would only confuse."""
    of = "pieces of" if re.match(r"\d+ x ", name) else "x"
    return f"{n} {of} {name}" if n > 1 else name


def _counted(names: Iterable[str]) -> list[str]:
    return [_times(n, name) for name, n in Counter(names).items()]


def side(way: Vec3) -> str:
    """The side of the robot that a direction points to, in the words that stand under a picture."""
    names = (("front", "back"), ("left", "right"), ("top", "bottom"))
    parts = [(abs(v), pair[v < 0]) for v, pair in zip(way, names, strict=True) if abs(v) > 0.38]
    return " ".join(name for _, name in sorted(parts, reverse=True)[:2])


class Chapter:
    """The steps in which one subassembly goes together, and what the sheet says in each."""

    def __init__(self, book: Book, order: Order, alike: list[str]) -> None:
        self.book, self.order, self.alike = book, order, alike
        self.placed = {p.path: p for p in order.parts}
        self.moves = [*order.together, *order.moves]
        self.steps = _steps(order, self.placed)
        self.when = {m.name: step.number for step in self.steps for m in step.moves}
        self.owner = {p.path: m for m in self.moves for p in m.parts}
        for step in self.steps:
            step.lines = self._say(step)

    def hubs(self) -> list[tuple[Placed, list[Placed], list[Placed]]]:
        """Each tube that hubs carry, with its hubs, and with what else the screws of those hubs hold."""
        parts, out = [m.parts[0] for m in self.moves if not is_block(m)], []
        for tube in (p for p in parts if isinstance(p.part, RollerTube)):
            hubs = [p for p in parts if isinstance(p.part, RollerHub)]
            hubs = [p for p in hubs if put_on(p) == tube.path or put_on(tube) == p.path]
            if hubs:
                words = f"{HELD} {hub_of(hubs[0]).held_by}"
                out.append((tube, hubs, [p for p in parts if put_on(p) == tube.path and words in p.tags]))
        return out

    def _say(self, step: Step) -> list[str]:
        out, book = [], self.book
        at_once = {m.name for m in self.order.together}
        if step.moves[0].name in at_once:
            names = _counted(book.label(m) for m in step.moves if m.name in at_once)
            out.append(
                f"The software found no order for these, so ask a mentor: {', '.join(names)}. Taken one by "
                "one, each is held by another. They go on at the same time, or something has to bend."
            )
        out += self._on_the_bench(step)
        rows: list[tuple[str, str, list[Move]]] = []
        for m in step.moves:
            if m.name in at_once:
                continue
            where, after = next(self._places(m, step))
            if rows and not after and rows[-1][:2] == (where, after):
                rows[-1][2].append(m)
            else:
                rows.append((where, after, [m]))
        for words in (self._put(*row) for row in rows):
            out.append(words if words not in out else words.replace("Put", "Also put", 1))
        out += self._screws(f for m in step.moves for f in m.fasteners)
        by_hubs = {p.path for tube, _, others in self.hubs() for p in (tube, *others)}
        held = [
            f"What holds {book.label(m)}: {tag.removeprefix(HELD).strip()}."
            for m in step.moves if not is_block(m) and m.name not in by_hubs
            for tag in sorted(m.parts[0].tags) if tag.startswith(HELD)
        ]  # fmt: skip
        return [*out, *dict.fromkeys(held), *self._hub_screws(step), *self._why_now(step)]

    # What goes where

    def _on_the_bench(self, step: Step) -> Iterator[str]:
        """What goes into the pieces before they go on: rivet nuts, and the endcaps of a tube."""
        first: Counter[tuple[str, str, str]] = Counter()
        for m in step.moves:
            caps = {p.path for cap in m.first for p in cap.parts}
            inserts = _counted(p.part.description for p in m.parts[1:] if p.path not in caps)
            if inserts and not is_block(m):
                first[f"First set {_words(inserts)} in", self.book.label(m), ""] += 1
            if m.first:
                names = _words(_counted(self.book.label(cap.parts[0]) for cap in m.first))
                ends = [f"from the {side(cap.way)}" for cap in m.first if cap.way]
                ends = ends if len(ends) == 1 else [f"one {end}" for end in sorted(ends)]
                first[f"On the bench, push {names} into", self.book.label(m), f", {_words(ends)}"] += 1
        for (do, label, how), n in first.items():
            yield f"{do} {f'each of the {_times(n, label)}' if n > 1 else label}{how}."
        yield from self._screws(f for m in step.moves for cap in m.first for f in cap.fasteners)

    def _put(self, where: str, after: str, row: list[Move]) -> str:
        """One sentence for pieces that go to the same place, one after the other."""
        names = [self.book.label(m) for m in row]
        words = _words(_counted(names)) if len(set(names)) < 3 else ", ".join(names)
        if len(row) == 1:
            words = self.book.full(row[0])
        if len(row) == 1 and "," in words:
            words += ","
        if where.startswith("onto") and len(set(names)) > 1:
            return f"Slide {where}, in this order: {', '.join(names)}."
        verb = "Start with" if row[0] is self.moves[0] else "Slide" if where.startswith(SLIDES) else "Put"
        return f"{verb} {words} {where}".rstrip(" ,") + "." + after

    def _places(self, m: Move, step: Step) -> Iterator[tuple[str, str]]:
        """The place of a piece, from what is there when it goes on, and a sentence for after it.

        The first one is the best. Each of them is true.
        """
        book, part = self.book, m.parts[0]
        if m is self.moves[0]:
            yield "", ""
        before = self.moves[: self.moves.index(m)]
        there = {x.name for x in before}
        if isinstance(part.part, LoopPart):
            yield self._around(part, there), ""
        if isinstance(part.part, Wire):
            yield self._along(part, there), ""
        if isinstance(part.part, WoundRope) and (drum := self._shaft(m)) in self.placed:
            yield f"around {book.label(self.placed[drum])}", ""
        way = np.array(m.way or (0, 0, 0))
        along = _axis(part)
        if along is not None and abs(float(along @ way)) > 0.99:
            for on in _under(m, self.placed):
                if self.owner[on].name in there:
                    yield f"onto {book.label(self.placed[on])} from the {side(m.way or (0, 0, 0))}", ""
        through = [x for x in before if self._shaft(x) == part.path]
        axis = _axis(through[0].parts[0]) if through else None
        if axis is not None and abs(float(axis @ way)) > 0.99:
            names = _words(_counted(map(book.label, through)))
            inside = "into" if self._size(m.name) < self._size(through[0].name) else "through"
            yield f"{inside} {names} from the {side(m.way or (0, 0, 0))}", ""
        screw = next((f for f in self.order.fasteners if f.path == self._shaft(m)), None)
        if screw and (words := self._between(m, screw, there)):
            yield words, ""
        near = _counted(sorted(book.label(x) for x in before if self._touches(m, x)))
        if 0 < len(near) < 4:
            yield f"against {_words(near)}", ""
        yield AS_SHOWN, "" if near else self._floats(m, step)

    def _around(self, loop: Placed, there: set[str]) -> str:
        """A belt goes round what is there. The pulley that it comes off with goes into it afterwards."""
        wheels = [p for p in wheels_of(self.book.study, loop) if p.path in self.owner]
        on = [self._part_label(p) for p in wheels if self.owner[p.path].name in there]
        later = [self._part_label(p) for p in wheels if self.owner[p.path].name not in there]
        if not later:
            return f"around {_words(_counted(on))}" if on else AS_SHOWN
        names = ["the other " + name if name in on else name for name in _counted(later)]
        after = f"before {_words(names)} {'goes' if len(later) == 1 else 'go'} into it"
        return f"around {_words(_counted(on))}, {after}" if on else f"ready, {after}"

    def _along(self, wire: Placed, there: set[str]) -> str:
        """From where to where a wire runs."""
        ends = [p for p in self._ends(wire) if self.owner[p.path].name in there]
        if len(ends) < 2:
            return AS_SHOWN
        one, other = map(self._part_label, ends)
        if self.owner[ends[0].path] is self.owner[ends[1].path] and one == other:
            return f"in, with both ends at {one}"
        return f"in, from {one} to {other}" if one != other else f"in, from one {one} to another"

    def _ends(self, wire: Placed) -> list[Placed]:
        """The part at each end of a wire, when there is one."""
        out, part, scene = [], wire.part, self.book.study.scene
        assert isinstance(part, Wire)
        for end in (part.path[0], part.path[-1]):
            at = np.array(wire.frame.point(end))
            ball = manifold3d.Manifold.sphere(AT_END).translate(tuple(at))
            for p in self.book.study.near(at - AT_END, at + AT_END):
                if p.path in self.owner and not isinstance(p.part, (Wire, *HARDWARE)):
                    solid = scene._manifold(p)
                    if solid is not None and (ball ^ solid).volume() > 0:
                        out.append(p)
                        break
        return out

    def _between(self, m: Move, screw: _Fastener, there: set[str]) -> str:
        """Where a spacer on a screw goes: inside a tube, between two parts, or on one that is there."""
        mine = m.parts[0].path
        stack = [s for s in screw.stack() if s.path == mine or self._is_there(s.path, there)]
        own = [i for i, s in enumerate(stack) if s.path == mine]
        if not own:
            return ""
        over, under = stack[: own[0]][-1:], stack[own[-1] + 1 :][:1]
        near = [s for s in over if stack[own[0]].top - s.bottom < LOOSE]
        near += [s for s in under if s.top - stack[own[-1]].bottom < LOOSE]
        names = [self._part_label(self.placed[s.path]) for s in near]
        if len(near) == 2 and near[0].path == near[1].path:
            return f"inside {names[0]}, in line with the holes"
        if len(near) == 2:
            return f"between {_words(names)}, in line with the holes"
        return f"against {names[0]}, in line with the hole" if near else ""

    def _is_there(self, path: str, there: set[str]) -> bool:
        return path in self.owner and self.owner[path].name in there

    def _touches(self, m: Move, other: Move) -> bool:
        if other.name in self.order.touching.get(m.name, ()):
            return True
        if not isinstance(m.parts[0].part, BatteryStrap):
            return False
        strap = self.book.study.scene._manifold(m.parts[0])
        solids = [self.book.study.scene._manifold(p) for p in other.parts]
        return strap is not None and any(s is not None and strap.min_gap(s, 1.0) < TOUCH for s in solids)

    def _floats(self, m: Move, step: Step) -> str:
        """What to say of a piece that touches nothing yet: when a row of parts leads to it from the first."""
        touching = self.order.touching
        for i in range(self.moves.index(m) + 1, len(self.moves)):
            there = {x.name for x in self.moves[: i + 1]}
            seen, todo = {m.name}, [m.name]
            while todo:
                new = (touching.get(todo.pop(), frozenset()) & there) - seen
                seen |= new
                todo += new
            if self.moves[0].name in seen:
                when = self.when[self.moves[i].name]
                if when == step.number:
                    return ""
                last = self.book.label(self.moves[i])
                return (
                    " It touches nothing that is there. "
                    f"Ask a mentor how to hold it until step {when}, when {last} goes on."
                )
        return " It touches nothing that is there. Ask a mentor how this goes together."

    # What holds it

    def _screws(self, fasteners: Iterable[_Fastener]) -> list[str]:
        return [f"{n} x {words}." for words, n in Counter(map(self._fastener, fasteners)).items()]

    def _fastener(self, f: _Fastener) -> str:
        """A screw with everything on it, from its head to its tip, and what holds it."""
        on: list[tuple[float, float, str, str]] = []  # from and to where, what it is, and its name
        for n in gripped(f):
            p, m = n.placed, self.owner.get(n.placed.path)
            who = m.name if m and _is_bought(m) else p.path
            walls = [(a, b) for a, b in n.walls if min(b, f.tip) - max(a, 0.0) > 0.05]
            on += [(round(a, 1), b, who, self._part_label(p)) for a, b in walls]
        on += [(round(a, 1), b, p.path, "washer") for p, (a, b) in f.washers]
        parts = [label for (_, label), _ in groupby(sorted(on), key=lambda x: x[2:])]
        names = [_times(len([*same]), label) for label, same in groupby(parts)]
        out = f.item.description
        held, into = min(f.holders, key=lambda h: h.start, default=None), ""
        if (
            held and isinstance(f.item, Screw) and f.item.head == "shaft_end"
        ):  # its rim holds what is round it
            shaft = [label for *_, who, label in sorted(on) if who == held.path]
            rim = [label for *_, who, label in sorted(on) if who != held.path]
            names, into = [], f"{shaft[0]}, with its head over {rim[0]}" if shaft and rim else ""
        nut = self.book.root.find(held.path).item if held else None
        if isinstance(nut, Nut):
            names.append(nut.description)
        elif held and names:
            into = names.pop() if held.kind == "tapped" else f"the {held.kind} in {names.pop()}"
        out += f" through {', '.join(names)}" if names else ""
        out += f" into {into}" if into else ""
        return out + (", with threadlocker" if isinstance(f.item, Screw) and f.item.threadlocker else "")

    def _part_label(self, p: Placed) -> str:
        """A part inside a subassembly has its own number. A bought unit goes by the name of the whole."""
        m = self.owner.get(p.path)
        return self.book.label(m if m and _is_bought(m) else p)

    def _shaft(self, m: Move) -> str | None:
        return on_shaft(m.parts[0]) if not is_block(m) else None

    def _hub_screws(self, step: Step) -> Iterator[str]:
        """The screws of a tube's hubs, in the step where the last thing that they hold goes on."""
        for tube, hubs, others in self.hubs():
            if max(self.when[self.owner[p.path].name] for p in (tube, *hubs, *others)) == step.number:
                also = f" They hold {_words([self.book.label(p) for p in others])} too." if others else ""
                where = f"{self.book.label(hubs[0])} of {self.book.label(tube)}"
                yield f"In each {where}: {hub_screws(hub_of(hubs[0])).words}.{also}"

    # Why it is done in this step

    def _why_now(self, step: Step) -> Iterator[str]:
        """What goes wrong for whoever does a later step first, as the search for the order found out."""
        covers = [n for m in step.moves for n in m.covered_by if self.when.get(n, 0) > step.number]
        if covers:
            first = min(self.when[n] for n in covers)
            soon = self._named({n for n in covers if self.when[n] == first})
            yield f"Tighten these before step {first}: {soon} will be in the way."
        shut: dict[int, list[tuple[Move, str]]] = {}
        loose: dict[int, list[Move]] = {}
        same = {m.name: m for m in step.moves}
        for m in step.moves:
            by = m.shut_in_by
            while by in same and self.book.label(same[by]) == self.book.label(m):
                by = same[
                    by
                ].shut_in_by  # one sleeve after another goes into a tube, and then a rail closes it
            if self.when.get(by, 0) > step.number and self._line(by) != self._line(m.name) and (
                self._size(by) >= self._size(m.name)  # what is smaller goes on it, and does not shut it in
            ):  # fmt: skip
                shut.setdefault(self.when[by], []).append((m, by))
            if (when := self._held_later(m)) > step.number:
                loose.setdefault(when, []).append(m)
        for when, pieces in sorted(shut.items()):
            it, them = ("is", "it") if len(pieces) == 1 else ("are", "them")
            walls = self._named({by for m, by in pieces})
            names = self._all(m for m, _ in pieces)
            yield f"Check that {names} {it} in before step {when}: {walls} will shut {them} in."
        for when, pieces in sorted(loose.items()):
            yield f"{self._all(pieces)} {'stays' if len(pieces) == 1 else 'stay'} loose until step {when}."

    def _all(self, pieces: Iterable[Move]) -> str:
        return _words(_counted(map(self.book.label, pieces)))

    def _named(self, names: Iterable[str]) -> str:
        moves = {m.name: m for m in self.moves}
        return self._all(moves[n] for n in sorted(names))

    def _size(self, name: str) -> float:
        """The diagonal of a piece."""
        parts = next(m.parts for m in self.moves if m.name == name)
        boxes = self.book.study.scene.boxes(list(parts))
        return float(np.linalg.norm(boxes[:, 3:].max(axis=0) - boxes[:, :3].min(axis=0)))

    def _line(self, name: str) -> str:
        """The shaft that a piece is on, or is."""
        return self._shaft(next(m for m in self.moves if m.name == name)) or name

    def _held_later(self, m: Move) -> int:
        """The first step whose fasteners hold a piece, or 0."""
        paths = {p.path for p in m.parts}
        for step in self.steps:
            for f in (f for other in step.moves for f in other.fasteners):
                if paths & {p.path for p in (*(n.placed for n in gripped(f)), *between(f))}:
                    return step.number
        return 0


def hub_of(p: Placed) -> RollerHub:
    assert isinstance(p.part, RollerHub)
    return p.part


def _axis(p: Placed) -> Any:
    """The way along the shaft that a part was put on, or None."""
    if on_shaft(p) is None or p.node.placed_by is None:
        return None
    return np.array((p.frame @ p.node.placed_by.moving.frame).z_axis)


def _steps(order: Order, placed: Mapping[str, Placed]) -> list[Step]:
    """Moves that belong together: one mechanism, or a row of parts on one shaft."""
    out: list[Step] = []
    if order.together:
        out.append(Step(1, list(order.together)))
    for m in order.moves:
        step = out[-1] if out else None
        only_the_first = len(out) == 1 and step is not None and step.moves == [order.moves[0]]
        if step is None or not (only_the_first or _joins(step, m, placed)):
            step = Step(len(out) + 1)
            out.append(step)
        step.moves.append(m)
    return out


def _joins(step: Step, m: Move, placed: Mapping[str, Placed]) -> bool:
    if len(step.moves) >= MOST or any(m.name in x.covered_by for x in step.moves):
        return False  # the screws of a step come after its parts, so nothing in it may cover them
    last = step.moves[-1]
    row = {last.parts[0].path, *_under(last, placed)}
    return m.group == last.group or not row.isdisjoint(_under(m, placed))


def _under(m: Move, placed: Mapping[str, Placed]) -> list[str]:
    """What a piece is on, and what that is on: a sleeve is on a tube, on a hub, on a shaft."""
    out: list[str] = []
    at: Placed | None = m.parts[0] if not is_block(m) else None
    while at is not None and (on := on_shaft(at)) and on in placed and on not in out:
        out.append(on)
        at = placed[on]
    return out


__all__ = ["AS_SHOWN", "HELD", "LABEL", "Book", "Chapter", "Step", "hub_of", "is_block", "side"]
