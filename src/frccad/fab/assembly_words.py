"""What the assembly sheets say: the steps, and each sentence of a step.

A student does what the paper says. So a sentence is written only when the model proves it: a hole that the
screw really passes through, an end from which the part really goes on, a part that is really there in that
step. It says what is so in that step, and never what will hold a part later. Where the software cannot know,
the sheet shows the picture, names the parts and the screws, and says to ask a mentor.
``tests/test_fab_sentences.py`` reads the sentences of every demonstration and compares them with the solids.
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
from frccad.checks.power import power_model
from frccad.core.assembly import Assembly, Placed
from frccad.core.frames import Vec3
from frccad.core.part import Origin, Part
from frccad.export.bom import hub_screws
from frccad.export.step import shop_number
from frccad.fab.fits import whole
from frccad.fab.order import (
    BENDS,
    PRESSED_IN,
    TOUCH,
    Move,
    Order,
    build_orders,
    gripped,
    holds,
    hubs_in,
    on_shaft,
    put_on,
    real,
    wheels_of,
)
from frccad.fab.sheets import wrap
from frccad.generators.winch import WoundRope
from frccad.parts.battery import BatteryStrap
from frccad.parts.bearings import Bearing
from frccad.parts.belts import LoopPart
from frccad.parts.electrical import Wire
from frccad.parts.fasteners import HARDWARE, Nut, Screw
from frccad.parts.gussets import TubePlug
from frccad.parts.rollers import RollerHub
from frccad.parts.stock import Plate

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
        self.posts = _posts(ctx)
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


def _posts(ctx: Context) -> dict[str, tuple[str, str]]:
    """By the path of a screw from a gearbox's plate to its outer plate: the outer one, and the shaft."""
    model, out = power_model(ctx), dict[str, tuple[str, str]]()
    fasteners = [(f.path, {n.placed.path for n in gripped(f)}) for f in _study(ctx).fasteners]
    for line in model.lines:
        boxes = {r.path for r in line.riders if model.is_gearbox(r)}
        carry = set[str]().union(*(held for _, held in fasteners if held & boxes))
        bearings = [r.path for r in line.riders if isinstance(r.part, Bearing)] if carry else []
        near = [link.other(b) for b in bearings for link in model.by_part[b]]
        for plate in {end.path for end in near if isinstance(whole(end.part), Plate)}:
            out |= {
                f: (plate, line.path) for f, held in fasteners if plate in held and (held - {plate}) & carry
            }
    return out


def is_block(m: Move) -> bool:
    """Whether a piece is a subassembly. An insert that sits in a part does not make it one."""
    return m.name != m.parts[0].path


def is_bought(m: Move) -> bool:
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
        for tube in parts:
            if hubs := hubs_in(tube, parts):
                words = f"{HELD} {hub_of(hubs[0]).held_by}"
                out.append((tube, hubs, [p for p in parts if put_on(p) == tube.path and words in p.tags]))
        return out

    def _say(self, step: Step) -> list[str]:
        book, together = self.book, self.order.together
        out: list[str] = []
        if step.moves[0] in together:
            names = ", ".join(_counted(map(book.label, together)))
            out.append(f"The software found no order for these, so ask a mentor: {names}.")
        out += self._on_the_bench(step)
        rows: list[tuple[str, list[Move]]] = []  # a place with what goes there, or a sentence with nothing
        for m in (m for m in step.moves if m not in together):
            where = next(self._places(m))
            if rows and rows[-1][0] == where and rows[-1][1]:
                rows[-1][1].append(m)
            else:
                rows.append((where, [m]))
            rows += [(words, []) for words in self._hub_screws(m)]
        for where, row in rows:
            words = self._put(where, row) if row else where
            out.append(words if words not in out else words.replace("Put", "Also put", 1))
        out += self._turn_it(step)
        out += self._screws(f for m in step.moves for f in m.fasteners)
        by_hubs = {p.path for tube, _, others in self.hubs() for p in (tube, *others)}
        held = [
            f"What holds {book.label(m)}: {tag.removeprefix(HELD).strip()}."
            for m in step.moves if not is_block(m) and m.name not in by_hubs
            for tag in sorted(m.parts[0].tags) if tag.startswith(HELD)
        ]  # fmt: skip
        return [*out, *dict.fromkeys(held), *self._covered(step), *self._not_fastened(step)]

    # What goes where

    def _on_the_bench(self, step: Step) -> Iterator[str]:
        """What goes into the pieces before they go on: rivet nuts, loose sleeves and endcaps."""
        first: Counter[tuple[str, str, str]] = Counter()
        for m in step.moves:
            inserts = self.inserts(m)
            for path in dict.fromkeys(path for path, _ in inserts):
                names = _words(_counted(p.part.description for into, p in inserts if into == path))
                first[f"First set {names} in", self._part_label(self.placed[path]), ""] += 1
            caps = [x for x in m.first if isinstance(x.parts[0].part, TubePlug)]
            if sleeves := [self.book.label(x) for x in m.first if x not in caps]:
                how = ", in line with the holes. Nothing holds them there yet"
                first[f"On the bench, put {_words(_counted(sleeves))} inside", self.book.label(m), how] += 1
            if caps:
                names = _words(_counted(map(self.book.label, caps)))
                ends = [f"from the {side(cap.way)}" for cap in caps if cap.way]
                ends = ends if len(ends) == 1 else [f"one {end}" for end in sorted(ends)]
                first[f"On the bench, push {names} into", self.book.label(m), f", {_words(ends)}"] += 1
        for (do, label, how), n in first.items():
            yield f"{do} {f'each of the {_times(n, label)}' if n > 1 else label}{how}."
        yield from self._screws(f for m in step.moves for cap in m.first for f in cap.fasteners)

    def inserts(self, m: Move) -> list[tuple[str, Placed]]:
        """The rivet nuts and the like to set in a piece first, each with the path of the part it goes into.

        Those that belong to a subassembly are on its own pages.
        """
        own = f"{m.name}/" if is_block(m) else None
        found = [
            p for p in m.parts if isinstance(p.part, PRESSED_IN) and not (own and p.path.startswith(own))
        ]
        return [(into, p) for p in found if (into := put_on(p))]

    def _put(self, where: str, row: list[Move]) -> str:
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
        return f"{verb} {words} {where}".rstrip(" ,") + "."

    def _places(self, m: Move) -> Iterator[str]:
        """The place of a piece, from what is there when it goes on. The first one is the best."""
        book, part = self.book, m.parts[0]
        if m is self.moves[0]:
            yield ""
        before = self.moves[: self.moves.index(m)]
        there = {x.name for x in before}
        if isinstance(part.part, LoopPart):
            yield self._around(part, there)
        if isinstance(part.part, Wire):
            yield self._along(part, there)
        if isinstance(part.part, WoundRope) and (drum := self._shaft(m)) in self.placed:
            yield f"around {book.label(self.placed[drum])}"
        way = np.array(m.way or (0, 0, 0))
        along = _axis(part)
        if along is not None and abs(float(along @ way)) > 0.99:
            for on in _under(m, self.placed):
                if self.owner[on].name in there:
                    yield f"onto {book.label(self.placed[on])} from the {side(m.way or (0, 0, 0))}"
        through = [x for x in before if self._shaft(x) == part.path]
        axis = _axis(through[0].parts[0]) if through else None
        if axis is not None and abs(float(axis @ way)) > 0.99:
            names = _words(_counted(map(book.label, through)))
            inside = "into" if self._size(m) < self._size(through[0]) else "through"
            yield f"{inside} {names} from the {side(m.way or (0, 0, 0))}"
        screw = next((f for f in self.order.fasteners if f.path == self._shaft(m)), None)
        if screw and (words := self._between(m, screw, there)):
            yield words
        near = _counted(sorted(book.label(x) for x in before if self._touches(m, x)))
        if 0 < len(near) < 4:
            yield f"against {_words(near)}"
        yield AS_SHOWN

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

    # What holds it

    def _screws(self, fasteners: Iterable[_Fastener]) -> list[str]:
        return [f"{n} x {words}." for words, n in Counter(map(self._fastener, fasteners)).items()]

    def _fastener(self, f: _Fastener) -> str:
        """A screw with everything on it, from its head to its tip, and what holds it."""
        on: list[tuple[float, float, str, str]] = []  # from and to where, what it is, and its name
        for n in gripped(f):
            p, m = n.placed, self.owner.get(n.placed.path)
            who = m.name if m and is_bought(m) else p.path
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

    def _turn_it(self, step: Step) -> Iterator[str]:
        """What shows that a gearbox's shaft is in line with its outer bearing, while that can still move."""
        here = [self.book.posts[f.path] for m in step.moves for f in m.fasteners if f.path in self.book.posts]
        there = {m.name for m in self.moves if self.when[m.name] <= step.number}
        for plate, shaft in dict.fromkeys(here):
            if self._is_there(shaft, there):
                yield (
                    f"Before you tighten the screws through {self._part_label(self.placed[plate])}, turn the "
                    "shaft in its bearing by hand. It must turn freely."
                )

    def _part_label(self, p: Placed) -> str:
        """A part inside a subassembly has its own number. A bought unit goes by the name of the whole."""
        m = self.owner.get(p.path)
        return self.book.label(m if m and is_bought(m) else p)

    def _shaft(self, m: Move) -> str | None:
        return on_shaft(m.parts[0]) if not is_block(m) else None

    def _hub_screws(self, m: Move) -> Iterator[str]:
        """The screws of a tube's hubs, right after the last thing that they hold: a sleeve may cover them."""
        for tube, hubs, others in self.hubs():
            last = max((self.owner[p.path] for p in (tube, *hubs, *others)), key=self.moves.index)
            if last is m:
                also = f" They hold {_words([self.book.label(p) for p in others])} too." if others else ""
                where = f"{self.book.label(hubs[0])} of {self.book.label(tube)}"
                yield f"In each {where}: {hub_screws(hub_of(hubs[0])).words}.{also}"

    def _covered(self, step: Step) -> Iterator[str]:
        """What will be in the way of these fasteners for whoever leaves them for later."""
        covers = {n for m in step.moves for n in m.covered_by if self.when.get(n, 0) > step.number}
        if covers:
            first = min(self.when[n] for n in covers)
            soon = [self.book.label(m) for m in self.moves if m.name in covers and self.when[m.name] == first]
            yield f"Tighten these before step {first}: {_words(_counted(soon))} will be in the way."

    def _not_fastened(self, step: Step) -> Iterator[str]:
        """What no fastener joins to the rest after this step, by the biggest piece of each group.

        The rest is what the first piece hangs on in the end. Named is what fasteners join to that later, and
        what nothing touches that leads to the first piece. So a part that sits on a shaft is not named, nor
        one of which the design says what holds it. A subassembly that no fastener ever joins to the rest gets
        a sentence of its own in the step in which it goes on: an arm on an open axle can still slide off.
        """
        now, main = self._fastened(step.number), self._main()
        reached, todo = {self.moves[0].name}, [self.moves[0].name]
        there = {m.name for m in self.moves if self.when[m.name] <= step.number}
        while todo:
            new = (self.order.touching.get(todo.pop(), frozenset()) & there) - reached
            reached |= new
            todo += new
        names, several, sits = [], False, []
        for group in now:
            piece = max(group, key=self._size)
            part = piece.parts[0]
            if isinstance(part.part, BENDS) or any(t.startswith(HELD) for t in part.tags):
                continue
            in_the_air = reached.isdisjoint(self.owner[m.parts[0].path].name for m in group)
            if (piece in main and main[0] not in group) or (
                in_the_air and self._shaft(piece) not in self.owner
            ):
                names.append(self.book.label(piece))
                several |= len(group) > 1
            elif is_block(piece) and piece in step.moves and piece not in main:
                sits.append(self.book.label(piece))
        if names:
            it = "it" if len(names) == 1 else "them"
            on = f", with what is on {it}" if several else ""
            yield f"Not fastened to the rest: {_words(_counted(names))}{on}. Hold or support {it}."
        for name in _counted(sits):
            yield f"No screw or rivet holds {name}. Support it until it can no longer slide or fall off."

    def _main(self) -> list[Move]:
        """What fasteners join to the first piece in the end, or if nothing does, the largest group."""
        groups = self._fastened(len(self.steps))
        first = next(g for g in groups if self.moves[0] in g)
        return first if len(first) > 1 else max(groups, key=len)

    def _fastened(self, number: int) -> list[list[Move]]:
        """The pieces that are there after a step, in groups that fasteners join. All in their order."""
        moves = [m for m in self.moves if self.when[m.name] <= number]
        pieces = [x for m in moves for x in (m, *m.first)]
        joined = [holds(f) for m in moves for f in m.screws]
        for tube, hubs, others in self.hubs():
            paths = {p.path for p in (tube, *hubs, *others)}
            joined += [paths] if all(self.owner[p] in moves for p in paths) else []
        groups = [[m] for m in pieces]
        for paths in joined:
            hit = [g for g in groups if any(self._own(m) & paths for m in g)]
            whole = [m for m in pieces if any(m in g for g in hit)]
            groups = [whole if g is hit[0] else g for g in groups if g not in hit[1:]]
        return groups

    def _own(self, m: Move) -> set[str]:
        """The parts of a piece, without what went into it on the bench."""
        return {p.path for p in m.parts} - {p.path for x in m.first for p in x.parts}

    def _size(self, m: Move) -> float:
        """The diagonal of a piece."""
        boxes = self.book.study.scene.boxes(list(m.parts))
        return float(np.linalg.norm(boxes[:, 3:].max(axis=0) - boxes[:, :3].min(axis=0)))


def hub_of(p: Placed) -> RollerHub:
    hub = real(p)
    assert isinstance(hub, RollerHub)
    return hub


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


__all__ = ["AS_SHOWN", "HELD", "LABEL", "Book", "Chapter", "Step", "hub_of", "is_block", "is_bought", "side"]
