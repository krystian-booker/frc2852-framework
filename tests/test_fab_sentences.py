"""Read every sentence of the assembly sheets of every demonstration, and compare it with the solids.

The sheets take their words from what :mod:`frccad.fab.order` and the study of the fasteners found. This test
does not. It measures with rings, balls and moved solids of its own, so a wrong sentence has to be wrong twice
before it gets past. A sentence that it does not know fails too: teach it here what would prove it.
"""

from __future__ import annotations

import re
from collections import Counter
from functools import cache
from itertools import groupby

import manifold3d
import numpy as np
import pytest

from frccad.checks.context import Context
from frccad.core.assembly import Placed
from frccad.design import load_design
from frccad.fab.assembly_words import Book, Chapter
from frccad.parts.belts import Belt, LoopPart
from frccad.parts.collars import ToothedWheel
from frccad.parts.electrical import Wire
from frccad.parts.fasteners import (
    HARDWARE,
    BlindRivet,
    HeatSetInsert,
    Nut,
    RivetNut,
    Screw,
    ShoulderScrew,
    TeeNut,
    Washer,
)

SCREWS = (Screw, ShoulderScrew, BlindRivet)
INSERTS = {HeatSetInsert: "insert", RivetNut: "rivet nut", TeeNut: "tee nut"}
NEAR = 0.35  # mm: what is no farther away touches
SIDES = {"front": (0, 1), "back": (0, -1), "left": (1, 1), "right": (1, -1), "top": (2, 1), "bottom": (2, -1)}


class Reader:
    """Reads the steps of one subassembly in order, and keeps what is wrong in ``wrong``."""

    def __init__(self, chapter: Chapter) -> None:
        self.c, self.wrong = chapter, []
        self.solid = {p.path: chapter.book.study.scene._manifold(p) for p in chapter.book.study.parts}
        self.all = {p.path: p for p in chapter.book.study.parts}
        self.there: dict[str, Placed] = {}  # what is in place before the piece that is read about
        self.at_end: dict[int, set[str]] = {}  # by step, the paths that are there after it
        there: set[str] = set()
        for step in chapter.steps:
            there |= {p.path for m in step.moves for p in m.parts}
            self.at_end[step.number] = set(there)

    def read(self) -> list[str]:
        for step in self.c.steps:
            self.step = step
            lines = list(step.lines)
            for part in (self.places, self.fasteners, self.others):
                lines = part(lines)
            for line in lines:
                self.fail("no test knows this sentence", line)
        return self.wrong

    def fail(self, why: str, line: str = "") -> None:
        self.wrong.append(f"{self.c.order.path or 'the whole'}, step {self.step.number}: {why}: {line}")

    # Solids ------------------------------------------------------------------------------------------------

    def gap(self, a: Placed, b: Placed) -> float:
        one, other = self.solid[a.path], self.solid[b.path]
        return 99.0 if one is None or other is None else one.min_gap(other, 6.0)

    def box(self, p: Placed) -> np.ndarray:
        return np.array(self.solid[p.path].bounding_box()).reshape(2, 3)

    def blocked(self, piece: list[Placed], way: np.ndarray, others: list[Placed], far: float) -> bool:
        """Whether a piece runs into others when it moves ``far`` mm along ``way``."""
        for p in piece:
            mine = self.solid[p.path]
            if mine is None:
                continue
            for q in others:
                other = self.solid[q.path]
                if other is None or isinstance(q.part, (LoopPart, Wire)):
                    continue
                inside = (mine ^ other).volume()
                low, high = self.box(p), self.box(q)
                for moved in np.arange(1.5, far, 1.5):
                    now = low + way * moved
                    if np.any(now[0] > high[1]) or np.any(now[1] < high[0]):
                        continue
                    if (mine.translate(tuple(way * moved)) ^ other).volume() > inside + 5:
                        return True
        return False

    def ring(self, f: Placed, inner: float, outer: float, start: float, stop: float) -> manifold3d.Manifold:
        tube = manifold3d.Manifold.cylinder(stop - start, outer, outer, 48)
        if inner:
            tube -= manifold3d.Manifold.cylinder(stop - start + 2, inner, inner, 48).translate((0, 0, -1))
        return tube.translate((0, 0, start)).transform(f.frame.matrix[:3, :])

    def on_it(self, f: Placed) -> list[tuple[float, float, Placed]]:
        """What a fastener goes through: all that lies close round it between its head and its tip."""
        item = f.part
        assert isinstance(item, SCREWS)
        radius = (item.diameter if isinstance(item, BlindRivet) else item.shank_diameter) / 2
        tip = item.stack if isinstance(item, BlindRivet) else item.tip
        close, wide = (self.ring(f, radius + 0.05, out, 0.02, tip) for out in (radius + 1.2, 4 * radius))
        found, about = [], []
        axis, start = np.array(f.frame.z_axis), np.array(f.frame.origin)
        low, high = np.array(wide.bounding_box()).reshape(2, 3)
        for p in self.all.values():
            solid = self.solid[p.path]
            if p is f or solid is None or isinstance(p.part, SCREWS):
                continue
            box = self.box(p)
            if np.any(box[0] > high) or np.any(box[1] < low):
                continue
            for ring, into in ((close, found), (wide, about)):
                shared = ring ^ solid
                if shared.volume() > 0.5:
                    for part in shared.decompose():
                        points = part.to_mesh().vert_properties[:, :3] - start
                        along = points @ axis
                        across = (points.max(axis=0) + points.min(axis=0)) / 2
                        aside = np.linalg.norm(across - (across @ axis) * axis)  # 0 for what is all round it
                        if along.max() - along.min() > 0.1 and (into is found or aside < 1.5):
                            into.append((float(along.min()), float(along.max()), p))
        washers = [(b, p.part.outer_diameter / 2) for _, b, p in found if isinstance(p.part, Washer)]
        bottom, widest = min(washers, default=(0.0, item.head_diameter / 2))
        under = self.ring(f, radius + 0.05, widest - 0.2, 0.02, tip)
        starts, ends = [a for a, *_ in found], [b for _, b, _ in found]
        have = [(p.path, round(a)) for a, _, p in found]
        for a, b, p in about:  # a wide hole counts when the washer, or the parts on both sides, press on it
            pressed = any(abs(x - a) < 0.5 for x in ends) and any(abs(x - b) < 0.5 for x in starts)
            covered = abs(a - bottom) < 0.5 and (under ^ self.solid[p.path]).volume() > 0.5
            if (p.path, round(a)) not in have and (pressed or covered):
                found.append((a, b, p))
        return sorted(found, key=lambda x: (round(x[0], 1), x[1]))

    # Where the pieces go -----------------------------------------------------------------------------------

    def places(self, lines: list[str]) -> list[str]:
        """The sentences that say where the pieces go, one piece after the other."""
        c, step = self.c, self.step
        todo = [m for m in step.moves if m not in c.order.together]
        for m in step.moves:
            if m in c.order.together:
                self.there |= {p.path: p for p in m.parts}
        rest = []
        for line in lines:
            said = re.match(
                r"(Start with|Put|Also put|Slide) "
                r"(?:(onto (.+?) from the ([\w ]+), in this order): (.+)|(.+?))\."
                r"( It touches nothing that is there\. Ask a mentor how (?:this goes together\."
                r"|to hold it until step (\d+), when (.+) goes on\.))?$", line,
            )  # fmt: skip
            if said is None or not todo:
                rest.append(line)
                continue
            _, _, shaft, end, order, one, alone, until, last = said.groups()
            names, where = (
                (order.split(", "), f"onto {shaft} from the {end}") if order else self.names(one, todo)
            )
            if not names:
                self.fail("the pieces of the step are not these", line)
                rest.append(line)
                continue
            for name in names:
                m = todo.pop(0)
                if c.book.label(m) != name:
                    self.fail(f"the next piece is {c.book.label(m)} and not {name}", line)
                self.place(m, where, line, alone)
                self.there |= {p.path: p for p in m.parts}
                if until and [self.joined(m, int(until), last, on=on) for on in (False, True)] != [
                    False,
                    True,
                ]:
                    self.fail("that is not what leads from the first piece to it", line)
        for m in todo:
            self.fail(f"nothing says where {c.book.label(m)} goes")
        return rest

    def names(self, words: str, todo: list) -> tuple[list[str], str]:
        """The pieces that a sentence is about, which are the next ones to go on, and what it says of them."""
        c = self.c
        best: tuple[list[str], str] = ([], "")
        for n in range(1, len(todo) + 1):
            labels = [c.book.label(m) for m in todo[:n]]
            counted = [times(k, name) for name, k in Counter(labels).items()]
            ways = [counted, labels] if n > 1 else [labels, [c.book.full(todo[0])]]
            for way in ways:
                for joined in (", ".join(way), f"{', '.join(way[:-1])} and {way[-1]}"):
                    said = joined.removeprefix(" and ")
                    if words == said or words.startswith((f"{said} ", f"{said}, ")):
                        best = labels, words[len(said) :].lstrip(" ,")
        return best

    def called(self, words: str) -> list[list[Placed]]:
        """The things that are there with these names: for ``2 x A and B`` three lists of candidates."""
        out = []
        names = {p.path: {self.c._part_label(p), self.c.book.label(p)} for p in self.there.values()}
        pieces = {m.name: self.c.book.label(m) for m in self.c.moves}  # a tube with its rivet nuts is one
        for many, short in self.parted(words):
            who = [p for path, p in self.there.items() if short in names[path]]
            who += [p for path, p in self.there.items() if pieces[self.c.owner[path].name] == short]
            out += [who] * many
        return out

    def parted(self, words: str) -> list[tuple[int, str]]:
        """``2 x A, B and 3 pieces of C`` as numbers and names."""
        known = {self.c.book.label(m) for m in self.c.moves}
        known |= {self.c._part_label(p) for p in self.c.placed.values()}
        out = []
        for name in re.split(r", | and ", words):
            many = None if name in known else re.fullmatch(r"(\d+) (?:x|pieces of) (.+)", name)
            out.append((int(many[1]), many[2]) if many else (1, name))
        return out

    def place(self, m, where: str, line: str, alone: str | None) -> None:
        part, there = m.parts[0], list(self.there.values())
        if self.c.moves[0] is m:
            assert line.startswith("Start with")
        elif where.startswith(("onto ", "into ", "through ")):
            what, _, end = where.partition(" ")[2].rpartition(" from the ")
            self.slides(m, self.called(what), end, line)
        elif where.startswith(("against ", "between ", "inside ")):
            words = re.sub(r", in line with the holes?$", "", where).partition(" ")[2]
            for who in self.called(words):
                if not any(self.gap(p, q) < NEAR for p in m.parts for q in who):
                    self.fail(f"it touches no {words} that is there", line)
            if "in line with" in where and not self.lined_up(part):
                self.fail("no screw goes through it", line)
        elif where.startswith("around "):
            now, _, later = where.removeprefix("around ").partition(", before ")
            self.wraps(part, now, later, line)
        elif where.startswith("in, "):
            self.runs(part, where, line)
        elif where != "where the picture shows it":
            self.fail("no test knows this place", line)
        if alone and any(self.gap(p, q) < 0.25 for p in m.parts for q in there):
            self.fail("something there does touch it", line)

    def joined(self, m, number: int, last: str, *, on: bool) -> bool:
        """Whether parts that touch lead from the first piece to this one, before or after ``last`` is on."""
        there = [x for x in self.c.moves if self.c.when[x.name] < number]
        then = [x for x in self.c.moves if self.c.when[x.name] == number]
        labels = [self.c.book.label(x) for x in then]
        there += then[: labels.index(last) + (labels.count(last) if on else 0)] if last in labels else then
        seen, todo = [m], [m]
        while todo:
            one = todo.pop()
            new = [x for x in there if x not in seen and self.touch(one, x)]
            seen += new
            todo += new
        return self.c.moves[0] in seen

    def touch(self, a, b) -> bool:
        return any(self.gap(p, q) < 0.3 for p in a.parts for q in b.parts)

    def lined_up(self, part: Placed) -> bool:
        return any(part.path in {p.path for *_, p in self.on_it(f.placed)} for f in self.c.order.fasteners)

    def slides(self, m, onto: list[list[Placed]], end: str, line: str) -> None:
        """A piece that slides comes in from the end that is named, past all that is there."""
        way = np.zeros(3)
        for word in end.split():
            way[SIDES[word][0]] = SIDES[word][1]
        for who in onto:
            if not who:
                self.fail("what it slides on is not there", line)
                continue
            middle = self.box(m.parts[0]).mean(axis=0)
            shaft = min(who, key=lambda q: np.linalg.norm(np.cross(self.box(q).mean(axis=0) - middle, way)))
            axis = max((np.array(a) for a in shaft.frame.matrix[:3, :3].T), key=lambda a: abs(a @ way))
            way = axis * np.sign(axis @ way)
            low, high = self.box(shaft), self.box(m.parts[0])
            if np.any(low[0] - NEAR > high[1]) or np.any(high[0] - NEAR > low[1]):
                self.fail(f"it is not on {self.c._part_label(shaft)}", line)
        about = [q for q in self.there.values() if q.path not in {p.path for who in onto for p in who}]
        ends = np.array([self.box(q) for who in onto for q in who]).reshape(-1, 3) @ way
        far = float(ends.max() - (self.box(m.parts[0]) @ way).min()) + 5
        if self.blocked(m.parts, way, about, far):
            self.fail(f"it cannot come from the {end} past what is there", line)

    def wraps(self, loop: Placed, now: str, later: str, line: str) -> None:
        if not isinstance(loop.part, LoopPart):  # a rope on its drum lies on all four sides of it
            drum = self.called(now)[0][0]
            spots = drum.frame.inverse().points(self.solid[loop.path].to_mesh().vert_properties[:, :3])
            near = spots[np.hypot(spots[:, 0], spots[:, 1]) < 60]
            if len({(x > 0, y > 0) for x, y, _ in near}) < 4 or self.gap(loop, drum) > NEAR:
                self.fail("it is not wound on that", line)
            return
        teeth = [p for p in self.all.values() if isinstance(p.part, ToothedWheel) and self.inside(p, loop)]
        have = Counter(self.c._part_label(p) for p in teeth if p.path in self.there)
        come = Counter(self.c._part_label(p) for p in teeth if p.path not in self.there)
        said = Counter(self.c._part_label(who[0]) for who in self.called(now) if who)
        if have != said:
            self.fail(f"what it goes around now is {dict(have)}", line)
        after = re.sub(r" goe?s? into it$", "", later).replace("the other ", "")
        if sorted(come.elements()) != sorted(n for n in after.split(" and ") if n):
            self.fail(f"what goes into it later is {dict(come)}", line)
        if isinstance(loop.part, Belt) and not later:
            self.fail("a closed belt cannot go over the last of its pulleys", line)

    def inside(self, wheel: Placed, loop: Placed) -> bool:
        """Whether a wheel's middle lies within the band of a belt or chain, and its teeth in line with it."""
        low, high = self.box(loop)
        middle = self.box(wheel).mean(axis=0)
        return bool(np.all(middle > low - 1) and np.all(middle < high + 1)) and self.gap(wheel, loop) < 3

    def runs(self, wire: Placed, where: str, line: str) -> None:
        said = re.match(r"in, (?:from (?:one )?(.+?) to (.+)|with both ends at (.+))$", where)
        assert said
        one, other, both = said.groups()
        ends = [both, both] if both else [one, one if other == "another" else other]
        assert isinstance(wire.part, Wire)
        for name, end in zip(ends, (wire.part.path[0], wire.part.path[-1]), strict=True):
            ball = manifold3d.Manifold.sphere(0.5).translate(wire.frame.point(end))
            who = self.called(name)[0]
            if not any((s := self.solid[p.path]) is not None and s.min_gap(ball, 9) < 5.5 for p in who):
                self.fail(f"it does not end at {name}", line)

    # Fasteners ---------------------------------------------------------------------------------------------

    def fasteners(self, lines: list[str]) -> list[str]:
        """Each count and each list of parts, against what is round each fastener of the step."""
        said: Counter[str] = Counter()
        rest = []
        for line in lines:
            found = re.match(r"(\d+) x (.+ (?:rivet|screw|bolt|grip)\b.*)\.$", line)
            if found:
                said[found[2]] += int(found[1])
            else:
                rest.append(line)
        true = Counter(self.told(f.placed) for m in self.step.moves for f in m.screws)
        for words in true.keys() | said.keys():
            if true[words] != said[words]:
                self.fail(f"said {said[words]} and there are {true[words]}", words)
        there = self.at_end[self.step.number]
        for f in (f for m in self.step.moves for f in m.screws):
            for *_, p in self.on_it(f.placed):
                if not isinstance(p.part, HARDWARE) and p.path not in there:
                    self.fail(f"{f.path} goes through {p.path}, which is not there yet")
        return rest

    def told(self, f: Placed) -> str:
        if isinstance(f.part, Screw) and f.part.head == "shaft_end":
            shaft = max(self.on_it(f), key=lambda x: x[1] - x[0])[2]
            edge = self.ring(f, f.part.head_diameter / 2 - 1.5, f.part.head_diameter / 2 - 0.2, 0.05, 3)
            others = [p for p in self.all.values() if p not in (f, shaft) and self.solid[p.path]]
            [rim] = [self.c._part_label(p) for p in others if (edge ^ self.solid[p.path]).volume() > 0.5]
            lock = ", with threadlocker" if f.part.threadlocker else ""
            return f"{f.part.description} into {self.c._part_label(shaft)}, with its head over {rim}{lock}"
        names: list[tuple[str, str]] = []
        holds, held, home = "", "", ""
        for *_, p in self.on_it(f):
            m = self.c.owner.get(p.path)
            if isinstance(p.part, tuple(INSERTS)):
                holds, home = INSERTS[type(p.part)], self.c._part_label(self.home(p))
            elif isinstance(p.part, Nut):
                held = p.part.description
            else:
                bought = m is not None and all(q.part.origin.value == "bought" for q in m.parts)
                label = "washer" if isinstance(p.part, Washer) else self.c._part_label(p)
                names.append((m.name if m and bought else p.path, label))
        each = [n for i, n in enumerate(names) if i == 0 or names[i - 1] != n]
        if home:  # what holds the insert is behind it, or round it
            each = [n for n in each if n[1] != home]
        joined = [times(len([*same]), label) for label, same in groupby(label for _, label in each)]
        out = f.part.description
        if held:
            joined.append(held)
        into = home or ("" if held or isinstance(f.part, BlindRivet) or not joined else joined.pop())
        out += f" through {', '.join(joined)}" if joined else ""
        if into:
            out += f" into the {holds} in {into}" if holds else f" into {into}"
        return out + (", with threadlocker" if isinstance(f.part, Screw) and f.part.threadlocker else "")

    def home(self, insert: Placed) -> Placed:
        """The part that an insert sits in: it has most of the insert's box in its own."""
        low, high = self.box(insert)
        around = manifold3d.Manifold.cube(tuple(high - low)).translate(tuple(low))
        others = [p for p in self.all.values() if not isinstance(p.part, HARDWARE) and self.solid[p.path]]
        others = [p for p in others if np.all(self.box(p)[0] < high) and np.all(self.box(p)[1] > low)]
        return max(others, key=lambda p: (around ^ self.solid[p.path]).volume())

    # The rest ----------------------------------------------------------------------------------------------

    def others(self, lines: list[str]) -> list[str]:
        readers = (
            (r"First set (.+) in (?:each of the (\d+) (?:x|pieces of) )?(.+)\.", self.inserts),
            (
                r"On the bench, push (.+) into (?:each of the (\d+) (?:x|pieces of) )?(.+?), "
                r"((?:one )?from the .+)\.",
                self.caps,
            ),
            (r"Tighten these before step (\d+): (.+) will be in the way\.", self.covers),
            (r"Check that (.+) (?:is|are) in before step (\d+): (.+) will shut (?:it|them) in\.", self.shuts),
            (r"(.+) stays? loose until step (\d+)\.", self.loose),
            (r"In each (.+) of (.+?): (two .+)\.", self.hubs),
            (r"What holds (.+?): (.+)\.", self.held),
            (r"The software found no order for these, so ask a mentor: (.+)\. Taken one .+", self.together),
        )
        rest = []
        for line in lines:
            for pattern, check in readers:
                if found := re.fullmatch(pattern, line):
                    if why := check(*found.groups()):
                        self.fail(why, line)
                    break
            else:
                rest.append(line)
        return rest

    def new(self, name: str) -> list:
        return [m for m in self.step.moves if self.c.book.label(m) == name]

    def inserts(self, what: str, many: str | None, where: str) -> str:
        pieces = [m for m in self.new(where) if any(isinstance(p.part, tuple(INSERTS)) for p in m.parts)]
        if len(pieces) != int(many or 1):
            return f"{len(pieces)} of these have inserts"
        for m in pieces:
            own = Counter(p.part.description for p in m.parts if isinstance(p.part, tuple(INSERTS)))
            words = " and ".join(times(n, name) for name, n in own.items())
            if words != what:
                return f"it has {words}"
            for p in m.parts:
                if isinstance(p.part, tuple(INSERTS)) and self.gap(p, m.parts[0]) > NEAR:
                    return f"{p.path} is not in it"
        return ""

    def caps(self, what: str, many: str | None, where: str, ends: str) -> str:
        pieces = [m for m in self.new(where) if m.first]
        if len(pieces) != int(many or 1):
            return f"{len(pieces)} of these have caps"
        for m in pieces:
            tube, middle = m.parts[0], self.box(m.parts[0]).mean(axis=0)
            words = []
            for cap in m.first:
                p = cap.parts[0]
                out = self.box(p).mean(axis=0) - middle
                way = out / np.linalg.norm(out)
                if self.blocked([p], way, [tube], 80):
                    return f"{p.path} does not come out of that end"
                names = [word for word, (i, sign) in SIDES.items() if way[i] * sign > 0.38]
                words.append(
                    {f"from the {a}" for a in names} | {f"from the {a} {b}" for a in names for b in names}
                )
            said = [w.removeprefix("one ") for w in ends.split(" and ")]
            for names in words:
                if not said or not any((end := s) in names for s in said):
                    return f"the ends are {words}"
                said.remove(end)
            if not what.endswith(self.c.book.label(m.first[0].parts[0])):
                return "the caps are others"
        return ""

    def covers(self, number: str, names: str) -> str:
        """A part that is in the way lies over the head, on the way of the screw, or beside the tool."""
        for _, name in self.parted(names):
            then = [m for m in self.c.moves if self.c.when[m.name] == int(number)]
            who = [p for m in then if self.c.book.label(m) == name for p in m.parts]
            if not who:
                return f"{name} does not go on then"
            reach = [self.ring(f.placed, 0, f.item.head_diameter / 2 + 12, -112, f.tip + 8)
                     for m in self.step.moves for f in m.fasteners]  # fmt: skip
            if not any(
                (s := self.solid[p.path]) is not None and (s ^ r).volume() > 1 for p in who for r in reach
            ):
                return f"{name} is far from these fasteners"
        return ""

    def shuts(self, names: str, number: str, walls: str) -> str:
        del walls
        there = self.at_end[int(number)]
        for many, name in self.parted(names):
            pieces = self.new(name)
            if len(pieces) < many:
                return f"there are {len(pieces)} x {name} in this step"
            for m in pieces[-many:]:
                mine = {p.path for p in m.parts}
                about = [self.all[q] for q in there - mine]
                around = np.concatenate([self.box(q) for q in about if self.solid[q.path] is not None])
                far = float(np.linalg.norm(around.max(axis=0) - around.min(axis=0)))
                for axis in m.parts[0].frame.matrix[:3, :3].T:
                    for way in (axis, -axis):
                        if not self.blocked(m.parts, way, about, far):
                            return f"{m.name} still comes out along {way.round(2)}"
        return ""

    def loose(self, names: str, number: str) -> str:
        held = {s.number: {p.path for m in s.moves for f in m.fasteners for *_, p in self.on_it(f.placed)}
                for s in self.c.steps if s.number <= int(number)}  # fmt: skip
        for many, name in self.parted(names):
            free = [
                m for m in self.new(name)
                if not any({p.path for p in m.parts} & held[s] for s in held if s < int(number))
                and {p.path for p in m.parts} & held[int(number)]
            ]  # fmt: skip
            if len(free) != many:
                return f"{len(free)} x {name} are held in that step, and not before"
        return ""

    def hubs(self, hub: str, tube: str, words: str) -> str:
        there = {q: self.all[q] for q in self.at_end[self.step.number]}
        tubes = [p for p in there.values() if self.c._part_label(p) == tube]
        for p in tubes:
            low, high = self.box(p)
            inside = [
                q
                for q in there.values()
                if self.c._part_label(q) == hub
                and np.all(self.box(q).mean(axis=0) > low - 5)
                and np.all(self.box(q).mean(axis=0) < high + 5)
            ]
            if len(inside) == 2:
                kit = inside[0].part.component.text("tube_screws")
                return "" if kit in words or "Do not use" in words else f"the kit has {kit}"
        return "both hubs are not in it"

    def held(self, name: str, words: str) -> str:
        return (
            "" if any(f"retained: {words}" in m.parts[0].tags for m in self.new(name)) else "no tag says so"
        )

    def together(self, names: str) -> str:
        want = Counter(self.c.book.label(m) for m in self.c.order.together)
        said = ", ".join(times(n, name) for name, n in want.items())
        return "" if said == names else f"these are {said}"


def times(n: int, name: str) -> str:
    return name if n == 1 else f"{n} {'pieces of' if re.match(r'[0-9]+ x ', name) else 'x'} {name}"


CAPS = "one from the left and one from the right."
SAYS = {  # what was wrong on paper once
    "demo_drivetrain": (
        "4 x 10-32 x 3/4 in button head screw through washer, battery tray, DMD-007, washer, 10-32 nylon",
        "2 x 1/4-20 x 2 in socket head screw through washer, DMD-003, DMD-011, DMD-003, bumper gap pad into",
    ),
    "demo_intake": (
        "10-32 x 1-3/4 in socket head screw through DMC-019, DMC-004, DMC-019, DMC-020, #10 screw clearance "
        "bearing, washer, #10 screw clearance bearing, 10-32 nylon insert locknut.",
        f"On the bench, push 2 x REV MAXTube Endcap - 2x1 - 1/16in into DMC-023, {CAPS}",
    ),
    "demo_linkage:winch": ("two 10-32 x 1/4 in button head screws",),
    "demo_roller": (
        f"On the bench, push 2 x REV MAXTube Endcap - 2x1 - 1/8in into 1 x 2 x 0.125 in tube, {CAPS}",
    ),
}


@cache
def read_book(design: str) -> Book:
    return Book(Context(load_design(design).assembly))


@pytest.mark.slow
@pytest.mark.parametrize(
    "design",
    [
        "demo_drivetrain", "demo_elevator", "demo_indexer", "demo_intake", "demo_linkage",
        "demo_linkage:winch", "demo_robot", "demo_roller", "demo_shooter", "demo_structure",
    ],
)  # fmt: skip
def test_every_sentence_is_true(design: str) -> None:
    book = read_book(design)
    said = " ".join(
        line for o, alike in book.orders for s in Chapter(book, o, alike).steps for line in s.lines
    )
    for words in SAYS.get(design, ()):
        assert words in said
    wrong = [why for order, alike in book.orders for why in Reader(Chapter(book, order, alike)).read()]
    assert not wrong, "\n".join(wrong)


@pytest.mark.parametrize(
    ("true", "wrong"),
    [
        ("in this order: 1/2 in hex bore flanged bearing, Printed spacer C, ION",
         "in this order: Printed spacer C, 1/2 in hex bore flanged bearing, ION"),
        ("Slide onto 0.5 in hex shaft from the left", "Slide onto 0.5 in hex shaft from the right"),
        ("around 60T GT2 3M pulley, before the other 60T GT2 3M pulley goes into it",
         "around 2 x 60T GT2 3M pulley"),
        ("between drive outer plate and DMB-002", "between drive outer plate and DMB-001"),
        ("one from the left and one from the right", "one from the left and one from the left"),
        ("through drive outer plate, Turned spacer, DMB-002", "through drive outer plate, DMB-002"),
        ("through washer, DMB-002 into MAX", "through DMB-002 into MAX"),
        ("4 x 10-32 x 3/4 in", "3 x 10-32 x 3/4 in"),
        ("before step 3: 130T", "before step 4: 130T"),
        ("Put 3 x Turned spacer", "Put 2 x Turned spacer"),
        ("against DMB-001", "against drive outer plate"),
    ],
)  # fmt: skip
def test_the_reader_notices_a_wrong_sentence(true: str, wrong: str) -> None:
    book, faults, changed = read_book("demo_roller"), [], 0
    for order, alike in book.orders:
        chapter = Chapter(book, order, alike)
        for step in chapter.steps:
            changed += sum(true in line for line in step.lines)
            step.lines = [line.replace(true, wrong) for line in step.lines]
        faults += Reader(chapter).read()
    assert changed
    assert faults
