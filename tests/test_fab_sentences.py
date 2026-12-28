"""Read every sentence of the assembly sheets of every demonstration, and compare it with the solids.

The sheets take their words from what :mod:`frccad.fab.order` and the study of the fasteners found. This test
does not. It measures with rings, balls and moved solids of its own, so a wrong sentence has to be wrong twice
before it gets past. A sentence that it does not know fails too: teach it here what would prove it.
"""

from __future__ import annotations

import itertools
import re
from collections import Counter
from collections.abc import Callable, Iterable
from fractions import Fraction
from functools import cache, cached_property
from itertools import groupby
from pathlib import Path

import manifold3d
import numpy as np
import pytest

from frccad.checks.context import Context
from frccad.core.assembly import Placed
from frccad.design import load_design
from frccad.export.bom import hardware_list
from frccad.fab.assembly_sheets import ASSEMBLY, _Pages
from frccad.fab.assembly_words import Book, Chapter
from frccad.fab.order import Move
from frccad.fab.sheets import Sheet
from frccad.generators.winch import DrumHub
from frccad.parts.battery import BatteryStrap
from frccad.parts.bearings import Bearing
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
from frccad.parts.gussets import TubePlug
from frccad.parts.planetary import BoughtScrew, PlanetaryShaft
from frccad.parts.rollers import RollerHub, RollerTube
from frccad.parts.stock import Plate

SOFT = (LoopPart, Wire, BatteryStrap)  # these hold nothing up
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
        self.joined: list[set[str]] = []  # what each fastener of the steps so far goes through
        self.screwed: set[str] = set()  # the hubs whose screws are in
        self.set_in: set[str] = set()  # the parts whose inserts are in
        self.round: dict[str, list[tuple[float, float, Placed]]] = {}
        self.tubes = self.with_hubs()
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
        for tube, hubs in self.tubes:
            if any(p.path not in self.screwed for p in hubs):
                self.fail(f"nothing says what holds the hubs of {tube.path}")
        if missing := self.to_set(self.c.moves).keys() - self.set_in:
            self.fail(f"nothing says to set the inserts of {missing}")
        return self.wrong

    def with_hubs(self) -> list[tuple[Placed, list[Placed]]]:
        """Each roller tube of this subassembly, with the hubs that lie at least half inside it."""
        out = []
        parts = [m.parts[0] for m in self.c.moves if m.name == m.parts[0].path]
        for tube in (p for p in parts if isinstance(p.part, RollerTube)):
            full = self.solid[tube.path].hull()
            hubs = [p for p in parts if isinstance(p.part, RollerHub)]
            hubs = [
                p for p in hubs if (full ^ self.solid[p.path]).volume() > 0.5 * self.solid[p.path].volume()
            ]
            out += [(tube, hubs)] if hubs else []
        return out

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
        if f.path not in self.round:
            self.round[f.path] = self.look_round(f)
        return self.round[f.path]

    def look_round(self, f: Placed) -> list[tuple[float, float, Placed]]:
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
            if hub := re.fullmatch(r"In each (.+) of (.+?): (two .+?)\.(?: They hold (.+) too\.)?", line):
                self.hubs(hub[1], hub[2], hub[3], hub[4], line)
                continue
            said = re.match(
                r"(Start with|Put|Also put|Slide) "
                r"(?:(onto (.+?) from the ([\w ]+), in this order): (.+)|(.+?))\.$", line,
            )  # fmt: skip
            if said is None or not todo:
                rest.append(line)
                continue
            _, _, shaft, end, order, one = said.groups()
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
                self.place(m, where, line)
                self.there |= {p.path: p for p in m.parts}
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

    def place(self, m, where: str, line: str) -> None:
        part = m.parts[0]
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

    def hubs(self, hub: str, tube: str, words: str, also: str | None, line: str) -> None:
        """Both hubs are in the tube, a hand can reach the tube over their plugs, and the screws fit."""
        ready = [
            (p, hubs) for p, hubs in self.tubes
            if self.c._part_label(p) == tube and p.path in self.there and len(hubs) == 2
            and all(h.path in self.there and self.c._part_label(h) == hub for h in hubs)
            and not {h.path for h in hubs} & self.screwed
        ]  # fmt: skip
        if not ready:
            self.fail("no such tube has both its hubs now", line)
            return
        p, hubs = ready[0]
        held = [self.there[path] for path in {q.path for who in self.called(also or "") for q in who}]
        if len(held) != (len(self.parted(also)) if also else 0) or any(self.gap(p, q) > NEAR for q in held):
            self.fail("the screws do not hold that", line)
        back, full = p.frame.inverse(), self.solid[p.path].hull()
        radius = np.hypot(*back.points(full.to_mesh().vert_properties[:, :3]).T[:2]).max()
        for h in hubs:
            along = back.points((full ^ self.solid[h.path]).to_mesh().vert_properties[:, :3])[:, 2]
            over = self.ring(p, radius + 0.2, radius + 1.0, along.min(), along.max())
            for q in self.there.values():
                solid = None if q in (p, *hubs, *held) else self.solid[q.path]
                if solid is not None and (over ^ solid).volume() > 0.5 * over.volume():
                    self.fail(f"{q.path} covers the place of these screws", line)
        part = hubs[0].part
        assert isinstance(part, RollerHub)
        size, kit = re.match(r"two \S+ x (\S+) in", words), part.component.text("tube_screws")
        if not isinstance(part, DrumHub):
            if words != kit:
                self.fail(f"the kit has {kit}", line)
        elif not size or float(Fraction(size[1])) * 25.4 > part.longest_screw or "Do not use" not in words:
            self.fail(f"a screw longer than {part.longest_screw:.2f} mm reaches the shaft", line)
        self.screwed |= {h.path for h in hubs}
        self.joined.append({q.path for q in (p, *hubs, *held)})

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
        each = r"(?:each of the (\d+) (?:x|pieces of) )?(.+?)"
        them = r"(?:it|them)"
        readers = (
            (rf"First set (.+) in {each}\.", self.inserts),
            (rf"On the bench, push (.+) into {each}, ((?:one )?from the .+)\.", self.caps),
            (
                rf"On the bench, put (.+) inside {each}, in line with the holes\. "
                r"Nothing holds them there yet\.",
                self.bench,
            ),
            (r"Tighten these before step (\d+): (.+) will be in the way\.", self.covers),
            (r"What holds (.+?): (.+)\.", self.held),
            (r"The software found no order for these, so ask a mentor: (.+)\.", self.together),
            (
                rf"Not fastened to the rest: (.+?)(, with what is on {them})?\. Hold or support {them}\.",
                self.loose,
            ),
            (
                r"No screw or rivet holds (.+)\. Support it until it can no longer slide or fall off\.",
                self.sits,
            ),
            (
                r"Before you tighten the screws through (.+), turn the shaft in its bearing by hand\. "
                r"It must turn freely\.",
                self.turns,
            ),
        )  # fmt: skip
        self.unheld, self.turned = Counter[str](), Counter[str]()
        self.joined += [{p.path for *_, p in self.on_it(f.placed)} for m in self.step.moves for f in m.screws]
        rest = []
        for line in lines:
            for pattern, check in readers:
                if found := re.fullmatch(pattern, line):
                    if why := check(*found.groups()):
                        self.fail(why, line)
                    break
            else:
                rest.append(line)
        if not any(line.startswith("Not fastened") for line in lines) and (why := self.loose("", None)):
            self.fail(why)
        if self.turned != (need := self.outer_plates()):
            self.fail(f"the shaft must be turned before the screws of {dict(need)}, not {dict(self.turned)}")
        if self.unheld != (need := self.never_held(lines)):
            self.fail(f"no fastener ever holds these to the rest: {dict(need)}, and not {dict(self.unheld)}")
        return rest

    def turns(self, name: str) -> str:
        self.turned[name] += 1
        return ""

    def outer_plates(self) -> Counter[str]:
        """The plates with a bearing round a gearbox's shaft, that screws of this step join to its plate."""
        there, found = self.at_end[self.step.number], dict[str, Placed]()
        shafts = [p for p in self.c.placed.values() if isinstance(p.part, PlanetaryShaft)]
        paths = [{p.path for *_, p in self.on_it(f.placed)} for f in self.c.order.fasteners]
        for f in (f for m in self.step.moves for f in m.fasteners):
            held = {p.path: p for *_, p in self.on_it(f.placed)}
            for plate in (p for p in held.values() if isinstance(p.part, Plate)):
                for b in (p for p in self.c.placed.values() if isinstance(p.part, Bearing)):
                    middle = self.box(b).mean(axis=0)
                    around = [
                        np.all((x[0] < middle) & (middle < x[1])) for x in map(self.box, (plate, *shafts))
                    ]
                    if not around[0] or self.gap(b, plate) > 0.3:
                        continue
                    for shaft in itertools.compress(shafts, around[1:]):
                        box = shaft.path.rpartition("/")[0] + "/"
                        carries = {x for on in paths if any(x.startswith(box) for x in on) for x in on}
                        if shaft.path in there and carries & (held.keys() - {plate.path}):
                            found[plate.path] = plate
        return Counter(map(self.c._part_label, found.values()))

    def sits(self, names: str) -> str:
        self.unheld += Counter({name: n for n, name in self.parted(names)})
        return ""

    def never_held(self, lines: list[str]) -> Counter[str]:
        """The subassemblies of this step from which no row of fasteners leads to the first piece, ever."""
        every = [{p.path for *_, p in self.on_it(f.placed)} for f in self.c.order.fasteners]
        for tube, hubs in self.tubes:
            every.append({tube.path, *(p.path for p in hubs)})
        bodies = self.bodies(self.c.moves, every)
        first = next(body for body in bodies if self.c.moves[0] in body)
        first = [*(first if len(first) > 1 else max(bodies, key=len))]
        loose = " ".join(line for line in lines if line.startswith("Not fastened"))
        there = [m for m in self.c.moves if self.c.when[m.name] <= self.step.number]
        for body in self.bodies(there, self.joined):  # what is screwed to something that was there is held
            first += body if any(m not in self.step.moves for m in body) else []
        return Counter(
            self.c.book.label(m) for m in self.step.moves
            if m.name != m.parts[0].path and m not in first and self.c.book.label(m) not in loose
            and not any(tag.startswith("retained:") for tag in m.parts[0].tags)
        )  # fmt: skip

    def new(self, name: str) -> list:
        return [m for m in self.step.moves if self.c.book.label(m) == name]

    def to_set(self, moves: Iterable[Move]) -> dict[str, list[str]]:
        """The inserts that no page of a subassembly has set yet, by the part round them."""
        found: dict[str, list[str]] = {}
        for m in moves:
            own = f"{m.name}/" if m.name != m.parts[0].path else "no block"
            for p in m.parts:
                if isinstance(p.part, tuple(INSERTS)) and not p.path.startswith(own):
                    found.setdefault(self.home(p).path, []).append(p.part.description)
        return found

    def inserts(self, what: str, many: str | None, where: str) -> str:
        found = self.to_set(self.step.moves)
        mine = {path: names for path, names in found.items() if self.c._part_label(self.all[path]) == where}
        self.set_in |= mine.keys()
        if len(mine) != int(many or 1):
            return f"{len(mine)} of these get inserts"
        said = {" and ".join(times(n, name) for name, n in Counter(x).items()) for x in mine.values()}
        return "" if said == {what} else f"they get {said}"

    def caps(self, what: str, many: str | None, where: str, ends: str) -> str:
        pieces = [m for m in self.new(where) if any(isinstance(x.parts[0].part, TubePlug) for x in m.first)]
        if len(pieces) != int(many or 1):
            return f"{len(pieces)} of these have caps"
        for m in pieces:
            tube, middle = m.parts[0], self.box(m.parts[0]).mean(axis=0)
            words = []
            for cap in (x for x in m.first if isinstance(x.parts[0].part, TubePlug)):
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
            if not what.endswith(self.c.book.label(m.first[-1].parts[0])):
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

    def bench(self, what: str, many: str | None, where: str) -> str:
        """Each sleeve is in the tube, in line with a hole, and comes out of it alone. Nothing holds it."""
        found = 0
        for m in self.new(where):
            tube = m.parts[0]
            sleeves = [x.parts[0] for x in m.first if not isinstance(x.parts[0].part, TubePlug)]
            if Counter(map(self.c.book.label, sleeves)) != Counter(
                {name: n for n, name in self.parted(what)}
            ):
                continue
            found += 1
            for p in sleeves:
                (low, high), (first, last) = self.box(p), self.box(tube)
                if np.any(low < first - NEAR) or np.any(high > last + NEAR):
                    return f"{p.path} is not inside it"
                ways = [sign * way for way in p.frame.matrix[:3, :3].T for sign in (1, -1)]
                if all(self.blocked([p], way, [tube], 1500) for way in ways):
                    return f"{p.path} does not go into the tube"
                on = [{q.path for *_, q in self.on_it(f.placed)} for f in self.c.order.fasteners]
                if not any({p.path, tube.path} <= paths for paths in on):
                    return f"no screw goes through {p.path} and the tube"
                if any(
                    p.path in {q.path for *_, q in self.on_it(f.placed)} for x in m.first for f in x.screws
                ):
                    return f"a screw holds {p.path} on the bench"
        return "" if found == int(many or 1) else f"{found} of these have that inside"

    def loose(self, names: str, more: str | None) -> str:
        """Every body that no fastener so far joins to the main one, as the rings round the fasteners show.

        Each that fasteners join to it later has to be named. So has what hangs in the air: no row of pieces
        that touch leads to it from the first piece, nor from another body that is named.
        """
        there = [m for m in self.c.moves if self.c.when[m.name] <= self.step.number]
        every = [{p.path for *_, p in self.on_it(f.placed)} for f in self.c.order.fasteners]
        bodies = self.bodies(self.c.moves, every)
        first = next(body for body in bodies if self.c.moves[0] in body)
        main = {x.name for x in (first if len(first) > 1 else max(bodies, key=len))}
        anchor = next(m.name for m in self.c.moves if m.name in main)
        on_the_ground = self.leads_to({self.c.moves[0].name}, there)
        later, in_the_air = [], []
        for body in self.bodies(there, self.joined):
            who, part = {x.name for x in body}, body[0].parts[0]
            entry = self.c.book.label(max(body, key=self.across)), who
            if (
                anchor in who
                or isinstance(part.part, SOFT)
                or any(t.startswith("retained:") for t in part.tags)
            ):
                continue
            if who & main:
                later.append(entry)
            elif not {self.c.owner[x.parts[0].path].name for x in body} & on_the_ground:
                in_the_air.append(entry)
        said = Counter({name: n for n, name in self.parted(names)} if names else {})
        need = Counter(label for label, _ in later)
        if need - said:
            return f"it does not name {dict(need - said)}"
        if wrong := said - need - Counter(label for label, _ in in_the_air):
            return f"these are fastened, or lie on something: {dict(wrong)}"
        named = later + [entry for entry in in_the_air if entry[0] in said - need]
        held = self.leads_to({name for _, who in named for name in who}, there)
        if lost := [label for label, who in in_the_air if not who & held]:
            return f"these hang in the air: {lost}"
        if bool(more) != any(len(who) > 1 for _, who in named):
            return "it is wrong about what is on them"
        return ""

    def bodies(self, moves: list[Move], joined: list[set[str]]) -> list[list[Move]]:
        """The pieces that fasteners join, from one to the next. What went into a tube is a piece too."""
        own = {m.name: {p.path for p in m.parts} - {p.path for x in m.first for p in x.parts} for m in moves}
        own |= {x.name: {p.path for p in x.parts} for m in moves for x in m.first}
        left = [x for m in moves for x in (m, *m.first)]
        out = []
        while left:
            body, todo = [], [left.pop(0)]
            while todo:
                one = todo.pop()
                body.append(one)
                holds = set().union(*(paths for paths in joined if paths & own[one.name]))
                todo += [x for x in left if own[x.name] & holds]
                left = [x for x in left if not own[x.name] & holds]
            out.append(body)
        return out

    def leads_to(self, start: set[str], there: list[Move]) -> set[str]:
        """The stiff pieces to which a row of pieces that touch leads."""
        among = {m.name for m in there}
        found, todo = set(start), list(start & among)
        while todo:
            new = (self.next_to[todo.pop()] & among) - found
            found |= new
            todo += new
        return found

    @cached_property
    def next_to(self) -> dict[str, set[str]]:
        """By piece, the stiff pieces that touch it."""
        parts = [(m.name, p) for m in self.c.moves for p in m.parts if not isinstance(p.part, SOFT)]
        parts = [(name, p) for name, p in parts if self.solid[p.path] is not None]
        low, high = np.array([self.box(p) for _, p in parts]).transpose(1, 0, 2)
        out: dict[str, set[str]] = {m.name: set() for m in self.c.moves}
        for i, (name, p) in enumerate(parts):
            near = np.all((low < high[i] + 0.3) & (high > low[i] - 0.3), axis=1)
            for other, q in (parts[k] for k in np.flatnonzero(near)):
                if other != name and other not in out[name] and self.gap(p, q) < 0.3:
                    out[name].add(other)
                    out[other].add(name)
        return out

    def across(self, m: Move) -> float:
        boxes = np.array([self.box(p) for p in m.parts if self.solid[p.path] is not None])
        return float(np.linalg.norm(boxes[:, 1].max(axis=0) - boxes[:, 0].min(axis=0)))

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
@pytest.mark.parametrize("design", [
    "demo_drivetrain", "demo_elevator", "demo_indexer", "demo_intake", "demo_linkage", "demo_linkage:winch",
    "demo_robot", "demo_roller", "demo_shooter", "demo_structure",
])  # fmt: skip
def test_every_sentence_is_true_and_the_screws_are_those_of_the_hardware_list(design: str, tmp_path: Path):
    book = read_book(design)
    chapters = [Chapter(book, order, alike) for order, alike in book.orders]
    said = " ".join(line for chapter in chapters for step in chapter.steps for line in step.lines)
    for words in SAYS.get(design, ()):
        assert words in said
    wrong = [why for chapter in chapters for why in Reader(chapter).read()]
    assert not wrong, "\n".join(wrong)

    sheet = Sheet(tmp_path / ASSEMBLY, "a")
    table: Counter[str] = Counter()
    for chapter in chapters:
        for name, n in _Pages(chapter, sheet)._hardware().items():
            table[name] += n * len(chapter.alike)
    # REV's guide builds the gearbox, so the screws in it are not on these sheets.
    table += Counter(p.part.description for p in book.study.parts if isinstance(p.part, BoughtScrew))
    lines = [line for line in hardware_list(book.root).lines if line.kind != "spacer"]
    assert table.total() == sum(line.quantity for line in lines)
    sizes: Counter[tuple[str, float]] = Counter()
    for name, n in table.items():
        if screw := re.match(r"(\S+) x (\S+) in (?:socket|button) head", name):
            sizes[screw[1], round(float(sum(map(Fraction, screw[2].split("-")))), 3)] += n
    assert sizes == sum(
        (Counter({(line.thread, round((line.length_mm or 0) / 25.4, 3)): line.quantity}) for line in lines
         if re.search("socket head|button head", line.style.lower())), Counter()
    )  # fmt: skip


def faults(design: str, change: Callable[[list[str]], list[str]]) -> list[str]:
    """What the reader finds after a change of the sentences."""
    book, found, changed = read_book(design), [], False
    for order, alike in book.orders:
        chapter = Chapter(book, order, alike)
        for step in chapter.steps:
            new = change(step.lines)
            changed |= new != step.lines
            step.lines = new
        found += Reader(chapter).read()
    assert changed
    return found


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
        ("through drive outer plate, Turned spacer B, DMB-002", "through drive outer plate, DMB-002"),
        ("through washer, DMB-002 into MAX", "through DMB-002 into MAX"),
        ("4 x 10-32 x 3/4 in", "3 x 10-32 x 3/4 in"),
        ("before step 3: 150T", "before step 4: 150T"),
        ("Put 3 x Turned spacer", "Put 2 x Turned spacer"),
        ("against DMB-001", "against drive outer plate"),
        ("Not fastened to the rest: MAXPlanetary 3:1.", "Not fastened to the rest: DMB-001."),
        ("rest: roller, with what is on it.", "rest: roller."),
        ("the screws through drive outer plate, turn", "the screws through DMB-002, turn"),
    ],
)  # fmt: skip
def test_the_reader_notices_a_wrong_sentence(true: str, wrong: str) -> None:
    assert faults("demo_roller", lambda lines: [line.replace(true, wrong) for line in lines])


def test_the_reader_notices_that_nobody_is_told_to_turn_the_shaft_of_a_gearbox() -> None:
    [found] = faults("demo_roller", lambda lines: [x for x in lines if not x.startswith("Before you")])
    assert "the shaft must be turned before the screws of {'drive outer plate': 1}" in found


def test_the_reader_notices_that_nothing_says_what_is_loose() -> None:
    found = faults("demo_roller", lambda lines: [x for x in lines if not x.startswith("Not fastened")])
    assert len(found) == 4
    assert "it does not name {'MAXPlanetary 3:1': 1}" in found[0]


@pytest.mark.slow
@pytest.mark.parametrize(("design", "changes"), [
    ("demo_drivetrain", [
        ("6 x #10 spacer and 2 x DMD-011 inside DMD-001", "8 x #10 spacer inside DMD-001"),
        ("8 x DMD-011, DMD-005 and DMD-006", "8 x DMD-011 and DMD-005"),
    ]),
    ("demo_intake", [
        ("rest: DMC-004,", "rest: DMC-015,"),
        ("No screw or rivet holds arm.", "No screw or rivet holds MAXPlanetary 25:1."),
        ("two 10-32 x 3/8 in button", "two 10-32 x 1/2 in button"),
    ]),
    ("demo_linkage:winch", [
        ("two 10-32 x 1/4 in button", "two 10-32 x 3/8 in button"),
        ("They hold Winch flange B and Winch flange A too", "They hold DMF-003 too"),
    ]),
])  # fmt: skip
def test_the_reader_notices_what_is_wrong_about_loose_parts_and_hubs(
    design: str, changes: list[tuple[str, str]]
) -> None:
    for true, wrong in changes:
        assert faults(design, lambda lines, a=true, b=wrong: [line.replace(a, b) for line in lines]), wrong
    if design == "demo_intake":  # hub screws after the sleeve that covers them, on each of its rollers
        found = faults(design, lambda lines: sorted(lines, key=lambda line: line.startswith("In each Live")))
        assert sum("_sleeve covers the place of these screws" in why for why in found) == 8
