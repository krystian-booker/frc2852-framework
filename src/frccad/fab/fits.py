"""What each made part is for on the robot: where it goes, and what goes into each of its holes.

::

    uses = find_uses(Context(robot))
    use = uses[part_key(part)]
    print(use.places, use.holes[0].words)      # ('left_rail',) '3/16 rivet, holds DMA-004 Mounting plate'

It also says which of two parts that are bolted together is drilled first. A screw tolerates less error than a
printed guide leaves, so the second part is drilled through the holes of the first one. The first one is
always the one that is easier to drill well: a bought part that has its holes, then a plate, a tube, a shaft.
"""

from __future__ import annotations

import math
import re
from collections import Counter, defaultdict
from collections.abc import Iterable, Iterator, Mapping, Sequence
from dataclasses import dataclass, replace
from typing import Any, Literal

from frccad.calc.transmission import LoopError
from frccad.checks.context import Context
from frccad.checks.fastening import _Fastener, _Layer, _made, _study
from frccad.checks.manufacturing import position_needed, threads
from frccad.checks.power import make_it_fit, on_one_axis, power_model
from frccad.core.assembly import Placed
from frccad.core.features import Hole, MadePart, made
from frccad.core.frames import Frame, Vec3
from frccad.core.part import Mirrored, Origin, Part
from frccad.export.bom import hub_screws
from frccad.export.step import shop_number
from frccad.fab.order import PRESSED_IN, gripped, on_shaft, put_on
from frccad.fab.sheets import both
from frccad.fab.shop import HoleRow, hole_table
from frccad.generators.fastening import roomy_hole
from frccad.generators.idlers import off_by_hand
from frccad.parts.bearings import Bearing
from frccad.parts.belts import Belt
from frccad.parts.bought import BoughtPart
from frccad.parts.fasteners import HARDWARE, BlindRivet
from frccad.parts.gussets import TubePlug
from frccad.parts.rollers import RollerHub, RollerTube
from frccad.values import MissingDataError

FIRST = {"sheet": 1, "rectangular tube": 2, "round tube": 3}  # bought parts are before all of these
# Catalog categories that never lie under a drill: it cuts their holes larger, and chips get inside.
NO_DRILL_NEAR = frozenset({
    "battery", "electrical", "encoder", "gear_stage", "gearbox", "motor", "motor_controller", "sensor",
    "swerve_module",
})  # fmt: skip


@dataclass(frozen=True, slots=True)
class HoleUse:
    """One hole of a part."""

    words: str  # for the hole table: the screw, and what it holds
    within: float | None = None  # mm; how close it must be to the holes it meets, or its screw stops fitting


@dataclass(frozen=True, slots=True)
class Seat:
    """How a part with a card of its own lies on this one. Flipped, it would show mirrored holes."""

    side: str = ""  # such as "its TOP FACE up", when the face to drill here is up too
    tags: tuple[tuple[int, str], ...] = ()  # for a hole here, its own label for the hole that goes on it


@dataclass(frozen=True, slots=True)
class Through:
    """Holes that are drilled through another part, or tried on it, as indexes into ``part.holes``."""

    how: str  # "through": the other part is drilled first. "first": this one is. "try": the other has threads
    other: str  # its number and name
    groups: tuple[tuple[int, ...], ...]  # one for each time that the other part goes on this one
    # "open": its holes are smaller. "mark": they are larger, so they only show the centers. "pen": no drill
    # may come near it, so its holes are marked with a pen and it is taken away.
    then: Literal["", "open", "mark", "pen"] = ""
    hole: float = 0.0  # mm: the size of its holes. 0 when nobody said
    seats: tuple[Seat, ...] = ()  # one for each group; empty for a part that has no card of its own
    behind: bool = False  # "try": its threads go right through, so a pen reaches these holes from behind
    # "try", one for each group: a plate of ours with a bearing for the shaft that comes out between its
    # holes, and the holes here that hold that plate. ("", ()) when there is none
    outer: tuple[tuple[str, tuple[int, ...]], ...] = ()


@dataclass(frozen=True, slots=True)
class Loop:
    """A belt or a chain between two shafts. The holes that hold them have to suit it, or what tightens it."""

    name: str
    belt: bool
    low: float = 0.0  # mm that its shafts may be closer together than drawn
    high: float = 0.0  # mm that they may be further apart
    needs: str = ""  # the distance of the shafts, for somebody who measures it. "" when nobody knows it
    # The holes here that hold each shaft. Only one, if another part has the other
    shafts: tuple[tuple[int, ...], ...] = ()
    by: str = ""  # the idler, cam or turnbuckle that can tighten it. "" when nothing can
    play: float = 0.0  # mm that what is screwed on here can be pushed in its holes, for both shafts
    cure: str = ""  # what the designer can do if the holes may be too far off. "" when hand marks are enough
    cure_apart: str = ""  # the same when another part has the other shaft


@dataclass(frozen=True, slots=True)
class Marked:
    """Holes that the drawing does not have, because only the part that goes in there shows where they are."""

    words: str  # how to find and drill them
    hole: float  # mm


@dataclass(frozen=True, slots=True)
class PartUse:
    places: tuple[str, ...]  # paths in the assembly
    holes: tuple[HoleUse, ...]
    plan: tuple[Through, ...] = ()
    marked: tuple[Marked, ...] = ()
    loops: tuple[Loop, ...] = ()

    def by_label(self, part: MadePart, rows: Sequence[HoleRow]) -> dict[str, str]:
        """What goes in each hole, by its label in the hole table of ``part``."""
        return {
            r.tag: use.words
            for h, use in zip(part.holes, self.holes, strict=True) for r in rows if r.is_for(part, h)
        }  # fmt: skip

    def room(self, t: Through) -> float | None:
        """How far each hole of a "try" may be from its place among the others, in mm. None if nobody knows.

        It is the gap round the screw: half of what a hole and a screw differ. Two clearance holes share an
        error between them, but a thread that somebody else has cut takes none of it.
        """
        needs = [w for g in t.groups for i in g if (w := self.holes[i].within) is not None]
        return min(needs) / 2 if needs else None


@dataclass(frozen=True, slots=True)
class _Mate:
    placed: Placed
    rank: tuple[Any, ...]
    threaded: bool
    diameter: float
    roomy: bool = False  # its screw has as much room as in the holes for a gearbox


def tags_of(part: MadePart, rows: Sequence[HoleRow], holes: Iterable[int]) -> list[str]:
    """The labels in the hole table of ``part``, for indexes into its holes, in the order of the table."""
    wanted = [part.holes[i] for i in holes]
    return [r.tag for r in rows if any(r.is_for(part, h) for h in wanted)]


def part_key(part: MadePart) -> tuple[str, str]:
    """Equal for parts that are one package."""
    return part.part_id, part.as_cut().key


def called(part: Part) -> str:
    """The number and name of a made part, or what a bought part is called, with its part number."""
    number, name = shop_number(whole(part)), (part.name or part.description).replace("_", " ")
    name = re.sub(r" \([^()0-9]*\)$", "", name)  # an explanation for the designer, not a number
    return f"{number} {name}" if number and number != name else name


def find_uses(ctx: Context) -> dict[tuple[str, str], PartUse]:
    """By :func:`part_key`, for every part that the shop makes."""
    study = _study(ctx)
    at_hole: dict[tuple[str, int], list[_Fastener]] = defaultdict(list)
    for f in study.fasteners:
        for n in gripped(f):
            base = _made(n.placed.part)
            if n.hole is not None and base is not None:
                for i, h in enumerate(base.holes):
                    if h.hole == n.hole and _on(n.placed, base, i, f.placed.frame) and _starts(n, base, i, f):
                        at_hole[n.placed.path, i].append(f)
    groups: dict[tuple[str, str], list[Placed]] = {}
    for p in study.parts:
        part = whole(p.part)
        if isinstance(part, MadePart) and part.origin is not Origin.PRINTED:
            groups.setdefault(part_key(part), []).append(p)
    inside = [p for p in study.parts if isinstance(p.part, (Bearing, *PRESSED_IN))]
    first: dict[str, str] = {}  # by number: copies of one part may each have a name, and one is enough
    names = {
        p.path: first.setdefault(shop_number(whole(p.part)) or called(p.part), called(p.part))
        for p in study.parts
    }
    bearings, run = [p for p in inside if isinstance(p.part, Bearing)], list(_loops(ctx))
    held = {}
    for p in (p for placed in groups.values() for p in placed):
        tried = _tried(p, at_hole)
        held[p.path] = [[_holds(p, end, tried, at_hole, bearings) for end in ends] for _, ends in run]
    # The card of a part that holds both shafts says it. Without such a part, that of each one that holds one.
    whole_loops = {n for shafts in held.values() for n, two in enumerate(shafts) if all(two)}
    out = {}
    for key, placed in groups.items():
        base = _made(placed[0].part)
        assert base is not None
        holes = [_hole_use(placed, i, at_hole, inside, names) for i in range(len(base.holes))]
        marked = dict.fromkeys(m for p in placed for m in _marked(p, study.parts))
        loops = dict.fromkeys(
            replace(loop, shafts=tuple(filter(None, two)), play=_play(p, two, at_hole))
            for p in placed for n, ((loop, _), two) in enumerate(zip(run, held[p.path], strict=True))
            if all(two) or (any(two) and n not in whole_loops)
        )  # fmt: skip
        out[key] = PartUse(
            tuple(p.path for p in placed), tuple(holes), _plan(placed, at_hole, names, bearings, study.parts),
            tuple(marked), tuple(loops),
        )  # fmt: skip
    return out


def _marked(tube: Placed, parts: Sequence[Placed]) -> Iterator[Marked]:
    """The screw holes for the hubs in the ends of a roller or a winch drum."""
    if not isinstance(whole(tube.part), RollerTube):
        return
    for p in parts:
        hub = p.part
        if isinstance(hub, RollerHub) and (put_on(p) == tube.path or put_on(tube) == p.path):
            words = f"{hub.fitting}."
            if kit := hub.component.text("tube_screws"):
                words = words.replace(kit, hub_screws(hub).words)
            yield Marked(words[:1].upper() + words[1:], hub.dim("tube_hole"))


def whole(part: Part) -> Part:
    """The part that the shop makes: a mirrored one has a number of its own. Else the part itself."""
    try:
        return made(part) or part
    except MissingDataError:
        return part


def _on(p: Placed, base: MadePart, index: int, axis: Frame) -> bool:
    """Whether a fastener is in this hole, and not in another one of the same size."""
    return on_one_axis(axis, p.frame @ _axis(p, base, index))


def _starts(n: _Layer, base: MadePart, index: int, f: _Fastener) -> bool:
    """Whether the hole is in a wall that this fastener goes through, and not in the far side of the part."""
    outside = n.placed.frame.point(_axis(n.placed, base, index).origin)
    at = f.placed.frame.inverse().point(outside)[2]
    walls = [w for w in n.walls if w[0] < f.tip]
    return not walls or any(abs(at - edge) < 1.0 for wall in walls for edge in wall)


def _axis(p: Placed, base: MadePart, index: int) -> Frame:
    hole = base.holes[index]
    face = base.faces()[hole.face]
    x, y, z = face.point((hole.x, hole.y, 0.0))
    dx, dy, dz = face.z_axis
    if isinstance(p.part, Mirrored):
        y, dy = -y, -dy
    return Frame.looking((x, y, z), (dx, dy, dz))


def _hole_use(
    placed: list[Placed],
    i: int,
    at_hole: dict[tuple[str, int], list[_Fastener]],
    inside: list[Placed],
    names: dict[str, str],
) -> HoleUse:
    """The same hole in all copies of a part. They do not all have to hold the same thing."""
    base = _made(placed[0].part)
    assert base is not None
    hole = base.holes[i]
    words, within = [], []
    for p in placed:
        pressed = next((q for q in inside if _is_in(p, base, i, q)), None)
        fasteners = at_hole.get((p.path, i), [])
        what = names[pressed.path] if pressed else ""
        if pressed and isinstance(pressed.part, Bearing) and (shaft := on_shaft(pressed)) in names:
            what += f", on {names[shaft]}"
        first = f"{what}, for " if pressed and fasteners else ""
        for f in fasteners:
            held = Counter(names[m.placed.path] for m in _mates(f) if m.placed.path != p.path)
            others = [f"{n} x {name}" if n > 1 else name for name, n in held.items()]
            size = "rivet" if isinstance(f.item, BlindRivet) else f.item.description
            words.append(f"{first}{size}, holds {' and '.join(others)}" if others else f"{first}{size}")
            within += _needs(f)
        if not fasteners:
            words.append(what)
    said = list(dict.fromkeys(w for w in words if w))
    if not said:
        return HoleUse(hole.reason or ("empty here" if hole.hole.for_fastener or hole.hole.thread else "-"))
    text = "; or ".join(said)
    if "" in words:
        text += f" (empty in {words.count('')} of {len(placed)})"
    return HoleUse(text, min(within, default=None))


def _is_in(p: Placed, base: MadePart, i: int, q: Placed) -> bool:
    """Whether a bearing or an insert sits in this hole."""
    if not _on(p, base, i, q.frame):
        return False
    if isinstance(q.part, PRESSED_IN):
        return put_on(q) == p.path
    low, high = q.part.bounds()
    wide = high[0] - low[0]  # over the flange, which is a little wider than the hole
    near = (p.frame @ _axis(p, base, i)).distance_to(q.frame) < wide
    return near and base.holes[i].hole.diameter > 0.7 * wide


def _mates(f: _Fastener) -> list[_Mate]:
    """The parts that a fastener holds together, without its own hardware and the spacers on it."""
    tapped = {h.path for h in f.holders}
    out = []
    for n in gripped(f):
        p = n.placed
        if isinstance(p.part, HARDWARE) or on_shaft(p) == f.path:
            continue
        if f.falls_through(n):  # a hole for the screw to slide in guides no drill
            continue
        real = whole(p.part)
        rank: tuple[Any, ...] = (0, 0, shop_number(real), p.path)  # it comes with its holes
        if isinstance(real, MadePart) and real.origin is not Origin.PRINTED:
            form = str(real.stock().get("form", ""))
            rank = (FIRST.get(form, 4), -len(real.holes), shop_number(real), real.key)
        thread = p.path in tapped or bool(n.hole and n.hole.thread)
        if n.hole is not None or thread:
            out.append(_Mate(p, rank, thread, n.hole.diameter if n.hole else 0.0, _is_roomy(n.hole)))
    return out


def _is_roomy(hole: Hole | None) -> bool:
    screw = hole.for_fastener if hole and not hole.thread else None
    return hole is not None and screw in threads() and hole.diameter > roomy_hole(screw).diameter - 0.01


def _needs(f: _Fastener) -> list[float]:
    """How far the holes of a joint may be apart, from each clearance hole on the way."""
    out = []
    for n in f.layers:
        base = _made(n.placed.part)
        if base is not None and n.hole is not None:
            out += [v for h in base.holes if h.hole == n.hole and (v := position_needed(h)) and v > 0][:1]
    return out


def _play(p: Placed, shafts: Iterable[Sequence[int]], at_hole: Mapping[tuple[str, int], object]) -> float:
    """How far what is screwed on here, such as a gearbox, can be pushed in its holes, in mm."""
    base = _made(p.part)
    assert base is not None
    rooms = [
        [(position_needed(base.holes[i]) or 0.0) / 2 for i in s if (p.path, i) in at_hole] for s in shafts
    ]
    return round(sum(min(each, default=0.0) for each in rooms), 3)


def _loops(ctx: Context) -> Iterator[tuple[Loop, list[_Axis]]]:
    """Belts and chains between two shafts, each with those shafts."""
    model = power_model(ctx)
    for run in model.loops:
        loop = Loop(run.path.rpartition("/")[2].replace("_", " "), isinstance(run.part, Belt))
        ends = run.ends
        try:
            give = model.give(run)
        except LoopError:
            continue  # the checks on belts and chains say so
        except MissingDataError:
            pass  # the card says that nobody knows it
        else:
            ends, apart = [ends[i] for i in (give.first, give.second)], give.distance
            cures = [""] * 2
            if give.least < off_by_hand():
                cures = [make_it_fit(run, give, together=one) for one in (True, False)]
            loop = replace(
                loop, low=round(give.closer, 3), high=round(give.apart, 3),
                needs=f"{both(apart - give.closer)} to {both(apart + give.apart)}",
                by=called(model.parts[give.by].part) if give.by else "", cure=cures[0], cure_apart=cures[1],
            )  # fmt: skip
        yield loop, [_Axis(end.frame, model.holders(end)) for end in ends]


@dataclass(frozen=True, slots=True)
class _Axis:
    """The axis that a wheel turns about."""

    frame: Frame
    holders: Mapping[str, str]  # by the path of a plate or a tube: the part on it that holds this axis


def _tried(p: Placed, at_hole: dict[tuple[str, int], list[_Fastener]]) -> list[set[int]]:
    """The groups of holes in a part that meet the threads of something bought, such as a gearbox."""
    base = _made(p.part)
    assert base is not None
    groups: dict[str, set[int]] = defaultdict(set)
    for i in range(len(base.holes)):
        for f in at_hole.get((p.path, i), []):
            for how, m in _who_leads(p.path, _mates(f)):
                if how == "try":
                    groups[m.placed.path].add(i)
    return [holes for holes in groups.values() if len(holes) > 1]


def _holds(
    p: Placed, axis: _Axis, tried: Sequence[set[int]], at_hole: dict[tuple[str, int], list[_Fastener]],
    bearings: Sequence[Placed],
) -> tuple[int, ...]:  # fmt: skip
    """The holes of a part that hold an axis: those of its gearbox, of its bearing, or of its screws."""
    base = _made(p.part)
    assert base is not None
    holes, holder = range(len(base.holes)), axis.holders.get(p.path)
    if holder is None:  # nothing joins a pulley to the motor whose shaft it sits on
        around = next((holes for holes in tried if _comes_out(p, holes, axis.frame)), ())
        return tuple(sorted(around))
    screwed = [
        i for i in holes for f in at_hole.get((p.path, i), []) if holder in {m.placed.path for m in _mates(f)}
    ]
    seated = [i for i in holes for b in bearings if b.path == holder and _is_in(p, base, i, b)]
    return tuple(dict.fromkeys(screwed or seated))


def _comes_out(p: Placed, holes: set[int], shaft: Frame) -> bool:
    """Whether a shaft comes out between these holes, straight."""
    base = _made(p.part)
    assert base is not None
    axes = [p.frame @ _axis(p, base, i) for i in holes]
    face = axes[0].inverse()
    spots = [face.point(a.origin)[:2] for a in axes]
    x, y = (sum(v) / len(v) for v in zip(*spots, strict=True))
    wide = max(math.dist((x, y), s) for s in spots)
    there = face.point(shaft.origin)
    return abs(face.direction(shaft.z_axis)[2]) > 0.999 and math.dist((x, y), there[:2]) < wide


def _outer(
    p: Placed, holes: set[int], at_hole: dict[tuple[str, int], list[_Fastener]], names: dict[str, str],
    bearings: Sequence[Placed], parts: Sequence[Placed],
) -> tuple[str, tuple[int, ...]]:  # fmt: skip
    """The plate that has a bearing for the shaft between these holes, and the holes here that hold it.

    It can be this plate itself: the shaft of a shooter goes through the middle of a printed journal.
    """
    base = _made(p.part)
    assert base is not None
    around = [b for b in bearings if _comes_out(p, holes, b.frame)]
    if own := [i for i in range(len(base.holes)) for b in around if _is_in(p, base, i, b)]:
        return names[p.path], tuple(own)
    for b in around:
        for q in parts:
            plate = _made(q.part)
            if q.path == p.path or plate is None or plate.stock().get("form") != "sheet":
                continue
            if any(_is_in(q, plate, i, b) for i in range(len(plate.holes))):
                posts = (
                    i for i in range(len(base.holes)) for f in at_hole.get((p.path, i), [])
                    if any(m.placed.path == q.path for m in _mates(f))
                )  # fmt: skip
                return names[q.path], tuple(dict.fromkeys(posts))
    return "", ()


def _plan(
    placed: list[Placed], at_hole: dict[tuple[str, int], list[_Fastener]], names: dict[str, str],
    bearings: Sequence[Placed], parts: Sequence[Placed],
) -> tuple[Through, ...]:  # fmt: skip
    """Which holes are drilled through which part. One screw alone always finds its hole and needs no plan."""
    base = _made(placed[0].part)
    assert base is not None
    found: dict[tuple[str, str], list[tuple[int, ...]]] = {}
    sizes: dict[tuple[str, str], tuple[float, float]] = {}  # of the other part's holes, and of these
    away: set[str] = set()  # the parts that no drill may come near
    behind: set[str] = set()
    outer: dict[tuple[str, str], list[tuple[str, tuple[int, ...]]]] = defaultdict(list)
    seats: dict[tuple[str, str], list[Seat]] = defaultdict(list)
    for p in placed:
        groups: dict[tuple[str, str], set[int]] = defaultdict(set)
        lies: dict[tuple[str, str], tuple[str, dict[int, str]]] = {}
        for i in range(len(base.holes)):
            for f in at_hole.get((p.path, i), []):
                for how, m in _who_leads(p.path, _mates(f)):
                    groups[how, m.placed.path].add(i)
                    sizes[how, names[m.placed.path]] = m.diameter, base.holes[i].hole.diameter
                    away |= {names[m.placed.path]} if keeps_drills_away(m.placed.part) else set()
                    behind |= {names[m.placed.path]} if _open_behind(m.placed.part) else set()
                    if seat := _seat(p, i, f, m.placed):
                        lies.setdefault((how, m.placed.path), (seat[0], {}))[1].setdefault(i, seat[1])
        for (how, path), holes in groups.items():
            known = found.setdefault((how, names[path]), [])
            if len(holes) > 1 and tuple(sorted(holes)) not in known:
                known.append(tuple(sorted(holes)))
                side, tags = lies.get((how, path), ("", {}))
                seats[how, names[path]].append(Seat(side, tuple(sorted(tags.items()))))
                if how == "try":
                    outer[how, names[path]].append(_outer(p, holes, at_hole, names, bearings, parts))
    out = []
    for (how, other), times in sorted(found.items()):
        theirs, ours = sizes[how, other]
        if times:
            then = _then(how, theirs, ours, other in away)
            out.append(Through(
                how, other, tuple(times), then, theirs, tuple(seats[how, other]),
                behind=other in behind, outer=tuple(outer[how, other]),
            ))  # fmt: skip
    return tuple(out)


def _seat(here: Placed, i: int, f: _Fastener, there: Placed) -> tuple[str, str] | None:
    """How a made part has to lie on the face that hole ``i`` is drilled from, and its hole that goes there.

    On the robot it may be on the far side. Then it lies here with its other face up, and its holes still fit.
    """
    base = _made(there.part)
    if base is None or whole(there.part).origin is Origin.PRINTED:
        return None
    mine = _shown(here, i)
    index = next((n for n in range(len(base.holes)) if _on(there, base, n, f.placed.frame)), None)
    if mine is None or index is None or (theirs := _shown(there, index)) is None:
        return None
    up = math.sumprod(mine[1], theirs[1]) > 0
    return f"its {theirs[0].face.upper()} FACE {'up' if up else 'down'}", theirs[0].tag


def _shown(p: Placed, index: int) -> tuple[HoleRow, Vec3] | None:
    """The row of a hole on the card of its part, and which way the face that it is drilled from looks."""
    base, card = _made(p.part), whole(p.part)
    if base is None or not isinstance(card, MadePart):
        return None
    row = next((r for r in hole_table(card) if r.is_for(card, card.holes[index])), None)
    if row is None:
        return None
    x, y, z = base.faces()[row.face].z_axis
    return row, p.frame.direction((x, -y if isinstance(p.part, Mirrored) else y, z))


def keeps_drills_away(part: Part) -> bool:
    """Whether a bought part has electronics, a motor or gears inside."""
    base = part.base if isinstance(part, Mirrored) else part
    return isinstance(base, BoughtPart) and base.component.category in NO_DRILL_NEAR


def _open_behind(part: Part) -> bool:
    """Whether the threads of a bought part go right through to where a pen or a punch can reach them.

    REV's drawings of the MAXTube endcaps say "10-32 UNF THRU ALL" (REV-21-3611-DR, -3612-DR and -3613-DR, at
    revrobotics.com/content/docs). The end holes go through 0.2 in of metal into a hollow that is open at the
    back. The STEP files agree. Once the plug is in its tube nothing reaches them.
    """
    return isinstance(part, TubePlug) and not part.guesses()


def _then(how: str, theirs: float, ours: float, away: bool) -> Literal["", "open", "mark", "pen"]:
    if how == "through" and away:
        return "pen"
    if how != "through" or abs(theirs - ours) < 0.15:
        return ""
    return "mark" if theirs > ours else "open"


def _who_leads(path: str, mates: list[_Mate]) -> list[tuple[str, _Mate]]:
    """What a joint means for one of its parts: see :class:`Through`."""
    others = [m for m in mates if m.placed.path != path]
    if not others or len(others) == len(mates):
        return []
    first = min(mates, key=lambda m: (m.threaded, m.rank))
    if first.placed.path != path and not first.threaded:
        fits = first.rank[0] == 0 and any(m.roomy for m in mates if m.placed.path == path)
        return [("try" if fits else "through", first)]  # a printed guide drills roomy holes well enough
    ready = [m for m in others if m.threaded and m.rank[0] == 0]
    return [("try", ready[0])] if ready else [("first", m) for m in others]


__all__ = [
    "HoleUse",
    "Loop",
    "Marked",
    "PartUse",
    "Through",
    "called",
    "find_uses",
    "part_key",
    "tags_of",
    "whole",
]
