"""What holds each part: screws, rivets, threads, press fits, shafts and bearings, and not only contact.

A part that was mounted on another and never fastened lies there in the model, and falls off the robot. This
check follows everything that does hold, and names the part that nothing holds::

    report = run_checks(Context(robot), only=["fastening.held"])

When something that is not drawn holds a part, the design says so with a tag, and the report repeats it::

    robot.add(radio, "radio", tags={"retained: two cable ties round the mast"})

The tag speaks for that part and what it was put on, and for nothing else. The mast still needs its screws.
"""

from __future__ import annotations

from collections import defaultdict
from collections.abc import Collection, Iterable, Iterator, Mapping
from dataclasses import dataclass

import numpy as np

from frccad.checks.context import Context
from frccad.checks.fastening import BLOCKED_VOLUME, _grips, _short, _Study, _study
from frccad.checks.findings import Finding, Method, check, error, info, unresolved, warning
from frccad.checks.geometry import RETAINED, End, Kept, category_of, end_of, is_bearing, kept_by_tags
from frccad.checks.structure import joins_of
from frccad.core.assembly import Assembly, Join, Placed
from frccad.core.frames import Frame, Vec3
from frccad.core.interfaces import HolePattern
from frccad.core.part import Origin
from frccad.generators.fastening import screw_seat
from frccad.parts.battery import BatteryStrap
from frccad.parts.belts import Belt
from frccad.parts.chain import Chain
from frccad.parts.controllers import VortexBack
from frccad.parts.electrical import Wire
from frccad.parts.fasteners import HARDWARE
from frccad.parts.planetary import PlanetaryBase
from frccad.parts.swerve import MK4iBody

Joined = list[tuple[str, Join, End, End]]
Parts = Mapping[str, Placed]

# A unit built round one of these is held together by its kit's own screws, which are not drawn.
KITS = (PlanetaryBase, MK4iBody, VortexBack)
DRIVES = frozenset({"motor", "motor_controller", "gearbox", "gear_stage", "swerve_module"})  # in the catalog
LEAVES = 3.0  # mm: a part that can move this far off the line of its joint is not guided by anything


class _Ties:
    """Parts sorted into sets that hold together."""

    def __init__(self, paths: Iterable[str]) -> None:
        self._up = {p: p for p in paths}

    def top(self, path: str) -> str:
        while self._up[path] != path:
            path = self._up[path]
        return path

    def tie(self, a: str, b: str) -> None:
        if a in self._up and b in self._up:
            self._up[self.top(a)] = self.top(b)

    def tied(self, a: str, b: str) -> bool:
        return self.top(a) == self.top(b)

    def sets(self) -> list[list[str]]:
        out: dict[str, list[str]] = defaultdict(list)
        for path in self._up:
            out[self.top(path)].append(path)
        return list(out.values())


@dataclass(frozen=True, slots=True)
class _Loose:
    """A part that nothing holds, what it was put on, the joint between them, and what is fastened to it."""

    path: str
    on: str | None
    joint: str = ""
    along: tuple[str, ...] = ()


@check(
    "fastening.held",
    "Every part is held by something other than contact",
    Method.MESH,
    assumes=[
        "a screw, rivet, thread, press fit, bearing in its hole, or hub on a shaft holds what it joins",
        "the screws of its own kit hold a gearbox, a Vortex or a swerve module together. They are not drawn",
        f"what a tag such as '{RETAINED}: two cable ties' says is true, of that part and what it was put on. "
        "The report lists them",
    ],
    limits=[
        "one screw is enough, except for a motor or gearbox: it does not judge whether any other part can "
        "turn on it, or how strong it is",
        "sliding along a shaft is judged by power.retention, and a screw without a thread by "
        "fastening.engagement",
        "does not look at wires, screws, nuts and washers",
        "misses a gearbox without screws when its output is fixed to something that is held",
    ],
)
def held(ctx: Context) -> Iterator[Finding]:
    study, joins = _study(ctx), joins_of(ctx.assembly)
    parts = {
        p.path: p for p in study.parts
        if p.part.origin is not Origin.REFERENCE and not isinstance(p.part, Wire)
    }  # fmt: skip
    joins = [j for j in joins if j[2].path in parts and j[3].path in parts]
    for _ in ctx.examine(p for p in parts.values() if not isinstance(p.part, HARDWARE)):
        pass
    said = kept_by_tags(ctx.assembly)
    firm, ties = _firm(study, joins, parts, said), _firm(study, joins, parts, said)
    _turning(study, joins, parts, ties, said)
    loose = _apart(ctx.assembly, parts, ties)
    screwed = _screwed(joins)
    names = {path for x in loose for path in (x.path, x.on)}
    loose += [
        _Loose(path, on) for path, on in screwed.items() if not firm.tied(path, on) and not names & {path, on}
    ]  # its shaft holds it up, and it turns with the shaft
    yield from _report(loose, parts, screwed, {k.path: k.by for k in said if k.on is None})
    tagged = {k.path for k in said}
    yield from _one_screw(study, joins, parts, {p: on for p, on in screwed.items() if p not in tagged})
    if said:
        ways: dict[str, list[str]] = defaultdict(list)
        for k in said:
            ways[k.by or "the design does not say by what"].append(k.path)
        yield info(
            f"{_count(len(said), 'is', 'are')} held by something that is not drawn, so look at the robot: "
            + "; ".join(f"{_short(paths)} ({words})" for words, paths in ways.items()),
            *sorted(tagged),
        )


# What holds --------------------------------------------------------------------------------------------


def _firm(
    study: _Study, joins: Joined, parts: Parts, said: list[Kept], but: Collection[str] = ()
) -> _Ties:  # fmt: skip
    """Parts that hold together and do not turn on each other. What only parts in ``but`` hold is not."""
    out = _Ties(parts)
    for f in study.fasteners:
        for path in _grips(f) if _grips(f).isdisjoint(but) else ():
            out.tie(f.path, path)
    hung = set()
    for _, join, a, b in joins:
        if a.path in but or b.path in but:
            continue
        belt = next((e.path for e in (a, b) if isinstance(e.part, (Belt, Chain))), None)
        if belt is not None:  # it hangs on a wheel, and holds none of them
            if belt not in hung:
                out.tie(a.path, b.path)
            hung.add(belt)
        elif join.contact in ("press", "thread") or (
            join.style == "axis" and join.contact not in ("clear", "mesh") and not join.joint
            and not is_bearing(a.part) and not is_bearing(b.part)
        ):  # fmt: skip
            out.tie(a.path, b.path)
    for a, b in _undrawn(study, parts):
        out.tie(a, b)
    for k in said:
        if k.on is not None and not k.turns:
            out.tie(k.path, k.on)
    return out


def _undrawn(study: _Study, parts: Parts) -> Iterator[tuple[str, str]]:
    """What is held by the screws of a kit, or by a strap that goes round it."""
    bought = [p for p in parts.values() if p.part.origin is Origin.BOUGHT]
    for p in bought:
        if isinstance(p.part, BatteryStrap):
            yield from ((p.path, path) for path in _inside(study, p))
        elif isinstance(p.part, KITS):
            unit = p.path.rpartition("/")[0]
            if unit:
                yield from ((p.path, q.path) for q in bought if q.path.startswith(f"{unit}/"))
            elif len(bought) == len(parts):  # the design is that unit, and not a robot
                yield from ((p.path, q.path) for q in bought)


def _turning(study: _Study, joins: Joined, parts: Parts, ties: _Ties, said: list[Kept]) -> None:
    """Add what holds a part and lets it turn or slide: bearings, and joints that something guides."""
    for k in said:
        if k.on is not None:
            ties.tie(k.path, k.on)
    for _, join, a, b in joins:
        if join.contact != "clear" and (is_bearing(a.part) or is_bearing(b.part)):
            ties.tie(a.path, b.path)
    for _, join, a, b in joins:
        if join.joint and not ties.tied(a.path, b.path):
            moving, still = ([p for p in parts.values() if ties.tied(p.path, e.path)] for e in (a, b))
            if _guided(study, moving, still, (parts[b.path].frame @ b.frame).z_axis):
                ties.tie(a.path, b.path)


def _inside(study: _Study, loop: Placed) -> list[str]:
    """The parts that a strap goes round."""
    ring = study.scene._manifold(loop)
    if ring is None:
        return []
    window = ring.hull() - ring
    x0, y0, z0, x1, y1, z1 = window.bounding_box()
    return [
        p.path
        for p in study.near((x0, y0, z0), (x1, y1, z1))
        if (solid := study.scene._manifold(p)) is not None and (window ^ solid).volume() > BLOCKED_VOLUME
    ]


def _guided(study: _Study, moving: list[Placed], still: list[Placed], axis: Vec3) -> bool:
    """Whether a body stays on the line of its joint: something stops it in every direction across it."""
    line = Frame.looking((0.0, 0.0, 0.0), axis)
    boxes = study.scene.boxes(still)
    pairs = []
    for part, box in zip(moving, study.scene.boxes(moving), strict=True):
        near = np.all((boxes[:, :3] <= box[3:] + LEAVES) & (boxes[:, 3:] >= box[:3] - LEAVES), axis=1)
        a = study.scene._manifold(part) if near.any() else None
        others = [study.scene._manifold(still[j]) for j in np.flatnonzero(near)] if a is not None else []
        pairs += [(a, b, (a ^ b).volume()) for b in others if b is not None]

    def stopped(x: float, y: float) -> bool:
        way = line.direction((LEAVES * x, LEAVES * y, 0.0))
        return any((a.translate(way) ^ b).volume() > before + BLOCKED_VOLUME for a, b, before in pairs)

    return all(stopped(x, y) for x, y in ((1, 0), (-1, 0), (0, 1), (0, -1)))


# What does not -----------------------------------------------------------------------------------------


def _apart(assembly: Assembly, parts: Parts, ties: _Ties) -> list[_Loose]:
    """Every set of parts that nothing ties to the rest, named after the part that the design put down."""
    seats = _seats(assembly)
    bottom: list[_Loose] = []  # what does not stand on another set, such as the frame
    resting: list[_Loose] = []
    for group in ties.sets():
        real = [p for p in group if not isinstance(parts[p].part, HARDWARE)]
        if not real:
            continue  # the other checks look at loose screws and nuts
        on = [(p, *seats[p]) for p in real if seats[p][0] in parts and not ties.tied(p, str(seats[p][0]))]
        if on:
            path, under, joint, _ = min(on, key=lambda s: not s[3])
            resting.append(_Loose(path, under, joint, tuple(p for p in real if p != path)))
        else:
            bottom.append(_Loose(real[0], None, "", tuple(real[1:])))
    if not bottom and resting:  # each stands on another, so the largest counts as the robot
        bottom = [resting.pop(max(range(len(resting)), key=lambda i: len(resting[i].along)))]
    return resting + sorted(bottom, key=lambda x: len(x.along))[:-1]


def _seats(
    assembly: Assembly, prefix: str = "", outer: str | None = None
) -> dict[str, tuple[str | None, str, bool]]:
    """For each part: what it was put on, by which joint, and whether that very part was joined to it."""
    out: dict[str, tuple[str | None, str, bool]] = {}
    for node in assembly.nodes.values():
        join = node.placed_by
        on = outer if join is None else end_of(prefix, join.fixed).path
        if isinstance(node.item, Assembly):
            out |= _seats(node.item, f"{prefix}{node.name}/", on)
        else:
            out[prefix + node.name] = on, "", False
        if join is not None:
            out[end_of(prefix, join.moving).path] = on, join.joint.name if join.joint else "", True
    return out


def _screwed(joins: Joined) -> dict[str, str]:
    """Bought parts that lie on another part with the holes that their maker put there for screws."""
    out: dict[str, str] = {}
    for _, join, a, b in joins:
        if join.style != "face" or join.contact == "clear" or join.joint:
            continue
        for one, other in ((a, b), (b, a)):
            spec = one.interface.spec
            holes = isinstance(spec, HolePattern) and bool(spec.hole.thread or spec.hole.for_fastener)
            small = any(isinstance(e.part, HARDWARE) or is_bearing(e.part) for e in (a, b))
            if holes and not small and one.part.origin is Origin.BOUGHT:
                out.setdefault(one.path, other.path)
    return out


def _one_screw(study: _Study, joins: Joined, parts: Parts, screwed: Mapping[str, str]) -> Iterator[Finding]:
    """Motors and gearboxes on a single screw. The mount has to take all their torque, and they turn on it."""
    kit = _Ties(parts)
    for a, b in _undrawn(study, parts):
        kit.tie(a, b)
    for path, on in screwed.items():
        if category_of(parts[path].part) not in DRIVES or kit.tied(path, on):
            continue
        mine = {p for p in parts if kit.tied(path, p)}
        rest = {p for p in parts if not isinstance(parts[p].part, HARDWARE)} - mine
        screws = [f for f in study.fasteners if _grips(f) & mine and _grips(f) & rest]
        if len(screws) > 1:  # what hangs on the gearbox by some of them does not keep it from turning
            alone = _firm(study, joins, parts, [], but=mine)
            screws = [f for f in screws if any(alone.tied(p, on) for p in _grips(f) & rest)]
        if len(screws) == 1:
            yield warning(
                f"a single screw, {screws[0].path}, holds {path} to {on}. Only the friction under its head "
                "keeps the housing from turning round it when the motor pulls",
                path, on, screws[0].path, at=screws[0].at,
                fix="fasten() it through every hole of its mount, and through two at the very least",
            )  # fmt: skip


SAY_SO = f'say so with a tag: add(..., tags={{"{RETAINED}: two cable ties"}})'


def _report(
    loose: list[_Loose], parts: Parts, screwed: Mapping[str, str], lost: Mapping[str, str]
) -> Iterator[Finding]:
    """One finding for each loose part. Bought parts of one kind, and copies of one made part, share one.

    ``lost`` are the tags of parts, or of whole subassemblies, that were never put on anything.
    """
    kinds: dict[tuple[str, str], list[_Loose]] = defaultdict(list)
    speaks = {id(x): tag for tag in lost if (x := _spoken_for(tag, loose, parts))}
    for x in loose:
        if tag := speaks.get(id(x)):
            yield _held_to_what(x, tag, lost[tag], parts)
            continue
        part = parts[x.path].part
        seat = screw_seat(part)
        ours = any(parts[p].part.origin is not Origin.BOUGHT for p in (x.path, *x.along))
        kind = "made" if ours else "bought"
        if x.joint:
            kind = "joint"
        elif x.path in screwed:
            kind = "unmeasured" if seat is not None and seat.value is None else "screws"
        kinds[kind, part.key if ours else type(part).__name__].append(x)
    for (kind, _), same in kinds.items():
        yield _finding(kind, same, parts)


def _spoken_for(tag: str, loose: list[_Loose], parts: Parts) -> _Loose | None:
    """The loose set that a tag on nothing is about: the body of what has the tag, and not a part in it."""
    within = {p for p in parts if f"{p}/".startswith(f"{tag}/")}
    apart = [x for x in loose if x.path in within]
    body = max((x for x in apart if x.on not in within), key=lambda x: len(x.along), default=None)
    held = within - {p for x in apart for p in (x.path, *x.along)}
    held = {p for p in held if not isinstance(parts[p].part, HARDWARE)}
    return body if body is not None and len(held) <= len(body.along) else None


def _held_to_what(x: _Loose, tagged: str, by: str, parts: Parts) -> Finding:
    return unresolved(
        f"{tagged} has the tag {RETAINED + (by and f': {by}')!r}, and nothing says what that holds it to, "
        "because it was placed by numbers",
        x.path, *x.along, at=parts[x.path].frame.origin,
        fix="mount() it on the part that it is held to, in place of add(..., at=...)",
    )  # fmt: skip


def _finding(kind: str, same: list[_Loose], parts: Parts) -> Finding:
    first, one = same[0], len(same) == 1
    it, names = "it" if one else "them", _short([x.path for x in same])
    on = (first.on or "any other part") if one else "what they were put on"
    more = sum(len(x.along) for x in same)
    if more:
        names += f", with the {_count(more, 'that is', 'that are')} fastened to {it},"
    paths = [p for x in same for p in (x.path, *x.along)]
    at = parts[first.path].frame.origin
    if kind == "joint":
        return unresolved(
            f"nothing drawn keeps {names} on the joint {first.joint!r}: no bearing, axle or guide stops it "
            f"from coming off {on}",
            *paths, at=at, fix=f"add what guides it. If something that is not drawn does, {SAY_SO}",
        )  # fmt: skip
    if kind == "unmeasured":
        return unresolved(
            f"no screw holds {names} to {on}. Nobody has measured how thick it is under the heads of its "
            "screws, so none can be chosen",
            *paths, at=at,
            fix="measure from its base to where a head rests, and add screw_seat_height to its mount in the "
            "catalog. Then fasten() finds the screws",
        )  # fmt: skip
    if kind == "screws":
        return error(
            f"no screw holds {names} to {on}: its mounting holes are not used",
            *paths, at=at, fix=f"fasten() {it} after mount(). If something else holds {it}, {SAY_SO}",
        )  # fmt: skip
    if kind == "made":
        return error(
            f"nothing holds {names} to {on}: no screw, rivet, press fit or shaft joins them",
            *paths, at=at,
            fix=f"fasten() or rivet() {it} after mount(). If glue or a strap holds {it}, {SAY_SO}",
        )  # fmt: skip
    return unresolved(
        f"nothing drawn holds {names} to {on}, and the design does not say what does",
        *paths, at=at, fix=f"add its screws. If a cable tie, glue or its own nut holds {it}, {SAY_SO}",
    )  # fmt: skip


def _count(n: int, one: str, many: str) -> str:
    return f"1 part {one}" if n == 1 else f"{n} parts {many}"
