"""In which order an assembly goes together, found by taking it apart.

A part comes off when no fastener that is still in holds it, a tool gets to those fasteners, and it can move
away in a straight line. The last part to come off is the first to put down. :func:`build_orders` gives an
order for each subassembly, and one for the whole at the end::

    for order in build_orders(Context(robot)):
        for move in order.moves:
            print(move.name, [f.path for f in move.fasteners])

A subassembly is built apart when it comes off as one piece. A roller whose shaft runs through two side plates
does not, so its parts are put in one by one. A tube with its endcaps is one piece too: each cap goes in from
its own end, on the bench. So is a tube with the loose sleeves inside it, when they do not go in later. What
does not come apart is left in ``together``: nobody has found an order for it, and the sheet says so.

Where there is a choice, what stays behind still hangs together. So a part goes on where something is already
there to touch it. ``Order.touching`` says what touches what, so that a sheet can say when that is not so.

The screws in the hubs of a roller tube are not in the model. Its silicone sleeve covers them, so the sleeve
goes on after the tube and both hubs.
"""

from __future__ import annotations

import math
from collections.abc import Container, Iterator, Mapping, Sequence
from dataclasses import dataclass, field
from typing import Any

import numpy as np

from frccad.checks.context import Context
from frccad.checks.fastening import (
    BLOCKED_VOLUME,
    LOOSE,
    _Fastener,
    _head,
    _in_the_way,
    _Layer,
    _no_tool,
    _study,
)
from frccad.core.assembly import Assembly, Placed
from frccad.core.frames import Vec3
from frccad.core.interfaces import Shaft
from frccad.core.part import Mirrored, Origin, Part
from frccad.parts.battery import BatteryStrap
from frccad.parts.belts import Belt, LoopPart
from frccad.parts.chain import Chain
from frccad.parts.collars import ToothedWheel
from frccad.parts.electrical import Wire
from frccad.parts.fasteners import HARDWARE, HeatSetInsert, RivetNut, TeeNut
from frccad.parts.gussets import TubePlug
from frccad.parts.rollers import RollerHub, RollerTube, SiliconeSleeve
from frccad.parts.stock import RectTube

PRESSED_IN = (HeatSetInsert, RivetNut, TeeNut)  # these are in their part before anything is bolted to it
OPENS = (Chain, BatteryStrap, Wire)  # at a master link, a buckle or a connector, so nothing holds them in
SMALL = (
    30  # parts, without hardware. A larger subassembly is always built apart: it is too much for one sheet
)
BENDS = (*OPENS, Belt)  # out of the way of a rigid part
TOUCH = 0.3  # mm between two parts that still count as touching


@dataclass(frozen=True, slots=True)
class Move:
    """One piece that goes on, with what fastens it to the pieces that are already there."""

    name: str  # path of the part or subassembly
    parts: tuple[Placed, ...]
    group: str  # what the piece belongs to: a plate, for the sleeves and screws that are there for the plate
    way: Vec3 | None = None  # it comes off this way, so it comes in along the opposite. None: it bends in
    fasteners: tuple[_Fastener, ...] = ()
    covered_by: tuple[
        str, ...
    ] = ()  # pieces that go on later and are in the way of its fasteners or their tool
    first: tuple[Move, ...] = ()  # what goes into a tube on the bench: loose sleeves, and then its endcaps

    @property
    def screws(self) -> tuple[_Fastener, ...]:
        """Its fasteners, with those of what went into it first."""
        return (*(f for m in self.first for f in m.fasteners), *self.fasteners)


@dataclass(frozen=True, slots=True)
class Order:
    path: str  # of the subassembly, or "" for the whole
    moves: tuple[Move, ...]
    together: tuple[Move, ...] = ()  # what did not come apart: these go on at the same time, before the moves
    touching: Mapping[str, frozenset[str]] = field(
        default_factory=dict
    )  # by name, the rigid pieces it touches

    @property
    def parts(self) -> list[Placed]:
        return [p for m in (*self.together, *self.moves) for p in m.parts]

    @property
    def fasteners(self) -> list[_Fastener]:
        return [f for m in (*self.together, *self.moves) for f in m.screws]


@dataclass(eq=False, slots=True)
class _Piece:
    name: str
    parts: list[Placed]
    rank: int  # its place in the design, where the author named the main things first
    group: str
    solid: Any = None  # of its rigid parts
    box: Any = None  # and the box round them. None for what bends out of the way
    thin: float = 0.0  # the least size of its thinnest part, so that a step never jumps over it
    ways: list[Any] = field(default_factory=list)
    away: Any = None  # from the face or along the shaft that it was put on
    on: set[str] = field(default_factory=set)  # what a belt, a chain or a silicone sleeve goes round
    carries: set[str] = field(default_factory=set)  # what sits on it, when it is a shaft
    held_by: set[str] = field(default_factory=set)
    stops: set[str] = field(default_factory=set)  # what stopped it when it was last tried
    stopped: dict[Vec3, set[str]] = field(default_factory=dict)  # the same, for each way
    stops_slanting: set[str] = field(default_factory=set)  # and in the directions between its own
    touches: set[str] = field(default_factory=set)
    first: list[Move] = field(default_factory=list)


def build_orders(ctx: Context) -> list[Order]:
    """The order in which each subassembly goes together, and at the end the whole."""
    return list(_orders(_study(ctx), ctx.assembly, "", frozenset()))


def _orders(study: Any, root: Assembly, path: str, extra: frozenset[str]) -> Iterator[Order]:
    """``extra`` are paths from outside the subassembly that only go in while it is built."""
    blocks = _inside(root, path)
    whole = {b for b in blocks if _is_bought(root, b)}
    joins_in: dict[str, set[str]] = {}
    best: tuple[Order, frozenset[str], dict[str, set[str]]] | None = None
    alone: frozenset[str] = frozenset()  # endcaps that go in later: something else goes into the tube first
    bench: frozenset[str] = frozenset()  # sleeves that go into their tube on the bench: later is too late
    while True:
        order, stuck = _take_apart(study, root, path, extra, blocks, joins_in, alone, bench)
        if best is None or not stuck:  # taking blocks apart is only worth it when everything comes off
            best = order, blocks, dict(joins_in)
        if caps := [cap.name for p in stuck for cap in p.first if cap.name not in bench]:
            for cap in caps:
                _, left = _take_apart(study, root, path, extra, blocks, joins_in, alone | {cap}, bench)
                if len(left) < len(stuck):
                    caps = [cap]
                    break
            alone |= {*caps}
            continue
        if sleeves := ({p.name for p in stuck} & _in_tubes(study).keys()) - bench:
            bench |= sleeves
            continue
        shut = [p for p in stuck if p.name in blocks - whole]
        loose = {p.name for p in stuck} - {p.name for p in shut}
        if not shut:
            break
        if len(shut) == 1 and not order.together[-1].fasteners and loose.isdisjoint(blocks):
            joins_in[shut[0].name] = joins_in.get(shut[0].name, set()) | loose  # it is built round them
            continue
        small = [p for p in shut if sum(not isinstance(q.part, HARDWARE) for q in p.parts) <= SMALL]
        if not small:
            break
        for p in small:
            blocks = (blocks - {p.name}) | _inside(root, p.name)
        whole |= {b for b in blocks if _is_bought(root, b)}
    order, blocks, joins_in = best
    for block in sorted(blocks - whole):
        yield from _orders(study, root, block, frozenset(joins_in.get(block, ())))
    yield order


def _inside(root: Assembly, path: str) -> frozenset[str]:
    home = root.find(path).item if path else root
    assert isinstance(home, Assembly)
    return frozenset(
        f"{path}/{n.name}".lstrip("/") for n in home.nodes.values() if isinstance(n.item, Assembly)
    )


def _is_bought(root: Assembly, path: str) -> bool:
    """A motor on its gearbox goes together as its maker says, so it is one piece here."""
    item = root.find(path).item
    return isinstance(item, Assembly) and all(p.part.origin is Origin.BOUGHT for p in item.parts())


def _take_apart(
    study: Any, root: Assembly, path: str, extra: frozenset[str], blocks: frozenset[str],
    joins_in: Mapping[str, set[str]], alone: Container[str], bench: Container[str],
) -> tuple[Order, list[_Piece]]:  # fmt: skip
    """The order for one level, and the pieces that did not come apart."""
    owner = _owners(study, path, extra, blocks, joins_in)
    fasteners = {f.path: f for f in study.fasteners if owner.get(f.path) == f.path}
    pieces = _pieces(study, root, path, owner, fasteners)
    for piece in pieces.values():
        _measure(study, piece)
        piece.away = _away(piece)
    inside = {sleeve: tube for sleeve, tube in _in_tubes(study).items() if sleeve in bench}
    for tube, first in _on_the_bench(pieces, fasteners, alone, inside).items():
        pieces[tube].first = first
        for m in first:
            owner[m.name] = tube
            pieces[tube].parts += pieces.pop(m.name).parts
            for f in m.fasteners:
                del fasteners[f.path]
        _measure(study, pieces[tube])
    for piece in pieces.values():
        part = piece.parts[0]
        round_it: list[Placed] = []
        if isinstance(part.part, LoopPart):
            round_it = wheels_of(study, part)
        elif isinstance(real(part), SiliconeSleeve):
            round_it = [p for p in study.parts if _is_round(study, part, p)]
            round_it += [hub for p in round_it for hub in hubs_in(p, study.parts)]
        piece.on = {owner.get(p.path, "") for p in round_it} & pieces.keys() - {piece.name}
    _find_touching(pieces)
    for p in study.parts:
        under, name = owner.get(on_shaft(p) or ""), owner.get(p.path)
        if under in pieces and name in pieces and name != under:
            pieces[under].carries.add(name)
    waits: dict[str, set[str]] = {}
    for f in fasteners.values():
        held = {owner[q] for q in holds(f) if q in owner} & pieces.keys()
        for name in held:
            pieces[name].held_by.add(f.path)
        waits[f.path] = {owner[q] for q in _covers(study, f) if q in owner} & pieces.keys() - held
    return _come_off(path, pieces, fasteners, waits)


def _owners(
    study: Any, path: str, extra: frozenset[str], blocks: frozenset[str], joins_in: Mapping[str, set[str]]
) -> dict[str, str]:
    """By the path of each part at this level, the piece that it is in."""
    adopted = {name: block for block, names in joins_in.items() for name in names}
    owner: dict[str, str] = {}
    for p in study.parts:
        if p.path.startswith(f"{path}/" if path else "") or p.path in extra:
            inside = next((b for b in blocks if p.path.startswith(f"{b}/")), "")
            owner[p.path] = inside or adopted.get(p.path) or p.path
    for p in study.parts:
        if isinstance(p.part, PRESSED_IN) and owner.get(p.path) == p.path:
            owner[p.path] = owner.get(put_on(p) or "") or p.path
    return owner


def _pieces(
    study: Any, root: Assembly, path: str, owner: dict[str, str], fasteners: dict[str, _Fastener]
) -> dict[str, _Piece]:
    """Everything but the fasteners, with their own nuts and washers."""
    paths = {q for f in fasteners.values() for q in (f.path, *f.own)}
    paths -= {w.path for f in fasteners.values() for w in between(f)}
    hardware = {q for q in paths if not isinstance(root.find(q).item, PRESSED_IN)}
    pieces: dict[str, _Piece] = {}
    for i, p in enumerate(study.parts):
        name = owner.get(p.path)
        if not name or p.path in hardware:
            continue
        if name not in pieces:
            home = name.rpartition("/")[0]
            deeper = home != path and home.startswith(path) and name == p.path
            pieces[name] = _Piece(name, [], i, home if deeper else group_of(root, name))
        pieces[name].parts.append(p)
    return pieces


def _come_off(
    path: str, pieces: dict[str, _Piece], fasteners: dict[str, _Fastener], waits: dict[str, set[str]]
) -> tuple[Order, list[_Piece]]:
    left, moves, group = dict(pieces), [], ""
    size = {p.rank: _diagonal(p) for p in pieces.values()}
    base = min(rank for rank in size if size[rank] >= max(size.values()) / 3)  # not a pad or a spacer

    def turn(p: _Piece) -> tuple[bool, bool, bool, bool, bool, int]:
        """Keep what the author put down first, a shaft while something is on it, and what others hang on.

        Then take off what touches nothing any more: whoever puts it on has to hold it in the air. Then stay
        with one thing. A bearing in a tube is not a shaft: it takes two pieces to make one.
        """
        carries = len(p.carries) > 1 and bool(p.carries & left.keys())
        rests = p.box is None or bool(p.touches & left.keys())
        return p.rank == base, carries, rests, _falls_apart(p, left), p.group != group, -p.rank

    while len(left) > 1:
        covers = [p for p in left.values() if isinstance(real(p.parts[0]), (Chain, SiliconeSleeve))]
        covered = {name for p in covers for name in p.on}
        ready = [
            p for p in left.values()
            if p.name not in covered  # the chain or the sleeve goes round it, so that comes off first
            and not any(waits[f] & left.keys() for f in p.held_by & fasteners.keys())
        ]  # fmt: skip
        ready.sort(key=turn)
        for piece, slant in [(p, False) for p in ready] + [(p, True) for p in ready]:
            stops = piece.stops_slanting if slant else piece.stops
            if stops and stops <= left.keys():
                continue  # what stopped it is still there
            way, found = _way_off(piece, [p for p in left.values() if p is not piece], slant)
            if not found:
                break
            stops.clear()
            stops |= found
        else:
            break
        gone = [fasteners.pop(f) for f in sorted(piece.held_by & fasteners.keys())]
        in_the_way = {name for f in gone for name in waits[f.path]}
        moves.append(Move(
            piece.name, tuple(piece.parts), piece.group, way, tuple(gone), tuple(sorted(in_the_way)),
            tuple(piece.first),
        ))  # fmt: skip
        del left[piece.name]
        group = piece.group
    moves.reverse()
    rest = sorted(left.values(), key=lambda p: p.rank)
    last = [
        Move(
            p.name, tuple(p.parts), p.group, None, tuple(fasteners.values()) if p is rest[-1] else (),
            first=tuple(p.first),
        )
        for p in rest
    ]  # fmt: skip
    touching = {p.name: frozenset(p.touches) for p in pieces.values()}
    if len(rest) == 1:
        return Order(path, (*last, *moves), touching=touching), []
    return Order(path, tuple(moves), tuple(last), touching), rest


def _diagonal(piece: _Piece) -> float:
    return 0.0 if piece.box is None else float(np.linalg.norm(piece.box[3:] - piece.box[:3]))


def _falls_apart(piece: _Piece, left: Mapping[str, _Piece]) -> bool:
    """Whether the pieces that touch this one no longer hang together without it."""
    around = piece.touches & left.keys()
    if len(around) < 2:
        return False
    seen = {min(around)}
    todo = [*seen]
    while todo and not around <= seen:
        new = (left[todo.pop()].touches & left.keys()) - seen - {piece.name}
        seen |= new
        todo += new
    return not around <= seen


def group_of(root: Assembly, path: str) -> str:
    """The name that a piece shares with its neighbours: ``drive`` for ``drive_belt`` and ``drive_plate``."""
    where, _, name = path.rpartition("/")
    home = root.find(where).item if where else root
    assert isinstance(home, Assembly)
    words = name.split("_")
    for i in range(1, len(words)):
        start = "_".join(words[:i])
        if isinstance(getattr(home.nodes.get(start), "item", None), Assembly):
            continue  # the parts of that subassembly are inside it
        if any(n != name and n.startswith(f"{start}_") for n in home.nodes):
            return f"{where}/{start}".lstrip("/")
    return path


def on_shaft(p: Placed) -> str | None:
    """The path of the part along whose axis a part was put."""
    join = p.node.placed_by
    return put_on(p) if join is not None and join.style == "axis" else None


def put_on(p: Placed) -> str | None:
    """The path of the part that a part was put on. It may lie deep in a subassembly."""
    join = p.node.placed_by
    if join is None or join.moving.node is not p.node:
        return None
    ref, path = join.fixed, p.path.rpartition("/")[0]
    while True:
        path = f"{path}/{ref.node.name}".lstrip("/")
        if not isinstance(ref.node.item, Assembly):
            return path
        ref = ref.node.item.exposed[ref.name]


def gripped(f: _Fastener) -> list[_Layer]:
    """The parts that a fastener really goes through or into, from its head to its tip.

    What lies over the head or past the tip is not one of them. A part whose hole lets the head, the washers
    and the nut through is not either, unless it lies between two others that press on it.
    """
    on = [n for n in f.layers if any(min(b, f.tip) - max(a, 0.0) > 0.05 for a, b in n.walls)]
    ends = [w for n in on if not f.falls_through(n) for w in n.walls]

    def pressed(n: _Layer) -> bool:
        top, bottom = n.walls[0][0], n.walls[-1][1]
        return any(abs(b - top) < LOOSE for _, b in ends) and any(abs(a - bottom) < LOOSE for a, _ in ends)

    return [n for n in on if not f.falls_through(n) or pressed(n)]


def between(f: _Fastener) -> list[Placed]:
    """The washers that lie between two parts. Those go in with the parts, and not with the screw."""
    walls = [w for n in gripped(f) for w in n.walls]
    if not walls:
        return []
    start, end = min(a for a, _ in walls), max(b for _, b in walls)
    return [p for p, (a, b) in f.washers if (a + b) / 2 > start and (a + b) / 2 < end]


def holds(f: _Fastener) -> set[str]:
    """Paths of what a fastener goes through or threads into, without its own nut and washers."""
    return {p.path for p in (*(n.placed for n in gripped(f)), *between(f))} | {h.path for h in f.holders}


def _covers(study: Any, f: _Fastener) -> set[str]:
    """What has to be off before the fastener goes in and a tool gets to it, as the access check asks."""
    top, radius = _head(f)
    covers = {*_in_the_way(study, f, radius, -f.tip - top, -0.02)}
    problem = _no_tool(study, f, covers)
    return covers | problem[1] if problem else covers


def _measure(study: Any, piece: _Piece) -> None:
    """Give a piece one solid for all its rigid parts, its box, and the ways to try."""
    import manifold3d

    rigid = [p for p in piece.parts if not isinstance(p.part, BENDS)]
    if not rigid:
        return
    boxes = study.scene.boxes(rigid)
    piece.box = np.concatenate([boxes[:, :3].min(axis=0), boxes[:, 3:].max(axis=0)])
    solids = [study.scene._manifold(p) for p in rigid]
    if all(s is not None for s in solids):
        several = len(solids) > 1
        piece.solid = (
            manifold3d.Manifold.batch_boolean(solids, manifold3d.OpType.Add) if several else solids[0]
        )
    main = [p for p in rigid if not isinstance(p.part, HARDWARE)] or rigid
    piece.thin = min(min(high - low for low, high in zip(*p.part.bounds(), strict=True)) for p in main)
    axes = rigid[0].frame.matrix[:3, :3].T
    piece.ways = [*axes, *(-axes)]


def _away(piece: _Piece) -> Any:
    """The way from the face, or along the shaft, that a piece was put on. None when it has a fixed place."""
    if len(piece.parts) > 1:
        return None
    node, frame = piece.parts[0].node, piece.parts[0].frame
    join = node.placed_by
    if join is None or join.moving.node is not node:
        return None
    way = np.array((frame @ join.moving.frame).z_axis)
    return -way if join.style == "face" else way


def _on_the_bench(
    pieces: Mapping[str, _Piece], fasteners: Mapping[str, _Fastener], alone: Container[str],
    inside: Mapping[str, str],
) -> dict[str, list[Move]]:  # fmt: skip
    """By tube, what goes into it on the bench: the sleeves of ``inside``, and then its endcaps.

    An endcap only ever goes in from its own end, and is screwed in.
    """
    out: dict[str, list[Move]] = {}
    for p in sorted(pieces.values(), key=lambda p: isinstance(p.parts[0].part, TubePlug)):
        is_cap = isinstance(p.parts[0].part, TubePlug)
        tube = pieces.get((put_on(p.parts[0]) if is_cap else inside.get(p.name)) or "")
        if tube is None or p.solid is None or tube.solid is None or p.name in alone:
            continue
        if is_cap:
            middle = (p.box[:3] + p.box[3:] - tube.box[:3] - tube.box[3:]) / 2
            p.ways = [max(p.ways, key=lambda w: float(w @ middle))]
        way, stops = _way_off(p, [tube], slant=False)
        if not stops:
            own = [f for f in fasteners.values() if p.name in holds(f) and holds(f) <= {p.name, tube.name}]
            out.setdefault(tube.name, []).append(Move(p.name, tuple(p.parts), "", way, tuple(own)))
    return out


def _in_tubes(study: Any) -> dict[str, str]:
    """By sleeve, the tube that it is inside of, on a screw that goes through both walls of the tube."""
    out = {}
    for f in study.fasteners:
        on = gripped(f)
        for tube in (n for n in on if isinstance(real(n.placed), RectTube) and len(n.walls) > 1):
            top, bottom = tube.walls[0][0] - LOOSE, tube.walls[-1][1] + LOOSE
            inside = (n for n in on if n is not tube and n.walls[0][0] > top and n.walls[-1][1] < bottom)
            out |= {n.placed.path: tube.placed.path for n in inside}
    return out


def real(p: Placed) -> Part:
    """The part, or the one that it is the mirror image of."""
    return p.part.base if isinstance(p.part, Mirrored) else p.part


def hubs_in(tube: Placed, parts: Sequence[Placed]) -> list[Placed]:
    """The hubs in the ends of a roller tube or a winch drum: the middle of their plug is inside it."""
    body, out = real(tube), []
    for p in parts:
        hub = real(p)
        if not isinstance(body, RollerTube) or not isinstance(hub, RollerHub):
            continue
        plug = hub.interface("plug")
        assert isinstance(plug.spec, Shaft)
        middle = (p.frame @ plug.frame).point((0, 0, plug.spec.length / 2))
        x, y, z = tube.frame.inverse().point(middle)
        if math.hypot(x, y) < 1 and 0 < z < body.length:
            out.append(p)
    return out


def _is_round(study: Any, sleeve: Placed, tube: Placed) -> bool:
    """Whether a sleeve lies round this tube: its middle is on the tube's axis, between the two ends."""
    body = real(tube)
    if not isinstance(body, RollerTube):
        return on_shaft(sleeve) == tube.path
    low, high = study.scene.boxes([sleeve])[0].reshape(2, 3)
    x, y, z = tube.frame.inverse().point(tuple((low + high) / 2))
    return math.hypot(x, y) < 1 and 0 < z < body.length


def _find_touching(pieces: Mapping[str, _Piece]) -> None:
    """Which rigid pieces touch each other."""
    solid = [p for p in pieces.values() if p.solid is not None]
    boxes = np.array([p.box for p in solid]).reshape(-1, 6)
    for i, p in enumerate(solid):
        low, high = p.box[:3] - TOUCH, p.box[3:] + TOUCH
        near = np.all((boxes[i + 1 :, :3] <= high) & (boxes[i + 1 :, 3:] >= low), axis=1)
        for q in (solid[i + 1 + k] for k in np.flatnonzero(near)):
            if p.solid.min_gap(q.solid, 2 * TOUCH) < TOUCH:
                p.touches.add(q.name)
                q.touches.add(p.name)


def wheels_of(study: Any, loop: Placed) -> list[Placed]:
    """The pulleys of a belt or the sprockets of a chain, from where its loop bends."""
    assert isinstance(loop.part, LoopPart)
    out, here = [], loop.frame.inverse()
    for w in loop.part.wheels:
        middle = np.array(loop.frame.point((w.x, w.y, loop.part.band_width / 2)))
        for p in study.near(middle - 1, middle + 1):
            low, high = study.scene.boxes([p])[0].reshape(2, 3)
            x, y, _ = here.point(tuple((low + high) / 2))
            if isinstance(p.part, ToothedWheel) and math.hypot(x - w.x, y - w.y) < 1:
                out.append(p)
    return out


def _way_off(piece: _Piece, left: Sequence[_Piece], slant: bool) -> tuple[Vec3 | None, set[str]]:
    """The straight way that a piece comes off, and what stops it. Nothing stops it when a way is free."""
    if piece.box is None:  # a belt comes off with one of its pulleys, and the others open
        tight = isinstance(piece.parts[0].part, Belt) and piece.on <= {p.name for p in left}
        return None, set(piece.on) if tight else set()
    others = [p for p in left if p.box is not None]
    if not others:
        return None, set()
    if piece.solid is None:
        return None, {p.name for p in others}
    low, high = piece.box[:3], piece.box[3:]
    boxes = np.array([p.box for p in others])
    far, near = np.maximum(high, boxes[:, 3:].max(axis=0)), np.minimum(low, boxes[:, :3].min(axis=0))
    size = float(np.linalg.norm(far - near))
    ways, away = [], piece.away
    for way in _between_axes(piece.ways) if slant else piece.ways:
        swept = np.minimum(low, low + way * size), np.maximum(high, high + way * size)
        ahead = np.flatnonzero(np.all((boxes[:, :3] <= swept[1]) & (boxes[:, 3:] >= swept[0]), axis=1))
        ways.append((ahead.tolist(), way))
    stops: set[str] = set()
    inside: dict[int, float] = {}  # what they share where they are: a press fit, or a thread

    def last(w: tuple[list[int], Any]) -> tuple[bool, int]:
        return away is None or float(w[1] @ away) < 0.99, len(w[0])

    names = {p.name for p in others}
    for ahead, way in sorted(ways, key=last):  # straight off what it is on, and then the emptiest way
        straight = (float(way[0]), float(way[1]), float(way[2]))
        hit = piece.stopped.get(straight, set())
        if not hit or not hit <= names:  # else what stopped it the last time is still there
            hit = {others[i].name for i in _in_the_path(piece, others, ahead, way, size, inside)}
        if not hit:
            return straight, set()
        piece.stopped[straight] = hit
        stops |= hit
    return None, stops


def _between_axes(ways: Sequence[Any]) -> list[Any]:
    """The directions half way between two of these: a corner gearbox comes off two rails like that."""
    pairs = [a + b for i, a in enumerate(ways) for b in ways[i + 1 :] if abs(float(a @ b)) < 0.5]
    return [p / np.linalg.norm(p) for p in pairs]


def _in_the_path(
    piece: _Piece, others: Sequence[_Piece], ahead: list[int], way: Any, size: float, inside: dict[int, float]
) -> set[int]:
    """What a piece runs into on its way out, in steps that cannot jump over a wall."""
    solid = piece.solid
    whole = (solid + solid.translate(tuple(way * size))).hull()  # at least all that it passes through
    parts: dict[int, Any] = {}  # of the others, what lies in there. That is far less to compare at each step
    for i in ahead:
        other = others[i].solid
        parts[i] = None if other is None else whole ^ other
        if parts[i] is not None and parts[i].volume() <= BLOCKED_VOLUME:
            del parts[i]
    if not parts:
        return set()
    low, high, meets = piece.box[:3], piece.box[3:], list(parts)
    boxes = np.array([others[i].box if p is None else p.bounding_box() for i, p in parts.items()])
    step = max(1.0, min(piece.thin, *(others[i].thin for i in meets)) / 2)
    for moved in np.arange(step, size, step):
        shift = way * moved
        near = np.all((boxes[:, :3] <= high + shift) & (boxes[:, 3:] >= low + shift), axis=1)
        if not near.any():
            continue
        here, hit = solid.translate(tuple(shift)), set()
        for i in (meets[k] for k in np.flatnonzero(near)):
            other = parts[i]
            if i not in inside:
                inside[i] = 0.0 if other is None else (solid ^ other).volume()
            if other is None or (here ^ other).volume() > inside[i] + BLOCKED_VOLUME:
                hit.add(i)
        if hit:
            return hit
    return set()


__all__ = [
    "Move", "Order", "between", "build_orders", "gripped", "holds", "hubs_in", "on_shaft", "put_on",
    "real", "wheels_of",
]  # fmt: skip
