"""Checks on every screw, nut, rivet and screw hole, measured on the placed geometry.

    from frccad.checks import fastening          # importing registers the checks
    from frccad.checks.context import Context
    from frccad.checks.findings import run_checks

    report = run_checks(Context(robot), only=["fastening"])

The checks do not trust how a fastener got there. They look along the axis of each placed screw through the
real shapes, so they find a screw that was right until somebody moved a part or changed a wall.

Options, passed as ``Context(..., options={...})``:

* ``socket_od_mm``: outside diameters of the team's sockets or nut drivers, by wrench size in inches, such as
  ``{"3/8": 14.2}``. No source for these is in the catalog, so tight nuts stay unresolved without it.
"""

from __future__ import annotations

import math
from collections import defaultdict
from collections.abc import Iterator
from dataclasses import dataclass, field
from itertools import islice, pairwise
from typing import Any
from weakref import WeakKeyDictionary

import numpy as np
from numpy.typing import NDArray

from frccad.calc.fasteners import (
    OVERLAP,
    SPACING_MINIMUM,
    THREADS_MINIMUM,
    THREADS_WANTED,
    edge_limits,
    is_polycarbonate,
    pull_out,
)
from frccad.checks.context import Context
from frccad.checks.findings import Finding, Method, check, error, info, unresolved, warning
from frccad.checks.interference import Scene
from frccad.checks.manufacturing import position_needed
from frccad.core import geometry
from frccad.core.assembly import Placed
from frccad.core.features import DrilledHole, MadePart, made
from frccad.core.frames import Frame, Vec3
from frccad.core.interfaces import Hole
from frccad.core.part import LOD, Mirrored, Origin, Part
from frccad.generators.fastening import (
    SMALL_HOLE,
    crossings,
    declared_hole,
    ear,
    kind_of,
    nearest_hole,
    screw_seat,
    undrilled,
    walls_around,
)
from frccad.parts.battery import BatteryStrap
from frccad.parts.belts import Belt
from frccad.parts.chain import Chain
from frccad.parts.electrical import Wire
from frccad.parts.fasteners import (
    HARDWARE,
    BlindRivet,
    HeatSetInsert,
    Nut,
    RetainingRing,
    RivetNut,
    Screw,
    ShoulderScrew,
    TeeNut,
    Washer,
    hex_key_reach,
    thread,
)
from frccad.parts.pulleys import Pulley
from frccad.parts.spacers import TurnedSpacer
from frccad.units import N_PER_LBF, inch, to_inch
from frccad.values import MissingDataError

Interval = tuple[float, float]

COAXIAL = 0.25  # mm between axes that still count as one line
LOOSE = 0.5  # mm of air that tightening closes
TOO_LONG = inch(0.375)  # past the nut, when a shorter listed screw would do
THIN_WALL = inch(0.07)  # 1/16 in tube, which a bolt crushes easily
TOOL_BEHIND_NUT = 40.0  # mm of free line that a socket needs
STRAIGHT_TOOL = 100.0  # mm of free line above the head for a T-handle or driver
SWING = 60.0  # degrees of swing that let a hex key take the next bite
ROOMY = 2.0  # x wrench size: any socket fits in a circle this wide
HOLDS_NUT = (
    0.5  # mm3 of a nut that would go into a wall when it turns: the corners of the smallest one do more
)
BLOCKED_VOLUME = 5.0  # mm^3: less is two faces touching
PROBE = 0.3  # mm outside the hole
SOFT = (Belt, Chain, BatteryStrap, Wire)  # these bend out of the way of a rigid part


# Measuring ---------------------------------------------------------------------------------------------


@dataclass(slots=True)
class _Layer:
    """One part on a fastener's axis. Distances run from under the head towards the tip."""

    placed: Placed
    walls: list[Interval]  # material beside the hole
    hole: Hole | None  # what the part says is there
    opens_at: float
    faces_head: bool  # whether that hole opens towards the head
    solid: list[Interval]  # material on the axis itself
    tight: list[Interval]  # material just inside the screw's own diameter
    boxed: bool = False  # a device drawn as a box, whose ears nobody has measured

    @property
    def material(self) -> str:
        return _material(self.placed.part)


@dataclass(slots=True)
class _Holder:
    """Something with a thread on the axis."""

    path: str
    thread: str
    start: float
    end: float
    kind: str  # "nut", "insert", "rivet nut", "tee nut" or "tapped"
    material: str = "steel"  # "plastic" for anything that is not metal
    bottom: float | None = None  # deepest place the tip may reach
    depth_unknown: bool = False
    width: float = 0.0  # of the face that a nut or rivet nut bears with
    flange: float = 0.0  # what a rivet nut has in front of its wall


@dataclass(slots=True)
class _Slice:
    """One thing that is squeezed, between ``top`` and ``bottom`` mm below the head."""

    path: str
    top: float
    bottom: float
    layer: _Layer | None = None  # for a part
    hole: float = 0.0  # of a washer
    hardware: bool = False  # a head, washer or nut, which must rest on something


@dataclass(slots=True)
class _Fastener:
    placed: Placed
    item: Screw | ShoulderScrew | BlindRivet
    layers: list[_Layer] = field(default_factory=list)
    holders: list[_Holder] = field(default_factory=list)
    washers: list[tuple[Placed, Interval]] = field(default_factory=list)
    own: set[str] = field(default_factory=set)  # paths of the nuts and washers on this axis

    @property
    def path(self) -> str:
        return self.placed.path

    @property
    def tip(self) -> float:
        return self.item.stack if isinstance(self.item, BlindRivet) else self.item.tip

    @property
    def at(self) -> Vec3:
        return self.placed.frame.origin

    @property
    def end_of_grip(self) -> float:
        """Where the nut or the thread starts, or the tip when nothing holds the screw."""
        return min((h.start for h in self.holders), default=self.tip)

    def stack(self) -> list[_Slice]:
        """Everything between the head and the thread, in order, and what has the thread."""
        out = [_Slice(n.placed.path, a, b, n) for n in self.layers for a, b in n.walls]
        out += [
            _Slice(p.path, a, b, hole=p.part.inner_diameter, hardware=True)
            for p, (a, b) in self.washers
            if isinstance(p.part, Washer)
        ]
        out = [s for s in out if s.bottom > 0.05 and s.top < self.end_of_grip - 0.05]
        if self.holders:
            h = min(self.holders, key=lambda h: h.start)
            out.append(_Slice(h.path, h.start - h.flange, h.end, hardware=h.kind == "nut"))
        return sorted(out, key=lambda s: (s.top, s.bottom))

    def falls_through(self, layer: _Layer) -> bool:
        """Whether the hole of a part lets the head, the washers and the nut through, and so holds nothing."""
        head = self.item.head_diameter
        washers = [p.part.outer_diameter for p, _ in self.washers if isinstance(p.part, Washer)]
        widest = max(head, *(h.width for h in self.holders), *washers, 0.0)
        return layer.hole is not None and layer.hole.diameter > widest

    def gaps(self) -> list[tuple[_Slice, _Slice]]:
        """Neighbours in the stack with more air between them than tightening closes. Not under the head."""
        out: list[tuple[_Slice, _Slice]] = []
        lowest: _Slice | None = None
        for s in self.stack():
            if lowest is not None and s.top - lowest.bottom > LOOSE:
                out.append((lowest, s))
            if lowest is None or s.bottom > lowest.bottom:
                lowest = s
        return out


def _material(part: Part) -> str:
    base = part.base if isinstance(part, Mirrored) else part
    return str(getattr(base, "material", ""))


def _made(part: Part) -> MadePart | None:
    """The part whose hole list was edited: the base of a mirrored one."""
    base = part.base if isinstance(part, Mirrored) else part
    return base if isinstance(base, MadePart) else None


def _spot(part: Part, index: int) -> str:
    """Where a hole is on the drawing of the part, which for a mirrored part is the drawing of that hand."""
    try:
        drawn = made(part)
    except MissingDataError:
        drawn = _made(part)
    assert drawn is not None
    h = drawn.holes[index]
    return f"{h.face} x={h.x:.1f} y={h.y:.1f}"


class _Scene(Scene):
    """A scene of parts that stay where they are, so it keeps each solid in its place."""

    def __init__(self) -> None:
        super().__init__()
        self._meshes: dict[int, geometry.Mesh] = {}
        self._placed: dict[Placed, Any] = {}

    def mesh(self, placed: Placed) -> geometry.Mesh:
        found = self._meshes.get(id(placed.part))
        if found is None:
            found = self._meshes[id(placed.part)] = super().mesh(placed)
        return found

    def _manifold(self, placed: Placed) -> Any:
        if placed not in self._placed:
            solid = super()._manifold(placed)
            if solid is not None:
                solid.num_tri()  # place it now, and not again in every question about it
            self._placed[placed] = solid
        return self._placed[placed]


class _Study:
    """Every fastener of an assembly with what surrounds it. Built once and shared by the checks."""

    def __init__(self, ctx: Context) -> None:
        self.parts = [p for p in ctx.parts if p.part.origin is not Origin.REFERENCE]  # no game pieces
        self.scene = _Scene()
        self.boxes = self.scene.boxes(self.parts) if self.parts else np.empty((0, 6))
        kinds = (Screw, ShoulderScrew, BlindRivet)
        self.fasteners = [self._study(p, p.part) for p in self.parts if isinstance(p.part, kinds)]
        self.screws = [f for f in self.fasteners if not isinstance(f.item, BlindRivet)]
        self.rivets = [f for f in self.fasteners if isinstance(f.item, BlindRivet)]
        self._inside: dict[tuple[str, str], float] = {}
        self._blocks: dict[tuple[str, str, Vec3], bool] = {}

    def near(self, low: Vec3 | NDArray[Any], high: Vec3 | NDArray[Any]) -> list[Placed]:
        """Parts whose box overlaps a world box."""
        if not len(self.boxes):
            return []
        hit = np.all((self.boxes[:, :3] <= np.asarray(high)) & (self.boxes[:, 3:] >= np.asarray(low)), axis=1)
        return [self.parts[i] for i in np.flatnonzero(hit)]

    def blocks(self, one: Placed, other: Placed, step: Vec3) -> bool:
        """Whether ``one`` is in the way of ``other`` when that has moved by ``step``."""
        pair = one.path, other.path
        if (*pair, step) not in self._blocks:
            fixed, solid = self.scene._manifold(one), self.scene._manifold(other)
            if fixed is not None and pair not in self._inside:
                self._inside[pair] = (solid ^ fixed).volume()
            self._blocks[*pair, step] = (
                fixed is None
                or (solid.translate(step) ^ fixed).volume() > self._inside[pair] + BLOCKED_VOLUME
            )
        return self._blocks[*pair, step]

    def _study(self, placed: Placed, item: Screw | ShoulderScrew | BlindRivet) -> _Fastener:
        out = _Fastener(placed, item)
        radius = item.diameter / 2 if isinstance(item, BlindRivet) else item.shank_diameter / 2
        ends = placed.frame.points(np.array([(0, 0, -1.0), (0, 0, out.tip + 1.0)]))
        reach = radius + 1.0
        for other in self.near(ends.min(axis=0) - reach, ends.max(axis=0) + reach):
            if other.path == placed.path or isinstance(other.part, RetainingRing):
                continue
            if isinstance(other.part, HARDWARE):
                self._add_hardware(out, other)
            else:
                layer = _layer(other, placed.frame, radius, out.tip)
                if isinstance(item, Screw) and item.head == "shaft_end" and not (layer and layer.walls):
                    layer = _under_rim(other, placed.frame, item, layer)
                if layer is None:
                    continue
                out.layers.append(layer)
                holder = _tapped(layer, out.tip)
                if holder is not None:
                    out.holders.append(holder)
        out.layers.sort(key=lambda n: n.walls[0] if n.walls else (math.inf, 0.0))
        return out

    @staticmethod
    def _add_hardware(out: _Fastener, other: Placed) -> None:
        part = other.part
        if not isinstance(part, (Nut, Washer, RivetNut, TeeNut, HeatSetInsert)):
            return
        tee = isinstance(part, TeeNut)
        bore = other.frame @ part.interface("thread" if tee else "bore").frame
        offset, tilt = out.placed.frame.axis_offset(bore)
        if offset > COAXIAL or min(tilt, 180 - tilt) > 1:
            return
        local = out.placed.frame.inverse() @ other.frame
        way = local.z_axis[2]
        length = part.thickness if isinstance(part, Washer) else (
            part.height if isinstance(part, Nut) else part.barrel if tee else part.length
        )  # fmt: skip
        a, b = sorted((local.origin[2], local.origin[2] + way * length))
        if b < -0.5 or a > out.tip + 0.5:
            return
        out.own.add(other.path)
        if isinstance(part, Washer):
            out.washers.append((other, (a, b)))
            return
        kinds = {Nut: "nut", RivetNut: "rivet nut", TeeNut: "tee nut"}
        holder = _Holder(other.path, part.thread, a, b, kinds.get(type(part), "insert"))
        if isinstance(part, Nut):
            holder.width = part.bearing_diameter
        elif isinstance(part, RivetNut):
            holder.width, holder.flange = part.flange_diameter, part.flange_thickness
        elif isinstance(part, TeeNut):
            holder.width, holder.bottom = part.dim("flange_diameter"), b  # foam lies behind it
        out.holders.append(holder)


def _layer(other: Placed, axis: Frame, radius: float, tip: float) -> _Layer | None:
    """How a part meets the axis of a fastener, or None when it is not there."""
    inverse = other.frame.inverse()
    point, direction = inverse.point(axis.origin), inverse.direction(axis.z_axis)
    found = declared_hole(other, axis, within=(-1.0, tip + 1.0))
    hole, opens_at, opens = found if isinstance(found, tuple) else (None, 0.0, 0)
    around = max(radius, hole.diameter / 2 if hole else 0.0) + PROBE
    walls = _agreed(walls_around(undrilled(other.part), point, direction, around))
    mesh = geometry.mesh(other.part, LOD.MECHANICAL, 0.05)
    solid = crossings(mesh, np.array([point]), direction)[0]
    tight = _agreed(walls_around(other.part, point, direction, 0.97 * radius), share=0.4)
    if not walls and not solid and hole is None:
        return None
    seat = screw_seat(other.part)
    if seat is not None and seat.value is not None and hole is not None:
        walls = [ear(seat.value, point, direction)]
    boxed = seat is not None and seat.value is None
    return _Layer(other, walls, hole, opens_at, opens < 0, solid, tight, boxed)


def _under_rim(other: Placed, axis: Frame, screw: Screw, seen: _Layer | None) -> _Layer | None:
    """A hub round the shaft, which only the wide head of a shaft end screw reaches."""
    inverse = other.frame.inverse()
    point, direction = inverse.point(axis.origin), inverse.direction(axis.z_axis)
    walls = _agreed(
        walls_around(undrilled(other.part), point, direction, (screw.bearing_diameter - OVERLAP) / 2)
    )
    walls = [w for w in walls if w[1] > -LOOSE and w[0] < screw.tip]
    return _Layer(other, walls, None, 0.0, True, [], []) if walls else seen


def _agreed(rays: list[list[Interval]], share: float = 0.6) -> list[Interval]:
    """The stretches that most of the rays report. A hole near an edge loses a few rays."""
    hits = [r for r in rays if r]
    if len(hits) < share * len(rays):
        return []
    counts = [len(r) for r in hits]
    usual = max(set(counts), key=counts.count)
    same = [r for r in hits if len(r) == usual]
    return [
        (float(np.median([r[i][0] for r in same])), float(np.median([r[i][1] for r in same])))
        for i in range(usual)
    ]


def _tapped(layer: _Layer, tip: float) -> _Holder | None:
    """The threaded hole of a part, as the screw meets it."""
    hole = layer.hole
    if hole is None or hole.thread is None:
        return None
    if hole.depth is not None:
        if not layer.faces_head:
            return None  # a blind hole on the far side
        start, end, bottom = layer.opens_at, layer.opens_at + hole.depth, layer.opens_at + hole.depth
    else:
        near = [w for w in layer.walls if w[1] > 0 and w[0] < tip]
        if not near:
            return None
        (start, end), bottom = min(near, key=lambda w: abs(w[0] - layer.opens_at)), None
    blind = _made(layer.placed.part) is None and any(
        min(b, end) - max(a, start) > LOOSE for a, b in layer.solid
    )
    return _Holder(layer.placed.path, hole.thread, start, end, "tapped", layer.material, bottom,
                   depth_unknown=bottom is None and blind)  # fmt: skip


def _soft(part: Part) -> bool:
    """Whether threadlocker does nothing useful in this part, or may crack it."""
    return kind_of(part) not in {"metal", ""}


_STUDIES: WeakKeyDictionary[Context, _Study] = WeakKeyDictionary()


def _study(ctx: Context) -> _Study:
    if ctx not in _STUDIES:
        _STUDIES[ctx] = _Study(ctx)
    return _STUDIES[ctx]


def _count(n: int, thing: str) -> str:
    return f"{n} {thing}{'' if n == 1 else 's'}"


def _short(paths: list[str], most: int = 4) -> str:
    more = f" and {len(paths) - most} more" if len(paths) > most else ""
    return ", ".join(paths[:most]) + more


# Length and thread -------------------------------------------------------------------------------------


@check(
    "fastening.engagement",
    "Screws reach their thread and are not too long",
    Method.EXACT,
    assumes=["five threads hold a screw in metal, four for light loads", "nuts match their screws"],
    limits=["measures the full thread only; the chamfer at the tip of a real screw is not subtracted",
            "does not know the load, so enough thread is not the same as strong enough"],
)  # fmt: skip
def engagement(ctx: Context) -> Iterator[Finding]:
    unsure: dict[str, list[str]] = defaultdict(list)
    weak: dict[tuple[str, float], list[tuple[_Fastener, _Holder]]] = defaultdict(list)
    for f in ctx.examine(_study(ctx).screws):
        screw = f.item
        assert isinstance(screw, (Screw, ShoulderScrew))
        if not f.holders:
            yield error(
                f"nothing holds {f.path}: no nut and no threaded hole is on its axis",
                f.path, at=f.at,
                fix="add a nut, or tap the last part; fasten() does both",
            )  # fmt: skip
            continue
        for h in f.holders:
            if h.thread != screw.thread:
                yield error(
                    f"{f.path} is {screw.thread} but {h.path} is {h.thread}", f.path, h.path, at=f.at,
                    fix="use the same thread in both",
                )  # fmt: skip
        matching = [h for h in f.holders if h.thread == screw.thread]
        if matching:
            holder = min(matching, key=lambda h: h.start)
            if holder.depth_unknown:
                unsure[holder.path].append(f.path)
            problems = list(_length(f, screw, holder))
            yield from problems
            turns = _engaged(f, screw, holder) / screw.info.pitch
            if not problems and holder.kind != "nut" and turns < THREADS_WANTED - 0.05:
                weak[holder.path, round(turns, 1)].append((f, holder))
            if _thread_start(screw) is None:
                yield unresolved(
                    f"no source says where the thread of {screw.description} starts, so {f.path} may stop "
                    f"before the parts are tight",
                    f.path, fix="screw a nut on up to the head, and measure what is left",
                )  # fmt: skip
        if not screw.length_is_listed:
            yield unresolved(
                f"no source lists {screw.description}, so it may not be for sale in this length",
                f.path, fix=f"add the lengths to {screw.component_id} in the catalog",
            )  # fmt: skip
    for path, names in unsure.items():
        yield unresolved(
            f"no source gives the depth of the threaded holes in {path}, so {_short(names)} may bottom out",
            path, *names, fix="measure the hole and record max_screw_depth in the catalog",
        )  # fmt: skip
    yield from _unmeasured(_study(ctx))
    for (path, turns), cases in weak.items():
        f, holder = cases[0]
        assert isinstance(f.item, (Screw, ShoulderScrew))
        make = warning if turns >= THREADS_MINIMUM else error
        engaged, names = _engaged(f, f.item, holder), [c[0].path for c in cases]
        yield make(
            f"{_short(names)}: {turns:.1f} threads in {path}. {THREADS_WANTED:g} are wanted and "
            f"{THREADS_MINIMUM:g} are enough for light loads only{_strip_load(f.item, engaged, holder)}",
            path, *names, measured=engaged, limit=THREADS_WANTED * f.item.info.pitch, unit="mm", at=f.at,
            fix="use a longer screw, a thicker part, a rivet nut, or a nut on the far side",
        )  # fmt: skip


def _unmeasured(study: _Study) -> Iterator[Finding]:
    """Devices that are drawn as a box, whose ears nobody has measured."""
    boxed: dict[str, list[str]] = defaultdict(list)
    for f in study.screws:
        for n in f.layers:
            if n.boxed:
                boxed[n.placed.path].append(f.path)
    for path, names in boxed.items():
        yield unresolved(
            f"no source gives the thickness of {path} under {_short(names)}, so nothing on their axes was "
            f"checked for length and fit",
            path, *names,
            fix="measure from the mounting face to where the head rests, and add screw_seat_height to the "
            "mount of this part in the catalog",
        )  # fmt: skip


def _thread_start(screw: Screw | ShoulderScrew) -> float | None:
    """Where the thread begins below the head, or None when the maker does not say."""
    try:
        return screw.thread_start
    except MissingDataError:
        return None


def _engaged(f: _Fastener, screw: Screw | ShoulderScrew, h: _Holder) -> float:
    return max(0.0, min(f.tip, h.end) - max(h.start, _thread_start(screw) or 0.0))


def _length(f: _Fastener, screw: Screw | ShoulderScrew, h: _Holder) -> Iterator[Finding]:
    pitch = screw.info.pitch
    where: dict[str, Any] = {"at": f.at, "unit": "mm"}
    shank = 0.0 if _thread_start(screw) is None else screw.shank_end
    if isinstance(screw, ShoulderScrew):
        if shank > h.start + LOOSE:
            yield error(
                f"the shoulder of {f.path} goes {shank - h.start:.1f} mm into {h.path}, where only its "
                f"{screw.thread} thread fits, so the head will stand that far off",
                f.path, h.path, measured=shank, limit=h.start,
                fix="use a shorter shoulder, or washers or a thicker part on it", **where,
            )  # fmt: skip
            return
        if shank < h.start - LOOSE:
            yield warning(
                f"the shoulder of {f.path} ends {h.start - shank:.1f} mm before {h.path}, so tightening it "
                f"squeezes the parts that should turn on it",
                f.path, h.path, measured=shank, limit=h.start, fix="use a longer shoulder", **where,
            )  # fmt: skip
    elif shank > h.start + pitch:
        yield error(
            f"the unthreaded part of {f.path} goes {shank - h.start:.1f} mm into {h.path}, so "
            f"it stops before the parts are tight",
            f.path, h.path, fix="use a shorter screw, or washers under the head", **where,
        )  # fmt: skip
        return
    if h.bottom is not None and f.tip > h.bottom + 0.05:
        yield error(
            f"{f.path} is {f.tip - h.bottom:.1f} mm too long: it hits the bottom of the hole in {h.path}",
            f.path, h.path, measured=f.tip - h.start, limit=h.bottom - h.start, **where,
            fix="use a shorter screw, or washers under the head",
        )  # fmt: skip
        return
    if h.kind == "nut":
        past = f.tip - h.end
        if past < -0.05:
            yield error(
                f"{f.path} stops {-past:.1f} mm short of the end of {h.path}, so the nylon does not grip",
                f.path, h.path, measured=past, limit=2 * pitch, fix="use the next longer screw", **where,
            )  # fmt: skip
        elif past < pitch:
            yield warning(
                f"only {past / pitch:.1f} threads of {f.path} come out of {h.path}; two are wanted",
                f.path, h.path, measured=past, limit=2 * pitch, fix="use the next longer screw", **where,
            )  # fmt: skip
        elif past > TOO_LONG and _shorter(screw, past - 2 * pitch):
            yield warning(
                f"{f.path} sticks out {past:.1f} mm past {h.path}, and a shorter one is made",
                f.path, h.path, measured=past, limit=TOO_LONG,
                fix=f"use {to_inch(_shorter(screw, past - 2 * pitch)):.3f} in", **where,
            )  # fmt: skip


def _shorter(screw: Screw | ShoulderScrew, spare: float) -> float:
    """The shortest listed length that still leaves two threads past the nut, or 0."""
    if isinstance(screw, ShoulderScrew):
        return 0.0
    lengths = Screw.lengths(screw.thread, screw.head, screw.material)
    return next((v for v in lengths if screw.length - spare - 1e-6 <= v < screw.length - 0.1), 0.0)


def _strip_load(screw: Screw | ShoulderScrew, engaged: float, h: _Holder) -> str:
    if h.kind != "tapped" or not h.material or engaged <= 0:
        return ""
    try:
        load = pull_out(screw.thread, engaged, h.material).value
    except (MissingDataError, ValueError):
        return ""
    return "" if load is None else f". The thread strips at about {load / N_PER_LBF:.0f} lbf"


@check(
    "fastening.threads",
    "Threads follow the team standard, or say why not",
    Method.EXACT,
    limits=["reads the reason but cannot judge it"],
)
def threads(ctx: Context) -> Iterator[Finding]:
    team = ctx.team
    if team is None:
        from frccad.team.profile import load_profile

        team = load_profile()
    standard = team.fasteners.primary_thread
    odd: dict[str, list[str]] = defaultdict(list)
    for f in ctx.examine(_study(ctx).screws):
        if isinstance(f.item, Screw) and f.item.thread != standard and not f.item.reason:
            odd[f.item.thread].append(f.path)
    for name, paths in odd.items():
        stocked = name in team.fasteners.allowed
        yield warning(
            f"{_count(len(paths), f'{name} screw')} with no reason for not being {standard}: {_short(paths)}"
            + ("" if stocked else f". {name} is not on the team's list of threads either"),
            *paths,
            fix=f'use {standard}, or pass reason="..." to fasten()',
        )


@check(
    "fastening.threadlocker",
    "Screws are locked, and threadlocker stays away from polycarbonate",
    Method.HEURISTIC,
    assumes=["a nylon locknut locks itself", "a screw in a metal thread needs threadlocker"],
    limits=[
        "only sees polycarbonate that the screw goes through in a hole of about its own size, not parts that "
        "threadlocker may drip on"
    ],
)
def threadlocker(ctx: Context) -> Iterator[Finding]:
    loose: list[str] = []
    stuck: dict[str, list[tuple[str, str]]] = defaultdict(
        list
    )  # (screw, what has the thread), by kind of part
    study = _study(ctx)
    parts = {p.path: p.part for p in study.parts}
    soft = {p.path for p in study.parts if _soft(p.part)}
    for f in ctx.examine(study.screws):
        assert isinstance(f.item, (Screw, ShoulderScrew))
        clear = [n.placed.path for n in f.layers if is_polycarbonate(n.material) and not f.falls_through(n)]
        if f.item.threadlocker and clear:
            yield error(
                f"{f.path} has threadlocker and is in polycarbonate ({_short(clear)})",
                f.path, *clear, at=f.at, fix="use a nylon locknut and threadlocker=False",
            )  # fmt: skip
        if f.item.threadlocker or not f.holders:
            continue
        nuts = [h.path for h in f.holders if h.kind == "nut"]
        styles = {p.path: p.part.style for p in study.parts if isinstance(p.part, Nut)}
        if nuts and all(styles[n] == "plain" for n in nuts) and len(nuts) < 2:
            loose.append(f.path)
        elif not nuts and any(h.kind == "rivet nut" or h.path not in soft for h in f.holders):
            if any(h.kind == "insert" for h in f.holders):
                continue
            shut = [
                h.path for h in f.holders if h.bottom is not None or h.depth_unknown or _shut(study, f, h)
            ]
            if clear and shut:
                stuck[parts[shut[0]].key].append((f.path, shut[0]))
            else:
                loose.append(f.path)
    yield from _unnamed(study)
    for cases in stuck.values():
        names, holders = [name for name, _ in cases], list(dict.fromkeys(path for _, path in cases))
        yield warning(
            f"nothing stops {_short(names)} shaking loose from {_short(holders, 2)}: threadlocker would "
            f"crack the polycarbonate, and no nut can go on",
            *holders, *names,
            fix="make the polycarbonate part from aluminium and pass threadlocker=True. If it has to stay, "
            "paint a line across each head and look at the lines before every match. The catalog has no lock "
            "washer or screw with a nylon patch; add one from its maker's page if you find it",
        )  # fmt: skip
    if loose:
        yield warning(
            f"{_count(len(loose), 'screw')} with nothing to stop them shaking loose: {_short(loose)}",
            *loose,
            fix="use a nylon locknut, or threadlocker=True where no polycarbonate is near",
        )


def _shut(study: _Study, f: _Fastener, h: _Holder) -> bool:
    """Whether a locknut has no way onto the tip of a screw, behind the threaded hole that it comes out of."""
    if isinstance(f.item, BlindRivet) or h.kind != "tapped":
        return False
    room = Nut(thread=f.item.thread).widest / 2 - 0.1
    return bool(_in_the_way(study, f, room, h.end + 0.05, h.end + TOOL_BEHIND_NUT))


def _unnamed(study: _Study) -> Iterator[Finding]:
    """Parts of a material that nobody recognises."""
    unknown: dict[str, tuple[str, list[str]]] = {}
    for f in study.screws:
        for n in f.layers:
            if kind_of(n.placed.part) is None:
                unknown.setdefault(n.placed.path, (n.material, []))[1].append(f.path)
    for path, (material, names) in unknown.items():
        yield unresolved(
            f"nothing says what {material!r}, the material of {path}, is, so it is not known whether "
            f"threadlocker cracks it or threads hold in it",
            path, *names, fix="name it as the catalog does, such as '6061-T6', 'polycarbonate' or 'PETG'",
        )  # fmt: skip


# Holes -------------------------------------------------------------------------------------------------


@check(
    "fastening.holes",
    "Every fastener has a hole, and every fastener hole has a fastener",
    Method.MESH,
    assumes=["a hole is for a fastener when it is threaded or names one in for_fastener"],
    limits=[
        "spare holes of bought parts are not reported",
        "looks at the home pose only",
        "a screw that cuts into a part which it does not hold is found by geometry.interference",
    ],
)
def holes(ctx: Context) -> Iterator[Finding]:
    study = _study(ctx)
    for f in ctx.examine(study.fasteners):
        yield from _through(f)
        yield from _seated(f)
    yield from _orphans(study)
    yield from _empty_holes(ctx, study)


def _through(f: _Fastener) -> Iterator[Finding]:
    size = f.item.diameter if isinstance(f.item, BlindRivet) else f.item.shank_diameter
    threads = {h.path: h for h in f.holders}
    for n in f.layers:
        path = n.placed.path
        holder = threads.get(path)
        if holder is None and n.hole is not None and _made(n.placed.part) is None:
            continue  # the maker says that there is a hole; the engagement check judges its depth
        free = [(0.0, f.tip)]
        if holder is not None:  # the engagement check judges the thread itself, and the bottom of a blind one
            open_end = holder.bottom is None and not holder.depth_unknown
            free = [(0.0, holder.start - 0.1), (holder.end + 0.1, f.tip if open_end else 0.0)]
        inside = [s for s in n.solid if _overlap(s, free) > 0.2]
        if inside:
            yield error(
                f"{f.path} runs into solid material of {path}: there is no hole, or it is not deep enough",
                f.path, path, at=f.placed.frame.point((0.0, 0.0, max(inside[0][0], 0.0))),
                fix="call fasten() after the parts are in their final place, or use a shorter screw",
            )  # fmt: skip
        elif cut := [t for t in n.tight if _overlap(t, free) > 0.2]:
            wall = cut[0][0] - LOOSE, cut[0][1] + LOOSE
            off, hole = nearest_hole(n.placed, f.placed.frame, wall) or (0.0, None)
            if hole is not None and off > (hole.diameter + size) / 2:
                hole = None  # it has nothing to do with this screw
            if hole is None or (hole.diameter < size and not hole.thread):
                yield error(
                    f"the hole in {path} is smaller than {f.path} ({size:.2f} mm)", f.path, path, at=f.at,
                    limit=size, unit="mm", fix="drill a clearance hole",
                )  # fmt: skip
            elif any(b > 0.05 and a < f.end_of_grip - 0.05 for a, b in n.walls):
                yield error(
                    f"the hole in {path} is {off:.2f} mm out of place for {f.path}", f.path, path, at=f.at,
                    measured=off, limit=max((hole.diameter - size) / 2, 0.0), unit="mm",
                    fix="move the hole, or the part: a larger hole would only hide it",
                )  # fmt: skip


def _overlap(stretch: Interval, free: list[Interval]) -> float:
    return max(min(stretch[1], b) - max(stretch[0], a) for a, b in free)


def _seated(f: _Fastener) -> Iterator[Finding]:
    """The head, the washers and the nut must each rest on something wider than its hole."""
    starts = [w[0] for n in f.layers for w in n.walls if w[1] > 0.05]
    starts += [a for _, (a, b) in f.washers if b > 0.05]
    starts += [h.start for h in f.holders]
    first = min(starts, default=None)
    if first is None:
        yield error(
            f"{f.path} goes through nothing", f.path, at=f.at, fix="remove it, or move it to its hole"
        )
        return
    if first > LOOSE:
        yield error(
            f"the head of {f.path} floats {first:.1f} mm above the first part", f.path, at=f.at,
            measured=first, limit=0.0, unit="mm", fix="call fasten() again after moving parts",
        )  # fmt: skip
        return
    if not isinstance(f.item, BlindRivet):
        for above, below in f.gaps():
            air = below.top - above.bottom
            if isinstance(f.item, ShoulderScrew):
                yield warning(
                    f"{air:.1f} mm of air between {above.path} and {below.path} on the shoulder of "
                    f"{f.path}, so the parts can slide along it",
                    above.path, below.path, f.path, at=f.at, measured=air, limit=LOOSE, unit="mm",
                    fix="fill it with washers, or use a shorter shoulder",
                )  # fmt: skip
            elif above.hardware or below.hardware:
                loose, other = (below, above) if below.hardware else (above, below)
                yield error(
                    f"{loose.path} floats {air:.1f} mm from {other.path}, so {f.path} clamps nothing",
                    loose.path, other.path, f.path, at=f.at, measured=air, limit=LOOSE, unit="mm",
                    fix="call fasten() again after moving or changing parts, or fill the space with a spacer",
                )  # fmt: skip
    yield from _pulls_through(f)


def _pulls_through(f: _Fastener) -> Iterator[Finding]:
    head = f.item.head_diameter if isinstance(f.item, BlindRivet) else f.item.bearing_diameter
    bearing = [
        (f"the head of {f.path}", f.path, head, 0.0, 1)
    ]  # what, path, width, where, which way it presses
    for p, (a, b) in f.washers:
        assert isinstance(p.part, Washer)
        bearing += [
            (p.path, p.path, p.part.outer_diameter, a, -1),
            (p.path, p.path, p.part.outer_diameter, b, 1),
        ]
    bearing += [(h.path, h.path, h.width, h.start, -1) for h in f.holders if h.kind == "nut"]
    bearing += [(h.path, h.path, h.width, h.start, 1) for h in f.holders if h.kind == "rivet nut"]
    bearing += [(h.path, h.path, h.width, h.end, -1) for h in f.holders if h.kind == "tee nut"]
    walls = [_Slice(n.placed.path, a, b, n) for n in f.layers for a, b in n.walls]
    rings = [_Slice(p.path, a, b, hole=p.part.inner_diameter) for p, (a, b) in f.washers
             if isinstance(p.part, Washer)]  # fmt: skip
    told: set[tuple[str, str]] = set()
    for what, path, width, at, way in bearing:
        under = [
            s for s in walls + rings if s.path != path and abs((s.top if way > 0 else s.bottom) - at) < LOOSE
        ]
        if not under or any(_holds(f, s, width, way) for s in under) or (path, under[0].path) in told:
            continue
        s = under[0]
        told.add((path, s.path))
        hole = s.hole or (s.layer.hole.diameter if s.layer and s.layer.hole else None)
        yield error(
            f"{what} ({width:.1f} mm) can pull through the {f'{hole:.1f} mm ' if hole else ''}hole in "
            f"{s.path}",
            f.path, s.path, *([path] if path != f.path else []), at=f.at, measured=hole, unit="mm",
            limit=width - OVERLAP, fix="put a wider washer there, or a plate that covers the hole",
        )  # fmt: skip


def _holds(f: _Fastener, s: _Slice, width: float, way: int) -> bool:
    """Whether something ``width`` wide that presses on a part or washer is wider than the hole in it."""
    if s.layer is None:
        return s.hole <= width - OVERLAP
    inverse, depth = s.layer.placed.frame.inverse(), min(0.2, (s.bottom - s.top) / 2)
    point, direction = inverse.point(f.placed.frame.origin), inverse.direction(f.placed.frame.z_axis)
    at = s.top + depth if way > 0 else s.bottom - depth
    size = f.item.diameter if isinstance(f.item, BlindRivet) else f.item.shank_diameter
    for radius in np.linspace((width - OVERLAP) / 2, size / 2 + PROBE, 3):  # the part may be narrower
        rays = walls_around(s.layer.placed.part, point, direction, float(radius))
        if sum(any(a < at < b for a, b in ray) for ray in rays) >= 0.4 * len(rays):
            return True
    return False


def _orphans(study: _Study) -> Iterator[Finding]:
    used = {path for f in study.screws for path in f.own}
    for p in study.parts:
        if isinstance(p.part, (Nut, HeatSetInsert, RivetNut, TeeNut, Washer)) and p.path not in used:
            make = error if isinstance(p.part, Nut) else warning
            yield make(
                f"no screw goes into {p.path}", p.path, at=p.frame.origin, fix="add the screw or remove it"
            )


def _empty_holes(ctx: Context, study: _Study) -> Iterator[Finding]:
    """Fastener holes that nothing uses, one finding for each part."""
    filled: dict[str, list[Frame]] = defaultdict(list)
    for f in study.fasteners:
        for n in f.layers:
            filled[n.placed.path].append(f.placed.frame)
    for p in study.parts:  # these fill their hole even before a screw does
        if isinstance(p.part, (RivetNut, TeeNut, HeatSetInsert)):
            for other in study.near(p.frame.origin, p.frame.origin):
                filled[other.path].append(p.frame)
    empty: dict[str, tuple[MadePart, list[int], int]] = {}
    for p in study.parts:
        made = _made(p.part)
        if made is None or isinstance(p.part, HARDWARE):
            continue
        wanted = [i for i, h in enumerate(made.holes) if h.hole.thread or h.hole.for_fastener]
        for _ in ctx.examine(wanted):
            pass
        missing = [i for i in wanted if not any(_on(p, made, i, a) for a in filled[p.path])]
        if missing:
            empty[p.path] = (made, missing, len(wanted))
    for path, (made, missing, total) in empty.items():
        copies = [p.path for p in study.parts if _made(p.part) is made and p.path != path]
        elsewhere = [c for c in copies if not set(missing) & set(empty[c][1] if c in empty else ())]
        part = next(p.part for p in study.parts if p.path == path)
        spots = "; ".join(_spot(part, i) for i in missing[:3])
        spots += "; ..." if len(missing) > 3 else ""
        text = f"{len(missing)} of {_count(total, 'fastener hole')} in {path} without a fastener ({spots})"
        if elsewhere:
            yield info(
                f"{text}. They are there because the same part is used at {_short(elsewhere)}", path,
                fix="fine if one part number is worth more than tidy holes; else fasten(..., only_here=True)",
            )  # fmt: skip
        else:
            yield warning(
                text, path, fix="fasten them, or remove the holes", repeats=("structure.empty-holes", path),
                data={"holes": [[path, _spot(part, i)] for i in missing]},
            )  # fmt: skip


def _on(p: Placed, made: MadePart, index: int, axis: Frame) -> bool:
    hole = made.holes[index]
    face = made.faces()[hole.face]
    x, y, z = face.point((hole.x, hole.y, 0.0))
    dx, dy, dz = face.z_axis
    if isinstance(p.part, Mirrored):
        y, dy = -y, -dy
    offset, tilt = axis.axis_offset(p.frame @ Frame.looking((x, y, z), (dx, dy, dz)))
    return offset < COAXIAL and min(tilt, 180 - tilt) < 1


# Reaching the fastener ---------------------------------------------------------------------------------


def _held(f: _Fastener) -> set[str]:
    """Paths of the parts the fastener passes through below its head, not those that lie further out."""
    return {n.placed.path for n in f.layers if any(b > 0.05 and a < f.tip for a, b in n.walls)}


def _grips(f: _Fastener) -> set[str]:
    """What a screw or rivet holds together, with its own nut and washers."""
    through = {n.placed.path for n in f.layers if f.falls_through(n) or _runs_into(f, n)}
    return (_held(f) - through) | {h.path for h in f.holders} | f.own


def _runs_into(f: _Fastener, n: _Layer) -> bool:
    """Whether there is no hole here at all: the parts only stand in each other's way, and nobody drilled."""
    return n.hole is None and any(min(b, f.tip) - max(a, 0.0) > 0.2 for a, b in n.solid)


@check(
    "fastening.access",
    "Screws go in, and a tool reaches them",
    Method.MESH,
    assumes=["a straight driver needs 100 mm above the head; a hex key needs 60 degrees of swing"],
    limits=["looks at the finished assembly in its home pose", "treats the head as a plain cylinder",
            "a screw that is covered, or that no tool reaches, is only a note when the design comes apart in "
            "straight lines. That shows an order in which it can be built, not that the order is easy",
            "does not model hands"],
)  # fmt: skip
def access(ctx: Context) -> Iterator[Finding]:
    study = _study(ctx)
    blocked: dict[tuple[str, bool], list[_Fastener]] = defaultdict(list)
    stuck: dict[str, set[str]] = {}  # by fastener, the parts that must be off before it goes in
    tight: dict[str, list[_Fastener]] = defaultdict(list)  # by part, what goes in but leaves a tool no room
    unsure: list[_Fastener] = []  # what goes in, and needs another look at the room for a tool
    for f in ctx.examine(study.fasteners):
        top, radius = _head(f)
        found = _in_the_way(study, f, radius, -f.tip - top, -0.02)
        held = _held(f)
        for path in found:
            blocked[path, path in held].append(f)
        if found:
            stuck[f.path] = {*found}
        elif problem := _no_tool(study, f, set()):
            unsure.append(f)
            if not problem[1] & held:
                stuck[f.path] = problem[1]
                for path in sorted(problem[1]):
                    tight[path].append(f)
    loose, off = _come_out(study, stuck)
    yield from _report_blocked(blocked, loose)
    unsure += [f for f in study.fasteners if f.path in loose and f not in unsure]
    problems = {}
    for f in unsure:
        problems[f.path] = _no_tool(study, f, off - _held(f) if f.path in loose else set())
    yield from _report_tools([(f, problem) for f in unsure if (problem := problems[f.path])])
    for path, who in tight.items():
        if early := [f.path for f in who if not problems[f.path]]:
            yield info(
                f"put {_short(early)} in before {path}. It leaves no room for a tool, so it has to come off "
                "again to tighten or replace one", path, *early, at=who[0].at,
            )  # fmt: skip


def _no_tool(study: _Study, f: _Fastener, later: set[str]) -> tuple[str, set[str]] | None:
    """Why no tool gets to a fastener that goes in, and the parts in its way. None when one does.

    ``later`` are the parts that go on after it.
    """
    item, (top, radius) = f.item, _head(f)
    straight = {*_in_the_way(study, f, radius, -top - STRAIGHT_TOOL, -0.02)} - later
    if inside := _held(f) & straight:
        return "hidden", inside
    if isinstance(item, BlindRivet):
        return ("puller", straight) if straight else None
    if item.head == "hex":  # it is turned with a socket, like a nut
        return None
    reached = _tool_reaches(study, f, item.key_size, top, later)
    return None if reached else ("unknown" if reached is None else "no", straight)


def _report_tools(stuck: list[tuple[_Fastener, tuple[str, set[str]]]]) -> Iterator[Finding]:
    groups: dict[tuple[str, tuple[str, ...]], list[_Fastener]] = defaultdict(list)
    for f, (why, paths) in stuck:
        groups[why, tuple(sorted(paths)) if why in ("hidden", "puller") else ()].append(f)
    for (why, paths), who in groups.items():
        names = [f.path for f in who]
        if why == "hidden":
            yield warning(
                f"the heads of {_short(names)} face the inside of {_short(list(paths))}, where no straight "
                "tool reaches", *names, *paths, at=who[0].at,
                fix="turn them round with head_on=, or make an access hole",
            )  # fmt: skip
        elif why == "puller":
            yield warning(
                f"{_short(list(paths))} leaves no straight line for a rivet tool on {_short(names)}",
                *names, *paths, at=who[0].at,
                fix="set these rivets before that part goes on, or use screws",
            )  # fmt: skip
        elif why == "no":
            yield warning(
                f"no straight driver and no hex key can turn {_short(names)}", *names, at=who[0].at,
                fix="move the screw, use a hex head or a nut on this side, or cut an access hole",
            )  # fmt: skip
        else:
            yield unresolved(
                f"no straight driver reaches {_short(names)}, and the catalog has no hex key of that size to "
                "try", *names, at=who[0].at,
                fix="add hex key arm lengths to the catalog (unbrako.hex-key-inch)",
            )  # fmt: skip


def _head(f: _Fastener) -> tuple[float, float]:
    """How far the head stands up, and its radius."""
    flat = isinstance(f.item, Screw) and f.item.head == "flat"
    return 0.0 if flat else f.item.head_height, f.item.head_diameter / 2 - 0.1


def _names(who: list[_Fastener]) -> str:
    return _short([f.path for f in who])


def _come_out(study: _Study, stuck: dict[str, set[str]]) -> tuple[set[str], set[str]]:
    """Take the design apart: the covered fasteners that come out, and everything that comes off.

    A part comes off when no fastener that is still in goes through it, and it can move away in a straight
    line. What comes apart can be built in the opposite order.
    """
    parts, left = {p.path: p for p in study.parts}, {f.path: f for f in study.fasteners}
    over: set[str] = set()  # the parts that cover a screw
    goal: set[str] = set()  # and those in the way of its tool
    for f in (left[path] for path, found in stuck.items() if not found & _held(left[path])):
        over |= stuck[f.path]
        goal.update(_in_the_way(study, f, _head(f)[1], -_head(f)[0] - STRAIGHT_TOOL, -0.02), over)
    gone: set[str] = set()
    covers = {path: {path} for path in goal}  # what stopped each part when it was last tried
    before = -1
    while not goal <= gone and before != (before := len(gone) + len(covers)):
        for f in [f for f in left.values() if stuck.get(f.path, set()) <= gone]:
            gone |= {f.path, *f.own}
            del left[f.path]
        fixed = {path for f in left.values() for path in (*_held(f), *(h.path for h in f.holders))}
        for path in sorted(covers.keys() - gone - fixed):
            if covers[path] == {path} or covers[path] & gone:
                covers[path] = _comes_off(study, parts[path], [p for p in study.parts if p.path not in gone])
                gone |= set() if covers[path] else {path}
        if not over <= gone:  # what is only in the way of a tool is not worth taking more apart for
            covers |= {path: {path} for path in set().union(*covers.values()) - covers.keys()}
    return {path for path, found in stuck.items() if found <= gone}, gone


def _comes_off(study: _Study, part: Placed, left: list[Placed]) -> set[str]:
    """What stops a part from moving away in a straight line, or nothing when some way is free.

    A chain opens at its master link, a strap at its buckle, and a wire at its connector. A belt comes off
    with one of its pulleys. None of them stops a rigid part.
    """
    if isinstance(part.part, (Chain, BatteryStrap, Wire)):
        return set()
    scene = study.scene
    low, high = scene.boxes([part])[0].reshape(2, 3)
    if isinstance(part.part, Belt):
        pulleys = {p.path for p in study.near(low, high) if isinstance(p.part, Pulley)}
        return set() if pulleys - {p.path for p in left} else pulleys
    others = [p for p in left if p.path != part.path and not isinstance(p.part, SOFT)]
    solid = scene._manifold(part)
    if solid is None:
        return {part.path}
    if not others:
        return set()
    boxes = scene.boxes(others)
    far, near = np.maximum(high, boxes[:, 3:].max(axis=0)), np.minimum(low, boxes[:, :3].min(axis=0))
    size = float(np.linalg.norm(far - near))  # of all that is left, and the part itself
    ways = []
    for axis in np.concatenate([np.eye(3), -np.eye(3)]):
        way = np.array(part.frame.direction(tuple(axis)))
        swept = np.minimum(low, low + way * size), np.maximum(high, high + way * size)
        ways.append(
            (np.flatnonzero(np.all((boxes[:, :3] <= swept[1]) & (boxes[:, 3:] >= swept[0]), axis=1)), way)
        )
    hollow = solid.volume() < 0.5 * solid.hull().volume()  # its walls can jump over a small part inside it
    stops: set[str] = set()
    for ahead, way in sorted(ways, key=lambda w: len(w[0])):  # the emptiest way first
        whole = (solid + solid.translate(tuple(way * size))).hull()  # at least all that it passes through
        there = ((i, scene._manifold(others[i])) for i in ahead.tolist())
        met = (i for i, b in there if b is None or (whole ^ b).volume() > BLOCKED_VOLUME)
        meets = list(met) if hollow else [*islice(met, 1)]  # one is enough to look closer
        thick = float(np.abs(way) @ (high - low))
        if hollow and meets:
            thick = min(thick, float(((boxes[meets, 3:] - boxes[meets, :3]) @ np.abs(way)).min()))
        moved, hit = 0.0 if meets else size, set()
        while not hit and moved < size:
            step = tuple((way * moved).tolist())
            box = low + way * moved, high + way * moved
            near = np.all((boxes[ahead, :3] <= box[1]) & (boxes[ahead, 3:] >= box[0]), axis=1)
            hit |= {others[i].path for i in ahead[near].tolist() if study.blocks(others[i], part, step)}
            moved += max(1.0, thick / 3)
        if not hit:
            return set()
        stops |= hit
    return stops


def _report_blocked(blocked: dict[tuple[str, bool], list[_Fastener]], loose: set[str]) -> Iterator[Finding]:
    for (path, is_held), who in blocked.items():
        if not is_held and (early := [f.path for f in who if f.path in loose]):
            yield info(
                f"put {_short(early)} in before {path}. It covers {'it' if len(early) == 1 else 'them'}, so "
                "it has to come off again to tighten or replace one", path, *early, at=who[0].at,
            )  # fmt: skip
        still = [f for f in who if is_held or f.path not in loose]
        if not still:
            continue
        names = [f.path for f in still]
        text = f"{path} is in the way when {_short(names)} go{'es' if len(names) == 1 else ''} in or out"
        if is_held:
            yield error(
                f"{text}, and it is one of the parts being fastened", path, *names, at=still[0].at,
                fix="turn the screw round with head_on=, or make an access hole in the outer wall",
            )  # fmt: skip
        else:
            yield warning(
                text, path, *names, at=still[0].at,
                fix="turn the screw round, move it, or plan to fit it before that part",
            )  # fmt: skip


def _in_the_way(study: _Study, f: _Fastener, radius: float, start: float, stop: float) -> list[str]:
    """Paths of parts inside a cylinder on the fastener's axis."""
    import manifold3d

    frame = f.placed.frame
    ends = frame.points(np.array([(0, 0, start), (0, 0, stop)]))
    side = radius * np.sqrt(np.clip(1 - np.array(frame.z_axis) ** 2, 0, 1))
    tube = manifold3d.Manifold.cylinder(stop - start, radius, radius, 32)
    tube = tube.transform((frame @ Frame.at(z=start)).matrix[:3, :])
    out = []
    for p in study.near(ends.min(axis=0) - side, ends.max(axis=0) + side):
        if p.path == f.path or p.path in f.own:
            continue
        solid = study.scene._manifold(p)
        if solid is None:
            local = p.frame.inverse()
            mesh = study.scene.mesh(p)
            lines = np.array([local.point(frame.point((x, y, 0.0))) for x, y in _disc(radius)])
            rays = crossings(mesh, lines, local.direction(frame.z_axis))
            if any(min(b, stop) - max(a, start) > 0.2 for r in rays for a, b in r):
                out.append(p.path)
        elif (tube ^ solid).volume() > BLOCKED_VOLUME:
            out.append(p.path)
    return out


def _disc(radius: float) -> list[tuple[float, float]]:
    ring = [(math.cos(a), math.sin(a)) for a in np.radians(np.arange(5, 365, 30))]
    return [(0.0, 0.0), *((r * radius * x, r * radius * y) for r in (0.5, 1.0) for x, y in ring)]


def _tool_reaches(study: _Study, f: _Fastener, key: float, top: float, later: set[str]) -> bool | None:
    """Whether a driver from above, or a hex key from the side, can turn the screw. None: unknown.

    ``later`` are the parts that go on after the screw.
    """
    corner = key / math.sqrt(3) + 0.5
    if not {*_in_the_way(study, f, corner, -top - STRAIGHT_TOOL, -top - 0.05)} - later:
        return True
    short = hex_key_reach(key)
    if short is None:
        return None
    if {*_in_the_way(study, f, corner, -top - short, -top - 0.05)} - later:
        return False
    # The long arm lies across the top. Find a sector that is free of parts.
    frame = f.placed.frame.shifted(z=-top - short + key / 2)
    reach = 2.5 * short  # the long arm of a standard key is about 2.5 times the short one
    corner_box = np.array(frame.origin)
    around = [
        p
        for p in study.near(corner_box - reach, corner_box + reach)
        if p.path != f.path and p.path not in f.own and p.path not in later
    ]
    free = []
    for a in range(0, 360, 10):
        way = frame.direction((math.cos(math.radians(a)), math.sin(math.radians(a)), 0.0))
        hit = False
        for p in around:
            local = p.frame.inverse()
            line = np.array([local.point(frame.origin)])
            rays = crossings(study.scene.mesh(p), line, local.direction(way))[0]
            if any(b > corner and a0 < reach for a0, b in rays):
                hit = True
                break
        free.append(not hit)
    longest = run = 0
    for clear in free + free:
        run = run + 1 if clear else 0
        longest = max(longest, run)
    return longest * 10 >= SWING + 10


@check(
    "fastening.nut-access",
    "Nuts go on, and a socket fits round them",
    Method.MESH,
    assumes=["any socket fits in a circle twice the wrench size"],
    limits=["no source gives the outside size of sockets, so tight places need the team's own measurement "
            "in options['socket_od_mm']", "an open-ended wrench is not considered"],
)  # fmt: skip
def nut_access(ctx: Context) -> Iterator[Finding]:
    study = _study(ctx)
    sockets = {_size_of(k): float(v) for k, v in ctx.options.get("socket_od_mm", {}).items()}
    tight: list[tuple[float, _Fastener, str]] = []
    hidden: dict[tuple[str, ...], list[tuple[_Fastener, str]]] = defaultdict(list)
    nuts = {p.path: p for p in study.parts if isinstance(p.part, Nut)}
    pairs = [(f, h, nuts[h.path]) for f in study.screws for h in f.holders if h.kind == "nut"]
    for f, h, placed in ctx.examine(pairs):
        nut = placed.part
        assert isinstance(nut, Nut)
        end = max(f.tip, h.end) + nut.height
        found = _in_the_way(study, f, nut.widest / 2 - 0.1, h.start + 0.05, end)
        pocket = _pocket(study, f, placed, end - nut.height - h.start) if found else set()
        found = [path for path in found if path not in pocket]
        if found:
            make = error if set(found) & _held(f) else warning
            yield make(
                f"{_short(found)} is in the way when {h.path} goes on", h.path, *found, at=f.at,
                fix="turn the screw round with head_on=, or use a rivet nut or tapped hole",
            )  # fmt: skip
            continue
        beyond = _in_the_way(study, f, nut.across_flats / 2, h.end + 0.05, h.end + TOOL_BEHIND_NUT)
        if inside := set(beyond) & _held(f):
            hidden[tuple(sorted(inside))].append((f, h.path))
            continue
        if pocket:
            continue  # its flat walls hold the nut, so it needs no wrench
        need = next((od for size, od in sockets.items() if abs(size - nut.across_flats) < 0.3), None)
        room = need if need is not None else ROOMY * nut.across_flats
        if not _in_the_way(study, f, room / 2, h.start + nut.height / 3, end):
            continue
        if need is not None:
            yield warning(
                f"a {need:.1f} mm socket does not fit round {h.path}", h.path, at=f.at, limit=need, unit="mm",
                fix="use an open-ended wrench, or give the nut more room",
            )  # fmt: skip
            continue
        low, high = nut.widest / 2, room / 2
        for _ in range(6):
            middle = (low + high) / 2
            low, high = (
                (low, middle)
                if _in_the_way(study, f, middle, h.start + nut.height / 3, end)
                else (middle, high)
            )
        tight.append((2 * low, f, h.path))
    for paths, cases in hidden.items():
        names = [name for _, name in cases]
        yield warning(
            f"{_short(names)} inside {_short(list(paths))}, where only a wrench through an open end reaches",
            *names, *paths, at=cases[0][0].at,
            fix="use a rivet nut or tapped hole, or go through both walls with a crush sleeve",
        )  # fmt: skip
    if tight:
        least, f, path = min(tight, key=lambda t: t[0])
        yield unresolved(
            f"{_count(len(tight), 'nut')} with less room than {ROOMY:g} x the wrench size. {path} has "
            f"least: a socket up to {least:.1f} mm ({to_inch(least):.2f} in) outside diameter fits",
            *(p for _, _, p in tight), at=f.at, measured=least, unit="mm",
            fix="measure the team's socket and pass options={'socket_od_mm': {'3/8': ...}}",
        )  # fmt: skip


def _pocket(study: _Study, f: _Fastener, nut: Placed, travel: float) -> set[str]:
    """Parts with flat walls that the nut slides in between, along its screw, and cannot turn in."""
    solid, axis = study.scene._manifold(nut), f.placed.frame.z_axis
    if solid is None:
        return set()
    far = [travel * c for c in axis]
    slide = (solid + solid.translate(far)).hull()
    turn = nut.frame @ Frame.rotation("+Z", 30) @ nut.frame.inverse()  # corners to where the flats were
    turned = solid.transform(turn.matrix[:3, :])
    out = set()
    low, high = np.array(slide.bounding_box()).reshape(2, 3)
    for p in study.near(low, high):
        body = study.scene._manifold(p) if p.path != f.path and p.path not in f.own else None
        if body is None or (slide ^ body).volume() > BLOCKED_VOLUME:
            continue
        if (turned ^ body).volume() > (solid ^ body).volume() + HOLDS_NUT:
            out.add(p.path)
    return out


def _size_of(name: str | float) -> float:
    """``"3/8"`` in inches, or a number in mm, as mm."""
    from fractions import Fraction

    return inch(float(Fraction(name))) if isinstance(name, str) else float(name)


# Clamping ----------------------------------------------------------------------------------------------


@check(
    "fastening.crush",
    "Bolts do not squeeze hollow tube, or parts that do not meet",
    Method.MESH,
    assumes=["a 1/16 in wall needs support inside; a 1/8 in wall should have it (FRC practice)"],
    limits=["does not calculate the clamp force that a wall can take"],
)
def crush(ctx: Context) -> Iterator[Finding]:
    found: dict[str, tuple[float, float, list[_Fastener]]] = {}
    apart: dict[tuple[str, str], tuple[float, list[_Fastener]]] = {}
    for f in ctx.examine(_study(ctx).screws):
        for above, below in f.gaps():
            hollow = any(a[1] - 0.05 <= above.bottom and below.top <= b[0] + 0.05
                         for n in f.layers for a, b in pairwise(n.walls))  # fmt: skip
            if not (hollow or above.hardware or below.hardware or isinstance(f.item, ShoulderScrew)):
                air = below.top - above.bottom
                apart.setdefault((above.path, below.path), (air, []))[1].append(f)
        for n in f.layers:
            clamped = [w for w in n.walls if w[1] > 0.05 and w[0] < f.end_of_grip - 0.05]
            for a, b in pairwise(clamped):
                if b[0] - a[1] > LOOSE and not _filled(f, n, (a[1], b[0])):
                    wall, gap = min(a[1] - a[0], b[1] - b[0]), b[0] - a[1]
                    path = n.placed.path
                    found.setdefault(path, (wall, gap, []))[2].append(f)
    for path, (wall, gap, who) in found.items():
        names = [f.path for f in who]
        make = error if wall <= THIN_WALL else warning
        yield make(
            f"{_short(names)} squeeze{'s' if len(names) == 1 else ''} the hollow of {path} with nothing "
            f"inside; its wall is {to_inch(wall):.3f} in",
            path, *names, at=who[0].at, measured=gap, unit="mm",
            fix=f"pass crush='sleeve' to fasten() for a {to_inch(gap):.3f} in metal sleeve, or crush='block'",
        )  # fmt: skip

    for (above, below), (air, who) in apart.items():
        yield error(
            f"{_names(who)} pull{'s' if len(who) == 1 else ''} {above} and {below} together across "
            f"{air:.1f} mm of air, which bends them or leaves the joint loose",
            above, below, *(f.path for f in who), at=who[0].at, measured=air, limit=LOOSE, unit="mm",
            fix=f"close the gap, or put a {to_inch(air):.3f} in spacer in it: crush='sleeve' in fasten()",
        )  # fmt: skip


def _filled(f: _Fastener, hollow: _Layer, gap: Interval) -> bool:
    """Whether other parts on the axis fill the gap, apart from ``LOOSE``."""
    inside = [(max(w[0], gap[0]), min(w[1], gap[1])) for n in f.layers if n is not hollow for w in n.walls]
    solid = sum(max(0.0, b - a) for a, b in inside)
    return gap[1] - gap[0] - solid <= LOOSE


@check(
    "fastening.edge-distance",
    "Holes keep their distance from edges and from each other",
    Method.MESH,
    assumes=["1.5 diameters is the least and 2 normal from hole to edge (NASA RP-1228); 2.5 for plastic",
             "screws keep 2.5 of their own diameters between their middles, whatever the size of their holes "
             "(Aluminum Design Manual 2015, J.5.2). Rivets and other holes count with the size of the hole"],
    limits=["judges parts the team makes, not bought ones", "ignores the direction of the load",
            "compares only holes that are drilled from the same face"],
)  # fmt: skip
def edge_distance(ctx: Context) -> Iterator[Finding]:
    study = _study(ctx)
    worst: dict[tuple[int, str], list[tuple[float, _Fastener, str]]] = defaultdict(list)
    makers: dict[tuple[str, str], list[_Fastener]] = defaultdict(list)
    for f in ctx.examine(study.fasteners):
        size = f.item.diameter if isinstance(f.item, BlindRivet) else f.item.shank_diameter
        for n in f.layers:
            made = _made(n.placed.part)
            if made is None or not n.walls or isinstance(made, TurnedSpacer):
                continue
            drilled = [h for i, h in enumerate(made.holes) if _on(n.placed, made, i, f.placed.frame)]
            if not drilled:
                continue  # not a drilled hole, such as the tapped end of a shaft
            if any(h.hole.set_by for h in drilled):
                makers[next(h.hole.set_by for h in drilled if h.hole.set_by), n.placed.path].append(f)
                continue
            least, wanted = _edge_limits(n.placed.part)
            for wall in n.walls:
                if wall[0] > f.tip or wall[1] < 0:
                    continue
                edge = _to_edge(n, f.placed.frame, sum(wall) / 2, size)
                if edge is not None and edge < wanted * size - 0.05:
                    level = "error" if edge < least * size - 0.05 else "warning"
                    worst[id(made), level].append((edge / size, f, n.placed.path))
                    break
    for (_, level), cases in worst.items():
        ratio, f, path = min(cases, key=lambda c: c[0])
        size = f.item.diameter if isinstance(f.item, BlindRivet) else f.item.shank_diameter
        least, wanted = _edge_limits(next(n for n in f.layers if n.placed.path == path).placed.part)
        make, limit = (error, least) if level == "error" else (warning, wanted)
        yield make(
            f"{_count(len(cases), 'hole')} in {path} under {limit:g} diameters from an edge. The worst, for "
            f"{f.path}, has {ratio * size:.1f} mm ({ratio:.1f} diameters)",
            path, *dict.fromkeys(c[1].path for c in cases), at=f.at, measured=ratio * size,
            limit=wanted * size, unit="mm", fix=f"keep the hole {wanted * size:.1f} mm or more from the edge",
        )  # fmt: skip
    for (maker, path), who in makers.items():
        yield info(
            f"{_count(len(who), 'hole')} in {path} where {maker} puts them; edge distance not judged", path
        )
    yield from _spacing(study)


def _edge_limits(part: Part) -> tuple[float, float]:
    return edge_limits(_material(part) if kind_of(part) == "metal" else "plastic")


def _to_edge(n: _Layer, axis: Frame, depth: float, size: float) -> float | None:
    """Distance from the axis to the nearest edge of the wall at ``depth``, looking every 10 degrees."""
    inverse = n.placed.frame.inverse()
    mesh = geometry.mesh(undrilled(n.placed.part), LOD.MECHANICAL, 0.05)
    middle = np.array([inverse.point(axis.point((0.0, 0.0, depth)))])
    radius = max(size, n.hole.diameter if n.hole else 0.0) / 2 + PROBE
    out = []
    for a in np.radians(np.arange(0, 360, 10)):
        way = inverse.direction(axis.direction((math.cos(a), math.sin(a), 0.0)))
        stretches = crossings(mesh, middle, way)[0]
        out += [min((b for s, b in stretches if s < radius and b > radius), default=radius)]
    return float(min(out)) if out else None


def _spacing(study: _Study) -> Iterator[Finding]:
    seen: set[int] = set()
    for p in study.parts:
        made = _made(p.part)
        if made is None or id(made) in seen:
            continue
        seen.add(id(made))
        close: list[tuple[float, int, int]] = []
        for i, a in enumerate(made.holes):
            for j, b in enumerate(made.holes[:i]):
                if a.face != b.face or max(a.hole.diameter, b.hole.diameter) > SMALL_HOLE:  # an edge instead
                    continue
                apart = math.hypot(a.x - b.x, a.y - b.y)
                between = apart - (a.hole.diameter + b.hole.diameter) / 2  # metal
                sizes = _in_the_rule(a), _in_the_rule(b)
                if apart - sum(sizes) / 2 < (SPACING_MINIMUM - 1) * max(sizes) - 0.1:
                    close.append((between, i, j))
        if not close:
            continue
        between, i, j = min(close)
        a, b = made.holes[i], made.holes[j]
        make = error if between < 1.0 else warning
        yield make(
            f"{_count(len(close), 'pair')} of holes in {p.path} too close together. On {a.face}, those at "
            f"x={a.x:.1f} y={a.y:.1f} and x={b.x:.1f} y={b.y:.1f}, leave {max(between, 0):.1f} mm",
            p.path, measured=between, unit="mm",
            fix=f"keep the middles of two screws at least {SPACING_MINIMUM} x their diameter apart",
        )  # fmt: skip


def _in_the_rule(h: DrilledHole) -> float:
    """The size that the rule for spacing counts in: "the nominal diameter of the screw", not of its hole.

    Aluminum Design Manual 2015, J.5.2 (printed in erratum 8, at aluminum.org). It says nothing about rivets
    or about holes for something else, so those count with their own size.
    """
    if h.hole.thread:
        return thread(h.hole.thread).major
    if "rivet" in (h.hole.for_fastener or "") or (play := position_needed(h)) is None:
        return h.hole.diameter
    return h.hole.diameter - play


# Rivets ------------------------------------------------------------------------------------------------


@check(
    "fastening.rivets",
    "Rivets suit their stack and their holes",
    Method.EXACT,
    limits=["the makers give no size for the formed end, so the room behind the stack is only drawn"],
)
def rivets(ctx: Context) -> Iterator[Finding]:
    for f in ctx.examine(_study(ctx).rivets):
        item = f.item
        assert isinstance(item, BlindRivet)
        reach = 0.0
        for wall in sorted(w for n in f.layers for w in n.walls if w[1] > 0.05):
            if wall[0] - reach > LOOSE:
                if wall[0] < item.stack - 0.05:
                    yield error(
                        f"there is a {wall[0] - reach:.1f} mm gap inside the stack of {f.path}; a rivet does "
                        f"not pull parts together",
                        f.path, at=f.at, measured=wall[0] - reach, unit="mm",
                        fix="close the gap, or use a screw",
                    )  # fmt: skip
                break
            reach = max(reach, wall[1])
        low, high = item.grip
        rounding = inch(0.001)
        if not low - rounding <= reach <= high + 0.01:
            yield error(
                f"{f.path} holds {to_inch(reach):.3f} in, outside its grip range of {to_inch(low):g} to "
                f"{to_inch(high):g} in",
                f.path, at=f.at, measured=reach, limit=high if reach > high else low, unit="mm",
                fix="let rivet() or choose_rivet(stack) pick the size",
            )  # fmt: skip
        elif abs(reach - item.stack) > 0.3:
            yield warning(
                f"{f.path} was set for {item.stack:.2f} mm but the parts are {reach:.2f} mm thick now",
                f.path, at=f.at, measured=reach, limit=item.stack, unit="mm", fix="call rivet() again",
            )  # fmt: skip
        small, big = item.hole_range
        for n in f.layers:
            if n.hole is not None and n.walls and not small - 0.05 <= n.hole.diameter <= big + 0.05:
                yield error(
                    f"the {n.hole.diameter:.2f} mm hole in {n.placed.path} does not suit {f.path}, which "
                    f"needs {small:.2f} to {big:.2f} mm",
                    f.path, n.placed.path, at=f.at, measured=n.hole.diameter, limit=big, unit="mm",
                    fix="use the drill size in the rivet table",
                )  # fmt: skip
