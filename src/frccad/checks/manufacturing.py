"""Can this team really make the parts? Checks on process, stock, holes, plates and prints.

The checks read the team profile and measure the parts' own solids::

    context = Context(robot, team=load_profile())
    report = run_checks(context, only=["manufacturing"])

The small shop helpers at the top (threads, drill names, drill lengths, face outlines) all read the
catalog or the solid. The drill guide and drawing code in ``frccad.fab`` uses the same helpers, so a
check and a guide can never disagree about a drill.
"""

from __future__ import annotations

import math
import re
from collections.abc import Callable, Iterable, Iterator, Sequence
from dataclasses import dataclass
from fractions import Fraction
from functools import cache
from itertools import pairwise
from typing import Any

import numpy as np
from numpy.typing import NDArray

from frccad.catalog.registry import catalog, component
from frccad.checks.context import Context
from frccad.checks.findings import Finding, Method, check, error, info, unresolved, warning
from frccad.core import geometry
from frccad.core.assembly import Placed
from frccad.core.features import DrilledHole, MadePart, Process, made
from frccad.core.frames import Frame, Vec3
from frccad.core.part import Mirrored, Origin, Part
from frccad.parts.fasteners import row_value
from frccad.parts.stock import HexShaft, TappedEnd
from frccad.team.profile import Accuracy, TeamProfile
from frccad.units import format_length, inch, lbf, to_inch
from frccad.values import MissingDataError

LARGE_HOLE = 13.0  # mm: above this a hole saw or step drill is used, as in MadePart.drill
SAME_DRILL = 0.08  # mm: closer than this is the same drill; a drill press scatters about 0.13 mm in size
CHUCK_GRIP = 25.0  # mm of drill shank inside the chuck; a shop estimate
TARGET_THREADS, FEWEST_THREADS = 5, 3  # docs/research/07 rule FAS-06: aim for five, four at low load
TAP_DRILL_OFF = 0.1  # mm: a tapped hole this close to the listed tap drill is that drill
THIN = 1.5  # mm: the least metal between two holes, or between a hole and the outside of a shaft (estimate)


# Threads and drills -----------------------------------------------------------------------------------


@dataclass(frozen=True, slots=True)
class Thread:
    """One screw thread, in mm and N, from the catalog's thread and hole tables."""

    name: str
    major: float
    pitch: float
    tap_drill: float
    close_hole: float
    free_hole: float
    pullout_6061: float | None  # N per mm of engagement in 6061-T6; calculated, None when not listed


@cache
def threads() -> dict[str, Thread]:
    """Every thread in the catalog by name, such as ``"10-32"`` or ``"M5"``."""
    out = {}
    for row in component("generic.thread-and-hole-table-inch").record.options:
        pull = row.get("pullout_lb_per_in_6061t6")
        out[row["thread"]] = Thread(
            row["thread"], inch(row["major_dia_in"]), inch(1 / row["threads_per_in"]),
            inch(row["tap_drill_aluminum_in"]), inch(row["clearance_shop_close_in"]),
            inch(row["clearance_shop_free_in"]), lbf(pull) / inch(1) if pull else None,
        )  # fmt: skip
    for row in component("generic.thread-and-hole-table-metric").record.options:
        out[row["thread"]] = Thread(
            row["thread"], row["major_dia_mm"], row["pitch_mm"], row["tap_drill_mm"],
            row["clearance_close_mm"], row["clearance_normal_mm"], None,
        )  # fmt: skip
    return out


def thread(name: str) -> Thread:
    """A thread by name. Raises MissingDataError when the catalog does not list it."""
    found = threads().get(name) or threads().get(name.partition("x")[0])
    if found is None:
        raise MissingDataError(f"thread {name!r} (known: {', '.join(threads())})", "thread and hole table")
    return found


@dataclass(frozen=True, slots=True)
class DrillSize:
    """A drill you can take from an index. ``error`` is its size minus the hole that was asked for."""

    name: str
    diameter: float
    error: float

    def __str__(self) -> str:
        in_inches = self.name.endswith(" in")
        return self.name if in_inches else f"{self.name} ({to_inch(self.diameter):.3f} in)"


@cache
def _drill_index() -> dict[str, float]:
    """Drill names and diameters: every one named in the catalog, plus the 1/64 in fractions."""
    out: dict[str, float] = {}
    for row in component("generic.thread-and-hole-table-inch").record.options:
        for name in ("tap_drill_aluminum", "clearance_shop_close", "clearance_shop_free"):
            out[str(row[name])] = inch(row[f"{name}_in"])
    for item in catalog().values():
        for row in item.record.options if item.category == "tool" else ():
            size = row.get("bore_in", row.get("diameter_in"))
            if "drill" in row and isinstance(size, (int, float)):
                out.setdefault(str(row["drill"]), inch(size))
    for n in range(4, 129):  # 1/16 in to 2 in; hole saws and step drills come in these sizes too
        out.setdefault(f"{_mixed(Fraction(n, 64))} in", inch(n / 64))
    return {k: v for k, v in out.items() if "/" not in k or k.endswith(" in")}


def _mixed(size: Fraction) -> str:
    whole, part = divmod(size, 1)
    return " ".join(str(p) for p in (whole, part) if p) or "0"


def drill_for(diameter: float) -> DrillSize:
    """The drill nearest to a hole size. A hole that is not near any drill is named in mm.

    Number and letter drills win over fractions when both are close, because FRC holes use them.
    """
    near = sorted(_drill_index().items(), key=lambda kv: (abs(kv[1] - diameter), kv[0].endswith(" in")))
    name, size = near[0]
    if abs(size - diameter) > SAME_DRILL:
        return DrillSize(f"{diameter:g} mm", diameter, 0.0)
    return DrillSize(name, size, size - diameter)


def drill_lengths(diameter: float) -> tuple[float, float]:
    """(flute length, overall length) of a jobber drill, from the catalog.

    A size between two listed drills takes the shorter of its two neighbours, which is the safe side.
    """
    rows = sorted(
        (inch(r["diameter_in"]), inch(r["flute_length_in"]), inch(r["overall_length_in"]))
        for c in catalog().values()
        if c.category == "tool"
        for r in c.record.options
        if "flute_length_in" in r
    )
    if not rows:
        raise MissingDataError("the length of jobber drills", "catalog (category tool, 'flute_length_in')")
    exact = [r for r in rows if abs(r[0] - diameter) < 0.02]
    if exact:
        return min(r[1] for r in exact), min(r[2] for r in exact)
    below = [r for r in rows if r[0] < diameter]
    above = [r for r in rows if r[0] > diameter]
    if not below or not above:
        raise MissingDataError(f"the length of a {drill_for(diameter)} drill", "catalog jobber drill table")
    pair = (below[-1], above[0])
    return min(r[1] for r in pair), min(r[2] for r in pair)


def drill_reach(diameter: float) -> float:
    """How deep a jobber drill can go with its shank held in the chuck."""
    return drill_lengths(diameter)[1] - CHUCK_GRIP


# Reading a part ---------------------------------------------------------------------------------------


@dataclass(frozen=True, slots=True)
class Line:
    a: tuple[float, float]
    b: tuple[float, float]

    def distance(self, x: float, y: float) -> float:
        ax, ay = self.a
        dx, dy = self.b[0] - ax, self.b[1] - ay
        t = ((x - ax) * dx + (y - ay) * dy) / (dx * dx + dy * dy or 1.0)
        t = min(1.0, max(0.0, t))
        return math.hypot(x - ax - t * dx, y - ay - t * dy)


@dataclass(frozen=True, slots=True)
class Circle:
    center: tuple[float, float]
    radius: float
    rim: bool = False  # the outside of a round face, and not a hole in it

    def distance(self, x: float, y: float) -> float:
        return abs(math.hypot(x - self.center[0], y - self.center[1]) - self.radius)


Outline = tuple[Line | Circle, ...]
_outlines: dict[tuple[str, str], Outline] = {}


def face_outline(part: MadePart, face: str) -> Outline:
    """The real edges of a machinable face, measured on the solid, in that face's X and Y.

    Holes are circles. Every other curve is a chain of short lines.
    """
    key = (part.key, face)
    if key not in _outlines:
        _outlines[key] = tuple(_face_edges(part, part.faces()[face]))
    return _outlines[key]


def _face_edges(part: MadePart, frame: Frame) -> Iterator[Line | Circle]:
    from build123d import GeomType

    into = frame.inverse()

    def flat(p: Any) -> tuple[float, float]:
        x, y, _ = into.point((p.X, p.Y, p.Z))
        return x, y

    for f in part.shape().faces():
        if f.geom_type != GeomType.PLANE:
            continue
        n, c = f.normal_at(), f.center()
        aligned = sum(a * b for a, b in zip(frame.z_axis, (n.X, n.Y, n.Z), strict=True))
        if aligned < 0.9999 or abs(into.point((c.X, c.Y, c.Z))[2]) > 0.01:
            continue
        rim = f.outer_wire().edges()
        for e in f.edges():
            if e.geom_type == GeomType.LINE:
                yield Line(flat(e.position_at(0)), flat(e.position_at(1)))
            elif e.geom_type == GeomType.CIRCLE and e.is_closed:
                yield Circle(flat(e.arc_center), e.radius, rim=len(rim) == 1 and e.is_same(rim[0]))
            else:
                pts = [flat(e.position_at(i / 12)) for i in range(13)]
                yield from (Line(a, b) for a, b in pairwise(pts))


def wall_at(part: MadePart, hole: DrilledHole) -> tuple[float, float]:
    """(thickness of the first wall, depth to the far side) under a hole, from the part's stock."""
    stock = part.stock()
    form = str(stock.get("form", ""))
    if form == "rectangular tube":
        side = "height" if hole.face in {"top", "bottom"} else "width"
        return float(stock["wall"]), float(stock[side])
    if form == "sheet":
        return float(stock["thickness"]), float(stock["thickness"])
    if "across_flats" in stock:
        return float(stock["across_flats"]), float(stock["across_flats"])
    if form == "round tube":
        outside = float(stock["outside_diameter"])
        return (outside - float(stock["inside_diameter"])) / 2, outside
    if form == "round bar" and hole.face in {"start", "end"}:
        return float(stock["length"]), float(stock["length"])
    raise MissingDataError(f"the wall thickness under a hole in {form or 'this stock'}", part.description)


def hole_depth(part: MadePart, hole: DrilledHole) -> float:
    if hole.hole.depth is not None:
        return hole.hole.depth
    wall, far = wall_at(part, hole)
    return wall if hole.through == "wall" else far


def family(material: str) -> str:
    """``"aluminum"``, ``"polycarbonate"`` or ``""`` when it is neither."""
    name = material.lower()
    if any(k in name for k in ("polycarb", "lexan", "tuffak")):
        return "polycarbonate"
    return "aluminum" if name[:4] in {"6061", "6063", "7075", "5052", "2024"} or "alumin" in name else ""


def position_needed(hole: DrilledHole) -> float | None:
    """How far a clearance hole may be out of place before its screw stops fitting, in mm.

    A screw through two equal clearance holes tolerates a centre offset of hole minus screw. This gives
    our part all of it, which assumes the mating hole is where it should be. None when the hole does not
    name a screw, because then nothing says what it needs.
    """
    if hole.hole.for_fastener is None or hole.hole.thread:
        return None
    name = hole.hole.for_fastener
    if rivet := re.fullmatch(r"([\d.]+) in rivet", name):
        return hole.hole.diameter - inch(float(rivet[1]))
    known = next((t for t in threads() if name == t or name.startswith((t + " ", t + "x"))), None)
    return None if known is None else hole.hole.diameter - thread(known).major


def fastener_words(name: str) -> str:
    """What a hole is for, as people say it: ``3/16 in rivet``, or ``10-32 screw``."""
    if rivet := re.fullmatch(r"([\d.]+) in rivet", name):
        size = Fraction(float(rivet[1])).limit_denominator(64)
        return f"{size if abs(size - float(rivet[1])) < 1e-3 else rivet[1]} in rivet"
    return f"{name} screw" if name in threads() else name


# Checks -----------------------------------------------------------------------------------------------


Item = tuple[str, MadePart, int]


def _made(ctx: Context) -> tuple[list[Item], list[Finding]]:
    """Each different made part once as (path of the first one, the part, how many), and what is left out.

    A mirrored part is judged as the part that the shop makes, and a curved sheet as it lies flat. When that
    part cannot be worked out, there is an unresolved finding for it, which every check must pass on.
    """
    seen: dict[str, list[Any]] = {}
    lost: dict[str, Finding] = {}
    for p in ctx.parts:
        try:
            part = made(p.part)
            part = part and part.as_cut()
        except MissingDataError as missing:
            fix = "make the other hand as a part of its own, or correct other_hand() in the part's class"
            lost.setdefault(p.part.key, unresolved(
                f"{p.part.description} was not checked: {missing}", p.path,
                fix=fix if isinstance(p.part, Mirrored) else "change the part as this says",
            ))  # fmt: skip
            continue
        if part is not None:
            seen.setdefault(part.key, [p.path, part, 0])[2] += 1
    return [(a, b, c) for a, b, c in seen.values()], list(lost.values())


def _cut(items: Sequence[Item]) -> list[Item]:
    """Only the parts whose holes the shop drills. The holes of a printed part are printed."""
    return [i for i in items if i[1].origin is not Origin.PRINTED]


def _printed(ctx: Context) -> Iterator[Placed]:
    seen: set[str] = set()
    for p in ctx.parts:
        if p.part.origin is Origin.PRINTED and p.part.key not in seen:
            seen.add(p.part.key)
            yield p


def _team(ctx: Context) -> TeamProfile:
    if ctx.team is None:
        raise MissingDataError("the team profile; pass Context(..., team=load_profile())")
    return ctx.team


def _each[T](
    items: Iterable[T], path: Callable[[T], str], look: Callable[[T], Iterable[Finding]]
) -> Iterator[Finding]:
    """Run ``look`` on every item, so that missing data for one part does not hide the others."""
    said: set[tuple[str, str]] = set()
    for item in items:
        try:
            yield from look(item)
        except MissingDataError as missing:
            if (key := (path(item), str(missing))) not in said:
                said.add(key)
                yield unresolved(
                    str(missing), path(item), fix="add the value to the catalog, with its source"
                )


def hole_name(hole: DrilledHole) -> str:
    """The hole in words, with its place in the face's own coordinates, as they were given to ``drill()``."""
    use = f" for {hole.reason}" if hole.reason else ""
    at = f"x={to_inch(hole.x):.3f}, y={to_inch(hole.y):.3f} in"
    return f"the {format_length(hole.hole.diameter)} hole{use} on {hole.face} at {at}"


@check(
    "manufacturing.process", "Every process is one the team can do", Method.EXACT,
    limits=["Trusts each part's own list of processes.", "Does not judge how hard a permitted process is."],
)  # fmt: skip
def check_process(ctx: Context) -> Iterator[Finding]:
    team = _team(ctx)
    parts, lost = _made(ctx)
    yield from lost
    jobs = [(path, part.processes(), part.description) for path, part, _ in parts]
    jobs += [(p.path, {Process.PRINT_3D}, p.part.description) for p in _printed(ctx)]
    for path, processes, name in ctx.examine(jobs):
        for process in sorted(processes):
            ability = team.can(process)
            words = process.value.replace("_", " ")
            if ability.can == "no":
                yield error(
                    f"{name} needs {words}, which the team cannot do", path,
                    fix="redesign it for saw, drill, lathe or printer, or buy a part that does this job",
                )  # fmt: skip
            elif ability.can == "limited":
                yield warning(f"{name} needs {words}, which is limited: {ability.note}", path)


@check(
    "manufacturing.part-names", "Different parts have different names in the shop", Method.EXACT,
    limits=["Compares names only; it cannot tell whether a name is a good one."],
)  # fmt: skip
def check_part_names(ctx: Context) -> Iterator[Finding]:
    named: dict[str, list[str]] = {}
    parts, lost = _made(ctx)
    yield from lost
    for path, part, _ in ctx.examine(parts):
        named.setdefault((part.part_id or part.description).casefold(), []).append(path)
    for name, paths in named.items():
        if len(paths) > 1:
            yield error(
                f"{len(paths)} different parts are all called {name!r}, so one could be made in place of "
                "another", *paths,
                fix="give each its own name or part_id; the shop packages need that too",
            )  # fmt: skip


@check(
    "manufacturing.stock", "The raw material is on the team's rack", Method.EXACT,
    assumes=["A part may use a full stock length; the saw kerf and end trim are not subtracted."],
    limits=["Does not count how much stock is left.", "Plate length is limited by manufacturing.plate-size."],
)  # fmt: skip
def check_stock(ctx: Context) -> Iterator[Finding]:
    team = _team(ctx)

    def look(item: tuple[str, MadePart, int]) -> Iterator[Finding]:
        path, part, _ = item
        stock = part.stock()
        form = str(stock.get("form", ""))
        if form in ROUND and team.stock.round is None:
            not_said.setdefault(form, []).append((path, part))
            return
        found, offered = _on_rack(team, part, stock)
        if found is None:
            yield error(
                f"{part.description}: this {form} is not on the rack", path,
                fix=f"use one of: {offered}; or add it to team/profile.yaml",
            )  # fmt: skip
            return
        length, longest = float(stock["length"]), getattr(found, "length_in", None)
        if longest is not None and length > inch(longest):
            yield error(
                f"{part.description} is longer than the {longest:g} in stock", path,
                measured=length, limit=inch(longest), unit="mm", fix="shorten it, or splice it with gussets",
            )  # fmt: skip
        alloy = getattr(found, "material", None)
        if alloy is not None and alloy != part.material:
            yield warning(
                f"{part.description} is designed in {part.material}, but the rack has {alloy}", path,
                fix=f"set material={alloy!r}, or add the alloy to team/profile.yaml",
            )  # fmt: skip
        if form == "rounded hex shaft":
            yield warning(
                f"{part.description} is rounded hex; the profile does not say whether the rack has it", path
            )
        if not found.confirmed:
            yield info(f"{part.description} relies on stock the team has not confirmed", path)

    not_said: dict[str, list[tuple[str, MadePart]]] = {}
    parts, lost = _made(ctx)
    yield from lost
    yield from _each(ctx.examine(_cut(parts)), lambda i: i[0], look)
    for form, needed in not_said.items():
        names = sorted({part.description for _, part in needed})
        yield unresolved(
            f"nobody has said which {form} the team has, and {len(names)} part{'s' * (len(names) > 1)} "
            f"need{'s' * (len(names) == 1)} it: {'; '.join(names)}",
            *(path for path, _ in needed), fix="list it under stock: round: in team/profile.yaml",
        )  # fmt: skip
    for path, part, _ in ctx.examine([i for i in parts if i[1].origin is Origin.PRINTED]):
        if not any(part.material in p.materials for p in team.printers):
            known = sorted({m for p in team.printers for m in p.materials})
            yield error(
                f"{part.description}: no printer in the team profile prints {part.material}", path,
                fix=f"use one of {', '.join(known)}; or add it to team/profile.yaml",
            )  # fmt: skip


ROUND = {"round bar", "round tube"}


def _on_rack(team: TeamProfile, part: MadePart, stock: dict[str, str | float]) -> tuple[Any, str]:
    form = str(stock.get("form", ""))
    if form == "rectangular tube":
        rack = [f"{t.width_in:g} x {t.height_in:g} x {t.wall_in:g} in" for t in team.stock.tube]
        size = (float(stock["width"]), float(stock["height"]), float(stock["wall"]))
        return team.tube_stock(*size), "; ".join(rack)
    if form == "sheet":
        kind = family(part.material)
        if not kind:
            raise MissingDataError(f"which {part.material} sheet the team has", part.description)
        sheets = team.stock.aluminum_sheet if kind == "aluminum" else team.stock.polycarbonate
        t = float(stock["thickness"])
        near = [s for s in sheets if abs(inch(s.thickness_in) - t) <= 0.05]
        return (near[0] if near else None), f"{', '.join(f'{s.thickness_in:g}' for s in sheets)} in {kind}"
    if "across_flats" in stock:
        flats = float(stock["across_flats"])
        near = [s for s in team.stock.hex_shaft if abs(inch(s.across_flats_in) - flats) <= 0.05]
        return (near[0] if near else None), ", ".join(
            f"{s.across_flats_in:g} in hex" for s in team.stock.hex_shaft
        )
    if form in ROUND:
        rack = team.stock.round or []
        outside = float(stock.get("outside_diameter", stock.get("diameter", 0.0)))
        bore = float(stock["inside_diameter"]) if form == "round tube" else None
        have = [
            f"{r.diameter_in:g} in{f' with a {r.bore_in:g} in bore' if r.bore_in else ''}"
            for r in rack if (r.bore_in is None) == (bore is None)
        ]  # fmt: skip
        return team.round_stock(outside, bore), f"{', '.join(have) or 'nothing'} in {form}"
    raise MissingDataError(f"whether the team stocks {form or 'this form'}", part.description)


@check(
    "manufacturing.hole-edge", "Holes keep enough material around them", Method.HEURISTIC,
    assumes=[
        "Edge distance in aluminum: 2 x diameter wanted, 1.5 x is the least (NASA RP-1228).",
        "Polycarbonate: 2.5 x wanted (estimate), 2 x is the least (sheet maker).",
        "Holes over 13 mm are judged by the metal left beside them: 6 mm wanted, 3 mm is the least.",
        "Across a tube, 1.5 x diameter is enough, because the side wall backs up the edge (estimate).",
    ],
    limits=["Looks at the drilled face only, not at the far wall of a tube.", "Does not calculate stress."],
)  # fmt: skip
def check_hole_edges(ctx: Context) -> Iterator[Finding]:
    parts, lost = _made(ctx)
    yield from lost
    items = [(path, part, h) for path, part, _ in parts for h in part.holes]

    def look(item: tuple[str, MadePart, DrilledHole]) -> Iterator[Finding]:
        yield from _hole_room(*item)
        yield from _side_wall_room(*item)

    yield from _each(ctx.examine(items), lambda i: i[0], look)


def _hole_room(path: str, part: MadePart, hole: DrilledHole) -> Iterator[Finding]:
    """Room to the free edges of the face, to the corners of a tube, and to the other holes."""
    if _is_rod(part):
        yield from _rod_room(path, part, hole)
        return
    tube = part.stock().get("form") == "rectangular tube"
    free: list[Line | Circle] = []
    corners: list[Line] = []  # the long edges of a tube, where the side wall carries on from the face
    circles: list[Circle] = []
    for item in face_outline(part, hole.face):
        if isinstance(item, Circle) and item.rim:
            free.append(item)
        elif isinstance(item, Circle):
            if math.hypot(item.center[0] - hole.x, item.center[1] - hole.y) > 0.02:
                circles.append(item)
        elif abs(item.a[1] - item.b[1]) > 0.01 or not tube:
            free.append(item)
        else:
            corners.append(item)
    if not free:
        yield unresolved(f"{part.description}: could not find the edges of face {hole.face}", path)
        return
    outside = not has_metal(part, hole)
    yield from _edge_room(path, part, hole, free, outside)
    if corners and not outside:
        yield from _corner_room(path, part, hole, corners)
    yield from _hole_gaps(path, part, hole, circles)


def _is_rod(part: MadePart) -> bool:
    return "across_flats" in part.stock() or part.stock().get("form") == "round tube"


def width_at(part: MadePart, x: float) -> float:
    """How thick a shaft or a round tube is at a distance from its start, with its turned ends and grooves."""
    stock = part.stock()
    sizes = [float(stock.get("across_flats") or stock["outside_diameter"])]
    if isinstance(part, HexShaft):
        for turn, from_end in ((part.start_turn, x), (part.end_turn, part.length - x)):
            if turn and from_end < turn.length:
                sizes.append(turn.diameter)
        sizes += [g.diameter for g in part.grooves if g.at < x < g.at + g.width]
    return min(sizes)


def _rod_room(path: str, part: MadePart, hole: DrilledHole) -> Iterator[Finding]:
    """The metal runs on round a shaft past the edge of a flat, so the ends and the two sides count."""
    width, length, r = width_at(part, hole.x), float(part.stock()["length"]), hole.hole.diameter / 2
    outside = not has_metal(part, hole)
    seen = face_outline(part, hole.face)
    circles = [c for c in seen if isinstance(c, Circle)]
    edges = [e for e in seen if isinstance(e, Line) and abs(e.a[1] - e.b[1]) > 0.01]
    if not edges or width < float(part.stock().get("across_flats", 0.0)):
        # A round surface has no edges of its own: it ends where the part ends.
        edges = [Line((x, -width), (x, width)) for x in (0.0, length)]
        circles = [Circle((h.x, h.y), h.hole.diameter / 2) for h in part.holes if h.face == hole.face]
    yield from _edge_room(path, part, hole, edges, outside)
    apart = [c for c in circles if math.hypot(c.center[0] - hole.x, c.center[1] - hole.y) > 0.02]
    yield from _hole_gaps(path, part, hole, apart)
    side = width / 2 - abs(hole.y) - r
    if side < THIN and not outside:
        yield error(
            f"{part.description}: {hole_name(hole)} leaves {format_length(max(side, 0.0))} beside it, where "
            f"the part is {format_length(width)} thick", path,
            measured=side, limit=THIN, unit="mm", fix="use a smaller hole, or a thicker place on the part",
        )  # fmt: skip


def _edge_room(
    path: str, part: MadePart, hole: DrilledHole, edges: Sequence[Line | Circle], outside: bool
) -> Iterator[Finding]:
    d = hole.hole.diameter
    want, least = (2.5, 2.0) if family(part.material) == "polycarbonate" else (2.0, 1.5)
    gap = min(e.distance(hole.x, hole.y) for e in edges)
    if d > LARGE_HOLE:
        gap, want_mm, least_mm, what = gap - d / 2, 6.0, 3.0, "metal beside it"
    else:
        want_mm, least_mm, what = want * d, least * d, "from its centre to the edge"
    if outside:
        yield error(
            f"{part.description}: {hole_name(hole)} is off the metal, or runs into another hole or cut", path,
            measured=0.0, limit=least_mm, unit="mm", fix="move the hole, or the cut that it meets",
        )  # fmt: skip
    elif gap < want_mm - 1e-6 and hole.hole.set_by:
        yield info(
            f"{part.description}: {hole_name(hole)} has {format_length(gap)} {what}. {hole.hole.set_by} puts "
            "it there", path, measured=gap, limit=want_mm, unit="mm",
        )  # fmt: skip
    elif gap < least_mm - 1e-6:
        yield error(
            f"{part.description}: {hole_name(hole)} has {format_length(gap)} {what}", path,
            measured=gap, limit=least_mm, unit="mm",
            fix=f"move it to at least {format_length(want_mm)}",
        )  # fmt: skip
    elif gap < want_mm - 1e-6:
        yield warning(
            f"{part.description}: {hole_name(hole)} has only {format_length(gap)} {what}", path,
            measured=gap, limit=want_mm, unit="mm", fix=f"move it to at least {format_length(want_mm)}",
        )  # fmt: skip


def _corner_room(path: str, part: MadePart, hole: DrilledHole, corners: Sequence[Line]) -> Iterator[Finding]:
    """The side wall holds the metal beside the hole, so there is one limit here, and it is softer."""
    r = hole.hole.diameter / 2
    gap = min(e.distance(hole.x, hole.y) for e in corners)
    least = min(3 * r, r + 6.0)
    if gap < least - 1e-6:
        broken = gap < r + 1.5  # it breaks out of the corner, or leaves a sliver
        yield (error if broken else warning)(
            f"{part.description}: {hole_name(hole)} is {format_length(gap)} from the corner of the tube",
            path,
            measured=gap, limit=r + 1.5 if broken else least, unit="mm",
            fix=f"keep its centre {format_length(least)} from the corner",
        )  # fmt: skip


def _hole_gaps(path: str, part: MadePart, hole: DrilledHole, circles: Sequence[Circle]) -> Iterator[Finding]:
    d, r = hole.hole.diameter, hole.hole.diameter / 2
    for c in circles:
        web = math.hypot(c.center[0] - hole.x, c.center[1] - hole.y) - r - c.radius
        first = (hole.x, hole.y) < c.center  # report each pair once
        if first and web < min(d, 2 * c.radius):
            bad = web < THIN
            yield (error if bad else warning)(
                f"{part.description}: {hole_name(hole)} leaves {format_length(web)} to the next hole", path,
                measured=web, limit=THIN if bad else min(d, 2 * c.radius), unit="mm",
                fix="space the holes further apart",
            )  # fmt: skip


def _side_wall_room(path: str, part: MadePart, hole: DrilledHole) -> Iterator[Finding]:
    """A hole near the edge of a tube face meets the side wall behind it."""
    r = hole.hole.diameter / 2
    if part.stock().get("form") == "rectangular tube":
        wall, _ = wall_at(part, hole)
        across = float(part.stock()["width" if hole.face in {"top", "bottom"} else "height"])
        into = abs(hole.y) + r - (across / 2 - wall)
        if into > 0:
            yield warning(
                f"{part.description}: {hole_name(hole)} runs {format_length(into)} into the side wall of the "
                "tube, so the drill will wander", path, measured=into, limit=0.0, unit="mm",
                fix=f"keep it within {format_length(across / 2 - wall - r)} of the centreline",
            )  # fmt: skip


def is_outside(edges: Sequence[Line | Circle], x: float, y: float) -> bool:
    """Whether a point lies outside the outline, by counting edges crossed on the way out."""
    crossings = 0
    for e in edges:
        if isinstance(e, Circle):
            crossings += math.hypot(x - e.center[0], y - e.center[1]) < e.radius
            continue
        # Two sides that meet must agree on where, or a corner level with the point counts twice or never.
        ((ax, ay), (bx, by)), y = ((round(p[0], 6), round(p[1], 6)) for p in (e.a, e.b)), round(y, 6)
        if (ay > y) != (by > y) and x < ax + (y - ay) * (bx - ax) / (by - ay):
            crossings += 1
    return crossings % 2 == 0


def has_metal(part: MadePart, hole: DrilledHole) -> bool:
    """Whether a drill finds metal at the centre of a hole when every other cut is already made.

    False when the hole is past an edge or an angled end, or inside another hole.
    """
    if _is_rod(part):
        return 0 < hole.x < float(part.stock()["length"]) and abs(hole.y) < width_at(part, hole.x) / 2
    outline = face_outline(part, hole.face)
    holes = [c for c in outline if isinstance(c, Circle) and not c.rim]
    larger = [c for c in holes if c.radius > hole.hole.diameter / 2 + 0.01]
    if any(math.hypot(c.center[0] - hole.x, c.center[1] - hole.y) < c.radius for c in larger):
        return False
    edges = [e for e in outline if isinstance(e, Line) or e.rim]
    return not edges or not is_outside(edges, hole.x, hole.y)


@check(
    "manufacturing.plate-size", "Plates stay within the team's size limits", Method.EXACT,
    limits=["Uses the longest side only."],
)  # fmt: skip
def check_plate_size(ctx: Context) -> Iterator[Finding]:
    team = _team(ctx)
    parts, lost = _made(ctx)
    yield from lost
    sheets = [(p, part) for p, part, _ in parts if part.stock().get("form") == "sheet"]
    for path, part in ctx.examine(sheets):
        name = f"{family(part.material) or part.material}_plate_max_mm"
        limit = team.limits.get(name)
        size = float(part.stock()["length"])
        if limit is None:
            yield unresolved(
                f"{part.description}: no size limit for {part.material} plate", path,
                fix=f"ask what size of {part.material} the team can cut, and add it to team/profile.yaml as "
                f"limits: {name}",
            )  # fmt: skip
        elif size > limit.value:
            yield error(
                f"{part.description} is a large {family(part.material) or part.material} plate", path,
                measured=size, limit=limit.value, unit="mm",
                fix="use tube and small gussets, buy a plate, or make it in polycarbonate",
            )  # fmt: skip


@check(
    "manufacturing.print-size", "Printed parts fit a printer", Method.EXACT,
    limits=["Tries upright orientations only, not tilted ones.", "Does not add a brim or supports."],
)  # fmt: skip
def check_print_size(ctx: Context) -> Iterator[Finding]:
    team = _team(ctx)
    for p in ctx.examine(_printed(ctx)):
        size = printed_size(p.part)
        chosen = hasattr(p.part, "print_frame")
        if not any(fits_printer(size, printer.build_mm, turn=not chosen) for printer in team.printers):
            biggest = max(team.printers, key=lambda q: math.prod(q.build_mm))
            yield error(
                f"{p.part.description} is {' x '.join(f'{s:.0f}' for s in size)} mm, too big to print",
                p.path, measured=max(size), limit=max(biggest.build_mm), unit="mm",
                fix="split it into pieces that bolt together",
            )  # fmt: skip


def printed_size(part: Part) -> tuple[float, float, float]:
    """The box a print needs. Uses the part's own ``print_frame()`` when it has one."""
    lo, hi = part.bounds()
    if frame := getattr(part, "print_frame", None):
        corners = np.array([[(lo, hi)[(i >> k) & 1][k] for k in range(3)] for i in range(8)])
        turned = frame().points(corners)
        lo, hi = turned.min(axis=0), turned.max(axis=0)
    x, y, z = (float(b - a) for a, b in zip(lo, hi, strict=True))
    return x, y, z


def fits_printer(size: Sequence[float], build: Sequence[float], *, turn: bool = False) -> bool:
    """``turn`` allows the part to lie on any side. Otherwise its height is fixed."""
    a, b = (
        (sorted(size), sorted(build))
        if turn
        else ([*sorted(size[:2]), size[2]], [*sorted(build[:2]), build[2]])
    )
    return all(s <= room for s, room in zip(a, b, strict=True))


@check(
    "manufacturing.print-walls", "Printed walls are thick enough to print", Method.MESH,
    assumes=["A wall needs at least two nozzle widths, and three to be worth having.",
             "A floor, which is layers on top of each other, needs two (estimate)."],
    limits=["Samples the surface, so a very small thin spot can be missed.", "Does not judge strength."],
)  # fmt: skip
def check_print_walls(ctx: Context) -> Iterator[Finding]:
    nozzle = min(p.nozzle_mm for p in _team(ctx).printers)
    for p in ctx.examine(_printed(ctx)):
        plain = getattr(p.part, "without_text", None)  # engraved letters are not walls
        part = plain() if plain else p.part
        thin, at = thinnest_wall(part)
        bad = thin < 2 * nozzle
        if not bad and thin < 3 * nozzle and (frame := getattr(part, "print_frame", None)):
            thin, at = thinnest_wall(part, up=frame().inverse().direction((0, 0, 1)))
        if thin < 3 * nozzle:
            yield (error if bad else warning)(
                f"{p.part.description} has a wall only {thin:.2f} mm thick", p.path,
                measured=thin, limit=(2 if bad else 3) * nozzle, unit="mm", at=p.frame.point(at),
                fix=f"make every wall at least {3 * nozzle:.1f} mm",
            )  # fmt: skip


def thinnest_wall(
    part: Part, samples: int = 1500, *, up: Vec3 | None = None
) -> tuple[float, tuple[float, float, float]]:
    """(thickness, where): the shortest distance through the material between two parallel surfaces.

    With ``up``, the way that the print grows, floors are left out and only standing walls count.
    """
    m = geometry.mesh(part)
    tri = m.vertices[m.faces]
    normal = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    area = np.linalg.norm(normal, axis=1)
    keep = area > 1e-9
    tri, normal, area = tri[keep], normal[keep] / area[keep, None], area[keep]
    # The largest triangles first, and always the same ones, so that the answer is repeatable.
    chosen = np.argsort(-area)
    if up is not None:
        chosen = chosen[np.abs(normal[chosen] @ np.asarray(up)) < 0.98]
    chosen = chosen[:samples]
    start = tri[chosen].mean(axis=1) - normal[chosen] * 1e-4
    best, where = math.inf, (0.0, 0.0, 0.0)
    for block in range(0, len(chosen), 200):
        s, d = start[block : block + 200], -normal[chosen[block : block + 200]]
        t = _ray_hits(s, d, tri, normal)
        i = int(np.argmin(t))
        if t[i] < best:
            x, y, z = s[i]
            best, where = float(t[i]), (float(x), float(y), float(z))
    return best, where


def _ray_hits(
    s: NDArray[np.float64], d: NDArray[np.float64], tri: NDArray[np.float64], normal: NDArray[np.float64]
) -> NDArray[np.float64]:
    """Distance from each start along each direction to the first surface facing the other way."""
    e1, e2 = tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]
    p = np.cross(d[:, None, :], e2[None])
    det = np.einsum("tk,rtk->rt", e1, p)
    with np.errstate(divide="ignore", invalid="ignore"):
        inv = 1 / det
        q = s[:, None, :] - tri[None, :, 0]
        u = np.einsum("rtk,rtk->rt", q, p) * inv
        w = np.cross(q, e1[None])
        v = np.einsum("rk,rtk->rt", d, w) * inv
        t = np.einsum("tk,rtk->rt", e2, w) * inv
        inside = (u >= -1e-9) & (v >= -1e-9) & (u + v <= 1 + 1e-9) & (t > 1e-3)
    # The far surface must be parallel, so sharp corners are not "thin walls".
    hit = inside & (d @ normal.T > 0.98)
    return np.where(hit, t, np.inf).min(axis=1)


@check(
    "manufacturing.drill-reach", "A normal drill is long enough", Method.CALCULATION,
    assumes=["Jobber length drills with 25 mm of shank in the chuck.", "A 118 degree point."],
    limits=["Does not include a drill guide on top of the part; the fixture checks do.",
            "Does not check room for the drill press head."],
)  # fmt: skip
def check_drill_reach(ctx: Context) -> Iterator[Finding]:
    parts, lost = _made(ctx)
    yield from lost
    items = [(path, part, h) for path, part, _ in _cut(parts) for h in part.holes]

    def look(item: tuple[str, MadePart, DrilledHole]) -> Iterator[Finding]:
        path, part, hole = item
        d, depth = hole.hole.diameter, hole_depth(part, hole)
        wall, _ = wall_at(part, hole)
        if d > LARGE_HOLE:
            if hole.through == "all" and depth > wall:
                yield info(
                    f"{part.description}: cut {hole_name(hole)} from both faces, using a pilot through both",
                    path,
                )
            return
        need, reach = depth + point_length(d) + 2.0, drill_reach(d)
        if need <= reach:
            return
        hollow = hole.through == "all" and depth > 2 * wall
        what = (
            f"{part.description}: {hole_name(hole)} is {format_length(need)} deep, and a jobber "
            f"{drill_for(d)} drill reaches {format_length(reach)}"
        )
        if hollow and wall + point_length(d) + 2.0 <= reach:
            yield info(
                f"{what}. Drill each wall from its own face", path, measured=need, limit=reach, unit="mm"
            )
        else:
            yield error(what, path, measured=need, limit=reach, unit="mm", fix="use an extra-length drill")

    yield from _each(ctx.examine(items), lambda i: i[0], look)


def point_length(diameter: float) -> float:
    """Length of a 118 degree drill point, which must pass right through the work."""
    return diameter / 2 / math.tan(math.radians(59))


def _end_taps(part: MadePart) -> Iterator[tuple[str, TappedEnd, float]]:
    """Threads in the ends of a shaft: (end, the tapped hole, how thin the shaft gets round it)."""
    if not isinstance(part, HexShaft):
        return
    ends = (("start", part.start_turn, part.start_tap), ("end", part.end_turn, part.end_tap))
    for end, turn, tap in ends:
        if tap:
            sizes = [turn.diameter if turn else part.across_flats]
            for g in part.grooves:
                if (g.at if end == "start" else part.length - g.at - g.width) < tap.depth:
                    sizes.append(g.diameter)
            yield end, tap, min(sizes)


@check(
    "manufacturing.hole-size", "Holes are the right size for their threads and screws", Method.CALCULATION,
    assumes=["The tap drill is the one in the catalog's thread table. Another size is an error when it "
             "leaves under half the thread's height, or over all of it (1.0825 x pitch, ISO 68-1)."],
    limits=["Does not know how the hole is really drilled; a worn drill cuts large."],
)  # fmt: skip
def check_hole_size(ctx: Context) -> Iterator[Finding]:
    parts, lost = _made(ctx)
    yield from lost
    holes = [(path, part, h) for path, part, _ in _cut(parts) for h in part.holes]
    taps = [(path, part, t) for path, part, _ in _cut(parts) for t in _end_taps(part)]

    def look(item: tuple[str, MadePart, DrilledHole]) -> Iterator[Finding]:
        path, part, h = item
        name, d = f"{part.description}: {hole_name(h)}", h.hole.diameter
        if h.hole.thread:
            yield from _tap_drill(path, name, h.hole.thread, d)
        elif h.hole.for_fastener:
            yield from _screw_hole(path, name, h, h.hole.for_fastener)

    yield from _each(ctx.examine(holes), lambda i: i[0], look)
    yield from _each(
        ctx.examine(taps),
        lambda i: i[0],
        lambda i: _tap_drill(
            i[0], f"{i[1].description}: the tapped hole in its {i[2][0]}", i[2][1].thread, i[2][1].diameter
        ),
    )


def _tap_drill(path: str, name: str, wanted: str, diameter: float) -> Iterator[Finding]:
    t = thread(wanted)
    if abs(diameter - t.tap_drill) <= TAP_DRILL_OFF:
        return
    height = (t.major - diameter) / (1.0825 * t.pitch)
    if height < 0.5:
        what = "is too large for a {} thread: less than half a thread is left"
    elif height > 1:
        what = "is too small for a {} thread: the tap will break"
    else:
        what = "is not the usual tap drill for a {} thread"
    yield (warning if 0.5 <= height <= 1 else error)(
        f"{name} {what.format(t.name)}", path, measured=diameter, limit=t.tap_drill, unit="mm",
        fix=f"drill it {drill_for(t.tap_drill)}, or leave the thread out if a screw only passes through",
    )  # fmt: skip


def _screw_hole(path: str, name: str, hole: DrilledHole, screw: str) -> Iterator[Finding]:
    d, room = hole.hole.diameter, position_needed(hole)
    listed = _drill_of_part(screw) if room is None else None
    if room is not None and room <= 0:
        yield error(
            f"{name} is no larger than the {screw} fastener that goes through it", path,
            measured=d, limit=d - room, unit="mm", fix="use a clearance hole for that fastener",
        )  # fmt: skip
    elif listed is not None and abs(d - listed) > TAP_DRILL_OFF:
        yield error(
            f"{name} is the wrong size for {screw}, which needs {format_length(listed)}", path,
            measured=d, limit=listed, unit="mm", fix="use the hole size its maker lists",
        )  # fmt: skip
    elif room is None and listed is None:
        yield unresolved(
            f"{name} is for {screw!r}, which is not in the catalog, so nobody checked that it fits", path,
            fix="name the thread, such as for_fastener='10-32'",
        )  # fmt: skip


def _drill_of_part(name: str) -> float | None:
    """The hole that a catalog part, such as a rivet nut, asks for. None when it is not listed.

    ``name`` is a part number, or a description that ends in one: ``Tee nut, 1/4-20, 1409NT4``.
    """
    number = name.rpartition(", ")[2]
    for item in catalog().values():
        for row in item.record.options:
            if row.get("part_number") == number:
                try:
                    return row_value(row, item.id, "drill")
                except MissingDataError:
                    return item.value("drill").value  # one size for the whole family, or None
    return None


@check(
    "manufacturing.tapped-wall", "Threads have enough metal to hold", Method.CALCULATION,
    assumes=["Pull-out = pi x pitch diameter x shear strength x length / 3 (NASA RP-1228), in 6061-T6.",
             f"A shaft end needs {THIN:g} mm of metal round its thread (estimate)."],
    limits=["Counts full threads through the wall; chamfers and burrs are ignored.",
            "Does not know the load on the screw."],
)  # fmt: skip
def check_tapped_walls(ctx: Context) -> Iterator[Finding]:
    parts, lost = _made(ctx)
    yield from lost
    holes = [(path, part, h) for path, part, _ in _cut(parts) for h in part.holes if h.hole.thread]
    taps = [(path, part, t) for path, part, _ in _cut(parts) for t in _end_taps(part)]

    def look(item: tuple[str, MadePart, DrilledHole]) -> Iterator[Finding]:
        path, part, hole = item
        wall, _ = wall_at(part, hole)
        where = f"on {hole.face} at x={to_inch(hole.x):.3f} in"
        length = min(wall, hole.hole.depth or wall)
        fix = "use a through bolt and nut, a rivet nut, or a nut strip inside the tube"
        yield from _threads_in(path, part, thread(hole.hole.thread or ""), where, length, fix)

    def look_at_end(item: tuple[str, MadePart, tuple[str, TappedEnd, float]]) -> Iterator[Finding]:
        path, part, (end, tap, width) = item
        t = thread(tap.thread)
        yield from _threads_in(path, part, t, f"in its {end}", tap.depth, "drill and tap deeper")
        left = (width - max(t.major, tap.diameter)) / 2
        if left < THIN:
            yield error(
                f"{part.description}: a {t.name} thread in its {end} leaves {format_length(max(left, 0.0))} "
                f"round it, where the shaft is {format_length(width)} thick", path,
                measured=left, limit=THIN, unit="mm", fix="use a smaller screw, or turn less off that end",
            )  # fmt: skip

    yield from _each(ctx.examine(holes), lambda i: i[0], look)
    yield from _each(ctx.examine(taps), lambda i: i[0], look_at_end)


def _threads_in(
    path: str, part: MadePart, t: Thread, where: str, length: float, fix: str
) -> Iterator[Finding]:
    count, pull = length / t.pitch, ""
    if t.pullout_6061 and part.material == "6061-T6":
        newtons = t.pullout_6061 * length
        pull = f" It pulls out at about {newtons:.0f} N ({newtons / lbf(1):.0f} lb)."
    if count < TARGET_THREADS:
        bad = count < FEWEST_THREADS
        yield (error if bad else warning)(
            f"{part.description}: {t.name} {where} has only {count:.1f} threads in "
            f"{format_length(length)} of metal.{pull}", path,
            measured=count, limit=float(FEWEST_THREADS if bad else TARGET_THREADS), unit="threads", fix=fix,
        )  # fmt: skip


@check(
    "manufacturing.hole-accuracy", "The shop can place holes as accurately as they need", Method.CALCULATION,
    assumes=["A clearance hole may be off by the hole size minus the screw size.",
             "The mating hole is exactly in place. If it is drilled by hand too, this is optimistic.",
             "The screw goes into a nut. Into a thread it forgives only half: the job cards count that."],
    limits=["Only holes that name their screw say what they need; the others are counted, not judged.",
            "Uses the accuracy in the team profile, which is an assumption until the team measures it."],
)  # fmt: skip
def check_hole_accuracy(ctx: Context) -> Iterator[Finding]:
    team = _team(ctx)
    hand, guide = team.accuracy[Accuracy.HAND], team.accuracy[Accuracy.GUIDE]

    parts, lost = _made(ctx)
    yield from lost
    for path, part, _ in ctx.examine(_cut(parts)):
        tight: dict[tuple[float, str], list[DrilledHole]] = {}
        silent = 0
        for h in part.holes:
            need = position_needed(h)
            if need is None:
                silent += not h.hole.thread and h.hole.diameter <= LARGE_HOLE
            elif need > 0:  # otherwise the screw does not go in at all, which manufacturing.hole-size says
                tight.setdefault((round(need, 3), h.hole.for_fastener or ""), []).append(h)
        for (need, screw), holes in sorted(tight.items()):
            some = f"{len(holes)} hole{'s' * (len(holes) > 1)} for a {fastener_words(screw)}"
            if need < guide.value:
                yield warning(
                    f"{part.description}: {some} may be out of place by {need:.2f} mm at most; "
                    f"a printed guide places them within {guide.value:g} mm", path,
                    measured=guide.value, limit=need, unit="mm",
                    fix="clamp the mating part on and drill through its holes, or use a larger hole",
                )  # fmt: skip
            elif need < hand.value:
                yield info(
                    f"{part.description}: {some} need {need:.2f} mm; use a printed drill guide, "
                    f"because hand layout gives {hand.value:g} mm", path,
                )  # fmt: skip
        if silent:
            yield info(
                f"{part.description}: {silent} hole{'s' * (silent > 1)} do not name a screw, "
                "so nothing says how accurate they must be", path,
                fix="set for_fastener on the Hole",
            )  # fmt: skip
        seats = [h for h in part.holes if h.hole.diameter > LARGE_HOLE and "bearing" in h.reason.lower()]
        if seats:
            yield warning(
                f"{part.description}: a hole saw or step drill cannot hold a press fit for "
                f"{len(seats)} bearing hole{'s' * (len(seats) > 1)}", path,
                fix="use a bought bearing block, or a printed housing bolted over a clearance hole",
            )  # fmt: skip


__all__ = [
    "Circle", "DrillSize", "Line", "Thread", "drill_for", "drill_lengths",
    "drill_reach", "face_outline", "family", "fits_printer", "hole_depth", "is_outside", "point_length",
    "position_needed", "printed_size", "thinnest_wall", "thread", "threads", "wall_at", "width_at",
]  # fmt: skip
