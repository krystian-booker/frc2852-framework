"""Checks on how parts are held together: joins, fits, holes and floating parts.

These measure the model. A join says "this bearing is on that shaft"; the check asks whether it really is,
at every named pose. A hole that nothing passes through, or a part that touches nothing, shows up here::

    from frccad.checks.suite import summary, validate

    print(summary(validate(robot, only=["structure"])))
"""

from __future__ import annotations

import math
import re
from collections import defaultdict
from collections.abc import Iterable, Iterator
from dataclasses import dataclass
from typing import Any
from weakref import WeakKeyDictionary

import numpy as np
from numpy.typing import NDArray

from frccad.checks.context import Context
from frccad.checks.findings import Finding, Method, check, error, info, unresolved, warning
from frccad.checks.geometry import (
    TOUCH,
    End,
    Model,
    counted,
    end_of,
    engagement,
    is_bearing,
    listed,
    model_of,
    parts_at,
)
from frccad.checks.interference import near_pairs
from frccad.core.assembly import Assembly, Join, Placed
from frccad.core.features import MadePart, made
from frccad.core.frames import Frame, Vec3
from frccad.core.interfaces import Bore, Face, Hole, HolePattern, Profile, Shaft, Zone
from frccad.core.part import LOD, Mirrored, Origin, Part, Representation
from frccad.parts.fasteners import Screw, ShoulderScrew, Thread, Washer, thread
from frccad.parts.rollers import TubeSpacer
from frccad.parts.spacers import Spacer, TurnedSpacer
from frccad.units import inch
from frccad.values import MissingDataError

SAME_PLACE = 0.05  # mm: joins in CAD are exact, so anything above rounding error is a mistake
SAME_ANGLE = 0.1  # degrees
LOOSE = 0.5  # mm of diametral play before a shaft is not located. Estimated: printed slip fits use 0.3 mm
PRESS_RANGE = (-0.15, 0.1)  # mm of diametral clearance that still counts as a press fit. Estimated.
UNKNOWN_SCREW_PLAY = 0.25  # mm: used only when neither hole says which screw it is for
HANGS = 0.5  # share of its rim that a washer or spacer keeps pressed when it hangs to one side. Estimated.
SAME_SIZE = 0.1  # mm between the diameters of a rivet and a screw that suit the same hole. Estimated.
HIDDEN_BEARING = 1.5  # mm: a bought part drawn without its inner bearing may be this far from its shaft
WIDER = 1.6  # times a bearing's diameter: a wider hole is not there to hold it
OPEN = "open"  # a drilled hole whose reason starts with this word is meant to stay empty


def joins_of(assembly: Assembly) -> list[tuple[str, Join, End, End]]:
    """Every join in the tree with the real part at each side: (name for reports, join, moving, fixed)."""
    out = []
    for prefix, join in assembly.all_joins():
        moving, fixed = end_of(prefix, join.moving), end_of(prefix, join.fixed)
        out.append((f"{prefix}{join.moving} to {prefix}{join.fixed}", join, moving, fixed))
    return out


# Joins that are only claims ---------------------------------------------------------------------------------


def _axis_error(shaft: Frame, bore: Frame, length: float) -> float:
    """How far a shaft's centreline strays from the bore's, at the worse end of the bore, in mm."""
    line = bore.inverse() @ shaft
    p, d = np.array(line.origin), np.array(line.z_axis)
    if abs(d[2]) < 0.1:
        return math.inf  # the shaft crosses the bore instead of following it
    return max(float(np.hypot(*(p + d * (z - p[2]) / d[2])[:2])) for z in (0.0, length))


def _claim_problem(join: Join, moving: End, fixed: End, at: Frame, to: Frame) -> dict[str, Any] | None:
    """What is wrong with one claim at one pose, or None. ``size`` orders the problems by how bad they are."""
    if join.style == "axis":
        specs = {type(e.interface.spec): (e, f) for e, f in ((moving, at), (fixed, to))}
        if set(specs) == {Shaft, Bore}:
            spec = specs[Bore][0].interface.spec
            assert isinstance(spec, Bore)
            miss = _axis_error(specs[Shaft][1], specs[Bore][1], spec.length)
            allowed = max(join.fit().clearance or 0.0, 0.0) / 2
            words = f"their centrelines are {miss:.2f} mm apart, and this fit allows {allowed:.2f} mm"
            if math.isinf(miss):
                words = "the shaft crosses the bore at a large angle"
        else:
            offset, tilt = to.axis_offset(at)
            miss, allowed = max(offset, at.axis_offset(to)[0]), 0.0
            words = f"their centrelines are {miss:.2f} mm apart and {tilt:.2f} degrees out of line"
            if tilt > SAME_ANGLE:
                miss = max(miss, 1.0)
        if miss <= allowed + SAME_PLACE:
            return None
        fix = "move one part so both bores share one line, or change the hole position the join depends on"
        if join.contact == "mesh":
            fix = "set the two shafts the exact gear distance apart, which power.gear-spacing gives"
        return {"size": miss, "words": words, "limit": allowed + SAME_PLACE, "fix": fix, "severe": True}
    seat = to @ join.link
    local = seat.inverse() @ at
    x, y, z = local.origin
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, local.z_axis[2]))))
    patterns = isinstance(moving.interface.spec, HolePattern) and isinstance(
        fixed.interface.spec, HolePattern
    )
    if tilt > 90:
        words, size, severe = "the face points the wrong way", 1000.0, True
    elif tilt > SAME_ANGLE:
        words, size, severe = f"the faces are {tilt:.2f} degrees out of parallel", 100 + tilt, True
    elif abs(z) > SAME_PLACE:
        way = "too deep, into the other part" if z > 0 else "away, leaving a gap"
        words, size, severe = f"the face is {abs(z):.2f} mm {way}", abs(z), True
    elif math.hypot(x, y) > SAME_PLACE and not patterns:  # patterns are judged hole by hole, below
        words = f"the faces meet, but {math.hypot(x, y):.2f} mm from the stated point"
        size, severe = math.hypot(x, y), False
    else:
        return None
    fix = "move the part, or correct the distance or shifted() values in the join"
    return {"size": size, "words": words, "limit": SAME_PLACE, "fix": fix, "severe": severe}


@check(
    "structure.claims",
    "Second joins are true: bearings share a line and faces meet",
    Method.EXACT,
    assumes=["the first join on a part places it, so only later joins can be false"],
    limits=[
        "compares the interfaces the parts declare, so an interface in the wrong place is missed",
        "does not check rotation about the join's own axis, except where hole patterns meet",
        "a part held by one join only has no claim to check",
    ],
)
def claims(ctx: Context) -> Iterator[Finding]:
    joins = [j for j in joins_of(ctx.assembly) if not j[1].places]
    where = {
        name: {p.path: p.frame for p in parts_at(ctx.assembly, pose)} for name, pose in ctx.poses.items()
    }
    for label, join, moving, fixed in ctx.examine(joins):
        found = []
        for pose, frames in where.items():
            at, to = frames[moving.path] @ moving.frame, frames[fixed.path] @ fixed.frame
            if problem := _claim_problem(join, moving, fixed, at, to):
                found.append((problem["size"], pose, problem, at.origin))
        if not found:
            continue
        _, pose, problem, at_point = max(found, key=lambda f: f[0])
        names = "" if len(found) == len(where) else f" at pose {', '.join(f[1] for f in found)}"
        report = error if problem["severe"] else warning
        yield report(
            f"the join {label} is not true{names}: {problem['words']}",
            moving.path,
            fixed.path,
            fix=problem["fix"],
            measured=None if math.isinf(problem["size"]) else problem["size"],
            limit=problem["limit"],
            unit="mm",
            at=at_point,
            pose=ctx.poses[pose],
        )


FLAT = 0.02  # mm: flat faces are exact in a mesh, so this only absorbs rounding


def _lines_up(end: End) -> bool:
    """Whether an interface only puts two faces in one plane, such as the end of a plug and of its tube."""
    return end.interface.name in getattr(plain(end.part), "lines_up", ())


def _off_surface(model: Model, end: End) -> float | None:
    """How far an interface is above the nearest flat face that looks the same way; None without one."""
    m = model.mesh(end.part)
    local = end.frame.inverse().points(m.vertices)[m.faces]
    normal = np.cross(local[:, 1] - local[:, 0], local[:, 2] - local[:, 0])
    area = np.linalg.norm(normal, axis=1)
    way = -1 if _lines_up(end) else 1  # that one looks into its own part
    level = local[(area > 1e-6) & (way * normal[:, 2] > 0.9999 * area)][:, 0, 2]
    return None if not len(level) else -float(level[np.argmin(np.abs(level))])


@check(
    "structure.contact",
    "Faces that are joined really touch",
    Method.MESH,
    assumes=['a join with contact="touch" and no gap means that two flat surfaces meet'],
    limits=[
        "one point of contact is enough; it does not measure how much of the faces meet",
        "joins with a gap, joins that slide, and joins marked clear are not looked at",
        "a part that only lines up with another, such as a plug with its tube end, need not touch it",
    ],
)
def contact(ctx: Context) -> Iterator[Finding]:
    model = model_of(ctx)
    placed = {p.path: p for p in model.at("home")}
    joins = [
        (label, a, b)
        for label, join, a, b in joins_of(ctx.assembly)
        if join.style == "face" and join.contact == "touch" and abs(join.link.origin[2]) < SAME_PLACE
        if join.joint is None or join.joint.kind == "revolute"
        if all(isinstance(e.interface.spec, (Face, HolePattern)) and e.path in placed for e in (a, b))
    ]
    wrong: set[tuple[str, str]] = set()
    for label, first, second in ctx.examine(joins):
        off = False
        for end in (first, second):
            key = (model.key(end.part), end.interface.name)
            above = _off_surface(model, end)
            if above is None or abs(above) > SAME_PLACE:
                off = True
                if key not in wrong:
                    where = "above" if (above or 0) > 0 else "below"
                    how = (
                        f"{abs(above):.2f} mm {where} it" if above is not None else "nowhere near a flat face"
                    )
                    yield warning(
                        f"{label}: interface {end.interface.name!r} of {end.path} should lie on the part's "
                        f"surface, but it is {how}",
                        end.path,
                        fix="correct the interface in the part's code, because everything joined to it is "
                        'misplaced. If the surface is curved, write contact="clear" on the join',
                        measured=above,
                        limit=0.0,
                        unit="mm",
                        at=(placed[end.path].frame @ end.frame).origin,
                    )
                wrong.add(key)
        a, b = placed[first.path], placed[second.path]
        side_by_side = _lines_up(first) or _lines_up(second)
        if not off and not side_by_side and not model.touching(a, b, FLAT):
            gap = model.distance(a, b)
            yield warning(
                f"{label}: the join says these faces touch, but the parts are {gap:.2f} mm apart",
                a.path,
                b.path,
                fix="check that shifted() has not moved one off the edge of the other. If the join only sets "
                'a position, write contact="clear"',
                measured=gap,
                limit=FLAT,
                unit="mm",
                at=a.frame.origin,
            )


# Shaft and bore fits ----------------------------------------------------------------------------------------


@check(
    "structure.fits",
    "Every shaft suits the bore it is joined to",
    Method.EXACT,
    assumes=[
        f"more than {LOOSE:g} mm of play means the bore does not locate the shaft (estimated)",
        "a join marked clear is meant to be loose",
        f"a washer or spacer may be loose, while {HANGS:.0%} of its rim still presses when it hangs to one "
        "side (estimated)",
    ],
    limits=[
        "uses the sizes the parts declare, not machining tolerances",
        "does not check that a shaft is held along its length",
        "how far a screw goes into its thread is judged by fastening.engagement",
    ],
)
def fits(ctx: Context) -> Iterator[Finding]:
    axial = [j for j in joins_of(ctx.assembly) if j[1].style == "axis"]
    axial = [j for j in axial if {type(e.interface.spec) for e in j[2:]} == {Shaft, Bore}]
    for label, join, moving, fixed in ctx.examine(axial):
        paths, fit = (moving.path, fixed.path), join.fit()
        same: dict[str, Any] = {"unit": "mm", "repeats": ("power.bore-fit", *paths)}
        specs = [e.interface.spec for e in (moving, fixed)]
        shaft = next(s for s in specs if isinstance(s, Shaft))
        bore = next(s for s in specs if isinstance(s, Bore))
        gap = fit.clearance
        round_bore = bore.profile is Profile.ROUND  # structure.bearing-holes judges bearings in these
        seated = round_bore and any(_is_seat(e) for e in (moving, fixed))
        pressed = join.contact == "press" and gap is not None and shaft.profile is bore.profile
        on_shaft, around = (moving, fixed) if moving.interface.spec is shaft else (fixed, moving)
        rim = _rim(around.part, on_shaft.part)
        if seated:
            pass  # only its place along the shaft is judged here
        elif pressed and gap is not None and not PRESS_RANGE[0] <= gap <= PRESS_RANGE[1]:
            kind = "is loose" if gap > 0 else "is too tight to press"
            yield error(
                f"{label}: declared a press fit, but it {kind}: {fit.reason}",
                *paths,
                fix="choose a bore or bearing of the right size",
                measured=gap,
                limit=PRESS_RANGE[gap > 0],
                **same,
            )
        elif not fit.ok and not pressed:
            yield error(
                f"{label}: {fit.reason}",
                *paths,
                fix="choose a bearing, hub or shaft with a matching profile and size",
                measured=gap,
                limit=0.0,
                **same,
            )
        elif gap is not None and rim is not None and join.contact != "clear":
            if gap / 2 > (1 - HANGS) * rim:
                yield warning(
                    f"{label}: with {gap:.2f} mm of play {around.path} can hang to one side, where "
                    f"{max(rim - gap / 2, 0.0):.2f} mm of its {rim:.2f} mm rim still presses ({fit.reason})",
                    *paths,
                    fix="use the washer for this screw, or a spacer with a closer bore or a thicker wall",
                    measured=gap,
                    limit=2 * (1 - HANGS) * rim,
                    **same,
                )
        elif gap is not None and gap > LOOSE and join.contact == "touch" and shaft.profile != Profile.SPLINE:
            yield warning(
                f"{label}: {gap:.2f} mm of play, so this bore does not locate the shaft ({fit.reason})",
                *paths,
                fix='use a closer bore, or write contact="clear" if the shaft only passes through',
                measured=gap,
                limit=LOOSE,
                **same,
            )
        engaged = moving.interface.is_axial and _engagement(ctx, moving, fixed)
        if isinstance(engaged, float) and engaged < min(bore.length, shaft.length) - SAME_PLACE:
            report = error if engaged <= SAME_PLACE else warning
            screwed = join.contact == "thread" and isinstance(on_shaft.part, (Screw, ShoulderScrew))
            if screwed and report is warning:
                continue  # a screw need not fill an insert, and fastening.engagement counts its threads
            yield report(
                f"{label}: only {engaged:.2f} mm of the {bore.length:.2f} mm bore is on the shaft",
                *paths,
                fix="lengthen the shaft, or change at= so the bore sits fully on it",
                measured=engaged,
                limit=min(bore.length, shaft.length),
                **same,
            )


def _rim(part: Part, shaft: Part) -> float | None:
    """How wide the rim of a washer or spacer is that something presses on. None for any other part.

    A washer is pressed only as far out as the head of its screw. What is beside a spacer is taken to be as
    wide as the spacer.
    """
    part = plain(part)
    if isinstance(part, Washer):
        outside, inside = part.outer_diameter, part.inner_diameter
        if isinstance(shaft, (Screw, ShoulderScrew)):
            outside = min(outside, shaft.bearing_diameter)
    elif isinstance(part, (Spacer, TurnedSpacer, TubeSpacer)):
        outside = part.outside_diameter
        inside = part.bore if isinstance(part, TurnedSpacer) else part.inside_diameter
    else:
        return None
    return (outside - inside) / 2


def _engagement(ctx: Context, first: End, second: End) -> float:
    """Length of shaft inside the bore, at home."""
    frames = _home_frames(ctx)
    at = {type(e.interface.spec): frames[e.path] @ e.frame for e in (first, second)}
    specs = {type(e.interface.spec): e.interface.spec for e in (first, second)}
    shaft, bore = specs[Shaft], specs[Bore]
    assert isinstance(shaft, Shaft)
    assert isinstance(bore, Bore)
    return engagement(at[Shaft], shaft, at[Bore], bore)


def _home_frames(ctx: Context) -> dict[str, Frame]:
    return {p.path: p.frame for p in ctx.parts}


# Holes ------------------------------------------------------------------------------------------------------


@dataclass(frozen=True, slots=True)
class WorldHole:
    """One hole as drilled, in world coordinates. ``into`` is the direction the drill travels."""

    owner: str
    label: str  # "top x=50.0 y=0.0", or "mount hole 3"
    mouth: Vec3
    into: Vec3
    length: float  # from the mouth to where the hole ends; 0 when it could not be measured
    hole: Hole
    reason: str = ""
    drilled: bool = True  # False for a hole in a bought part's pattern

    @property
    def pattern(self) -> str:
        """The pattern that a hole of a bought part belongs to."""
        return "" if self.drilled else self.label.rpartition(" hole ")[0]

    @property
    def exit(self) -> Vec3:
        x, y, z = (m + d * self.length for m, d in zip(self.mouth, self.into, strict=True))
        return x, y, z


def plain(part: Part) -> Part:
    """The part itself, or what a mirrored part is the mirror image of."""
    while isinstance(part, Mirrored):
        part = part.base
    return part


def _drilled(part: Part) -> MadePart | None:
    """The part with its list of drilled holes, on the right side when it is mirrored. None for bought parts.

    Raises ``MissingDataError`` when the holes of a mirrored part cannot be told.
    """
    found = made(part)
    if found is None and isinstance(plain(part), MadePart):
        raise MissingDataError("the holes (it is mirrored twice; use the part itself)", part.description)
    return found


def _hidden_holes(ctx: Context) -> Iterator[Finding]:
    """Parts whose holes cannot be read, and were therefore not looked at."""
    for p in model_of(ctx).at("home"):
        try:
            _drilled(p.part)
        except MissingDataError as problem:
            yield unresolved(
                f"the holes of {p.path} were not checked: {problem}",
                p.path,
                fix="give its class an other_hand() method, or write the other hand as a part of its own",
            )


def _depth(model: Model, placed: Placed, face: Frame, hole: Hole, through_all: bool) -> float:
    """How deep a hole goes, measured by a ray through the solid just beside it."""
    if hole.depth is not None:
        return hole.depth
    solid = model.solid(placed.part)
    if solid is None:
        return 0.0
    reach = float(np.ptp(model.outline(placed.part), axis=0).sum()) + 10
    depths = []
    for k in range(8):
        a = math.radians(45 * k + 20)
        r = hole.diameter / 2 + 0.4
        start = face.point((r * math.cos(a), r * math.sin(a), 0.5))
        end = face.point((r * math.cos(a), r * math.sin(a), -reach))
        hits = solid.ray_cast(start, end)
        if len(hits) >= 2 and hits[0].distance * (reach + 0.5) < 1.0:
            chosen = hits[-1] if through_all else hits[1]
            depths.append(chosen.distance * (reach + 0.5) - 0.5)
    return float(np.median(depths)) if depths else 0.0


def _holes_of(model: Model, placed: Placed, patterns: set[str]) -> list[WorldHole]:
    """Drilled holes of a made part, and the holes of the named patterns."""
    out: list[WorldHole] = []

    def add(face: Frame, hole: Hole, label: str, through_all: bool, reason: str, drilled: bool) -> None:
        world = placed.frame @ face
        length = _depth(model, placed, face, hole, through_all)
        x, y, z = world.z_axis
        out.append(WorldHole(placed.path, label, world.origin, (-x, -y, -z), length, hole, reason, drilled))

    try:
        part = _drilled(placed.part)
    except MissingDataError:
        part = None  # _hidden_holes reports it
    if part is not None:
        faces = part.faces()
        for h in part.holes:
            label = f"{h.face} x={h.x:.1f} y={h.y:.1f}"
            add(faces[h.face].shifted(h.x, h.y), h.hole, label, h.through == "all", h.reason, True)
    for name, interface in placed.part.interfaces().items():
        spec = interface.spec
        if isinstance(spec, HolePattern) and name in patterns:
            for n, (x, y) in enumerate(spec.points, 1):
                at = interface.frame.shifted(x, y)
                new = (placed.frame @ at).origin
                if all(math.dist(new, old.mouth) > 0.1 for old in out):  # the same hole, also drilled above
                    add(at, spec.hole, f"{name} hole {n}", False, "", False)
    return out


def _joined_patterns(assembly: Assembly) -> dict[str, set[str]]:
    """Hole patterns that some join uses, by part. The unused holes of a bought part are not a fault."""
    out: dict[str, set[str]] = defaultdict(set)
    for _, join, *ends in joins_of(assembly):
        if join.style == "face" and join.contact != "clear":
            for e in ends:
                if isinstance(e.interface.spec, HolePattern):
                    out[e.path].add(e.interface.name)
    return out


_found: WeakKeyDictionary[Context, list[tuple[Placed, list[WorldHole]]]] = WeakKeyDictionary()


def _all_holes(ctx: Context) -> list[tuple[Placed, list[WorldHole]]]:
    """Every hole of every part, at home. Worked out once and shared by the checks of one run."""
    if ctx not in _found:
        model, used = model_of(ctx), _joined_patterns(ctx.assembly)
        parts = [p for p in model.at("home") if p.part.origin is not Origin.REFERENCE]
        rows = [(p, _holes_of(model, p, used.get(p.path, set()))) for p in parts]
        _found[ctx] = [(p, holes) for p, holes in rows if holes]
    return _found[ctx]


def _screw(hole: Hole) -> Thread | None:
    """The screw a hole is for. None when it names none, or something else, such as a rivet."""
    try:
        return thread(hole.thread or hole.for_fastener or "")
    except MissingDataError:
        return None


def _centres(hole: Hole) -> bool:
    """Whether the hole puts the screw in its own middle: a thread, or a threaded insert."""
    return bool(hole.thread) or "insert" in (hole.for_fastener or "")


def _play(a: Hole, b: Hole) -> tuple[float, str]:
    """How far apart two hole centres may be with the screw still going through, and why."""
    screw = _screw(a) or _screw(b)
    if screw is None:
        named = [n for h in (a, b) if (n := h.thread or h.for_fastener)]
        if named:
            return UNKNOWN_SCREW_PLAY, f"{named[0]} is not a screw in the thread table"
        return UNKNOWN_SCREW_PLAY, "neither hole says which screw it is for"
    play = sum(0.0 if _centres(h) else max(h.diameter - screw.major, 0.0) / 2 for h in (a, b))
    return play, f"a {screw.name} screw has {play:.2f} mm of play here"


def _fastener(hole: Hole) -> tuple[str, float] | None:
    """The name and diameter of the screw or rivet a hole is for, or None when it names neither."""
    if screw := _screw(hole):
        return screw.name, screw.major
    if size := re.fullmatch(r"([\d.]+) in rivet", hole.for_fastener or ""):
        return size[0], inch(float(size[1]))
    return None


def _mismatch(a: Hole, b: Hole) -> tuple[str, str] | None:
    """Why one fastener cannot join two holes that line up, and what to do. None when it can."""
    one, two = _fastener(a), _fastener(b)
    if one and two and one[0] != two[0]:
        rivet = one[0].endswith("rivet") != two[0].endswith("rivet")
        if not (rivet and abs(one[1] - two[1]) < SAME_SIZE):  # a 3/16 in rivet goes in a hole for a 10-32
            names = " and ".join(sorted((one[0], two[0])))
            return f"they are for different fasteners, {names}", "use one size for both"
    if _centres(a) and _centres(b):
        return (
            "both are threaded, so the screw holds the parts apart instead of pulling them together",
            "drill a clearance hole in the part under the screw's head, and tap only the other one",
        )
    return None


def _match(a: NDArray[np.float64], b: NDArray[np.float64]) -> float:
    """The worst distance between paired points, each point of ``a`` taking its best free point of ``b``."""
    from scipy.optimize import linear_sum_assignment

    gaps = np.linalg.norm(a[:, None, :] - b[None, :, :], axis=2)
    rows, columns = linear_sum_assignment(gaps**2)
    return float(gaps[rows, columns].max())


@check(
    "structure.hole-alignment",
    "Holes that meet line up closely enough for the screw",
    Method.EXACT,
    assumes=[
        f"holes with no named screw may be {UNKNOWN_SCREW_PLAY:g} mm apart",
        "a pattern with fewer holes may bolt to part of a larger pattern",
    ],
    limits=[
        "uses nominal positions; the shop's drilling error comes on top of any miss found here",
        "slots are treated as round holes",
    ],
)
def hole_alignment(ctx: Context) -> Iterator[Finding]:
    yield from _hidden_holes(ctx)
    yield from _undersized(ctx)
    reported: dict[frozenset[str], list[Vec3]] = defaultdict(list)
    frames = _home_frames(ctx)
    for label, join, moving, fixed in joins_of(ctx.assembly):
        a, b = moving.interface.spec, fixed.interface.spec
        if not (isinstance(a, HolePattern) and isinstance(b, HolePattern)) or join.contact == "clear":
            continue
        for _ in ctx.examine([join]):
            pass
        at, to = frames[moving.path] @ moving.frame, frames[fixed.path] @ fixed.frame
        reported[frozenset((moving.path, fixed.path))] += [
            f.point((x, y, 0)) for f, spec in ((at, a), (to, b)) for x, y in spec.points
        ]
        yield from _pattern_problems(label, (moving, a, at), (fixed, b, to))
    yield from _neighbour_problems(ctx, reported)


def _pattern_problems(
    label: str, first: tuple[End, HolePattern, Frame], second: tuple[End, HolePattern, Frame]
) -> Iterator[Finding]:
    small, large = (first, second) if len(first[1].points) <= len(second[1].points) else (second, first)
    (end, a, at), (other, b, to) = small, large
    paths = (end.path, other.path)
    if wrong := _mismatch(a.hole, b.hole):
        yield error(f"{label}: the holes meet, but {wrong[0]}", *paths, fix=wrong[1])
        return
    local = to.inverse() @ at
    mine = np.array([local.point((x, y, 0))[:2] for x, y in a.points])
    theirs = np.array(b.points, dtype=float)
    miss, (play, why) = _match(mine, theirs), _play(a.hole, b.hole)
    if miss <= SAME_PLACE:
        return
    message = f"{label}: the hole patterns miss each other by {miss:.2f} mm; {why}"
    common = {"measured": miss, "limit": play, "unit": "mm", "at": at.origin}
    if miss <= play:
        yield warning(
            f"{message}, so the drilling error allowed is only {play - miss:.2f} mm",
            *paths,
            fix="use the same hole positions on both parts",
            **common,
        )
        return
    fix = "move the join onto the pattern, or use a plate with the matching pattern"
    centre = np.array(local.point((0, 0, 0))[:2])
    for turn in (90, 180, 270, 45, 135, 225, 315, 60, 120, 240, 300, 30, 330):
        c, s = math.cos(math.radians(turn)), math.sin(math.radians(turn))
        turned = (mine - centre) @ np.array([[c, s], [-s, c]]) + centre
        if _match(turned, theirs) <= max(play, SAME_PLACE):
            fix = f"add turn={turn} or turn={turn - 360} to the join; the patterns then line up"
            break
    else:
        mirrored = (mine - centre) * (1, -1) + centre
        if _match(mirrored, theirs) <= max(play, SAME_PLACE):
            fix = "one pattern is the mirror image of the other; use the part for the other side"
    yield error(message, *paths, fix=fix, **common)


def _undersized(ctx: Context) -> Iterator[Finding]:
    """Clearance holes that the screw they are drilled for does not go through."""
    small: dict[tuple[str, str], list[WorldHole]] = defaultdict(list)
    for _, found in _all_holes(ctx):
        for h in found:
            screw = _screw(h.hole)
            if screw and not _centres(h.hole) and h.hole.diameter < screw.major - SAME_PLACE:
                small[h.owner, screw.name].append(h)
    for (owner, name), found in small.items():
        first, size = found[0], thread(name).major
        yield error(
            f"a {name} screw is {size:.2f} mm wide, but the holes for it in {owner} are only "
            f"{first.hole.diameter:.2f} mm: {listed([h.label for h in found])}",
            owner,
            fix=f'drill thread("{name}").hole("close"), or use hole("tapped") if the screw threads into it',
            measured=first.hole.diameter,
            limit=size,
            unit="mm",
            at=first.mouth,
        )


def _neighbour_problems(ctx: Context, done: dict[frozenset[str], list[Vec3]]) -> Iterator[Finding]:
    """Holes in two touching parts that overlap but do not suit each other, whether or not a join says so.

    ``done`` has the points of hole patterns that are joined, and so already compared, for each two parts.
    """
    from scipy.spatial import KDTree

    holes = [h for _, found in _all_holes(ctx) for h in found if h.length > 0]
    for _ in ctx.examine(holes):
        pass
    if len(holes) < 2:
        return
    ends = np.array([p for h in holes for p in (h.mouth, h.exit)])
    reach = max(h.hole.diameter for h in holes)
    problems: dict[frozenset[str], list[tuple[float, float, str, WorldHole, WorldHole]]] = defaultdict(list)
    clashing: dict[tuple[frozenset[str], str], list[tuple[str, WorldHole, WorldHole]]] = defaultdict(list)
    seen: set[tuple[int, int]] = set()
    for i, j in KDTree(ends).query_pairs(reach):
        a, b = holes[i // 2], holes[j // 2]
        both = frozenset((a.owner, b.owner))
        if a.owner == b.owner or (i // 2, j // 2) in seen:
            continue
        if any(math.dist(point, ends[k]) < 0.1 for point in done.get(both, ()) for k in (i, j)):
            continue
        d, axis = np.array(ends[j]) - ends[i], np.array(a.into)
        along = float(d @ axis)
        miss = float(np.linalg.norm(d - along * axis))
        small, large = sorted((a.hole.diameter, b.hole.diameter))
        named = _fastener(a.hole) and _fastener(b.hole)
        meet = miss < (small + large) / 2 if large < 1.4 * small else named and miss < large / 2
        parallel = abs(float(axis @ np.array(b.into))) > 0.9999
        if not (parallel and meet and abs(along) <= 0.3):
            continue
        seen.add((i // 2, j // 2))
        if wrong := _mismatch(a.hole, b.hole):
            clashing[both, wrong[0]].append((wrong[1], a, b))
            continue
        play, why = _play(a.hole, b.hole)
        if miss > SAME_PLACE and (miss > play or play - miss < play / 2):
            problems[both].append((miss, play, why, a, b))
    for (_, wrong), pairs in clashing.items():
        fix, a, b = pairs[0]
        more = f" ({len(pairs)} hole pairs in these two parts)" if len(pairs) > 1 else ""
        yield error(
            f"a hole in {a.owner} ({a.label}) and one in {b.owner} ({b.label}) meet, but {wrong}{more}",
            a.owner,
            b.owner,
            fix=fix,
            at=a.mouth,
        )
    for found in problems.values():
        miss, play, why, a, b = max(found, key=lambda f: f[0] - f[1])
        report = error if miss > play else warning
        more = f" ({len(found)} hole pairs in these two parts miss)" if len(found) > 1 else ""
        yield report(
            f"a hole in {a.owner} ({a.label}) and one in {b.owner} ({b.label}) meet but are "
            f"{miss:.2f} mm out of line; {why}{more}",
            a.owner,
            b.owner,
            fix="drill both holes from the same reference, or shift one part",
            measured=miss,
            limit=play,
            unit="mm",
            at=a.mouth,
        )


# Bearings in their holes ------------------------------------------------------------------------------------


@dataclass(frozen=True, slots=True)
class _Round:
    """A round hole that something sits in, and how far its centre is from that thing's centre."""

    owner: str
    diameter: float
    off: float


def _is_seat(end: End) -> bool:
    """The outside of a bearing, which goes in a hole."""
    return end.interface.name == "seat" and is_bearing(end.part)


@check(
    "structure.bearing-holes",
    "Every bearing suits the hole it sits in",
    Method.EXACT,
    assumes=[
        "a bearing is a part with a seat and a bore interface",
        f"a hole from {-PRESS_RANGE[0]:g} mm too small to {PRESS_RANGE[1]:g} mm too large holds the bearing "
        "(estimated)",
        f"with more than {LOOSE:g} mm of play the hole does not locate the bearing (estimated)",
    ],
    limits=[
        "uses nominal sizes; how tight a real hole comes out must be tried on scrap",
        "sees holes made with drill(), hole patterns and Bore interfaces, but not holes cut in build()",
    ],
)
def bearing_holes(ctx: Context) -> Iterator[Finding]:
    joins = joins_of(ctx.assembly)
    seats, bores = _seats_and_bores(ctx, joins)
    if not seats:
        return
    sides = [(j, a, b) for _, j, moving, fixed in joins for a, b in ((moving, fixed), (fixed, moving))]
    pressed = {a.path for j, a, _ in sides if j.contact == "press" and a.interface.name != "bore"}
    housed = {a.path for j, a, b in sides if j.contact not in ("mesh", "clear") and _in_housing(a, b)}
    drilled = [h for _, found in _all_holes(ctx) for h in found]
    free = []
    for seat in ctx.examine(seats):
        around = _holes_around(seat, drilled, bores)
        if around:
            hole = min(around, key=lambda h: h.diameter)
            yield from _seat_problems(seat, hole, seat.path in pressed)
        elif seat.path in housed or not seat.inside:
            yield unresolved(
                f"no hole for {seat.path} ({seat.size:.3f} mm across) was found, so its fit was not checked",
                seat.path,
                fix="drill the part that holds it with drill() and the bearing's housing_hole(), or give "
                "that part a Bore interface where its hole is",
                at=seat.frame.origin,
            )
        else:
            free.append(seat.path)
    if free:
        yield info(f"taken as free rollers, because no hole is around them: {listed(free, 8)}")


@dataclass(frozen=True, slots=True)
class _Seat:
    """The round outside of a bearing, or of another part that is pressed into a hole."""

    path: str
    frame: Frame
    size: float
    length: float
    inside: float  # the size of a bearing's own bore; 0 for other parts


def _seats_and_bores(
    ctx: Context, joins: list[tuple[str, Join, End, End]]
) -> tuple[list[_Seat], list[tuple[str, Frame, Bore]]]:
    """Everything round that goes in a hole, and every round bore of a part that is not a bearing."""
    # a join of two faces says nothing about the sizes of a press fit, so those are looked at here
    faces = {m.path for _, j, m, _ in joins if j.style == "face" and j.contact == "press"}
    seats, bores = [], []
    for p in ctx.parts:
        if p.part.origin is Origin.REFERENCE:
            continue
        try:
            interfaces = p.part.interfaces()
        except MissingDataError:
            continue  # the power checks report a part whose bore is not known
        bore = interfaces.get("bore")
        inside = bore.spec.size if is_bearing(p.part) and bore and isinstance(bore.spec, Bore) else 0.0
        for i in interfaces.values():
            spec, at = i.spec, p.frame @ i.frame
            goes_in = i.name == "seat" if inside else p.path in faces
            if isinstance(spec, Bore) and spec.profile is Profile.ROUND and not inside:
                bores.append((p.path, at, spec))
            elif isinstance(spec, Shaft) and spec.profile is Profile.ROUND and goes_in:
                seats.append(_Seat(p.path, at, spec.size, spec.length, inside))
    return seats, bores


def _in_housing(end: End, other: End) -> bool:
    """Whether a join puts a bearing in a housing, and not beside something on the same shaft."""
    if end.interface.name in ("mount", "seat"):
        return True
    return end.interface.name != "bore" and not any(
        isinstance(i.spec, (Bore, Shaft)) for i in other.part.interfaces().values()
    )


def _holes_around(
    seat: _Seat, drilled: list[WorldHole], bores: list[tuple[str, Frame, Bore]]
) -> list[_Round]:
    """The round holes a seat is in: the widest of each part, because a stepped hole holds by its wide end."""
    found: dict[str, _Round] = {}
    shaft = Shaft(Profile.ROUND, seat.size, seat.length)
    holes = [
        (h.owner, Frame.looking(h.mouth, h.into), h.hole.diameter, h.length or seat.length) for h in drilled
    ]
    holes += [(path, frame, bore.size, bore.length) for path, frame, bore in bores]
    for path, frame, diameter, length in holes:
        off, tilt = seat.frame.axis_offset(frame)
        if path == seat.path or tilt > 1 or off > diameter / 2:
            continue
        # a smaller hole is in the shaft, and a much wider one is not there to hold this
        if not seat.inside < diameter < WIDER * seat.size or diameter <= getattr(
            found.get(path), "diameter", 0
        ):
            continue
        if engagement(seat.frame, shaft, frame, Bore(Profile.ROUND, diameter, length)) > SAME_PLACE:
            found[path] = _Round(path, diameter, off)
    return list(found.values())


def _seat_problems(seat: _Seat, hole: _Round, pressed: bool) -> Iterator[Finding]:
    gap, paths, at = hole.diameter - seat.size, (seat.path, hole.owner), seat.frame.origin
    sizes = f"{seat.path} is {seat.size:.3f} mm across and its hole in {hole.owner} is {hole.diameter:.3f} mm"
    tight, close = PRESS_RANGE
    fix = f"make the hole {seat.size:.3f} mm, or choose a bearing for this hole"
    if gap < tight - 1e-6:
        text = f"{sizes}, so it is {-gap:.2f} mm too tight to press in"
        yield error(text, *paths, fix=fix, measured=gap, limit=tight, unit="mm", at=at)
    elif gap > LOOSE or (pressed and gap > close + 1e-6):
        text = f"{sizes}, so it has {gap:.2f} mm of play"
        if pressed:
            text += ", but the join says it is pressed in"
        yield error(text, *paths, fix=fix, measured=gap, limit=close if pressed else LOOSE, unit="mm", at=at)
    elif gap > close + 1e-6:
        text = f"{sizes}. It slides in with {gap:.2f} mm of play, so the hole does not hold it"
        fix = f"{fix}, or hold its flange with a plate or screws"
        yield warning(text, *paths, fix=fix, measured=gap, limit=close, unit="mm", at=at)
    allowed = max(gap, 0.0) / 2 + SAME_PLACE
    if hole.off > allowed:
        yield error(
            f"the centre of {seat.path} is {hole.off:.2f} mm from the centre of its hole in {hole.owner}",
            *paths,
            fix="move the bearing onto the hole, or drill the hole where the bearing is",
            measured=hole.off,
            limit=allowed,
            unit="mm",
            at=at,
        )


def _filled(model: Model, holes: list[WorldHole], other: Placed) -> NDArray[np.bool_]:
    """Which holes contain some of another part's material."""
    solid = model.solid(other.part)
    out = np.zeros(len(holes), dtype=bool)
    if solid is None:
        return out
    back = other.frame.inverse()
    low, high = np.array(solid.bounding_box()[:3]), np.array(solid.bounding_box()[3:])
    for n, h in enumerate(holes):
        inset = min(0.2, h.length / 4)
        seat = Frame.looking(h.mouth, h.into)
        start, end = back.point(seat.point((0, 0, inset))), back.point(seat.point((0, 0, h.length - inset)))
        r = h.hole.diameter / 2
        if (np.minimum(start, end) - r > high).any() or (np.maximum(start, end) + r < low).any():
            continue
        across = [(0.0, 0.0)] + [
            (0.85 * r * math.cos(math.radians(a)), 0.85 * r * math.sin(math.radians(a)))
            for a in (45, 135, 225, 315)
        ]
        lines = [
            (back.point(seat.point((x, y, inset))), back.point(seat.point((x, y, h.length - inset))))
            for x, y in across
        ]
        out[n] = any(solid.ray_cast(p, q) for p, q in lines) or bool(
            np.any(solid.winding_number(np.array([p for p, _ in lines])))
        )
    return out


@check(
    "structure.empty-holes",
    "Every hole has something in it",
    Method.MESH,
    assumes=[
        f"a hole whose reason starts with {OPEN!r} is meant to stay empty",
        "a bought part's holes matter only when a join uses that hole pattern",
        "a part with one mounting hole and room kept behind the panel, such as a light, fills that hole",
    ],
    limits=[
        "any material in the hole counts, so a screw that is too short or the wrong size is not noticed",
        "screws that nobody has modelled are reported as empty holes",
        "the holes of a part that comes fitted to a bought assembly are not looked at",
    ],
)
def empty_holes(ctx: Context) -> Iterator[Finding]:
    model = model_of(ctx)
    near = _neighbours(model, model.at("home"))
    left_open: dict[str, int] = defaultdict(int)
    unmeasured: list[str] = []
    empty: list[WorldHole] = []
    in_use: set[tuple[str, str]] = set()  # patterns of bought parts that hold at least one screw
    necks = _necks(ctx)
    for placed, found in _all_holes(ctx):
        holes = []
        if getattr(plain(placed.part), "included_in", ""):
            continue  # it comes ready fitted to a bought assembly, screws and all
        for h in ctx.examine(found):
            if h.reason.lower().startswith(OPEN):
                left_open[h.reason] += 1
            elif h.length <= 0:
                unmeasured.append(f"{placed.path} {h.label}")
            else:
                holes.append(h)
        full = np.zeros(len(holes), dtype=bool)
        for other in near[placed.path]:
            if not full.all() and other.part.origin is not Origin.REFERENCE:
                full |= _filled(model, holes, other)
        full |= np.array([(h.owner, h.label) in necks for h in holes], dtype=bool)
        empty += [h for h, is_full in zip(holes, full, strict=True) if not is_full]
        in_use |= {(h.owner, h.pattern) for h, is_full in zip(holes, full, strict=True) if is_full}
    yield from _hidden_holes(ctx)
    yield from _empty_findings(empty, in_use)
    if unmeasured:
        yield unresolved(
            f"{len(unmeasured)} holes could not be measured, so nothing is known about what is in them: "
            f"{listed(unmeasured)}",
            fix="give the hole a depth, or check that it really is in the part's solid",
        )
    if left_open:
        total = sum(left_open.values())
        yield info(f"{total} holes are declared open: {listed([f'{k} ({n})' for k, n in left_open.items()])}")


def _necks(ctx: Context) -> set[tuple[str, str]]:
    """Holes that a panel-mounted part fills with its own neck, which is not in its model: owner and label.

    Such a part has one mounting hole, and claims room behind the panel at the same place. A hole of another
    size does not count, because the part would fall through it or not go in.
    """
    holes, out = [h for _, found in _all_holes(ctx) for h in found], set()
    for placed, own in _all_holes(ctx):
        ends = placed.part.interfaces()
        for name, interface in ends.items():
            one_hole = isinstance(interface.spec, HolePattern) and len(interface.spec.points) == 1
            mine = [h for h in own if not h.drilled and h.pattern == name]
            behind = [
                i.spec.size[2]
                for i in ends.values()
                if isinstance(i.spec, Zone) and i.frame.is_close(interface.frame)
            ]
            if not (one_hole and mine and behind):
                continue
            back = (placed.frame @ interface.frame).inverse()
            for h in holes:
                near, far = back.point(h.mouth), back.point(h.exit)
                on_line = all(math.hypot(x, y) <= SAME_PLACE for x, y, _ in (near, far))
                in_reach = -SAME_PLACE <= min(near[2], far[2]) and max(near[2], far[2]) <= behind[0]
                fits = abs(h.hole.diameter - mine[0].hole.diameter) <= LOOSE
                if h.owner != placed.path and on_line and in_reach and fits:
                    out |= {(h.owner, h.label), (placed.path, mine[0].label)}
    return out


def _empty_findings(empty: list[WorldHole], in_use: set[tuple[str, str]]) -> Iterator[Finding]:
    """One finding for each purpose. Holes in one line count once, because they miss the same screw."""
    from scipy.spatial import KDTree

    if not empty:
        return
    ends = np.array([p for h in empty for p in (h.mouth, h.exit)])
    lined_up = clusters(len(empty), ((i // 2, j // 2) for i, j in KDTree(ends).query_pairs(1.0)))
    stacks = [[empty[i] for i in stack] for stack in lined_up]
    in_use |= {(h.owner, h.pattern) for stack in stacks if len({h.owner for h in stack}) > 1 for h in stack}
    spare: dict[str, int] = defaultdict(int)
    kinds: dict[tuple[str, ...], list[list[WorldHole]]] = defaultdict(list)
    for stack in stacks:
        owners = {h.owner for h in stack}
        if (
            len(owners) == 1
            and not any(h.drilled for h in stack)
            and (stack[0].owner, stack[0].pattern) in in_use
        ):
            spare[stack[0].owner] += 1
        else:
            reasons = sorted({h.reason for h in stack if h.reason})
            kinds[tuple(reasons) or tuple(sorted(owners))].append(stack)
    for same in kinds.values():
        n, why = len(same), sorted({h.reason for stack in same for h in stack if h.reason})
        owners = sorted({h.owner for stack in same for h in stack})
        meant = f" (drilled for: {listed(why)})" if why else ""
        fix = "add the screw, rivet or bearing that belongs there"
        if any(h.drilled for stack in same for h in stack):
            fix += f', delete the hole, or give it a reason such as "{OPEN}: zip tie"'
        yield warning(
            f"{counted(n, 'hole')} through {' and '.join(owners) if len(owners) < 3 else listed(owners)} "
            f"{'have' if n > 1 else 'has'} nothing in {'them' if n > 1 else 'it'}{meant}: "
            f"{listed([f'{stack[0].owner} {stack[0].label}' for stack in same])}",
            *owners,
            fix=fix,
            measured=n,
            limit=0,
            at=same[0][0].mouth,
            data={"holes": [[h.owner, h.label] for stack in same for h in stack]},
        )
    if spare:
        yield info(
            f"{counted(sum(spare.values()), 'hole')} in bought parts are not used: "
            f"{listed([f'{path} ({n})' for path, n in spare.items()], 8)}. Other holes in them are in use"
        )


# Floating parts ---------------------------------------------------------------------------------------------


def _neighbours(model: Model, parts: list[Placed]) -> dict[str, list[Placed]]:
    """For each part, the parts whose boxes meet its own."""
    near: dict[str, list[Placed]] = defaultdict(list)
    for i, j in near_pairs(model.boxes(parts)):
        near[parts[i].path].append(parts[j])
        near[parts[j].path].append(parts[i])
    return near


def clusters(count: int, links: Iterable[tuple[int, int]]) -> list[list[int]]:
    """Items 0 to ``count`` sorted into connected sets, largest first."""
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components

    pairs = np.array(list(links), dtype=np.int64).reshape(-1, 2)
    graph = coo_matrix((np.ones(len(pairs)), (pairs[:, 0], pairs[:, 1])), shape=(count, count))
    _, label = connected_components(graph, directed=False)
    groups: dict[int, list[int]] = defaultdict(list)
    for i, k in enumerate(label.tolist()):
        groups[k].append(i)
    return sorted(groups.values(), key=lambda g: (-len(g), g[0]))


def _groups(model: Model, parts: list[Placed], slack: dict[frozenset[str], float]) -> list[list[int]]:
    """Parts sorted into sets that touch each other, largest first.

    ``slack`` is the gap allowed between two parts because of how they are joined.
    """
    widest = max(slack.values(), default=0.0)
    links = [
        (i, j)
        for i, j in near_pairs(model.boxes(parts), margin=TOUCH + widest)
        if model.touching(
            parts[i], parts[j], TOUCH + slack.get(frozenset((parts[i].path, parts[j].path)), 0.0)
        )
    ]
    return clusters(len(parts), links)


def _nearest(model: Model, parts: list[Placed], group: list[int]) -> tuple[float, str, str]:
    """The smallest gap from a loose group to anything else: (gap, part in the group, other part)."""
    boxes, inside = model.boxes(parts), set(group)
    others = np.array([i for i in range(len(parts)) if i not in inside])
    best = (math.inf, "", "")
    for i in group[:20]:
        apart = np.maximum(boxes[others, :3] - boxes[i, 3:], boxes[i, :3] - boxes[others, 3:]).clip(0)
        gaps = np.linalg.norm(apart, axis=1)
        for k in np.argsort(gaps)[:6]:
            if gaps[k] < best[0]:
                real = model.distance(parts[i], parts[others[k]])
                best = min(best, (real, parts[i].path, parts[others[k]].path))
    return best


@check(
    "structure.connected",
    "Every part touches something, and everything is one assembly",
    Method.MESH,
    assumes=[
        f"surfaces within {TOUCH:g} mm touch",
        "a shaft joined to a bore that fits is held by it, across the clearance of the fit",
        f"a simplified shape may leave out its bearing, so up to {HIDDEN_BEARING:g} mm to its shaft is ok",
    ],
    limits=[
        "touching is not the same as being fastened: a part resting on another counts as held",
        "looks only at home and the named poses",
    ],
)
def connected(ctx: Context) -> Iterator[Finding]:
    model = model_of(ctx)
    real = [p for p in model.at("home") if p.part.origin is not Origin.REFERENCE]
    if len(real) < 2:
        return
    for _ in ctx.examine(real):
        pass
    slack: dict[frozenset[str], float] = {}
    for _, join, moving, fixed in joins_of(ctx.assembly):
        if join.style == "axis" and join.contact != "clear" and (fit := join.fit()).ok:
            simple = any(
                e.part.representation(LOD.MECHANICAL) is not Representation.EXACT
                and e.part.origin is Origin.BOUGHT
                for e in (moving, fixed)
            )
            play = min(max(fit.clearance or 0.0, 0.0) / 2, LOOSE)
            slack[frozenset((moving.path, fixed.path))] = HIDDEN_BEARING if simple else play
    loose: dict[tuple[str, ...], list[str]] = defaultdict(list)
    where: dict[tuple[str, ...], tuple[str, tuple[float, str, str]]] = {}
    for pose in model.poses:
        parts = [p for p in model.at(pose) if p.part.origin is not Origin.REFERENCE]
        for group in _groups(model, parts, slack)[1:]:
            names = tuple(parts[i].path for i in group)
            loose[names].append(pose)
            if names not in where:
                where[names] = (pose, _nearest(model, parts, group))
    for names, poses in loose.items():
        pose, (gap, mine, other) = where[names]
        when = "" if len(poses) == len(model.poses) else f" at pose {', '.join(poses)}"
        what = (
            f"{names[0]} touches nothing{when}"
            if len(names) == 1
            else f"{len(names)} parts touch each other but nothing else{when}: {listed(list(names))}"
        )
        yield error(
            f"{what}. The nearest part is {other}, {gap:.2f} mm from {mine}",
            *names,
            fix="add the bracket, spacer or screw that holds it, or move it into contact",
            measured=gap,
            limit=TOUCH,
            unit="mm",
            at=next(p.frame.origin for p in model.at(pose) if p.path == mine),
            pose=model.poses[pose],
        )
