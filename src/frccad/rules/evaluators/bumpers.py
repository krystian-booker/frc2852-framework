"""Bumper coverage, construction, depth, height and corners."""

from __future__ import annotations

from collections.abc import Iterable, Iterator
from typing import Any

from frccad.checks.findings import Finding, Method, Severity, error, info, unresolved, warning
from frccad.rules.bumpers import JOINT_GAP, BumperMap, Cut, Gap, Section, Stretch
from frccad.rules.limits import Limit, at_least, at_most
from frccad.rules.registry import evaluator
from frccad.rules.robot import RobotView, paths
from frccad.units import to_inch

SAMPLED = (
    "Sections are cut about every 25 mm along each side. A smaller notch between two cuts can be missed."
)
MODELLED = "It measures the foam as drawn. Real foam is cut, bent and compressed when the cover goes on."


HOLES = "A hole in the backing that only one cut meets, such as a bolt hole, is not reported."


def _place(m: BumperMap, side: int, t: float) -> dict:
    x, y = m.sides[side].point(t)
    return {"at": (x, y, sum(m.robot.zone) / 2)}


def _inches(stretch: Stretch) -> str:
    low, high = stretch
    return f"{to_inch(low):.2f} to {to_inch(high):.2f} in above the floor"


def _tallest(stretches: Iterable[tuple[Cut, Stretch]]) -> tuple[Cut, Stretch] | None:
    return max(stretches, key=lambda found: found[1][1] - found[1][0], default=None)


@evaluator("bumper_coverage", Method.MESH, limits=[MODELLED])
def bumper_coverage(
    robot: RobotView, *, small_gap: Limit, large_gaps: Limit, corner: Limit | None = None
) -> Iterator[Finding]:
    """Bumpers go all the way round, apart from the gaps the rule allows."""
    m = robot.bumper_map
    share = 1 - sum(g.length for g in m.gaps) / sum(s.length for s in m.sides)
    if small_gap.unknown and m.gaps:
        g = max(m.gaps, key=lambda g: g.length)
        where = _place(m, g.side, (g.start + g.end) / 2)
        yield info(f"bumpers cover {share:.0%} of the perimeter, with {len(m.gaps)} gaps")
        yield at_most(f"the largest gap, on the {m.sides[g.side].name} side,", g.length, small_gap, **where)
        return
    tight, loose = small_gap.value, small_gap.at_inspection
    # "Gaps of less than 1.25 in" are legal, so exactly 1.25 in is not.
    large = sorted((g for g in m.gaps if g.length > tight * (1 - 1e-6)), key=lambda g: -g.length)
    small = len(m.gaps) - len(large)
    allowed = int(large_gaps.value)  # the longest gaps use up the allowance first
    for g in large[allowed:]:
        text = (
            f"there is no bumper along {to_inch(g.length):.2f} in of the {m.sides[g.side].name} "
            "side; gaps must "
            f"be under {small_gap.show(tight)}"
        )
        text += f", apart from {allowed} larger one" if allowed else ", and no larger gap is allowed"
        make = error if g.length >= loose else warning  # inside the inspection tolerance it is a warning
        yield make(
            text,
            fix="close the gap with bumper",
            measured=g.length,
            limit=tight,
            unit="mm",
            **_place(m, g.side, (g.start + g.end) / 2),
        )
    for g in large[:allowed]:
        if m.sides[g.side].round:
            yield error(
                f"a {to_inch(g.length):.2f} in gap is in a rounded part of the perimeter, where a "
                "large gap is "
                "not allowed",
                fix="close it",
                **_place(m, g.side, g.start),
            )
        elif corner is not None:
            yield from _corner_cover(m, g, corner)
    yield info(f"bumpers cover {share:.0%} of the perimeter, with {small} small and {len(large)} large gaps")


def _corner_cover(m: BumperMap, gap: Gap, corner: Limit) -> Iterator[Finding]:
    """A large gap must leave enough bumper on both sides of the corners at its ends."""
    side = m.sides[gap.side]
    left = {"start": gap.start, "end": side.length - gap.end}
    for end, covered in left.items():
        finding = at_least(
            f"beside the large gap, the bumper at the {end} of the {side.name} side",
            covered,
            corner,
            fix="make the gap smaller or move it away from the corner",
            **_place(m, gap.side, 0.0 if end == "start" else side.length),
        )
        if finding.severity is not Severity.INFO or covered == min(left.values()):
            yield finding


@evaluator(
    "bumper_section",
    Method.MESH,
    limits=[
        MODELLED,
        SAMPLED,
        HOLES,
        "Stacked round pieces are less deep where they touch, which is legal. A notch no taller than such a "
        "hollow is not reported.",
        "It does not check the foam type, the cloth cover or the fastening.",
    ],
)
def bumper_section(
    robot: RobotView, *, padding_depth: Limit, padding_height: Limit, backing_height: Limit
) -> Iterator[Finding]:
    """Any vertical cut shows enough foam, with a backing behind it."""
    m = robot.bumper_map
    foam, backed = m.sections("padding"), m.sections("backing")
    if not foam:
        yield unresolved(
            "no foam is in front of the perimeter at bumper height", fix="check where the bumpers are"
        )
        return
    if not m.backing:
        yield unresolved(
            "no part is tagged as bumper backing", fix="add tags={'bumper_backing'} to the plywood"
        )
    else:
        yield from _support(m, foam)
    cut, size = min(foam, key=lambda f: f[1].depth)
    yield _at_cut(m, cut, "the foam depth", size.depth, padding_depth, "use thicker foam")
    if not (padding_depth.none or padding_depth.unknown):
        least, zone = padding_depth.at_inspection, robot.zone_at_inspection
        whole = [(c, size) for c, size in foam if not size.voids]  # an empty stretch fails on its height
        if found := _tallest((c, s) for c, size in whole for s in size.shallow(least, *zone)):
            cut, stretch = found
            yield error(
                f"on the {m.sides[cut.side].name} side the foam is less than {padding_depth.show(least)} "
                f"deep from {_inches(stretch)}",
                *paths(m.padding),
                fix="make the foam as deep there as in the rest of the bumper zone",
                **_place(m, cut.side, cut.t),
            )
    cut, size = min(foam, key=lambda f: f[1].height)
    yield _at_cut(m, cut, "the foam height", size.height, padding_height, "use taller foam, in one piece")
    if backed:
        cut, size = min(backed, key=lambda b: b[1].height)
        yield _at_cut(
            m, cut, "the backing height", size.height, backing_height, "cut taller backing, in one piece"
        )


def _support(m: BumperMap, foam: list[tuple[Cut, Section]]) -> Iterator[Finding]:
    """The backing is behind all of the foam and touches it."""
    faults: dict[str, list[tuple[Cut, float]]] = {"none": [], "away": [], "over": []}
    for cut, size in foam:
        if (back := cut.backing) is None:
            faults["none"].append((cut, 0.0))
            continue
        away = size.inner - back.outer
        over = max(size.top - back.top, back.bottom - size.bottom)
        if away > m.bridge:
            faults["away"].append((cut, away))
        if over > m.bridge:
            faults["over"].append((cut, over))
    says = {
        "none": ("the foam has no backing behind it", "extend the backing behind all of the foam"),
        "away": ("the foam stands {} in off the backing", "move the foam against the backing"),
        "over": ("the foam reaches {} in past the backing", "make the backing as tall as the foam"),
    }
    for kind, found in faults.items():
        if found:
            cut, worst = max(found, key=lambda f: f[1])
            text, fix = says[kind]
            yield error(
                f"{text.format(f'{to_inch(worst):.2f}')} at {len(found)} of {len(foam)} cuts, such as on the "
                f"{m.sides[cut.side].name} side, {to_inch(cut.t):.1f} in from its start",
                *paths(m.padding),
                fix=fix,
                **_place(m, cut.side, cut.t),
            )


def _at_cut(m: BumperMap, cut: Cut, what: str, measured: float, limit: Limit, fix: str) -> Finding:
    side = m.sides[cut.side].name
    return at_least(f"{what} on the {side} side", measured, limit, fix=fix, **_place(m, cut.side, cut.t))


@evaluator(
    "bumper_extension", Method.MESH, limits=[MODELLED, "Measured square to each side, as the Q&A explains."]
)
def bumper_extension(robot: RobotView, *, limit: Limit) -> Iterator[Finding]:
    """How far bumpers stick out from the perimeter."""
    m = robot.bumper_map
    far, part = m.reach(robot.bumpers)
    yield at_most(
        "the bumper depth", far, limit, part.path, fix="use thinner backing, or close the space behind it"
    )


@evaluator(
    "bumper_hard_parts",
    Method.MESH,
    limits=[MODELLED, SAMPLED, "Every bumper part that is not tagged as padding or cover counts as hard."],
)
def bumper_hard_parts(robot: RobotView, *, limit: Limit, padding_beyond: Limit) -> Iterator[Finding]:
    """Backing, bolts and brackets stay near the frame, with enough foam in front of them."""
    m = robot.bumper_map
    if not m.hard:
        yield unresolved(
            "no hard bumper parts are in the model",
            fix="add the backing, tagged bumper_backing, and its fasteners",
        )
        return
    far, part = m.reach(m.hard)
    yield at_most(
        "the furthest hard part of the bumpers", far, limit, part.path, fix="move it closer to the frame"
    )
    if foam := m.sections("padding"):
        cut, thinnest = min(foam, key=lambda f: f[1].outer)
        yield at_least(
            "the foam beyond the furthest hard part",
            thinnest.outer - far,
            padding_beyond,
            part.path,
            fix="use deeper foam or shorter fasteners",
            **_place(m, cut.side, cut.t),
        )


@evaluator(
    "bumper_zone",
    Method.MESH,
    limits=[
        MODELLED,
        SAMPLED,
        "Heights are for the wheels as drawn. Tread wear, soft carpet and a leaning robot change them.",
        HOLES,
        "The hollows on the inner and outer face of stacked round foam pieces are not reported.",
    ],
)
def bumper_zone(robot: RobotView, *, bottom: Limit, top: Limit) -> Iterator[Finding]:
    """Foam and backing fill the bumper zone from bottom to top."""
    m = robot.bumper_map
    for what, sections in {"foam": m.sections("padding"), "backing": m.sections("backing")}.items():
        if not sections:
            yield unresolved(f"no bumper {what} was found to measure", fix=f"tag the {what}")
            continue
        low_cut, low = max(sections, key=lambda e: e[1].bottom)
        high_cut, high = min(sections, key=lambda e: e[1].top)
        yield at_most(
            f"the bottom of the bumper {what}",
            low.bottom,
            bottom,
            fix="lower the bumper",
            **_place(m, low_cut.side, low_cut.t),
        )
        yield at_least(
            f"the top of the bumper {what}",
            high.top,
            top,
            fix="raise the bumper, or make it taller",
            **_place(m, high_cut.side, high_cut.t),
        )
        inside = [
            (cut, (max(a, bottom.value), min(b, top.value)))
            for cut, size in sections
            for a, b in size.voids
            if a < top.value and b > bottom.value
        ]
        if found := _tallest(inside):
            cut, void = found
            where = f"the bumper {what} on the {m.sides[cut.side].name} side"
            yield _void(m, where, void, f"make the {what} in one piece", **_place(m, cut.side, cut.t))


def _void(m: BumperMap, where: str, void: Stretch, fix: str, **more: Any) -> Finding:
    """Empty space where bumper must be. Inside the inspection tolerance it is a warning."""
    size = void[1] - void[0]
    make = error if size > m.bridge else warning
    return make(
        f"{where} has {to_inch(size):.2f} in of empty space, from {_inches(void)}; the whole bumper zone "
        "must be filled",
        fix=fix,
        measured=size,
        limit=0.0,
        unit="mm",
        **more,
    )


@evaluator(
    "bumper_corners",
    Method.MESH,
    limits=[
        MODELLED,
        "It measures along the line halfway between the two sides, outwards from the backing. It cannot see "
        "cloth between two separately covered segments, which means the corner does not count as filled.",
    ],
)
def bumper_corners(robot: RobotView, *, limit: Limit) -> Iterator[Finding]:
    """Every corner is filled with foam."""
    m = robot.bumper_map
    found = []
    for c in m.corners:
        at = {"at": (*c.at, sum(robot.zone) / 2)}
        found.append(
            at_least(f"the foam at the {c.name} corner", c.padding, limit, fix="fill it with foam", **at)
        )
        if voids := [v for s in c.sections for v in s.thin(JOINT_GAP, *robot.zone)]:
            worst = max(voids, key=lambda v: v[1] - v[0])
            found.append(
                _void(m, f"the {c.name} corner", worst, "fill the corner with foam to full height", **at)
            )
        elif not (limit.none or limit.unknown) and (
            thin := [v for s in c.sections for v in s.shallow(limit.at_inspection, *robot.zone_at_inspection)]
        ):
            found.append(
                error(
                    f"the foam at the {c.name} corner is less than {limit.show(limit.at_inspection)} deep "
                    f"from {_inches(max(thin, key=lambda v: v[1] - v[0]))}",
                    fix="fill the corner with foam to full depth",
                    **at,
                )
            )
    bad = [f for f in found if f.severity is not Severity.INFO]
    if bad:
        yield from bad
    elif found:
        yield min(found, key=lambda f: f.measured or 0.0)
    else:
        yield info("the perimeter has no sharp corners")


@evaluator(
    "bumpers_fixed",
    Method.EXACT,
    limits=["It sees only joints and catalog parts, not loose or springy mounts."],
)
def bumpers_fixed(robot: RobotView, *, electrical_banned: bool = False) -> Iterator[Finding]:
    """No joint moves a bumper, and where the rule says so no electrical part is in one."""
    m = robot.bumper_map
    clean = True
    for p in robot.bumpers:
        if p.moves_with:
            clean = False
            yield error(
                f"joint {', '.join(p.moves_with)} moves the bumper part {p.path}",
                p.path,
                fix="mount the bumper to the frame, not to a moving part",
            )
    if electrical_banned:
        kinds = ("electrical", "motor", "motor_controller", "sensor", "encoder", "battery")
        for p in robot.of_category(*kinds):
            if robot.is_bumper(p):
                clean = False
                yield error(
                    f"{p.path} is an electrical part inside a bumper", p.path, fix="move it into the frame"
                )
    if clean:
        yield info(f"all {len(m.names())} bumper parts are fixed to the robot")
