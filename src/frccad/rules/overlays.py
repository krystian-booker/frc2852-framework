"""A season's size limits as see-through boxes for the viewer.

    from frccad.export.glb import write_glb
    from frccad.rules.overlays import season_overlays
    from frccad.viewer import contact_sheet, viewer_extras

    limits = season_overlays(robot, 2026)
    contact_sheet(robot, "build/limits.png", overlays=limits)
    write_glb(robot, "build/robot.glb", extras=viewer_extras(overlays=limits))

Each name starts with the rule's number, and says so when the number is only our planning estimate. A limit
that the season does not set, or that nobody knows yet, gets no box.
"""

from __future__ import annotations

from collections.abc import Iterable, Iterator
from typing import Any

import numpy as np

from frccad.core.assembly import Assembly
from frccad.core.frames import Frame, Vec3
from frccad.rules.engine import view_of
from frccad.rules.limits import Limit
from frccad.rules.package import Season
from frccad.rules.perimeter import Points, Side
from frccad.rules.robot import RobotView, points
from frccad.rules.schema import RuleRecord, Standing
from frccad.units import to_inch
from frccad.viewer.overlays import Overlay

SHEET = 1.0  # mm: how thick a flat limit is drawn
WHAT = ("perimeter", "start", "extension", "height", "bumpers")
_NOT_FINAL = {
    Standing.ESTIMATE: " (PLANNING ESTIMATE, NOT A RULE)",
    Standing.ANNOUNCED: " (announced, not final)",
    Standing.COPIED: " (LAST YEAR'S RULE)",
}


def season_overlays(
    robot: Assembly | RobotView, season: int | Season | None = None, *, only: Iterable[str] = WHAT[:4]
) -> list[Overlay]:
    """The season's limits round this robot. ``only`` picks from ``WHAT``; bumpers are left out unless named.

    * ``perimeter``: the robot perimeter as a low fence, as high as the bumper zone.
    * ``start``: the most the robot may fill before a match, bumpers aside.
    * ``extension``: how far it may reach over each side. At a corner the limit is round, which is not drawn.
    * ``height``: the highest it may reach during a match, as a flat sheet.
    * ``bumpers``: the space outside each side where bumpers belong.
    """
    view = robot if isinstance(robot, RobotView) else view_of(robot, season)
    only = [only] if isinstance(only, str) else list(only)
    if unknown := set(only) - set(WHAT):
        raise ValueError(f"no overlay named {', '.join(sorted(unknown))}; there are: {', '.join(WHAT)}")
    draw = {
        "perimeter": _perimeter,
        "start": _start,
        "extension": _extension,
        "height": _height,
        "bumpers": _bumpers,
    }
    return [overlay for name in WHAT if name in only for overlay in draw[name](view)]


def _limits(
    view: RobotView, evaluator: str, argument: str, **fixed: Any
) -> Iterator[tuple[RuleRecord, Limit]]:
    """Every known limit that a rule hands to an evaluator."""
    for id, rule in view.season.rules.items():
        for bound in view.season.checks(id):
            if bound.evaluator.name != evaluator or any(
                bound.arguments.get(k) != v for k, v in fixed.items()
            ):
                continue
            limit = bound.arguments.get(argument)
            if isinstance(limit, Limit) and not limit.none and not limit.unknown:
                yield rule, limit


def _named(rule: RuleRecord, text: str) -> str:
    return f"{rule.id} {text}{_NOT_FINAL.get(rule.standing, '')}"


def _frame(side: Side) -> Frame:
    """Origin at the middle of the side on the floor, X outwards, Y along the side, Z up."""
    (ax, ay), (bx, by) = side.start, side.end
    return Frame.looking(((ax + bx) / 2, (ay + by) / 2, 0), "+Z", (*side.normal, 0.0))


def _box(name: str, side: Side, out: tuple[float, float], z: tuple[float, float]) -> Overlay:
    half = side.length / 2
    return Overlay(name, (out[0], -half, z[0]), (out[1], half, z[1]), frame=_frame(side))


def _straight(view: RobotView) -> list[Side]:
    return [s for s in view.perimeter.sides if not s.round]


def _footprint(view: RobotView) -> tuple[Frame, Points, Points]:
    """The smallest rectangle round the perimeter that is square to its longest side."""
    frame = _frame(max(_straight(view), key=lambda s: s.length))
    corners = np.column_stack((view.perimeter.corners, np.zeros(len(view.perimeter.corners))))
    local = frame.inverse().points(corners)[:, :2]
    return frame, local.min(axis=0), local.max(axis=0)


def _perimeter(view: RobotView) -> Iterator[Overlay]:
    around = f"{to_inch(view.perimeter.length):.1f} in"
    sides = view.perimeter.sides
    longest = max(sides, key=lambda s: s.length)
    limit = next(_limits(view, "perimeter", "limit"), None)
    whole = (
        _named(limit[0], f"perimeter {around} of {limit[1].show(limit[1].value)}")
        if limit
        else f"perimeter {around}"
    )
    for side in sides:
        yield _box(whole if side is longest else f"perimeter, {side.name}", side, (0, SHEET), view.zone)


def _start(view: RobotView) -> Iterator[Overlay]:
    for rule, limit in _limits(view, "height", "limit", pose="starting"):
        frame, low, high = _footprint(view)
        name = _named(rule, f"starting height {limit.show(limit.value)}")
        yield Overlay(name, (*low, 0.0), (*high, limit.value), frame=frame)


def _extension(view: RobotView) -> Iterator[Overlay]:
    tops = [limit.value for _, limit in _limits(view, "height", "limit", pose="match")]
    tops += [limit.value for _, limit in _limits(view, "height", "limit", pose="starting")]
    top = tops[0] if tops else max(float(points(p)[:, 2].max()) for p in view.parts)
    for rule, limit in _limits(view, "extension", "limit"):
        for side in _straight(view):
            name = _named(rule, f"{limit.show(limit.value)} over the {side.name}")
            yield _box(name, side, (0, limit.value), (0, top))


def _height(view: RobotView) -> Iterator[Overlay]:
    for rule, limit in _limits(view, "height", "limit", pose="match"):
        frame, low, high = _footprint(view)
        reach = max((e.value for _, e in _limits(view, "extension", "limit")), default=0.0)
        name = _named(rule, f"match height {limit.show(limit.value)}")
        corners: tuple[Vec3, Vec3] = (
            (float(low[0]) - reach, float(low[1]) - reach, limit.value),
            (float(high[0]) + reach, float(high[1]) + reach, limit.value + SHEET),
        )
        yield Overlay(name, *corners, frame=frame)


def _bumpers(view: RobotView) -> Iterator[Overlay]:
    for rule, limit in _limits(view, "bumper_extension", "limit"):
        for side in _straight(view):
            name = _named(rule, f"{limit.show(limit.value)} bumper, {side.name}")
            yield _box(name, side, (0, limit.value), view.zone)
