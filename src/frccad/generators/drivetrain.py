"""A swerve drivetrain from its outside size: frame, belly pan, four modules, battery and bumpers.

    from frccad.generators.drivetrain import swerve_drivetrain
    from frccad.units import inch

    drive = swerve_drivetrain(length=inch(28), width=inch(28), ratio="L2", motor="rev.neo-vortex")
    drive.wheelbase, drive.track                       # mm between wheel centres, along X and across Y
    drive.areas["left"].size                           # free belly pan beside the battery
    drive_node = robot.add(drive, "drive", at=Frame.identity())
    robot.mount(robot.add(bracket, "bracket")["bottom"], drive_node["left_top"].shifted(150))

**Coordinates.** +X is forward, +Y is left, and the origin is on the floor in the middle of the frame.

**What it draws.** Four 2 x 1 in rails on edge between the modules, two crossmembers, a gusset on top of each
crossmember joint, a flat pan under the frame that is also the lower gusset, and a printed battery tray with a
strap. The battery lies along X, or across the robot when the frame is too short for that. The modules are
screwed on with SDS's own screws, the gussets and pan are riveted, and the tray is bolted to the pan. Bumper
bolt holes are drilled, but how the bumpers come off quickly is left to you.

**Adding to it.** The pan covers the underside of the rails and crossmembers, so a nut does not go there. Use
``rivet(...)`` on a rail's top, or bolt through its sides. A rivet nut (``near_wall=True, into="rivet_nut"``)
also works, if the part is mounted with the small gap that ``fasten`` asks for.

**Exposed interfaces.** ``front_top``, ``front_outside`` and ``front_inside`` for the front rail, and the same
for ``back``, ``left`` and ``right``; ``crossmember_front_top`` and ``crossmember_back_top``; ``pan_top``;
``fl_axis``, ``fr_axis``, ``bl_axis`` and ``br_axis`` (the steering axes); ``battery_terminals``; and
``area_<name>`` for the middle of each free area of the pan. X of a rail face runs from the rail's start.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass
from itertools import product
from typing import Literal

from frccad.catalog.registry import component
from frccad.core.assembly import Assembly, Node
from frccad.core.features import Through
from frccad.core.frames import Frame, Vec3
from frccad.core.interfaces import Hole, HolePattern
from frccad.core.part import Origin
from frccad.generators.bumpers import BumperRules, bumpers
from frccad.generators.fastening import fasten, rivet
from frccad.parts.battery import Battery, BatteryBox, BatteryStrap
from frccad.parts.fasteners import thread
from frccad.parts.gussets import Gusset
from frccad.parts.stock import Plate, RectTube
from frccad.parts.swerve import MODULE, MK4iWheel, frame_hole, frame_screw, mk4i
from frccad.units import inch, to_inch

CORNERS: dict[str, tuple[int, int, float]] = {  # name: side along X, side along Y, turn of the module
    "fl": (1, 1, 0.0),
    "bl": (-1, 1, 90.0),
    "br": (-1, -1, 180.0),
    "fr": (1, -1, -90.0),
}
TUBE = (inch(1), inch(2))  # width and height: the only tube an MK4i clamps
BESIDE_BOLT = inch(0.6)  # our choice: from a bumper bolt to the next part, for a washer and a socket
BEHIND_BOLT = inch(2)  # our choice: free depth inside the rail for a nut and a socket wrench


@dataclass(frozen=True, slots=True)
class Area:
    """A free rectangle on top of the belly pan, in drivetrain coordinates."""

    centre: tuple[float, float]
    size: tuple[float, float]  # along X and Y


class SwerveDrivetrain(Assembly):
    """What :func:`swerve_drivetrain` returns: an assembly that also knows its main sizes, in mm."""

    length: float
    width: float
    wheelbase: float  # between wheel centres along X
    track: float  # between wheel centres along Y
    areas: dict[str, Area]

    @property
    def wheel_contacts(self) -> list[tuple[float, float]]:
        """Where the wheels touch the floor, for ``calc.stability``."""
        x, y = self.wheelbase / 2, self.track / 2
        return [(sx * x, sy * y) for sx, sy, _ in CORNERS.values()]

    @property
    def lowest(self) -> tuple[str, float]:
        """The lowest part that is not a wheel, screws included, and its height above the floor on new tread.

        Measured at the corners of each part's bounding box, so a part added at an angle may be higher.
        """
        heights = {
            p.path: min(p.frame.point(corner)[2] for corner in product(*zip(*p.part.bounds(), strict=True)))
            for p in self.parts()
            if not isinstance(p.part, MK4iWheel) and p.part.origin is not Origin.REFERENCE
        }
        path = min(heights, key=heights.__getitem__)
        return path, heights[path]

    @property
    def ground_clearance(self) -> float:
        """Free height above the floor under everything but the wheels. :attr:`lowest` names what sets it."""
        return self.lowest[1]


def swerve_drivetrain(
    *,
    length: float,
    width: float,
    ratio: str,
    motor: str,
    steer_motor: str | None = None,
    wheel: Literal["billet", "colson"] = "billet",
    current_limit_a: float | None = None,
    steer_current_limit_a: float | None = None,
    wall: float = inch(0.125),
    rail_start: float = inch(4.25),
    crossmembers: tuple[float, float] | None = None,
    pan_thickness: float = inch(0.125),
    pan_material: str = "polycarbonate",
    battery: Battery | None = None,
    battery_at: tuple[float, float] = (0.0, 0.0),
    bumper_rules: BumperRules | None = None,
    name: str = "drivetrain",
) -> SwerveDrivetrain:
    """A frame ``length`` (X) by ``width`` (Y) over the outside of its rails, with an MK4i in each corner.

    ``ratio``, ``motor`` and the other motor arguments go to :func:`frccad.parts.swerve.mk4i`.
    ``crossmembers`` are the X positions of the back and front crossmember; the default puts them as far apart
    as their gussets allow. ``battery_at`` is the middle of the battery, which stands between them.
    ``bumper_rules`` adds bumpers; get them with ``BumperRules.from_season(...)``. Without it there are none.

    The shortest frame is 23.5 in long and 19.5 in wide. The battery lies along X from 26.6 in; in a shorter
    frame it lies across the robot.
    """
    module = component(MODULE)
    unit = SwerveDrivetrain(name)
    unit.length, unit.width = length, width
    offset = module.get("steering_axis_offset")
    unit.wheelbase, unit.track = length - 2 * offset, width - 2 * offset
    layout = _Layout(length, width, rail_start, crossmembers)

    modules = {}
    for corner, (sx, sy, turn) in CORNERS.items():
        item = mk4i(
            ratio=ratio, motor=motor, steer_motor=steer_motor, wheel=wheel, heading=-turn,
            rail_start=rail_start, current_limit_a=current_limit_a,
            steer_current_limit_a=steer_current_limit_a,
        )  # fmt: skip
        at = Frame.at(sx * unit.wheelbase / 2, sy * unit.track / 2).turned(turn)
        modules[corner] = unit.add(item, corner, at=at)
        unit.expose(f"{corner}_axis", modules[corner]["axis"])
    unit.notes.extend(dict.fromkeys(note for m in modules.values() for note in _notes(m)))

    rails = _rails(unit, modules, layout, wall)
    cross = _crossmembers(unit, rails, layout, wall)
    pan = _pan(unit, rails, cross, layout, pan_thickness, pan_material)
    held = _battery(unit, pan, layout, battery or Battery(), battery_at)
    unit.areas = layout.areas(held)
    for area, a in unit.areas.items():
        unit.expose(f"area_{area}", pan["top"].shifted(*a.centre))
    if bumper_rules is not None:
        _bumpers(unit, rails, layout, bumper_rules, held)
    return unit


def _notes(node: Node) -> list[str]:
    return node.item.notes if isinstance(node.item, Assembly) else []


class _Layout:
    """Where everything goes, checked before anything is made."""

    def __init__(
        self, length: float, width: float, rail_start: float, crossmembers: tuple[float, float] | None
    ) -> None:
        module = component(MODULE)
        self.length, self.width, self.rail_start = length, width, rail_start
        self.low, self.top = module.get("frame_tube_bottom_height"), module.get("frame_tube_top_height")
        self.plate = module.get("plate_leg_length")
        # Motors reach further in than the plates do.
        self.module = module.get("overall_width_plan_neo") + inch(0.1)
        narrowest = 2 * self.module + inch(4)
        gusset = Gusset(kind="T-Shape")
        self.gusset_reach = max(abs(p[1]) for p in gusset.outline)
        apart = TUBE[0] + 2 * self.gusset_reach  # crossmembers any closer have overlapping gussets
        shortest = max(narrowest, apart + 2 * (self.plate + self.gusset_reach + 1.0))
        if length < shortest or width < narrowest:
            raise ValueError(
                "the frame is too small for four MK4i modules and what goes between them: it must be at "
                f"least {math.ceil(to_inch(shortest) * 10) / 10:.1f} in long and "
                f"{to_inch(narrowest):.1f} in wide"
            )
        most = length / 2 - self.plate - self.gusset_reach - 1.0
        self.cross = crossmembers or (-most, most)
        back, front = self.cross
        self.widest = front - back > 2 * most - 1e-6  # the crossmembers cannot go further apart
        if back >= front:
            raise ValueError("crossmembers are (back, front), so the first X must be the smaller one")
        if max(front, -back) > most + 1e-6:
            raise ValueError(
                f"a crossmember gusset would hit a module: keep crossmembers within {to_inch(most):.2f} in "
                "of the middle"
            )
        if front - back < apart - 1e-6:
            raise ValueError("the crossmember gussets would overlap; move the crossmembers apart")

    def bay(self) -> tuple[float, float]:
        """X limits of the space between the crossmembers."""
        return self.cross[0] + TUBE[0] / 2, self.cross[1] - TUBE[0] / 2

    def areas(self, held: Area) -> dict[str, Area]:
        """What is free. ``held`` is the place of the battery with its tray and strap."""
        x0, x1 = self.bay()
        inner = self.width / 2 - TUBE[0]
        y, half = held.centre[1], held.size[1] / 2
        out = {}
        for name, low, high in (("left", y + half, inner), ("right", -inner, y - half)):
            if high > low:
                out[name] = Area(((x0 + x1) / 2, (low + high) / 2), (x1 - x0, high - low))
        across = self.width - 2 * self.module
        for name, low, high in (
            ("front", self.cross[1] + TUBE[0] / 2, self.length / 2 - TUBE[0]),
            ("back", -self.length / 2 + TUBE[0], self.cross[0] - TUBE[0] / 2),
        ):
            out[name] = Area(((low + high) / 2, 0.0), (high - low, across))
        return out


def drill_at(
    unit: Assembly, node: Node, face: str, point: Vec3, hole: Hole, why: str, through: Through
) -> None:
    """Drill a made part where a point of the assembly lies on one of its faces."""
    part = node.item
    assert isinstance(part, (RectTube, Plate))
    x, y, off = (unit.locate(node) @ part.faces()[face]).inverse().point(point)
    if abs(off) > 0.01:
        raise ValueError(f"{why}: the point is {off:.2f} mm off the {face} face of {node.name}")
    part.drill(face, x, y, hole, through=through, reason=why)


# Frame ----------------------------------------------------------------------------------------------------


def _rails(unit: Assembly, modules: dict[str, Node], layout: _Layout, wall: float) -> dict[str, Node]:
    """Each rail is placed by one module and checked against the other, where its X axis ends."""
    plan = {
        # rail: size, (module it starts at, its seat), (module it ends at, its seat), tube face that looks out
        "front": (layout.width, ("fl", "y"), ("fr", "x"), "left"),
        "left": (layout.length, ("bl", "y"), ("fl", "x"), "left"),
        "back": (layout.width, ("br", "y"), ("bl", "x"), "left"),
        "right": (layout.length, ("fr", "y"), ("br", "x"), "left"),
    }
    out = {}
    for name, (outside, (first, a), (second, b), outer) in plan.items():
        run = outside - 2 * layout.rail_start
        tube = RectTube(length=run, width=TUBE[0], height=TUBE[1], wall=wall, name=f"{name} rail")
        rail = out[name] = unit.add(tube, f"{name}_rail")
        far = {"x": run}
        unit.mount(rail["top"], modules[first][f"rail_{a}"])
        unit.mount(rail["bottom"], modules[first][f"clamp_{a}"])
        unit.mount(rail["top"].shifted(**far).turned(180), modules[second][f"rail_{b}"])
        unit.mount(rail["bottom"].shifted(**far).turned(180), modules[second][f"clamp_{b}"])
        seat = modules[first].item.interface(f"rail_{a}").spec
        assert isinstance(seat, HolePattern)
        hole = Hole(frame_hole(), for_fastener="10-32", set_by="SDS (MK4i)")
        for x, _ in seat.points:
            tube.drill("top", x, 0, hole, reason="swerve module")
            tube.drill("top", run - x, 0, hole, reason="swerve module")
        _module_screws(unit, modules[first], a, rail, 0.0)
        _module_screws(unit, modules[second], b, rail, run)
        inner = "right" if outer == "left" else "left"
        unit.expose(f"{name}_top", rail["top"])
        unit.expose(f"{name}_outside", rail[outer])
        unit.expose(f"{name}_inside", rail[inner])
    return out


def _module_screws(unit: Assembly, module: Node, side: str, rail: Node, end: float) -> None:
    """The three screws of one side: up through the bottom plate and the tube, into the main plate."""
    seat = module.item.interface(f"screw_{side}").spec
    assert isinstance(seat, HolePattern)
    screw = frame_screw()
    grip = module.item.interface(f"rail_{side}").frame.origin[2]
    grip -= module.item.interface(f"screw_{side}").frame.origin[2]
    for i, (x, y) in enumerate(seat.points, 1):
        node = unit.add(screw, f"{module.name}_screw_{side}{i}")
        unit.mount(node["mount"], module[f"screw_{side}"].shifted(x, y))
        unit.mount(node["mount"], module[f"rail_{side}"].shifted(x, y), gap=grip, contact="thread")
        along = x if end == 0 else end - x
        below = module.item.interface(f"clamp_{side}").frame.origin[2]
        below -= module.item.interface(f"screw_{side}").frame.origin[2]
        unit.mount(node["mount"], rail["bottom"].shifted(along, 0), gap=below)


def _crossmembers(unit: Assembly, rails: dict[str, Node], layout: _Layout, wall: float) -> dict[str, Node]:
    out = {}
    y, z = layout.width / 2 - TUBE[0], (layout.low + layout.top) / 2
    for name, x in zip(("back", "front"), layout.cross, strict=True):
        tube = RectTube(length=2 * y, width=TUBE[0], height=TUBE[1], wall=wall, name=f"{name} crossmember")
        node = out[name] = unit.add(tube, f"crossmember_{name}", at=Frame.looking((x, y, z), "+Z", "-Y"))
        unit.expose(f"crossmember_{name}_top", node["top"])
        for side, sign in (("left", 1), ("right", -1)):
            rail = rails[side]
            # The gusset's crossing point is on the rail's centreline; its stem lies on the crossmember.
            plate = Gusset(kind="T-Shape")
            stem = "-Y" if sign > 0 else "+Y"
            at = Frame.looking((x, sign * (layout.width - TUBE[0]) / 2, layout.top), "+Z", stem)
            at = _stem_along(plate, at)
            gusset = unit.add(plate, f"gusset_{name}_{side}", at=at)
            top = rail["top"]
            origin = (unit.locate(rail) @ top.frame).inverse().point(at.origin)
            unit.mount(gusset["mount"], top.shifted(origin[0], origin[1]))
            end = "start" if sign > 0 else "end"
            inside = unit.locate(rail) @ rail["right"].frame
            spot = inside.inverse().point((x, sign * y, z))
            unit.mount(node[end], rail["right"].shifted(spot[0], spot[1]))
            bar, along = _useful(plate, at, layout)
            rivet(unit, gusset["mount"], [rail], only=bar)
            rivet(unit, gusset["mount"], [node], only=along)
    return out


def _useful(plate: Gusset, at: Frame, layout: _Layout) -> tuple[list[int], list[int]]:
    """Which gusset holes to fill: three on the rail, and those on the stem clear of the tube's end.

    The holes in the web between bar and stem have no tube under them.
    """
    centre = at.origin
    bar, stem = [], []
    for i, p in enumerate(plate.holes):
        x, y, _ = at.point((*p, 0))
        if abs(y - centre[1]) < 1:
            bar.append((x, i))
        elif abs(x - centre[0]) < 1 and abs(y) < layout.width / 2 - TUBE[0] - inch(0.4):
            stem.append(i)
    bar.sort()
    return [bar[0][1], bar[len(bar) // 2][1], bar[-1][1]], stem


def _stem_along(plate: Gusset, at: Frame) -> Frame:
    """Turn a T gusset so that its stem runs along the frame's +X and its bar along Y."""
    for turn in (0, 90, 180, 270):
        points = [Frame.identity().turned(turn).point((x, y, 0)) for x, y in plate.holes]
        if min(p[0] for p in points) > -1 and max(p[0] for p in points) > 1:
            return at.turned(turn)
    raise ValueError(f"{plate.description} is not a T with its crossing at the origin")


def _pan(
    unit: Assembly, rails: dict[str, Node], cross: dict[str, Node], layout: _Layout, thickness: float,
    material: str,
) -> Node:  # fmt: skip
    """A plus-shaped sheet under the frame, with each corner cut away for a module."""
    inset = 1.5  # keeps a slightly large pan from sticking out of the frame
    x, y = layout.length / 2, layout.width / 2
    a, b, u, v = x - inset, y - inset, x - layout.module, y - layout.module
    outline = (
        (-u, -b), (u, -b), (u, -v), (a, -v), (a, v), (u, v),
        (u, b), (-u, b), (-u, v), (-a, v), (-a, -v), (-u, -v),
    )  # fmt: skip
    sheet = Plate(thickness=thickness, outline=outline, material=material, name="belly pan", color="#9fb6c3")
    pan = unit.add(sheet, "pan", at=Frame.at(z=layout.low - thickness))
    unit.expose("pan_top", pan["top"])

    def join(node: Node, places: Sequence[tuple[float, float]]) -> None:
        rivet(unit, pan["top"], [node], points=places, head_on=pan)

    edge = inch(0.75)
    rail_x, rail_y = x - TUBE[0] / 2, y - TUBE[0] / 2
    for name, sign in (("front", 1), ("back", -1)):
        join(rails[name], [(sign * rail_x, t) for t in _spread(-(v - edge), v - edge)])
    for name, sign in (("left", 1), ("right", -1)):
        join(rails[name], [(t, sign * rail_y) for t in _spread(-(u - edge), u - edge)])
    for name, at in zip(("back", "front"), layout.cross, strict=True):
        join(cross[name], [(at, t) for t in _spread(-(y - inch(1.75)), y - inch(1.75))])
    return pan


def _spread(low: float, high: float, most: float = inch(5)) -> list[float]:
    """Evenly spaced places from ``low`` to ``high``, no more than ``most`` apart."""
    n = max(1, -int(-(high - low) // most))
    return [low + (high - low) * i / n for i in range(n + 1)]


# Battery and bumpers --------------------------------------------------------------------------------------


def _battery(unit: Assembly, pan: Node, layout: _Layout, battery: Battery, at: tuple[float, float]) -> Area:
    """Adds the tray, battery and strap. Returns the place they take up."""
    box = BatteryBox(battery=battery)
    side = (box.outside[1] - battery.size()[1]) / 2
    strap = BatteryStrap(battery=battery, below=box.floor - 0.5, side=side, width=box.strap_width)
    long, wide = box.outside[0], box.outside[1] + 2 * strap.thickness
    turn = 0 if _between_crossmembers(layout, long, at[0]) else 90
    held = Area(at, (long, wide) if turn == 0 else (wide, long))
    if not _between_crossmembers(layout, held.size[0], at[0]):
        x0, x1 = layout.bay()
        away = abs(at[0] - (x0 + x1) / 2) > 0.5
        ways = [
            *(["bring battery_at to the middle between them"] if away else []),
            *([] if layout.widest else ["move the crossmembers apart"]),
            "use a longer frame",
        ]
        raise ValueError(
            f"the battery does not fit between the crossmembers at X = {to_inch(at[0]):.2f} in. They leave "
            f"{to_inch(x0):.2f} to {to_inch(x1):.2f} in, and the tray and strap need {to_inch(wide):.2f} in "
            f"across the robot or {to_inch(long):.2f} in along it: {', or '.join(ways)}"
        )
    if abs(at[1]) + held.size[1] / 2 > layout.width / 2 - TUBE[0]:
        raise ValueError(
            "the battery tray or its strap would hit a side rail; bring battery_at closer to the middle"
        )
    if turn:
        unit.notes.append("The battery lies across the robot, because it does not fit lengthwise there.")
    tray = unit.add(box, "battery_box")
    unit.mount(tray["mount"], pan["top"].shifted(*at).turned(turn))
    sheet = pan.item
    assert isinstance(sheet, Plate)
    fasten(unit, tray["mount"], [pan], head="button", head_on=tray)
    cell = unit.add(battery, "battery")
    unit.mount(cell["mount"], tray["seat"])
    unit.add(strap, "battery_strap", tags={"removable"}, at=unit.locate(cell))
    unit.expose("battery_terminals", cell["terminals"])
    return held


def _between_crossmembers(layout: _Layout, size: float, x: float) -> bool:
    low, high = layout.bay()
    return low <= x - size / 2 and x + size / 2 <= high


def _bumpers(
    unit: SwerveDrivetrain, rails: dict[str, Node], layout: _Layout, rules: BumperRules, battery: Area
) -> None:
    """Bolt the bumpers through the rails, clear of the motors, the crossmembers and the battery."""
    height = (layout.low + layout.top) / 2
    reach = layout.width / 2 - layout.module - BESIDE_BOLT
    front = [-reach, reach]
    side = _side_bolt(layout, battery)
    pair = bumpers(
        length=layout.length, width=layout.width, rules=rules, front_bolts=front, side_bolts=[side],
        bolt_height=height,
    )  # fmt: skip
    unit.add(pair, "bumpers", at=Frame.identity())
    unit.notes.extend(pair.notes)
    hole = thread("1/4-20").hole("close")
    x, y = layout.length / 2, layout.width / 2
    for sign, name in ((1, "front"), (-1, "back")):
        for t in front:
            drill_at(unit, rails[name], "left", (sign * x, t, height), hole, "bumper bolt", "all")
    for sign, name in ((1, "left"), (-1, "right")):
        for t in (-side, side):
            drill_at(unit, rails[name], "left", (t, sign * y, height), hole, "bumper bolt", "all")


def _side_bolt(layout: _Layout, battery: Area) -> float:
    """How far from the middle the side rails' bumper bolts are, as far out as they can be.

    The two halves are alike, so each side rail has a bolt at +x and at -x and both places must be free.
    """
    blocked = [(x - TUBE[0] / 2, x + TUBE[0] / 2) for x in layout.cross]
    if abs(battery.centre[1]) + battery.size[1] / 2 > layout.width / 2 - TUBE[0] - BEHIND_BOLT:
        x, half = battery.centre[0], battery.size[0] / 2
        blocked.append((x - half, x + half))
    taken = [(low - BESIDE_BOLT, high + BESIDE_BOLT) for low, high in blocked]
    taken += [(-high, -low) for low, high in taken]
    most = layout.length / 2 - layout.module - BESIDE_BOLT
    for x in sorted({most, *(low for low, _ in taken)}, reverse=True):
        if BESIDE_BOLT <= x <= most and not any(low < x < high for low, high in taken):
            return x
    raise ValueError(
        f"there is no room on the side rails for the bumper bolts: they need {to_inch(BESIDE_BOLT):.1f} in "
        "to each side of a crossmember and of the battery. Move the crossmembers or battery_at"
    )
