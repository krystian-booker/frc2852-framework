"""A swerve drivetrain from its outside size: frame, belly pan, four modules, battery and bumpers.

    from frccad.generators.drivetrain import swerve_drivetrain
    from frccad.generators.fastening import rivet
    from frccad.units import inch

    drive = swerve_drivetrain(length=inch(27.25), width=inch(27.25), ratio="L2", motor="rev.neo-vortex")
    drive.wheelbase, drive.track                       # mm between wheel centres, along X and across Y
    drive.areas["left"].size                           # free belly pan beside the battery
    drive_node = robot.add(drive, "drive", at=Frame.identity())
    plate = robot.add(bracket, "bracket")              # a flat Plate, 4 x 1 in
    robot.mount(plate["bottom"], drive_node["left_top"].shifted(inch(9.5)))
    rivet(robot, plate["top"], [drive_node["left_top"]], points=[(-inch(1), 0), (inch(1), 0)])

**How large.** Stay below the perimeter that the season allows by at least :func:`perimeter_margin`, because
saw cuts are not perfect: 0.22 in with the numbers in our team profile. In 2026 the limit was 110 in, so a
square frame may be 27.4 in at most. The demonstrations use 27.25 in. For another limit,
``largest_frame(inch(108))`` gives a length and a width, and ``docs/guides/integration.md`` has a table.

**Coordinates.** +X is forward, +Y is left, and the origin is on the floor in the middle of the frame.

**What it draws.** Four 2 x 1 in rails on edge between the modules, two crossmembers, a gusset on top of each
crossmember joint, a flat pan under the frame that is also the lower gusset, and a printed battery tray with a
strap. The battery lies along X, or across the robot when the frame is too short for that. The modules are
screwed on with SDS's own screws, with a stock spacer round each one inside the rail, so that it is not
crushed. The gussets and pan are riveted, and the tray is bolted to the pan.

**Bumpers** are held by eight 1/4-20 screws that go in from inside the frame, through a turned sleeve in the
rail, into tee nuts in the boards. Take the screws out and each half slides straight off. Keep the inside of
the rails free at ``bumper_screws``, and 2 in behind it for the screw and a hex key.

**Adding to it.** ``print(drive.describe())``, or ``frc-cad inspect`` on the design, lists every face to mount
on, where it is, and which stretches of it are free. ``drive.free("left_top")`` gives those stretches to a
design. Holes elsewhere would meet a module screw, a sleeve or a gusset rivet.

The pan covers the underside of the rails and crossmembers, so a nut does not go there. Use ``rivet(...)`` on
a rail's top, as above, or bolt through its sides. In ``through``, name the one tube by its face. A rivet nut
(``near_wall=True, into="rivet_nut"``) also works, if the part is mounted with the small gap that ``fasten``
asks for.

**Wiring it.** ``drive.circuits("drive")`` gives the eight motor circuits for ``Design(circuits=...)``, where
"drive" is the name of the node you added it as. ``fl_drive_leads`` and so on are where the leads leave each
controller that sits on its motor.

**Exposed interfaces.** ``front_top``, ``front_outside`` and ``front_inside`` for the front rail, and the same
for ``back``, ``left`` and ``right``; ``crossmember_front_top``, ``crossmember_front_inside`` (towards the
battery) and ``crossmember_front_outside``, and the same for ``crossmember_back``; ``pan_top``;
``fl_axis``, ``fr_axis``, ``bl_axis`` and ``br_axis`` (the steering axes); ``battery_terminals``; and
``area_<name>`` for the middle of each free area of the pan. X of a rail face runs from the rail's start.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass, replace
from itertools import product
from typing import TYPE_CHECKING, Literal

from frccad.catalog.registry import component
from frccad.core.assembly import Assembly, Node
from frccad.core.features import Through
from frccad.core.frames import Frame, Vec3
from frccad.core.geometry import mesh
from frccad.core.interfaces import Face, Hole, HolePattern
from frccad.core.part import Origin
from frccad.generators.bumpers import BumperRules, bumpers
from frccad.generators.fastening import fasten, rivet, roomy_hole
from frccad.parts.battery import Battery, BatteryBox, BatteryStrap
from frccad.parts.fasteners import Screw, Washer, thread
from frccad.parts.gussets import Gusset
from frccad.parts.spacers import spacer
from frccad.parts.stock import Plate, RectTube
from frccad.parts.swerve import MODULE, MK4iWheel, frame_screw, mk4i
from frccad.select.fasteners import screw_for_thread
from frccad.units import inch, to_inch

if TYPE_CHECKING:
    from frccad.rules.robot import Circuit
    from frccad.team.profile import TeamProfile

CORNERS: dict[str, tuple[int, int, float]] = {  # name: side along X, side along Y, turn of the module
    "fl": (1, 1, 0.0),
    "bl": (-1, 1, 90.0),
    "br": (-1, -1, 180.0),
    "fr": (1, -1, -90.0),
}
TUBE = (inch(1), inch(2))  # width and height: the only tube an MK4i clamps
BESIDE_BOLT = inch(0.6)  # our choice: from a bumper bolt to the next part, for a washer and a socket
BEHIND_BOLT = inch(2)  # our choice: free depth inside the rail for the screw and a hex key
BOLT = "1/4-20"  # holds the bumpers
STEP = 0.25  # inches, our choice: the sizes that largest_frame() gives
PANEL_FITS = (inch(26.6), inch(23.75))  # the shortest and the narrowest frame for generators.drive_wiring
PAN_INSET = 1.5  # mm that keeps a slightly large pan from sticking out of the frame


@dataclass(frozen=True, slots=True)
class Area:
    """A free rectangle on top of the belly pan, in drivetrain coordinates.

    It stops at the heads of the bumper screws. Those also need 2 in of free depth to come out.
    """

    centre: tuple[float, float]
    size: tuple[float, float]  # along X and Y


class SwerveDrivetrain(Assembly):
    """What :func:`swerve_drivetrain` returns: an assembly that also knows its main sizes, in mm."""

    length: float
    width: float
    wheelbase: float  # between wheel centres along X
    track: float  # between wheel centres along Y
    areas: dict[str, Area]
    bumper_screws: tuple[Vec3, ...] = ()  # where their heads are, inside the frame

    def circuits(self, prefix: str = "", *, breaker_a: float = 40, wire_awg: float = 12) -> list[Circuit]:
        """One circuit for each motor that carries its own controller. ``prefix`` is this node's path.

        A NEO is run from a SPARK MAX that you place yourself, so its circuit cannot be made here.
        """
        from frccad.rules.robot import Circuit

        start = f"{prefix}/" if prefix else ""
        made = [
            Circuit(
                feeds={f"{start}{corner}/{job}/controller": [f"{start}{corner}/{job}/motor"]},
                breaker_a=breaker_a,
                wire_awg=wire_awg,
            )
            for corner in CORNERS
            for job in ("drive", "steer")
            if f"{corner}_{job}_leads" in self.exposed
        ]
        if len(made) < 8:
            raise ValueError(
                "some of these motors have no controller of their own. Place a SPARK MAX for each, and write "
                "Circuit(feeds={its path: [the motor's path]}, breaker_a=40, wire_awg=12) for it"
            )
        return made

    @property
    def faces(self) -> list[str]:
        """The exposed faces of the rails and crossmembers, to mount other mechanisms on."""
        return [n for n, ref in self.exposed.items() if isinstance(ref.node.item, RectTube)]

    def free(
        self, face: str, *, above: float = inch(1), inside: float = inch(0.5)
    ) -> list[tuple[float, float]]:
        """The stretches of an exposed face with nothing on them or behind them, in mm along its X axis.

            low, high = drive.free("left_top")[0]
            robot.mount(bracket["bottom"], drive_node["left_top"].shifted(x=(low + high) / 2))

        ``above`` is the height over the face that must be clear, and ``inside`` the depth under it, near the
        middle of the tube: 1/2 in does for a rivet, and a bolt through the tube needs all of its width. Only
        the parts of this drivetrain are looked at, each as a box, and stretches under 1 in are left out.
        """
        if face not in self.faces:
            raise ValueError(f"{face!r} is not a face of the frame; it has: {', '.join(self.faces)}")
        ref = self.exposed[face]
        here, length, width = self._face(face)
        taken = []
        for part in self.parts():
            if part.path == ref.node.name:
                continue
            points = here.inverse().points(part.frame.points(mesh(part.part).vertices))
            low, high = points.min(axis=0), points.max(axis=0)
            on_it = low[2] < above and high[2] > TOUCHING and _crosses(low[1], high[1], width / 2)
            in_it = low[2] < -TOUCHING and high[2] > -inside and _crosses(low[1], high[1], TUBE[0] / 2)
            if on_it or in_it:
                taken.append((low[0], high[0]))
        for screw in self.bumper_screws:  # which also have to come out
            x, _, z = here.inverse().point(screw)
            if 0 <= z < inch(0.5):
                taken.append((x - BESIDE_BOLT, x + BESIDE_BOLT))
        out, start = [], 0.0
        for low, high in [*sorted(taken), (length, length)]:
            if min(low, length) - start >= inch(1):
                out.append((float(start), float(min(low, length))))
            start = max(start, high)
        return out

    def _face(self, name: str) -> tuple[Frame, float, float]:
        """Where an exposed face of a tube starts, and its length and width."""
        ref = self.exposed[name]
        spec = ref.interface.spec
        assert isinstance(spec, Face)
        assert spec.size_x is not None
        assert spec.size_y is not None
        return self.locate(ref.node) @ ref.frame, spec.size_x, spec.size_y

    def describe(self) -> str:
        """Where to mount other mechanisms, and what to keep clear of. Inches, in drivetrain coordinates."""
        lines = [
            f"Frame {_inches(self.length, self.width)}. All sizes are in inches. Front is +X, left is +Y, "
            "and z=0 is the floor.",
            f"A string round it is {_inches(2 * (self.length + self.width))} as drawn. Saw cuts and drill "
            f"guides may add {_inches(perimeter_margin())}, so stay that far below the season's limit.",
            "Faces to mount on, by the name they are exposed as. Free stretches are measured along the face,",
            "from where it starts, for .shifted(x=...). They have 1 in of room above and 1/2 in in the tube.",
        ]
        for name in self.faces:
            here, length, _ = self._face(name)
            free = ", ".join(f"{to_inch(a):.2f} to {to_inch(b):.2f}" for a, b in self.free(name))
            lines.append(
                f"  {name}: starts at ({_inches(*here.origin, by=', ')}), runs {_way(here.x_axis)} for "
                f"{to_inch(length):.2f}, looks {_way(here.z_axis)}. Free: {free or 'nowhere'}"
            )
        lines.append("Free belly pan, for things that stand on it:")
        for name, area in self.areas.items():
            size, middle = _inches(*area.size), _inches(*area.centre, by=", ")
            lines.append(f"  area_{name}: {size} around ({middle})")
        module = max(p.frame.point(p.part.bounds()[1])[2] for p in self.parts() if p.path.startswith("fl/"))
        cell = self.locate(self.nodes["battery"]) @ self.nodes["battery"].item.interface("removal").frame
        lines += [
            "Keep clear:",
            f"  the modules, which fill each corner up to z = {to_inch(module):.2f}",
            f"  the way out for the battery: straight up from z = {to_inch(cell.origin[2]):.2f} at "
            f"({_inches(*cell.origin[:2], by=', ')})",
            "  the underside of the tubes, which the belly pan covers",
        ]
        if self.bumper_screws:
            places = "; ".join(f"({_inches(*p, by=', ')})" for p in self.bumper_screws)
            lines.append(f"  {to_inch(BEHIND_BOLT):g} in behind each bumper screw, to take it out: {places}")
        return "\n".join(lines)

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


TOUCHING = 0.05  # mm: parts that only meet a face are not in its way


def perimeter_margin(team: TeamProfile | None = None) -> float:
    """How much saw cuts and drill guides may add to the string round a finished frame, in mm.

    Each side of the frame is a rail with a module on both ends. The rail may be too long by the accuracy of
    the saw, and each module by the accuracy of the drill guide for its holes. For four sides that is
    4 x (0.8 + 2 x 0.3) = 5.6 mm, or 0.22 in, with the numbers in ``team/profile.yaml``. Nobody has measured
    those yet. Two things are not counted, so put a string round the real frame before the bumpers go on. A
    tube may be wider than its nominal size. And screws have play: a 10-32 screw can sit 0.37 mm to one side
    in its 7/32 in hole, which is about 2.9 mm more when all 8 joints are at their loosest.
    """
    from frccad.team.profile import Accuracy, load_profile

    accuracy = (team or load_profile()).accuracy
    return 4 * (accuracy[Accuracy.SAW].value + 2 * accuracy[Accuracy.GUIDE].value)


def largest_frame(perimeter: float, team: TeamProfile | None = None) -> tuple[float, float]:
    """The length and width to build when the season allows this ``perimeter``. All in mm.

        length, width = largest_frame(inch(108))       # 26.75 x 27 in

    It keeps :func:`perimeter_margin` free and goes in steps of 1/4 in. The frame is as near to square as it
    can be with room for the power panel of ``generators.drive_wiring``. Under about 101.25 in there is no
    such frame, and this is the squarest one that has room for the four modules.
    """
    steps = int(to_inch(perimeter - perimeter_margin(team)) / 2 / STEP + 1e-6)
    for smallest in (PANEL_FITS, _smallest()):
        shortest, narrowest = (math.ceil(to_inch(size) / STEP - 1e-6) for size in smallest)
        if steps >= shortest + narrowest:
            break
    else:
        raise ValueError(
            f"no frame with four MK4i modules has a perimeter of {to_inch(perimeter):g} in. The smallest is "
            f"{shortest * STEP:g} in long and {narrowest * STEP:g} in wide"
        )
    length = max(steps // 2, shortest)
    return inch(length * STEP), inch((steps - length) * STEP)


def _crosses(low: float, high: float, half: float) -> bool:
    return bool(low < half - TOUCHING and high > TOUCHING - half)


def _inches(*sizes: float, by: str = " x ") -> str:
    return by.join(f"{to_inch(s) + 0.0:.2f}" for s in sizes)


def _way(axis: Vec3) -> str:
    """The main direction of an axis, such as +X."""
    i = max(range(3), key=lambda k: abs(axis[k]))
    return ("-" if axis[i] < 0 else "+") + "XYZ"[i]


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
    front_bolts: Sequence[float] | None = None,
    name: str = "drivetrain",
) -> SwerveDrivetrain:
    """A frame ``length`` (X) by ``width`` (Y) over the outside of its rails, with an MK4i in each corner.

    ``ratio``, ``motor`` and the other motor arguments go to :func:`frccad.parts.swerve.mk4i`.
    ``crossmembers`` are the X positions of the back and front crossmember; the default puts them as far apart
    as their gussets allow. ``battery_at`` is the middle of the battery, which stands between them.
    ``bumper_rules`` adds bumpers; get them with ``BumperRules.from_season(...)``. Without it there are none.
    ``front_bolts`` are the Y positions of the bumper bolts in the front and back rails, for a robot that has
    something else where they go by default, which is as far out as the modules allow.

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
        item.expose("encoder_leads", item.nodes["encoder"]["leads"])
        unit.expose(f"{corner}_encoder_leads", modules[corner]["encoder_leads"])
        for job in ("drive", "steer"):
            motor_node = item.nodes[job]
            if isinstance(motor_node.item, Assembly) and "leads" in motor_node.item.exposed:
                item.expose(f"{job}_leads", motor_node["leads"])
                unit.expose(f"{corner}_{job}_leads", modules[corner][f"{job}_leads"])

    rails = _rails(unit, modules, layout, wall)
    cross = _crossmembers(unit, rails, layout, wall)
    pan = _pan(unit, rails, cross, layout, pan_thickness, pan_material)
    held = _battery(unit, pan, layout, battery or Battery(), battery_at)
    heads = 0.0
    if bumper_rules is not None:
        _bumpers(unit, rails, layout, bumper_rules, held, front_bolts)
        bolt = next(n.item for n in unit.nodes.values() if n.name.startswith("front_bumper_screw"))
        assert isinstance(bolt, Screw)
        heads = Washer(thread=BOLT).thickness + bolt.head_height
    unit.areas = layout.areas(held, heads)
    unit.notes += [
        "Rivet holes allow less error than a drill guide has: clamp the gusset or the pan on, and drill "
        "through its holes. Do the same for the holes of the battery tray.",
        "The holes for the swerve modules are 7/32 in. SDS's CAD file shows 0.201 in, but these screws go "
        "into threads, and a printed guide is not good enough for 0.201 in. Start all six screws of a "
        "module before you tighten any.",
        "Put the screws in the battery tray before the battery, because it covers their heads.",
    ]
    for area, a in unit.areas.items():
        unit.expose(f"area_{area}", pan["top"].shifted(*a.centre))
    return unit


def _module_reach() -> float:
    """How far a module reaches into the frame. Its motors reach further in than its plates do."""
    return component(MODULE).get("overall_width_plan_neo") + inch(0.1)


def _gusset_reach() -> float:
    return max(abs(p[1]) for p in Gusset(kind="T-Shape").outline)


def _smallest() -> tuple[float, float]:
    """The shortest and the narrowest frame that has room for four modules and the crossmembers."""
    narrowest = 2 * _module_reach() + inch(4)
    beside = component(MODULE).get("plate_leg_length") + _gusset_reach() + 1.0
    return max(narrowest, TUBE[0] + 2 * _gusset_reach() + 2 * beside), narrowest


class _Layout:
    """Where everything goes, checked before anything is made."""

    def __init__(
        self, length: float, width: float, rail_start: float, crossmembers: tuple[float, float] | None
    ) -> None:
        module = component(MODULE)
        self.length, self.width, self.rail_start = length, width, rail_start
        self.low, self.top = module.get("frame_tube_bottom_height"), module.get("frame_tube_top_height")
        self.plate = module.get("plate_leg_length")
        self.module = _module_reach()
        self.gusset_reach = _gusset_reach()
        apart = TUBE[0] + 2 * self.gusset_reach  # crossmembers any closer have overlapping gussets
        shortest, narrowest = _smallest()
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

    def areas(self, held: Area, heads: float) -> dict[str, Area]:
        """What is free. ``held`` is the place of the battery with its tray and strap.

        ``heads`` is how far the heads of the bumper screws stand out from the rails.
        """
        x0, x1 = self.bay()
        inner = self.width / 2 - TUBE[0] - heads
        y, half = held.centre[1], held.size[1] / 2
        out = {}
        for name, low, high in (("left", y + half, inner), ("right", -inner, y - half)):
            if high > low:
                out[name] = Area(((x0 + x1) / 2, (low + high) / 2), (x1 - x0, high - low))
        across = self.width - 2 * self.module
        for name, low, high in (
            ("front", self.cross[1] + TUBE[0] / 2, self.length / 2 - TUBE[0] - heads),
            ("back", -self.length / 2 + TUBE[0] + heads, self.cross[0] - TUBE[0] / 2),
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
        # SDS's CAD file has 0.201 in holes. A printed guide is not good enough for those: DECISIONS.md, 11.
        hole = replace(roomy_hole(frame_screw().thread), set_by="SDS (MK4i)")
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
    """The three screws of one side: up through the bottom plate and the tube, into the main plate.

    A stock #10 spacer round each screw fills the tube. All three are within reach of the tube's open end, so
    they go in just before the module does.
    """
    tube = rail.item
    assert isinstance(tube, RectTube)
    seat = module.item.interface(f"screw_{side}").spec
    assert isinstance(seat, HolePattern)
    screw, sleeve = frame_screw(), spacer(tube.height - 2 * tube.wall)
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
        filler = unit.add(sleeve, f"{module.name}_sleeve_{side}{i}")
        unit.on_shaft(filler["bore"], node["axis"], at=below + tube.wall)


def _crossmembers(unit: Assembly, rails: dict[str, Node], layout: _Layout, wall: float) -> dict[str, Node]:
    out = {}
    y, z = layout.width / 2 - TUBE[0], (layout.low + layout.top) / 2
    for name, x in zip(("back", "front"), layout.cross, strict=True):
        tube = RectTube(length=2 * y, width=TUBE[0], height=TUBE[1], wall=wall, name=f"{name} crossmember")
        node = out[name] = unit.add(tube, f"crossmember_{name}", at=Frame.looking((x, y, z), "+Z", "-Y"))
        unit.expose(f"crossmember_{name}_top", node["top"])
        for face in ("left", "right"):
            ahead = (unit.locate(node) @ tube.interface(face).frame).z_axis[0] > 0
            unit.expose(
                f"crossmember_{name}_{'inside' if ahead == (name == 'back') else 'outside'}", node[face]
            )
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
    x, y = layout.length / 2, layout.width / 2
    a, b, u, v = x - PAN_INSET, y - PAN_INSET, x - layout.module, y - layout.module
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
    # Polycarbonate cracks from a hole close to its edge, so the rivets are 1.5 mm inside the rail's middle.
    rail_x, rail_y = x - TUBE[0] / 2 - PAN_INSET, y - TUBE[0] / 2 - PAN_INSET
    for name, sign in (("front", 1), ("back", -1)):
        join(rails[name], [(sign * rail_x, t) for t in _spread(-(v - edge), v - edge)])
    for name, sign in (("left", 1), ("right", -1)):
        rail = rails[name].item
        assert isinstance(rail, RectTube)
        across = unit.locate(rails[name]) @ rail.faces()["top"]
        gussets = [across.point((h.x, h.y, 0))[0] for h in rail.holes if h.through == "wall"]
        places = [_beside(t, gussets, inch(0.5)) for t in _spread(-(u - edge), u - edge)]
        join(rails[name], [(t, sign * rail_y) for t in places])
    for name, at in zip(("back", "front"), layout.cross, strict=True):
        join(cross[name], [(at, t) for t in _spread(-(y - inch(1.75)), y - inch(1.75))])
    return pan


def _spread(low: float, high: float, most: float = inch(5)) -> list[float]:
    """Evenly spaced places from ``low`` to ``high``, no more than ``most`` apart."""
    n = max(1, -int(-(high - low) // most))
    return [low + (high - low) * i / n for i in range(n + 1)]


def _beside(place: float, taken: Sequence[float], apart: float) -> float:
    """The place, or the nearest one towards the middle that keeps ``apart`` from everything taken."""
    step = -math.copysign(apart, place)
    while near := [t for t in taken if abs(t - place) < apart - 1e-6]:
        place = (min(near) if step < 0 else max(near)) + step
    return place


# Battery and bumpers --------------------------------------------------------------------------------------


def _battery(unit: Assembly, pan: Node, layout: _Layout, battery: Battery, at: tuple[float, float]) -> Area:
    """Adds the tray, battery and strap. Returns the place they take up."""
    box = BatteryBox(battery=battery, name="battery tray")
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
    unit: SwerveDrivetrain, rails: dict[str, Node], layout: _Layout, rules: BumperRules, battery: Area,
    front: Sequence[float] | None,
) -> None:  # fmt: skip
    """Bolt the bumpers through the rails, clear of the motors, the crossmembers and the battery."""
    height = (layout.low + layout.top) / 2
    reach = layout.width / 2 - layout.module - BESIDE_BOLT
    front = [-reach, reach] if front is None else list(front)
    if wide := [y for y in front if abs(y) > reach + 0.01]:
        raise ValueError(
            f"a bumper bolt at Y = {to_inch(max(wide, key=abs)):.2f} in is too close to a module; keep "
            f"front_bolts within {to_inch(reach):.2f} in of the middle"
        )
    side = _side_bolt(layout, battery)
    pair = bumpers(
        length=layout.length, width=layout.width, rules=rules, front_bolts=front, side_bolts=[side],
        bolt_height=height,
    )  # fmt: skip
    node = unit.add(pair, "bumpers", at=Frame.identity())
    unit.bumper_screws = tuple(_bumper_screw(unit, rails, node, name) for name in pair.exposed)


def _bumper_screw(unit: Assembly, rails: dict[str, Node], bumper: Node, name: str) -> Vec3:
    """One screw from inside the frame into a tee nut, through a sleeve. Returns where its head is.

    The sleeve goes in through its own hole in the rail's inner wall and stops against the outer wall. The
    washer covers it, so the clamp force does not go through the hollow of the rail, and the sleeve cannot get
    lost in the tube while the bumpers are off.
    """
    mouth = unit.locate(bumper) @ bumper.item.interface(name).frame
    ways = {"front": (-1, 0, 0), "back": (1, 0, 0), "left": (0, -1, 0), "right": (0, 1, 0)}
    side = max(ways, key=lambda n: math.sumprod(ways[n], mouth.z_axis))
    rail, tube = rails[side], rails[side].item
    assert isinstance(tube, RectTube)
    x, y, off = (unit.locate(rail) @ tube.interface("right").frame).inverse().point(mouth.origin)
    sleeve = spacer(tube.width - tube.wall, BOLT)
    sleeve.name = f"Bumper screw sleeve, {to_inch(tube.width - tube.wall):.4g} in long"
    washer = Washer(thread=BOLT)
    held = bumper.item.interface(name).spec
    assert isinstance(held, HolePattern)
    assert held.hole.depth is not None
    grip = -off + washer.thickness
    screw = screw_for_thread(grip, held.hole.depth, thread=BOLT, bottom=held.hole.depth, reason="bumpers")
    screw.threadlocker = True

    middle = unit.locate(rail).point((x, 0, 0))
    why = "bumper bolt"
    tube.drill("right", x, y, Hole(sleeve.outside_diameter), through="wall", reason=f"sleeve for a {why}")
    # On the rail's outer face: the bolt's place along the rail, and half the rail's width from its middle.
    out = [m if abs(w) < 0.5 else c - w * tube.width / 2
           for m, c, w in zip(mouth.origin, middle, ways[side], strict=True)]  # fmt: skip
    outside = (out[0], out[1], mouth.origin[2])
    drill_at(unit, rail, "left", outside, thread(BOLT).hole("free"), why, "wall")

    label = f"{name.partition('_')[0]}_bumper_screw_{side}_{name.rpartition('_')[2]}"
    bolt = unit.add(screw, label, tags={"bumper"})
    seat = rail["right"].shifted(x, y)
    unit.mount(bolt["mount"], seat, gap=washer.thickness, contact="clear")
    unit.mount(bolt["mount"], bumper[name], gap=grip, contact="thread")
    under = unit.add(washer, f"{label}_washer", tags={"bumper"})
    unit.on_shaft(under["bore"], bolt["axis"], contact="clear")
    inner = unit.add(sleeve, f"{label}_sleeve")
    unit.on_shaft(inner["bore"], bolt["axis"], at=washer.thickness)
    unit.mount(inner["end"], rail["right"].shifted(x, y, tube.wall - tube.width))
    return unit.locate(bolt).origin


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
