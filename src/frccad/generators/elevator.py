"""An elevator of nested 1x2 tube stages on REV bearing blocks, lifted by chain from one MAXPlanetary.

    from frccad.generators.elevator import elevator

    lift = elevator(robot, width=inch(20), travel=1200, carried_kg=5, seconds=1.3)
    robot.mount(gripper["back"], lift.carriage["front"], contact="clear")    # moves with the carriage

``stages=1`` slides the carriage straight in the fixed frame. ``stages=2`` puts a moving frame between them. A
second chain on that frame then lifts the carriage as far again as the frame itself has gone, so one joint
drives both: this is a cascade.

**Coordinates.** Each stage is an assembly of its own. X is forward, Y left, and z=0 the lower end of its
uprights. The tubes stand with their 2 in side fore and aft. The cross tubes are 1 in deep, so they leave half
an inch free behind them inside the frame, and the chains run in a layer behind that.

**Bearings.** Blocks at the top of the outer stage and at the bottom of the inner one, so they are furthest
apart when the elevator is down. ``OVERLAP`` is what is left between them at the top. The carriage never
leaves its frame, so it carries all of its own.

**Chain.** A chain pulls both ways and cannot go slack, unlike a single lifting rope. Its ends are pinned to a
plate on the stage it moves, with a turnbuckle to set the tension.

To build something else, use the pieces: :func:`stage`, :func:`bearing_blocks`, :func:`stop_pucks`,
:func:`rear_bar`, :func:`idler`, :func:`chain_loop`, :func:`chain_tab` and :func:`slide`.
"""

from __future__ import annotations

import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass, field, replace

from frccad.calc.elevator import Elevator, travel_time
from frccad.calc.elevator import Stage as Load
from frccad.calc.flywheel import Drive
from frccad.calc.motors import MotorCurve
from frccad.calc.shafts import PartLoad, ShaftDuty, declare
from frccad.core.assembly import Assembly, Joint, Node, Ref
from frccad.core.frames import Frame, Vec3
from frccad.core.interfaces import Bore, Shaft
from frccad.core.part import Part
from frccad.generators.drives import (
    HEAD_ROOM,
    GearedDrive,
    along_shaft,
    crossing,
    efficiency,
    flange_thickness,
    hex_spacer,
    peak_torque_nm,
    pick_link,
)
from frccad.generators.fastening import fasten
from frccad.parts.bearings import half_hex_bearing
from frccad.parts.chain import Chain, chain_around
from frccad.parts.collars import HALF_HEX
from frccad.parts.elevator import CHAIN, ChainTab, ConnectingLink, ElevatorBlock, LiftChain, StopPuck, Turnbuckle
from frccad.parts.fasteners import thread
from frccad.parts.gussets import TubePlug
from frccad.parts.spacers import CrushBlock
from frccad.parts.sprockets import Sprocket
from frccad.parts.stock import HexShaft, Plate, RectTube, TappedEnd
from frccad.select.gearbox import Move, select_gearbox
from frccad.select.transmission import Availability, select_drive
from frccad.units import inch

WIDE, DEEP = inch(1), inch(2)  # of the tube, seen from above: across the robot, and fore and aft
OVERLAP = inch(8)  # between bearing blocks at full height. Rule ELV-01 in docs/research/07
BLOCK_AT = inch(0.75)  # middle of a bearing block from the end of its upright
CROSS_AT = inch(2)  # middle of a cross tube from the end of the upright, to clear the block's screws
REST = 3.0  # mm between a stage and its lower stop, where the software stops it
PLAY = 0.4  # mm that an idler's shaft may slide
SPROCKET = "REV-21-2016"  # 16T, 1/2 in hex: the smallest that keeps #25 chain running smoothly
THICK = inch(0.25)
CHAIN_ROOM = THICK + HEAD_ROOM  # from the rear bar to the near side of the sprockets in front of it
REAR = inch(2.4)  # the rear bars' front face behind the middle of the tubes: clears the blocks behind them
PLATE_BELOW = 60.0  # mm of side plate below the middle of a rear bar
FROM_MIDDLE = 16.0  # mm from the robot's middle to the strands that lift, one on each side
NARROWEST = inch(14)


# Stages ---------------------------------------------------------------------------------------------------


class Stage(Assembly):
    """Two uprights with cross tubes between them. ``right`` and ``left`` are the uprights."""

    def __init__(self, name: str, *, outside: float, length: float) -> None:
        super().__init__(name)
        self.outside, self.length = outside, length
        self.right: Node
        self.left: Node

    @property
    def inside(self) -> float:
        """Between the uprights."""
        return self.outside - 2 * WIDE

    @property
    def uprights(self) -> tuple[tuple[Node, float], ...]:
        """Each upright, and which way along Y is outward from it."""
        return (self.right, -1.0), (self.left, 1.0)

    def face(self, node: Node | str, name: str, point: Vec3) -> Ref:
        """The spot on a part's face nearest to a point in this stage's coordinates."""
        part = self.nodes[node] if isinstance(node, str) else node
        x, y, _ = (self.locate(part) @ part[name].frame).inverse().point(point)
        return part[name].shifted(x, y)


def stage(
    name: str, *, outside: float, length: float, crosses: Mapping[str, float], number: str = ""
) -> Stage:
    """A frame of 1x2 tube. ``crosses`` names each cross tube and gives the height of its middle.

    Each cross tube has a tapped REV plug in both ends. Three screws hold each plug, through the upright.
    """
    frame = Stage(name, outside=outside, length=length)
    if frame.inside < inch(4):
        raise ValueError(f"{name} is {outside:.0f} mm wide outside, which leaves no room between its uprights")
    title = name.capitalize()
    upright = RectTube(length=length, name=f"{title} upright", part_id=number and f"{number}1")
    y = (outside - WIDE) / 2
    frame.right = frame.add(upright, "right", at=Frame.looking((0, -y, 0), "+X", "+Z"))
    frame.left = frame.add(upright, "left", at=Frame.looking((0, y, 0), "-X", "+Z"))
    tube = RectTube(length=frame.inside, name=f"{title} cross tube", part_id=number and f"{number}2")
    for i, (label, height) in enumerate(crosses.items()):
        if not DEEP / 2 <= height <= length - DEEP / 2:
            raise ValueError(f"cross tube {label!r} at {height:.0f} mm does not lie on the uprights")
        cross = tube if i == 0 else replace(tube, name=f"{title} {label} tube", part_id="", holes=[])
        node = frame.add(cross, label)
        ends = [frame.face(u, "right", (0, 0, height)) for u in (frame.right, frame.left)]
        _put(frame, node["start"], ends[0], x_to=(-1, 0, 0))
        _put(frame, node["end"], ends[1], x_to=(-1, 0, 0))
        _plugs(frame, node, frame.right, frame.left)
    frame.expose("foot", frame.right["start"].shifted(x=-y))
    return frame


def _plugs(frame: Stage, tube: Node, start: Node, end: Node) -> None:
    """A plug in each end of a cross tube, screwed to the tube and to what stands at that end."""
    assert isinstance(tube.item, RectTube)
    for which, side in (("start", start), ("end", end)):
        plug = frame.add(TubePlug.for_tube(tube.item), f"{tube.name}_{which}_plug")
        frame.mount(plug["flush"], tube[which])
        fasten(frame, plug["left"], [tube], only=[0, 2], head="button", reason="tube plug")
        fasten(frame, plug["mount"], [side], crush="sleeve", reason="cross tube")


def _put(
    assembly: Assembly, moving: Ref, onto: Ref, *, x_to: Vec3, gap: float = 0.0, joint: Joint | None = None
) -> None:
    """Mount a part with its interface's X axis pointing along ``x_to``, in the assembly's coordinates."""
    x, y, _ = (assembly.locate(onto.node) @ onto.frame).inverse().direction(x_to)
    assembly.mount(moving, onto, gap=gap, turn=math.degrees(math.atan2(y, x)), joint=joint)


def bearing_blocks(frame: Stage, at: float, *, inward: bool) -> None:
    """A pair of REV bearing blocks on each upright, reaching towards the next stage in or out."""
    block = ElevatorBlock()
    where = "inner" if inward else "outer"
    for upright, outward in frame.uprights:
        pair = []
        for face in ("top", "bottom"):  # front and back, or back and front: the tube is turned over
            node = frame.add(block, f"{upright.name}_{where}_block_{at:.0f}_{face}")
            spot = upright[face].shifted(x=at)
            _put(frame, node["mount"], spot, x_to=(0, outward if inward else -outward, 0))
            pair.append(node)
        for one, other in (pair, pair[::-1]):
            fasten(frame, one["clear"], [upright, other], crush="sleeve", reason="bearing blocks")


def stop_pucks(frame: Stage, at: float, *, inward: bool) -> None:
    """A stop puck on each upright, in the gap to the next stage. A puck of that stage lands on it."""
    for upright, _ in frame.uprights:
        puck = frame.add(StopPuck(), f"{upright.name}_stop")
        spot = upright["right" if inward else "left"].shifted(x=at)
        frame.mount(puck["start"], spot)
        fasten(
            frame, puck["end"], [upright], into="tapped", head_on=upright, crush="sleeve", reason="hard stop"
        )


def slide(assembly: Assembly, moving: Node, landing: Ref, *, joint: Joint, gap: float = REST) -> None:
    """Let a stage slide straight up from ``landing``, the top of a cross tube it comes to rest on.

    ``landing`` is an interface that the stage below exposes.
    """
    outer, inner = landing.node.item, moving.item
    if not isinstance(outer, Stage) or not isinstance(inner, Stage):
        raise TypeError("slide joins two stages made with stage()")
    gap_beside = (outer.inside - inner.outside) / 2
    if abs(gap_beside - ElevatorBlock.gap()) > 0.05:
        raise ValueError(
            f"{inner.name} is {inner.outside:.1f} mm wide and fits {outer.name} with {gap_beside:.2f} mm on "
            f"each side; the bearing blocks need {ElevatorBlock.gap():.2f} mm, so make it "
            f"{outer.inside - 2 * ElevatorBlock.gap():.1f} mm wide"
        )
    same_way = assembly.locate(landing.node).direction(moving["foot"].frame.x_axis)
    _put(assembly, moving["foot"], landing, x_to=same_way, gap=gap, joint=joint)


# The fixed frame's back -----------------------------------------------------------------------------------


def rear_bar(frame: Stage, name: str, at: float) -> Node:
    """A cross tube behind the uprights, between two side plates, so that everything can pass in front."""
    deep = REAR + WIDE + DEEP / 2
    tall = DEEP / 2 + PLATE_BELOW
    middle: Vec3 = (DEEP / 2 - deep / 2, 0, at + DEEP / 2 - tall / 2)
    known = frame.nodes.get("low_bar_right_plate")
    plate = known.item if known else Plate(
        thickness=THICK, size=(deep, tall), material="6061-T6", name=f"{frame.name.capitalize()} side plate"
    )  # fmt: skip
    plates = []
    for (upright, _), face, outer in zip(frame.uprights, ("bottom", "top"), ("top", "bottom"), strict=True):
        node = frame.add(plate, f"{name}_{upright.name}_plate")
        _put(frame, node[face], frame.face(upright, "left", middle), x_to=(1, 0, 0))
        mirror = 1 if outer == "top" else -1
        points = [
            (x - middle[0], mirror * (at - down - middle[2])) for x in (-inch(0.5), inch(0.5)) for down in (15, 50)
        ]
        fasten(
            frame, node[outer], [upright], points=points, head_on=upright, crush="sleeve", reason="side plate"
        )
        plates.append((node, face))
    spots = [frame.face(n, f, (-REAR - WIDE / 2, 0, at)) for n, f in plates]
    bar = frame.add(RectTube(length=frame.outside, name=f"{frame.name.capitalize()} {name} tube"), name)
    _put(frame, bar["start"], spots[0], x_to=(-1, 0, 0))
    _put(frame, bar["end"], spots[1], x_to=(-1, 0, 0))
    _plugs(frame, bar, plates[0][0], plates[1][0])
    return bar


# Chain ----------------------------------------------------------------------------------------------------


def idler(frame: Stage, tube: Node, face: str, y: float, *, out: float, name: str, tags: set[str]) -> Node:
    """A sprocket on a short hex shaft that runs in two bearings, one in each wall of a cross tube.

    ``out`` is the distance from the tube's face to the middle of the teeth. Returns the sprocket.
    """
    x, _, height = frame.locate(tube).point((0, 0, 0))
    near = frame.face(tube, face, (x, y, height))
    far = crossing(frame, near, tube["right" if face == "left" else "left"])
    bearing, flange = half_hex_bearing(), flange_thickness()
    assert isinstance(tube.item, RectTube)
    tube.item.drill(face, *near.local.origin[:2], bearing.housing_hole(), reason=f"{name} bearing")

    def add(part: Part, label: str, tagged: set[str] | None = None) -> Node:
        return frame.add(part, f"{name}_{label}", tags=tagged)

    behind = add(bearing, "far_bearing")
    frame.mount(behind["mount"], far)
    before = add(half_hex_bearing(), "near_bearing")
    frame.mount(before["mount"], near)
    wheel = Sprocket(component_id="rev.25-sprocket", part_number=SPROCKET)
    start = 2 * flange + tube.item.width  # along the shaft, which starts level with the far bearing
    space = out - flange - along_shaft(wheel) / 2
    end = start + space + along_shaft(wheel) + PLAY
    tap = TappedEnd("10-32", thread("10-32").hole("tapped").diameter, inch(0.75))
    shaft = add(HexShaft(length=end, start_tap=tap, end_tap=tap, name=f"{name} shaft".capitalize()), "shaft")
    frame.on_shaft(shaft["axis"], behind["bore"], at=bearing.width, flip=True)
    frame.on_shaft(before["bore"], shaft["axis"], at=start - bearing.width)
    spacer = add(hex_spacer(space), "spacer")
    frame.on_shaft(spacer["bore"], shaft["axis"], at=start)
    node = add(wheel, "sprocket", tags)
    frame.on_shaft(node["bore"], shaft["axis"], at=start + space)
    for which in ("start_tap", "end_tap"):
        fasten(frame, shaft[which], [], head="shaft_end", reason=f"{name} shaft")
    return node


def chain_loop(frame: Stage, links: int, on: Sequence[Node], name: str) -> Node:
    """A chain round two sprockets, with an interface for each straight run."""
    node = chain_around(frame, CHAIN, links=links, on=on, name=name)
    assert isinstance(node.item, Chain)
    node.item = LiftChain(component_id=CHAIN, links=links, wheels=node.item.wheels)
    return node


def chain_tab(
    frame: Stage, tube: Node, face: str, y: float, *, out: float, name: str, turnbuckle: int = 0
) -> list[str]:
    """A plate that takes both ends of a chain, held off a cross tube by a printed block.

    ``out`` is the distance from the tube's face to the middle of the chain. ``turnbuckle`` is 1 to put one
    above the plate, -1 for below and 0 for none. Returns the interfaces that ride on the chain.
    """
    tab, tall = ChainTab(name="Chain tab"), DEEP
    x, _, height = frame.locate(tube).point((0, 0, 0))
    spot = frame.face(tube, face, (x, y, height))
    up: Vec3 = (0, 0, 1)
    outward = (frame.locate(tube) @ spot.frame).z_axis
    block = frame.add(
        CrushBlock(
            length=tall, width=inch(1), height=round(out - tab.thickness / 2, 3), name=f"Tab block {out:.0f} mm"
        ), f"{name}_block",
    )  # fmt: skip
    _put(frame, block["bottom"].shifted(x=tall / 2), spot, x_to=up)
    plate = frame.add(tab, f"{name}_tab")
    side = tuple(up[i - 2] * outward[i - 1] - up[i - 1] * outward[i - 2] for i in range(3))  # up x outward
    _put(frame, plate["bottom"], block["top"].shifted(x=tall / 2), x_to=side)
    points = [(0.0, -inch(0.5)), (0.0, inch(0.5))]
    fasten(frame, plate["top"], [block, tube], points=points, crush="sleeve", reason="chain tab")

    riders = [plate]
    for label, way in (("low", -1), ("high", 1)):
        along: Vec3 = (0, 0, way)
        link = frame.add(ConnectingLink(), f"{name}_{label}_link")
        _on_pin(frame, link["pin"], plate[f"{label}_pin"], x_to=along)
        riders.append(link)
        if way == turnbuckle:
            near, far = ("low_pin", "high_pin") if way > 0 else ("high_pin", "low_pin")
            turn = frame.add(Turnbuckle(), f"{name}_turnbuckle")
            _on_pin(frame, turn[near], link["far_pin"], x_to=up)
            last = frame.add(ConnectingLink(), f"{name}_end_link")
            _on_pin(frame, last["pin"], turn[far], x_to=along)
            riders += [turn, last]
    for node in riders:
        frame.expose(node.name, node["links"])
    return [node.name for node in riders]


def _on_pin(frame: Stage, moving: Ref, onto: Ref, *, x_to: Vec3) -> None:
    """Put a pin in a hole, or a hole on a pin, middle to middle, with its X axis pointing along ``x_to``."""
    here, there = moving.interface.spec, onto.interface.spec
    assert isinstance(here, (Bore, Shaft))
    assert isinstance(there, (Bore, Shaft))
    x, y, _ = (frame.locate(onto.node) @ onto.frame).inverse().direction(x_to)
    frame.on_shaft(moving, onto, at=(there.length - here.length) / 2, turn=math.degrees(math.atan2(y, x)))


def ride(assembly: Assembly, stage_node: Node, riders: Sequence[str], strand: Ref) -> None:
    """Claim that a tab and all that goes with it lies on a strand, at every height."""
    line = assembly.locate(strand.node) @ strand.frame
    for name in riders:
        rider = stage_node[name]
        at = line.inverse().point((assembly.locate(rider.node) @ rider.frame).origin)[2]
        assembly.on_shaft(rider, strand, at=at, contact="mesh", note="takes the place of some links")


# Everything together --------------------------------------------------------------------------------------


@dataclass(frozen=True)
class LiftDrive(GearedDrive):
    """The gearbox and chain of an elevator. ``motor_at`` is measured from the idler at the top."""


@dataclass(frozen=True)
class Lift:
    """What :func:`elevator` built. ``joint`` moves everything, from 0 to ``joint.upper``."""

    fixed: Node
    stages: tuple[Node, ...]  # the moving ones, from the lowest up; the last is the carriage
    joint: Joint
    travel: float  # of the carriage
    drive: LiftDrive
    model: Elevator  # for frccad.calc.elevator
    notes: tuple[str, ...] = ()

    @property
    def carriage(self) -> Node:
        return self.stages[-1]

    def motion(self) -> Drive:
        """The motor and gearbox, for ``lift`` and ``travel_time`` of :mod:`frccad.calc.elevator`."""
        box = self.drive.gearbox
        return Drive(
            MotorCurve.from_catalog(box.gearbox.motor), ratio=box.gearbox.ratio,
            efficiency=efficiency(box), current_limit_a=box.current_limit_a,
        )  # fmt: skip

    @property
    def seconds(self) -> float:
        """The least time from the bottom to a stop at the top, at the current limit throughout."""
        return travel_time(self.model, self.motion()).seconds


def elevator(
    assembly: Assembly,
    *,
    width: float,
    travel: float,
    carried_kg: float,
    seconds: float,
    stages: int = 2,
    motors: Sequence[str] | None = None,
    current_limit_a: float | None = None,
    hold_unpowered: bool = False,
    availability: Availability | None = None,
    at: Frame | None = None,
    name: str = "elevator",
) -> Lift:
    """Build a whole elevator into ``assembly``: frame, moving stages, bearings, stops, chains and drive.

    ``width`` is over the outside of the fixed uprights and ``travel`` how far the carriage rises.
    ``carried_kg`` is everything that will be bolted to the carriage, with the game piece; the weight of the
    moving frames is worked out from their parts. ``seconds`` is the time wanted for the whole travel.
    ``at`` is where the lower end of the fixed uprights stands. ``hold_unpowered`` adds a brake to the gearbox.
    """
    if stages not in (1, 2):
        raise ValueError("this builds 1 or 2 moving stages; for more, put the pieces together yourself")
    if width < NARROWEST:
        raise ValueError(f"width={width:.0f} mm is too narrow for both chains: use {NARROWEST:.0f} mm or more")
    if travel <= 0 or carried_kg <= 0:
        raise ValueError("travel and carried_kg must be more than zero")
    made = _Layout(width=width, travel=travel, stages=stages)
    fixed, moving = made.fixed_frame(), made.moving_stages()
    weights = [_mass_kg(m) for m in moving]
    weights[-1] += carried_kg
    model = Elevator(
        stages=tuple(Load(m, made.each) for m in weights), rigging="cascade",
        drum_diameter=made.wheel.pitch_diameter, pulls_down=True,
    )  # fmt: skip
    drive = _drive(made, fixed, model, seconds, motors, current_limit_a, hold_unpowered, availability)

    base = assembly.add(fixed, f"{name}_fixed", at=at)
    top = Joint(name, "prismatic", 0.0, made.each)
    nodes, below, joint = [], base, top
    for i, item in enumerate(moving):
        node = assembly.add(item, f"{name}_{item.name}")
        slide(assembly, node, below["landing"], joint=joint, gap=REST + i)
        nodes.append(node)
        below, joint = node, replace(top, name=f"{name}_carriage", follows=name)
    ride(assembly, nodes[0], made.riders["drive"], base["drive_chain_up"])
    if stages == 2:
        ride(assembly, nodes[1], made.riders["carriage"], nodes[0]["cascade_chain_up"])
        ride(assembly, base, made.riders["anchor"], nodes[0]["cascade_chain_down"])
    return Lift(base, tuple(nodes), top, travel, drive, model)


@dataclass
class _Layout:
    """Where everything goes. Heights are in each stage's own coordinates."""

    width: float
    travel: float
    stages: int
    wheel: Sprocket = field(
        default_factory=lambda: Sprocket(component_id="rev.25-sprocket", part_number=SPROCKET)
    )
    riders: dict[str, list[str]] = field(default_factory=dict)

    @property
    def each(self) -> float:
        """Travel of each stage against the one below it."""
        return self.travel / self.stages

    @property
    def out(self) -> float:
        """From a cross tube, or a rear bar, to the middle of the sprockets it carries."""
        return CHAIN_ROOM + along_shaft(self.wheel) / 2

    @property
    def far_out(self) -> float:
        """From a tube to the chain whose sprockets are on the tube that faces it."""
        return REAR - WIDE / 2 - self.out

    @property
    def radius(self) -> float:
        return self.wheel.pitch_diameter / 2

    @property
    def loop(self) -> float:
        """The middle of each chain loop, to the left of the robot's middle for the drive's."""
        return FROM_MIDDLE + self.radius

    @property
    def carriage_length(self) -> float:
        return OVERLAP + 2 * BLOCK_AT

    @property
    def rest(self) -> float:
        """Height of the lowest moving stage above the fixed uprights' lower end, when down."""
        return DEEP + REST

    @property
    def fixed_length(self) -> float:
        return self.rest + self.each + OVERLAP + 2 * BLOCK_AT

    def fixed_frame(self) -> Stage:
        frame = stage(
            "fixed", outside=self.width, length=self.fixed_length, crosses={"base": DEEP / 2}, number="ELV-1"
        )
        frame.expose("landing", frame.nodes["base"]["top"].shifted(x=frame.inside / 2))
        if self.stages > 1:
            bearing_blocks(frame, frame.length - BLOCK_AT, inward=True)
        stop_pucks(frame, self.rest + self.each + REST + PUCK_AT + StopPuck().diameter, inward=True)
        rear_bar(frame, "low_bar", LOW_BAR)
        high = rear_bar(frame, "high_bar", frame.length - DEEP / 2)
        idler(
            frame, high, "right", self.loop, out=self.out, name="drive_idler", tags={"load"}
        )  # the checks follow torque only through what turns, so the far sprocket stands for the load
        if self.stages > 1:
            self.riders["anchor"] = chain_tab(
                frame, high, "right", -self.loop - self.radius, out=self.far_out, name="anchor", turnbuckle=-1
            )
        return frame

    def moving_stages(self) -> list[Stage]:
        """From the lowest up. The first is pulled by the drive's chain."""
        long = self.carriage_length
        carriage = stage(
            "carriage", outside=self.width - self.stages * 2 * (WIDE + ElevatorBlock.gap()), length=long,
            crosses={"bottom": CROSS_AT, "top": long - CROSS_AT}, number="ELV-3",
        )  # fmt: skip
        for height in (BLOCK_AT, long - BLOCK_AT):
            bearing_blocks(carriage, height, inward=False)
        for label in ("bottom", "top"):
            tube = carriage.nodes[label]
            carriage.expose(f"{label}_front", tube["right"].shifted(x=carriage.inside / 2))
        out = [carriage]
        if self.stages > 1:
            self.riders["carriage"] = chain_tab(
                carriage, carriage.nodes["bottom"], "left", -FROM_MIDDLE, out=self.out, name="lift"
            )
            out = [self._middle_stage(), carriage]
        first = out[0]
        stop_pucks(first, PUCK_AT, inward=False)
        self.riders["drive"] = chain_tab(
            first, first.nodes["bottom"], "left", FROM_MIDDLE, out=self.far_out, name="drive", turnbuckle=1
        )
        return out

    def _middle_stage(self) -> Stage:
        landing = CROSS_AT + DEEP / 2
        length = landing + self.carriage_length + self.each + 3 * REST + 1 + DEEP
        pitch = self.wheel.pitch
        links = math.ceil((length - DEEP / 2 - CROSS_AT) / pitch)  # between the sprockets
        length = links * pitch + DEEP / 2 + CROSS_AT
        frame = stage(
            "stage", outside=self.width - 2 * (WIDE + ElevatorBlock.gap()), length=length,
            crosses={"bottom": CROSS_AT, "top": length - DEEP / 2}, number="ELV-2",
        )  # fmt: skip
        low, high = frame.nodes["bottom"], frame.nodes["top"]
        frame.expose("landing", low["top"].shifted(x=frame.inside / 2))
        bearing_blocks(frame, BLOCK_AT, inward=False)
        on = [
            idler(frame, tube, "left", -self.loop, out=self.out, name=f"{which}_idler", tags={"idle"})
            for which, tube in (("low", low), ("high", high))
        ]
        chain = chain_loop(frame, 2 * links + self.wheel.count, on, "cascade_chain")
        _name_strands(frame, chain, "cascade_chain", -FROM_MIDDLE)
        return frame


PUCK_AT = CROSS_AT + inch(0.5) + 20.5  # above the screws of the lowest cross tube
LOW_BAR = PLATE_BELOW + 45.0  # its side plates end just above the screws of the fixed base tube
GEARBOX_AT = 45.0  # height of the gearbox's shaft: below the lowest place of the drive's chain tab


def _name_strands(frame: Stage, chain: Node, name: str, lifts_at: float) -> None:
    """Expose the straight runs of a chain: ``_up`` is the one at ``lifts_at`` across the robot."""
    strands = [chain["strand1"], chain["strand2"]]
    strands.sort(key=lambda s: abs((frame.locate(chain) @ s.frame).origin[1] - lifts_at))
    frame.expose(f"{name}_up", strands[0])
    frame.expose(f"{name}_down", strands[1])


def _mass_kg(frame: Stage) -> float:
    """Weight of a stage. Parts whose weight nobody gives, such as single chain links, count as nothing."""
    return sum(p.part.mass_properties().mass.value or 0.0 for p in frame.parts())


def _drive(
    made: _Layout, fixed: Stage, model: Elevator, seconds: float, motors: Sequence[str] | None,
    current_limit_a: float | None, hold_unpowered: bool, availability: Availability | None,
) -> LiftDrive:  # fmt: skip
    """Choose the gearbox and the chain, and build them onto the fixed frame."""
    felt, r = model.phases()[0], made.radius / 1000
    move = Move(
        inertia_kg_m2=felt.rope_mass_kg * r**2, travel_deg=math.degrees(made.each / 1000 / r),
        seconds=seconds, load_torque_nm=felt.rope_force_n * r,
    )  # fmt: skip
    best = select_gearbox(
        move=move, use="elevator", motors=motors, current_limit_a=current_limit_a,
        hold_unpowered=hold_unpowered,
    ).best  # fmt: skip
    axis = fixed.nodes["drive_idler_shaft"]["axis"]
    line = fixed.locate(axis.node) @ axis.frame
    x, y, _ = line.inverse().point((0, made.loop, GEARBOX_AT))
    peak = peak_torque_nm(best)
    links = select_drive(
        (x, y), (0.0, 0.0), ratio=1.0, torque_nm=peak, speed_rpm=2 * move.travel_deg / 6 / seconds,
        kinds=["chain"], driver_bore=HALF_HEX, driven_bore=HALF_HEX, availability=availability, limit=2000,
    )  # fmt: skip
    same = [
        o for o in links.options
        if all(w.adapter is None and w.part().key == made.wheel.key for w in (o.driver, o.driven))
    ]  # fmt: skip
    link = pick_link(links, same, f"#25 chain on two {SPROCKET} sprockets")
    dx, dy = link.new_driven
    drive = LiftDrive(gearbox=best, link=link, motor_at=(x - dx, y - dy), peak_torque_nm=peak)

    z = line.point((*drive.motor_at, 0.0))[2]
    bar, low = fixed.nodes["low_bar"], z - GEAR_PLATE[1]
    tall = LOW_BAR + DEEP / 2 - low
    plate = fixed.add(
        Plate(thickness=THICK, size=(GEAR_PLATE[0], tall), name="Gearbox plate", part_id="ELV-14"),
        "gearbox_plate",
    )
    middle = (low + tall / 2 - LOW_BAR, LOW_BAR)
    spot = fixed.face(bar, "right", (0, made.loop, LOW_BAR + middle[0]))
    _put(fixed, plate["bottom"], spot, x_to=(0, 1, 0))
    points = [(i * 45.0, j * inch(0.5) - middle[0]) for i in (-1, 1) for j in (-1, 1)]
    fasten(fixed, plate["top"], [bar], points=points, crush="sleeve", reason="gearbox plate")
    first = drive.bolt_on(fixed, axis, plate["bottom"], middle=made.out, turn=0.0, name="drive")
    assert link.loop_teeth is not None
    chain = chain_loop(fixed, link.loop_teeth, [first, fixed.nodes["drive_idler_sprocket"]], "drive_chain")
    _name_strands(fixed, chain, "drive_chain", FROM_MIDDLE)
    return drive


GEAR_PLATE = (125.0, 60.0)  # mm: its width, and how far it goes below the gearbox's shaft
