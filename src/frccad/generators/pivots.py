"""An arm that swings on a fixed axle, turned by a chain and a sprocket bolted to the arm.

    from frccad.generators.pivots import pivot, plan_pivot_drive, stop_block

    drive = plan_pivot_drive(mass_kg=4, reach=300, travel_deg=95, seconds=0.6, motor_at=(-150, 40))
    turning = pivot(robot, arm, start=right["top"], end=left["bottom"],
                    arm_start="pivot_right", arm_end="pivot_left", joint=Joint("deploy", "revolute", 0, 95))
    drive.install(robot, turning, left["top"], cam=1)               # left["top"] looks away from the arm
    stop_block(robot, turning, angle=96, edge=(120, 30), facing=90)

The axle is 1/2 in hex, screwed to the two uprights through its tapped ends, so it does not turn. The arm has
a bearing in each side plate. The torque goes from the sprocket into the arm plate through six screws, so
neither the axle nor a hub carries it. ``cam`` adds a printed cam that sets how tight the chain is.

``start`` and ``end`` are the uprights. The axis runs from start to end, and a **positive angle turns
right-handed about it**: with start on the robot's right and end on its left, positive swings an arm that
points forward down. At zero the X axis of the arm's plate and that of the ``end`` upright point the same way.
"""

from __future__ import annotations

import math
from bisect import bisect_left
from collections.abc import Sequence
from dataclasses import dataclass, replace
from functools import partial
from typing import Literal

from frccad.core.assembly import Assembly, Joint, Node, Ref
from frccad.core.frames import Frame
from frccad.core.part import Part
from frccad.generators.cams import chain_cam
from frccad.generators.drives import (
    HEAD_ROOM,
    LIGHT,
    GearedDrive,
    advised,
    along_shaft,
    crossing,
    drillable,
    easier,
    flange_thickness,
    height_above,
    hex_spacer,
    no_link,
    peak_torque_nm,
    pick_together,
    works,
)
from frccad.generators.fastening import fasten, mount_and_fasten
from frccad.parts.bearings import half_hex_bearing
from frccad.parts.chain import Chain, chain_around
from frccad.parts.collars import HALF_HEX
from frccad.parts.fasteners import thread as thread_of
from frccad.parts.spacers import CrushBlock
from frccad.parts.stock import HexShaft, Plate, RectTube, TappedEnd
from frccad.select.gearbox import Move, NoGearboxError
from frccad.select.transmission import Availability, DriveChoice, DriveOption, select_drive
from frccad.units import inch

SPROCKET_GAP = inch(0.25)  # between the arm plate and the sprocket, so that the chain clears the plate
CHAIN_ROOM = 12.0  # mm from the sprocket's near face to the upright: its plate, screw heads, chain and air
# mm between an upright and the arm on the side without a sprocket. Nothing on the arm may stick out there: a
# 10-32 socket head on a washer is already 6.4 mm high.
SIDE_GAP = 6.0
PLAY = 0.5  # mm that the arm may slide along the axle; with none, the bearings bind
TAP_DEPTH = inch(0.75)
GEARBOX_EDGE = 36.0  # mm from a gearbox's shaft to the edge of a plate of its own: past its face screws
STOP_SCREWS = 18.0  # mm between the two screws of a stop block
USUAL_RATIO = 4.0  # of the chain: the smallest sprocket that carries much, and the largest that bolts on
SAME_RATIO, ANY_RATIO = 0.05, 9.0  # how far off a chain's ratio may be, as a share of the one wanted
CHAIN = "ansi.25-chain"
# mm: how much closer the gearbox stands to the axis when a cam takes up the slack. The cam then has nearly
# as far to go one way as the other. With less it soon hangs free of the chain, and with more a short chain
# has no room for it
NEARER = 3.0
WITH = "#25 chain with a bolt-on plate sprocket"

type Cam = Literal[-1, 0, 1]


@dataclass(frozen=True)
class Pivot:
    """What :func:`pivot` built. ``axle`` lies along the axis, from the start upright to the end one."""

    axle: Node
    start: Ref  # the start upright's inside face, at the axis
    arm: Node
    arm_start: Ref  # inside the arm: the outer face of its start plate, at the axis
    arm_end: Ref  # inside the arm: the outer face of its other plate, where the sprocket goes
    joint: Joint
    span: float  # between the uprights
    arm_from: float  # where the arm's outer faces lie along the axle
    arm_to: float


def pivot(
    assembly: Assembly,
    arm: Node,
    *,
    start: Ref,
    end: Ref,
    arm_start: str,
    arm_end: str,
    joint: Joint,
    start_gap: float = SIDE_GAP,
    axle_thread: str = "10-32",
    name: str = "pivot",
) -> Pivot:
    """Hang an arm between two uprights that are already placed.

    ``start`` is the point on the first upright's inside face where the axis goes, and ``end`` names the
    other's inside face. ``arm_start`` and ``arm_end`` are interfaces that the arm exposes: the outer faces of
    its two side plates, at the axis. The sprocket goes on the ``arm_end`` side, so leave more room there.

    ``start_gap`` is the room between the start upright and the arm. The 6 mm that it is without asking
    clear a bare plate only. Give 9 when a 10-32 socket head screw on a washer stands out of the arm there.
    """
    if joint.kind != "revolute":
        raise ValueError("a pivot needs a revolute joint")
    if not isinstance(arm.item, Assembly):
        raise TypeError(f"{arm.name} must be a subassembly with two side plates")
    outside = [plate_face(arm.item, n) for n in (arm_start, arm_end)]
    inside = [other_side(arm.item, ref) for ref in outside]
    width = width_at(arm.item, *outside)

    far = crossing(assembly, start, end)
    span = height_above(assembly, start, far)
    first, last = start_gap, start_gap + width
    least = uprights_apart(width, start_gap)
    if span < least - 0.05:
        raise ValueError(
            f"the uprights are {span:.1f} mm apart and the arm is {width:.1f} mm wide: they must be at least "
            f"{least:.1f} mm apart to leave room for the chain"
        )
    axle = dead_axle(assembly, start, far, thread=axle_thread, name=name)

    def put(part: Part, label: str, z: float, *, flip: bool = False) -> Node:
        node = assembly.add(part, f"{name}_{label}")
        assembly.on_shaft(node["bore"], axle["axis"], at=z, flip=flip)
        return node

    bearing, body = half_hex_bearing(), half_hex_bearing().width - flange_thickness()
    low, high = first + _across(outside[0]), last - _across(outside[1])  # inside faces: the flanges sit there
    near = put(bearing, "start_bearing", low - body)
    other = put(half_hex_bearing(), "end_bearing", high + body, flip=True)
    axle_spacers(assembly, axle, low, high, name=name)

    hole = bearing.housing_hole()
    for ref in inside:
        drillable(ref).drill(ref.name, *ref.local.origin[:2], hole, reason=f"{name} bearing")
    names = [f"{name}_seat_start", f"{name}_seat_end"]
    for label, ref in zip(names, inside, strict=True):
        arm.item.expose(label, ref)
    # The bearing at the end faces along the axis, so its joint turns right-handed about the axis.
    assembly.mount(arm[names[1]], other["mount"], joint=joint)
    assembly.mount(arm[names[0]], near["mount"])
    outside[1].node.tags |= {"load"}  # what the motor is meant to turn
    return Pivot(axle, start, arm, outside[0], outside[1], joint, span, first, last)


def dead_axle(assembly: Assembly, start: Ref, end: Ref, *, thread: str = "10-32", name: str) -> Node:
    """A 1/2 in hex axle between two plates, screwed to both through its tapped ends, so it does not turn."""
    tap = TappedEnd(thread, thread_of(thread).hole("tapped").diameter, TAP_DEPTH)
    span = height_above(assembly, start, end)
    axle = assembly.add(
        HexShaft(length=span, start_tap=tap, end_tap=tap, name=f"{name} axle"),
        f"{name}_axle",
        tags={"dead-axle"},
    )
    mount_and_fasten(assembly, axle["start_tap"], start, reason=f"{name} axle")
    assembly.mount(axle["end_tap"], end)
    fasten(assembly, axle["end_tap"], [end.node], reason=f"{name} axle")
    return axle


def axle_spacers(assembly: Assembly, axle: Node, low: float, high: float, *, name: str) -> None:
    """Three loose spacers that keep the arm in its place along a dead axle.

    ``low`` and ``high`` are where the inside faces of the arm's two plates lie. The bearings have their
    flanges there.
    """
    assert isinstance(axle.item, HexShaft)
    flange = flange_thickness()
    body = half_hex_bearing().width - flange
    for label, start, end in (
        ("start", 0.0, low - body),
        ("middle", low + flange, high - flange - PLAY),
        ("end", high + body, axle.item.length),
    ):
        node = assembly.add(hex_spacer(end - start), f"{name}_{label}_spacer")
        assembly.on_shaft(node["bore"], axle["axis"], at=start)


def uprights_apart(width: float, start_gap: float = SIDE_GAP) -> float:
    """The least room between the uprights for an arm ``width`` mm wide over its two plates."""
    return start_gap + width + SPROCKET_GAP + CHAIN_ROOM


def plate_face(arm: Assembly, name: str) -> Ref:
    """What an assembly exposes under a name, when it is the face of a plate."""
    if name not in arm.exposed:
        raise KeyError(
            f"{arm.name} does not expose {name!r}: arm.expose({name!r}, plate['top'].shifted(...))"
        )
    ref = arm.exposed[name]
    if not isinstance(ref.node.item, Plate) or ref.name not in ("top", "bottom"):
        raise TypeError(
            f"{name} of {arm.name} must be the top or bottom of a Plate, because a bearing goes in it"
        )
    return ref


def other_side(arm: Assembly, ref: Ref) -> Ref:
    """The same point on the plate's other face."""
    return crossing(arm, ref, ref.node[{"top": "bottom", "bottom": "top"}[ref.name]])


def width_at(arm: Assembly, start: Ref, end: Ref) -> float:
    """The arm's width at the axis, or a ValueError when its two faces do not share an axis."""
    a, b = (arm.locate(r.node) @ r.frame for r in (start, end))
    off, tilt = a.axis_offset(b)
    if off > 0.05 or tilt > 0.05:
        raise ValueError(f"{start} and {end} are not on one axis: {off:.2f} mm and {tilt:.2f} degrees apart")
    if a.inverse().point(b.origin)[2] > 0:
        raise ValueError(f"{start} and {end} face each other; give the outer faces of the arm's plates")
    return a.distance_to(b)


# Drive ----------------------------------------------------------------------------------------------------


@dataclass(frozen=True, kw_only=True)
class PivotDrive(GearedDrive):
    """A gearbox, a chain and a plate sprocket for a pivot. Coordinates are the axle's own."""

    def install(
        self, assembly: Assembly, turning: Pivot, plate: Ref, *, turn: float = 0.0, cam: Cam = 0,
        name: str = "arm_drive",
    ) -> None:  # fmt: skip
        """Bolt the sprocket to the arm, and the gearbox to the end upright.

        ``plate`` is the upright's outside face. When nothing may stick out there, give its inside face: the
        gearbox then stands inside, on a small plate held off the upright by posts, and the upright holds the
        far end of its shaft. That plate is where the arm's own plate swings, so keep the arm clear of it.

        ``cam`` adds a printed cam on the end upright that sets how tight the chain is. Drilled holes are
        never exact, so this team wants one on every chain. Give 1 when the arm's weight turns it towards
        positive angles, and -1 when towards negative: the cam then presses on the run that the weight leaves
        loose. The gearbox moves :data:`NEARER` mm closer for it. Without a cam the gearbox stands where the
        chain hangs a little slack, and only one printed guide for both shafts is good enough for it.
        """
        drive = self.closer() if cam else self.fixed()
        driven, arm = self.link.driven.part(), turning.arm.item
        assert isinstance(arm, Assembly)
        sprocket = arm.add(driven, f"{name}_sprocket")  # bolted to the arm, so it is part of the arm
        mount_and_fasten(
            arm, sprocket["mount"], turning.arm_end, gap=SPROCKET_GAP, crush="sleeve",
            reason=f"{name} sprocket",
        )  # fmt: skip
        arm.expose(f"{name}_teeth", sprocket["pitch"])

        axis, far_plate, upright = turning.axle["axis"], None, plate.node
        middle = turning.arm_to + SPROCKET_GAP + along_shaft(driven) / 2
        if _looks_back(assembly, axis, plate):
            spot, far_plate = crossing(assembly, axis, plate, *drive.motor_at), plate
            chain = middle - self.link.width / 2  # its side that looks at the gearbox's screws
            held = drive.plate_on_posts(
                assembly, axis, spot, gap=turning.span - chain + HEAD_ROOM, edge=GEARBOX_EDGE,
                name=f"{name}_plate",
            )  # fmt: skip
            plate = held["bottom"]
        first = drive.bolt_on(
            assembly, axis, plate, middle=abs(height_above(assembly, axis, plate) - middle), turn=turn,
            name=name, far_plate=far_plate,
        )  # fmt: skip
        drive.run_chain(  # carried by the gearbox's sprocket, which stays still when the arm swings
            assembly, axis, upright, first, turning.arm[f"{name}_teeth"], middle=middle, cam=cam,
            name=f"{name}_chain",
        )  # fmt: skip

    def closer(self) -> PivotDrive:
        """The same drive with its gearbox nearer to the axis than its chain needs, for a cam to take up."""
        share = 1 - NEARER / math.hypot(*self.motor_at)
        return replace(self, motor_at=(self.motor_at[0] * share, self.motor_at[1] * share))

    def fixed(self) -> PivotDrive:
        """The same drive with its gearbox where the chain needs no cam, when the holes are good enough."""
        return replace(self, motor_at=self.link.fixed_at(self.motor_at))

    def run_chain(
        self, assembly: Assembly, line: Ref, plate: Node, driver: Node, driven: Ref, *, middle: float,
        cam: Cam, name: str,
    ) -> None:  # fmt: skip
        """Run the chain, over a cam on ``plate`` when ``cam`` is 1 or -1: see ``install``.

        ``middle`` is where the middle of the chain is along ``line``, the driven axis.
        """
        assert self.link.loop_teeth is not None
        links, on, outside = self.link.loop_teeth, [driver, driven], []
        if cam:
            rim = chain_cam(
                assembly, Chain(component_id=CHAIN, links=links), line=line, plate=plate, driver=driver,
                driven=driven, middle=middle, side=cam, name=name,
            )  # fmt: skip
            on, outside = [driver, rim, driven], [rim]
        else:
            assembly.notes.append(
                f"{name}: nothing adjusts this chain, so it is only as tight as its holes are true. One "
                "printed guide has to drill the holes for both of its shafts: the job card says whether it "
                "can. Give cam=1 or cam=-1 for a printed cam that takes up the slack"
            )
        chain_around(assembly, CHAIN, links=links, on=on, outside=outside, name=name)


def _looks_back(assembly: Assembly, line: Ref, face: Ref) -> bool:
    """Whether a face looks towards the start of a line."""
    here, there = (assembly.locate(r.node) @ r.frame for r in (line, face))
    return here.inverse().direction(there.z_axis)[2] < 0


def plan_pivot_drive(
    *,
    mass_kg: float,
    reach: float,
    travel_deg: float,
    seconds: float,
    motor_at: tuple[float, float],
    ratio: float | None = None,
    inertia_kg_m2: float | None = None,
    motors: Sequence[str] | None = None,
    current_limit_a: float | None = None,
    availability: Availability | None = None,
) -> PivotDrive:
    """Choose a MAXPlanetary, a #25 chain and a sprocket, together, that swing an arm in a given time.

    ``reach`` is the distance in mm from the axis to the arm's centre of mass. Gravity is taken as if the arm
    were level all the way. ``motor_at`` is where the gearbox should go, measured from the axis in the axle's
    x and y; the result gives the exact place where a whole number of chain links runs tight, and ``install``
    puts the gearbox a little nearer. ``ratio`` is gearbox turns for each turn of the arm. Leave it out to try
    4 first, and then every other ratio that a bolt-on sprocket gives. ``current_limit_a`` is the most to use:
    the result has a lower limit when the chain, the gears or the shaft would not survive a jam at this one.

    With the robot off the arm falls, because REV does not allow its brake on arms. Let the arm rest on a hard
    stop, or carry its weight with a spring.
    """
    arm = Move.arm(
        mass_kg=mass_kg, reach=reach, travel_deg=travel_deg, seconds=seconds, inertia_kg_m2=inertia_kg_m2
    )
    job = _Swing(arm, motor_at, motors, current_limit_a, availability)
    wanted = USUAL_RATIO if ratio is None else ratio
    refused: dict[float, NoGearboxError] = {}
    for within in (SAME_RATIO, ANY_RATIO) if ratio is None else (SAME_RATIO,):
        for near in job.ratios(wanted, within):
            if near in refused:
                continue
            try:
                return job.drive(near)
            except NoGearboxError as problem:
                refused[near] = problem

    others = [] if ratio is None else [r for r in job.ratios(ratio, ANY_RATIO) if r not in refused]
    other = next((r for r in others if works(job.drive, r)), None)
    ways = [] if other is None else [f"ratio={other:.3f}"]
    if not refused:
        raise advised(no_link(*job.links(wanted, SAME_RATIO, LIGHT), WITH), ways + job.farther(wanted))
    nearest = max(refused, key=lambda r: near.closeness if (near := refused[r].nearest) else (False, 0))
    raise advised(refused[nearest], ways + easier(partial(job.eased, nearest), seconds, current_limit_a))


@dataclass(frozen=True)
class _Swing:
    """What a pivot's drive has to do."""

    arm: Move
    motor_at: tuple[float, float]
    motors: Sequence[str] | None
    current_limit_a: float | None
    availability: Availability | None

    def links(self, ratio: float, within: float, torque_nm: float) -> tuple[DriveChoice, list[DriveOption]]:
        """The chains with a sprocket that bolts to the arm, near a ratio."""
        found = select_drive(
            self.motor_at, (0.0, 0.0), ratio=ratio, ratio_tolerance=within, torque_nm=torque_nm,
            speed_rpm=2 * self.arm.travel_deg / 6 / self.arm.seconds * ratio,  # at its fastest moment
            kinds=["chain"], driver_bore=HALF_HEX, driven_bore="MAXSpline", availability=self.availability,
            driver_ok=lambda w: w.adapter is None, driven_ok=lambda w: "mount" in w.part().interfaces(),
            limit=2000,
        )  # fmt: skip
        return found, list(found.options)

    def ratios(self, wanted: float, within: float) -> list[float]:
        """Those whose chain fits between the gearbox and the axis, nearest first."""
        _, plates = self.links(wanted, within, LIGHT)
        return sorted({o.ratio for o in plates if not o.problems}, key=lambda r: abs(math.log(r / wanted)))

    def drive(self, ratio: float) -> PivotDrive:
        arm = self.arm
        felt = Move(
            arm.inertia_kg_m2 / ratio**2, arm.travel_deg * ratio, arm.seconds, arm.load_torque_nm / ratio
        )
        best, link = pick_together(
            partial(self.links, ratio, 1e-6), WITH, move=felt, use="arm", motors=self.motors,
            current_limit_a=self.current_limit_a,
        )  # fmt: skip
        (x, y), (dx, dy) = self.motor_at, link.new_driven
        return PivotDrive(
            gearbox=best, link=link, motor_at=(x - dx, y - dy), peak_torque_nm=peak_torque_nm(best)
        )

    def eased(self, ratio: float, seconds: float, share: float, current_limit_a: float | None) -> PivotDrive:
        """The drive for part of the load, for more time or at another current limit."""
        inertia, load = self.arm.inertia_kg_m2 * share, self.arm.load_torque_nm * share
        arm = replace(self.arm, inertia_kg_m2=inertia, load_torque_nm=load, seconds=seconds)
        return replace(self, arm=arm, current_limit_a=current_limit_a).drive(ratio)

    def farther(self, ratio: float) -> list[str]:
        """The nearest place, on the line from the axis through ``motor_at``, where a chain fits and works."""

        def place(steps: int) -> _Swing:
            x, y = self.motor_at
            return replace(self, motor_at=(round(x * 1.05**steps, 1), round(y * 1.05**steps, 1)))

        def there(steps: int) -> bool:
            job = place(steps)
            return any(works(job.drive, r) for r in job.ratios(ratio, SAME_RATIO))

        steps = bisect_left(range(41), True, key=there)
        return [f"motor_at={place(steps).motor_at}"] if steps <= 40 else []


# Hard stops -----------------------------------------------------------------------------------------------


def stop_block(
    assembly: Assembly,
    turning: Pivot,
    *,
    angle: float,
    edge: tuple[float, float],
    facing: float,
    on: Ref | None = None,
    size: tuple[float, float] = (40.0, 25.0),
    material: str = "PETG",
    name: str = "stop",
) -> Node:
    """A printed block, screwed to an upright, that the arm's plate or tube lands on at ``angle``.

    It stands on the start upright. Give the end upright's inside face as ``on`` when a chain runs along the
    arm on the start side, and keep it clear of the drive's chain there.

    ``edge`` is the point of the arm's edge that lands on the middle of the block, and ``facing`` the
    direction in degrees that this edge looks, out of the arm. Both are measured in the axle's x and y with
    the arm at zero. ``size`` is the block's length along the edge and its depth. Set ``angle`` a degree past
    the joint's limit, so that the software stops the arm before the block does.
    """
    out = math.radians(facing + angle)
    turned = Frame.identity().turned(angle).point((*edge, 0.0))
    x, y = turned[0] + size[1] / 2 * math.cos(out), turned[1] + size[1] / 2 * math.sin(out)
    axis = turning.axle["axis"]
    spot = crossing(assembly, axis, on or turning.start, x, y)
    height = turning.arm_from + _across(turning.arm_start)
    if on:
        height = turning.span - turning.arm_to + _across(turning.arm_end)
    block = assembly.add(
        CrushBlock(
            length=size[0], width=size[1], height=height,
            material=material, name=f"{name} block",
        ), name,
    )  # fmt: skip
    along = (assembly.locate(axis.node) @ axis.frame @ Frame.identity().turned(facing + angle - 90)).x_axis
    dx, dy, _ = (assembly.locate(spot.node) @ spot.frame).inverse().direction(along)
    middle, half = size[0] / 2, STOP_SCREWS / 2  # a block starts at x = 0
    assembly.mount(block["bottom"].shifted(x=middle), spot, turn=math.degrees(math.atan2(dy, dx)))
    screws = [(middle - half, 0.0), (middle + half, 0.0)]
    fasten(assembly, block["top"], [spot.node], points=screws, reason=f"{name} block")
    return block


def _across(face: Ref) -> float:
    """How thick a plate or tube is behind one of its faces."""
    part = face.node.item
    if isinstance(part, Plate):
        return part.thickness
    if isinstance(part, RectTube):
        return part.width if face.name in ("left", "right") else part.height
    raise TypeError(
        f"a stop block catches a Plate or a RectTube, and {face.node.name} is neither: put a plate on that "
        "side of the arm"
    )
