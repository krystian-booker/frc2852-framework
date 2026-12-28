"""A claw that stays level while its arm swings, without a motor of its own. Teams call it a virtual four-bar.

    from frccad.generators.level import ears_apart, keep_level, level_gap, level_length

    LONG = level_length(inch(20))        # from pivot to wrist: the nearest that a chain of whole links fits
    # The uprights stand uprights_apart(width, level_gap()) apart, and the claw's ears ears_apart(width)
    turning = pivot(robot, arm, start=right["top"], end=left["bottom"], arm_start="pivot_right",
                    arm_end="pivot_left", joint=Joint("swing", "revolute", -60, 40), start_gap=level_gap())
    drive.install(robot, turning, left["top"])
    keep_level(robot, turning, robot.add(claw, "claw"), arm_faces=("wrist_right", "wrist_left"),
               ears=("ear_right", "ear_left"), mass_kg=3, reach=120)

A sprocket is bolted to the start upright round the arm's axle, and never turns. An equal one is bolted to the
claw. The chain between them goes round with the arm, so the claw turns back exactly as far as the arm turns.

**Teeth.** Neither sprocket can turn to let the chain fit, so whole links have to go from the teeth of the one
to the teeth of the other. That is why only some lengths of arm work, and why the holes of the fixed sprocket
are turned a little when the claw's X axis is not in line with the arm's. ``power.chain-teeth`` checks it.

**From the start upright inwards:** the chain with its two sprockets, the claw's start ear, the arm. The drive
of :func:`~frccad.generators.pivots.plan_pivot_drive` is on the other side of the arm. The chain sweeps the
whole start side, so put the hard stops on the other upright: ``stop_block(..., on=left["bottom"])``.

**Adjuster.** Drilled holes are never exact and a chain gets longer as it wears in. No sprocket here turns
all the way round, so the chain is one piece with a turnbuckle between its ends. It sits in the run that the
claw's weight does not pull.

A claw that stays level loads the arm as if all of its mass were on the wrist's axis. Count it there when you
work out ``reach`` for the drive.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np

from frccad.catalog.registry import component
from frccad.core.assembly import Assembly, Joint, Node, Ref
from frccad.core.frames import Frame, Vec3
from frccad.core.interfaces import Bore
from frccad.generators.drives import along_shaft, crossing, drillable, flange_thickness, height_above
from frccad.generators.elevator import on_pin
from frccad.generators.fastening import mount_and_fasten
from frccad.generators.pivots import (
    CHAIN_ROOM,
    SIDE_GAP,
    SPROCKET_GAP,
    Pivot,
    axle_spacers,
    dead_axle,
    other_side,
    plate_face,
    width_at,
)
from frccad.parts.bearings import half_hex_bearing
from frccad.parts.chain import Chain, chain_around
from frccad.parts.elevator import ConnectingLink, LiftChain, Turnbuckle
from frccad.parts.sprockets import Sprocket
from frccad.parts.stock import Plate
from frccad.units import STANDARD_GRAVITY, inch

CHAIN = "ansi.25-chain"
EAR_GAP = 9.0  # mm between the arm and the claw's start ear: the heads of the sprocket's screws stand there
TEETH = 48  # of both sprockets: the smallest from REV that bolts to a plate
TURNBUCKLE = 9  # links that the turnbuckle replaces: see LevelBuckle
SPLICE = TURNBUCKLE + 2  # links that it replaces together with its two connecting links


@dataclass(eq=False, kw_only=True)
class LevelBuckle(Turnbuckle):
    """REV's turnbuckle, set to an odd number of links.

    The loop has an even number, so both cut ends of the chain are then inner links, as the connecting links
    need. Of the two odd numbers in its range, this one leaves it more room to get shorter as the chain wears.
    """

    @property
    def span(self) -> float:
        return TURNBUCKLE * component(CHAIN).get("pitch")


def level_length(about: float) -> float:
    """The distance from pivot to wrist nearest to ``about`` that a level chain fits: whole links, in mm.

    Every quarter inch there is one. In between, the claw would hang up to half a tooth off level.
    """
    pitch = component(CHAIN).get("pitch")
    return max(1, round(about / pitch)) * pitch


def level_gap(ear: float = inch(0.25)) -> float:
    """The ``start_gap`` that :func:`~frccad.generators.pivots.pivot` needs, for an ear this thick."""
    return EAR_GAP + ear + SPROCKET_GAP + CHAIN_ROOM


def ears_apart(width: float) -> float:
    """The room between the claw's ears, for an arm ``width`` mm wide over its two plates."""
    return EAR_GAP + width + SIDE_GAP


def keep_level(
    assembly: Assembly,
    turning: Pivot,
    claw: Node,
    *,
    arm_faces: tuple[str, str],
    ears: tuple[str, str],
    mass_kg: float,
    reach: float,
    teeth: int = TEETH,
    name: str = "level",
) -> Node:
    """Hang a claw on the end of an arm and run the chain that keeps it level. Returns the chain's node.

    ``claw`` is a subassembly with two side plates, its ears, that is not placed yet. In each pair of names,
    the one on the side of the start upright comes first. ``arm_faces`` are what the arm exposes at the
    wrist's axis: the outer faces of its two plates. ``ears`` are what the claw exposes there: the inside
    faces of its ears. With the arm at zero, the X axes of the ears and of the arm's plates point the same
    way. The claw's joint is called ``name`` and follows the arm's.

    ``mass_kg`` is the claw with what it holds. ``reach`` is how far in mm its centre of mass is from the
    wrist along the ears' X, and minus when it is on the other side. The assembly's Z axis has to point up.
    """
    arm, item = turning.arm, claw.item
    if not isinstance(item, Assembly) or claw.is_placed:
        raise TypeError(f"{claw.name} must be a subassembly with two ears that is not placed yet")
    assert isinstance(arm.item, Assembly)
    wrist = [plate_face(arm.item, n) for n in arm_faces]
    inside = [plate_face(item, n) for n in ears]
    ear = inside[0].node
    assert isinstance(ear.item, Plate)
    sprocket = Sprocket(component_id="rev.25-sprocket", teeth=teeth, bore="MAXSpline plate")
    off = turning.arm_from - level_gap(ear.item.thickness) + CHAIN_ROOM - along_shaft(sprocket)
    if turning.arm_from < level_gap(ear.item.thickness) - 0.05:
        raise ValueError(
            f"the arm is {turning.arm_from:.1f} mm from the start upright, and the chain with the claw's ear "
            f"needs {level_gap(ear.item.thickness):.1f}: give pivot() start_gap=level_gap(...)"
        )
    here, there = (_place(arm.item, ref) for ref in (turning.arm_start, wrist[0]))
    _check_length(math.dist(here.origin, there.origin))
    pull = _check_pull(sprocket, mass_kg, reach)

    _hang(assembly, turning, claw, wrist, inside, name)
    fixed = assembly.add(sprocket, f"{name}_fixed_sprocket")
    turned = item.add(sprocket, f"{name}_sprocket")
    forward = (assembly.locate(claw) @ _place(item, inside[0])).x_axis
    # Both sprockets have the same teeth over the same holes, so whole links fit when they stand the same way.
    # Where only some of the six ways to bolt one on are right, the note says to keep them parallel.
    right = math.gcd(teeth, 6)
    twist = _twist(_place(assembly, turning.start), forward, 360 / (teeth if right == 6 else right))
    for owner, node, face, gap, turn in (
        (assembly, fixed, turning.start, off, twist),
        (item, turned, other_side(item, inside[0]), SPROCKET_GAP, 0.0),
    ):
        mount_and_fasten(
            owner, node["mount"], face, gap=gap, turn=turn, crush="sleeve", head_on=face.node,
            reason=f"{name} sprocket",
        )  # fmt: skip
    item.expose(f"{name}_teeth", turned["pitch"])

    links = 2 * round(math.dist(here.origin, there.origin) / sprocket.pitch) + teeth
    chain = chain_around(
        assembly, CHAIN, links=links, on=[fixed, claw[f"{name}_teeth"]], name=f"{name}_chain", carried_by=arm
    )
    assert isinstance(chain.item, Chain)
    cut = LiftChain(component_id=CHAIN, links=links, wheels=chain.item.wheels, pieces=(links - SPLICE,))
    chain.item = cut

    # Seen along the axle, the weight turns the claw one way, and only one of the two runs holds it back.
    axis = (assembly.locate(turning.axle) @ turning.axle["axis"].frame).z_axis
    tips = float(np.dot(np.cross(np.multiply(forward, reach), (0, 0, -1)), axis))
    long = np.subtract(there.origin, here.origin)
    _adjuster(assembly, turning, chain, tuple(long), tips, name)
    share = pull / component(CHAIN).get("rated_working_load")
    ways = "Each of the six ways that a sprocket fits its holes will do"
    if right < 6:
        ways = (
            f"Only {right} of the six ways that a sprocket fits its holes are right: lay one on the other "
            "with teeth and holes in line, draw a line across both, and keep the two lines parallel"
        )
    droop = math.degrees(1 / (sprocket.pitch_diameter / 2))
    assembly.notes += [
        f"{name}: the claw hangs level only when the chain meets the teeth of both sprockets, so drill their "
        f"holes with the drill guides. {ways}",
        f"{name}: cut its chain to {cut.cut_to}, and leave an inner link at both ends. A connecting link "
        f"joins each end to the turnbuckle. Set that to {LevelBuckle().span:.1f} mm from pin to pin, then "
        "turn it until the claw no longer rocks",
        f"{name}: the claw's weight pulls {pull:.0f} N on the chain, which is {share:.0%} of what #25 chain "
        "is rated for. Hitting something with the claw adds to that",
        f"{name}: REV does not say how much its turnbuckle holds. It is in the run that the weight does not "
        "pull. Pull hard on the claw, both ways, before you drive with it",
        f"{name}: for each mm that the run without the turnbuckle gets longer as it wears, the claw hangs "
        f"{droop:.1f} degrees lower. The turnbuckle cannot correct that: it only takes up the slack",
    ]
    return chain


def _place(owner: Assembly, ref: Ref) -> Frame:
    return owner.locate(ref.node) @ ref.frame


def _twist(face: Frame, forward: Vec3, step: float) -> float:
    """The least turn on ``face`` that differs from the direction ``forward`` by whole steps."""
    x, y, _ = face.inverse().direction(forward)
    turn = math.degrees(math.atan2(y, x))
    return turn - round(turn / step) * step


def _check_length(long: float) -> None:
    if abs(long - level_length(long)) > 0.05:
        pitch = component(CHAIN).get("pitch")
        near = math.floor(long / pitch) * pitch, math.ceil(long / pitch) * pitch
        raise ValueError(
            f"the wrist is {long:.2f} mm from the pivot, and no chain of whole links fits there. Make it "
            f"{near[0]:.2f} or {near[1]:.2f} mm: level_length() gives the nearest"
        )


def _check_pull(sprocket: Sprocket, mass_kg: float, reach: float) -> float:
    """What the claw's weight pulls on the chain, in N."""
    pull = mass_kg * STANDARD_GRAVITY * abs(reach) / (sprocket.pitch_diameter / 2)
    if pull > (rated := component(CHAIN).get("rated_working_load")):
        raise ValueError(
            f"the claw's weight pulls {pull:.0f} N on the chain, and #25 chain is rated for {rated:.0f}: "
            "bring the claw's mass nearer to the wrist, or use larger sprockets (teeth=64)"
        )
    return pull


def _hang(
    assembly: Assembly, turning: Pivot, claw: Node, wrist: Sequence[Ref], inside: Sequence[Ref], name: str
) -> None:
    """Bearings in the arm, an axle between the ears, and the joint between them."""
    arm, item = turning.arm, claw.item
    assert isinstance(arm.item, Assembly)
    assert isinstance(item, Assembly)
    width = width_at(arm.item, *wrist)
    far = crossing(item, inside[0], inside[1])
    apart = height_above(item, inside[0], far)
    if apart < ears_apart(width) - 0.05:
        raise ValueError(
            f"the claw's ears are {apart:.1f} mm apart, and an arm {width:.1f} mm wide needs "
            f"{ears_apart(width):.1f}: see ears_apart()"
        )
    bearing, body = half_hex_bearing(), half_hex_bearing().width - flange_thickness()
    seats = [other_side(arm.item, ref) for ref in wrist]
    for label, ref in zip(("start", "end"), seats, strict=True):
        drillable(ref).drill(
            ref.name, *ref.local.origin[:2], bearing.housing_hole(), reason=f"{name} bearing"
        )
        node = arm.item.add(half_hex_bearing(), f"{name}_{label}_bearing")
        arm.item.mount(node["mount"], ref)
        arm.item.expose(f"{name}_{label}_bore", node["bore"])
    thick = [-height_above(arm.item, seat, ref) for seat, ref in zip(seats, wrist, strict=True)]
    low, high = EAR_GAP + thick[0], EAR_GAP + width - thick[1]
    axle = dead_axle(item, inside[0], far, name=name)
    axle_spacers(item, axle, low, high, name=name)
    item.expose(f"{name}_axle", axle["axis"])

    # Turn the claw so that the X axes of its ear and of the arm's plate agree.
    bore = _place(arm.item, arm.item.exposed[f"{name}_start_bore"]).inverse()
    own = _place(item, axle["axis"]).inverse()
    angles = [
        math.degrees(math.atan2(*reversed(frame.direction(x)[:2])))
        for frame, x in ((bore, _place(arm.item, wrist[0]).x_axis), (own, _place(item, inside[0]).x_axis))
    ]
    swing = turning.joint
    assembly.on_shaft(
        claw[f"{name}_axle"], arm[f"{name}_start_bore"], at=body - low, turn=angles[0] - angles[1],
        joint=Joint(name, "revolute", -swing.upper, -swing.lower, follows=swing.name, ratio=-1),
    )  # fmt: skip
    assembly.on_shaft(claw[f"{name}_axle"], arm[f"{name}_end_bore"], at=body - apart + high, flip=True)


def _adjuster(assembly: Assembly, turning: Pivot, chain: Node, along: Vec3, tips: float, name: str) -> None:
    """The turnbuckle, in the run that the weight does not pull. It slides along the arm as the arm swings.

    ``along`` points from the pivot to the wrist, in the arm. ``tips`` is above zero when the weight turns the
    claw right-handed about the axle.
    """
    arm, swing = turning.arm, turning.joint
    assert isinstance(arm.item, Assembly)
    pivot = _place(arm.item, turning.arm_start).origin
    axis = (assembly.locate(arm).inverse() @ _place(assembly, turning.axle["axis"])).z_axis

    def surface(run: Ref) -> np.ndarray:
        """How this run would move, in mm for each radian, if the sprocket at the pivot turned."""
        return np.cross(axis, np.subtract(_place(arm.item, run).origin, pivot))  # type: ignore[arg-type]

    run = min((chain["strand1"], chain["strand2"]), key=lambda r: math.copysign(1, tips) * surface(r) @ along)
    room, buckle = run.interface.spec, LevelBuckle()
    assert isinstance(room, Bore)
    # Seen from the arm, the sprocket on the upright turns back as far as the arm turns.
    ratio = -math.radians(float(surface(run) @ _place(arm.item, run).z_axis))
    travel, pitch = abs(ratio) * (swing.upper - swing.lower) / 2, component(CHAIN).get("pitch")
    if (least := 2 * (travel + pitch) + buckle.span) > room.length:
        raise ValueError(
            f"the chain moves {2 * travel:.0f} mm along the arm in its whole swing, and the turnbuckle would "
            f"run onto a sprocket. Make the arm at least {level_length(least + pitch / 2):.1f} mm long, from "
            "pivot to wrist"
        )

    unit = Assembly(f"{name} adjuster")
    middle = unit.add(buckle, "turnbuckle", at=Frame.identity())
    unit.expose("turnbuckle", middle["links"])
    for label, way in (("low", -1), ("high", 1)):
        link = unit.add(ConnectingLink(), f"{label}_link")
        on_pin(unit, link["pin"], middle[f"{label}_pin"], x_to=(0, 0, way))
        unit.expose(f"{label}_link", link["links"])
    arm.item.expose(f"{name}_run", run)
    held = {"retained: its connecting links are pinned to both ends of the chain"}
    node = assembly.add(unit, f"{name}_adjuster", tags=held)
    onto, half = arm[f"{name}_run"], buckle.span / 2
    joint = Joint(
        f"{name}_adjuster", "prismatic", -travel, travel, follows=swing.name, ratio=ratio,
        offset=-ratio * (swing.lower + swing.upper) / 2,
    )  # fmt: skip
    why = "takes the place of some links"
    assembly.on_shaft(
        node["turnbuckle"], onto, at=room.length / 2 - half, joint=joint, contact="mesh", note=why
    )
    for label, way in (("low", -1), ("high", 1)):
        assembly.on_shaft(
            node[f"{label}_link"],
            onto,
            at=room.length / 2 + way * half,
            flip=way < 0,
            contact="mesh",
            note=why,
        )


__all__ = ["LevelBuckle", "ears_apart", "keep_level", "level_gap", "level_length"]
