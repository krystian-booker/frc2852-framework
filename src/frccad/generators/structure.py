"""Joints between tubes, and tubes between plates, made with commercial gussets and plugs.

    from frccad.generators.structure import brace, gusset_joint

    gusset_joint(a, rail, cross, at=inch(6))                  # a gusset above and below, riveted
    gusset_joint(a, other_rail, cross, at=inch(6), end="end")
    brace(a, left["top"].shifted(x=40), right["bottom"])      # a tube screwed between two plates

Tubes that are the same part share their holes, so use one ``RectTube`` for pieces that are alike and separate
ones for pieces that are not.
"""

from __future__ import annotations

import math

from frccad.core.assembly import Assembly, Node, Ref
from frccad.core.frames import Frame
from frccad.generators.fastening import Fastening, fasten, rivet
from frccad.parts.gussets import Gusset, TubePlug
from frccad.parts.stock import RectTube
from frccad.units import inch

FLUSH = 0.05  # mm: how far apart two faces may be for one flat gusset
T_ARM = inch(1.75)  # half the length of REV's T gusset
AROUND = {
    "left": ("top", "bottom"),
    "right": ("top", "bottom"),
    "top": ("left", "right"),
    "bottom": ("left", "right"),
}


def gusset_joint(
    assembly: Assembly,
    rail: Node,
    cross: Node,
    *,
    at: float,
    face: str = "left",
    end: str = "start",
    kind: str = "",
    turn: float = 0.0,
) -> list[Fastening]:
    """Butt the ``end`` of ``cross`` against a rail, and rivet a gusset over the joint on both sides.

    ``at`` is the distance along the rail to the middle of the cross tube, and ``face`` the rail's side it
    meets. ``kind`` is a :class:`Gusset` kind. Without it the joint gets a T, or an L within 1-3/4 in of the
    rail's end. ``turn`` spins the cross tube about its own axis.
    """
    tube, other = _tube(rail), _tube(cross)
    if not 0 <= at <= tube.length:
        raise ValueError(f"at={at:.1f} mm is not on {rail.name}, which is {tube.length:.1f} mm long")
    _butt(assembly, rail, rail[face].shifted(x=at), cross, end, turn)
    kind = kind or ("T-Shape" if T_ARM <= at <= tube.length - T_ARM else "90deg")
    along = assembly.locate(cross).direction((1 if end == "start" else -1, 0, 0))
    inward = assembly.locate(rail).direction((1 if at < tube.length / 2 else -1, 0, 0))
    joints = []
    for side in AROUND[face]:
        spot = rail[side].shifted(x=at)
        plane = assembly.locate(rail) @ spot.frame
        _check_flush(assembly, cross, other, plane, side)
        piece = assembly.add(Gusset(kind=kind), f"{cross.name}_{end}_{side}_gusset")
        assembly.mount(piece["mount"], spot, turn=_turn(kind, plane, along, inward))
        joints.append(rivet(assembly, piece["top"], [rail, cross]))
    return joints


def _tube(node: Node) -> RectTube:
    if not isinstance(node.item, RectTube):
        raise TypeError(f"{node.name} is not a RectTube")
    return node.item


def _butt(assembly: Assembly, rail: Node, spot: Ref, cross: Node, end: str, turn: float) -> None:
    """Join the tube's end to the rail, or check that a tube which is already placed ends there."""
    onto = spot.frame
    if cross.is_placed and rail.is_placed:
        there = (assembly.locate(rail) @ onto).inverse() @ assembly.locate(cross) @ cross[end].frame
        x, y, z = there.origin
        if max(abs(x), abs(y), abs(z)) > FLUSH:
            raise ValueError(
                f"the {end} of {cross.name} is not at that point of {rail.name}: it is off by {x:.2f} mm "
                f"along the rail, {y:.2f} mm across it and {z:.2f} mm away from it"
            )
    # The right way up: the tube's top on the same side as the rail's top.
    placed = onto @ Frame.identity().flipped() @ cross[end].frame.inverse()
    upright = 180.0 if placed.z_axis[2] < -0.5 else 0.0
    assembly.mount(cross[end], spot, turn=upright + turn)


def _check_flush(assembly: Assembly, cross: Node, tube: RectTube, plane: Frame, side: str) -> None:
    """A flat gusset lies on both tubes only when they have a face in one plane."""
    level = [
        abs(plane.inverse().point(here.origin)[2])
        for here in (assembly.locate(cross) @ f for f in tube.faces().values())
        if sum(a * b for a, b in zip(here.z_axis, plane.z_axis, strict=True)) > 0.999
    ]
    if not level or min(level) > FLUSH:
        off = f"is {min(level):.2f} mm off" if level else "is turned away from it"
        raise ValueError(
            f"a flat gusset needs both tubes level on the {side}, and {cross.name} {off}: use tubes of one "
            "size, or turn=90"
        )


def _turn(kind: str, plane: Frame, along: tuple, inward: tuple) -> float:
    """How far to turn a gusset so that its legs lie on both tubes. As sold, they point along -X and +Y."""
    want = [_heading(plane, along)]
    legs = [90.0]
    if not kind.startswith("T-"):
        want.append(_heading(plane, inward))
        legs.append(180.0)
    for turn in (0.0, 90.0, 180.0, 270.0):
        have = {round((leg + turn) % 360) % 360 for leg in legs}
        if have == {round(w) % 360 for w in want}:
            return turn
    raise ValueError(f"a {kind} gusset does not suit tubes that meet at this angle; give kind=")


def _heading(plane: Frame, direction: tuple) -> float:
    x, y, _ = plane.inverse().direction(direction)
    return math.degrees(math.atan2(y, x)) % 360


# A tube between two plates --------------------------------------------------------------------------------


def brace(
    assembly: Assembly,
    start: Ref,
    end: Ref,
    *,
    width: float = inch(1),
    height: float = inch(2),
    wall: float = inch(0.125),
    turn: float = 0.0,
    title: str = "",
    name: str = "brace",
) -> Node:
    """A tube screwed between two parallel plates, with a tapped REV plug in each end.

    ``start`` is the point on the first plate's inside face where the middle of the tube goes. ``end`` names
    the inside face of the other plate; the point on it follows. The length is measured from the plates.
    ``title`` is what the drawing and the lists call the tube. Without it they give its size only, and nobody
    tells two tubes apart that differ by an inch.
    """
    here = assembly.locate(start.node) @ start.frame
    face = assembly.locate(end.node) @ end.node.item.interface(end.name).frame
    length = here.inverse().point(face.origin)[2]
    if here.axis_offset(face)[1] > FLUSH:
        raise ValueError(f"{end} is not parallel to {start}")
    if length <= 0:
        raise ValueError(f"{end} is behind {start}: name the faces that look at each other")
    across = face.inverse().point(here.origin)
    far = Ref(end.node, end.name, Frame.at(across[0], across[1]))

    tube = assembly.add(RectTube(length=length, width=width, height=height, wall=wall, name=title), name)
    assembly.mount(tube["start"], start, turn=turn)
    assembly.mount(tube["end"], far)
    for which, plate in (("start", start.node), ("end", end.node)):
        plug = assembly.add(TubePlug.for_tube(tube.item), f"{name}_{which}_plug")
        assembly.mount(plug["flush"], tube[which])
        for side in ("left", "right"):
            fasten(assembly, plug[side], [tube], fit="roomy")  # even one: the far side has another
        fasten(assembly, plug["mount"], [plate])
    return tube
