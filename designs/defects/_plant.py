"""Spoil a finished assembly: change a part where it stands, or leave it out as if nobody had thought of it.

These go round the generators, which would refuse most of these mistakes or put them right.
"""

from dataclasses import replace
from typing import Any

from frccad.core.assembly import Assembly
from frccad.core.features import DrilledHole, MadePart
from frccad.core.frames import Frame
from frccad.parts.fasteners import Screw

SAME_LINE = 0.05  # mm


def change(assembly: Assembly, name: str, **values: Any) -> None:
    """Swap a part for the same part with other values. Its joins stay as they are."""
    node = assembly.nodes[name]
    item: Any = node.item
    node.item = replace(item, **values)


def change_gearbox(assembly: Assembly, name: str, **values: Any) -> None:
    """Swap a MAXPlanetary for one with other values, such as ``stages``."""
    node = assembly.nodes[name]
    item: Any = node.item
    node.item = replace(item.spec, **values).assembly()


def holes_in(assembly: Assembly, name: str) -> list[DrilledHole]:
    """The holes of a made part. Change this list to change the part."""
    part = assembly.nodes[name].item
    assert isinstance(part, MadePart)
    return part.holes


def leave_out(assembly: Assembly, *names: str) -> None:
    """Remove the parts that have these names, or start with them, and the holes of their screws."""
    gone = [n for n in assembly.nodes if any(n == name or n.startswith(f"{name}_") for name in names)]
    if not gone:
        raise KeyError(f"{assembly.name} has no part named {' or '.join(names)}")
    screws = [assembly.locate(assembly.nodes[n]) for n in gone if isinstance(assembly.nodes[n].item, Screw)]
    for name in gone:
        del assembly.nodes[name]
    assembly.joins = [j for j in assembly.joins if {j.moving.node.name, j.fixed.node.name}.isdisjoint(gone)]
    for node in assembly.nodes.values():
        if isinstance(part := node.item, MadePart):
            place, faces = assembly.locate(node), part.faces()
            lines = [place @ faces[h.face] @ Frame.at(h.x, h.y) for h in part.holes]
            part.holes = [
                hole
                for hole, line in zip(part.holes, lines, strict=True)
                if all(line.axis_offset(screw)[0] > SAME_LINE for screw in screws)
            ]
