"""A printed cam that sets how tight a chain between two fixed axes is.

Hand-drilled holes are never exact, and a new chain gets longer as it wears in. The cam is a disc with its
screw off-centre. It stands on a plate beside the chain and presses on the back of one of the two runs::

    rim = chain_cam(robot, chain, line=axle["axis"], plate=upright, driver=small, driven=big,
                    middle=48.6, side=1)
    chain_around(robot, links=chain.links, on=[small, rim, big], outside=[rim])

:meth:`frccad.generators.pivots.PivotDrive.install` and :func:`frccad.generators.linkage.drive_linkage` do
this with ``cam=1`` or ``cam=-1``.
"""

from __future__ import annotations

import math

import numpy as np

from frccad.calc.transmission import Wheel, fit_loop, wrap_loop
from frccad.core.assembly import Assembly, Node, Ref
from frccad.generators.drives import crossing, height_above
from frccad.generators.fastening import fasten
from frccad.parts.chain import Chain, ChainCam, chain_wheels
from frccad.team.profile import Accuracy, load_profile

FIRST = 2.0  # mm that the cam presses in to begin with, when we look for the depth that takes up the slack


def chain_cam(
    assembly: Assembly,
    chain: Chain,
    *,
    line: Ref,
    plate: Node,
    driver: Node | Ref,
    driven: Node | Ref,
    middle: float,
    side: int,
    name: str = "chain",
) -> Ref:
    """Screw a cam to ``plate`` that takes up the slack of ``chain``. Returns the rim for the chain to run on.

    ``line`` is the driven axis, and ``middle`` where the middle of the chain is along it. ``side`` is 1 when
    the load turns that axis towards positive angles, and -1 when towards negative. The cam then presses on
    the run that the load leaves loose. The sprockets have to be a little closer than the chain needs.
    """
    (first, _), (a, b) = chain_wheels(assembly, chain, [driver, driven])
    here = assembly.locate(first.node) @ first.frame
    way = side * here.inverse().direction((assembly.locate(line.node) @ line.frame).z_axis)[2]

    # Of the two straight runs, the loose one is on the left, on the way to the driven sprocket.
    path = wrap_loop((a, b))
    ahead = np.array([b.x - a.x, b.y - a.y])
    left = np.array([-ahead[1], ahead[0]]) * math.copysign(1, way)
    runs = [np.array((path.contacts[i].leave, path.contacts[j].enter)) for i, j in ((0, 1), (1, 0))]
    start, end = max(runs, key=lambda r: float((r.mean(axis=0) - (a.x, a.y)) @ left))
    spot, along = (start + end) / 2, (end - start) / np.linalg.norm(end - start)
    out = np.array([-along[1], along[0]])
    out *= math.copysign(1, float(out @ left))
    radius = ChainCam.DIAMETER / 2 + chain.height / 2

    def loop(depth: float) -> list[Wheel]:
        """The chain's wheels with the cam pressed in this far."""
        x, y = spot + (radius - depth) * out
        return [a, Wheel(x, y, radius, outside=True), b]

    def slack(depth: float) -> float:
        """How much further apart the sprockets could be then."""
        return fit_loop(loop(depth), chain.nominal_length, 0, (-ahead[0], -ahead[1]))

    depth = FIRST - fit_loop(loop(FIRST), chain.nominal_length, 1, (out[0], out[1]))
    faces = [crossing(assembly, line, Ref(plate, n)) for n in ("top", "bottom")]
    face, other = sorted(faces, key=lambda f: abs(height_above(assembly, line, f) - middle))
    x, y = spot + (radius - depth) * out + ChainCam.OFF * along
    seat, outside = (crossing(assembly, first, f, x, y) for f in (face, other))
    title = name.replace("_", " ")
    part = ChainCam(
        middle=round(abs(height_above(assembly, line, face) - middle), 3), name=f"{title} cam".capitalize()
    )
    node = assembly.add(part, f"{name}_cam")
    towards = (assembly.locate(plate) @ seat.frame).inverse().direction(here.direction((*along, 0)))
    turn = math.degrees(math.atan2(towards[1], towards[0]))
    assembly.mount(node["base"].shifted(x=ChainCam.OFF), seat, turn=turn)
    # The screw comes from outside, so its head is not in the way of what moves past the chain.
    fasten(assembly, outside, [node], into="insert", reason=f"{title} cam")

    # The hole for its screw may be as far off as a mark made by hand, and that is lost at both ends.
    reach = ChainCam.OFF - load_profile().accuracy[Accuracy.HAND].value
    near, far = -slack(depth + reach), slack(max(depth - reach, 0.0))
    apart = float(np.linalg.norm(ahead))
    tight = apart + fit_loop([a, b], chain.nominal_length, 0, (-ahead[0], -ahead[1]))
    assembly.notes.append(
        f"{name}: a printed cam sets how tight this chain is. The sprockets are drawn {apart:.2f} mm apart. "
        f"Without the cam this chain would be tight at {tight:.2f} mm, so the difference is on purpose. "
        f"Loosen its screw a little, turn the cam "
        f"until the chain no longer hangs loose, and tighten the screw. It makes up for sprockets that are "
        f"up to {near:.1f} mm too close together or {far:.1f} mm too far apart. The chain slides on it, so "
        "look at it for wear"
    )
    return node["rim"]


__all__ = ["chain_cam"]
