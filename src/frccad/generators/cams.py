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
from dataclasses import dataclass

import numpy as np

from frccad.calc.transmission import (
    CHAIN_CLOSER,
    CHAIN_SLACK,
    CHAIN_TIGHT,
    LoopError,
    Pass,
    Point,
    Wheel,
    fit_loop,
    take_up,
    wrap_in_order,
    wrap_loop,
)
from frccad.core.assembly import Assembly, Node, Ref
from frccad.generators.drives import crossing, height_above
from frccad.generators.fastening import fasten
from frccad.generators.idlers import needed, one_guide
from frccad.parts.chain import Chain, ChainCam, chain_wheels
from frccad.team.profile import Accuracy, load_profile

FIRST = 2.0  # mm that the cam presses in to begin with, when we look for the depth that takes up the slack
CLOSER = (0.5, 1.0, 1.5, 2.0, 2.5, 3.0)  # mm closer than exact that sprockets are tried at, for a cam


@dataclass(frozen=True, slots=True)
class CamPlace:
    """Where a cam takes up the slack of a chain between two sprockets, in the plane of the chain."""

    middle: Point  # of the disc
    screw: Point
    along: Point  # from the disc's middle to its screw
    closer: float  # mm that the sprockets may be too close together, and still the chain fits
    apart: float  # mm that they may be too far apart. The cam may have to come off for that


def cam_place(chain: Chain, a: Wheel, b: Wheel, side: float = 1.0) -> CamPlace:
    """For the run on the left of the way from ``a`` to ``b``, or on the right with a ``side`` below 0.

    Raises :class:`LoopError` when there is no room for the disc, or when it would press the two runs of the
    chain together.
    """
    ahead = np.array([b.x - a.x, b.y - a.y])
    left = np.array([-ahead[1], ahead[0]]) * math.copysign(1, side)
    path = wrap_loop((a, b))
    runs = [np.array((path.contacts[i].leave, path.contacts[j].enter)) for i, j in ((0, 1), (1, 0))]
    start, end = max(runs, key=lambda r: float((r.mean(axis=0) - (a.x, a.y)) @ left))
    spot, along = (start + end) / 2, (end - start) / np.linalg.norm(end - start)
    out = np.array([-along[1], along[0]])
    out *= math.copysign(1, float(out @ left))
    radius, length = ChainCam.DIAMETER / 2 + chain.height / 2, chain.nominal_length
    order = (2, 1, 0) if side > 0 else (0, 1, 2)  # anticlockwise, over the cam on that run

    def loop(depth: float) -> list[Wheel]:
        """The chain's wheels with the cam pressed in this far."""
        x, y = spot + (radius - depth) * out
        return [a, Wheel(x, y, radius, outside=True), b]

    def room(past: Pass) -> float:
        return chain.height if past.covered else chain.height / 2

    depth = FIRST - fit_loop(loop(FIRST), length, 1, (out[0], out[1]), order=order)
    wheels = loop(depth)
    if any(p.gap < room(p) for p in wrap_in_order(wheels, order).passes):
        raise LoopError("the cam would press the two runs of the chain together")
    middle = spot + (radius - depth) * out
    screw = middle + ChainCam.OFF * along
    # The hole for its screw may be as far off as a mark made by hand, and that is lost at both ends.
    reach = ChainCam.OFF - load_profile().accuracy[Accuracy.HAND].value
    closer, apart = take_up(
        wheels, 1, length, _xy(screw - reach * out), _xy(screw + reach * out), room, slack=CHAIN_SLACK,
        tight=CHAIN_TIGHT, order=order,
    )  # fmt: skip
    return CamPlace(_xy(middle), _xy(screw), _xy(along), closer, apart)


def _xy(point: np.ndarray) -> Point:
    return float(point[0]), float(point[1])


def cam_distance(chain: Chain, a: Wheel, b: Wheel, off: float) -> float | None:
    """How far apart to draw two sprockets for a cam to make up for ``off`` mm, either way. None: it cannot.

    Where the sprockets are now does not matter. A cam has little room on a long chain: the same slack lets
    its runs move further, until they touch.
    """
    exact = tight_distance(chain, a, b)
    best, most = None, off
    for closer in CLOSER:
        try:
            place = cam_place(chain, _at(a, 0.0), _at(b, exact - closer))
        except LoopError:
            continue
        if (least := min(place.closer, place.apart)) > most:
            best, most = exact - closer, least
    return best


def _at(wheel: Wheel, x: float) -> Wheel:
    return Wheel(x, 0.0, wheel.radius, length_radius=wheel.length_radius)


def tight_distance(chain: Chain, a: Wheel, b: Wheel) -> float:
    """How far apart two sprockets are when the chain is exactly tight without a cam."""
    apart = math.dist((a.x, a.y), (b.x, b.y))
    return apart + fit_loop([a, b], chain.nominal_length, 1, (b.x - a.x, b.y - a.y))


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
    # Of the two straight runs, the loose one is on the left, on the way to the driven sprocket.
    way = side * here.inverse().direction((assembly.locate(line.node) @ line.frame).z_axis)[2]
    apart, tight = math.dist((a.x, a.y), (b.x, b.y)), tight_distance(chain, a, b)
    try:
        place = cam_place(chain, a, b, way)
    except LoopError as problem:
        if (works := cam_distance(chain, a, b, needed(apart))) is not None:
            cure = f"Put them {works:.2f} mm apart: then the cam has room, and reaches far enough"
        elif apart <= one_guide():
            cure = (
                f"Leave the cam out, and put them {tight - CHAIN_CLOSER:.2f} mm apart. One printed guide has "
                "to drill the holes for both shafts then"
            )
        else:
            cure = "Put a third shaft between them, with a chain to each"
        raise ValueError(
            f"a cam cannot tighten {name}. Its sprockets are {apart:.2f} mm apart, and without a cam the "
            f"chain is tight at {tight:.2f} mm. {cure}"
        ) from problem
    faces = [crossing(assembly, line, Ref(plate, n)) for n in ("top", "bottom")]
    face, other = sorted(faces, key=lambda f: abs(height_above(assembly, line, f) - middle))
    seat, outside = (crossing(assembly, first, f, *place.screw) for f in (face, other))
    title = name.replace("_", " ")
    part = ChainCam(
        middle=round(abs(height_above(assembly, line, face) - middle), 3), name=f"{title} cam".capitalize()
    )
    node = assembly.add(part, f"{name}_cam")
    towards = (assembly.locate(plate) @ seat.frame).inverse().direction(here.direction((*place.along, 0)))
    turn = math.degrees(math.atan2(towards[1], towards[0]))
    assembly.mount(node["base"].shifted(x=ChainCam.OFF), seat, turn=turn)
    # The screw comes from outside, so its head is not in the way of what moves past the chain.
    fasten(assembly, outside, [node], into="insert", reason=f"{title} cam")
    assembly.notes.append(
        f"{name}: a printed cam sets how tight this chain is. The sprockets are drawn {apart:.2f} mm apart. "
        f"Without the cam this chain would be tight at {tight:.2f} mm, so the difference is on purpose. "
        "Loosen its screw a little, turn the cam until the chain no longer hangs loose, and tighten the "
        "screw. If the chain is too tight with the cam turned away from it, take the cam off. The chain fits "
        f"sprockets that are up to {place.closer:.1f} mm too close together or {place.apart:.1f} mm too far "
        "apart. It slides on the cam, so look at that for wear"
    )
    return node["rim"]


__all__ = ["CamPlace", "cam_distance", "cam_place", "chain_cam", "tight_distance"]
