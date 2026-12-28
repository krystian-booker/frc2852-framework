"""Timing belts as closed loops, built from the pulleys they run on.

Put the pulleys on their shafts, then run a belt round them::

    belt = belt_around(a, "wcp.htd-5m-belt-15mm", teeth=90, on=[motor_pulley, roller_pulley])
    belt.item.tightness        # mm of belt the path needs beyond what the belt has; 0 is a perfect fit

The shape follows the shafts, so it always shows where the belt runs. Whether a belt of that length really
fits there is a separate question, which ``tightness`` and the ``power.belt-length`` check answer.
"""

from __future__ import annotations

import math
from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass, replace
from functools import cached_property
from typing import TYPE_CHECKING, Any

from frccad.calc.transmission import Loop, LoopError, Wheel, trace_loop, wrap_loop
from frccad.catalog.registry import CatalogError
from frccad.core.assembly import Assembly, AssemblyError, Node, Ref
from frccad.core.frames import Frame
from frccad.core.interfaces import Bore, Interface, Profile, Shaft
from frccad.parts.collars import CatalogRow
from frccad.parts.pulleys import belt_profile, profile_number
from frccad.values import Sourced

if TYPE_CHECKING:
    from build123d.topology import Compound, Solid

    Body = Solid | Compound


class LoopPart:
    """What belts and chain share: a flat closed band round a set of wheels, in its own XY plane."""

    wheels: tuple[Wheel, ...]

    @property
    def band_width(self) -> float:
        raise NotImplementedError

    @property
    def nominal_length(self) -> float:
        """The length the belt or chain really has, in mm along its pitch line."""
        raise NotImplementedError

    @cached_property
    def path(self) -> Loop:
        """The pitch line round the wheels as they are placed."""
        if len(self.wheels) < 2:
            raise LoopError("this belt or chain has no wheels yet: use belt_around() or chain_around()")
        return wrap_loop(self.wheels, self.nominal_length)

    @property
    def tightness(self) -> float:
        """How much longer the path is than the belt or chain, in mm. Negative means it hangs slack."""
        return self.path.length - self.nominal_length

    def _wheel_interfaces(self, sizes: Sequence[float], standard: str) -> dict[str, Interface]:
        out = {}
        for i, (wheel, size) in enumerate(zip(self.wheels, sizes, strict=True), start=1):
            hole = Bore(Profile.ROUND, size, self.band_width, drives=True, standard=standard)
            out[f"wheel{i}"] = Interface(f"wheel{i}", Frame.at(wheel.x, wheel.y), hole, "wraps this wheel")
        return out


def band(path: Loop, inner: float, outer: float, z0: float, z1: float) -> Any:
    """A solid band along a loop. ``inner`` and ``outer`` are distances outward from the pitch line."""
    from build123d import Pos, extrude

    ring = _outline(path, outer) - _outline(path, inner)
    return Pos(0, 0, z0) * extrude(ring, z1 - z0)


def _outline(path: Loop, out: float) -> Any:
    """The face enclosed by the loop, grown outward by ``out``."""
    from build123d import Edge, Face, Vector, Wire

    grown = [Wheel(w.x, w.y, w.radius + (-out if w.outside else out), w.outside) for w in path.wheels]
    if any(w.radius <= 0 for w in grown):
        raise LoopError("a wheel in this loop is smaller than the belt or chain is thick")
    loop = trace_loop(grown, path.order)
    edges = []
    for i, here in enumerate(loop.order):
        w, c = grown[here], loop.contacts[here]
        if c.wrap_deg > 1e-3:
            way = -1 if w.outside else 1
            middle = math.radians(c.start_deg + way * c.wrap_deg / 2)
            top = Vector(w.x + w.radius * math.cos(middle), w.y + w.radius * math.sin(middle))
            edges.append(Edge.make_three_point_arc(Vector(*c.enter), top, Vector(*c.leave)))
        following = loop.contacts[loop.order[(i + 1) % len(loop.order)]]
        edges.append(Edge.make_line(Vector(*c.leave), Vector(*following.enter)))
    return Face(Wire(edges))


@dataclass(eq=False, kw_only=True)
class Belt(LoopPart, CatalogRow):
    """A timing belt of a given number of ``teeth``. Make one with :func:`belt_around`.

    The band is drawn at its full thickness, teeth included, so it sinks into the pulley by the depth of the
    teeth. A length nobody sells is allowed here, so a search can try it; ``sold`` says whether it exists.
    """

    teeth: int | None = None
    wheels: tuple[Wheel, ...] = ()

    def __post_init__(self) -> None:
        found = self.component.record.options
        if self.part_number is not None:
            found = [r for r in found if r.get("part_number") == self.part_number]
            if not found:
                raise CatalogError(f"{self.component_id} has no part number {self.part_number}")
            if self.teeth not in (None, found[0]["teeth"]):
                raise CatalogError(f"{self.part_number} has {found[0]['teeth']} teeth, not {self.teeth}")
        elif self.teeth is None:
            raise CatalogError(f"{self.component_id}: give teeth, or a part_number from its list")
        else:
            found = [r for r in found if r.get("teeth") == self.teeth]
        self._row = dict(found[0]) if found else {}
        self.teeth = int(self._row.get("teeth", self.teeth))
        self.part_number = self._row.get("part_number")

    @property
    def count(self) -> int:
        assert self.teeth is not None  # set above
        return self.teeth

    @property
    def sold(self) -> bool:
        """Whether the supplier lists this length."""
        return bool(self._row)

    @property
    def profile(self) -> str:
        """``"HTD 5M"``, ``"GT2 3M"`` or ``"RT25"``. The pulleys must have the same one."""
        return belt_profile(self.component)

    @property
    def pitch(self) -> float:
        return self.component.get("pitch")

    @property
    def band_width(self) -> float:
        return self.component.get("width")

    @property
    def nominal_length(self) -> float:
        return self.count * self.pitch

    @property
    def label(self) -> str:
        return self.part_number or f"{self.component_id} {self.count}T"

    @property
    def description(self) -> str:
        return self.name or f"{self.count}T {self.profile} belt, {self.band_width:g} mm wide"

    def _depths(self) -> tuple[float, float, list[str]]:
        """(inside, outside, guesses): how far the belt reaches either side of its pitch line."""
        guesses = []
        thickness = profile_number(self.component, "belt_thickness").value
        if thickness is None:
            thickness = 0.76 * self.pitch
            guesses.append("belt thickness: taken as 0.76 of the pitch, as on HTD 5M")
        offset = profile_number(self.component, "pitch_line_offset").value
        over = profile_number(self.component, "diameter_over_belt").value
        if offset is None or over is None:
            outside = 0.28 * self.pitch
            guesses.append("back of the belt: taken as 0.28 pitches outside the pitch line, as on HTD 5M")
        else:
            outside = over / 2 - offset
        return thickness - outside, outside, guesses

    def guesses(self) -> list[str]:
        return self._depths()[2]

    @property
    def thickness(self) -> float:
        return sum(self._depths()[:2])

    @property
    def back(self) -> float:
        """Distance from the pitch line to the back of the belt, where an outside idler presses."""
        return self._depths()[1]

    @property
    def tooth_tip(self) -> float:
        """Distance from the pitch line to the tips of the teeth, where a plain inside idler presses."""
        return self._depths()[0]

    def interfaces(self) -> Mapping[str, Interface]:
        sizes = [2 * (w.radius - self.back) if w.outside else 2 * w.radius for w in self.wheels]
        return self._wheel_interfaces(sizes, self.profile)

    def model(self) -> Body:
        inside, outside, _ = self._depths()
        return band(self.path, -inside, outside, 0, self.band_width)

    def mass(self) -> Sourced:
        return self.number("mass") if self._row else Sourced.unknown("this belt length is not in the catalog")


def belt_around(
    assembly: Assembly,
    belt: str,
    *,
    teeth: int,
    on: Sequence[Node | Ref],
    outside: Sequence[Node | Ref] = (),
    name: str = "belt",
    any_length: bool = False,
    carried_by: Node | None = None,
) -> Node:
    """Run a belt round pulleys that are already on their shafts, and return its node.

    ``belt`` is a catalog id such as ``"rev.rt25-belt"``. ``on`` lists every wheel in the order the belt
    visits them, either way round. When it could pass on either side of an idler, it takes the side that
    suits its length. Idlers that press on the back of the belt go in ``on`` and also in ``outside``. A plain
    idler is given by the face it runs on, such as ``bearing["seat"]``. ``any_length`` draws a belt that no
    catalog row lists, while you are still deciding; the ``power.belt-length`` check will still report it.

    The belt is carried by the *first* wheel. If one of the wheels turns when you pose the robot, such as
    the big sprocket of an arm, list a wheel that does not turn first. A belt that runs along an arm swings
    with it: give the arm's node as ``carried_by``, and see :func:`place_loop`.
    """
    plain = Belt(component_id=belt, teeth=teeth)
    if not plain.sold and not any_length:
        raise CatalogError(_nearest_lengths(plain))

    def running(spec: Shaft, back: bool) -> tuple[float, float | None]:
        if back:
            return spec.size / 2 + plain.back, None
        return spec.size / 2 + (0 if spec.standard else plain.tooth_tip), None

    refs, wheels = loop_wheels(assembly, on, outside, running)
    part = Belt(component_id=belt, teeth=teeth, wheels=wheels)
    return place_loop(assembly, part, refs, name, carried_by)


def _nearest_lengths(belt: Belt) -> str:
    sizes = sorted({r["teeth"] for r in belt.component.record.options}, key=lambda t: abs(t - belt.count))
    near = ", ".join(f"{t}T" for t in sorted(sizes[:5]))
    return f"{belt.component_id} is not sold with {belt.count} teeth; the nearest are {near}"


# Shared with chain ----------------------------------------------------------------------------------------


def _running_face(item: Node | Ref) -> Ref:
    ref = item if isinstance(item, Ref) else item["pitch"]
    if not isinstance(ref.interface.spec, Shaft):
        raise AssemblyError(
            f"{ref} is not something a belt or chain can run on; use a pulley, or a round face"
        )
    return ref


def loop_wheels(
    assembly: Assembly,
    on: Sequence[Node | Ref],
    outside: Sequence[Node | Ref],
    running: Callable[[Shaft, bool], tuple[float, float | None]],
) -> tuple[list[Ref], tuple[Wheel, ...]]:
    """The running faces, and the wheels they make in the plane of the first one, as placed now.

    ``running`` turns a round face, and whether it is on the outside, into ``radius`` and ``length_radius``.
    """
    refs = [_running_face(w) for w in on]
    if len(refs) < 2:
        raise AssemblyError("a belt or chain needs at least two wheels in on=")
    backs = {str(_running_face(w)) for w in outside}
    if stray := backs - {str(r) for r in refs}:
        raise AssemblyError(f"outside= has {', '.join(sorted(stray))}, which is not in on=; list it in both")
    base = (assembly.locate(refs[0].node) @ refs[0].frame).inverse()
    wheels = []
    for ref in refs:
        here = base @ (assembly.locate(ref.node) @ ref.frame)
        if abs(here.z_axis[2]) < 0.98:
            raise AssemblyError(
                f"{ref} is not parallel to {refs[0]}, so one belt or chain cannot run on both"
            )
        spec, back = ref.interface.spec, str(ref) in backs
        assert isinstance(spec, Shaft)
        radius, counted = running(spec, back)
        x, y, _ = here.origin
        wheels.append(Wheel(round(x, 6), round(y, 6), radius, back, counted))
    return refs, tuple(wheels)


def with_names(problem: LoopError, names: Sequence[str]) -> str:
    """The problem, and which part each of its wheel numbers is."""
    return f"{problem} (wheel {', '.join(f'{i} is {name}' for i, name in enumerate(names, start=1))})"


def place_loop(
    assembly: Assembly, part: Any, refs: Sequence[Ref], name: str, carried_by: Node | None = None
) -> Node:
    """Put the loop on its first wheel, centred on the teeth, and claim the others.

    ``carried_by`` is a subassembly that moves, such as an arm with a chain along it. The loop then becomes a
    part of it, and every wheel is a claim, so validation measures at each pose whether the wheels are still
    where the loop runs. One wheel usually sits on the axis that the arm turns about. A wheel on the arm
    itself is given by the interface that the arm exposes.
    """
    try:
        _ = part.path  # fail now, with a clear message, if the loop is impossible
    except LoopError as problem:
        raise LoopError(with_names(problem, [r.node.name for r in refs])) from None
    middles = [(r.interface.spec.length - part.band_width) / 2 for r in refs]  # pyright: ignore
    if carried_by is None:
        node = assembly.add(part, name)
        for i, (ref, at) in enumerate(zip(refs, middles, strict=True), start=1):
            assembly.on_shaft(node[f"wheel{i}"], ref, at=at, contact="mesh")
        return node
    inner = carried_by.item
    if not isinstance(inner, Assembly):
        raise AssemblyError(f"carried_by={carried_by.name} is a single part: give the subassembly that moves")
    first = assembly.locate(refs[0].node) @ refs[0].shifted(z=middles[0]).frame
    node = inner.add(part, name, at=assembly.locate(carried_by).inverse() @ first)
    for i, (ref, at) in enumerate(zip(refs, middles, strict=True), start=1):
        wheel = node[f"wheel{i}"]
        if ref.node is carried_by:
            own = inner.exposed[ref.name]
            inner.on_shaft(wheel, replace(own, local=own.local @ ref.local), at=at, contact="mesh")
            continue
        inner.expose(f"{name}_wheel{i}", wheel)
        assembly.on_shaft(carried_by[f"{name}_wheel{i}"], ref, at=at, contact="mesh")
    return node
