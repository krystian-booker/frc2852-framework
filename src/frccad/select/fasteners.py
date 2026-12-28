"""Choosing screws, rivets, washers and inserts for a measured stack, and listing what to buy.

    from frccad.select.fasteners import choose_rivet, fastener_list, screw_for_nut

    screw_for_nut(grip=inch(0.375))        # shortest listed 10-32 that reaches through the locknut
    choose_rivet(stack=5.7)                # 3/16 rivet whose grip range contains the stack
    print(fastener_table(fastener_list(robot)))

Each function returns a real, listed part or raises ``NoFastenerError`` that says what would work.
"""

from __future__ import annotations

from collections.abc import Iterable, Sequence
from dataclasses import dataclass, field

from frccad.calc.fasteners import THREADS_MINIMUM, material_kind
from frccad.catalog.registry import component
from frccad.core.assembly import Assembly
from frccad.core.part import Part
from frccad.parts.fasteners import (
    RIVETS,
    BlindRivet,
    Head,
    HeatSetInsert,
    Nut,
    RetainingRing,
    RivetNut,
    Screw,
    ShoulderScrew,
    Washer,
    insert_lengths,
    row_value,
)
from frccad.parts.fasteners import thread as thread_size
from frccad.parts.spacers import Spacer, Standoff
from frccad.units import inch, to_inch
from frccad.values import MissingDataError

PROTRUSION_THREADS = 2.0  # threads past a locknut, so that the nylon grips full thread
GRIP_ROUNDING = inch(0.001)  # grip tables run 0.125, then 0.126; a stack may fall between them


class NoFastenerError(ValueError):
    """No listed fastener fits. The message says what to change."""


def _screw(thread_name: str, length: float, head: Head, material: str, reason: str) -> Screw:
    kind = "stainless" if material == "stainless" else "alloy"
    return Screw(thread=thread_name, length=length, head=head, material=kind, reason=reason)


def _lengths(thread_name: str, head: Head, material: str) -> tuple[float, ...]:
    listed = Screw.lengths(thread_name, head, material)
    if not listed:
        raise MissingDataError(f"list of lengths for {thread_name} {material} {head} head screws", "catalog")
    return listed


def screw_for_nut(
    grip: float,
    *,
    thread: str = "10-32",
    head: Head = "socket",
    nut: Nut | None = None,
    material: str = "alloy",
    reason: str = "",
) -> Screw:
    """The shortest listed screw that reaches two threads past the nut.

    ``grip`` is everything between the head and the nut: the parts, any gaps and the washers.
    """
    nut = nut or Nut(thread=thread)
    needed = grip + nut.height + PROTRUSION_THREADS * nut.info.pitch
    listed = _lengths(thread, head, material)
    for length in listed:
        if length >= needed - 1e-6:
            return _screw(thread, length, head, material, reason)
    raise NoFastenerError(
        f"this joint needs a {thread} {head} head screw at least {to_inch(needed):.2f} in long "
        f"({to_inch(grip):.3f} in of parts, plus the nut and two threads). The longest listed is "
        f"{to_inch(listed[-1]):g} in. " + _other_head(thread, needed, head, material)
    )


def screw_for_thread(
    grip: float,
    available: float,
    *,
    thread: str = "10-32",
    head: Head = "socket",
    bottom: float | None = None,
    engagement: float | None = None,
    material: str = "alloy",
    reason: str = "",
) -> Screw:
    """The best listed screw for a tapped hole, insert or rivet nut.

    ``grip`` is what lies between the head and the thread. ``available`` is the depth of thread. It aims for
    two diameters of engagement, or all the thread there is. In a blind hole give ``bottom``, the deepest the
    tip may go past the start of the thread. In an open hole the tip comes out by one thread where it can, so
    that every thread carries load. ``engagement`` asks for that much thread instead, and no more than needed.
    """
    t = thread_size(thread)
    floor = float("inf") if bottom is None else bottom
    wanted = min(available, floor, 2 * t.major)
    through = bottom is None and wanted >= available - 1e-6
    aim = grip + wanted + (t.pitch if through else 0) if engagement is None else grip + engagement
    deepest = grip + floor
    listed = _lengths(thread, head, material)
    fits = [v for v in listed if v <= deepest + 1e-6 and v - grip >= THREADS_MINIMUM * t.pitch - 0.02]
    if fits:
        enough = [v for v in fits if v >= aim - 1e-6]
        return _screw(thread, enough[0] if enough else fits[-1], head, material, reason)
    low, high = to_inch(grip + THREADS_MINIMUM * t.pitch), to_inch(min(deepest, grip + available))
    raise NoFastenerError(
        f"no listed {thread} {head} head screw suits this hole. It needs {low:.3f} to {high:.3f} in: "
        f"{to_inch(grip):.3f} in of parts, then at least four threads in {to_inch(available):.3f} in of "
        f"thread. Change the thickness under the head with washers or a spacer, or tap deeper. "
        + _other_head(
            thread, grip + THREADS_MINIMUM * t.pitch, head, material, min(deepest, aim + inch(0.25))
        )
    )


def _other_head(thread_name: str, needed: float, head: str, material: str, most: float = float("inf")) -> str:
    others: tuple[Head, ...] = ("socket", "button")
    for other in others:
        if other == head:
            continue
        try:
            if any(needed <= v <= most for v in Screw.lengths(thread_name, other, material)):
                return f"head={other!r} is listed in a length that fits"
        except MissingDataError:
            continue
    return ""


def choose_washer(thread: str, bearing_material: str) -> Washer | None:
    """The washer to put between a head or nut and a part, or None when metal can take it directly.

    Plastic and wood get a wide washer, because they crack and creep under a small head. So does a material
    that nobody recognises. ``bearing_material`` is empty for a bought part, whose maker chose the bearing.
    """
    if not bearing_material or material_kind(bearing_material) == "metal":
        return None
    try:
        return Washer(thread=thread, style="large")
    except MissingDataError:
        return Washer(thread=thread)


def choose_rivet(stack: float, *, diameter: str = "3/16", body: str = "aluminum") -> BlindRivet:
    """A listed blind rivet whose grip range contains ``stack``.

    ``body`` is "aluminum" (steel mandrel, the usual choice), "all_aluminum" or "steel".
    """
    if body not in RIVETS:
        raise ValueError(f"body must be one of {', '.join(RIVETS)}")
    owner = component(RIVETS[body])
    rows = [r for r in owner.record.options if r["diameter"] == diameter]
    if not rows:
        sizes = sorted({r["diameter"] for r in owner.record.options})
        raise NoFastenerError(f"no {diameter} in rivet is listed; sizes: {', '.join(sizes)}")
    for row in rows:
        low, high = (row_value(row, owner.id, k) for k in ("grip_min", "grip_max"))
        if low - GRIP_ROUNDING <= stack <= high + 1e-6:
            return BlindRivet(component_id=owner.id, part_number=str(row["part_number"]), stack=stack)
    low = min(row_value(r, owner.id, "grip_min") for r in rows)
    high = max(row_value(r, owner.id, "grip_max") for r in rows)
    raise NoFastenerError(
        f"{diameter} in {body} rivets hold {to_inch(low):g} to {to_inch(high):g} in, and this stack is "
        f"{to_inch(stack):.3f} in. Use a screw and nut, or rivet fewer layers together"
    )


def choose_rivet_nut(wall: float, *, thread: str = "10-32", material: str = "aluminum") -> RivetNut:
    """A ribbed rivet nut for a wall this thick.

    A 1/8 in wall is close to the edge of one grip range, so measure the real wall before ordering.
    """
    ids = {"10-32": "mcmaster.rivet-nut-10-32", "1/4-20": "mcmaster.rivet-nut-1-4-20"}
    if thread not in ids:
        raise NoFastenerError(f"rivet nuts are listed for {', '.join(ids)}, not {thread}")
    owner = component(ids[thread])
    ranges = []
    for row in owner.record.options:
        if row.get("material") != material or "installed_length_in" not in row:
            continue
        low, high = (row_value(row, owner.id, k) for k in ("grip_min", "grip_max"))
        ranges.append(f"{to_inch(low):g}-{to_inch(high):g}")
        if low <= wall <= high:
            return RivetNut(component_id=owner.id, part_number=row["part_number"], stack=wall)
    raise NoFastenerError(
        f"no {material} {thread} rivet nut grips a {to_inch(wall):.3f} in wall. Listed grips: "
        f"{', '.join(ranges) or 'none'} in"
    )


def choose_insert(thickness: float, *, thread: str = "10-32") -> HeatSetInsert:
    """The longest listed heat-set insert that fits in a printed part this thick."""
    _, listed = insert_lengths(thread)
    for length in reversed(listed):
        insert = HeatSetInsert(thread=thread, length=length)
        if length <= thickness + 1e-6:
            return insert
    raise NoFastenerError(
        f"the shortest {thread} heat-set insert is {to_inch(listed[0]):.3f} in long; the printed part is "
        f"only {to_inch(thickness):.3f} in thick there. Make it thicker, or use a nut"
    )


# The purchasing and assembly list ----------------------------------------------------------------------


@dataclass(frozen=True, slots=True)
class FastenerLine:
    """One kind of hardware, and where all of it goes."""

    kind: str  # "screw", "nut", "washer", "rivet", ...
    thread: str  # "" for rivets and rings
    diameter: float
    length: float | None
    head: str
    material: str
    description: str
    order_number: str | None
    quantity: int
    where: tuple[str, ...] = field(default=())
    threadlocker: int = 0  # how many of them get threadlocker


def fastener_list(assembly: Assembly) -> list[FastenerLine]:
    """Every screw, nut, washer, rivet, insert, ring, spacer and standoff, grouped.

    Lines are grouped and sorted by diameter, thread, length and head. Rivets are grouped by part number,
    because the same rivet serves a range of stacks.
    """
    groups: dict[tuple[object, ...], list[tuple[str, Part]]] = {}
    for placed in assembly.parts():
        key = _line_key(placed.part)
        if key is not None:
            groups.setdefault(key, []).append((placed.path, placed.part))
    lines = []
    for (kind, diameter, name, length, head, material, *_), found in groups.items():
        first = found[0][1]
        lines.append(
            FastenerLine(
                str(kind), str(name), float(str(diameter)), None if length is None else float(str(length)),
                str(head), str(material), first.description, getattr(first, "order_number", None),
                len(found), tuple(path for path, _ in found),
                sum(bool(getattr(part, "threadlocker", False)) for _, part in found),
            )
        )  # fmt: skip
    order = ("screw", "nut", "washer", "insert", "rivet nut", "rivet", "standoff", "spacer", "ring")
    return sorted(
        lines, key=lambda n: (order.index(n.kind), round(n.diameter, 2), n.thread, n.length or 0, n.head)
    )


def _line_key(part: Part) -> tuple[object, ...] | None:  # noqa: PLR0911 - one return per kind
    if isinstance(part, (Screw, ShoulderScrew)):
        size = part.shank_diameter if isinstance(part, ShoulderScrew) else part.info.major
        return "screw", size, part.thread, part.length, part.head, part.material, part.component_id
    if isinstance(part, Nut):
        return "nut", part.info.major, part.thread, None, part.style, "steel"
    if isinstance(part, Washer):
        return "washer", part.info.major, part.thread, None, part.style, "steel"
    if isinstance(part, HeatSetInsert):
        return "insert", part.info.major, part.thread, part.length, "", "brass"
    if isinstance(part, RivetNut):
        return "rivet nut", part.info.major, part.thread, None, "", "", part.part_number
    if isinstance(part, BlindRivet):
        return "rivet", part.diameter, "", None, "dome", "", part.component_id, part.part_number
    if isinstance(part, Standoff):
        return "standoff", thread_size(part.thread).major, part.thread, part.length, "", "aluminum"
    if isinstance(part, Spacer):
        return "spacer", part.outside_diameter, "", part.length, "", part.material
    if isinstance(part, RetainingRing):
        return "ring", part.shaft_diameter, "", None, "", "steel"
    return None


def fastener_table(lines: Sequence[FastenerLine] | Iterable[FastenerLine]) -> str:
    """The list as plain text, ready to print and take to the hardware drawers."""
    rows = [("Qty", "Item", "Order number", "Notes")]
    for n in lines:
        note = f"threadlocker on {n.threadlocker}" if n.threadlocker else ""
        rows.append((str(n.quantity), n.description, n.order_number or "not recorded", note))
    widths = [max(len(r[i]) for r in rows) for i in range(4)]

    def line(row: tuple[str, ...]) -> str:
        cells = [row[0].rjust(widths[0]), *(c.ljust(w) for c, w in zip(row[1:], widths[1:], strict=True))]
        return "  ".join(cells).rstrip()

    return "\n".join(line(r) for r in rows)
