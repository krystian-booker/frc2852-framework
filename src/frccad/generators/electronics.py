"""Printed trays and cradles for the control system.

    from frccad.generators.electronics import Spot, cradle, electronics_tray
    from frccad.parts.electrical import Radio, Systemcore, device

    tray = electronics_tray(
        {"systemcore": Spot(Systemcore(), 0, 45), "power": Spot(device("rev.mini-power-module"), 0, -30)},
        size=(170, 180),
    )
    robot.mount(robot.add(tray, "brain")["mount"], pan["top"])
    radio = cradle(Radio())                       # for a part without screw holes: held with two cable ties

A device with screw holes stands on posts. Its screws go down into nuts in hexagonal pockets, which are open
at the underside, so fit the nuts before the tray goes on the robot. A device without holes lies between two
lips, and cable ties run through slots and a groove under the tray, in line with the device's own notches. The
tray itself is held by ``mount``:
``fasten(robot, tray["mount"], [pan])``.

Device screws are not added. Their length depends on how thick a device's mounting ears are, which no maker
publishes, and the simplified shapes here are full-height boxes. Measure an ear before you buy screws.
"""

from __future__ import annotations

import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from typing import TYPE_CHECKING, Any

from frccad.core.assembly import Assembly
from frccad.core.frames import Frame
from frccad.core.interfaces import Face, Hole, HolePattern, Interface
from frccad.core.part import LOD, Part
from frccad.parts.battery import PrintedPart
from frccad.parts.bought import BoughtPart
from frccad.parts.electrical import tie_notches
from frccad.parts.fasteners import Nut, thread

if TYPE_CHECKING:
    from build123d.topology import Compound, Solid

    Body = Solid | Compound

POST_WALL = 3.0  # mm of plastic round each hole or nut
NUT_ROOM = 0.3  # mm across flats, so that a nut presses in by hand
TIE = (6.0, 2.5)  # mm: slot for the common 4.8 mm cable tie
LIP = (3.0, 6.0)  # mm: thickness and height


@dataclass(frozen=True, slots=True)
class Spot:
    """A device and where its centre goes on the tray. ``turn`` is counter-clockwise, seen from above."""

    device: Part
    x: float
    y: float
    turn: float = 0.0


@dataclass(frozen=True, slots=True)
class Seat:
    """The place a tray gives one device. Points are in the device's own X and Y, seen from above."""

    name: str
    x: float
    y: float
    turn: float
    size: tuple[float, float]
    holes: tuple[tuple[float, float], ...] = ()
    hole: float = 0.0
    fastener: str | None = None
    nut: tuple[float, float] | None = None  # across flats, height
    ties: tuple[float, ...] = ()  # X of each cable tie, for a device without holes

    @property
    def post(self) -> float:
        """Post diameter: the wall round the hole, or round the nut's corners where there is one."""
        corners = self.nut[0] * 2 / math.sqrt(3) if self.nut else 0.0
        return max(self.hole, corners) + 2 * POST_WALL

    def corners(self, margin: float = 0.0) -> list[tuple[float, float]]:
        """The footprint on the tray."""
        a, b = self.size[0] / 2 + margin, self.size[1] / 2 + margin
        frame = Frame.at(self.x, self.y).turned(self.turn)
        return [(p[0], p[1]) for p in (frame.point((sx * a, sy * b, 0)) for sx, sy in _CORNERS)]


_CORNERS = ((-1, -1), (1, -1), (1, 1), (-1, 1))


def seat_for(name: str, spot: Spot) -> Seat:
    """Work out posts, nuts or cable ties from the device's ``mount`` interface."""
    lo, hi = spot.device.bounds()
    size = (hi[0] - lo[0], hi[1] - lo[1])
    if max(abs(lo[0] + hi[0]), abs(lo[1] + hi[1])) > 5:
        size = (2 * max(-lo[0], hi[0]), 2 * max(-lo[1], hi[1]))  # off centre: keep the whole of it
    mount = spot.device.interface("mount").spec
    if isinstance(mount, HolePattern):
        fastener = mount.hole.for_fastener
        nut = Nut(thread=fastener) if fastener else None
        return Seat(
            name, spot.x, spot.y, spot.turn, size, tuple((x, -y) for x, y in mount.points),
            mount.hole.diameter, fastener, (nut.across_flats + NUT_ROOM, nut.height + 0.5) if nut else None,
        )  # fmt: skip
    ties = _notches(spot.device) or (-size[0] / 4, size[0] / 4)
    return Seat(name, spot.x, spot.y, spot.turn, size, ties=ties)


def _notches(device: Part) -> tuple[float, ...]:
    return tie_notches(device.component) if isinstance(device, BoughtPart) else ()


@dataclass(eq=False, kw_only=True)
class ElectronicsTray(PrintedPart):
    """A flat printed plate with a seat for each device. :func:`electronics_tray` makes it."""

    size: tuple[float, float]
    seats: tuple[Seat, ...]
    screws: tuple[tuple[float, float], ...]
    screw: str = "10-32"
    thickness: float = 4.0
    lift: float = 8.0  # post height, which leaves room for wires under a device

    def __post_init__(self) -> None:
        self.color = self.color or "#4a90a4"
        for seat in self.seats:
            if seat.nut and self.thickness + self.lift < seat.nut[1] + 3:
                raise ValueError(f"the posts for {seat.name} are too short to hold a nut; raise lift")

    def interfaces(self) -> Mapping[str, Interface]:
        hole = thread(self.screw).hole("close")
        out = {
            "mount": Interface(
                "mount",
                Frame.looking((0, 0, 0), "-Z", "+X"),
                HolePattern(tuple((x, -y) for x, y in self.screws), hole),
            ),
            "top": Interface("top", Frame.at(z=self.thickness), Face(*self.size)),
        }
        for s in self.seats:
            up = self.thickness + (self.lift if s.holes else 0.0)
            spec = HolePattern(s.holes, Hole(s.hole, for_fastener=s.fastener)) if s.holes else Face(*s.size)
            out[f"seat_{s.name}"] = Interface(
                f"seat_{s.name}", Frame.at(s.x, s.y, up).turned(s.turn), spec,
                "" if s.holes else "hold it with cable ties through the slots",
            )  # fmt: skip
        return out

    def build(self, lod: LOD) -> Body:
        from build123d import Box, Cylinder, Pos, RegularPolygon, Rot, extrude

        t, top = self.thickness, self.thickness + self.lift
        body: Any = Pos(0, 0, t / 2) * Box(*self.size, t)
        cuts, posts = [], []
        for s in self.seats:
            at = Pos(s.x, s.y, 0) * Rot(0, 0, s.turn)
            for x, y in s.holes:
                posts.append(at * Pos(x, y, top / 2) * Cylinder(s.post / 2, top))
                cuts.append(at * Pos(x, y, top / 2) * Cylinder(s.hole / 2, top + 2))
                if s.nut:
                    flat = RegularPolygon(s.nut[0] / 2, 6, major_radius=False)
                    cuts.append(at * Pos(x, y, -1) * extrude(flat, s.nut[1] + 1))
            if not s.holes:
                width = s.size[1]
                lip, high = LIP
                y_lip = width / 2 + 0.3 + lip / 2
                y_tie = width / 2 + TIE[1] / 2 + 0.3
                run = max(s.ties) - min(s.ties) - TIE[0] - 6
                for side in (-1, 1):
                    if run > 5:
                        middle = (max(s.ties) + min(s.ties)) / 2
                        posts.append(at * Pos(middle, side * y_lip, (t + high) / 2) * Box(run, lip, t + high))
                    cuts += [at * Pos(x, side * y_tie, t / 2) * Box(TIE[0], TIE[1], t + 2) for x in s.ties]
                across = 2 * y_tie + TIE[1]
                cuts += [at * Pos(x, 0, 0) * Box(TIE[0], across, 3.0) for x in s.ties]
        hole = thread(self.screw).hole("close").diameter
        cuts += [Pos(x, y, t / 2) * Cylinder(hole / 2, t + 2) for x, y in self.screws]
        if posts:
            body += posts
        return body - cuts


def electronics_tray(
    devices: Mapping[str, Spot],
    *,
    size: tuple[float, float],
    screws: Sequence[tuple[float, float]] | None = None,
    screw: str = "10-32",
    thickness: float = 4.0,
    lift: float = 8.0,
    material: str = "PETG",
    name: str = "electronics tray",
) -> Assembly:
    """A printed tray carrying ``devices``, centred on its own origin with its underside at z=0.

    ``screws`` are the holes that hold the tray down; the default is one 8 mm in from each corner. Raises
    ``ValueError`` when two devices overlap or one hangs over the edge.
    """
    seats = tuple(seat_for(n, spot) for n, spot in devices.items())
    half = (size[0] / 2, size[1] / 2)
    if screws is None:
        screws = [(sx * (half[0] - 8), sy * (half[1] - 8)) for sx, sy in _CORNERS]
    _refuse_clashes(seats, half, screws, thread(screw).hole("close").diameter)
    unit = Assembly(name)
    tray = unit.add(
        ElectronicsTray(
            size=size, seats=seats, screws=tuple(screws), screw=screw, thickness=thickness, lift=lift,
            material=material, name=name,
        ),
        "tray", at=Frame.identity(),
    )  # fmt: skip
    for n, spot in devices.items():
        node = unit.add(spot.device, n)
        unit.mount(node["mount"], tray[f"seat_{n}"])
        if getattr(spot.device, "provisional", False):
            unit.notes.append(
                f"{spot.device.description} is provisional: check it before printing this tray."
            )
        if guesses := getattr(spot.device, "guesses", list)():
            unit.notes.append(f"{spot.device.description}: not in the catalog: {'; '.join(guesses)}.")
    for seat in seats:
        if seat.ties and not _notches(devices[seat.name].device):
            unit.notes.append(
                f"{devices[seat.name].device.description}: the catalog has no cable-tie notches for it, so "
                "the place of the ties is our choice. Check on the real part that they cover no connector."
            )
    unit.expose("mount", tray["mount"])
    unit.expose("top", tray["top"])
    return unit


def _refuse_clashes(
    seats: Sequence[Seat], half: tuple[float, float], screws: Sequence[tuple[float, float]], hole: float
) -> None:
    for i, a in enumerate(seats):
        reach = [max(abs(x) for x, _ in a.corners()), max(abs(y) for _, y in a.corners())]
        if reach[0] > half[0] + 1e-6 or reach[1] > half[1] + 1e-6:
            need = f"{2 * reach[0]:.0f} x {2 * reach[1]:.0f} mm"
            raise ValueError(f"{a.name} hangs over the edge of the tray: it needs at least {need}")
        for b in seats[i + 1 :]:
            if _overlap(a.corners(), b.corners()):
                raise ValueError(f"{a.name} and {b.name} are in the same place on the tray; move one")
        at = Frame.at(a.x, a.y).turned(a.turn)
        posts = [at.point((x, y, 0)) for x, y in a.holes]
        for x, y in screws:
            r = hole  # half a washer: about one hole diameter
            if any(math.hypot(px - x, py - y) < a.post / 2 + r for px, py, _ in posts):
                raise ValueError(
                    f"a post for {a.name} is too close to the tray's screw at ({x:.0f}, {y:.0f}): make the "
                    "tray larger, or pass screws=[...]"
                )
            box = [(x - r, y - r), (x + r, y - r), (x + r, y + r), (x - r, y + r)]
            if _overlap(a.corners(), box):
                raise ValueError(f"{a.name} covers the tray's screw at ({x:.0f}, {y:.0f}); pass screws=[...]")


def _overlap(a: Sequence[tuple[float, float]], b: Sequence[tuple[float, float]]) -> bool:
    """Whether two convex shapes share area: true unless some edge direction separates them."""
    for shape in (a, b):
        for (x0, y0), (x1, y1) in zip(shape, [*shape[1:], shape[0]], strict=True):
            nx, ny = y1 - y0, x0 - x1
            one = [nx * x + ny * y for x, y in a]
            two = [nx * x + ny * y for x, y in b]
            slack = 1e-6 * math.hypot(nx, ny)
            if max(one) <= min(two) + slack or max(two) <= min(one) + slack:
                return False
    return True


def cradle(
    device: Part, *, name: str | None = None, screw: str = "10-32", material: str = "PETG"
) -> Assembly:
    """A small tray for one device, with a screw tab at each side. The two screws are on the X=0 line."""
    seat = seat_for("device", Spot(device, 0, 0))
    hole = thread(screw).hole("close").diameter
    tab = 2 * hole + 4
    length = seat.size[0] + (2 * POST_WALL if seat.holes else 0)
    width = seat.size[1] + 2 * (tab + LIP[0] + 1)
    y = width / 2 - tab / 2
    label = name or f"cradle for {device.description}"
    return electronics_tray(
        {"device": Spot(device, 0, 0)}, size=(length, width), screws=[(0, -y), (0, y)], screw=screw,
        material=material, name=label,
    )  # fmt: skip
