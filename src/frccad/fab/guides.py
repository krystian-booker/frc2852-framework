"""Printed drill guides made from a part's own holes.

::

    from frccad.fab import check_guides, drill_guides

    guides = drill_guides(tube)                    # as many guides as the holes need
    report = check_guides(tube, guides, team)      # measured on the solids, not on the hole list
    guides[0].write_stl(Path("out/guide.stl"))

Real 1 x 2 in tube varies by up to 0.035 in, so a guide never relies on a close slip fit. Every guide sits
on **one datum face**, is pushed against **one datum wall** and **one end stop**, and is clamped there.
A guide knows the key of the part it was made for. After a design change the key differs and the old guide
is an error.

Inside a guide, X runs away from the datum end, Z points out of the drilled face, and Z=0 is the
surface of the work. That is the drilled face's own frame, so hole positions need no conversion.
"""

from __future__ import annotations

import math
from collections import Counter
from collections.abc import Mapping
from dataclasses import dataclass
from typing import TYPE_CHECKING, Any, ClassVar, Literal

from frccad.catalog.registry import component
from frccad.checks.manufacturing import drill_for, thread
from frccad.core.features import MadePart
from frccad.core.frames import AXES, Frame
from frccad.core.interfaces import Bore, Face, Interface, Profile
from frccad.core.part import LOD
from frccad.fab.printed import PrintedTool, box, cone, engrave, hexagon, join, rod
from frccad.fab.shop import DrillBushing, drill_bushing, tag_words
from frccad.parts.bought import BoughtPart
from frccad.parts.fasteners import Nut, Screw
from frccad.units import inch, to_inch
from frccad.values import MissingDataError

if TYPE_CHECKING:
    from build123d.topology import Compound, Solid

    Body = Solid | Compound

Style = Literal["clip_on", "slip_on", "corner"]
Use = Literal["drill", "pilot", "pin"]
# How a guide finds its place: against the work's own end or edges, by a pin in a hole that another guide has
# drilled, or by a hole that was marked and drilled by hand, and a line to turn it to.
Locate = Literal["stop", "pin", "hole"]

# Sizes of the printed guide itself, in mm. They are design choices, not measurements of anything.
MIN_WEB = 2.4  # plastic between two pockets: six 0.4 mm lines
EDGE = 3.6  # plastic outside a pocket
LEDGE = 2.0  # plastic under a bushing, which takes the push of the drill
MOUTH = 0.6  # chamfer where a bushing goes in, because the first printed layers spread inwards
STOP = 8.0  # thickness of the end stop
SIDE = 8.0  # thickness of the datum wall
CONTACT = 10.0  # depth of the datum wall. Tube is truest near its corners, so contact stays there
RELIEF = inch(1 / 16)  # clear of the tube's outside corner radius and saw burrs
LAND = 4.0  # width of the two rails that sit on the work
PAD = 24.0  # length of clear roof for a clamp foot
EAR = 26.0  # length of a clamp ear
SCREW_TIP = 2.5  # half the width of a 10-32 clamp screw
SCREW_DOWN = 6.0  # clamp screws press this far below the drilled face, opposite the datum wall
FINGER_FORCE = 300.0  # N: a clamp screw turned hard by hand, estimated; ears are sized for it
WEAK_WAY = 0.25  # strength across print layers as a share of datasheet strength, docs/research/09 2.1


@dataclass(frozen=True, slots=True)
class Station:
    """One bushing. ``x`` and ``y`` are on the work's surface, in the frame of the wall that holds it."""

    wall: str  # "+Z" is the drilled face under the roof; "-Z", "+Y" and "-Y" are the other sides
    x: float
    y: float
    finished: float  # diameter of the finished hole
    bushing: str  # catalog part number
    use: Use = "drill"
    both: bool = False  # the drill goes on through the far wall of the tube

    @property
    def part(self) -> DrillBushing:
        return drill_bushing(self.bushing)

    @property
    def signature(self) -> tuple[Any, ...]:
        return (
            self.wall,
            round(self.x, 3),
            round(self.y, 3),
            round(self.finished, 3),
            self.bushing,
            self.use,
            self.both,
        )


@dataclass(frozen=True, slots=True)
class Setup:
    """One place where the guide is used. Repeated patterns have several setups of one guide."""

    face: str  # the part's face under the roof
    end: Literal["start", "end"] = "start"
    shift: float = 0.0  # from that end of the part to the guide's own X=0
    locate: Locate = "stop"
    chain: int = 0  # how many times the guide has been moved along by a pin to get here
    tags: tuple[str, ...] = ()  # the hole label under each bushing, in station order. "hole": by hand first


@dataclass(eq=False, kw_only=True)
class DrillGuide(PrintedTool):
    """What every guide shares: bushings, setups, and the key of the part it belongs to."""

    made_for: str
    part_id: str
    stations: tuple[Station, ...]
    setups: tuple[Setup, ...]
    chip_gap: float  # from the work to the plastic under the bushings
    roof: float  # from that plastic to the top of the guide
    press: float  # added to the bushing's body size to get the pocket size, from the printer profile
    slip: float  # clearance for parts that must slide

    why: ClassVar[str] = "Places holes to about 0.3 mm with a hand drill, and the same way every time."

    @property
    def revision(self) -> str:
        """The part version engraved on the guide. It must match the drawing."""
        return self.made_for[:6].upper()

    @property
    def top(self) -> float:
        return self.chip_gap + self.roof

    @property
    def description(self) -> str:
        where = ", ".join(dict.fromkeys(s.face for s in self.setups))
        return self.name or f"drill guide for {self.part_id or 'part'} {self.revision}, {where}"

    # Where things are ----------------------------------------------------------------------------------

    def wall_frame(self, wall: str) -> Frame:
        """The work's surface under one wall: X along the work, Z out of it."""
        return Frame.identity()

    def pocket(self, station: Station) -> Frame:
        """The top of a bushing pocket, with Z pointing down the drill's path."""
        return self.wall_frame(station.wall).shifted(station.x, station.y, self.top).flipped()

    def place(self, part: MadePart, setup: Setup) -> Frame:
        """Where the guide sits on the part, in the part's coordinates."""
        frame = part.faces()[setup.face]
        if setup.end == "start":
            return frame.shifted(x=setup.shift)
        return frame.shifted(x=float(part.stock()["length"]) - setup.shift).turned(180)

    def face_under(self, part: MadePart, at: Frame, station: Station) -> str:
        """The part's face under a bushing, when the guide is at ``at`` in the part's coordinates."""
        way, faces = at.direction(self.wall_frame(station.wall).z_axis), part.faces()
        return max(faces, key=lambda f: sum(a * b for a, b in zip(faces[f].z_axis, way, strict=True)))

    def interfaces(self) -> Mapping[str, Interface]:
        """``seat`` meets the drilled face. Each bushing pocket is a bore named by its number."""
        out = {"seat": Interface("seat", Frame.identity().flipped(), Face())}
        for i, s in enumerate(self.stations, 1):
            bore = Bore(Profile.ROUND, s.part.body + self.press, s.part.length)
            out[f"bushing{i}"] = Interface(f"bushing{i}", self.pocket(s), bore, s.use)
        for i, (x, y) in enumerate(self.clamp_pads(), 1):
            out[f"clamp{i}"] = Interface(f"clamp{i}", Frame.at(x, y, self.top), Face(PAD, PAD))
        return out

    def clamp_pads(self) -> tuple[tuple[float, float], ...]:
        """Flat places on the roof for a clamp foot."""
        return ()

    def presses(self) -> list[tuple[str, Frame]]:
        """Where a clamp foot or a clamp screw pushes on the work: on its surface, with Z pointing out."""
        return [("CLAMP mark", Frame.at(x, y)) for x, y in self.clamp_pads()]

    def rests_on(self) -> dict[str, tuple[float, float, float]]:
        """What locates the guide, and which way it is pushed to get there."""
        return {"the drilled face": (0, 0, -1)}

    def print_frame(self) -> Frame:
        """Roof down on the bed: bushing axes are vertical and nothing overhangs."""
        return Frame.rotation("+X", 180)

    # Geometry the guides share -------------------------------------------------------------------------

    def _pocket_cuts(self) -> list[Any]:
        """A pocket with a sloped floor. The slope prints without support and stops the bushing."""
        out = []
        for s in self.stations:
            at, b = self.wall_frame(s.wall).shifted(s.x, s.y), s.part
            wide, narrow = b.body + self.press, b.bore + 1.8
            floor = self.top - b.length
            slope = (wide - narrow) / 2
            out += [
                rod(at, wide, (floor, self.top + 1)),
                cone(at, narrow, wide, (floor - slope, floor)),
                rod(at, narrow, (-0.5, floor)),
                cone(at, wide, wide + 2 * MOUTH, (self.top - MOUTH, self.top + 0.001)),
            ]
        return out

    def _labels(self) -> list[Any]:
        return []

    def _text(self) -> list[Any]:
        return self._labels() if self.engraved else []

    def _legend(self) -> str:
        """Which drill goes in which bushing: by letter, or by hole where one letter has two drills."""
        if len(self.setups) != 1:
            return "+".join(sorted({drill_for(s.part.bore).name for s in self.stations}))
        sizes: dict[str, dict[str, list[str]]] = {}
        for s, tag in zip(self.stations, self.setups[0].tags, strict=True):
            name = drill_for(s.part.bore).name
            sizes.setdefault(tag.rstrip("0123456789"), {}).setdefault(name, []).append(tag)
        out = []
        for letter, drills in sorted(sizes.items()):
            for name, tags in drills.items():
                out.append(f"{letter if len(drills) == 1 else '+'.join(tags)}={name}")
        return " ".join(out)

    def _names(self) -> list[str]:
        """What to engrave beside each bushing: its hole, or its drill when the guide has several places."""
        if len(self.setups) == 1:
            named = list(self.setups[0].tags)
        else:
            named = [drill_for(s.part.bore).name for s in self.stations]
        return ["PIN" if s.use == "pin" else t for s, t in zip(self.stations, named, strict=True)]

    def fittings(self) -> list[BoughtPart]:
        """What to buy for this guide: its bushings, and its clamp screws with a nut for each."""
        return [s.part for s in self.stations]

    def hardware(self) -> list[str]:
        """What to put into the print before it is used."""
        counts = Counter(
            f"{p.description}, McMaster-Carr {p.part_number}"
            if isinstance(p, DrillBushing)
            else p.description
            for p in self.fittings()
        )
        return [f"{n} x {text}" for text, n in counts.items()]


def _clamps(name: str, count: int, reach: float) -> list[BoughtPart]:
    """Screws of the first length a maker lists that reaches, each with a plain nut."""
    long = min((v for v in Screw.lengths(name) if v >= reach), default=None)
    if long is None:
        raise MissingDataError(f"a {name} socket head screw at least {to_inch(reach):.2f} in long", "catalog")
    return [*[Screw(thread=name, length=long)] * count, *[Nut(thread=name, style="plain")] * count]


# Tube -------------------------------------------------------------------------------------------------


@dataclass(eq=False, kw_only=True)
class TubeGuide(DrillGuide):
    """A guide for rectangular tube.

    * ``clip_on``: roof, datum wall and clamp ears. Drops on anywhere; two screws push the tube home.
    * ``slip_on``: a closed sleeve that slides on from the end. It can hold bushings on opposite sides.
    * ``corner``: roof and datum wall only. Fits any tube; needs two shop clamps.
    """

    style: Style
    across: float  # nominal tube size across the drilled face
    depth: float  # nominal tube size behind it
    datum_wall: Literal["+Y", "-Y"]
    datum_face: str  # the part's name for the face that the datum wall touches, at the first setup
    span: float
    has_stop: bool
    slack: float  # room between the biggest tube and the clamp side
    screws: tuple[float, ...] = ()  # X of each clamp screw
    pads: tuple[tuple[float, float], ...] = ()  # places on the roof for a clamp foot
    clamp_thread: str = "10-32"

    @property
    def _side(self) -> int:
        """+1 when the datum wall is on +Y."""
        return 1 if self.datum_wall == "+Y" else -1

    @property
    def _clamp_wall(self) -> str:
        return "-Y" if self.datum_wall == "+Y" else "+Y"

    @property
    def _back(self) -> float:
        """Lowest X of the guide."""
        return -STOP if self.has_stop else 0.0

    @property
    def ear(self) -> float:
        return _ear_thickness(self.material, self.chip_gap)

    def _walls(self) -> set[str]:
        return {s.wall for s in self.stations}

    def _half(self, wall: str) -> float:
        return (self.across if wall in {"+Z", "-Z"} else self.depth) / 2

    def wall_frame(self, wall: str) -> Frame:
        out = {"+Z": (0, 0, 0), "-Z": (0, 0, -self.depth), "+Y": (0, self.across / 2, -self.depth / 2),
               "-Y": (0, -self.across / 2, -self.depth / 2)}  # fmt: skip
        return Frame.looking(out[wall], AXES[wall], "+X")

    def clamp_pads(self) -> tuple[tuple[float, float], ...]:
        return self.pads

    def presses(self) -> list[tuple[str, Frame]]:
        return super().presses() + [("clamp screw", at) for at in self._screw_seats()]

    def interfaces(self) -> Mapping[str, Interface]:
        out = dict(super().interfaces())
        s, middle = self._side, -self.depth / 2
        wall = Frame.looking((0, s * self.across / 2, middle), (0, -s, 0), "+X")
        out["datum"] = Interface("datum", wall, Face(self.span, CONTACT), "pushed against the tube's side")
        if self.has_stop:
            stop = Interface("stop", Frame.looking((0, 0, middle), "+X", "+Y"), Face(self.across, CONTACT))
            out["stop"] = stop
        return out

    def rests_on(self) -> dict[str, tuple[float, float, float]]:
        out = super().rests_on() | {"the datum wall": (0, -self._side, 0)}
        return out | {"the end stop": (1, 0, 0)} if self.has_stop else out

    def print_frame(self) -> Frame:
        """A sleeve stands on its stop. Open guides lie on their roof."""
        if self.style == "slip_on":
            return Frame.rotation("+Y", -90)
        return super().print_frame()

    def fittings(self) -> list[BoughtPart]:
        out = super().fittings()
        if self.screws:
            out += _clamps(self.clamp_thread, len(self._screw_seats()), self.ear + self.slack + 12)
        return out

    def _screw_seats(self) -> list[Frame]:
        """Each clamp screw's axis: origin on the nominal tube surface, Z pointing away from the tube."""
        side = Frame.looking((0, -self._side * self.across / 2, -SCREW_DOWN), AXES[self._clamp_wall], "+X")
        out = [side.shifted(x=x) for x in self.screws]
        if self.style == "slip_on":
            under = self.wall_frame("-Z")
            out += [under.shifted(x=x) for x in self.screws if self._clear_of("-Z", x)]
        return out

    def _clear_of(self, wall: str, x: float) -> bool:
        return all(abs(s.x - x) > 12 for s in self.stations if s.wall == wall)

    def _outer(self, wall: str) -> float:
        """Thickness from the nominal tube surface to the outside of one wall."""
        if wall in self._walls() or wall == "+Z":
            return self.top
        if wall == self.datum_wall:
            return SIDE
        return self.slack + self.ear

    def build(self, lod: LOD) -> Body:
        solids = self._plates()
        body = join(solids) - self._relief()
        extra = self._ears() if self.style == "clip_on" else []
        if extra:
            body = body + extra
        return body - [*self._pocket_cuts(), *self._screw_cuts(), *self._text()]

    def _plates(self) -> list[Any]:
        """The walls, before anything is cut away."""
        me, s, x = Frame.identity(), self._side, (self._back, self.span)
        a, d, closed = self.across / 2, self.depth, self.style == "slip_on"
        datum_out = s * (a + self._outer(self.datum_wall))
        reach = [a] + [
            abs(t.y) + (t.part.body + self.press) / 2 + EDGE
            for t in self.stations
            if t.wall == "+Z" and t.y * s < 0
        ]
        clamp_out = -s * (a + self._outer(self._clamp_wall) if closed else max(reach))
        floor = -(d + self._outer("-Z")) if closed else -d
        plate_datum = self.datum_wall in self._walls()
        low = floor if closed else (-d if plate_datum else -CONTACT)
        out = [box(me, x, (datum_out, clamp_out), (self.chip_gap, self.top))]
        inner = self.chip_gap if plate_datum else 0.0
        out.append(box(me, x, (s * (a + inner), datum_out), (low, self.top)))
        if closed:
            side = self.chip_gap if self._clamp_wall in self._walls() else self.slack
            under = self.chip_gap if "-Z" in self._walls() else self.slack
            out.append(box(me, x, (-s * (a + side), clamp_out), (floor, self.top)))
            out.append(box(me, x, (datum_out, clamp_out), (floor, -d - under)))
        out += self._lands("+Z")
        if plate_datum:
            out += self._lands(self.datum_wall)
        if self.has_stop:
            out.append(box(me, (-STOP, 0), (datum_out, -s * a), (-CONTACT, self.top)))
        return out

    def _lands(self, wall: str) -> list[Any]:
        """Two rails that touch the work near its corners, with the chip gap between them."""
        at, half = self.wall_frame(wall), self._half(wall)
        rail = (half - RELIEF - LAND, half - RELIEF)
        x, z = (self._back, self.span), (0.0, self.chip_gap + 0.5)
        return [box(at, x, rail, z), box(at, x, (-rail[1], -rail[0]), z)]

    def _relief(self) -> list[Any]:
        """Room for chips, burrs and a look at the tube's end."""
        me, s, a = Frame.identity(), self._side, self.across / 2
        out = []
        for t in self.stations:
            if t.wall not in {"+Z", self.datum_wall}:
                continue
            at = self.wall_frame(t.wall).shifted(t.x, t.y)
            wide = max(t.part.body + 2.0, 2.2 * t.part.bore)
            out.append(rod(at, wide, (-0.5, self.chip_gap)))
            away = -s if t.wall == "+Z" else (1 if self.wall_frame(t.wall).y_axis[2] < 0 else -1)
            edge = away * (self._half(t.wall) + 0.01) - t.y
            if self.style == "slip_on" and t.wall == "+Z" and self._window_fits(t):
                edge = away * (a + self._outer(self._clamp_wall) + 1) - t.y
            out.append(box(at, (-t.part.bore, t.part.bore), (0, edge), (-0.5, self.chip_gap)))
        if self.has_stop:
            low = -CONTACT - 1
            out.append(box(me, (-STOP - 1, 0), (-0.45 * a, 0.45 * a), (low, self.chip_gap)))
            out.append(rod(Frame.at(0, s * a, 0), 2.4, (low, self.chip_gap)))
        if self.style == "slip_on":
            deep = (-self.depth - self.slack - 0.01, -CONTACT)
            if self.datum_wall not in self._walls():
                out.append(box(me, (self._back - 1, self.span + 1), (s * a, s * (a + 0.8)), deep))
        return out

    def _window_fits(self, station: Station) -> bool:
        """Whether a chip window here leaves enough wall to its neighbours."""
        near = [abs(t.x - station.x) for t in self.stations if t.wall == "+Z" and abs(t.x - station.x) > 0.01]
        return min(near, default=99.0) - 2 * station.part.bore >= 3.0

    def _ears(self) -> list[Any]:
        a, s, low = self.across / 2, self._side, -(SCREW_DOWN + self._nut()[0] / math.sqrt(3) + 4.0)
        y = (-s * (a + self.slack), -s * (a + self.slack + self.ear))
        bridge = (-s * (a - 1), y[1])  # joins the ear to the roof, above the chip gap
        out = []
        for x in self.screws:
            span = (max(self._back, x - EAR / 2), min(self.span, x + EAR / 2))
            out.append(box(Frame.identity(), span, y, (low, self.top)))
            out.append(box(Frame.identity(), span, bridge, (self.chip_gap, self.top)))
        return out

    def _nut(self) -> tuple[float, float]:
        """(across flats, thickness) of the clamp nut, largest size."""
        row = component("generic.hex-nut-inch").option(size=self.clamp_thread)
        return inch(row["across_flats_max_in"]), inch(row["thickness_max_in"])

    def _screw_cuts(self) -> list[Any]:
        """A clearance hole and a nut pocket that opens towards the tube, so the nut cannot pull out."""
        if not self.screws:
            return []
        flats, thick = self._nut()
        hole = thread(self.clamp_thread).free_hole + self.slip
        out = []
        for at in self._screw_seats():
            down = at.z_axis[2] < -0.5
            inside = self.chip_gap if (("-Z" if down else self._clamp_wall) in self._walls()) else self.slack
            out.append(rod(at, hole, (inside - 1, inside + self.top + self.ear)))
            out.append(hexagon(at, flats + self.slip, (inside - 1, inside + thick + 0.6)))
        return out

    # Labels --------------------------------------------------------------------------------------------

    def _labels(self) -> list[Any]:
        s, a = self._side, self.across / 2
        first = self.setups[0]
        end = f"{first.end.upper()} END" if self.has_stop else f"TO {first.end.upper()}"
        faces = "+".join(dict.fromkeys(x.face.upper() for x in self.setups))
        lines = [f"{faces} FACE", f"{self.part_id} {self.revision}".strip(), end, self._legend()]
        out = []
        plate_datum = self.datum_wall in self._walls()
        length = self.span - self._back
        middle = (self.span + self._back) / 2
        if plate_datum:
            strip = Frame.at(middle, s * (a + self.top / 2 + 1), self.top)
            out += engrave(lines, strip, (length - 6, self.top - 4), 5.0)
        else:
            low = -CONTACT if self.style != "slip_on" else -self.depth
            normal = (0.0, float(s), 0.0)
            at = Frame.looking((middle, s * (a + SIDE), (low + self.top) / 2), normal, (-s, 0, 0))
            out += engrave(lines, at, (length - 6, self.top - low - 3), 7.0)
        if self.has_stop:
            face = Frame.looking((-STOP, 0, self.chip_gap + self.roof / 2), "-X", "-Y")
            out += engrave([first.end.upper()], face, (self.across, self.roof - 4), 8.0)
        for x, y in self.clamp_pads():
            out += engrave(["CLAMP"], Frame.at(x, y, self.top), (PAD - 4, self.across - 4), 5.0)
        if "-Z" in self._walls():
            # Over the clamp side, clear of the bushings and of the clamp screws.
            strip = s * (a + self._outer(self._clamp_wall) / 2)
            under = self.wall_frame("-Z").shifted((self.span + self._back) / 2, strip, self.top)
            out += engrave(["FAR SIDE"], under, (length - 6, self._outer(self._clamp_wall) - 3), 6.0)
        return out + self._station_labels()

    def _station_labels(self) -> list[Any]:
        """The hole label beside each bushing. On the roof and the floor it is over the datum wall.

        Where several bushings share a place along the tube, the one nearest to the datum wall comes first.
        """
        named = self._names()
        out: list[Any] = []
        width = SIDE if self.datum_wall not in self._walls() else 7.0
        for wall, way in (("+Z", self._side), ("-Z", -self._side)):
            columns: dict[float, list[str]] = {}
            over = [(s, t) for s, t in zip(self.stations, named, strict=True) if s.wall == wall]
            for station, tag in sorted(over, key=lambda i: -way * i[0].y):
                columns.setdefault(round(station.x, 1), []).append(tag)
            at = self.wall_frame(wall).shifted(y=way * (self.across / 2 + SIDE / 2 - 0.5), z=self.top)
            for x, tags in columns.items():
                room = min([abs(x - o) for o in columns if o != x] or [30.0])
                out += engrave(
                    [tag_words(tags, "-")], at.shifted(x=x), (max(room - 1.5, 6), width - 1.5), 5.0, 2.5
                )
        for station, tag in zip(self.stations, named, strict=True):
            if station.wall in {"+Y", "-Y"}:
                beside = station.y + (station.part.head or (station.part.body, 0))[0] / 2 + 3.5
                at = self.wall_frame(station.wall).shifted(station.x, beside, self.top)
                out += engrave([tag], at, (12, 6), 5.0, 2.5)
        return out


def _ear_thickness(material: str, gap: float) -> float:
    """Thick enough that a hand-tight clamp screw does not snap the ear off along a print layer."""
    strength = print_strength(material) * WEAK_WAY / 1.3
    moment = FINGER_FORCE * (SCREW_DOWN + gap)
    return max(10.0, math.sqrt(6 * moment / (EAR * strength)))


def print_strength(material: str) -> float:
    """Datasheet strength in the plane of the layers, MPa."""
    names = {"PLA": "bambu.pla-basic", "PETG": "prusament.petg", "ASA": "prusament.asa", "ABS": "bambu.abs"}
    if material not in names:
        raise MissingDataError(f"print strength of {material}; use one of {', '.join(names)}", "drill guide")
    return component(names[material]).get("tensile_strength_xy")


# Plate ------------------------------------------------------------------------------------------------


@dataclass(eq=False, kw_only=True)
class PlateGuide(DrillGuide):
    """A guide that covers one corner of a plate, with a fence along its two datum edges.

    On a plate that is larger than the printer, more guides follow. Each has a fence along one of the edges
    and slides along it to a pin.

    A guide with no fence is for holes that are far from every edge. One hole is drilled by hand and takes the
    drill through this guide, and the side marked LINE is turned to a line that is drawn on the plate. All its
    holes are then right beside each other, and together as far off as that first hole.
    """

    thickness: float  # of the plate
    corner: tuple[float, float]  # where the roof starts, in the face's coordinates: for the first guide, the
    # place where the datum edges meet
    toward: tuple[int, int]  # which way the plate lies from that corner, such as (1, 1)
    edges: tuple[str, str]  # the names of the plate's edges at that corner, such as "left edge"
    size: tuple[float, float]  # how far the roof reaches from the corner
    pads: tuple[tuple[float, float], ...] = ()
    fences: tuple[bool, bool] = (True, True)  # along the first and the second datum edge

    def place(self, part: MadePart, setup: Setup) -> Frame:
        """A plate guide is drawn where it is used, so there is nothing to shift."""
        return part.faces()[setup.face]

    @property
    def fence(self) -> float:
        """How far the fence reaches down the plate's edge. It must not touch the drill table."""
        return min(0.7 * self.thickness, 8.0)

    @property
    def line(self) -> int | None:
        """Which of ``edges`` the side marked LINE is parallel to: the longer side. None with a fence."""
        return None if any(self.fences) else int(self.size[0] > self.size[1])

    def clamp_pads(self) -> tuple[tuple[float, float], ...]:
        return self.pads

    def rests_on(self) -> dict[str, tuple[float, float, float]]:
        ways = ((self.toward[0], 0, 0), (0, self.toward[1], 0))
        fenced = {f"the {e}": w for e, w, there in zip(self.edges, ways, self.fences, strict=True) if there}
        return super().rests_on() | fenced

    def interfaces(self) -> Mapping[str, Interface]:
        out = dict(super().interfaces())
        (x, y), (i, j) = self.corner, self.toward
        z = -self.fence / 2
        sides = {"datum_x": ((x, y + j * self.size[1] / 2, z), (i, 0, 0)),
                 "datum_y": ((x + i * self.size[0] / 2, y, z), (0, j, 0))}  # fmt: skip
        for (name, (at, way)), there in zip(sides.items(), self.fences, strict=True):
            if not there:
                continue
            out[name] = Interface(name, Frame.looking(at, way), Face(), "pushed against the plate's edge")
        return out

    def build(self, lod: LOD) -> Body:
        at = Frame.at(self.corner[0], self.corner[1])
        (i, j), (dx, dy) = self.toward, self.size
        before = [SIDE if there else 0.0 for there in self.fences]
        x, y = (-i * before[0], i * dx), (-j * before[1], j * dy)
        gap, over = self.chip_gap, self.chip_gap + 0.5
        solids = [box(at, x, y, (gap, self.top))]
        if self.fences[0]:
            solids.append(box(at, (-i * SIDE, 0), y, (-self.fence, self.top)))
        if self.fences[1]:
            solids.append(box(at, x, (-j * SIDE, 0), (-self.fence, self.top)))
        near = RELIEF if any(self.fences) else 0.0  # the LINE side goes right down to the plate
        far = near + LAND
        solids += [
            box(at, (i * near, i * far), (j * near, j * dy), (0, over)),
            box(at, (i * near, i * dx), (j * near, j * far), (0, over)),
            box(at, (i * (dx - LAND), i * dx), (j * near, j * dy), (0, over)),
            box(at, (i * near, i * dx), (j * (dy - LAND), j * dy), (0, over)),
        ]
        burr = [rod(at, 2.4, (-self.fence - 1, gap))] if all(self.fences) else []
        body = join(solids) - [*burr, *self._chip_room()]
        return body - [*self._pocket_cuts(), *self._text()]

    def _chip_room(self) -> list[Any]:
        """A pocket at each hole, and a slot from it to the nearer open side."""
        out = []
        for s in self.stations:
            at = Frame.at(s.x, s.y)
            b = s.part
            out.append(rod(at, max(b.body + 2.0, 2.2 * b.bore), (-0.5, self.chip_gap)))
            to_x = self.corner[0] + self.toward[0] * (self.size[0] + 1) - s.x
            to_y = self.corner[1] + self.toward[1] * (self.size[1] + 1) - s.y
            if abs(to_x) <= abs(to_y):
                out.append(box(at, (0, to_x), (-b.bore, b.bore), (-0.5, self.chip_gap)))
            else:
                out.append(box(at, (-b.bore, b.bore), (0, to_y), (-0.5, self.chip_gap)))
        return out

    def _labels(self) -> list[Any]:
        (cx, cy), (i, j), (dx, dy) = self.corner, self.toward, self.size
        face = self.setups[0].face.upper()
        line = f"{self.part_id} {self.revision} {face} FACE  {self._legend()}".strip()
        x, y = cx + i * (dx - SIDE) / 2, cy + j * (dy - SIDE) / 2
        tall = self.top + self.fence - 3
        front = Frame.at(x, cy - j * SIDE / 2, self.top)
        side = Frame.at(cx - i * SIDE / 2, y, self.top).turned(90)
        # The name of an edge goes on the outside of its fence when the top is needed for the other text.
        outside = [
            Frame.looking((cx - i * SIDE, y, (self.top - self.fence) / 2), (-i, 0, 0), (0, -i, 0)),
            Frame.looking((x, cy - j * SIDE, (self.top - self.fence) / 2), (0, -j, 0), (j, 0, 0)),
        ]
        out: list[Any] = []
        first = [0.0, 0.0]  # where the room for the names of the holes starts, along both edges
        if self.line is not None:
            band, long = LAND + EDGE - 1, max(dx, dy)  # clear of every bushing
            first[self.line] = band + 2
            z = (self.chip_gap + self.top) / 2
            if self.line == 0:
                here = Frame.at(cx + i * band / 2, cy + j * dy / 2, self.top).turned(90)
                back = Frame.looking((cx + i * dx, cy + j * dy / 2, z), (i, 0, 0), (0, i, 0))
            else:
                here = Frame.at(cx + i * dx / 2, cy + j * band / 2, self.top)
                back = Frame.looking((cx + i * dx / 2, cy + j * dy, z), (0, j, 0), (-j, 0, 0))
            out += engrave(["LINE      LINE      LINE"], here, (long - 4, band - 1), 5.0)
            out += engrave([line], back, (long - 4, self.roof - 2), 6.0)
        elif self.fences[1]:
            out += engrave([line], front, (dx, SIDE - 2), 5.0)
            out += engrave([self.edges[1].upper()], outside[1], (dx, tall), 6.0)
            if self.fences[0]:
                out += engrave([self.edges[0].upper()], side, (dy, SIDE - 2), 5.0)
        else:
            out += engrave([line], side, (dy, SIDE - 2), 5.0)
            out += engrave([self.edges[0].upper()], outside[0], (dy, tall), 6.0)
        for px, py in self.pads:
            out += engrave(["CLAMP"], Frame.at(px, py, self.top), (PAD - 6, PAD - 6), 5.0)
        for s, tag in zip(self.stations, self._names(), strict=True):
            r = (s.part.head or (s.part.body, 0))[0] / 2 + 3.2
            for tx, ty in ((0, r), (0, -r), (r + 1.5, 0), (-r - 1.5, 0)):
                x, y = s.x + tx, s.y + ty
                inside = first[0] < i * (x - cx) < dx - 3 and first[1] < j * (y - cy) < dy - 3
                clear = all(math.hypot(o.x - x, o.y - y) > o.part.body / 2 + 3 for o in self.stations)
                if inside and clear:
                    out += engrave([tag], Frame.at(x, y, self.top), (9, 5), 4.0, 2.5)
                    break
        return out


# Hex shaft --------------------------------------------------------------------------------------------


@dataclass(eq=False, kw_only=True)
class ShaftGuide(DrillGuide):
    """A V-block with a bushing over it, for drilling across a hex shaft.

    Two flats of the shaft sit in the V, so the hole goes through the middle of the shaft whatever its real
    size is. A screw from above holds it down.
    """

    across_flats: float
    span: float
    has_stop: bool
    screws: tuple[float, ...]
    peep: float  # hole in the end stop, to see that the shaft touches it. Smaller than the shaft's end
    clamp_thread: str = "10-32"

    why: ClassVar[str] = "A drill skates off a narrow hex flat. The V centres it, and the bushing holds it."

    @property
    def _back(self) -> float:
        return -STOP if self.has_stop else 0.0

    @property
    def _half_width(self) -> float:
        return self.across_flats / math.sqrt(3) + self.slip + 11.0

    def presses(self) -> list[tuple[str, Frame]]:
        return [("clamp screw", Frame.at(x)) for x in self.screws]

    def rests_on(self) -> dict[str, tuple[float, float, float]]:
        """The V stops the shaft going down or to either side."""
        out = {
            "the V": (0.0, 0.0, 1.0),
            "the V's left side": (0.0, 1.0, 0.0),
            "its right side": (0.0, -1.0, 0.0),
        }
        return out | {"the end stop": (1.0, 0.0, 0.0)} if self.has_stop else out

    def print_frame(self) -> Frame:
        """Standing on its base, with the bushing axis vertical."""
        return Frame.identity()

    def interfaces(self) -> Mapping[str, Interface]:
        out = dict(super().interfaces())
        axis = Frame.looking((0, 0, -self.across_flats / 2), "+X", "+Z")
        out["shaft"] = Interface("shaft", axis, Bore(Profile.HEX, self.across_flats, self.span), "V seat")
        if self.has_stop:
            out["stop"] = Interface("stop", axis, Face())
        return out

    def fittings(self) -> list[BoughtPart]:
        return super().fittings() + _clamps(self.clamp_thread, len(self.screws), self.top + 12)

    def build(self, lod: LOD) -> Body:
        from build123d import Plane, Polygon, extrude

        r, half = self.across_flats / 2, self._half_width
        x = (self._back, self.span)
        base = -2 * r - 1.5 - 6.0
        block = box(Frame.identity(), x, (-half, half), (base, self.top))
        wide = self.across_flats / math.sqrt(3) + self.slip
        sin, cos = math.sin(math.radians(120)), math.cos(math.radians(120))
        shoulder = (sin * wide - r) / -cos  # height above the axis where the V meets the side walls
        low = -r - 1.5
        narrow = (r - cos * low) / sin
        right = [(narrow, low), (wide, shoulder), (wide, r + self.chip_gap)]
        points = [*right, *((-y, z) for y, z in reversed(right))]
        plane = Plane(origin=(0, 0, -r), x_dir=(0, 1, 0), z_dir=(1, 0, 0))
        hollow = extrude(plane * Polygon(*points, align=None), self.span + 1)
        cuts = [hollow]
        if self.has_stop:
            cuts.append(rod(Frame.looking((0, 0, -r), "+X"), self.peep, (-STOP - 1, 1)))
        row = component("generic.hex-nut-inch").option(size=self.clamp_thread)
        flats, thick = inch(row["across_flats_max_in"]), inch(row["thickness_max_in"])
        for sx in self.screws:
            at = Frame.at(sx)
            cuts.append(rod(at, thread(self.clamp_thread).free_hole + self.slip, (-0.5, self.top + 1)))
            cuts.append(hexagon(at, flats + self.slip, (self.chip_gap - 1, self.chip_gap + thick + 0.6)))
        # The drill breaks out into a hole and not into the base, and the chips fall through it.
        cuts += [rod(Frame.at(s.x, s.y), s.part.bore + 3.0, (base - 1, -2 * r)) for s in self.stations]
        return block - [*cuts, *self._pocket_cuts(), *self._text()]

    def _labels(self) -> list[Any]:
        half = self._half_width
        places = list(dict.fromkeys(f"{s.end.upper()} {s.face.upper()}" for s in self.setups))
        where = " / ".join(places) if self.has_stop else f"TO {' / '.join(places)}"
        middle, length = (self.span + self._back) / 2, self.span - self._back - 4
        out = engrave(
            [f"{self.part_id} {self.revision}".strip(), where, self._legend()],
            Frame.looking((middle, -half, -self.across_flats / 2 + self.top / 2), "-Y", "+X"),
            (length, self.top + self.across_flats - 4), 7.0,
        )  # fmt: skip
        for s, tag in zip(self.stations, self._names(), strict=True):
            out += engrave([tag], Frame.at(s.x, -half + 4, self.top), (12, 6), 5.0, 2.5)
        return out
