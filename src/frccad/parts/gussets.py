"""Commercial gussets and tube plugs, with the hole patterns of the real parts.

    from frccad.parts.gussets import Gusset, TubePlug

    corner = asm.add(Gusset(kind="90deg"), "corner")
    asm.mount(corner["mount"], rail["top"].shifted(x=inch(0.5)))   # its corner hole sits on the ref
    rivet(asm, corner["top"], through=[rail, crossbar])

Shapes are REV's 1 in brackets for 1 in wide tube faces. WCP's flat gussets share the 1/2 in hole pitch and
thickness, but WCP does not publish hole positions, so they are not modelled.

Gusset coordinates: the hole at (0, 0) is where the centrelines of the two tubes cross. The first leg runs
along -X. The plate lies between z=0 (``mount``) and its thickness (``top``). Both faces carry the full hole
pattern, so mount ``top`` instead of ``mount`` to use the gusset the other way up.
"""

from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass
from typing import TYPE_CHECKING, Any, ClassVar

from frccad.catalog.materials import density
from frccad.catalog.registry import catalog, component
from frccad.core.frames import Frame
from frccad.core.interfaces import Face, Hole, HolePattern, Interface
from frccad.core.part import MassProperties
from frccad.parts.bought import BoughtPart
from frccad.parts.fasteners import row_value, thread
from frccad.units import inch, to_internal
from frccad.values import MissingDataError, Sourced, Status

if TYPE_CHECKING:
    from build123d.topology import Compound, Solid

    Body = Solid | Compound

Points = tuple[tuple[float, float], ...]

_BRACKETS = "rev.1in-brackets"
_BRACKET_SHAPES = "rev.1in-bracket-shapes"  # hole lists and outlines measured from REV's CAD
_PLUGS = "rev.maxtube-endcaps"
_PLUG_SHAPES = "rev.maxtube-endcap-shapes"


def _base_number(part_number: str) -> str:
    """``REV-21-2296-PK2`` and ``REV-21-2296`` are the same shape; the suffix is the pack size."""
    return part_number.partition("-PK")[0]


def _shape_row(component_id: str, part_number: str) -> dict[str, Any] | None:
    owner = catalog().get(component_id)
    rows = owner.record.options if owner else []
    return next((r for r in rows if r["part_number"] == _base_number(part_number)), None)


def _points(values: list[list[float]], unit: str) -> Points:
    return tuple((to_internal(x, unit), to_internal(y, unit)) for x, y in values)


@dataclass(eq=False, kw_only=True)
class Gusset(BoughtPart):
    """A flat REV bracket, chosen by ``kind`` ("90deg", "T-Shape", ...) or by ``part_number``.

    ``Gusset.kinds()`` lists every shape whose hole positions are known.
    """

    component_id: str = _BRACKETS
    kind: str = ""

    def __post_init__(self) -> None:
        if not self.kind and not self.part_number:
            raise ValueError(f"give a gusset a kind: {', '.join(self.kinds())}")
        if self.kind:
            names = {_shape_name(o["name"]): o["part_number"] for o in component(_BRACKETS).record.options}
            if self.kind not in names:
                raise MissingDataError(f"kind {self.kind!r}; known: {', '.join(self.kinds())}", _BRACKETS)
            self.part_number = names[self.kind]
        else:
            self.kind = _shape_name(self.option["name"])
        self.holes  # noqa: B018 - fail now if nobody has recorded this shape's holes

    @classmethod
    def kinds(cls) -> list[str]:
        """The shapes that can be used: those with recorded hole positions."""
        out = []
        for option in component(_BRACKETS).record.options:
            if _hole_list(option["part_number"]) is not None:
                out.append(_shape_name(option["name"]))
        return out

    @property
    def holes(self) -> Points:
        """Hole centres in gusset coordinates, in the maker's order."""
        found = _hole_list(self.part_number or "")
        if found is None:
            raise MissingDataError(f"hole positions of {self.part_number}", _BRACKETS)
        return found

    @property
    def outline(self) -> Points:
        row = _shape_row(_BRACKET_SHAPES, self.part_number or "")
        if row is not None:
            return _points(row["outline_in"], "in")
        return _grown_hull(self.holes, self.dim("edge_distance"))

    @property
    def thickness(self) -> float:
        return self.dim("thickness")

    @property
    def hole(self) -> Hole:
        return Hole(self.dim("hole_diameter"), for_fastener="10-32")

    @property
    def material(self) -> str:
        return "generic.aluminum-5052-h32"

    @property
    def description(self) -> str:
        return self.name or f"REV 1 in bracket, {self.kind} ({_base_number(self.part_number or '')})"

    def guesses(self) -> list[str]:
        known = _shape_row(_BRACKET_SHAPES, self.part_number or "") is not None
        return [] if known else ["outside outline (drawn as the holes plus the published edge distance)"]

    def interfaces(self) -> Mapping[str, Interface]:
        # Seen from below, X is shared and Y is reversed.
        below = tuple((x, -y) for x, y in self.holes)
        return {
            "mount": Interface("mount", Frame.looking((0, 0, 0), "-Z", "+X"), HolePattern(below, self.hole)),
            "top": Interface("top", Frame.at(z=self.thickness), HolePattern(self.holes, self.hole)),
        }

    def model(self) -> Body:
        from build123d import Cylinder, Polygon, Pos, extrude

        t = self.thickness
        body = extrude(Polygon(*self.outline, align=None), t)
        r = self.hole.diameter / 2
        return body - [Pos(x, y, t / 2) * Cylinder(r, t + 2) for x, y in self.holes]

    def mass(self) -> Sourced:
        published = self.option.get("mass")
        if isinstance(published, dict):
            value = to_internal(published["value"], published["unit"])
            return Sourced(value, Status.MANUFACTURER_VERIFIED, note="maker's page")
        rho = density(self.material)
        if rho.value is None:
            return Sourced.unknown("no density for 5052-H32 in the catalog")
        volume = self.shape_volume()
        return Sourced(volume * 1e-9 * rho.value, Status.CALCULATED, rho.source, "volume x density")

    def shape_volume(self) -> float:
        area = _area(self.outline) - len(self.holes) * math.pi / 4 * self.hole.diameter**2
        return area * self.thickness


def _shape_name(option_name: str) -> str:
    """ "1in Bracket - 90deg - Sharp Interior - 2 Pack" becomes "90deg - Sharp Interior"."""
    return option_name.removeprefix("1in Bracket - ").removesuffix(" - 2 Pack")


def _hole_list(part_number: str) -> Points | None:
    row = _shape_row(_BRACKET_SHAPES, part_number)
    if row is not None:
        return _points(row["holes_in"], "in")
    wanted = _base_number(part_number)
    for record in component(_BRACKETS).record.interfaces:
        positions = record.values.get("positions")
        if wanted in record.name and positions is not None and isinstance(positions.value, list):
            return _points(positions.value, positions.unit)
    return None


def _area(outline: Points) -> float:
    pairs = zip(outline, outline[1:] + outline[:1], strict=True)
    return abs(sum(a[0] * b[1] - b[0] * a[1] for a, b in pairs)) / 2


def _grown_hull(points: Points, margin: float) -> Points:
    """The convex outline around the holes, moved outwards by ``margin``."""
    import numpy as np
    from scipy.spatial import ConvexHull

    if len({round(y, 3) for _, y in points}) == 1 or len({round(x, 3) for x, _ in points}) == 1:
        xs, ys = zip(*points, strict=True)
        x0, x1, y0, y1 = min(xs) - margin, max(xs) + margin, min(ys) - margin, max(ys) + margin
        return ((x0, y0), (x1, y0), (x1, y1), (x0, y1))
    hull = ConvexHull(np.array(points))
    edges = []
    for a, b in zip(hull.vertices, np.roll(hull.vertices, -1), strict=True):  # counter-clockwise
        p, q = hull.points[a], hull.points[b]
        direction = (q - p) / np.linalg.norm(q - p)
        edges.append((p + margin * np.array((direction[1], -direction[0])), direction))
    out = []
    for (p, d), (q, e) in zip(edges, edges[1:] + edges[:1], strict=True):
        cross = d[0] * e[1] - d[1] * e[0]
        if abs(cross) < 1e-9:
            continue  # two hull edges in one line share no corner
        along = ((q[0] - p[0]) * e[1] - (q[1] - p[1]) * e[0]) / cross
        corner = p + along * d
        out.append((float(corner[0]), float(corner[1])))
    return tuple(out)


@dataclass(eq=False, kw_only=True)
class TubePlug(BoughtPart):
    """A REV MAXTube endcap: an aluminium plug that gives a tube end tapped 10-32 holes.

    ``part_number`` must match the tube's exact wall: ``TubePlug.for_tube(rail)`` picks it. The plug lies
    along +X with its outer face at x=0. Put it in a tube end with::

        asm.mount(plug["flush"], rail["end"])

    Then bolt through the tube wall into ``top``, ``bottom``, ``left`` or ``right``, and through the other
    tube into ``mount``.
    """

    component_id: str = _PLUGS
    part_number: str | None = None

    # Interfaces that put a face of this part in one plane with another, looking into this part. The faces end
    # up side by side, so nothing presses on them.
    lines_up: ClassVar[frozenset[str]] = frozenset({"flush"})

    def __post_init__(self) -> None:
        if not self.part_number:
            known = ", ".join(f"{o['part_number']} ({o['name']})" for o in component(_PLUGS).record.options)
            raise ValueError(f"give a part_number, or use TubePlug.for_tube(tube). Known: {known}")
        self.section  # noqa: B018 - fail now if the size is not recorded

    @classmethod
    def for_tube(cls, tube: Any) -> TubePlug:
        """The plug for a tube with ``width``, ``height`` and ``wall`` in mm, such as a ``RectTube``."""
        small, big = sorted((tube.width, tube.height))
        walls = {inch(1 / 16): "1/16", inch(1 / 8): "1/8", inch(3 / 16): "3/16"}
        wall = next((name for size, name in walls.items() if abs(size - tube.wall) < 0.1), None)
        size = f"{big / 25.4:g}x{small / 25.4:g}"
        name = f"MAXTube Endcap - {size} - {wall}in Wall"
        for option in component(_PLUGS).record.options:
            if wall is not None and option["name"] == name:
                return cls(part_number=option["part_number"])
        raise MissingDataError(f"plug for {size} in tube with a {tube.wall / 25.4:.3f} in wall", _PLUGS)

    @property
    def _row(self) -> dict[str, Any] | None:
        return _shape_row(_PLUG_SHAPES, self.part_number or "")

    @property
    def section(self) -> tuple[float, float]:
        """(narrow, wide) outside size, in mm."""
        if self._row is not None:
            narrow, wide = self._row["section_in"]
            return inch(narrow), inch(wide)
        narrow, wide = self.component.table(f"plug_section_{(self.part_number or '')[-4:]}")
        return narrow, wide

    @property
    def depth(self) -> float:
        """How far it goes into the tube."""
        if self._row is not None:
            return row_value(self._row, _PLUG_SHAPES, "depth")
        return self.dim(f"plug_depth_{(self.part_number or '')[-4:]}")

    @property
    def pocket_width(self) -> float:
        """Width of the hollow inside, which the side holes break into."""
        if self._row is None:
            return self.section[0] - 2 * self.end_wall  # see guesses()
        return row_value(self._row, _PLUG_SHAPES, "pocket_width")

    @property
    def end_wall(self) -> float:
        """Metal behind the holes in the outer face: the longest thread a screw can use there."""
        return inch(0.2) if self._row is None else row_value(self._row, _PLUG_SHAPES, "end_wall")

    @property
    def side_wall(self) -> float:
        """Metal behind the holes in the four sides."""
        return (self.section[0] - self.pocket_width) / 2

    @property
    def material(self) -> str:
        return "6061-T6"

    @property
    def description(self) -> str:
        return self.name or f"REV {self.option['name']} ({self.part_number})"

    def guesses(self) -> list[str]:
        return [] if self._row else ["thread depth and inside pocket (drawn with 0.2 in walls)"]

    def _pattern(self, count: int) -> HolePattern:
        pitch = inch(0.5)
        hole = thread("10-32").hole("tapped")  # open at the back: it breaks through into the pocket
        return HolePattern(tuple(((i - (count - 1) / 2) * pitch, 0.0) for i in range(count)), hole)

    def interfaces(self) -> Mapping[str, Interface]:
        narrow, wide = self.section
        many = 3 if wide > 1.5 * narrow else 1
        side = self._pattern(many)
        edge = self._pattern(1)
        x, y, z = inch(0.5), narrow / 2, wide / 2  # side holes are 0.5 in from the outer face
        flush = Interface(
            "flush",
            Frame.looking((0, 0, 0), "+X", "+Y"),
            Face(narrow, wide),
            "lines the outer face up with the tube end",
        )
        holes = {
            "mount": (Frame.looking((0, 0, 0), "-X", "+Z"), self._pattern(many)),
            "left": (Frame.looking((x, y, 0), "+Y", "+Z"), side),
            "right": (Frame.looking((x, -y, 0), "-Y", "+Z"), side),
            "top": (Frame.looking((x, 0, z), "+Z", "+X"), edge),
            "bottom": (Frame.looking((x, 0, -z), "-Z", "+X"), edge),
        }
        return {"flush": flush} | {n: Interface(n, f, spec) for n, (f, spec) in holes.items()}

    def model(self) -> Body:
        from build123d import Box, Cylinder, Pos, Rot

        narrow, wide = self.section
        body: Any = Pos(self.depth / 2, 0, 0) * Box(self.depth, narrow, wide)
        pocket = self.pocket_width
        length = self.depth - self.end_wall
        middle = self.end_wall + length / 2 + 0.5
        reach = wide / 2 - narrow / 2  # the pocket keeps the same wall all round
        if reach > 1:
            body -= Pos(middle, 0, 0) * Box(length + 1, pocket, 2 * reach)
        for z in {reach, -reach}:
            body -= Pos(middle, 0, z) * Rot(0, 90, 0) * Cylinder(pocket / 2, length + 1)
        cutters = []
        for name in ("mount", "left", "right", "top", "bottom"):
            i = self.interface(name)
            assert isinstance(i.spec, HolePattern)
            deep = self.end_wall if name == "mount" else self.side_wall
            for px, py in i.spec.points:
                seat = i.frame.shifted(px, py, -deep / 2 + 0.5).to_location()
                cutters.append(seat * Cylinder(i.spec.hole.diameter / 2, deep + 1))
        return body - cutters

    def mass(self) -> Sourced:
        published = self.option.get("mass")
        if not isinstance(published, dict):
            return Sourced.unknown("the maker does not publish a mass for this plug")
        value = to_internal(published["value"], published["unit"])
        return Sourced(value, Status.MANUFACTURER_VERIFIED, note="maker's page")

    def mass_properties(self) -> MassProperties:
        return MassProperties(self.mass(), (self.depth / 2, 0.0, 0.0), Status.ESTIMATED)
