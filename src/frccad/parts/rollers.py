"""Roller tube, hubs for its ends, and silicone sleeve for grip.

A live roller: tube, a hex hub in each end, and grip over the outside::

    tube = RollerTube(stock_id="ttb.polycarbonate-tube", length=inch(20))
    hub = RollerHub()
    t = a.add(tube, "tube")
    a.on_shaft(a.add(hub, "hub_start")["plug"], t["bore"])
    a.on_shaft(a.add(hub, "hub_end")["plug"], t["bore"], at=tube.length, flip=True)
    grip = SiliconeSleeve(over=tube.outside_diameter, length=400)
    a.on_shaft(a.add(grip, "grip")["bore"], t["axis"], at=50)

For a dead-axle roller, leave out the hubs: 7/8 in and 1-1/8 in bearings fit straight into tube with that
inside diameter. Everything here lies along +Z from z=0.

``find_tubes()`` lists the tube sizes on sale. WCP's roller hubs, and Thrifty Bot's dead-axle hub, are not
modelled, because the dimensions that matter are not published.
"""

from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass
from typing import TYPE_CHECKING

from frccad.catalog.registry import CatalogError, component
from frccad.core.features import MadePart, Process
from frccad.core.frames import Frame
from frccad.core.interfaces import Bore, Interface, Profile, Shaft
from frccad.core.part import LOD, MassProperties, Representation
from frccad.parts.bought import BoughtPart
from frccad.parts.collars import BoreSize, bore_interface, bored, disc, ring_faces
from frccad.parts.stock import drill_all
from frccad.parts.wheels import COLORS, RUBBER, option_value
from frccad.units import inch, to_inch
from frccad.values import Sourced, Status

if TYPE_CHECKING:
    from build123d.topology import Compound, Solid

    Body = Solid | Compound

# Tube families, with the name to look their material up by. REV does not state the temper of its 6061 tube,
# so that one has no known strength.
TUBES = {
    "ttb.polycarbonate-tube": "polycarbonate",
    "wcp.polycarbonate-round-tube": "polycarbonate",
    "wcp.aluminium-roller-tube": "6061-T6",
    "wcp.carbon-fibre-tube": "carbon fibre",
    "rev.dead-axle-tube": "6061 aluminium, temper unknown",
}
SLEEVE = "wcp.silicone-tube"
SAME_SIZE = 0.02  # mm


@dataclass(frozen=True, slots=True)
class TubeSize:
    """One size of roller tube on sale."""

    stock_id: str
    outside_diameter: float
    inside_diameter: float
    material: str

    def __str__(self) -> str:
        size = f"{to_inch(self.outside_diameter):g} in OD x {to_inch(self.inside_diameter):g} in ID"
        return f"{self.stock_id} {size}, {self.material}"


def find_tubes(
    *,
    outside_diameter: float | None = None,
    inside_diameter: float | None = None,
    material: str | None = None,
) -> list[TubeSize]:
    """Round roller tube that suppliers list, narrowed by whatever you give."""
    out = []
    for id, made_of in TUBES.items():
        c = component(id)
        for row in c.record.options or [None]:
            outer, inner = (
                (c.value(n) if row is None else option_value(c, row, n)).value
                for n in ("outside_diameter", "inside_diameter")
            )
            if outer is not None and inner is not None:  # carbon fibre box tube has neither
                out.append(TubeSize(id, outer, inner, made_of))
    return [
        t
        for t in out
        if material in (None, t.material)
        and (outside_diameter is None or abs(t.outside_diameter - outside_diameter) <= SAME_SIZE)
        and (inside_diameter is None or abs(t.inside_diameter - inside_diameter) <= SAME_SIZE)
    ]


@dataclass(eq=False, kw_only=True)
class RollerTube(MadePart):
    """Round tube cut to length. Give diameters only where the family has several sizes.

    ``axis`` is its outside, for wheels and sleeves; ``bore`` is its inside, for hubs and bearings. The faces
    ``side0`` to ``side3`` are lines along the outside, 90 degrees apart from +X, for radial screw holes::

        tube.drill("side0", 8, 0, inch(0.196), reason="hub screw")
    """

    length: float
    stock_id: str
    outside_diameter: float = 0.0
    inside_diameter: float = 0.0
    material: str = ""

    def __post_init__(self) -> None:
        if self.length <= 0:
            raise ValueError("a tube needs a positive length")
        sold = [t for t in find_tubes() if t.stock_id == self.stock_id]
        if not sold:
            raise CatalogError(f"{self.stock_id} is not roller tube; choose from {', '.join(TUBES)}")
        found = [
            t
            for t in sold
            if (not self.outside_diameter or abs(t.outside_diameter - self.outside_diameter) <= SAME_SIZE)
            and (not self.inside_diameter or abs(t.inside_diameter - self.inside_diameter) <= SAME_SIZE)
        ]
        if len(found) != 1:
            sizes = "; ".join(str(t) for t in sold)
            raise CatalogError(f"{len(found)} tube sizes match; give both diameters of one of these: {sizes}")
        self.outside_diameter, self.inside_diameter = found[0].outside_diameter, found[0].inside_diameter
        self.material = self.material or found[0].material
        stock = component(self.stock_id).value("length").value
        if stock is not None and self.length > stock:
            raise ValueError(
                f"{self.stock_id} is sold {to_inch(stock):g} in long, so it cannot give {self.length:.1f} mm"
            )

    @property
    def description(self) -> str:
        size = f"{to_inch(self.outside_diameter):g} in OD x {to_inch(self.inside_diameter):g} in ID"
        return self.name or f"{size} {self.material} tube, {to_inch(self.length):.3f} in long"

    def faces(self) -> Mapping[str, Frame]:
        r = self.outside_diameter / 2
        ways = {"side0": (1, 0, 0), "side1": (0, 1, 0), "side2": (-1, 0, 0), "side3": (0, -1, 0)}
        return {n: Frame.looking((r * w[0], r * w[1], 0), w, "+Z") for n, w in ways.items()}

    def interfaces(self) -> Mapping[str, Interface]:
        outside = Shaft(Profile.ROUND, self.outside_diameter, self.length)
        inside = Bore(Profile.ROUND, self.inside_diameter, self.length)
        return {
            "axis": Interface("axis", Frame.identity(), outside),
            "bore": Interface("bore", Frame.identity(), inside),
            **ring_faces(self.outside_diameter, self.length),
        }

    def stock(self) -> dict[str, str | float]:
        return {
            "form": "round tube",
            "material": self.material,
            "outside_diameter": self.outside_diameter,
            "inside_diameter": self.inside_diameter,
            "length": self.length,
            "catalog_id": self.stock_id,
        }

    def processes(self) -> set[Process]:
        return super().processes() | {Process.SAW_STRAIGHT}

    def mass_properties(self) -> MassProperties:
        """From the supplier's weight for a full length when there is one, otherwise from density."""
        stock = component(self.stock_id)
        whole, length = stock.value("mass"), stock.value("length")
        if whole.value is None or length.value is None:
            return super().mass_properties()
        body = self.shape()
        full = math.pi / 4 * (self.outside_diameter**2 - self.inside_diameter**2) * length.value
        status = max(Status.CALCULATED, whole.status, key=lambda s: s.rank)
        note = "this piece's share of a full length's weight"
        mass = Sourced(whole.value * body.volume / full, status, whole.source, note)
        c = body.center()
        return MassProperties(mass, (c.X, c.Y, c.Z), Status.CALCULATED)

    def inertia(self) -> Sourced:
        """About the axis, in kg-m^2."""
        mass = self.mass_properties().mass
        if mass.value is None:
            return mass
        squares = (self.outside_diameter / 2000) ** 2 + (self.inside_diameter / 2000) ** 2
        return Sourced(mass.value * squares / 2, mass.status, mass.source, "uniform tube")

    def build(self, lod: LOD) -> Body:
        solid = disc(self.outside_diameter, 0, self.length)
        tube = bored(solid, BoreSize(Profile.ROUND, self.inside_diameter), self.length)
        # "wall" stops near the centre line: through the curved wall, and well short of the far side.
        depth = {"wall": self.outside_diameter / 2, "all": self.outside_diameter}
        return drill_all(tube, self.faces(), self.holes, dict.fromkeys(self.faces(), depth))


@dataclass(eq=False, kw_only=True)
class TubeSpacer(RollerTube):
    """A spacer for 1/2 in hex shaft, sawn from 3/4 in roller tube. It is loose on the shaft."""

    stock_id: str = "wcp.aluminium-roller-tube"
    outside_diameter: float = inch(0.75)
    inside_diameter: float = inch(0.625)

    @property
    def description(self) -> str:
        return self.name or f"Tube spacer, {to_inch(self.length):.3f} in long"


@dataclass(eq=False, kw_only=True)
class RollerHub(BoughtPart):
    """Thrifty Bot's live-axle hub: plugs into 1-1/8 in ID tube and is driven by 1/2 in hex.

    ``bore`` starts at the outer face of the flange. ``plug`` starts behind the flange and runs into the tube.
    The two radial screws that hold it in the tube are not modelled, because the maker does not say how far
    they are from the flange. ``fitting`` tells the student how to mark the holes from the hub itself.
    """

    component_id: str = "ttb.roller-kit-live"

    def __post_init__(self) -> None:
        self.color = self.color or COLORS["aluminium"]

    @property
    def _flange(self) -> float:
        return self.dim("flange_thickness")

    @property
    def held_by(self) -> str:
        """What holds it in the tube, for the tag that says so."""
        return f"{self.component.text('tube_screws')}, in each hub"

    @property
    def fitting(self) -> str:
        """How the student puts it in the tube."""
        marking, screws = (self.component.text(k) for k in ("tube_hole_marking", "tube_screws"))
        return (
            f"{marking}. Hold each hub with {screws}. The maker does not say how far the holes are from the "
            "flange, so mark them from the hub"
        )

    @property
    def length(self) -> float:
        """How much shaft it takes up."""
        return self._flange + self.dim("insertion_length")

    @property
    def bore_size(self) -> BoreSize:
        return BoreSize(Profile.HEX, self.dim("bore_across_flats"))

    def interfaces(self) -> Mapping[str, Interface]:
        plug = Shaft(Profile.ROUND, self.dim("plug_diameter"), self.dim("insertion_length"))
        return {
            "bore": bore_interface(self.bore_size, self.length, drives=True),
            "plug": Interface("plug", Frame.at(z=self._flange), plug),
            **ring_faces(self.dim("flange_diameter"), self.length),
        }

    def mass(self) -> Sourced:
        """Estimated from the shape and the density of 6061.

        The drawing says 0.25 lb, "may be for a pair". A solid slug of this size weighs a third of that, so
        the drawing's figure is for something else and is not used. Weigh one.
        """
        density = component("generic.aluminum-6061-t6").value("density")
        if density.value is None:
            return Sourced.unknown("no density for 6061 aluminium")
        note = "volume x density of 6061; the drawing's mass is too big for one hub"
        return Sourced.estimated(self.shape().volume * 1e-9 * density.value, note)

    def inertia(self) -> Sourced:
        """About the axis, in kg-m^2, with the mass spread evenly from bore to plug."""
        mass = self.mass()
        if mass.value is None:
            return mass
        squares = (self.dim("plug_diameter") / 2000) ** 2 + (self.dim("bore_across_flats") / 2000) ** 2
        status = max(Status.ESTIMATED, mass.status, key=lambda s: s.rank)
        return Sourced(mass.value * squares / 2, status, mass.source, "mass spread evenly over the plug")

    def model(self) -> Body:
        flange = disc(self.dim("flange_diameter"), 0, self._flange)
        return bored(flange + disc(self.dim("plug_diameter"), 0, self.length), self.bore_size, self.length)


@dataclass(eq=False, kw_only=True)
class SiliconeSleeve(MadePart):
    """Silicone tube stretched over a roller for grip. ``over`` is the roller's outside diameter.

    ``length`` is the finished length. Rubber gets shorter and thinner as it stretches, so cut the piece to
    :attr:`cut_length`. The installed wall and the cut length are estimates: they assume that the rubber keeps
    its volume and is free to shrink. Cut a little long and trim after fitting. Its mass is unknown, because
    the density is not published.
    """

    over: float
    length: float
    material: str = "silicone rubber"

    def __post_init__(self) -> None:
        if self.length <= 0:
            raise ValueError("a sleeve needs a positive length")
        self.color = self.color or RUBBER
        sold = component(SLEEVE).get("length")
        if self.cut_length > sold:
            raise ValueError(
                f"this sleeve needs {self.cut_length:.0f} mm of tube; it is sold {sold:.0f} long"
            )

    @property
    def free_inside(self) -> float:
        """Inside diameter as sold: the biggest one that is still smaller than the roller."""
        c = component(SLEEVE)
        sizes = [option_value(c, row, "inside_diameter").value for row in c.record.options]
        smaller = [s for s in sizes if s is not None and s < self.over - SAME_SIZE]
        if not smaller:
            raise CatalogError(f"no silicone tube is small enough to grip a {to_inch(self.over):g} in roller")
        return max(smaller)

    @property
    def stretch(self) -> float:
        """How much bigger round it becomes: 0.11 means 11 %. The maker gives no limit."""
        return self.over / self.free_inside - 1

    @property
    def wall(self) -> float:
        """Estimated wall as installed."""
        return component(SLEEVE).get("wall") / math.sqrt(1 + self.stretch)

    @property
    def cut_length(self) -> float:
        """Estimated length to cut, before stretching."""
        return self.length * math.sqrt(1 + self.stretch)

    @property
    def outside_diameter(self) -> float:
        """The diameter that touches the game piece, before any squeeze."""
        return self.over + 2 * self.wall

    @property
    def durometer(self) -> str | None:
        return component(SLEEVE).text("durometer")

    @property
    def description(self) -> str:
        size = f"silicone sleeve on {to_inch(self.over):g} in roller"
        return (
            self.name or f"{size}, {to_inch(self.length):.2f} in long, cut {to_inch(self.cut_length):.2f} in"
        )

    def representation(self, lod: LOD) -> Representation:
        return Representation.ENVELOPE if lod is LOD.ENVELOPE else Representation.SIMPLIFIED

    def faces(self) -> Mapping[str, Frame]:
        return {}

    def interfaces(self) -> Mapping[str, Interface]:
        surface = Shaft(Profile.ROUND, self.outside_diameter, self.length)
        return {
            "bore": bore_interface(BoreSize(Profile.ROUND, self.over), self.length, drives=False),
            "axis": Interface("axis", Frame.identity(), surface),
            **ring_faces(self.outside_diameter, self.length),
        }

    def stock(self) -> dict[str, str | float]:
        return {
            "form": "silicone tube",
            "material": self.material,
            "inside_diameter": self.free_inside,
            "length": self.cut_length,
            "catalog_id": SLEEVE,
        }

    def processes(self) -> set[Process]:
        return {Process.HAND_FINISH}  # cut with a knife against a square

    def inertia(self) -> Sourced:
        return Sourced.unknown("the density of silicone tube is not published; weigh a piece")

    def build(self, lod: LOD) -> Body:
        solid = disc(self.outside_diameter, 0, self.length)
        return bored(solid, BoreSize(Profile.ROUND, self.over), self.length)
