"""Parts: the leaves of an assembly.

A part is a small dataclass of parameters. Its geometry is built only when something asks for it, and
is cached under a key made from those parameters, so changing one part rebuilds one part.

To add a part, subclass :class:`Part` (something you buy) or
:class:`~frccad.core.features.MadePart` (something the team makes), then implement ``interfaces`` and
``build``. ``frccad/parts/stock.py`` is the worked example to copy.
"""

from __future__ import annotations

import dataclasses
import hashlib
import json
from collections.abc import Mapping
from dataclasses import dataclass, field
from enum import IntEnum, StrEnum
from typing import TYPE_CHECKING, Any, ClassVar

from frccad.core.frames import Frame, Vec3
from frccad.core.interfaces import Interface
from frccad.values import Sourced, Status

if TYPE_CHECKING:
    from build123d.topology import Compound, Solid

    Body = Solid | Compound


class LOD(IntEnum):
    """Level of detail. Coordinates and interfaces are the same at every level."""

    ENVELOPE = 0  # a bounding box, for packaging and broad-phase collision
    MECHANICAL = 1  # accurate holes, shafts, faces and outside shape
    DETAILED = 2  # the manufacturer's CAD


class Representation(StrEnum):
    """What the geometry really is. Reports show this, so simplified shapes are never mistaken for CAD."""

    EXACT = "exact"  # the part is fully defined by its parameters
    VENDOR_CAD = "vendor_cad"
    SIMPLIFIED = "simplified"  # right interfaces and outside size, simplified shape
    ENVELOPE = "envelope"
    INCOMPLETE = "incomplete"  # an important dimension is estimated or unknown


class Origin(StrEnum):
    BOUGHT = "bought"
    MADE = "made"
    PRINTED = "printed"
    REFERENCE = "reference"  # game pieces, field elements, envelopes: not on the robot's BOM or scale


@dataclass(frozen=True, slots=True)
class MassProperties:
    mass: Sourced
    center: Vec3
    center_status: Status


@dataclass(eq=False, kw_only=True)
class Part:
    """Base class for everything with a shape.

    ``name`` is for people and does not affect geometry. Two parts with equal :attr:`key` are the same
    part number: they share geometry and are counted together in the BOM.
    """

    name: str = field(default="", metadata={"key": False})
    color: str = field(default="", metadata={"key": False})  # "#rrggbb"; empty uses the material colour

    default_origin: ClassVar[Origin] = Origin.BOUGHT

    @property
    def origin(self) -> Origin:
        return self.default_origin

    @property
    def catalog_id(self) -> str | None:
        """The catalog component this part represents, when it is a bought part."""
        return None

    @property
    def comes_with(self) -> str:
        """The bought unit this is a moving piece of, such as a swerve wheel. It is then not ordered alone."""
        return ""

    def geometry_inputs(self) -> str:
        """Anything outside the parameters that the geometry depends on, such as a CAD file's checksum."""
        return ""

    def interfaces(self) -> Mapping[str, Interface]:
        """Every named connection point, in the part's own coordinates."""
        raise NotImplementedError

    def build(self, lod: LOD) -> Body:
        """Create the geometry in the part's own coordinates. Call :meth:`shape` instead; it is cached."""
        raise NotImplementedError

    def representation(self, lod: LOD) -> Representation:
        return Representation.ENVELOPE if lod is LOD.ENVELOPE else Representation.SIMPLIFIED

    def mass_properties(self) -> MassProperties:
        """Mass and centre of mass. The default says unknown rather than guessing."""
        return MassProperties(Sourced.unknown("no mass recorded"), self.bounds_center(), Status.ESTIMATED)

    @property
    def description(self) -> str:
        return self.name or type(self).__name__

    def parameters(self) -> dict[str, Any]:
        """The values that define this part. They make up its key."""
        return {
            f.name: getattr(self, f.name) for f in dataclasses.fields(self) if f.metadata.get("key", True)
        }

    @property
    def key(self) -> str:
        """A short fingerprint of what the part is. Equal keys mean interchangeable parts."""
        payload = [type(self).__qualname__, self.parameters()]
        text = json.dumps(payload, sort_keys=True, default=_jsonable, separators=(",", ":"))
        return hashlib.sha256(text.encode()).hexdigest()[:16]

    def shape(self, lod: LOD = LOD.MECHANICAL) -> Body:
        from frccad.core import geometry

        return geometry.shape(self, lod)

    def bounds(self) -> tuple[Vec3, Vec3]:
        """Lowest and highest corner in part coordinates."""
        from frccad.core import geometry

        return geometry.bounds(self)

    def bounds_center(self) -> Vec3:
        lo, hi = self.bounds()
        return ((lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, (lo[2] + hi[2]) / 2)

    def interface(self, name: str) -> Interface:
        table = self.interfaces()
        if name not in table:
            raise KeyError(
                f"{self.description} has no interface {name!r}; it has: {', '.join(sorted(table))}"
            )
        return table[name]


def _jsonable(value: Any) -> Any:
    if isinstance(value, Part):
        return [type(value).__qualname__, value.parameters()]
    if isinstance(value, Frame):
        return value.rounded()
    if dataclasses.is_dataclass(value) and not isinstance(value, type):
        return {
            f.name: getattr(value, f.name) for f in dataclasses.fields(value) if f.metadata.get("key", True)
        }
    if isinstance(value, (set, frozenset)):
        return sorted(value)
    raise TypeError(f"{type(value).__name__} cannot be part of a part key; use numbers, text or dataclasses")


@dataclass(eq=False, kw_only=True)
class Mirrored(Part):
    """The mirror-image version of a part, reflected in its own XZ plane (left becomes right).

    Bought parts that are symmetric do not need this: placing the ordinary part is enough. The catalog
    records which bought parts really exist in left and right versions.
    """

    base: Part

    @property
    def origin(self) -> Origin:
        return self.base.origin

    @property
    def catalog_id(self) -> str | None:
        return self.base.catalog_id

    @property
    def comes_with(self) -> str:
        return self.base.comes_with

    def geometry_inputs(self) -> str:
        return self.base.geometry_inputs()

    @property
    def description(self) -> str:
        return f"{self.base.description} (mirrored)"

    def interfaces(self) -> Mapping[str, Interface]:
        from frccad.core.interfaces import HolePattern

        out = {}
        for name, i in self.base.interfaces().items():
            spec = i.spec
            if isinstance(spec, HolePattern):
                spec = dataclasses.replace(spec, points=tuple((x, -y) for x, y in spec.points))
            out[name] = Interface(name, i.frame.mirrored("XZ"), spec, i.note)
        return out

    def build(self, lod: LOD) -> Body:
        from build123d import Plane

        return self.base.shape(lod).mirror(Plane.XZ)

    def representation(self, lod: LOD) -> Representation:
        return self.base.representation(lod)

    def mass_properties(self) -> MassProperties:
        m = self.base.mass_properties()
        return MassProperties(m.mass, (m.center[0], -m.center[1], m.center[2]), m.center_status)
