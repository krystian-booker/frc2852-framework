"""Bought parts: anything whose numbers come from the catalog.

Subclass :class:`BoughtPart`, name the catalog component, and read dimensions with ``self.dim("...")``.
A missing dimension raises ``MissingDataError``; never replace it with a number from memory. When a shape
needs a dimension nobody publishes, list it in :meth:`BoughtPart.guesses`. The part is then reported as
incomplete everywhere it is used.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import TYPE_CHECKING, Any, ClassVar, cast

from frccad.catalog.assets import LocalCad, local_cad
from frccad.catalog.registry import Component, component
from frccad.core.part import LOD, MassProperties, Origin, Part, Representation
from frccad.values import Sourced, Status

if TYPE_CHECKING:
    from build123d.topology import Compound, Solid

    Body = Solid | Compound


@dataclass(eq=False, kw_only=True)
class BoughtPart(Part):
    """``part_number`` picks one row of the component's options, such as one belt length."""

    component_id: str
    part_number: str | None = None

    default_origin: ClassVar[Origin] = Origin.BOUGHT

    @property
    def catalog_id(self) -> str | None:
        return self.component_id

    @property
    def component(self) -> Component:
        return component(self.component_id)

    @property
    def option(self) -> dict[str, Any]:
        """The chosen option row, or an empty dict when the component has no options."""
        return self.component.option(part_number=self.part_number) if self.part_number else {}

    @property
    def order_number(self) -> str | None:
        """What to type into the supplier's shop. None when it is not known."""
        return self.part_number or self.component.record.part_number

    @property
    def description(self) -> str:
        return self.name or self.component.name

    def dim(self, name: str) -> float:
        """A catalog number in internal units."""
        return self.component.get(name)

    def guesses(self) -> list[str]:
        """Dimensions in this shape that no source gives. Empty when there are none."""
        return []

    def _vendor(self) -> LocalCad | None:
        return local_cad(self.component_id)

    def geometry_inputs(self) -> str:
        vendor = self._vendor()
        return vendor.sha256 if vendor else ""

    def representation(self, lod: LOD) -> Representation:
        if lod is LOD.ENVELOPE:
            return Representation.ENVELOPE
        if lod is LOD.DETAILED and self._vendor():
            return Representation.VENDOR_CAD
        return Representation.INCOMPLETE if self.guesses() else Representation.SIMPLIFIED

    def build(self, lod: LOD) -> Body:
        vendor = self._vendor() if lod is LOD.DETAILED else None
        if vendor is None:
            return self.model()
        from build123d import import_step

        return cast("Body", import_step(vendor.path).moved(vendor.to_part.to_location()))

    def model(self) -> Body:
        """The mechanical shape: right interfaces, right outside size, no needless detail."""
        raise NotImplementedError

    def mass(self) -> Sourced:
        """The catalog mass. Override when it depends on the option or on parameters."""
        return self.component.value("mass")

    def mass_properties(self) -> MassProperties:
        c = self.shape().center()
        return MassProperties(self.mass(), (c.X, c.Y, c.Z), Status.ESTIMATED)
