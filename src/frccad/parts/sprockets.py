"""Sprockets for #25 and #35 roller chain. #25 sprockets also take #25H chain.

::

    s = Sprocket(component_id="rev.25-sprocket", teeth=16, bore="1/2 in hex", part_number="REV-21-2016")
    s.pitch_diameter, s.outside_diameter, s.clearance_diameter
    a.on_shaft(s["bore"], shaft["axis"], at=20)
    chain_around(a, "ansi.25-chain", links=114, on=[s1, s2])      # see frccad.parts.chain

The sprocket lies along +Z from z=0. Teeth are drawn as a plain disc of the right outside diameter. ``pitch``
is the circle the chain pins run on, as wide as the teeth. A double sprocket also has ``pitch2``.
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass
from typing import TYPE_CHECKING, Any

from frccad.calc.transmission import (
    chain_clearance_diameter,
    sprocket_outside_diameter,
    sprocket_pitch_diameter,
)
from frccad.catalog.registry import CatalogError, Component, of_category
from frccad.core.frames import Frame
from frccad.core.interfaces import Hole, HolePattern, Interface, Profile, Shaft
from frccad.parts.collars import (
    CENTER_GUESS,
    HUB_GUESS,
    ToothedWheel,
    bore_interface,
    bored,
    disc,
    ring_faces,
)
from frccad.units import inch
from frccad.values import MissingDataError

if TYPE_CHECKING:
    from build123d.topology import Compound, Solid

    Body = Solid | Compound

PITCHES = {"#25": inch(0.25), "#35": inch(0.375)}  # these are what the two chain numbers mean


def chain_size(pitch: float) -> str:
    """``"#25"`` or ``"#35"`` for a pitch in mm."""
    for size, known in PITCHES.items():
        if abs(pitch - known) < 0.01:
            return size
    raise MissingDataError(f"a chain size with a {pitch:g} mm pitch")


def chain_standard(size: str) -> Component:
    """The catalog's ANSI chain for ``"#25"`` or ``"#35"``."""
    for c in of_category("chain"):
        pitch = c.value("pitch").value
        if pitch is not None and abs(pitch - PITCHES[size]) < 0.01 and c.value("plate_height").known:
            return c
    raise MissingDataError(f"the plate height of {size} chain")


@dataclass(eq=False, kw_only=True)
class Sprocket(ToothedWheel):
    """A sprocket. ``chain`` ("#25" or "#35") is only needed for suppliers that list both together."""

    chain: str | None = None

    def _matches(self, row: Mapping[str, Any]) -> bool:
        if row.get("kind") and "sprocket" not in str(row["kind"]).lower():
            return False
        return super()._matches(row) and self.chain in (None, self._chain_of(row))

    def _choices(self, row: Mapping[str, Any]) -> dict[str, Any]:
        return {**super()._choices(row), "chain": self._chain_of(row)}

    def _chain_of(self, row: Mapping[str, Any]) -> str:
        text = f"{row.get('chain', '')} {row.get('kind', '')}"
        for size in PITCHES:
            if size in text:
                return size
        return chain_size(self.component.get("chain_pitch"))

    def _fill(self) -> None:
        super()._fill()
        self.chain = self._chain_of(self._row)

    # Sizes ----------------------------------------------------------------------------------------------

    @property
    def size(self) -> str:
        """``"#25"`` or ``"#35"``."""
        if self.chain is None:
            raise CatalogError(f"{self.label}: the chain size is not known")
        return self.chain

    @property
    def pitch(self) -> float:
        return PITCHES[self.size]

    @property
    def pitch_diameter(self) -> float:
        return sprocket_pitch_diameter(self.count, self.pitch)

    @property
    def outside_diameter(self) -> float:
        """Over the teeth. The supplier's number, or else the usual ANSI approximation."""
        known = self.number("outer_diameter").value
        return known if known is not None else sprocket_outside_diameter(self.count, self.pitch)

    @property
    def clearance_diameter(self) -> float:
        """Room for the sprocket with chain on it: pitch diameter + pitch, or the teeth if larger."""
        return max(chain_clearance_diameter(self.count, self.pitch), self.outside_diameter)

    @property
    def rows(self) -> int:
        """Two for the double sprockets that run a chain each way inside a tube.

        A "double hub" sprocket has one row of teeth and a hub on both sides of it.
        """
        bore = (self.bore or "").lower()
        return 2 if self._says_two_rows() or bore.endswith(("chain-in-tube", "hex double")) else 1

    def _says_two_rows(self) -> bool:
        return "double row" in str(self._row.get("note", "")).lower()

    @property
    def is_plate(self) -> bool:
        """A flat plate that bolts to an arm or a hub, rather than a sprocket with its own hub."""
        return "plate" in (self.bore or "")

    def _sizes(self) -> tuple[dict[str, float], list[str]]:
        guesses: list[str] = []
        between = chain_standard(self.size).get("width_between_inner_plates")
        tooth = self.number("tooth_width").value
        if tooth is None:
            tooth = 0.97 * between
            guesses.append("tooth width: taken as 97 % of the space between the chain's inner plates")
        overall = self.number("width").value or self.number("hub_width").value
        if self.is_plate and overall is None:
            overall = self.number("hxl_plate_thickness").value or tooth
        if overall is None:
            overall = (3.0 if self.rows == 2 else 1.5) * self.pitch
            guesses.append("overall width: taken as 1.5 pitches for each row of teeth")
        spacing = 0.0
        if self.rows == 2:
            if not self._says_two_rows():
                guesses.append(f"two rows of teeth: the catalog says only {self.bore!r}")
            known = self.number("row_spacing").value
            spacing = known if known is not None else overall - 1.5 * self.pitch
            if known is None:
                guesses.append("distance between the two rows of teeth: scaled from the overall width")
        tooth = min(tooth, overall)
        if tooth < overall - 0.5 and not self._centered():
            guesses.append(CENTER_GUESS)
        hub, guessed = self._hub_diameter()
        inside_chain = self.pitch_diameter - chain_standard(self.size).get("plate_height")
        if guessed and hub > inside_chain:
            hub = inside_chain  # the chain plates have to clear the hub
        if guessed and tooth < overall - 0.5:
            guesses.append(HUB_GUESS)
        return {"tooth": tooth, "overall": overall, "spacing": spacing, "hub": hub}, guesses

    def guesses(self) -> list[str]:
        return self._sizes()[1]

    @property
    def length(self) -> float:
        """How much shaft it takes up."""
        return self._sizes()[0]["overall"]

    # Part -----------------------------------------------------------------------------------------------

    @property
    def description(self) -> str:
        return self.name or f"{self.count}T {self.size} sprocket, {self.bore}{self._unnumbered}"

    def _centers(self) -> list[float]:
        s = self._sizes()[0]
        middle = s["overall"] / 2
        return [middle] if self.rows == 1 else [middle - s["spacing"] / 2, middle + s["spacing"] / 2]

    def interfaces(self) -> Mapping[str, Interface]:
        s = self._sizes()[0]
        out = {"bore": bore_interface(self.bore_size, s["overall"], drives=self.grips)}
        circle = Shaft(Profile.ROUND, self.pitch_diameter, s["tooth"], self.size)
        for name, z in zip(("pitch", "pitch2"), self._centers(), strict=False):
            out[name] = Interface(name, Frame.at(z=z - s["tooth"] / 2), circle, "where the chain runs")
        if pattern := self._bolt_circle():
            out["mount"] = Interface("mount", Frame.looking((0, 0, 0), "-Z"), pattern, "either face will do")
        return out | ring_faces(s["hub"], s["overall"])

    def _bolt_circle(self) -> HolePattern | None:
        """Of a plate sprocket. Billet ones have it too, in a hub whose shape is not in the catalog."""
        if not self.is_plate:
            return None
        for record in self.component.record.interfaces:
            if record.kind == "bolt_circle":
                numbers = {k: self.component.record.sourced(v).value for k, v in record.values.items()}
                circle, hole = numbers.get("diameter"), numbers.get("hole_diameter")
                if record.count and circle and hole:
                    return HolePattern.circle(record.count, circle, Hole(hole))
        return None

    def model(self) -> Body:
        from build123d import Pos

        s = self._sizes()[0]
        body: Any = disc(s["hub"], 0, s["overall"])
        for z in self._centers():
            body += disc(self.outside_diameter, z - s["tooth"] / 2, z + s["tooth"] / 2)
        if pattern := self._bolt_circle():
            hole = pattern.hole.diameter
            for x, y in pattern.points:
                body -= Pos(x, y, 0) * disc(hole, -1, s["overall"] + 1)
        return bored(body, self.bore_size, s["overall"])
