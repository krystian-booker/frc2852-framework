"""Spur gears and motor pinions, and :func:`mesh_gears` to declare that two of them run together.

::

    pinion = Gear(component_id="rev.neo-pinion", part_number="REV-21-4012")            # 12T
    wheel = Gear(component_id="rev.20dp-gear-half-hex", part_number="REV-21-1930")     # 38T
    gear_center_distance(pinion.spacing, wheel.spacing, pinion.diametral_pitch)        # 31.75 mm
    mesh_gears(a, pinion_node, wheel_node)

The gear lies along +Z from z=0. Teeth are drawn as a plain disc of the outside diameter, so two gears at the
right distance overlap by the depth of the teeth. ``mesh_gears`` tells the checks that this is meant, and
still lets them measure the distance.
"""

from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass
from typing import TYPE_CHECKING, Any

from frccad.calc.transmission import gear_center_distance, gear_outside_diameter, gear_pitch_diameter
from frccad.catalog.registry import CatalogError
from frccad.core.assembly import Assembly, AssemblyError, Join, Node, Ref
from frccad.core.frames import Frame
from frccad.core.interfaces import Interface, Profile, Shaft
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

CLEARANCE = inch(0.003)  # mm: the most that WCP adds to the exact distance of a pair of gears
POCKET_GAP = 1.0  # mm of air round a gear in a hand-drilled plate or printed cover. Our estimate.


@dataclass(eq=False, kw_only=True)
class Gear(ToothedWheel):
    """A spur gear or pinion.

    ``spacing_teeth`` is the tooth count to use for the centre distance. It is only needed when a pinion is
    sold in two versions, such as WCP's 12T, which comes spaced as 12T and as 14T.
    """

    spacing_teeth: int | None = None

    def _matches(self, row: Mapping[str, Any]) -> bool:
        if row.get("kind") and "gear" not in str(row["kind"]).lower():
            return False
        return super()._matches(row) and self.spacing_teeth in (None, *_spacings(row))

    def _choices(self, row: Mapping[str, Any]) -> dict[str, Any]:
        return {**super()._choices(row), "spacing_teeth": list(_spacings(row))}

    def _fill(self) -> None:
        super()._fill()
        choices = _spacings(self._row)
        if self.spacing_teeth is None and len(choices) > 1:
            raise CatalogError(f"{self.label}: give spacing_teeth, one of {', '.join(map(str, choices))}")
        if self.spacing_teeth is None and choices:
            self.spacing_teeth = choices[0]

    # Sizes ----------------------------------------------------------------------------------------------

    @property
    def diametral_pitch(self) -> float:
        """Teeth per inch of pitch diameter. Only gears with the same value run together."""
        return self.component.get("diametral_pitch")

    @property
    def pressure_angle(self) -> float:
        return self.component.get("pressure_angle")

    @property
    def spacing(self) -> int:
        """The tooth count to use for centre distance. Use ``teeth`` for the ratio."""
        if self.spacing_teeth is None:
            raise MissingDataError("spacing_teeth", self.label)
        return self.spacing_teeth

    @property
    def pitch_diameter(self) -> float:
        """The circle that touches the mating gear's. For an oversize pinion this follows ``spacing``."""
        return gear_pitch_diameter(self.spacing, self.diametral_pitch)

    @property
    def outside_diameter(self) -> float:
        """Over the teeth. The supplier's number, or else that of a full-depth gear."""
        known = self.number("outer_diameter").value
        return known if known is not None else gear_outside_diameter(self.spacing, self.diametral_pitch)

    @property
    def clearance_diameter(self) -> float:
        """The pocket to leave for it: outside diameter plus 1 mm all round (our estimate)."""
        return self.outside_diameter + 2 * POCKET_GAP

    def _sizes(self) -> tuple[dict[str, float], list[str]]:
        guesses: list[str] = []
        overall = (
            self.number("overall_width").value or self.number("width").value or self.number("thickness").value
        )
        face = self.number("face_width").value
        if overall is None and face is None:
            overall = face = 12.7
            guesses.append("width: taken as 0.5 in, the usual width of an FRC gear")
        elif overall is None:
            assert face is not None
            overall = face
        elif face is None:
            face = overall
        assert face is not None
        face = min(face, overall)
        if face < overall - 0.5 and not self._centered():
            guesses.append(CENTER_GUESS)
        hub, guessed = self._hub_diameter()
        root = gear_outside_diameter(self.spacing, self.diametral_pitch) - 4.5 * 25.4 / self.diametral_pitch
        if guessed and hub > root:
            hub = root
        if guessed and face < overall - 0.5:
            guesses.append(HUB_GUESS)
        return {"overall": overall, "face": face, "hub": hub}, guesses

    def guesses(self) -> list[str]:
        return self._sizes()[1]

    @property
    def length(self) -> float:
        """How much shaft it takes up."""
        return self._sizes()[0]["overall"]

    # Part -----------------------------------------------------------------------------------------------

    @property
    def description(self) -> str:
        plain = self.spacing_teeth in (None, self.teeth) and len(_spacings(self._row)) < 2
        spaced = "" if plain else f", spaced as {self.spacing_teeth}T"
        what = f"{self.count}T {self.diametral_pitch:g}DP gear, {self.bore}"
        return self.name or f"{what}{spaced}{self._unnumbered}"

    def interfaces(self) -> Mapping[str, Interface]:
        s = self._sizes()[0]
        circle = Shaft(Profile.ROUND, self.pitch_diameter, s["face"], f"{self.diametral_pitch:g}DP")
        return {
            "bore": bore_interface(self.bore_size, s["overall"], drives=self.grips),
            "pitch": Interface(
                "pitch", Frame.at(z=(s["overall"] - s["face"]) / 2), circle, "the pitch circle"
            ),
            **ring_faces(max(s["hub"], 0.1), s["overall"]),
        }

    def model(self) -> Body:
        s = self._sizes()[0]
        low = (s["overall"] - s["face"]) / 2
        body: Any = disc(self.outside_diameter, low, low + s["face"])
        if s["face"] < s["overall"]:
            body += disc(s["hub"], 0, s["overall"])
        return bored(body, self.bore_size, s["overall"])


def _spacings(row: Mapping[str, Any]) -> tuple[int, ...]:
    found = row.get("spacing_teeth")
    if found is None:
        return ()
    return tuple(int(n) for n in found) if isinstance(found, list) else (int(found),)


def mesh_gears(
    assembly: Assembly,
    first: Node | Ref,
    second: Node | Ref,
    *,
    angle: float | None = None,
    extra: float = 0.0,
) -> Join:
    """Declare that two gears run together, so their overlap is expected and their distance is checked.

    Put both gears on their shafts first. If ``second`` is not placed yet, this places it at the right
    distance from ``first``, in the direction ``angle`` (degrees from the first gear's +X, about its +Z),
    with its face centred on the first gear's. ``extra`` is clearance added to the distance, in mm. When both
    are placed already, up to 0.003 in too far apart counts as clearance without saying so.
    """
    a, b = _pitch_ref(first), _pitch_ref(second)
    pa, pb = a.interface.spec, b.interface.spec
    assert isinstance(pa, Shaft)
    assert isinstance(pb, Shaft)
    if pa.standard != pb.standard:
        raise AssemblyError(f"{a} is {pa.standard} and {b} is {pb.standard}: gears of two sizes cannot mesh")
    distance = (pa.size + pb.size) / 2 + extra
    if not b.node.is_placed:
        if angle is None:
            raise AssemblyError(f"{b.node.name} is not placed: put it on its shaft first, or give angle=")
        turn = math.radians(angle)
        spot = a.shifted(distance * math.cos(turn), distance * math.sin(turn))
        return assembly.on_shaft(b, spot, at=(pa.length - pb.length) / 2, contact="mesh")
    if angle is not None:
        raise AssemblyError(f"{b.node.name} is already placed, so angle= would have no effect; leave it out")
    away = (assembly.locate(a.node) @ a.frame).inverse() @ (assembly.locate(b.node) @ b.frame)
    x, y, _ = away.origin
    actual = math.hypot(x, y)
    if actual < 1e-6:
        raise AssemblyError(f"{a.node.name} and {b.node.name} are on the same axis, so they cannot mesh")
    if distance < actual <= distance + CLEARANCE + 1e-6:
        distance = actual
    spot = a.shifted(x * distance / actual, y * distance / actual)
    return assembly.on_shaft(b, spot, contact="mesh")


def _pitch_ref(item: Node | Ref) -> Ref:
    return item if isinstance(item, Ref) else item["pitch"]


__all__ = ["Gear", "gear_center_distance", "mesh_gears"]
