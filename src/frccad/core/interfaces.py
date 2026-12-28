"""Named mechanical interfaces: how parts say what connects to what.

An :class:`Interface` is a name, a :class:`Frame` in the part's own coordinates, and a *spec* that says
what kind of connection it is. Parts are joined by interface, so designs do not need hand-calculated
global coordinates, and the framework can check that the two sides really fit.

There are two families, and they join differently:

* **Face** specs (:class:`Face`, :class:`HolePattern`) meet face to face. Their Z axes point out of the
  material and end up opposed.
* **Axial** specs (:class:`Shaft`, :class:`Bore`) share a line. Their Z axes run along that line and end
  up parallel.
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass, field, replace
from enum import StrEnum

from frccad.core.frames import Frame, Vec3


class Profile(StrEnum):
    """Cross-section of a shaft or bore. ``size`` is across flats for hex, diameter otherwise."""

    ROUND = "round"
    HEX = "hex"
    ROUNDED_HEX = "rounded_hex"  # hex with its corners turned down, such as ThunderHex
    SPLINE = "spline"  # named by the interface's ``standard``, such as "MAXSpline"
    KEYED = "keyed"


@dataclass(frozen=True, slots=True)
class Hole:
    """One hole as it exists in a part. ``depth=None`` means through this part's local material."""

    diameter: float
    depth: float | None = None
    thread: str | None = None  # "10-32" when tapped; ``diameter`` is then the tap drill
    for_fastener: str | None = None  # the screw a clearance hole is meant for
    screw: str | None = None  # the screw that goes into what sits here, such as a rivet nut
    set_by: str = ""  # the maker whose drawing puts it there, so its edge distance is their choice


@dataclass(frozen=True, slots=True)
class Face:
    """A flat mounting face, centred on the frame. Sizes are along the frame's X and Y."""

    size_x: float | None = None
    size_y: float | None = None


@dataclass(frozen=True, slots=True)
class HolePattern:
    """Holes in a flat face, at (x, y) in the frame. ``pilot`` is a locating boss on the axis."""

    points: tuple[tuple[float, float], ...]
    hole: Hole
    pilot_diameter: float | None = None
    pilot_height: float | None = None

    @classmethod
    def circle(
        cls, count: int, diameter: float, hole: Hole, start_deg: float = 0, **pilot: float | None
    ) -> HolePattern:
        import math

        r = diameter / 2
        angles = [math.radians(start_deg + 360 * i / count) for i in range(count)]
        return cls(tuple((r * math.cos(a), r * math.sin(a)) for a in angles), hole, **pilot)

    @classmethod
    def grid(cls, nx: int, ny: int, dx: float, dy: float, hole: Hole) -> HolePattern:
        """A rectangular grid centred on the frame."""
        x0, y0 = (nx - 1) * dx / 2, (ny - 1) * dy / 2
        return cls(tuple((i * dx - x0, j * dy - y0) for i in range(nx) for j in range(ny)), hole)


@dataclass(frozen=True, slots=True)
class Shaft:
    """A male shaft. The frame sits at one end and Z runs along ``length`` into the shaft."""

    profile: Profile
    size: float
    length: float
    standard: str = ""
    corner: float = 0.0  # mm across the turned-down corners of rounded hex; 0 means sharp or not stated


@dataclass(frozen=True, slots=True)
class Bore:
    """A hole that accepts a shaft. The frame sits at one face and Z runs along ``length`` into it.

    ``drives`` is True when the bore transmits torque (a hex hub) and False when it only supports or
    clears the shaft (a round bearing bore on round shaft, a spacer).
    """

    profile: Profile
    size: float
    length: float
    drives: bool = False
    standard: str = ""


@dataclass(frozen=True, slots=True)
class Port:
    """An electrical connector. Z points the way the plug pulls out."""

    connector: str
    clearance: float | None = None  # straight room the plug and wire need along Z
    signals: tuple[str, ...] = ()


@dataclass(frozen=True, slots=True)
class Zone:
    """A box of space that must stay clear, centred on the frame in X and Y and extending along +Z.

    ``why`` is shown in reports: "battery removal", "hex key access", "belt path".
    """

    size: Vec3
    why: str


Spec = Face | HolePattern | Shaft | Bore | Port | Zone
AXIAL = (Shaft, Bore)


@dataclass(frozen=True, slots=True)
class Interface:
    name: str
    frame: Frame
    spec: Spec
    note: str = ""

    @property
    def is_axial(self) -> bool:
        return isinstance(self.spec, AXIAL)


@dataclass(frozen=True, slots=True)
class Fit:
    """A reason two interfaces do or do not go together."""

    ok: bool
    reason: str
    clearance: float | None = None
    details: Sequence[str] = field(default=())


def check_fit(a: Interface, b: Interface, tol: float = 0.05) -> Fit:
    """Whether two interfaces can physically mate. Order does not matter.

    This looks only at the declared interfaces. It does not replace the geometry checks.
    """
    if isinstance(a.spec, Bore) and isinstance(b.spec, Shaft):
        a, b = b, a
    if isinstance(a.spec, Shaft) and isinstance(b.spec, Bore):
        return _shaft_in_bore(a.spec, b.spec, tol)
    if a.is_axial != b.is_axial:
        return Fit(False, f"{a.name} and {b.name} cannot join: one is a shaft or bore, the other is a face")
    if isinstance(a.spec, HolePattern) and isinstance(b.spec, HolePattern):
        return _patterns(a.spec, b.spec)
    if a.is_axial and type(a.spec) is type(b.spec):
        kind = "shafts" if isinstance(a.spec, Shaft) else "bores"
        return Fit(True, f"two {kind} on one line; this only aligns them")
    return Fit(True, "faces can meet")


def _shaft_in_bore(shaft: Shaft, bore: Bore, tol: float) -> Fit:  # noqa: PLR0911 - one return per rule
    gap = bore.size - shaft.size
    names = f"{shaft.profile} {shaft.size:.2f} mm shaft in {bore.profile} {bore.size:.2f} mm bore"
    hexes = (Profile.HEX, Profile.ROUNDED_HEX)
    if bore.profile is Profile.ROUND and not bore.drives and shaft.profile not in (*hexes, Profile.ROUND):
        # A bearing on a keyed or splined shaft sits on its outside.
        across = bore.size - (shaft.corner or shaft.size)
        return Fit(across >= -tol, f"{names}: {'fits' if across >= -tol else 'shaft is too big'}", across)
    if shaft.profile is Profile.SPLINE or bore.profile is Profile.SPLINE:
        same = shaft.profile is bore.profile and shaft.standard == bore.standard
        return Fit(same, f"{names}: spline standards {'match' if same else 'differ'}", gap)
    if shaft.profile in hexes and bore.profile in hexes:
        # A plain hex has sharp corners that a rounded-hex bore does not clear.
        if shaft.profile is Profile.HEX and bore.profile is Profile.ROUNDED_HEX:
            return Fit(False, f"{names}: sharp hex corners do not clear a rounded-hex bore", gap)
        if bore.drives and (shaft.corner or shaft.size * 2 / 3**0.5) <= bore.size:
            return Fit(False, f"{names}: the shaft is so small that it turns inside the bore", gap)
        return Fit(gap >= -tol, f"{names}: {'fits' if gap >= -tol else 'shaft is too big'}", gap)
    if shaft.profile is bore.profile:
        return Fit(gap >= -tol, f"{names}: {'fits' if gap >= -tol else 'shaft is too big'}", gap)
    if bore.profile is Profile.ROUND and shaft.profile in hexes:  # corners are taken as sharp unless given
        corner_gap = bore.size - (shaft.corner or shaft.size * 2 / 3**0.5)
        if bore.drives:
            return Fit(False, f"{names}: a round bore cannot drive a hex shaft", corner_gap)
        return Fit(
            corner_gap >= -tol,
            f"{names}: {'corners clear' if corner_gap >= -tol else 'corners hit'}",
            corner_gap,
        )
    return Fit(False, f"{names}: these profiles do not mate", gap)


def _patterns(a: HolePattern, b: HolePattern) -> Fit:
    if len(a.points) != len(b.points):
        return Fit(False, f"hole counts differ: {len(a.points)} and {len(b.points)}")
    # Face to face, X is shared and Y is reversed.
    want = [(x, -y) for x, y in b.points]
    error = 0.0
    for x, y in a.points:
        nearest = min(want, key=lambda p: (p[0] - x) ** 2 + (p[1] - y) ** 2)
        error = max(error, ((nearest[0] - x) ** 2 + (nearest[1] - y) ** 2) ** 0.5)
        want.remove(nearest)
    return Fit(
        error < 0.25,
        f"hole patterns {'line up' if error < 0.25 else 'do not line up'}: worst error {error:.2f} mm",
        error,
    )


def renamed(interface: Interface, name: str) -> Interface:
    return replace(interface, name=name)
