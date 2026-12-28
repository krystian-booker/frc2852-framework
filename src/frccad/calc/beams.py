"""Section properties, material strength and beam bending.

A 24 in cantilever of 1 x 2 x 1/16 in tube standing on edge, with 25 lb on the end::

    from frccad.calc.beams import PointLoad, bend, rect_tube
    from frccad.units import inch, lbf

    tube = rect_tube(width=inch(1), height=inch(2), wall=inch(1 / 16))
    result = bend(tube, length=inch(24), material="6061-T6", fixed_at=0, loads=[PointLoad(inch(24), lbf(25))])
    print(result.deflection_mm.value, result.stress_mpa.value, result.safety_factor.value)

Results are :class:`~frccad.values.Sourced`. Their status is never better than that of the material data and
other sourced numbers behind them. A result that needs an unknown number is itself unknown. Plain numbers you
pass in are taken as your own design choices; wrap a guess in ``Sourced.estimated(value, "basis")``.

These formulas assume small, elastic deflection. They do not see wall crushing at a load, buckling, or slip in
bolted and riveted joints, so a real frame is softer than the result. :func:`bend` does not see holes either:
one in the top or bottom wall near the largest moment makes a tube weaker than it says.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass
from functools import cache
from typing import Literal

import numpy as np
from numpy.typing import NDArray

from frccad.calc.fasteners import find_material
from frccad.values import MissingDataError, Sourced, Status, weakest

Number = float | Sourced


# Numbers with a source ------------------------------------------------------------------------------


def known(value: Number, what: str) -> float:
    """The plain number, or ``MissingDataError`` naming ``what`` when it is unknown."""
    return value.require(what) if isinstance(value, Sourced) else float(value)


def derived(value: float, note: str, *inputs: Number) -> Sourced:
    """A calculated result, no more trustworthy than its weakest sourced input."""
    sourced = [v for v in inputs if isinstance(v, Sourced)]
    status = max(Status.CALCULATED, weakest(*sourced), key=lambda s: s.rank) if sourced else Status.CALCULATED
    return Sourced(value, status, note=note)


def missing(*inputs: Number) -> Sourced | None:
    """The first unknown input, or None when everything is known."""
    return next((v for v in inputs if isinstance(v, Sourced) and not v.known), None)


# Materials ------------------------------------------------------------------------------------------


@dataclass(frozen=True, slots=True)
class Strength:
    """What bending and twisting need to know about a material. All in MPa (N/mm^2)."""

    name: str
    modulus: Sourced
    yield_strength: Sourced
    shear_modulus: Sourced

    @classmethod
    def of(cls, name: str) -> Strength:
        """Read a material such as ``"6061-T6"`` or ``"polycarbonate"`` from the catalog.

        A specified minimum yield is used before any typical value. What the catalog lacks stays unknown.
        """
        try:
            entry = find_material(name)
        except MissingDataError:
            unknown = Sourced.unknown(f"material {name!r} is not in the catalog")
            return cls(name, unknown, unknown, unknown)
        yields = [entry.value(k) for k in ("yield_min", "yield_low", "yield", "yield_typical")]
        found = next((y for y in yields if y.known), None)
        shear = entry.value("shear_modulus")
        return cls(
            name,
            entry.value("modulus"),
            found or Sourced.unknown(f"no yield strength for {name!r} in the catalog"),
            shear if shear.known else Sourced.unknown(f"no shear modulus for {name!r} in the catalog"),
        )


# Sections -------------------------------------------------------------------------------------------


@dataclass(frozen=True, slots=True)
class Section:
    """A cross-section, in mm. ``height`` is vertical (Z) and ``width`` sideways (Y), as in ``RectTube``.

    ``i_height`` resists a load along the height; ``i_width`` resists one along the width. ``c_`` is the
    distance to the outermost fibre. Twist is ``T x L / (G x j)`` and peak shear is ``T / torsion_modulus``.
    """

    name: str
    area: float  # mm^2
    i_height: float  # mm^4
    i_width: float  # mm^4
    c_height: float  # mm
    c_width: float  # mm
    j: float  # mm^4
    torsion_modulus: float  # mm^3


def rect_tube(*, width: float, height: float, wall: float) -> Section:
    """Rectangular tube with sharp corners. Torsion uses the thin-wall (Bredt) formula.

    Real tube has rounded corners, so it is a little weaker than this.
    """
    if not 0 < 2 * wall < min(width, height):
        raise ValueError(f"a {wall:.2f} mm wall does not make a {width:.1f} x {height:.1f} mm tube")
    b, h = width - 2 * wall, height - 2 * wall
    bm, hm = width - wall, height - wall
    enclosed = bm * hm
    return Section(
        f"{width:.1f} x {height:.1f} x {wall:.2f} mm tube",
        width * height - b * h,
        (width * height**3 - b * h**3) / 12,
        (height * width**3 - h * b**3) / 12,
        height / 2,
        width / 2,
        4 * enclosed**2 * wall / (2 * (bm + hm)),
        2 * enclosed * wall,
    )


def flat_bar(*, width: float, height: float) -> Section:
    """Solid rectangle, such as a plate on edge. Torsion uses the standard rectangle approximation."""
    a, b = max(width, height), min(width, height)
    if b <= 0:
        raise ValueError("bar sizes must be positive")
    # Roark: K = a b^3 (1/3 - 0.21 (b/a)(1 - b^4 / 12 a^4)); peak shear T (3a + 1.8b) / (a^2 b^2).
    return Section(
        f"{width:.1f} x {height:.1f} mm bar",
        a * b,
        width * height**3 / 12,
        height * width**3 / 12,
        height / 2,
        width / 2,
        a * b**3 * (1 / 3 - 0.21 * (b / a) * (1 - b**4 / (12 * a**4))),
        a**2 * b**2 / (3 * a + 1.8 * b),
    )


def round_bar(diameter: float, *, bore: float = 0.0) -> Section:
    """Round bar, or round tube when ``bore`` is given. Exact."""
    if not 0 <= bore < diameter:
        raise ValueError(f"a {bore:.2f} mm bore does not fit in a {diameter:.2f} mm bar")
    i = math.pi * (diameter**4 - bore**4) / 64
    name = f"{diameter:.2f} mm round" + (f", {bore:.2f} mm bore" if bore else "")
    area = math.pi * (diameter**2 - bore**2) / 4
    return Section(name, area, i, i, diameter / 2, diameter / 2, 2 * i, 4 * i / diameter)


def hex_bar(across_flats: float, *, corner_diameter: float | None = None, bore: float = 0.0) -> Section:
    """Hex bar. ``corner_diameter`` is set for rounded hex, and ``bore`` for a hole down the middle.

    Bending is the same in every direction; the stress is taken at a corner. Torsion has no closed form.
    It is solved numerically here and gives J = 0.1151 F^4 and T / (0.1877 F^3) for a sharp hex, against
    0.1152 and 0.1879 in Timoshenko and Goodier. A bore is treated as lost material, which is accurate only
    while it is less than about half of the width.
    """
    sharp = across_flats * 2 / math.sqrt(3)
    corner = sharp if corner_diameter is None else min(corner_diameter, sharp)
    if not across_flats <= corner:
        raise ValueError(f"a {corner:.2f} mm corner diameter cuts the flats of {across_flats:.2f} mm hex")
    if not 0 <= bore <= 0.6 * across_flats:
        raise ValueError(f"a {bore:.2f} mm bore is too big for this formula in {across_flats:.2f} mm hex")
    area, polar, j, modulus = _hex_factors(round(corner / across_flats, 9))
    f = across_flats
    lost_j = math.pi * bore**4 / 32
    i = (polar * f**4 - lost_j) / 2
    name = f"{f:.2f} mm {'hex' if corner_diameter is None else 'rounded hex'}"
    return Section(
        name + (f", {bore:.2f} mm bore" if bore else ""),
        area * f**2 - math.pi * bore**2 / 4,
        i,
        i,
        corner / 2,
        corner / 2,
        j * f**4 - lost_j,
        modulus * f**3 * (1 - lost_j / (j * f**4)),
    )


@cache
def _hex_factors(corner: float) -> tuple[float, float, float, float]:
    """(area, polar second moment, J, torsion modulus) of a hex one unit across flats.

    Torsion is Prandtl's stress function: phi = -r^2/2 + sum a_k r^(6k) cos(6 k t), with the a_k chosen so
    that phi is zero on the outline. One twelfth of the section is enough, from mid-flat to a corner.
    """
    t = np.linspace(0, math.pi / 6, 1201)
    r = np.minimum(0.5 / np.cos(t), corner / 2)
    scaled = r / 0.5
    powers = 6 * np.arange(24)
    basis = scaled[:, None] ** powers * np.cos(powers * t[:, None])
    size = np.abs(basis).max(axis=0)
    a = np.linalg.lstsq(basis / size, r**2 / 2, rcond=None)[0] / size
    along = -(r**4) / 8 + (basis * (0.25 * scaled[:, None] ** 2 / (powers + 2)) * a).sum(axis=1)
    j = 24 * float(np.trapezoid(along, t))
    midflat_shear = abs(-0.5 + float((a * powers).sum()) / 0.5)
    return (
        6 * float(np.trapezoid(r**2, t)),
        3 * float(np.trapezoid(r**4, t)),
        j,
        j / midflat_shear,
    )


Outline = NDArray[np.float64]  # corners of a polygon, one (x, y) in each row


def net_section(gross: Section, loops: Sequence[Outline], removed: Sequence[Outline]) -> Section:
    """``gross`` less the polygons ``removed``, as drilling across a shaft does.

    ``loops`` is the shape of ``gross``: outside edges run counter-clockwise and inside ones clockwise. The
    result is for the worst direction of bending, because a turning shaft meets every direction: ``i_`` is the
    smallest second moment about the new centre, and moment x ``c_`` / ``i_`` is the highest stress. For
    twist, both torsion values lose the same share as the polar second moment, which for a hole ``d`` through
    a round bar ``D`` gives the usual pi D^3 / 16 - d D^2 / 6 (Peterson; Shigley, table A-15). The stress peak
    at the edge of a hole is not included.
    """
    from manifold3d import CrossSection

    # Clockwise loops would count as holes in what is removed, so turn them all the same way.
    cutters = [r if _moments([r])[0] > 0 else r[::-1] for r in removed]
    left = CrossSection(list(loops)) - CrossSection(cutters)
    if left.area() < 0.01 * gross.area:
        raise ValueError(f"the holes leave almost nothing of the {gross.name}; use smaller ones")
    polar = np.trace(_moments(loops)[2])
    edges = left.to_polygons()
    area, centre, second = _moments(edges)
    inertia = float(np.linalg.eigvalsh(second)[0])
    # A moment m stresses the point r by m . (second^-1 r), so the worst direction gives the length of that.
    peak = float(np.linalg.norm((np.vstack(edges) - centre) @ np.linalg.inv(second), axis=1).max())
    kept = float(np.trace(second) / polar)
    return Section(
        f"{gross.name}, less the holes across it",
        area,
        inertia,
        inertia,
        peak * inertia,
        peak * inertia,
        gross.j * kept,
        gross.torsion_modulus * kept,
    )


def _moments(loops: Sequence[Outline]) -> tuple[float, Outline, Outline]:
    """(area, centre, second moments about the centre) of a shape whose inner loops run clockwise."""
    area, first, second = 0.0, np.zeros(2), np.zeros((2, 2))
    for a in loops:
        b = np.roll(a, -1, axis=0)
        cross = a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]
        area += cross.sum() / 2
        first += ((a + b) * cross[:, None]).sum(axis=0) / 6
        second += sum((np.einsum("i,ij,ik", cross, p, q) for p, q in ((a, a), (b, b), (a + b, a + b)))) / 24
    centre = first / area
    return float(area), centre, second - area * np.outer(centre, centre)


# Beams ----------------------------------------------------------------------------------------------


@dataclass(frozen=True, slots=True)
class PointLoad:
    """``newtons`` pushing across the beam, ``at`` mm from its start."""

    at: float
    newtons: float


@dataclass(frozen=True, slots=True)
class SpreadLoad:
    """``newtons`` in total, spread evenly from ``start`` to ``end``. Use it for the beam's own weight."""

    start: float
    end: float
    newtons: float

    def __post_init__(self) -> None:
        if not self.end > self.start:
            raise ValueError(
                f"a spread load must end after it starts, but this one runs from {self.start:g} to "
                f"{self.end:g} mm; measure both from the start of the beam, and use PointLoad for one place"
            )


@dataclass(frozen=True, slots=True)
class BeamResult:
    deflection_mm: Sourced  # the largest, as a positive number
    deflection_at: float
    stress_mpa: Sourced
    stress_at: float
    moment_nm: float  # the largest bending moment
    support_loads: tuple[tuple[float, float], ...]  # (position, newtons pushing on the support)
    safety_factor: Sourced  # yield strength over stress


def bend(
    section: Section,
    *,
    length: float,
    material: str | Strength,
    loads: Sequence[PointLoad | SpreadLoad],
    supports: Sequence[float] = (),
    fixed_at: float | None = None,
    along: Literal["height", "width"] = "height",
) -> BeamResult:
    """Bend a straight beam. ``supports`` are pins that hold it up; ``fixed_at`` is a rigid clamp.

    Give ``supports=(0, length)`` for a rail between two uprights, or ``fixed_at=0`` for a cantilever. All
    loads act along the section's ``height`` or its ``width``.
    """
    strength = Strength.of(material) if isinstance(material, str) else material
    inertia, c = (
        (section.i_height, section.c_height) if along == "height" else (section.i_width, section.c_width)
    )
    e = strength.modulus.value
    line = solve_line(
        length,
        [(0.0, length, (e or 1.0) * inertia)],
        supports,
        loads,
        clamp=fixed_at,
    )
    moment = float(np.abs(line.moment).max())
    stress = moment * c / inertia
    where = float(line.z[(int(np.abs(line.moment).argmax()) + 1) // 2])
    peak = int(np.abs(line.deflection).argmax())
    note = f"elastic bending of {section.name}, {strength.name}"
    return BeamResult(
        Sourced.unknown(f"no modulus for {strength.name}")
        if e is None
        else derived(float(abs(line.deflection[peak])), note, strength.modulus),
        float(line.z[peak]),
        derived(stress, note),
        where,
        moment / 1000,
        tuple(zip(line.supports, line.reactions, strict=True)),
        safety_factor(strength.yield_strength, derived(stress, note)),
    )


def safety_factor(yield_strength: Sourced, stress: Sourced) -> Sourced:
    """Yield over stress. Unknown when either is unknown, and infinite when nothing is loaded."""
    if gap := missing(yield_strength, stress):
        return Sourced.unknown(gap.note)
    s = known(stress, "stress")
    ratio = known(yield_strength, "yield strength") / s if s > 0 else math.inf
    return derived(ratio, "yield strength / stress", yield_strength, stress)


@dataclass(frozen=True, slots=True)
class Line:
    """One plane of bending at many points along a beam. ``moment`` holds each piece's two ends in turn."""

    z: NDArray[np.float64]
    deflection: NDArray[np.float64]  # mm
    slope: NDArray[np.float64]  # rad
    moment: NDArray[np.float64]  # N-mm: start and end of piece 0, start and end of piece 1, ...
    supports: tuple[float, ...]
    reactions: tuple[float, ...]  # N pushing on each support


def _places(length: float, marks: Sequence[float]) -> NDArray[np.float64]:
    """Where to divide a beam: at every mark, and in between. Marks closer than length / 5000 become one.

    A piece much shorter than that would spoil the arithmetic of :func:`solve_line`.
    """
    close, kept = length / 5000, [0.0]
    for mark in sorted(marks):
        if mark - kept[-1] > close and length - mark > close:
            kept.append(mark)
    fixed = np.array([*kept, length])
    filler = np.linspace(0, length, 121)
    return np.sort([*fixed, *(p for p in filler if np.abs(fixed - p).min() > length / 500)])


def solve_line(
    length: float,
    stiffness: Sequence[tuple[float, float, float]],
    supports: Sequence[float],
    loads: Sequence[PointLoad | SpreadLoad],
    clamp: float | None = None,
) -> Line:
    """Euler-Bernoulli beam solved with cubic elements, which are exact between loads.

    ``stiffness`` lists (start, end, E x I). Any number of supports is allowed. The supports must carry what
    the loads put on, or it raises ``ArithmeticError``.
    """
    if length <= 0:
        raise ValueError("a beam needs a positive length")
    if clamp is None and len(set(supports)) < 2:
        raise ValueError("a beam needs two supports, or fixed_at for a clamped end")
    props = (*supports, *((clamp,) if clamp is not None else ()))
    pushes = [
        (p.at, p.at, p.newtons) if isinstance(p, PointLoad) else (p.start, p.end, p.newtons) for p in loads
    ]
    marks = [*props, *(p for s in (*stiffness, *pushes) for p in s[:2])]
    if not all(-1e-6 <= m <= length + 1e-6 for m in marks):
        raise ValueError(f"a load or support at {min(marks):.1f} or {max(marks):.1f} mm is off the beam")
    z = _places(length, marks)
    n = len(z)

    def node(at: float) -> int:
        return int(np.abs(z - at).argmin())

    if len({node(p) for p in props}) < len(props):
        places = ", ".join(f"{p:g}" for p in props)
        raise ValueError(f"two of the supports at {places} mm are in the same place; give that place once")
    k, f, evenly = np.zeros((2 * n, 2 * n)), np.zeros(2 * n), np.zeros(n - 1)
    for start, end, newtons in pushes:
        first, last = node(start), node(end)
        if first == last:
            f[2 * first] += newtons
        else:
            evenly[first:last] += newtons / (z[last] - z[first])
    pieces = []
    for i in range(n - 1):
        h, middle = z[i + 1] - z[i], (z[i] + z[i + 1]) / 2
        ei = next((s[2] for s in stiffness if s[0] - 1e-6 <= middle <= s[1] + 1e-6), None)
        if ei is None:
            raise ValueError(f"no section is given at {middle:.1f} mm")
        e = (
            ei
            / h**3
            * np.array(
                [
                    [12, 6 * h, -12, 6 * h],
                    [6 * h, 4 * h * h, -6 * h, 2 * h * h],
                    [-12, -6 * h, 12, -6 * h],
                    [6 * h, 2 * h * h, -6 * h, 4 * h * h],
                ]
            )
        )
        own = evenly[i] * np.array([h / 2, h * h / 12, h / 2, -h * h / 12])
        at = slice(2 * i, 2 * i + 4)
        k[at, at] += e
        f[at] += own
        pieces.append((at, e, own))
    held = [2 * node(s) for s in supports]
    if clamp is not None:
        held += [2 * node(clamp), 2 * node(clamp) + 1]
    free = np.setdiff1d(np.arange(2 * n), held)
    u = np.zeros(2 * n)
    u[free] = np.linalg.solve(k[np.ix_(free, free)], f[free])
    push = f - k @ u
    applied, carried = sum(p[2] for p in pushes), sum(push[2 * node(p)] for p in props)
    if not abs(applied - carried) <= 1e-3 * sum(abs(p[2]) for p in pushes) + 1e-9:
        raise ArithmeticError(f"the supports carry {carried:.3g} N of the {applied:.3g} N on this beam")
    moment = np.empty(2 * (n - 1))
    for i, (at, e, own) in enumerate(pieces):
        ends = e @ u[at] - own
        moment[2 * i], moment[2 * i + 1] = -ends[1], ends[3]
    return Line(z, u[::2], u[1::2], moment, props, tuple(float(push[2 * node(s)]) for s in props))
