"""Bolted and riveted joints: engagement, pull-out, torque, preload, shear, bearing, edges and groups.

    from frccad.calc.fasteners import pull_out, screw_joint, torque_guide

    pull_out("10-32", engagement=inch(0.125), material="6061-T6").value      # N, thread strips here
    torque_guide(Screw(length=inch(0.75)), engagement=inch(0.125), into="6061-T6").text()

Loads are newtons, torque is N-m, stress is MPa. Every load here is an **ultimate** or yield limit, not a
safe working load: divide by a safety factor. All formulas are for steady loads. Impact, vibration and
fatigue are not covered, and those are what usually break or loosen screws on a robot.
"""

from __future__ import annotations

import math
import re
from collections.abc import Sequence
from dataclasses import dataclass, field
from typing import Literal

from frccad.catalog import materials
from frccad.catalog.registry import Component, of_category
from frccad.parts.fasteners import AnyScrew, BlindRivet, row_value, thread
from frccad.values import MissingDataError, Sourced, Status, weakest

NASA = "NASA RP-1228 (Barrett, Fastener Design Manual, 1990)"

NUT_FACTOR = 0.20  # T = K F d, plain dry steel
NUT_FACTOR_RANGE = (0.10, 0.25)  # DuPont, "Know your fastener K factor"
TIGHTENING_SPREAD = {"feel": 0.35, "torque wrench": 0.25}  # NASA RP-1228, table VII
THREAD_SAFETY = 2.0  # keeps the preload at half of what strips the thread

EDGE_TARGET = 2.0  # hole centre to edge, in fastener diameters: NASA RP-1228 nominal
EDGE_MINIMUM = 1.5  # NASA RP-1228 minimum
EDGE_TARGET_PLASTIC = 2.5  # estimated: cracks start at holes in polycarbonate (research 07, FAS-04)
SPACING_TARGET = 4.0  # NASA RP-1228 nominal spacing, in diameters
SPACING_MINIMUM = 2.5  # x the screw's own diameter: Aluminum Design Manual 2015 J.5.2; #10 on 1/2 in: 2.63

OVERLAP = 1.0  # mm that a head, washer or nut must be wider than its hole; estimated, half on each side

THREADS_WANTED = 5.0  # full threads in a tapped hole; FRCDesign fastener page
THREADS_MINIMUM = 4.0  # the same source allows four for light loads


# Materials ---------------------------------------------------------------------------------------------


def find_material(name: str) -> Component:
    """A catalog material by the short names designs use, such as "6061-T6" or "polycarbonate"."""
    exact = materials.material(name)
    if exact is not None:
        return exact
    text = name.strip().lower().replace(" ", "-")
    near = [
        c
        for c in of_category("material", "sheet")
        if c.id.endswith("-" + text) or c.id.partition(".")[2] == text
    ]
    if len(near) == 1:
        return near[0]
    raise MissingDataError(f"material {name!r}", "catalog")


_POLYCARBONATE = {"pc", "polycarb", "polycarbonate", "lexan", "tuffak", "makrolon"}
_PLASTIC = re.compile(
    r"(poly\w*|pc|lexan|tuffak|makrolon|abs|asa|acetal|delrin|pom|acrylic|plexiglass?|hdpe|ldpe|uhmw\w*|nylon\w*"
    r"|onyx|pa\d*|paht|ppa|pla|petg?|pctg|pp|ppe|pps|pei|ultem|peek|pekk|ptfe|teflon|pvc|hips|srpp|tp[ue]\d*a?"
    r"|resin|rubber|neoprene|foam|plastic)(cf|gf|hf)?"
)
_COMPOSITE = re.compile(
    r"carbonfiber|carbonfibre|cfrp|gfrp|fiberglass|fibreglass|garolite|g10|fr4|composite|dibond"
)
_WOOD = re.compile(r"plywood|birch|wood|hardwood|mdf|oak|pine|maple|osb")
_METAL = re.compile(
    r"al|alumini?um|alloy|\w*steel|stainless|iron|brass|bronze|copper|titanium|magnesium|zinc"
    r"|[1-8]\d{3}(t\d+|h\d+)?|30[34]l?|316l?|4[124]0c?|6al4v|ti6al4v"
)


def _words(name: str) -> list[str]:
    text = re.sub(r"carbon[ -]fib(er|re)", "carbonfiber", name.lower())
    return re.split(r"[^a-z0-9]+", text)


def material_kind(name: str) -> Literal["metal", "plastic", "wood", "composite"] | None:
    """What a material is, from its name or its catalog entry, or None when neither tells.

    Never treat None as metal: a thread in plastic strips, and threadlocker cracks polycarbonate.
    """
    listed = materials.material(name)
    kinds: tuple[tuple[Literal["metal", "plastic", "wood", "composite"], re.Pattern[str]], ...] = (
        ("plastic", _PLASTIC), ("composite", _COMPOSITE), ("wood", _WOOD), ("metal", _METAL),
    )  # fmt: skip
    words = [*_words(name), *(_words(listed.name) if listed else [])]
    return next((kind for kind, known in kinds if any(known.fullmatch(w) for w in words)), None)


def is_polycarbonate(name: str) -> bool:
    """True for polycarbonate sheet and for filaments that contain it."""
    return bool(set(_words(name)) & _POLYCARBONATE)


def is_plastic(name: str) -> bool:
    """True for sheet plastics and printed parts, which crack, creep and need wide washers."""
    return material_kind(name) == "plastic"


def ultimate_tensile(name: str) -> Sourced:
    """Ultimate tensile strength in MPa, a specified minimum when one exists."""
    owner = find_material(name)
    for value in ("ultimate_tensile_min", "ultimate_tensile_typical", "ultimate_tensile"):
        found = owner.value(value)
        if found.known:
            return found
    return Sourced.unknown(f"no tensile strength for {name}")


def ultimate_shear(name: str) -> Sourced:
    """Ultimate shear strength in MPa: published, or 0.6 of tensile strength.

    Source of the 0.6: NASA RP-1228 gives it for alloy steel. For aluminium it is an estimate; published
    values for 6061-T6 and 5052-H32 are close to it.
    """
    owner = find_material(name)
    published = owner.value("shear_strength_typical")
    if published.known:
        return published
    tensile = ultimate_tensile(name)
    if tensile.value is None:
        return tensile
    return Sourced.estimated(0.6 * tensile.value, f"0.6 x tensile strength of {name}")


def yield_strength(name: str) -> Sourced:
    owner = find_material(name)
    for value in ("yield_min", "yield_low", "yield", "yield_typical"):
        found = owner.value(value)
        if found.known:
            return found
    return Sourced.unknown(f"no yield strength for {name}")


# Threads -----------------------------------------------------------------------------------------------


def threads_engaged(thread_name: str, engagement: float) -> float:
    """How many full threads fit in ``engagement`` mm."""
    return engagement / thread(thread_name).pitch


def pull_out(thread_name: str, engagement: float, material: str) -> Sourced:
    """Load in newtons that strips a tapped hole: ``P = pi d_m F_s L / 3``.

    Source: NASA RP-1228 p. 21. ``d_m`` is the pitch diameter, ``F_s`` the ultimate shear strength of the
    *threaded part* and ``L`` the engagement. The 1/3 is empirical and allows for thread mismatch.
    Assumes a steady load, full threads and metal all round. Not for plastic: use an insert there.
    """
    if is_plastic(material):
        raise ValueError(
            f"threads cut in {material} are not covered; use a nut or a heat-set insert (into='insert')"
        )
    shear = ultimate_shear(material)
    t = thread(thread_name)
    force = math.pi * t.pitch_diameter * shear.require("shear strength", material) * max(engagement, 0) / 3
    status = max(Status.CALCULATED, shear.status, key=lambda s: s.rank)
    return Sourced(force, status, shear.source, f"{NASA} p. 21, {shear.note or 'published shear strength'}")


def engagement_for(thread_name: str, material: str, load: float) -> float:
    """The engagement in mm at which ``pull_out`` equals ``load``. Apply a safety factor to the load."""
    return load / pull_out(thread_name, 1.0, material).require("pull-out", material)


# Screws ------------------------------------------------------------------------------------------------


def screw_tension(screw: AnyScrew) -> Sourced:
    """Ultimate tension of the screw itself, in newtons, from the maker's table."""
    try:
        value = row_value(screw.row, screw.component_id, "tensile_min")
        return Sourced(value, Status.MANUFACTURER_VERIFIED, note="maker's minimum tensile load")
    except MissingDataError as missing:
        return Sourced.unknown(str(missing))


def screw_shear(screw: AnyScrew, *, threads_in_shear: bool = True) -> Sourced:
    """Ultimate single shear in newtons.

    With threads in the shear plane: 0.6 x tensile strength x stress area (0.55 for stainless), from
    NASA RP-1228 p. 21. With the plain body there: the maker's body shear value. Short screws are threaded
    to the head, so threads are normally in the plane.
    """
    if not threads_in_shear:
        try:
            value = row_value(screw.row, screw.component_id, "single_shear_body_min", "single_shear_min")
            return Sourced(value, Status.MANUFACTURER_VERIFIED, note="maker's single shear")
        except MissingDataError as missing:
            return Sourced.unknown(str(missing))
    strength = screw.component.value("ultimate_tensile_min")
    if strength.value is None:
        return Sourced.unknown(f"{screw.component_id} has no tensile strength")
    ratio = 0.55 if screw.material == "stainless" else 0.6
    note = f"{ratio} x tensile strength x stress area ({NASA})"
    return Sourced(ratio * strength.value * screw.info.stress_area, Status.CALCULATED, strength.source, note)


def seating_torque(screw: AnyScrew) -> Sourced:
    """The maker's tightening torque in N-m. It assumes the parts are as strong as the screw."""
    names = ("seating_torque_plain", "seating_torque")
    try:
        value = row_value(screw.row, screw.component_id, *names)
        return Sourced(value, Status.MANUFACTURER_VERIFIED, note="maker's seating torque, plain finish")
    except MissingDataError as missing:
        return Sourced.unknown(str(missing))


@dataclass(frozen=True, slots=True)
class TorqueGuide:
    """How hard to tighten a screw, and the wide band of clamp force that gives."""

    torque: float  # N-m
    preload: float  # N, expected clamp force
    low: float  # N
    high: float  # N
    limited_by: str
    method: str
    status: Status

    def text(self) -> str:
        from frccad.units import N_PER_LBF, lbf_in

        return (
            f"tighten to {self.torque / lbf_in(1):.0f} in-lb ({self.torque:.2f} N-m) by {self.method}. "
            f"Expect about {self.preload / N_PER_LBF:.0f} lbf of clamp, but anywhere from "
            f"{self.low / N_PER_LBF:.0f} to {self.high / N_PER_LBF:.0f} lbf. Limited by {self.limited_by}"
        )


def torque_guide(
    screw: AnyScrew,
    *,
    engagement: float | None = None,
    into: str | None = None,
    under_head: str | None = None,
    hole: float | None = None,
    method: str = "feel",
) -> TorqueGuide:
    """A tightening torque that should not break anything, with the clamp force it may give.

    ``engagement`` and ``into`` describe a tapped hole; leave both out for a steel nut. ``under_head`` is
    the material the head presses on, and ``hole`` its clearance hole.

    Uses ``T = K F d`` with K = 0.2 for dry plain steel. K may really be 0.10 to 0.25, and NASA RP-1228
    table VII gives a spread of 35 percent by feel and 25 percent with a torque wrench. The torque is set so
    that the high end of that spread stays below half the pull-out load and below bearing yield under the
    head, and never above the maker's seating torque. Locknut drag and lubricant are not included.
    """
    if (engagement is None) != (into is None):
        raise ValueError("give both engagement and into for a tapped hole, or neither for a nut")
    if method not in TIGHTENING_SPREAD:
        raise ValueError(f"method must be one of {', '.join(TIGHTENING_SPREAD)}")
    spread = TIGHTENING_SPREAD[method]
    d = screw.info.major / 1000
    maker = seating_torque(screw)
    known = [maker]
    limits: list[tuple[float, str]] = []
    if maker.value is not None:
        limits.append((maker.value, "the maker's seating torque for the screw"))
    if engagement is not None and into is not None:
        strip = pull_out(screw.thread, engagement, into)
        known.append(strip)
        force = strip.require("pull-out", into) / THREAD_SAFETY / (1 + spread)
        limits.append((NUT_FACTOR * force * d, f"thread strength in {into}"))
    if under_head is not None:
        bearing = yield_strength(under_head)
        known.append(bearing)
        hole = hole if hole is not None else screw.info.close or screw.info.major
        area = math.pi / 4 * (screw.head_diameter**2 - hole**2)
        force = bearing.require("yield strength", under_head) * area / (1 + spread)
        limits.append((NUT_FACTOR * force * d, f"crushing of {under_head} under the head; a washer helps"))
    if not limits:
        raise MissingDataError("seating torque", screw.component_id)
    torque, why = min(limits)
    preload = torque / (NUT_FACTOR * d)
    return TorqueGuide(torque, preload, preload * (1 - spread), preload * (1 + spread), why, method,
                       max(Status.CALCULATED, weakest(*(k for k in known if k.known)), key=lambda s: s.rank),
                       )  # fmt: skip


# Plates ------------------------------------------------------------------------------------------------


def edge_limits(material: str) -> tuple[float, float]:
    """(minimum, wanted) distance from hole centre to edge, in fastener diameters.

    1.5 and 2 are from NASA RP-1228 p. 21. 2.5 is an estimate from cracked robot parts, for everything that
    is not known to be metal.
    """
    return EDGE_MINIMUM, EDGE_TARGET if material_kind(material) == "metal" else EDGE_TARGET_PLASTIC


def bearing_strength(diameter: float, thickness: float, material: str, edge: float | None = None) -> Sourced:
    """Load in newtons at which a fastener tears or crushes its hole.

    Two failures are checked. *Crushing*: ``2 x tensile strength x d x t``. *Tearing out to the edge*:
    two shear planes, ``2 x shear strength x (edge - d/2) x t``, with ``edge`` from hole centre to the edge
    the load pulls towards. The factor 2 on tensile strength is a usual allowance for ductile metal at an
    edge distance of 2 d or more and is an estimate here. Not valid for plastic, which cracks instead.
    """
    if is_plastic(material):
        raise ValueError(f"{material} cracks at holes before it yields; test the joint or add a metal plate")
    tensile = ultimate_tensile(material)
    crush = 2 * tensile.require("tensile strength", material) * diameter * thickness
    if edge is None:
        return Sourced.estimated(crush, f"crushing of {material}; edge distance not considered")
    shear = ultimate_shear(material).require("shear strength", material)
    tear = 2 * shear * max(edge - diameter / 2, 0.0) * thickness
    what = "tearing out to the edge" if tear < crush else "crushing"
    return Sourced.estimated(min(crush, tear), f"{what} of {material}")


# Joints ------------------------------------------------------------------------------------------------


@dataclass(frozen=True, slots=True)
class Layer:
    """One clamped part. ``edge`` is hole centre to the nearest edge."""

    material: str
    thickness: float
    edge: float | None = None


@dataclass(frozen=True, slots=True)
class Capacity:
    """Ultimate loads for **one** fastener, in newtons, and what fails first."""

    shear: float
    tension: float
    shear_fails: str
    tension_fails: str
    status: Status
    notes: tuple[str, ...] = field(default=())

    def margin(self, shear: float = 0.0, tension: float = 0.0) -> float:
        """Load factor to failure under both loads together. 2.0 means it would break at twice the load.

        Uses the straight-line rule ``R1 + R2 = 1``, the most conservative of NASA RP-1228's curves.
        """
        used = shear / self.shear + tension / self.tension
        return math.inf if used <= 0 else 1 / used


def screw_joint(
    screw: AnyScrew, layers: Sequence[Layer], *, engagement: float | None = None, into: str | None = None
) -> Capacity:
    """Ultimate shear and tension of one screw. Give ``engagement`` and ``into`` for a tapped hole.

    With neither, a nut as strong as the screw is assumed. Pull-through of the head is not checked.
    """
    if (engagement is None) != (into is None):
        raise ValueError("give both engagement and into for a tapped hole, or neither for a nut")
    shear = {"the screw shears": screw_shear(screw)}
    for layer in layers:
        name = f"the {layer.thickness:.1f} mm {layer.material} layer fails"
        shear[name] = bearing_strength(screw.shank_diameter, layer.thickness, layer.material, layer.edge)
    tension = {"the screw breaks": screw_tension(screw)}
    if engagement is not None and into is not None:
        tension[f"the thread in {into} strips"] = pull_out(screw.thread, engagement, into)
    return _capacity(shear, tension)


def rivet_joint(rivet: BlindRivet, layers: Sequence[Layer]) -> Capacity:
    """Ultimate shear and tension of one set blind rivet, from the maker's table and the layers."""
    maker = Status.MANUFACTURER_VERIFIED
    shear = {"the rivet shears": Sourced(rivet.shear_strength, maker)}
    for layer in layers:
        name = f"the {layer.thickness:.1f} mm {layer.material} layer fails"
        shear[name] = bearing_strength(rivet.diameter, layer.thickness, layer.material, layer.edge)
    return _capacity(shear, {"the rivet pulls apart": Sourced(rivet.tension_strength, maker)})


def _capacity(shear: dict[str, Sourced], tension: dict[str, Sourced]) -> Capacity:
    for name, value in (*shear.items(), *tension.items()):
        if value.value is None:
            raise MissingDataError(f"strength for the case where {name} ({value.note})")
    s = min(shear, key=lambda k: shear[k].require(k))
    t = min(tension, key=lambda k: tension[k].require(k))
    status = weakest(*shear.values(), *tension.values())
    return Capacity(shear[s].require(s), tension[t].require(t), s, t, status)


def group_shear(
    points: Sequence[tuple[float, float]],
    force: tuple[float, float],
    at: tuple[float, float],
    moment_nm: float = 0.0,
) -> list[float]:
    """Shear on each fastener of a pattern, in newtons, when a force acts away from its middle.

    ``points`` and ``at`` are mm in the plane of the joint. Every fastener takes an equal share of the
    force, plus a share of the moment that grows with its distance from the centroid (NASA RP-1228 fig. 29,
    Shigley ch. 8). Assumes equal fasteners, rigid plates and close holes. Real joints share load less
    evenly because of hole clearance.
    """
    if not points:
        raise ValueError("a fastener group needs at least one point")
    n = len(points)
    cx, cy = sum(p[0] for p in points) / n, sum(p[1] for p in points) / n
    turning = moment_nm * 1000 + (at[0] - cx) * force[1] - (at[1] - cy) * force[0]
    inertia = sum((x - cx) ** 2 + (y - cy) ** 2 for x, y in points)
    if inertia < 1e-9 and abs(turning) > 1e-6:
        raise ValueError("one fastener cannot resist a moment; add more, spread out")
    spin = turning / inertia if inertia else 0.0
    return [math.hypot(force[0] / n - spin * (y - cy), force[1] / n + spin * (x - cx)) for x, y in points]
