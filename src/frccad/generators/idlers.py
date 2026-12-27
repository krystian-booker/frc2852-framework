"""An idler that makes a belt between two fixed shafts as tight as it has to be.

A belt fits only when its shafts are at most 0.08 mm further apart, or 0.5 mm closer, than it needs. Holes
that are drilled by hand are never that good, not even in a printed guide. So take the next longer belt, and
let an idler press on its back. The idler's screw goes through a hole much wider than itself: push the idler
against the belt, and tighten the nut::

    drive = plan_drive(..., kinds=["belt"], idler=1)               # for a motor's own belt
    link = plan_link(..., kinds=["belt"], idler=1)                 # for a belt between two rollers
    link_rollers(arm, first, second, link, plate=left)

These choose a distance at which an idler has room and reaches far enough. For wheels of your own there is
:class:`Tightened`. The idler is a short tube on two bearings, and everything in it is in the catalog. For a
chain, use a printed cam: :mod:`frccad.generators.cams`.
"""

from __future__ import annotations

import math
from collections.abc import Iterator, Sequence
from dataclasses import dataclass, field, fields, replace
from functools import cache
from typing import Literal, Self

from frccad.calc.shafts import declare
from frccad.calc.transmission import (
    BELT_SLACK,
    BELT_TIGHT,
    Adjuster,
    LoopError,
    Pass,
    Wheel,
    fit_loop,
    take_up,
    wrap_in_order,
)
from frccad.catalog.registry import component
from frccad.core.assembly import Assembly, Contact, Node, Ref
from frccad.core.interfaces import Shaft
from frccad.core.part import Part
from frccad.generators.drives import crossing, height_above
from frccad.generators.fastening import roomy_hole
from frccad.parts.bearings import Bearing, half_hex_bearing
from frccad.parts.belts import Belt, belt_around
from frccad.parts.fasteners import Nut, Screw, Washer, thread
from frccad.parts.rollers import RollerTube
from frccad.parts.spacers import Spacer, TurnedSpacer, spacer
from frccad.parts.stock import Plate
from frccad.select.transmission import DriveOption
from frccad.team.profile import Accuracy, load_profile
from frccad.units import inch, to_inch

SCREW = "10-32"
HOLE = inch(0.5)  # for that screw, so that it can be moved
TRAVEL = (HOLE - thread(SCREW).major) / 2  # mm each way
PAD = (inch(1.25), inch(0.125))  # the square plates that clamp the screw: side and thickness
OUTSIDE, INSIDE = inch(1), inch(0.875)  # aluminium tube that a 7/8 in bearing fits
PLAY = 0.09  # mm between the tube, as it is drawn, and the flanges of its two bearings
THREAD = inch(1 / 32)  # of the screw
LEAST = 1.3  # mm: a thinner spacer cannot be printed or turned reliably
ALONG = 10.0  # mm to the idler's side from the line between the pulleys, where we begin to look
OVER = (2, 1, 0)  # the belt from the first pulley to the last and back over the idler: it is on the left
ALIKE = 0.05  # mm: two ways round the idler that differ by less could be taken for each other
FLANGE = 2.5  # mm: a pulley's flange stands 2 mm out from its pitch circle at most, and a little room
FURTHER = 4  # mm that the motor may stand further away, for the idler to have room
NEAR = 40  # mm further apart that we look for a distance that works, for somebody whose distance does not
TRIED = 6  # kinds of pulleys for which we look for a distance that works, for the text of an error
# What a printed guide needs beyond the middle of a gearbox and the middle of a bearing, together. Guides that
# the package made held both up to 190 mm apart, on a bed of 256 mm.
BESIDE = 66.0  # mm
# Nearer to a MAXPlanetary or to a motor on the same plate, a pad may hit it or its screws. We moved the idler
# as far as it goes at 12 angles: with 110 mm between the shafts something was in its way at some of them, and
# with 118 mm at none. Whoever asks for a distance may get one that is 6 mm less.
FROM_A_MOTOR = 124  # mm
FROM_A_HOLE = 0.1  # mm more error between two shafts when their guide starts from one of the holes
CLAMPED = (
    "retained: friction, when the nut of the belt's idler is tight. It slides in its wide hole until then"
)
USE = (
    "belt idlers: put each belt on, loosen the idler's nut, push the idler against the belt, and tighten the "
    "nut. Do it again when a belt has become loose. How tight a belt must be is not in the catalog. Try it: "
    "hold the last wheel and turn the first one by hand. The belt must not jump a tooth",
    "belt idlers: if a belt is too tight with its idler pushed all the way back, take the idler off",
)

type Side = Literal[-1, 0, 1]


@dataclass(frozen=True)
class Tightened(DriveOption):
    """A belt that is longer than its two pulleys need, over an idler on ``plate`` that takes up the rest.

    ``side`` is 1 for an idler on the left of the way from the first pulley to the second, seen from the
    belt's side of the plate, and -1 for one on the right. Put it on the run that nothing pulls: seen from
    there, that is 1 when the first pulley turns clockwise, and -1 when it turns the other way.
    """

    plate: Node = field(kw_only=True)
    side: Side = field(kw_only=True)

    @classmethod
    def of(cls, option: DriveOption, *, plate: Node, side: Side) -> Self:
        """What :func:`~frccad.select.transmission.select_drive` found, with an idler."""
        if option.kind != "belt" or side not in (1, -1):
            raise ValueError("an idler presses on the back of a belt, on side 1 or -1. A chain takes a cam")
        return cls(**{f.name: getattr(option, f.name) for f in fields(option)}, plate=plate, side=side)

    def connect(self, assembly: Assembly, driver: Node, driven: Node, name: str = "") -> Node:
        assert self.loop is not None
        name = name or self.kind
        belt = Belt(component_id=self.loop.component_id, teeth=self.loop_teeth)
        face = self._face(assembly, driver)
        here = (assembly.locate(self.plate) @ face.frame).inverse()
        (x0, y0, middle), (x1, y1, _) = (
            (here @ assembly.locate(n)).point(_middle_of_teeth(n)) for n in (driver, driven)
        )
        away = math.dist((x0, y0), (x1, y1))
        across = self.side * (y0 - y1) / away, self.side * (x1 - x0) / away
        first, last = _radii(self)
        fit = _fit(belt.component_id, first, last, round(away, 3))
        if fit is None or fit.least <= off_in_a_guide():
            kind = belt.component_id, first, last
            why = _with_cure(_trouble(*kind, away), idler_distance(*kind, away))
            raise ValueError(
                f"no idler can tighten {name}: {why}. Or give idler=1 or -1 to plan_link, plan_drive or "
                "plan_belt, which choose the distance"
            )
        x, y = ((p + q) / 2 + fit.depth * a for p, q, a in zip((x0, y0), (x1, y1), across, strict=True))
        idler = belt_idler(
            assembly, face.shifted(x=x, y=y), middle=middle, belt=belt.band_width, name=f"{name}_idler"
        )
        assembly.notes.append(
            f"{name}: this belt is longer than its pulleys need, and its idler takes up the rest. The belt "
            f"fits shafts that are up to {fit.closer:.1f} mm too close together or {fit.apart:.1f} mm too "
            "far apart"
        )
        return belt_around(
            assembly,
            belt.component_id,
            teeth=fit.teeth,
            on=[driver, idler, driven],
            outside=[idler],
            name=name,
        )

    def _face(self, assembly: Assembly, driver: Node) -> Ref:
        """The face of the plate that looks at the belt."""
        axis = driver["pitch"]
        middle = axis.shifted(z=_middle_of_teeth(driver)[2] - axis.frame.origin[2])
        faces = [crossing(assembly, middle, self.plate[n]) for n in ("top", "bottom")]
        near = min(faces, key=lambda f: abs(height_above(assembly, middle, f)))
        return self.plate[near.name]


def with_room(
    options: Sequence[DriveOption], driver: tuple[float, float], *, nearest: int = -6, further: int = FURTHER,
    motor: bool = False,
) -> list[DriveOption]:  # fmt: skip
    """Those whose pulleys get a belt with an idler, with the shafts moved to where the idler has room.

    ``driver`` is where the first shaft is, as it was given to ``select_drive``. The shafts come up to
    ``nearest`` mm closer together than was asked for (that is below 0), or ``further`` mm further apart than
    was asked for or than the belt alone needs. If there are any, only those are given that fit even with both
    shafts where marks made by hand put them, and otherwise those that fit when one printed guide drills both
    holes. A chain has no idler. It stays, but comes last when it is too long for one guide.

    The error for somebody whose distance does not work names one that does. ``motor`` says that a motor or
    its gearbox stands on one of the shafts: then that is not so near that the idler could hit it.
    """
    hand = off_by_hand()
    good, enough, far = [], [], []
    for o in options:
        if o.kind != "belt" or o.loop is None:
            (good if o.center_distance <= one_guide() else far).append(o)
            continue
        most, best = 0.0, o
        for more in _moves(o.shift, nearest, further):
            away = round(o.center_distance + more, 3)
            fit = _fit(o.loop.component_id, *_radii(o), away)
            if fit is not None and fit.least > max(most, needed(away)):
                most, best = fit.least, _moved(o, more, driver)
            if most > hand:
                break
        if most:
            (good if most > hand else enough).append(best)
    sound = [o for o in options if not o.problems]
    found = next((g for g in (good, enough, far) if any(not o.problems for o in g)), good or enough or far)
    refused = [o for o in sound or options if o.loop]
    if refused and (not found or (sound and all(o.problems for o in found))):
        asked = refused[0].center_distance - refused[0].shift
        kinds = list(dict.fromkeys((o.loop.component_id, *_radii(o)) for o in refused if o.loop))[:TRIED]
        # Whoever asks again there may be given other pulleys. So name a distance with room to spare.
        start = min(asked, one_guide())
        near = [
            idler_distance(*kind, start, off, motor=motor) for kind in kinds for off in (off_by_hand(), None)
        ]
        works = max((d for d in near if d and d <= one_guide()), default=None)
        also = "; ".join(refused[0].problems)
        raise LookupError(
            f"none of the {len(refused)} belts that fit here can have an idler that reaches far enough: "
            f"{_with_cure(_trouble(*kinds[0], asked), works)}"
            + ("" if sound else f". They have another problem too, which may be there as well: {also}")
        )
    return found


def _moves(shift: float, nearest: int, further: int) -> list[float]:
    """How far to move the shafts of a belt that is ``shift`` mm from what was asked for, best first."""
    first = [float(i) for i in range(further + 1) if shift + i >= nearest]
    places = range(nearest, math.floor(max(further, shift + further)) + 1)
    return first + [at - shift for at in sorted(places, key=abs) if at - shift not in first]


def _moved(option: DriveOption, further: float, driver: tuple[float, float]) -> DriveOption:
    away = option.center_distance + further
    share = away / option.center_distance
    x, y = (a + share * (b - a) for a, b in zip(driver, option.new_driven, strict=True))
    return replace(option, center_distance=away, shift=option.shift + further, new_driven=(x, y))


def _radii(option: DriveOption) -> tuple[float, float]:
    return option.driver.pitch_diameter / 2, option.driven.pitch_diameter / 2


# How far an idler reaches -----------------------------------------------------------------------------------


def off_by_hand() -> float:
    """How far the distance of two shafts may be off when both holes are marked by hand, in mm."""
    return 2 * load_profile().accuracy[Accuracy.HAND].value


def off_in_a_guide() -> float:
    """The same when one printed guide drills both holes. It may start from one of them."""
    return 2 * load_profile().accuracy[Accuracy.GUIDE].value + FROM_A_HOLE


def one_guide() -> float:
    """How far apart two shafts can be, about, for one printed guide to drill the holes of both, in mm."""
    return max(max(p.build_mm[:2]) for p in load_profile().printers) - BESIDE


def needed(away: float) -> float:
    """How far off shafts at this distance may be at best, with the holes of both in one plate."""
    return off_in_a_guide() if away <= one_guide() else off_by_hand()


@dataclass(frozen=True)
class _Fit:
    """A belt that is on sale, and the idler that makes it tight."""

    teeth: int
    depth: float  # mm to the idler from the line between the pulleys. Below 0 it is on the belt's other side
    closer: float  # mm that the shafts may be too close together
    apart: float  # mm that they may be too far apart. The idler may have to come off for that
    free: bool  # it hits no pulley and no bearing before it has gone as far as that

    @property
    def least(self) -> float:
        return min(self.closer, self.apart)


@cache
def _fit(belt_id: str, first: float, last: float, away: float) -> _Fit | None:
    """The shortest belt that fits even by hand marks, for pulleys with these pitch radii, this far apart.

    Otherwise the one whose idler reaches furthest. None when no belt has room for an idler.
    """
    best = None
    for fit in _belts(belt_id, first, last, away):
        if fit.free and (best is None or fit.least > best.least):
            best = fit
        if best and best.least > off_by_hand():
            break
    return best if best and best.least > 0 else None


def _belts(belt_id: str, first: float, last: float, away: float) -> Iterator[_Fit]:
    """Each belt that is longer than these pulleys need, until one is too long for an idler to tighten."""
    for teeth in sorted({int(row["teeth"]) for row in component(belt_id).record.options}):
        belt = Belt(component_id=belt_id, teeth=teeth)
        length = belt.nominal_length
        if length <= _around(first, last, away):
            continue
        reach = TRAVEL - load_profile().accuracy[Accuracy.HAND].value  # its own hole may be that far off

        def wheels(depth: float, belt: Belt = belt) -> list[Wheel]:
            idler = Wheel(away / 2, depth, OUTSIDE / 2 + belt.back, outside=True)
            return [Wheel(0, 0, first), idler, Wheel(away, 0, last)]

        def room(past: Pass, belt: Belt = belt) -> float:
            return 2 * (belt.tooth_tip if past.wheel == 1 else belt.back) if past.covered else belt.tooth_tip

        try:
            depth = ALONG + fit_loop(wheels(ALONG), length, 1, (0, 1), limit=away, order=OVER)
            if any(p.gap < room(p) for p in wrap_in_order(wheels(depth), OVER).passes):
                return
        except LoopError:
            return
        if _either_way(wheels(depth), length):
            continue
        x, y = away / 2, depth - reach
        tube = math.hypot(x, y) - max(first, last) > OUTSIDE / 2 + FLANGE
        # A pad may be turned any way, and it moves as far as its screw does.
        pads = math.hypot(x, max(0.0, abs(depth) - TRAVEL)) > PAD[0] / math.sqrt(2) + _bearing_flange() / 2
        if not (tube and pads):
            yield _Fit(teeth, depth, 0.0, 0.0, free=False)  # the rest is slow, and nobody needs it
            continue
        ends = (x, y), (x, depth + reach)
        closer, apart = take_up(
            wheels(depth), 1, length, *ends, room, slack=BELT_SLACK, tight=BELT_TIGHT, order=OVER
        )
        beside = math.hypot(x - max(closer, 0.0), y) - last
        yield _Fit(teeth, depth, closer, apart, beside > OUTSIDE / 2 + FLANGE)


@cache
def _bearing_flange() -> float:
    """How wide the bearing of a 1/2 in hex shaft is on the face of its plate, in mm. No pad may lie on it."""
    size = half_hex_bearing().number("flange_od").value
    assert size is not None
    return size


def _around(first: float, last: float, away: float) -> float:
    """The length of a belt that is exactly tight without an idler."""
    return wrap_in_order([Wheel(0, 0, first), Wheel(away, 0, last)], (0, 1)).length


def _either_way(wheels: Sequence[Wheel], length: float) -> bool:
    """Whether the belt is as tight on the wrong side of the idler. Nobody could then tell where it runs."""
    try:
        return abs(wrap_in_order(wheels, OVER[::-1]).length - length) < ALIKE
    except LoopError:
        return False


def idler_distance(
    belt_id: str, first: float, last: float, away: float, off: float | None = None, *, motor: bool = False
) -> float | None:
    """The distance nearest to ``away``, in whole mm, at which an idler makes a belt of this kind fit.

    ``first`` and ``last`` are the pitch radii of its pulleys. ``off`` is how far off the shafts may be there;
    without it, as much as :func:`needed` says. ``motor`` leaves out what is too near for a motor or a gearbox
    on one of the shafts. None when nothing up to 40 mm further apart works, nor anything nearer.
    """
    least = math.floor(first + last) + 1  # nearer than that the pulleys touch
    least = max(least, FROM_A_MOTOR) if motor else least
    middle = max(round(away), least)
    for there in sorted(range(least, middle + NEAR + 1), key=lambda at: (abs(at - middle), at)):
        fit = _fit(belt_id, first, last, float(there))
        if fit is not None and fit.least > (needed(there) if off is None else off):
            return float(there)
    return None


def _trouble(belt_id: str, first: float, last: float, away: float) -> str:
    """Why no idler can tighten a belt here."""
    fit = _fit(belt_id, first, last, round(away, 3))
    longest = max(int(row["teeth"]) for row in component(belt_id).record.options)
    if fit is not None:
        why = f"it could only make up for {fit.least:.1f} mm, and holes can be {needed(away):.1f} mm off"
    elif Belt(component_id=belt_id, teeth=longest).nominal_length <= _around(first, last, away):
        why = "no belt that is longer than that needs is on sale"
    elif not all(f.free for f in _belts(belt_id, first, last, away)):
        why = "the idler would hit a pulley or a bearing"
    else:
        why = "the next longer belt is so long that its two runs would touch before the idler makes it tight"
    return f"at {away:.1f} mm {why}"


def _with_cure(why: str, works: float | None) -> str:
    return f"{why}. " + (
        "Use other pulleys" if works is None else f"Put the shafts {works:.0f} mm apart: there it can"
    )


def _middle_of_teeth(pulley: Node) -> tuple[float, float, float]:
    """In the pulley's own coordinates."""
    pitch = pulley["pitch"]
    assert isinstance(pitch.interface.spec, Shaft)
    return pitch.frame.point((0, 0, pitch.interface.spec.length / 2))


def _seat(bearing: Bearing) -> float:
    """How much of a bearing is in the tube: all but its flange."""
    spec = bearing.interface("seat").spec
    assert isinstance(spec, Shaft)
    return spec.length


@dataclass(eq=False, kw_only=True)
class IdlerTube(RollerTube):
    """The tube of an idler. ``room`` is what there is between the flanges of its two bearings, in mm."""

    room: float

    def shop_notes(self) -> list[str]:
        return [
            f"It turns between the flanges of two bearings, which are {to_inch(self.room):.3f} in "
            f"({self.room:.2f} mm) apart. A longer one jams there, and a shorter one does no harm. Cut it a "
            "little shorter than drawn, or file one end until it is short enough"
        ]


def belt_idler(assembly: Assembly, spot: Ref, *, middle: float, belt: float, name: str = "idler") -> Ref:
    """A short tube on two bearings, on a screw through a plate. Returns the face that the belt runs on.

    ``spot`` is on the face of the plate that looks at the belt, ``middle`` is how far the middle of the belt
    is from there, and ``belt`` is how wide it is. The hole for the screw is much wider than the screw. The
    pads cover it, and friction between them and the plate holds the screw when its nut is tight. On the other
    face of the plate a pad and the screw's head stick out, 8 mm together.

    A small washer, or a spacer for a wide belt, keeps the bearings apart inside the tube, so the nut presses
    on their inner rings only. A wide washer under the nut would rub on the seal. Even the shortest tube that
    its card accepts is as wide as the belt.
    """
    plate, (x, y, _), (side, thick) = spot.node.item, spot.local.origin, PAD
    if not isinstance(plate, Plate):
        raise TypeError(
            f"{spot.node.name} must be a Plate, because the idler's screw moves in a wide hole in it"
        )
    plate.drill(spot.name, x, y, HOLE, reason=f"{name.replace('_', ' ')}, whose screw moves in it")

    def add(part: Part, label: str, tags: set[str] | None = None) -> Node:
        return assembly.add(part, f"{name}_{label}", tags=tags)

    def pad(label: str, tags: set[str] | None = None) -> Node:
        square = Plate(thickness=thick, size=(side, side), name="Idler pad")
        square.drill("top", 0, 0, roomy_hole(SCREW), reason="idler screw")
        return add(square, label, tags)

    def bearing() -> Bearing:
        return Bearing(component_id="rev.bearing", part_number="REV-21-3199-PK4")

    nut, wide, out = Nut(), bearing().width, plate.thickness + thick
    saw, inside = load_profile().accuracy[Accuracy.SAW].value, 2 * _seat(bearing())
    between: Washer | Spacer | TurnedSpacer = Washer(style="small")
    if (apart := belt + saw + PLAY - inside) > between.thickness:
        between = spacer(round(max(apart, LEAST), 3))
    gap = between.thickness if isinstance(between, Washer) else between.length
    # From here on, distances are from the far face of the plate, where the head of the screw is.
    middle += plate.thickness
    end = middle + gap / 2 + wide
    if (space := 2 * middle - end - out) < LEAST:
        raise ValueError(
            f"the belt of {name} runs too near to {spot.node.name} for an idler: there are {space:.1f} mm "
            f"for the spacer under its bearings, and it needs {LEAST:g} mm"
        )
    behind = {"top": "bottom", "bottom": "top"}[spot.name]
    far_face = crossing(assembly, spot, spot.node[behind])
    under, over = pad("head_pad", {CLAMPED}), pad("belt_pad")
    assembly.mount(under["bottom"], far_face)
    needs = thick + end + nut.height + 2 * THREAD
    screw = add(Screw(length=next(v for v in Screw.lengths(SCREW) if v > needs)), "screw")
    assembly.mount(screw["mount"], under["top"])
    assembly.mount(over["bottom"], spot)

    def put(part: Part, label: str, at: float, *, flip: bool = False, contact: Contact = "touch") -> Node:
        node = add(part, label)
        assembly.on_shaft(node["bore"], screw["axis"], at=thick + at, flip=flip, contact=contact)
        return node

    put(spacer(round(space, 3)), "spacer", out)
    near = put(bearing(), "near_bearing", 2 * middle - end + wide, flip=True)
    put(between, "washer" if isinstance(between, Washer) else "middle_spacer", 2 * middle - end + wide)
    far = put(bearing(), "far_bearing", end - wide)
    put(nut, "nut", end, contact="thread")
    room = inside + gap  # between the flanges
    long = room - PLAY
    tube = IdlerTube(
        stock_id="wcp.aluminium-roller-tube", outside_diameter=OUTSIDE, inside_diameter=INSIDE, length=long,
        room=room, name="Belt idler",
    )  # fmt: skip
    turning = add(tube, "tube", {"idle"})
    half = (long + gap) / 2  # from a bearing's inner end to the other end of the tube
    assembly.on_shaft(turning["bore"], far["seat"], at=-half)
    assembly.on_shaft(near["seat"], turning["bore"], at=long - half, flip=True)
    declare(assembly, Adjuster(turning["axis"], TRAVEL))
    assembly.notes += [n for n in USE if n not in assembly.notes]
    return turning["axis"]


__all__ = [
    "IdlerTube", "Side", "Tightened", "belt_idler", "idler_distance", "needed", "off_by_hand",
    "off_in_a_guide", "one_guide", "with_room",
]  # fmt: skip
