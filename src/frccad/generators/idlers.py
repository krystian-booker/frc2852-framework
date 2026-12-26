"""An idler that makes a belt between two fixed shafts as tight as it has to be.

A belt fits only when its shafts are at most 0.08 mm further apart, or 0.5 mm closer, than it needs. Holes
that are drilled by hand are never that good, not even in a printed guide. So take the next longer belt, and
let an idler press on its back. The idler's screw goes through a hole much wider than itself: push the idler
against the belt, and tighten the nut::

    drive = plan_drive(..., kinds=["belt"], idler=1)               # for a motor's own belt
    option = Tightened.of(link.option, plate=left, side=-1)        # for a belt between two rollers
    link_rollers(arm, first, second, Link(option), lane=1)

It is a short tube on two bearings, and everything in it is in the catalog. For a chain, use a printed cam:
:mod:`frccad.generators.cams`.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass, field, fields, replace
from functools import cache
from typing import Literal, Self

from frccad.calc.shafts import declare
from frccad.calc.transmission import Adjuster, LoopError, Pass, Wheel, fit_loop, take_up
from frccad.core.assembly import Assembly, Contact, Node, Ref
from frccad.core.interfaces import Shaft
from frccad.core.part import Part
from frccad.generators.drives import crossing, height_above
from frccad.generators.fastening import roomy_hole
from frccad.parts.bearings import Bearing
from frccad.parts.belts import Belt, belt_around
from frccad.parts.fasteners import Nut, Screw, Washer, thread
from frccad.parts.rollers import RollerTube
from frccad.parts.spacers import spacer
from frccad.parts.stock import Plate
from frccad.select.transmission import DriveOption
from frccad.team.profile import Accuracy, load_profile
from frccad.units import inch

SCREW = "10-32"
HOLE = inch(0.5)  # for that screw, so that it can be moved
TRAVEL = (HOLE - thread(SCREW).major) / 2  # mm each way
PAD = (inch(1.25), inch(0.125))  # the square plates that clamp the screw: side and thickness
OUTSIDE, INSIDE = inch(1), inch(0.875)  # aluminium tube that a 7/8 in bearing fits
LENGTH = 11.8  # mm: 0.1 less than there is between the flanges of its two bearings
THREAD = inch(1 / 32)  # of the screw
LEAST = 1.3  # mm: a thinner spacer cannot be printed or turned reliably
ALONG = 10.0  # mm that the idler presses in when we begin to look: the belt then lies on its right side
FURTHER = (0.0, 1.0, 2.0, 3.0, 4.0)  # mm that the motor may stand further away, for the idler to have room
CLAMPED = (
    "retained: friction, when the nut of the belt's idler is tight. It slides in its wide hole until then"
)
USE = (
    "belt idlers: put each belt on, loosen the idler's nut, push the idler against the belt, and tighten the "
    "nut. Do it again when a belt has become loose. How tight a belt must be is not in the catalog. Try it: "
    "hold the last wheel and turn the first one by hand. The belt must not jump a tooth",
    "belt idlers: file an end of the short tube until it turns freely with the nut tight. Too long, it "
    "pushes the flanges of its bearings apart",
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
        fit = _fit(belt.component_id, belt.count, *_radii(self), round(away, 3))
        if fit is None:
            raise ValueError(
                f"there is no room for an idler between the pulleys of {name}: they are {away:.0f} mm apart, "
                f"and their belt has {belt.count} teeth. Put them further apart"
            )
        x, y = ((p + q) / 2 + fit.depth * a for p, q, a in zip((x0, y0), (x1, y1), across, strict=True))
        idler = belt_idler(assembly, face.shifted(x=x, y=y), middle=middle, name=f"{name}_idler")
        assembly.notes.append(
            f"{name}: this belt is longer than its pulleys need, and its idler takes up the rest. It makes "
            f"up for shafts that are up to {fit.closer:.1f} mm too close together or {fit.apart:.1f} mm too "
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


def with_room(options: Sequence[DriveOption], driver: tuple[float, float]) -> list[DriveOption]:
    """Those whose belt fits with an idler, with the shafts up to 4 mm further apart if it needs that room.

    ``driver`` is where the first shaft is, as it was given to ``select_drive``. If there are any, only those
    that fit even with both shafts where marks made by hand put them. A chain has no idler, so it stays.
    """
    accuracy = load_profile().accuracy
    hand, guide = (2 * accuracy[how].value for how in (Accuracy.HAND, Accuracy.GUIDE))
    good, enough = [], []
    for o in options:
        if o.kind != "belt" or o.loop is None or o.loop_teeth is None:
            good.append(o)
            continue
        best, most = 0.0, 0.0
        for further in FURTHER:
            fit = _fit(o.loop.component_id, o.loop_teeth, *_radii(o), round(o.center_distance + further, 3))
            if fit is not None and (least := min(fit.closer, fit.apart)) > most:
                best, most = further, least
            if most > hand:
                break
        if most > guide:
            (good if most > hand else enough).append(_moved(o, best, driver))
    if options and not good and not enough:
        raise LookupError(
            f"none of the {len(options)} belts that fit here has a longer one that an idler can tighten. "
            "Move the motor nearer or further away"
        )
    return good or enough


def _moved(option: DriveOption, further: float, driver: tuple[float, float]) -> DriveOption:
    away = option.center_distance + further
    share = away / option.center_distance
    x, y = (a + share * (b - a) for a, b in zip(driver, option.new_driven, strict=True))
    return replace(option, center_distance=away, shift=option.shift + further, new_driven=(x, y))


def _radii(option: DriveOption) -> tuple[float, float]:
    return option.driver.pitch_diameter / 2, option.driven.pitch_diameter / 2


@dataclass(frozen=True)
class _Fit:
    """The next longer belt that is on sale, and the idler that makes it tight."""

    teeth: int
    depth: float  # mm to the idler from the line between the pulleys. Below 0 it is on the belt's other side
    closer: float  # mm that the shafts may be too close together, with the idler as far in as it goes
    apart: float  # mm that they may be too far apart, with the idler all the way back


@cache
def _fit(belt_id: str, teeth: int, first: float, last: float, away: float) -> _Fit | None:
    """For pulleys with these pitch radii, this far apart. None when there is no such belt, or no room."""
    belt = Belt(component_id=belt_id, teeth=teeth)
    more = [int(row["teeth"]) for row in belt.component.record.options if row["teeth"] > teeth]
    if not more:
        return None
    length = min(more) * belt.pitch
    reach = TRAVEL - load_profile().accuracy[Accuracy.HAND].value  # its own hole may be that far off

    def wheels(depth: float) -> list[Wheel]:
        idler = Wheel(away / 2, depth, OUTSIDE / 2 + belt.back, outside=True)
        return [Wheel(0, 0, first), idler, Wheel(away, 0, last)]

    def room(past: Pass) -> float:
        return 2 * (belt.tooth_tip if past.wheel == 1 else belt.back) if past.covered else belt.tooth_tip

    try:
        depth = ALONG + fit_loop(wheels(ALONG), length, 1, (0, 1), limit=away)
        ends = (away / 2, depth - reach), (away / 2, depth + reach)
        return _Fit(min(more), depth, *take_up(wheels(depth), 1, length, *ends, room))
    except LoopError:
        return None


def _middle_of_teeth(pulley: Node) -> tuple[float, float, float]:
    """In the pulley's own coordinates."""
    pitch = pulley["pitch"]
    assert isinstance(pitch.interface.spec, Shaft)
    return pitch.frame.point((0, 0, pitch.interface.spec.length / 2))


def belt_idler(assembly: Assembly, spot: Ref, *, middle: float, name: str = "idler") -> Ref:
    """A short tube on two bearings, on a screw through a plate. Returns the face that the belt runs on.

    ``spot`` is on the face of the plate that looks at the belt, and ``middle`` is how far the middle of the
    belt is from there. The hole for the screw is much wider than the screw. The pads cover it, and friction
    between them and the plate holds the screw when its nut is tight. On the other face of the plate a pad and
    the screw's head stick out, 8 mm together.

    A small washer keeps the bearings apart inside the tube, so the nut presses on their inner rings only. A
    wide washer under the nut would rub on the seal.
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

    between, nut, wide, out = Washer(style="small"), Nut(), bearing().width, plate.thickness + thick
    # From here on, distances are from the far face of the plate, where the head of the screw is.
    middle += plate.thickness
    end = middle + between.thickness / 2 + wide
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
    put(between, "washer", 2 * middle - end + wide)
    far = put(bearing(), "far_bearing", end - wide)
    put(nut, "nut", end, contact="thread")
    tube = RollerTube(
        stock_id="wcp.aluminium-roller-tube", outside_diameter=OUTSIDE, inside_diameter=INSIDE, length=LENGTH,
        name="Belt idler",
    )  # fmt: skip
    turning = add(tube, "tube", {"idle"})
    half = (LENGTH + between.thickness) / 2  # from a bearing's inner end to the other end of the tube
    assembly.on_shaft(turning["bore"], far["seat"], at=-half)
    assembly.on_shaft(near["seat"], turning["bore"], at=LENGTH - half, flip=True)
    declare(assembly, Adjuster(turning["axis"], TRAVEL))
    assembly.notes += [n for n in USE if n not in assembly.notes]
    return turning["axis"]


__all__ = ["Side", "Tightened", "belt_idler", "with_room"]
