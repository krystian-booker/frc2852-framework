"""An idler that makes a belt between two fixed shafts as tight as it has to be.

A belt fits only when its shafts are at most 0.08 mm further apart, or 0.5 mm closer, than it needs. Holes that
are drilled by hand are never that good, not even in a printed guide. So take the next longer belt, and let an
idler press on its back. The idler's screw goes through a hole much wider than itself: push the idler against
the belt, and tighten the nut::

    drive = plan_drive(..., kinds=["belt"], idler=1)               # for a motor's own belt
    option = Tightened.of(link.option, plate=left, side=-1)        # for a belt between two rollers
    link_rollers(arm, first, second, Link(option), lane=1)

It is a short tube on two bearings, and everything in it is in the catalog. For a chain, use a printed cam:
:mod:`frccad.generators.cams`.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field, fields
from typing import Literal, Self

from frccad.calc.shafts import declare
from frccad.calc.transmission import Adjuster, LoopError, Wheel, fit_loop, take_up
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
CLAMPED = (
    "retained: friction, when the nut of the belt's idler is tight. It slides in its wide hole until then"
)
USE = (
    "belt idlers: put each belt on, loosen the idler's nut, push the idler against the belt, and tighten the "
    "nut. Do it again when a belt has become loose. How tight a belt must be is not in the catalog. Try it: "
    "hold the last wheel and turn the first one by hand. The belt must not jump a tooth",
    "belt idlers: file an end of the short tube until it turns freely with the nut tight. Too long, it pushes "
    "the flanges of its bearings apart",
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

        def at(depth: float) -> Wheel:
            x, y = ((p + q) / 2 + depth * a for p, q, a in zip((x0, y0), (x1, y1), across, strict=True))
            return Wheel(x, y, OUTSIDE / 2 + belt.back, outside=True)

        first = Wheel(x0, y0, self.driver.pitch_diameter / 2)
        last = Wheel(x1, y1, self.driven.pitch_diameter / 2)
        teeth, length = _longer(belt)
        try:
            off = ALONG + fit_loop([first, at(ALONG), last], length, 1, across)
        except LoopError as problem:
            raise ValueError(
                f"there is no room for an idler between the pulleys of {name}: they are {away:.0f} mm apart, and "
                f"the next longer belt has {teeth} teeth. Move the motor further away"
            ) from problem
        spot = face.shifted(x=at(off).x, y=at(off).y)
        idler = belt_idler(assembly, spot, middle=middle, name=f"{name}_idler")
        reach = TRAVEL - load_profile().accuracy[Accuracy.HAND].value  # its own hole may be that far off
        pressed, freed = ((w.x, w.y) for w in (at(off - reach), at(off + reach)))
        near, far = take_up([first, at(off), last], 1, length, pressed, freed)
        assembly.notes.append(
            f"{name}: this belt is longer than its pulleys need, and its idler takes up the rest. It makes up for "
            f"shafts that are up to {near:.1f} mm too close together or {far:.1f} mm too far apart"
        )
        return belt_around(
            assembly, belt.component_id, teeth=teeth, on=[driver, idler, driven], outside=[idler], name=name
        )

    def _face(self, assembly: Assembly, driver: Node) -> Ref:
        """The face of the plate that looks at the belt."""
        axis = driver["pitch"]
        middle = axis.shifted(z=_middle_of_teeth(driver)[2] - axis.frame.origin[2])
        faces = [crossing(assembly, middle, self.plate[n]) for n in ("top", "bottom")]
        near = min(faces, key=lambda f: abs(height_above(assembly, middle, f)))
        return self.plate[near.name]


def _longer(belt: Belt) -> tuple[int, float]:
    """Teeth and length of the next longer belt that is on sale."""
    more = [int(row["teeth"]) for row in belt.component.record.options if row["teeth"] > belt.count]
    if not more:
        raise ValueError(
            f"{belt.component_id} has no belt with more than {belt.count} teeth for an idler to press"
        )
    return min(more), min(more) * belt.pitch


def _middle_of_teeth(pulley: Node) -> tuple[float, float, float]:
    """In the pulley's own coordinates."""
    pitch = pulley["pitch"]
    assert isinstance(pitch.interface.spec, Shaft)
    return pitch.frame.point((0, 0, pitch.interface.spec.length / 2))


def belt_idler(assembly: Assembly, spot: Ref, *, middle: float, name: str = "idler") -> Ref:
    """A short tube on two bearings, on a screw through a plate. Returns the face that the belt runs on.

    ``spot`` is on the face of the plate that looks at the belt, and ``middle`` is how far the middle of the
    belt is from there. The hole for the screw is much wider than the screw. The pads cover it, and friction
    between them and the plate holds the screw when its nut is tight. On the other face of the plate a pad and the
    screw's head stick out, 8 mm together.

    A small washer keeps the bearings apart inside the tube, so the nut presses on their inner rings only. A wide
    washer under the nut would rub on the seal.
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
            f"the belt of {name} runs too near to {spot.node.name} for an idler: there are {space:.1f} mm for the "
            f"spacer under its bearings, and it needs {LEAST:g} mm"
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


__all__ = ["Side", "Tightened", "belt_idler"]
