"""The answer key: small designs with one known fault each, and clean ones that must stay quiet.

Each fault says which check must find it and which parts must be named. A check that has only been seen to
pass has not been tested. The parts are defined here, so these tests do not depend on the parts library.
"""

from __future__ import annotations

import re
import time
from collections.abc import Callable, Mapping
from dataclasses import dataclass
from typing import Any

import pytest

from frccad.checks import geometry, motion, structure, whole_robot  # noqa: F401 - registers the checks
from frccad.checks.context import Context
from frccad.checks.findings import Report, Severity, run_checks
from frccad.checks.suite import ranked
from frccad.core.assembly import Assembly, Joint
from frccad.core.frames import Frame
from frccad.core.interfaces import Bore, Face, Hole, HolePattern, Interface, Profile, Shaft, Zone
from frccad.core.part import LOD, MassProperties, Mirrored, Part
from frccad.parts.stock import Plate, RectTube
from frccad.team.profile import load_profile
from frccad.units import inch
from frccad.values import MissingDataError, Sourced, Status

OURS = ("geometry", "structure", "motion", "robot")
CLEAR, QUARTER = Hole(5.0, for_fastener="10-32"), Hole(6.6, for_fastener="1/4-20")


# Parts ------------------------------------------------------------------------------------------------------


@dataclass(eq=False, kw_only=True)
class Weighed(Part):
    """A part whose mass is known, so that balance can be worked out by hand."""

    kg: float | None = 0.1

    def mass_properties(self) -> MassProperties:
        known = Sourced.unknown("never weighed") if self.kg is None else Sourced.calculated(self.kg, "test")
        return MassProperties(known, self.bounds_center(), Status.CALCULATED)


@dataclass(eq=False, kw_only=True)
class Block(Weighed):
    """A box standing on its own origin, with an optional service zone above it."""

    size: tuple[float, float, float] = (20.0, 20.0, 20.0)
    zone: float = 0.0

    def interfaces(self) -> Mapping[str, Interface]:
        x, y, z = self.size
        out = {
            "top": Interface("top", Frame.looking((0, 0, z), "+Z"), Face(x, y)),
            "bottom": Interface("bottom", Frame.looking((0, 0, 0), "-Z"), Face(x, y)),
        }
        if self.zone:
            out["removal"] = Interface("removal", Frame.at(z=z), Zone((x, y, self.zone), "battery removal"))
        return out

    def build(self, lod: LOD) -> Any:
        from build123d import Box, Pos

        return Pos(0, 0, self.size[2] / 2) * Box(*self.size)


@dataclass(eq=False, kw_only=True)
class Screw(Weighed):
    """A socket head screw. The shank runs along -Z from under the head."""

    length: float = 12.0
    sunk: float = 0.0  # a mistake in the part: how far its interface is from the real surface
    kg: float | None = 0.004

    def interfaces(self) -> Mapping[str, Interface]:
        return {"head": Interface("head", Frame.looking((0, 0, -self.sunk), "-Z"), Face(8, 8))}

    def build(self, lod: LOD) -> Any:
        from build123d import Cylinder, Pos

        shank = Pos(0, 0, -self.length / 2) * Cylinder(inch(0.19) / 2, self.length)
        return Pos(0, 0, 2.4) * Cylinder(3.9, 4.8) + shank


@dataclass(eq=False, kw_only=True)
class Bearing(Weighed):
    """A flanged bearing. The body goes down into its hole and the flange rests on the surface."""

    bore: float = 12.75
    kg: float | None = 0.03

    def interfaces(self) -> Mapping[str, Interface]:
        return {
            "seat": Interface("seat", Frame.looking((0, 0, 0), "-Z"), Shaft(Profile.ROUND, 28.5, 8)),
            "mount": Interface("mount", Frame.looking((0, 0, 0), "-Z"), Face(31, 31)),
            "bore": Interface("bore", Frame.looking((0, 0, 1.6), "-Z"), Bore(Profile.ROUND, self.bore, 9.6)),
        }

    def build(self, lod: LOD) -> Any:
        from build123d import Cylinder, Pos

        body = Pos(0, 0, -4) * Cylinder(28.5 / 2, 8) + Pos(0, 0, 0.8) * Cylinder(31 / 2, 1.6)
        return body - Pos(0, 0, -3) * Cylinder(self.bore / 2, 20)


@dataclass(eq=False, kw_only=True)
class Rod(Weighed):
    length: float = 100.0
    diameter: float = 12.7

    def interfaces(self) -> Mapping[str, Interface]:
        return {"axis": Interface("axis", Frame.identity(), Shaft(Profile.ROUND, self.diameter, self.length))}

    def build(self, lod: LOD) -> Any:
        from build123d import Cylinder, Pos

        return Pos(0, 0, self.length / 2) * Cylinder(self.diameter / 2, self.length)


@dataclass(eq=False, kw_only=True)
class Arm(Weighed):
    """A flat bar along +X, clamped to a shaft that passes through its origin along Z."""

    length: float = 200.0
    kg: float | None = 0.5

    def interfaces(self) -> Mapping[str, Interface]:
        return {
            "bore": Interface("bore", Frame.identity(), Bore(Profile.ROUND, 12.7, 10, drives=True)),
            "side": Interface("side", Frame.at(z=10), Face(self.length, 30)),
        }

    def build(self, lod: LOD) -> Any:
        from build123d import Box, Cylinder, Pos

        bar = Pos(self.length / 2 - 15, 0, 5) * Box(self.length, 30, 10)
        return bar - Pos(0, 0, 5) * Cylinder(6.35, 20)


class Mast(Block):
    """A block that a carriage slides on."""

    def interfaces(self) -> Mapping[str, Interface]:
        shaft = Shaft(Profile.ROUND, self.size[0], self.size[2])
        return {**super().interfaces(), "axis": Interface("axis", Frame.identity(), shaft)}


@dataclass(eq=False, kw_only=True)
class Carriage(Weighed):
    """A square sleeve around a 40 mm mast, sliding along Z, with a lug on its +X side for a wrist."""

    def interfaces(self) -> Mapping[str, Interface]:
        return {
            "slide": Interface("slide", Frame.looking((0, 0, 0), "-Z"), Face(20, 20)),
            "ride": Interface("ride", Frame.at(-40, 0, 0), Face(20, 20)),
            "pivot": Interface("pivot", Frame.looking((50, -10, 30), "-Y", "+X"), Face(20, 20)),
            "bore": Interface("bore", Frame.identity(), Bore(Profile.ROUND, 40, 60)),
        }

    def build(self, lod: LOD) -> Any:
        from build123d import Box, Pos

        sleeve = Pos(0, 0, 30) * (Box(60, 60, 60) - Box(40, 40, 60))
        return sleeve + Pos(45, 0, 30) * Box(30, 20, 20)


@dataclass(eq=False, kw_only=True)
class Wrist(Weighed):
    """A bar along +X that turns about its origin, flat against the lug it is mounted on."""

    def interfaces(self) -> Mapping[str, Interface]:
        return {"mount": Interface("mount", Frame.looking((0, 0, 0), "-Z"), Face(20, 20))}

    def build(self, lod: LOD) -> Any:
        from build123d import Box, Pos

        return Pos(65, 0, 5) * Box(150, 20, 10)


@dataclass(eq=False, kw_only=True)
class Wheel(Weighed):
    """A wheel with its axle along Y."""

    diameter: float = 100.0

    def interfaces(self) -> Mapping[str, Interface]:
        return {"hub": Interface("hub", Frame.looking((0, 0, 0), "+Y"), Face(20, 20))}

    def build(self, lod: LOD) -> Any:
        from build123d import Cylinder, Rotation

        return Rotation(90, 0, 0) * Cylinder(self.diameter / 2, 30)


@dataclass(eq=False, kw_only=True)
class Flange(Weighed):
    """A round flange with five holes that fit only one way round, and whose mirror image never fits."""

    points: tuple[tuple[float, float], ...] = ((20, 0), (0, 20), (-20, 0), (0, -20), (8, 15))

    def interfaces(self) -> Mapping[str, Interface]:
        spec = HolePattern(self.points, Hole(5.0, for_fastener="10-32"))
        return {
            "top": Interface("top", Frame.looking((0, 0, 8), "+Z", "+X"), spec),
            "bottom": Interface("bottom", Frame.looking((0, 0, 0), "-Z", "+X"), spec),
        }

    def build(self, lod: LOD) -> Any:
        from build123d import Cylinder, Pos

        body = Pos(0, 0, 4) * Cylinder(30, 8)
        for x, y in self.points:
            body -= Pos(x, y, 4) * Cylinder(2.5, 8)
        return body


@dataclass(eq=False, kw_only=True)
class NoDrawing(Weighed):
    """A part whose maker publishes no dimensions."""

    def interfaces(self) -> Mapping[str, Interface]:
        return {}

    def build(self, lod: LOD) -> Any:
        raise MissingDataError("vendor.mystery-part: length is not published")


# Designs ----------------------------------------------------------------------------------------------------


def bolted_plate(
    *,
    plate_holes: tuple[float, float] = (-30, 30),
    screws: tuple[float, ...] = (-30, 30),
    screw_length: float = 6.0,
    twice: bool = False,
    lift: float = 0.0,
    sunk: float = 0.0,
    reason: str = "",
    hole: Hole | None = None,
    mirrored: bool = False,
) -> Assembly:
    """A plate on a tube, held by two screws."""
    a = Assembly("bolted plate")
    tube, plate = RectTube(length=200), Plate(thickness=3.0, size=(80, 25))
    for x in (60, 120):
        tube.drill("top", x, 0, CLEAR, through="wall")
    for x in plate_holes:
        plate.drill("top", x, 0, hole or CLEAR, reason=reason)
    base = a.add(tube, "tube", at=Frame.identity())
    top = a.add(Mirrored(base=plate) if mirrored else plate, "plate")
    a.mount(top["bottom"], base["top"].shifted(x=90), gap=lift)
    for n, x in enumerate(screws):
        a.mount(a.add(Screw(length=screw_length, sunk=sunk), f"screw{n}")["head"], top["top"].shifted(x=x))
    if twice:
        a.mount(
            a.add(Screw(length=screw_length, sunk=sunk), "extra")["head"], top["top"].shifted(x=screws[0])
        )
    return a


def arm_rig(
    *,
    left_hole: float = 150.0,
    seat: float = 28.6,
    bore: float = 12.75,
    low_stop: bool = True,
    upper: float = 90.0,
    obstacle: bool = False,
    named: Mapping[str, float] | None = None,
) -> Assembly:
    """An arm on a shaft in two bearings, between two upright tubes, with a stop at each end of travel.

    The shaft runs along +Y at z = 260. The arm swings from level (0) to straight up (90).
    """
    a = Assembly("arm rig")
    a.add(Block(size=(400, 200, 10), kg=5), "base", at=Frame.at(z=100))
    left, right = RectTube(length=200), RectTube(length=200)
    left.drill("right", left_hole, 0, seat, through="wall")
    right.drill("left", 150, 0, 28.6, through="wall")
    # Each upright stands on its start end. Its 2 in wide "left" face still faces +Y.
    up_l = a.add(left, "left_upright", at=Frame.looking((-100, 50, 110), "-X", "+Z"))
    up_r = a.add(right, "right_upright", at=Frame.looking((-100, -50, 110), "-X", "+Z"))
    near, far = a.add(Bearing(bore=bore), "right_bearing"), a.add(Bearing(bore=bore), "left_bearing")
    a.mount(near["mount"], up_r["left"].shifted(x=150))
    a.mount(far["mount"], up_l["right"].shifted(x=left_hole))
    shaft = a.add(Rod(length=100), "shaft")
    a.on_shaft(shaft["axis"], near["bore"], at=14.3, flip=True, joint=Joint("pivot", "revolute", 0, upper))
    a.on_shaft(shaft["axis"], far["bore"])
    a.on_shaft(a.add(Arm(), "arm")["bore"], shaft["axis"], at=45, turn=90, contact="press")
    if low_stop:
        a.add(Block(size=(20, 30, 135)), "low_stop", at=Frame.at(60, 0, 110))
    a.add(Block(size=(20, 74.6, 20)), "high_stop", at=Frame.at(-125, 0, 290))
    if obstacle:
        a.add(Block(size=(10, 10, 10)), "obstacle", at=Frame.at(6, 0, 366))
    for name, value in (named or {}).items():
        a.configure(name, pivot=value)
    return a


def flanges(*, mirrored: bool = True, turn: float = 0.0) -> Assembly:
    """Two flanges face to face. Seen from its own side, the second pattern must be the mirror image."""
    a = Assembly("flanges")
    low = Flange()
    flipped = tuple((-x, y) for x, y in low.points)
    lower = a.add(low, "lower", at=Frame.at(z=200))
    upper = a.add(Flange(points=flipped if mirrored else low.points), "upper")
    a.mount(upper["bottom"], lower["top"], turn=turn)
    return a


def with_part(part: Part) -> Assembly:
    a = Assembly("one odd part")
    a.add(Block(size=(100, 100, 10)), "base", at=Frame.at(z=100))
    a.add(part, "odd", at=Frame.at(0, 0, 115))
    return a


def strip(hole: float) -> Plate:
    """A strip 12 mm wide with one hole in the middle."""
    plate = Plate(thickness=3.0, size=(80, 12))
    plate.drill("top", 0, 0, Hole(hole), reason="open: test")
    return plate


def lift(*, reach_ratio: float = 0.1, wrist: bool = False) -> Assembly:
    """A carriage on a square mast. A slide on its back follows at a tenth of its height.

    The base and the cap stop the carriage. The wrist turns from straight up (90) to straight down (-90).
    Its tip is 140 mm from the pivot, so it reaches the base only when the carriage is below 110 mm.
    """
    a = Assembly("lift")
    base = a.add(Block(size=(400, 200, 10), kg=5), "base", at=Frame.at(z=100))
    mast = a.add(Mast(size=(40, 40, 600), kg=2), "mast", at=Frame.at(z=110))
    a.add(Block(size=(50, 50, 10)), "cap", at=Frame.at(z=710))
    carriage = a.add(Carriage(), "carriage")
    a.mount(carriage["slide"], base["top"], joint=Joint("height", "prismatic", 0, 540, home=300))
    a.on_shaft(carriage["bore"], mast["axis"], note="it slides on the mast")
    slide = a.add(Block(size=(20, 20, 200)), "slide")
    follow = Joint("reach", "prismatic", 0, 54, follows="height", ratio=reach_ratio)
    a.mount(slide["bottom"], carriage["ride"], joint=follow)
    if wrist:
        turn = Joint("wrist", "revolute", -90, 90, home=90)
        a.mount(a.add(Wrist(), "wrist")["mount"], carriage["pivot"], joint=turn)
    return a


def robot(
    *,
    height: float = 80.0,
    ballast_x: float = 0.0,
    lid: bool = False,
    skid: float | None = None,
    lifted: float = 0.0,
    ballast_kg: float | None = 50.0,
) -> Assembly:
    """A frame on four wheels, with a battery and one heavy block on it.

    The wheels touch the floor along x = +-300, and much further apart in Y. Only the block has mass, so the
    centre of gravity is its middle: (ballast_x, 0, height).
    """
    a = Assembly("robot")
    a.add(Block(size=(600, 800, 20), kg=0), "frame", at=Frame.at(z=40 + lifted))
    for n, (x, y) in enumerate([(300, 415), (-300, 415), (-300, -415), (300, -415)]):
        a.add(Wheel(kg=0), f"wheel{n}", at=Frame.at(x, y, 50 + lifted))
    ballast = Block(size=(100, 100, 2 * (height - 60)), kg=ballast_kg)
    a.add(ballast, "ballast", at=Frame.at(ballast_x, 0, 60 + lifted))
    battery = Block(size=(80, 180, 170), kg=0, zone=200)
    a.add(battery, "battery", at=Frame.at(-150, 200, 60 + lifted))
    if lid:
        a.add(Block(size=(20, 20, 240), kg=0), "post", at=Frame.at(-250, 200, 60))
        a.add(Block(size=(160, 200, 10), kg=0), "lid", at=Frame.at(-180, 200, 300))
    if skid is not None:
        a.add(Block(size=(40, 40, 40 - skid), kg=0), "skid", at=Frame.at(100, 100, skid))
    return a


def check(assembly: Assembly, *only: str) -> Report:
    return run_checks(Context(assembly, team=load_profile()), only or OURS)


# The answer key ---------------------------------------------------------------------------------------------


@dataclass(frozen=True)
class Fault:
    name: str
    build: Callable[[], Assembly]
    check: str
    severity: Severity
    parts: tuple[str, ...]  # all of these must be named by the finding
    says: str = ""  # and its message must contain this
    alone: bool = True  # no other error or warning may appear


ERROR, WARNING, UNRESOLVED = Severity.ERROR, Severity.WARNING, Severity.UNRESOLVED

FAULTS = [
    Fault("plate hole 4 mm off its tube hole", lambda: bolted_plate(plate_holes=(-30, 34), screws=(-30, 34)),
          "structure.hole-alignment", ERROR, ("tube", "plate"), "4.00 mm out of line", alone=False),
    Fault("plate hole 1 mm off", lambda: bolted_plate(plate_holes=(-30, 31), screws=(-30,)),
          "structure.hole-alignment", ERROR, ("tube", "plate"), "1.00 mm out of line", alone=False),
    Fault("screw left out", lambda: bolted_plate(screws=(-30,)),
          "structure.empty-holes", WARNING, ("plate", "tube"), "1 hole through plate and tube has"),
    Fault("the same screw added twice", lambda: bolted_plate(twice=True),
          "geometry.duplicates", ERROR, ("screw0", "extra"), "same place"),
    Fault("plate hovering 0.4 mm above its tube", lambda: bolted_plate(lift=0.4, screws=()),
          "structure.connected", ERROR, ("plate",), "0.40 mm", alone=False),
    Fault("interface that is not on the surface", lambda: bolted_plate(sunk=0.6),
          "structure.contact", WARNING, ("screw0",), "0.60 mm above it"),
    Fault("bearing hole 0.5 mm too high", lambda: arm_rig(left_hole=150.5),
          "structure.claims", ERROR, ("shaft", "left_bearing"), "0.50 mm apart", alone=False),
    Fault("bearing bore too small for the shaft", lambda: arm_rig(bore=12.0),
          "structure.fits", ERROR, ("shaft", "left_bearing"), "too big", alone=False),
    Fault("bearing bore far too large", lambda: arm_rig(bore=14.0),
          "structure.fits", WARNING, ("shaft", "right_bearing"), "1.30 mm of play", alone=False),
    Fault("motor bolted on a quarter turn out", lambda: flanges(turn=90),
          "structure.hole-alignment", ERROR, ("lower", "upper"), "patterns miss each other", alone=False),
    Fault("hole pattern drawn from the wrong side", lambda: flanges(mirrored=False),
          "structure.hole-alignment", ERROR, ("lower", "upper"), "patterns miss each other", alone=False),
    Fault("part cut in two", lambda: with_part(strip(13)),
          "geometry.solids", ERROR, ("odd",), "2 separate pieces", alone=False),
    Fault("part with unknown dimensions", lambda: with_part(NoDrawing()),
          "geometry.solids", UNRESOLVED, ("odd",), "length is not published", alone=False),
    Fault("other hand of a plate, drilled 1 mm off",
          lambda: bolted_plate(plate_holes=(-30, 31), screws=(-30,), mirrored=True),
          "structure.hole-alignment", ERROR, ("tube", "plate"), "1.00 mm out of line", alone=False),
    Fault("screw left out of the other hand of a plate", lambda: bolted_plate(screws=(-30,), mirrored=True),
          "structure.empty-holes", WARNING, ("plate", "tube"), "1 hole through plate and tube has"),
    Fault("plate drilled for a larger screw than its tube", lambda: bolted_plate(hole=QUARTER),
          "structure.hole-alignment", ERROR, ("tube", "plate"), "different fasteners, 1/4-20 and 10-32"),
    Fault("bearing in the hole of a larger one", lambda: arm_rig(seat=30.0),
          "structure.bearing-holes", ERROR, ("left_bearing", "left_upright"), "1.50 mm of play"),
    Fault("no stop at the bottom of travel", lambda: arm_rig(low_stop=False),
          "motion.hard-stops", ERROR, (), "nothing stops pivot at its lower limit"),
    Fault("obstacle halfway through travel", lambda: arm_rig(obstacle=True),
          "motion.travel", ERROR, ("arm", "obstacle"), "hits", alone=False),
    Fault("travel runs into the stop", lambda: arm_rig(upper=95),
          "motion.travel", ERROR, ("arm", "high_stop"), "hits", alone=False),
    Fault("named pose outside the joint limits", lambda: arm_rig(named={"stowed": 97}),
          "motion.limits", ERROR, (), "pose stowed puts joint pivot at 97 deg", alone=False),
    Fault("clash in a named pose only", lambda: arm_rig(obstacle=True, named={"half": 45}),
          "geometry.interference", ERROR, ("arm", "obstacle"), "at pose half", alone=False),
    Fault("following joint goes past its own limit", lambda: lift(reach_ratio=0.12),
          "motion.limits", ERROR, (), "reaches 64.8 mm when height is at 540", alone=False),
    Fault("two joints that clash only together", lambda: lift(wrist=True),
          "motion.two-joints", WARNING, ("wrist", "base"), "height", alone=False),
    Fault("robot that is too tall for its wheelbase", lambda: robot(height=350),
          "robot.tipping", WARNING, (), "0.8"),
    Fault("robot that falls over standing still", lambda: robot(ballast_x=320),
          "robot.tipping", ERROR, (), "20 mm outside its wheels, towards the front"),
    Fault("battery with a lid over it", lambda: robot(lid=True),
          "robot.access", ERROR, ("battery", "lid"), "battery removal"),
    Fault("part almost on the floor", lambda: robot(skid=5),
          "robot.ground-clearance", WARNING, ("skid",), "5.0 mm above the floor"),
    Fault("part through the floor", lambda: robot(skid=-12),
          "robot.ground-clearance", ERROR, ("skid",), "12.0 mm through the floor"),
    Fault("part nobody has weighed", lambda: robot(ballast_kg=None),
          "robot.mass", UNRESOLVED, ("ballast",), "the mass of 1 part is not known"),
]  # fmt: skip


@pytest.mark.parametrize("fault", FAULTS, ids=lambda f: f.name)
def test_fault_is_found(fault: Fault) -> None:
    report = check(fault.build())
    found = [f for f in report.findings() if f.check == fault.check and f.severity is fault.severity]
    hits = [f for f in found if set(fault.parts) <= set(f.parts) and fault.says in f.message]
    everything = "\n".join(f"{f.severity} {f.check}: {f.message}" for f in ranked(report))
    assert hits, f"{fault.check} did not report it. The report was:\n{everything}"
    assert all(h.fix for h in hits), "a finding must say what to change"
    if fault.alone:
        others = [f for f in report.findings(ERROR, WARNING) if f not in hits]
        assert not others, "unexpected: " + "; ".join(f"{f.check}: {f.message}" for f in others)


def test_hole_pattern_advice_is_right() -> None:
    """Following the advice must cure the fault: the suggested turn is applied and the parts then line up."""
    advice = [f.fix for f in check(flanges(turn=90), "structure.hole-alignment").findings(ERROR)]
    assert len(advice) == 1
    turn = re.search(r"turn=(-?\d+)", advice[0])
    assert turn is not None
    assert not check(flanges(turn=90 + int(turn[1])), "structure.hole-alignment").findings(ERROR)
    wrong_side = check(flanges(mirrored=False), "structure.hole-alignment").findings(ERROR)
    assert "mirror image" in wrong_side[0].fix


@pytest.mark.parametrize("build", [bolted_plate, arm_rig, lift, robot], ids=lambda b: b.__name__)
def test_sound_design_is_quiet(build: Callable[[], Assembly]) -> None:
    found = [
        f
        for f in check(build()).findings(ERROR, WARNING, UNRESOLVED)
        if not (f.severity is UNRESOLVED and f.check in {"robot.mass", "robot.centre-of-gravity"})
    ]
    assert not found, "\n".join(f"{f.severity} {f.check}: {f.message}" for f in found)


def test_a_thousand_parts_take_seconds() -> None:
    """200 bolted plates, 200 blocks and an arm. The limit leaves room for a slow, busy machine."""
    big = Assembly("big")
    for i in range(200):
        x, y, z = 260 * (i % 10), 80 * (i // 10 % 10), 100 * (i // 100)
        big.add(bolted_plate(), f"unit{i}", at=Frame.at(x, y, 200 + z))
    for i in range(60):
        big.add(Block(size=(20, 20, 20)), f"filler{i}", at=Frame.at(40 * i, -200, 200))
    for i in range(140):
        big.add(
            Block(size=(21, 21, 10 + i)), f"other{i}", at=Frame.at(40 * (i % 60), -260 - 40 * (i // 60), 200)
        )
    big.add(arm_rig(), "arm", at=Frame.at(0, 1200, 0))
    assert len(big.parts()) >= 1000
    started = time.perf_counter()
    report = check(big)
    seconds = time.perf_counter() - started
    assert {f.check for f in report.findings(ERROR)} == {"structure.connected"}  # nothing joins the units
    assert seconds < 30, f"took {seconds:.1f} s"
