"""Flywheel shooters: a hood that a ball rolls along, a drive for the wheels, and the best shot to hope for.

    from frccad.generators.shooter import HoodPath, fit_hood, forecast, plan_belt

    path = HoodPath(wheel_diameter=wheel.diameter, piece_diameter=ball, squeeze=inch(0.5), launch_deg=60)
    drive = plan_belt(speed_rpm=4000, motor_at=(115, 8))                  # Vortex or NEO, straight to a belt
    wheels = a.add(roller(gap=lane, carries=[brass, wheel, brass], outboard=drive.width), "wheels")
    hang(a, wheels, right["top"], left["bottom"])                          # from frccad.generators.rollers
    drive.install(a, wheels, left["bottom"])
    fit_hood(a, path, right["top"], left["bottom"])                        # a hood that stays where it is
    print(forecast(wheels.item, drive.power, exit_speed_m_s=10, piece_mass_kg=0.216, path=path).text())

For a hood that turns, use :func:`swinging_hood` in place of ``fit_hood``, and turn it with
:func:`frccad.generators.pivots.plan_pivot_drive`. For two shafts and no hood, hang two rollers and drive them
in opposite directions. For a MAXPlanetary use :func:`frccad.generators.rollers.plan_drive` with
``use="flywheel"``, then :func:`declare_speed`.

**Axes.** Everything is measured from the wheels' axis in the shaft's own x and y, with x forward and y
**down**. A plate placed with ``Frame.looking(point, "+Y", "+X")`` has the same axes. A positive speed carries
the ball in under the wheels, up behind them and out over the top.

**The hood** is thin polycarbonate that the screws hold in a curve, so nobody bends it hot. Square tubes
behind it carry it across its whole width.

**What nobody publishes**, and only a test can show: how hard a squeezed ball pushes back, and so whether it
grips; how far the hood gives; the drag of belt, bearings and air. Every speed here is for perfect grip.
"""

from __future__ import annotations

import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass, replace
from itertools import pairwise
from typing import TYPE_CHECKING

import numpy as np

from frccad.calc.beams import PointLoad, SpreadLoad, Strength, derived, hex_bar, missing, solve_line
from frccad.calc.flywheel import Drive, SpinDuty, energy_j
from frccad.calc.motors import MotorCurve, suggested_current_limit
from frccad.calc.rollers import TheoreticalShot, axis_height, bite_angle_deg, theoretical_shot
from frccad.calc.shafts import declare
from frccad.catalog.registry import component
from frccad.core.assembly import Assembly, Joint, Node, Ref
from frccad.core.features import MadePart, Process
from frccad.core.frames import Frame
from frccad.core.interfaces import Face, HolePattern, Interface
from frccad.core.part import LOD, Origin, Part
from frccad.generators.drives import (
    HEAD_ROOM,
    SHAFT_HOLE,
    THIN,
    GearedDrive,
    along_shaft,
    crossing,
    drillable,
    efficiency,
    height_above,
    hex_spacer,
    pick_link,
)
from frccad.generators.fastening import fasten
from frccad.generators.pivots import CHAIN_ROOM, PLAY, SPROCKET_GAP, Pivot, stop_block
from frccad.generators.rollers import Roller
from frccad.generators.structure import brace
from frccad.parts.bearings import half_hex_bearing
from frccad.parts.collars import HALF_HEX
from frccad.parts.fasteners import Washer
from frccad.parts.motors import motor
from frccad.parts.spacers import TurnedSpacer
from frccad.parts.stock import HexShaft, Plate, drill_all
from frccad.select.fasteners import NoFastenerError
from frccad.select.transmission import Availability, DriveOption, select_drive
from frccad.units import inch, rad_s_to_rpm
from frccad.values import Sourced

if TYPE_CHECKING:
    from build123d.topology import Compound, Solid

    Body = Solid | Compound

G = 9.80665
POLYCARBONATE = "plaskolite.tuffak-gp-polycarbonate"
THIN_SHEET = inch(1 / 16)
CHEEK = inch(0.25)  # thickness of the plates at the sides of a hood that turns
ROW_EDGE = 14.0  # mm from the end of the sheet to its first screws: 2.5 hole diameters, and a little more
ROW_SPACING = (150.0, 200.0)  # mm along the sheet between the tubes behind it: wanted, and at most. Estimated
FLAT = 10.0  # mm each side of a screw where the sheet is clamped flat: a wide #10 washer and a little more
TUBE = inch(1)  # the square tubes behind the sheet
STOP_PAST = 1.5  # degrees past the hood's travel where the hard stops are
SCREW_IN = 37.0  # mm from a plate to the sheet's screws: past the plug in the end of the tube
SIDE_AIR = 0.5  # mm between the sheet and each plate
WHIRL_MARGIN = 0.7  # of the speed at which the shaft whirls. A usual rule for shafts, not a supplier's limit


# The ball's way through -----------------------------------------------------------------------------------


@dataclass(frozen=True, kw_only=True)
class HoodPath:
    """How a ball rolls round the wheels against a hood behind them.

    ``squeeze`` is how much narrower the gap between wheel and hood is than the ball. The ball comes in under
    the wheels, moving backwards and ``feed_deg`` above level, and leaves over them, moving forwards and
    ``launch_deg`` above level. Angles are those of a hood at zero; one that has swung ``a`` degrees launches
    ``a`` degrees lower.
    """

    wheel_diameter: float
    piece_diameter: float
    squeeze: float
    launch_deg: float
    feed_deg: float = 0.0

    def __post_init__(self) -> None:
        if not 0 < self.squeeze < self.piece_diameter / 2:
            raise ValueError(
                f"squeeze={self.squeeze:.1f} mm must be more than 0, or the wheels do not touch the ball, "
                f"and less than half of its {self.piece_diameter:.1f} mm"
            )
        if not 30 <= self.sweep < 270:
            raise ValueError(
                f"launching at {self.launch_deg:g} and feeding at {self.feed_deg:g} degrees leaves the ball "
                f"{self.sweep:g} degrees of hood; choose angles that leave 30 to 270"
            )

    @property
    def radius(self) -> float:
        """From the wheels' axis to the side of the hood that the ball rolls on."""
        return axis_height(piece=self.piece_diameter, squeeze=self.squeeze, diameter=self.wheel_diameter)

    @property
    def piece_radius(self) -> float:
        """From the axis to the middle of the squeezed ball, when wheel and hood dent it equally."""
        return (self.wheel_diameter / 2 + self.radius) / 2

    @property
    def start_deg(self) -> float:
        """Where the hood's curve starts, from x towards y. 90 is straight below the axis."""
        return 90.0 + self.feed_deg

    @property
    def end_deg(self) -> float:
        return 270.0 - self.launch_deg

    @property
    def sweep(self) -> float:
        """Degrees of hood that the ball rolls along."""
        return self.end_deg - self.start_deg

    @property
    def friction_to_draw_in(self) -> float:
        """Friction with which the wheels draw a resting ball in, even if the hood is slippery.

        A hood that grips as well as the wheels needs less: the tangent of half the angle. With too little,
        something must push the ball in.
        """
        return math.tan(
            math.radians(
                bite_angle_deg(
                    piece=self.piece_diameter,
                    squeeze=self.squeeze,
                    diameter=self.wheel_diameter,
                    opposed=False,
                )
            )
        )

    def piece_at(self, angle: float) -> tuple[float, float]:
        """The middle of the ball when it is ``angle`` degrees round from x towards y."""
        a = math.radians(angle)
        return self.piece_radius * math.cos(a), self.piece_radius * math.sin(a)

    def pull_needed_n(
        self, *, piece_mass_kg: float, exit_speed_m_s: float, piece_inertia_factor: float = 0.4
    ) -> float:
        """Average pull of the wheels on the ball for it to stop slipping just as it leaves.

        Newton's law for a ball that rolls on the hood: a = 2 F / (m (1 + k)), and v^2 = 2 a s along the hood.
        Divide by the friction coefficient to get how hard the squeezed ball must press on the wheels.
        """
        way = self.piece_radius / 1000 * math.radians(self.sweep)
        return piece_mass_kg * (1 + piece_inertia_factor) * exit_speed_m_s**2 / (4 * way)

    def clear_beyond(self, diameter: float) -> float:
        """How far from the ball's middle, along the shaft, a disc this big is out of its reach.

        A flywheel nearly as big as the wheels must sit beside the ball and not under it. This takes the
        worst case, a hood so stiff that only the wheels dent the ball. The ball also bulges beside them by an
        amount that nobody publishes, so leave some room.
        """
        room = self.radius - self.piece_diameter / 2 - diameter / 2
        return math.sqrt(max((self.piece_diameter / 2) ** 2 - room**2, 0.0))


# The hood's parts -----------------------------------------------------------------------------------------


@dataclass(eq=False, kw_only=True)
class CurvedSheet(MadePart):
    """Thin polycarbonate, cut and drilled flat, that its screws then hold in a curve.

    The curve's axis is Z. It starts on the X axis and turns towards Y. A flat ``lead_in`` runs up to it, with
    the first row of screws near its end. The other rows divide the curve into ``bays``, and the last one is
    where it ends. The sheet lies flat under each row, between the washers and the tube behind, so it is
    curved a little tighter in between, and stands a millimetre or two further out there.

    Each row has two faces, ``inside1`` and ``outside1`` for the first. On them X is the distance along the
    flat sheet and Y the distance from its middle, as measured before it is curved: see :meth:`flat`.
    """

    radius: float  # of the inside, at the rows
    sweep: float  # degrees
    bays: int
    width: float
    lead_in: float = 60.0
    thickness: float = THIN_SHEET
    material: str = "polycarbonate"

    def __post_init__(self) -> None:
        if self.lead_in < 2 * ROW_EDGE:
            raise ValueError(f"the lead-in must be {2 * ROW_EDGE:.0f} mm or longer, to hold a row of screws")
        least = component(POLYCARBONATE).get("cold_curve_radius_min") * self.thickness
        if self.tightest < least:
            raise ValueError(
                f"{self.thickness:.2f} mm polycarbonate must not be curved tighter than {least:.0f} mm, and "
                f"between its screws this hood would be at {self.tightest:.0f} mm: use thinner sheet, bigger "
                "wheels or less squeeze"
            )

    @property
    def _turn(self) -> float:
        return math.radians(self.sweep / self.bays)

    @property
    def tightest(self) -> float:
        """Inside radius of the curve between two rows."""
        return self.radius - FLAT / math.tan(self._turn / 2)

    @property
    def rows(self) -> list[tuple[float, float]]:
        """(distance along the flat sheet, degrees round the curve) of each row of screws."""
        bay = 2 * FLAT + (self.tightest + self.thickness / 2) * self._turn
        curved = [(self.lead_in + i * bay, i * self.sweep / self.bays) for i in range(1, self.bays + 1)]
        return [(ROW_EDGE, 0.0), *curved]

    @property
    def length(self) -> float:
        """Of the flat sheet. The middle of its thickness keeps its length when it is curved."""
        return self.rows[-1][0] + ROW_EDGE

    @property
    def description(self) -> str:
        return self.name or f"Curved {self.material} sheet, {self.length:.0f} x {self.width:.0f} mm flat"

    def row_at(self, i: int, above: float = 0.0) -> Frame:
        """At row ``i``, from 0, and ``above`` mm outside the inner surface: X along the sheet, Z outwards."""
        along, angle = self.rows[i]
        turned = Frame.identity().turned(angle)
        spot = turned.point((self.radius + above, along - self.lead_in if i == 0 else 0.0, self.width / 2))
        return Frame.looking(spot, turned.direction((1, 0, 0)), turned.direction((0, 1, 0)))

    def _seats(self) -> dict[str, Frame]:
        out = {}
        for i in range(self.bays + 1):
            out[f"inside{i + 1}"] = self.row_at(i).flipped()
            out[f"outside{i + 1}"] = self.row_at(i, self.thickness)
        return out

    def faces(self) -> Mapping[str, Frame]:
        return {n: f.shifted(x=-self.rows[int(n[-1]) - 1][0]) for n, f in self._seats().items()}

    def interfaces(self) -> Mapping[str, Interface]:
        out = {n: Interface(n, f, Face(2 * FLAT, self.width)) for n, f in self._seats().items()}
        across = 2 * (self.radius + self.thickness)
        out["edge"] = Interface(
            "edge", Frame.looking((0, 0, 0), "-Z", "+X"), Face(across, across), "at the curve's axis"
        )
        return out

    def stock(self) -> dict[str, str | float]:
        return {
            "form": "sheet", "material": self.material, "thickness": self.thickness,
            "length": max(self.length, self.width), "width": min(self.length, self.width),
        }  # fmt: skip

    def processes(self) -> set[Process]:
        return super().processes() | {Process.SHEET_CUT_STRAIGHT}

    def flat(self) -> Plate:
        """The part to cut and drill, before it is curved. ``top`` is the side that the ball rolls on."""
        half = self.width / 2
        side = {"inside": "top", "outside": "bottom"}
        return Plate(
            thickness=self.thickness, material=self.material, name=self.description, part_id=self.part_id,
            outline=((0, -half), (self.length, -half), (self.length, half), (0, half)),
            holes=[replace(h, face=side[h.face[:-1]]) for h in self.holes],
        )  # fmt: skip

    def build(self, lod: LOD) -> Body:
        from build123d import CenterArc, Line, extrude, make_face

        ends, edges = [], []
        for above in (0.0, self.thickness):
            here = (self.radius + above, -self.lead_in)
            ends.append(here)
            for i in range(self.bays):
                angle = i * self.sweep / self.bays
                turned = Frame.identity().turned(angle)
                there = turned.point((self.radius + above, FLAT, 0))[:2]
                middle = turned.point((self.radius - self.tightest, FLAT, 0))[:2]
                edges.append(Line(here, there))
                bend = CenterArc(middle, self.tightest + above, angle, self.sweep / self.bays)
                edges.append(bend)
                here = Frame.identity().turned(angle + self.sweep / self.bays)
                here = here.point((self.radius + above, -FLAT, 0))[:2]
            last = Frame.identity().turned(self.sweep).point((self.radius + above, ROW_EDGE, 0))[:2]
            edges.append(Line(here, last))
            ends.append(last)
        edges += [Line(ends[0], ends[2]), Line(ends[1], ends[3])]
        body = extrude(make_face(edges), self.width)
        depth = {"wall": self.thickness, "all": self.thickness}
        return drill_all(body, self.faces(), self.holes, dict.fromkeys(self.faces(), depth))


@dataclass(eq=False, kw_only=True)
class HoodJournal(MadePart):
    """A printed flange with a stub that the side of a hood turns on. The flywheel shaft runs through it.

    It stands on z=0 with its screws from below. The side plate, with the same 1-1/8 in hole as for a bearing,
    lies against the shoulder ``stand_off`` mm up. So the hood never touches the shaft, and the shaft keeps
    its two bearings.
    """

    stand_off: float
    plate: float = CHEEK  # thickness of what turns on the stub
    material: str = "PETG"

    FLANGE = 86.0  # mm across the flats of an octagon with a screw near every second corner, and
    THICK = 13.0  # mm high: room for a heat-set insert and a floor under it
    NECK = 33.0  # mm: passes through the 34.9 mm hole of a plate sprocket
    BORE = 21.0  # mm: clears the 3/4 in spacers on the shaft
    SCREWS = 32.0  # mm from the axis

    def __post_init__(self) -> None:
        if self.stand_off < self.THICK:
            raise ValueError(f"stand_off must be at least {self.THICK:g} mm, the thickness of the flange")

    @property
    def stub(self) -> float:
        """Diameter that the hood turns on: a sliding fit in the hole for a bearing."""
        return half_hex_bearing().od - 0.3

    @property
    def origin(self) -> Origin:
        return Origin.PRINTED

    @property
    def description(self) -> str:
        return self.name or f"Printed hood journal, {self.stand_off:.1f} mm stand-off"

    def screws(self) -> list[tuple[float, float]]:
        r = self.SCREWS / math.sqrt(2)
        return [(r, r), (-r, r), (-r, -r), (r, -r)]

    def faces(self) -> Mapping[str, Frame]:
        return {"base": Frame.looking((0, 0, 0), "-Z", "+X")}

    def interfaces(self) -> Mapping[str, Interface]:
        out = {n: Interface(n, f, Face(self.FLANGE, self.FLANGE)) for n, f in self.faces().items()}
        out["shoulder"] = Interface("shoulder", Frame.at(z=self.stand_off), Face(self.NECK, self.NECK))
        out["axis"] = Interface("axis", Frame.identity(), Face(self.FLANGE, self.FLANGE), "the hood's axis")
        return out

    def stock(self) -> dict[str, str | float]:
        return {"form": "print", "material": self.material, "length": self.stand_off + self.plate}

    def processes(self) -> set[Process]:
        return super().processes() | {Process.PRINT_3D}

    def build(self, lod: LOD) -> Body:
        from build123d import Align, Cylinder, Pos, RegularPolygon, extrude

        def rod(diameter: float, low: float, high: float) -> Body:
            stand = (Align.CENTER, Align.CENTER, Align.MIN)
            return Pos(0, 0, low) * Cylinder(diameter / 2, high - low, align=stand)

        bearing = half_hex_bearing()
        top, sunk = (
            self.stand_off + self.plate,
            bearing.width - bearing.interface("mount").frame.origin[2] + 0.5,
        )
        flange = extrude(RegularPolygon(self.FLANGE / 2, 8, major_radius=False), self.THICK)
        body = flange + rod(self.NECK, 0, self.stand_off) + rod(self.stub, 0, top)
        body = body - rod(self.BORE, -1, top + 1) - rod(self.NECK, -1, sunk)  # clear of the bearing's flange
        depth = {"wall": self.THICK, "all": self.THICK}
        return drill_all(body, self.faces(), self.holes, {"base": depth})


# Fitting a hood -------------------------------------------------------------------------------------------


def hood_sheet(
    path: HoodPath, *, width: float, thickness: float = THIN_SHEET, lead_in: float = 60.0, name: str = "Hood"
) -> CurvedSheet:
    """The sheet for a path, with as many rows of screws as it needs. ``width`` is its own width.

    More rows hold it better, but make it bend tighter between them, so a tight hood gets fewer.
    """
    around = math.radians(path.sweep) * path.radius
    most, least = (math.ceil(around / spacing) for spacing in ROW_SPACING)
    for bays in range(most, least - 1, -1):
        try:
            return CurvedSheet(
                radius=path.radius, sweep=path.sweep, bays=bays, width=width, thickness=thickness,
                lead_in=lead_in, name=name,
            )  # fmt: skip
        except ValueError:
            if bays == least:
                raise
    raise AssertionError("there is always at least one bay")


def _backs(path: HoodPath, sheet: CurvedSheet) -> list[tuple[float, float, float]]:
    """(x, y, angle) of the tube behind each row: its middle, and the way from the axis to its row."""
    out = []
    for i, (_, angle) in enumerate(sheet.rows):
        middle = sheet.row_at(i, sheet.thickness + TUBE / 2).origin
        x, y, _ = Frame.identity().turned(path.start_deg).point(middle)
        out.append((x, y, path.start_deg + angle))
    return out


def fit_hood(
    assembly: Assembly,
    path: HoodPath,
    right: Ref,
    left: Ref,
    *,
    thickness: float = THIN_SHEET,
    lead_in: float = 60.0,
    wall: float = inch(0.125),
    name: str = "hood",
) -> Node:
    """Put a curved sheet between two plates, on 1 in square tubes that are screwed to both.

    ``right`` is the point on the right plate's inside face where the wheels' axis goes, such as
    ``right["top"]`` for a plate drawn round the axis. ``left`` names the inside face of the other plate. Both
    must be placed. ``lead_in`` is the flat part before the curve, which catches the ball. Returns the sheet.
    """
    lane = height_above(assembly, right, crossing(assembly, right, left))
    sheet = hood_sheet(
        path, width=lane - 2 * SIDE_AIR, thickness=thickness, lead_in=lead_in, name=f"{name} sheet"
    )
    node = assembly.add(sheet, f"{name}_sheet")
    assembly.mount(
        node["edge"], right, gap=SIDE_AIR, turn=path.start_deg, contact="clear", note="held by the tubes"
    )
    across = lane / 2 - SCREW_IN
    if across < 10:
        raise ValueError(
            f"the plates are {lane:.0f} mm apart; a hood needs {2 * SCREW_IN + 20:.0f} mm or more"
        )
    for i, (x, y, angle) in enumerate(_backs(path, sheet), 1):
        tube = brace(
            assembly,
            right.shifted(x=x, y=y),
            left,
            height=TUBE,
            wall=wall,
            turn=angle + 90,  # the screws of its plugs on the sides that do not face the sheet
            name=f"{name}_back{i}",
        )
        fasten(
            assembly, node[f"inside{i}"], [tube], points=[(0, -across), (0, across)], head="button",
            into="tapped", near_wall=True, reason=f"{name} sheet",
        )  # fmt: skip
    assembly.notes.append(
        f"{name} sheet: cut and drill it flat, {sheet.length:.1f} mm long, from the drawing of its flat() "
        "part. Then curve it cold as its screws go in, from the end where the ball enters. Measurements "
        "taken on the curved part are wrong"
    )
    return node


# A hood that turns ----------------------------------------------------------------------------------------


def hood_room(lane: float) -> float:
    """How far apart the uprights of a :func:`swinging_hood` must be for a lane between its side plates."""
    return lane + 2 * CHEEK + 2 * HoodJournal.THICK + SPROCKET_GAP + CHAIN_ROOM


def lane_middle(lane: float) -> float:
    """Where the middle of that lane is, from the ``start`` upright's inside face. For ``roller(at=)``."""
    return HoodJournal.THICK + CHEEK + lane / 2


def cheek_outline(path: HoodPath, sheet: CurvedSheet) -> tuple[tuple[float, float], ...]:
    """The side plate of a hood that turns: straight cuts round the axis and the tubes behind the sheet."""
    from scipy.spatial import ConvexHull

    points = [(42 * math.cos(a), 42 * math.sin(a)) for a in (math.radians(22.5 + 45 * i) for i in range(8))]
    for x, y, angle in _backs(path, sheet):
        square = Frame.at(x, y).turned(angle)
        points += [square.point((a, b, 0))[:2] for a in (-15, 15) for b in (-15, 15)]
    hull = ConvexHull(np.array(points))
    return tuple((round(points[i][0], 2), round(points[i][1], 2)) for i in hull.vertices)


def swinging_hood(
    assembly: Assembly,
    path: HoodPath,
    start: Ref,
    end: Ref,
    *,
    travel_deg: float,
    stops_at: float,
    thickness: float = THIN_SHEET,
    lead_in: float = 60.0,
    name: str = "hood",
) -> Pivot:
    """A hood on two side plates that turn about the wheels' axis, so the squeeze is the same at every angle.

    ``start`` is the point on the right upright's inside face where the axis goes, and ``end`` names the
    inside face of the left one, :func:`hood_room` away. The joint has the hood's name. It runs from 0, at the
    path's own launch angle, to ``travel_deg`` lower. The hood turns on a printed journal on each upright.
    ``stops_at`` is how far from the axis the two hard stops meet the right side plate; the upright must reach
    there.

    The result is what :func:`~frccad.generators.pivots.plan_pivot_drive` needs to turn it. Leave the chain's
    side, the left, to that drive.
    """
    far = crossing(assembly, start, end)
    room = height_above(assembly, start, far)
    lane = room - hood_room(0)
    if lane < 2 * SCREW_IN + 20:
        raise ValueError(
            f"the uprights are {room:.0f} mm apart, which leaves {lane:.0f} mm between the hood's side "
            f"plates; put them hood_room(lane) apart, with a lane of {2 * SCREW_IN + 20:.0f} mm or more"
        )
    hood = Assembly(name)
    outline = cheek_outline(path, hood_sheet(path, width=lane, thickness=thickness, lead_in=lead_in))
    cheeks = [
        hood.add(
            Plate(
                thickness=CHEEK, outline=outline, material="polycarbonate", name=f"{name} side plate {side}"
            ),
            f"{side}_plate", at=Frame.at(z=z),
        )
        for side, z in (("right", 0.0), ("left", CHEEK + lane))
    ]  # fmt: skip
    right, left = cheeks
    hole = half_hex_bearing().housing_hole()
    for plate in cheeks:
        drillable(plate["top"]).drill("top", 0, 0, hole, reason=f"{name} journal")
    fit_hood(hood, path, right["top"], left["bottom"], thickness=thickness, lead_in=lead_in, name=name)
    assembly.notes.extend(hood.notes)  # only the notes of the whole design are printed
    hood.expose("axis_right", right["bottom"])
    hood.expose("axis_left", left["top"])
    left.tags |= {"load"}  # what the motor is meant to turn

    turning = assembly.add(hood, name)
    near = _journal(assembly, start, HoodJournal.THICK, f"{name}_right_journal")
    joint = Joint(name, "revolute", 0, travel_deg)
    assembly.mount(turning["axis_right"], near["shoulder"], joint=joint)
    other = _journal(
        assembly, far, room - lane - 2 * CHEEK - HoodJournal.THICK - PLAY, f"{name}_left_journal"
    )
    assembly.mount(
        turning["axis_left"], other["shoulder"], gap=PLAY, turn=0, contact="clear", note="play, so it turns"
    )
    pivot = Pivot(
        axle=near, start=start, arm=turning, arm_start=right["bottom"], arm_end=left["top"], joint=joint,
        span=room, arm_from=HoodJournal.THICK, arm_to=HoodJournal.THICK + 2 * CHEEK + lane,
    )  # fmt: skip
    for which, angle, way in (("low", travel_deg + STOP_PAST, 1), ("high", -STOP_PAST, -1)):
        edge, facing = edge_at(outline, stops_at, way)
        stop_block(assembly, pivot, angle=angle, edge=edge, facing=facing, name=f"{name}_{which}_stop")
    return pivot


def _journal(assembly: Assembly, face: Ref, stand_off: float, name: str) -> Node:
    """Stand a journal on the inside face of an upright, with its screws from the outside."""
    part = HoodJournal(stand_off=stand_off)
    node = assembly.add(part, name)
    assembly.mount(node["base"], face)
    outside = crossing(assembly, face, face.node[{"top": "bottom", "bottom": "top"}[face.name]])
    fasten(assembly, outside, [node], points=part.screws(), into="insert", reason=name.replace("_", " "))
    return node


def edge_at(
    outline: Sequence[tuple[float, float]], radius: float, way: int
) -> tuple[tuple[float, float], float]:
    """Where an outline crosses a circle round the axis, and the direction that its edge faces there.

    ``way`` is 1 for the side that leads when the angle grows, from x towards y, and -1 for the other. Both
    results are what :func:`~frccad.generators.pivots.stop_block` wants.
    """
    for a, b in pairwise((*outline, outline[0])):
        if (math.hypot(*a) - radius) * way > 0 > (math.hypot(*b) - radius) * way:
            dx, dy = b[0] - a[0], b[1] - a[1]
            square, along = dx * dx + dy * dy, a[0] * dx + a[1] * dy
            root = math.sqrt(along**2 - square * (a[0] ** 2 + a[1] ** 2 - radius**2))
            t = next(t for t in ((-along - root) / square, (-along + root) / square) if 0 <= t <= 1)
            return (a[0] + t * dx, a[1] + t * dy), math.degrees(math.atan2(-dx, dy))
    raise ValueError(
        f"the edge of the hood's side plate is never {radius:.0f} mm from the axis; change stops_at"
    )


# Driving the wheels ---------------------------------------------------------------------------------------

SHAFTS = {"rev.neo-vortex": ("15t", "8 mm SplineXS (15T)"), "rev.neo-v1-1": (None, "8 mm keyed")}
END_SCREW = "REV-21-2805"  # 10-32 x 1/2 in, with a wide head


@dataclass(frozen=True, kw_only=True)
class BeltDrive:
    """A motor with a pulley on its own shaft, and a belt to the wheels. There is no gearbox.

    ``motor_at`` is the exact place for the motor, from the wheels' axis, where the belt runs tight.
    """

    motor: str
    current_limit_a: float
    link: DriveOption
    motor_at: tuple[float, float]

    @property
    def width(self) -> float:
        """Shaft length to leave outside the end plate: ``roller(outboard=...)``."""
        return max(along_shaft(self.link.driver.part()), along_shaft(self.link.driven.part()))

    @property
    def power(self) -> Drive:
        """What it can do with no losses. No supplier publishes the loss in the belt or the bearings."""
        curve = MotorCurve.from_catalog(self.motor)
        return Drive(curve, ratio=self.link.ratio, efficiency=1.0, current_limit_a=self.current_limit_a)

    def install(
        self, assembly: Assembly, roller_node: Node, plate: Ref, *, turn: float = 0.0, name: str = "drive"
    ) -> None:
        """Bolt the motor to the inside face of the end plate, and connect it to the wheels outside it."""
        unit = roller_node.item
        if not isinstance(unit, Roller):
            raise TypeError(f"{roller_node.name} is not a roller; make it with roller(...)")
        if unit.outboard < self.width - 1e-6:
            raise ValueError(
                f"make the roller with outboard={self.width:.2f}: the drive needs that much shaft"
            )
        axis, driver, driven = roller_node["axis"], self.link.driver.part(), self.link.driven.part()
        spot = crossing(assembly, axis, plate, *self.motor_at)
        unit_motor = assembly.add(
            motor(self.motor, current_limit_a=self.current_limit_a, shaft=SHAFTS[self.motor][0]),
            f"{name}_motor",
        )
        drillable(spot).drill(
            spot.name, *spot.local.origin[:2], SHAFT_HOLE, through="all", reason=f"{name} motor shaft"
        )
        assembly.mount(unit_motor["mount"], spot, turn=turn)
        _screw_on(assembly, unit_motor["mount"], spot.node, f"{name} motor")

        low = unit.outboard_at + (unit.outboard - along_shaft(driver)) / 2 - unit.gap
        mount = unit_motor["mount"].interface.spec
        base = (mount.pilot_height or 0.0) + 0.3 if isinstance(mount, HolePattern) else 0.3
        ring = TurnedSpacer(
            length=round(low - base, 3), bore=8.5, outside_diameter=13.0, printed=True, material="PETG"
        )
        first = assembly.add(driver, f"{name}_driver", tags={"retained"})
        assembly.on_shaft(first["bore"], unit_motor["output"], at=low)
        behind = assembly.add(ring, f"{name}_motor_spacer", tags={"retained"})
        assembly.on_shaft(behind["bore"], unit_motor["output"], at=base)

        base = unit.outboard_at - unit.shaft_start
        room = (unit.outboard - along_shaft(driven)) / 2
        rest = unit.outboard + THIN - room - along_shaft(driven)
        stack: list[tuple[Part, str, float]] = [
            (driven, "driven", base + room),
            (hex_spacer(rest), "outer_spacer", base + room + along_shaft(driven)),
        ]
        if room > THIN:
            stack.append((hex_spacer(room), "inner_spacer", base))
        for part, label, at in stack:
            assembly.on_shaft(assembly.add(part, f"{name}_{label}")["bore"], axis, at=at)
        self.link.connect(assembly, first, assembly.nodes[f"{name}_driven"], name=f"{name}_belt")
        assembly.notes.append(
            f"{name}: hold the pulley on the motor's shaft with a {END_SCREW} end screw, which is not drawn. "
            "Check that the spacer behind it presses on the shaft or the inner ring of the motor's bearing, "
            "and not on the motor's face"
        )
        declare_speed(roller_node, self.power)


def _screw_on(assembly: Assembly, mount: Ref, plate: Node, reason: str) -> None:
    """Screw a motor to a plate, with standard washers if no screw suits the usual wide ones.

    A Vortex has 1/4 in of thread. Under a wide washer on a 1/4 in plate, a 1/2 in screw comes 6 thousandths
    of a millimetre too close to the bottom, and a standard washer is thicker. ``fasten`` takes the widest
    washer that fits between the holes, so this shows it one more place that gets no screw.
    """
    try:
        fasten(assembly, mount, [plate], reason=reason)
    except NoFastenerError:
        holes = mount.interface.spec
        assert isinstance(holes, HolePattern)
        x, y = holes.points[0]
        crowded = replace(holes, points=(*holes.points, (x + Washer(thread="10-32").outer_diameter + 0.1, y)))
        fasten(assembly, mount, [plate], points=crowded, only=range(len(holes.points)), reason=reason)


def declare_speed(roller_node: Node, power: Drive) -> None:
    """Tell the checks how fast the wheels could ever turn: at the motor's free speed.

    ``performance.wheel-speed`` then compares that with each maker's limit, and says "not checked" for a wheel
    whose maker publishes none. ``BeltDrive.install`` does this itself.
    """
    if not isinstance(roller_node.item, Roller):
        raise TypeError(f"{roller_node.name} is not a roller; make it with roller(...)")
    declare(roller_node.item, SpinDuty(shaft="shaft", speed_rpm=power.top_rpm()))


def geared_power(drive: GearedDrive) -> Drive:
    """The same facts about a MAXPlanetary and its belt, from :func:`frccad.generators.rollers.plan_drive`."""
    box = drive.gearbox.gearbox
    return Drive(
        MotorCurve.from_catalog(box.motor), ratio=box.ratio * drive.link.ratio,
        efficiency=efficiency(drive.gearbox), current_limit_a=drive.gearbox.current_limit_a,
    )  # fmt: skip


def plan_belt(
    *,
    speed_rpm: float,
    motor_at: tuple[float, float],
    ratio: float = 1.0,
    motors: Sequence[str] = ("rev.neo-vortex", "rev.neo-v1-1"),
    current_limit_a: float | None = None,
    plate: float = inch(0.25),
    availability: Availability | None = None,
) -> BeltDrive:
    """Choose a motor and a belt that turn the wheels straight from the motor's shaft.

    ``speed_rpm`` is the wheels' speed, ``ratio`` motor turns for each of theirs, and ``plate`` the thickness
    of the plate between motor and belt. The first of ``motors`` that can do it is used, at the lowest
    current limit that REV suggests. The belt is sized for all the torque that this limit allows.
    """
    no = []
    for name in motors:
        if name not in SHAFTS:
            raise ValueError(f"a belt runs straight from {' or '.join(SHAFTS)}, not from {name}")
        limit = current_limit_a or suggested_current_limit(name)[0]
        curve = MotorCurve.from_catalog(name)
        if curve.torque_at(speed_rpm * ratio, current_limit_a=limit) <= 0:
            no.append(
                f"{name} turns at {curve.free_speed_rpm:.0f} rpm at most, and this needs "
                f"{speed_rpm * ratio:.0f}: use a smaller ratio or bigger wheels"
            )
            continue
        links = select_drive(
            motor_at, (0.0, 0.0), ratio=ratio, torque_nm=curve.torque_at(0, current_limit_a=limit),
            speed_rpm=speed_rpm * ratio, kinds=["belt"], driver_bore=SHAFTS[name][1], driven_bore=HALF_HEX,
            ratio_tolerance=0.1, availability=availability, limit=200,
        )  # fmt: skip
        sticks_out = _shaft_length(name) - plate - HEAD_ROOM
        fits = [
            o
            for o in links.options
            if o.driver.adapter is None
            and o.driven.adapter is None
            and along_shaft(o.driver.part()) <= sticks_out
        ]
        try:
            link = pick_link(links, fits, f"belt on the shaft of {name}")
        except LookupError as problem:
            no.append(str(problem.args[0]))
            continue
        dx, dy = link.new_driven
        at = (motor_at[0] - dx, motor_at[1] - dy)
        return BeltDrive(motor=name, current_limit_a=limit, link=link, motor_at=at)
    raise LookupError("no motor can drive this shaft with one belt. " + ". ".join(no))


def _shaft_length(name: str) -> float:
    unit = motor(name, shaft=SHAFTS[name][0])
    return unit.interface("output").spec.length  # type: ignore[union-attr]


# What to expect -------------------------------------------------------------------------------------------


@dataclass(frozen=True, kw_only=True)
class Forecast:
    """The best shot to hope for. Every number assumes perfect grip and no losses; none has been measured."""

    wheel_rpm: float
    top_rpm: float
    ideal: TheoreticalShot
    spin_up_s: float
    recovery_s: float
    stored_j: float
    whirl_rpm: Sourced
    pull_needed_n: float | None  # None without a hood
    unknown: tuple[str, ...]

    @property
    def speed_lost(self) -> float:
        """The share of the wheels' speed that one ball takes."""
        return 1 - self.ideal.rpm_after_shot / self.wheel_rpm

    def warnings(self) -> list[str]:
        out, whirl = [], self.whirl_rpm.value
        if whirl is not None and (self.wheel_rpm > WHIRL_MARGIN * whirl or self.top_rpm > whirl):
            out.append(
                f"the shaft would start to whirl near {whirl:.0f} rpm. This shot needs {self.wheel_rpm:.0f} "
                f"and the drive can reach {self.top_rpm:.0f}: put the bearings closer together, carry less "
                "in the middle, or use a larger ratio"
            )
        if self.wheel_rpm > 0.9 * self.top_rpm:
            out.append(
                f"{self.wheel_rpm:.0f} rpm is {self.wheel_rpm / self.top_rpm:.0%} of the top speed, so "
                "little torque is left to recover: use a smaller ratio"
            )
        return out

    def text(self) -> str:
        i = self.ideal
        whirl = self.whirl_rpm.value
        lines = [
            "IDEAL, with no slip and no losses. The real shot is slower and varies.",
            f"exit speed {i.theoretical_exit_speed_m_s:.1f} m/s, spin {i.theoretical_spin_rpm:.0f} rpm, with "
            f"the wheels at {self.wheel_rpm:.0f} rpm (the drive reaches {self.top_rpm:.0f})",
            f"spin-up {self.spin_up_s:.2f} s, storing {self.stored_j:.0f} J",
            f"one ball slows the wheels {self.speed_lost:.0%}, and they recover in {self.recovery_s:.2f} s",
            f"shaft whirls near {'unknown' if whirl is None else f'{whirl:.0f} rpm'}",
        ]
        if self.pull_needed_n is not None:
            lines.append(f"the wheels must pull the ball with {self.pull_needed_n:.0f} N on average")
        return "\n".join(
            [*lines, *(f"WARNING: {w}" for w in self.warnings()), *(f"UNKNOWN: {u}" for u in self.unknown)]
        )


UNKNOWN = (
    "how hard the squeezed ball presses on the wheels, and their friction: push a ball in on a scale",
    "how far the hood and its tubes give under that force, which changes the squeeze",
    "losses in the belt, the bearings and the air",
)


def forecast(
    unit: Roller,
    power: Drive,
    *,
    exit_speed_m_s: float,
    piece_mass_kg: float,
    path: HoodPath | None = None,
    piece_diameter: float = 0.0,
) -> Forecast:
    """How fast the wheels must turn for an exit speed, and what one ball does to them.

    Give the ``path`` of a hooded shooter. Without one, two equal rollers grip the ball from both sides, and
    ``unit`` and ``power`` are those of one of them. ``piece_diameter`` is then needed too. The pulleys on
    the shaft are not counted.
    """
    if path is None and piece_diameter <= 0:
        raise ValueError("give the path along the hood, or for two opposed rollers piece_diameter")
    own = unit.inertia().require("the inertia of the flywheel shaft", unit.name)

    def shot(rpm: float) -> TheoreticalShot:
        return theoretical_shot(
            wheel_rpm=rpm, wheel_diameter=path.wheel_diameter if path else unit.touch_diameter,
            inertia_kg_m2=own if path else 2 * own, piece_mass_kg=piece_mass_kg,
            piece_diameter=path.piece_diameter if path else piece_diameter,
            style="hooded" if path else "opposed",
        )  # fmt: skip

    rpm = 1000 * exit_speed_m_s / shot(1000).theoretical_exit_speed_m_s  # everything grows in proportion
    top = power.top_rpm()
    if power.torque_nm(rpm) <= 0:
        raise ValueError(
            f"an exit speed of {exit_speed_m_s:g} m/s needs {rpm:.0f} rpm even with perfect grip, and the "
            f"drive reaches {top:.0f}: use a smaller ratio, or bigger wheels"
        )
    ideal = shot(rpm)
    up = power.spin_up(inertia_kg_m2=own, to_rpm=rpm)
    again = power.spin_up(inertia_kg_m2=own, from_rpm=ideal.rpm_after_shot, to_rpm=rpm)
    pull = path.pull_needed_n(piece_mass_kg=piece_mass_kg, exit_speed_m_s=exit_speed_m_s) if path else None
    return Forecast(
        wheel_rpm=rpm, top_rpm=top, ideal=ideal, spin_up_s=up.seconds, recovery_s=again.seconds,
        stored_j=energy_j(inertia_kg_m2=own, rpm=rpm), whirl_rpm=whirl_rpm(unit), pull_needed_n=pull,
        unknown=(*UNKNOWN, *up.notes),
    )  # fmt: skip


def whirl_rpm(unit: Roller) -> Sourced:
    """The speed at which the shaft would bow out and shake itself apart: stay well below it.

    Rayleigh's method: the shaft sags under its own weight and that of what it carries, and w^2 is
    g sum(m y) / sum(m y^2). The bearings count as rigid pins, and wheels as weights that do not stiffen the
    shaft. Real plates give, so the true speed is lower. An out-of-balance wheel shakes well before it.
    """
    shaft = unit.nodes["shaft"].item
    assert isinstance(shaft, HexShaft)
    modulus = Strength.of(shaft.material).modulus
    masses, places = [], []
    supports = []
    for p in unit.parts():
        part = p.part
        lo, hi = part.bounds()
        middle = p.frame.point((0, 0, (lo[2] + hi[2]) / 2))[2] - unit.shaft_start
        if p.path.endswith("_bearing"):
            supports.append(middle)
        elif part is not shaft:
            masses.append(part.mass_properties().mass)
            places.append(middle)
    own = shaft.mass_properties().mass
    if gap := missing(modulus, own, *masses):
        return Sourced.unknown(gap.note)
    ei = modulus.require("modulus") * hex_bar(shaft.across_flats).i_height
    weights = [m.require("mass") * G for m in masses]
    line = solve_line(
        shaft.length, [(0.0, shaft.length, ei)], sorted(supports),
        [SpreadLoad(0.0, shaft.length, own.require("mass") * G),
         *(PointLoad(z, w) for z, w in zip(places, weights, strict=True))],
    )  # fmt: skip
    sag = np.abs(line.deflection)
    spread = np.gradient(line.z) * own.require("mass") * G / shaft.length
    at, load = np.array([*places, *line.z]), np.array([*weights, *spread])
    y = np.interp(at, line.z, sag)
    speed = math.sqrt(G * 1000 * float(load @ y) / float(load @ y**2))
    return derived(rad_s_to_rpm(speed), "Rayleigh's method, with rigid bearings", modulus, own, *masses)
