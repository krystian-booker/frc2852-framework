"""A winch: rope on a drum between two plates, turned by a MAXPlanetary.

    from frccad.generators.winch import plan_winch

    plan = plan_winch(mass_kg=55, travel=500, seconds=3)
    print(plan.text())                # gearbox, rope, turns, forces, and what nobody has checked
    plan.install(robot, near=left["bottom"], far=right["top"], to=(0, 700))

The gearbox bolts to the outside of the ``near`` plate. Its output shaft carries the drum and ends in a
bearing in the ``far`` plate. The drum is 1-1/4 in roller tube on two hex hubs, with a turned core between
them so that the rope cannot crush the tube, and a printed flange at each end. The rope starts through a
hole in the near flange, with a knot behind it.

The rope never comes off the drum completely. The turns that stay on hold it by friction, because the knot
alone is far weaker than the rope. By default the winch has a brake that holds the load with the robot off.
"""

from __future__ import annotations

import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from typing import TYPE_CHECKING, Literal

from frccad.calc.beams import Strength, hex_bar
from frccad.calc.rope import Drum, Rope, line_pull_n
from frccad.calc.shafts import PartLoad, ShaftDuty, declare
from frccad.catalog.registry import component
from frccad.core.assembly import Assembly, Node, Ref
from frccad.core.frames import Frame
from frccad.core.interfaces import Bore, Face, Interface, Profile
from frccad.core.part import LOD, Part
from frccad.generators.drives import (
    SHAFT_HOLE,
    SHIM,
    SPACER_BORE,
    _with_shaft,
    along_shaft,
    crossing,
    drillable,
    flange_thickness,
    height_above,
    hex_spacer,
    peak_torque_nm,
)
from frccad.generators.fastening import mount_and_fasten
from frccad.generators.pivots import PLAY
from frccad.generators.rollers import Drum as RollerDrum
from frccad.parts.bearings import half_hex_bearing
from frccad.parts.bought import BoughtPart
from frccad.parts.controllers import tap_drill
from frccad.parts.planetary import OUTPUT_SHAFT
from frccad.parts.rollers import RollerHub
from frccad.parts.spacers import TurnedSpacer
from frccad.parts.stock import Plate
from frccad.select.gearbox import SHAFT_MATERIAL, GearboxOption, Move, select_gearbox
from frccad.units import STANDARD_GRAVITY, inch
from frccad.values import Sourced

if TYPE_CHECKING:
    from build123d.topology import Compound, Solid

    Body = Solid | Compound

CORD = ("rev.uhmwpe-cord", "REV-29-1244")  # 3 mm, and the only rope in the catalog with a known strength
TUBE = "wcp.aluminium-roller-tube"
BARREL, INSIDE = inch(1.25), inch(1.125)
# Turns that never leave the drum. New South Wales, "Dogging and rigging guide", part 1, asks for at least 8
# with synthetic rope, and Warn's winch manual for 10. Slippery polyethylene needs more than the 3 of wire
# rope.
SPARE_TURNS = 8
FILL = 0.8  # of the drum: hand-guided rope never lies as close as the sum says (see calc.rope)
LAYERED = 1.75  # more squeeze on a drum with two or more layers, from the rules for ships' cranes
FLANGE = 5.0  # mm: thickness of a printed flange
RIM = 2.0  # rope diameters that a flange stands above the last layer. A choice, not a rule
KNOT_ROOM = 10.0  # mm between the near plate and its flange, for the knot and the gearbox's screw heads
SLIP = 0.3  # mm that a printed hex is larger than the shaft (clearance_slip_mm in team/profile.yaml)
Way = Literal["ccw", "cw"]


@dataclass(eq=False, kw_only=True)
class WoundRope(BoughtPart):
    """Rope on a drum, and the run from there to the load.

    It lies on the drum along +Z from z=0. ``to`` is where the run ends, in x and y from the drum's axis, and
    ``turns`` how much is on the drum now. ``wound`` is the way that the rope goes round, seen from +Z, on its
    way from the drum's surface to the load. The part does not follow a joint: it shows one moment.
    """

    component_id: str = CORD[0]
    part_number: str | None = CORD[1]
    drum: Drum
    turns: float
    to: tuple[float, float]
    wound: Way = "ccw"
    color: str = "#f8fafc"

    def __post_init__(self) -> None:
        if math.hypot(*self.to) <= self.drum.flange / 2:
            raise ValueError("the rope has to end outside the drum's flanges")
        if not 0 < self.turns <= self.drum.layers * self.drum.turns_per_layer:
            raise ValueError(f"{self.turns:.1f} turns of rope do not fit on this drum")

    @property
    def layer(self) -> int:
        """The layer that the rope leaves from."""
        return math.ceil(self.turns / self.drum.turns_per_layer - 1e-9)

    @property
    def leaves(self) -> tuple[tuple[float, float], float]:
        """Where the rope leaves the drum: the point in x and y, and the place along the drum."""
        far, r = math.hypot(*self.to), self.drum.diameter_at(self.layer) / 2
        aside = math.acos(r / far) * (1 if self.wound == "cw" else -1)
        angle = math.atan2(self.to[1], self.to[0]) + aside
        along = (self.turns - (self.layer - 1) * self.drum.turns_per_layer - 0.5) * self.drum.rope
        z = max(along, self.drum.rope / 2)
        return (r * math.cos(angle), r * math.sin(angle)), z if self.layer % 2 else self.drum.width - z

    @property
    def run(self) -> tuple[float, float]:
        """From the drum to the load, in x and y."""
        (x, y), _ = self.leaves
        return self.to[0] - x, self.to[1] - y

    def interfaces(self) -> Mapping[str, Interface]:
        (dx, dy), (_, z) = self.run, self.leaves
        way = Frame.looking((*self.to, z), (dx, dy, 0), "+Z")
        return {
            "drum": Interface(
                "drum", Frame.identity(), Bore(Profile.ROUND, self.drum.barrel, self.drum.width)
            ),
            "load": Interface("load", way, Face()),
        }

    def model(self) -> Body:
        from build123d import Cylinder, Plane, Pos

        d, whole = self.drum, self.drum.width
        (x, y), z = self.leaves
        inner = d.barrel / 2
        core = Pos(0, 0, whole / 2) * Cylinder(inner, whole + 2)
        body = None
        for layer in range(1, self.layer + 1):
            full = layer < self.layer
            wide = whole if full else min((self.turns - (layer - 1) * d.turns_per_layer) * d.rope, whole)
            middle = wide / 2 if layer % 2 else whole - wide / 2
            ring = Pos(0, 0, middle) * Cylinder(inner + layer * d.rope, wide)
            body = ring if body is None else body + ring
        assert body is not None
        (dx, dy), length = self.run, math.hypot(*self.run)
        line = Plane(origin=(x + dx / 2, y + dy / 2, z), z_dir=(dx, dy, 0)) * Cylinder(d.rope / 2, length)
        return (body - core) + line  # pyright: ignore[reportReturnType]


@dataclass(eq=False, kw_only=True)
class DrumFlange(TurnedSpacer):
    """A printed disc on 1/2 in hex shaft that keeps the rope on the drum. The hex makes it turn too.

    ``rope_hole`` is the diameter of a printed hole that the rope starts through, ``rope_at`` from the axis.
    """

    bore: float = inch(0.5) + SLIP  # across the flats
    printed: bool = True
    material: str = "PETG"
    rope_hole: float = 0.0
    rope_at: float = 0.0

    def interfaces(self) -> Mapping[str, Interface]:
        bore = Bore(Profile.HEX, self.bore, self.length)  # it carries no torque
        return {**super().interfaces(), "bore": Interface("bore", Frame.identity(), bore)}

    def build(self, lod: LOD) -> Body:
        from build123d import Cylinder, Pos, RegularPolygon, extrude

        middle = Pos(0, 0, self.length / 2)
        body = middle * Cylinder(self.outside_diameter / 2, self.length)
        body -= extrude(RegularPolygon(self.bore / 2, 6, major_radius=False, rotation=30), self.length)
        if self.rope_hole:
            body -= Pos(self.rope_at, 0, 0) * middle * Cylinder(self.rope_hole / 2, self.length)
        return body


@dataclass(frozen=True, kw_only=True)
class WinchPlan:
    """A winch that does a job. Sizes are in mm, and forces are in the rope."""

    rope: Rope
    rope_id: tuple[str, str | None]
    drum: Drum
    gearbox: GearboxOption
    mass_kg: float
    travel: float
    layers: int
    spare_turns: float
    safety_factor: float

    # The rope

    @property
    def load_n(self) -> float:
        """The weight on the rope, standing still."""
        return self.mass_kg * STANDARD_GRAVITY

    @property
    def pull_at_limit_n(self) -> float:
        """The hardest that the winch pulls: the motor stalled at its current limit, on the first layer."""
        return line_pull_n(peak_torque_nm(self.gearbox), self.drum.diameter_at(1))

    @property
    def breaks_at_n(self) -> Sourced:
        """Where the rope breaks with a knot in it, on this drum."""
        return self.rope.working_load_n(end="knot", bend_diameter=self.drum.barrel, safety_factor=1)

    @property
    def wrap_deg(self) -> float:
        """How far round the drum the rope still goes with all of ``travel`` let out."""
        return 360 * self.spare_turns

    @property
    def on_drum(self) -> float:
        """Rope on the drum with the load all the way up."""
        return self.spare_turns * math.pi * self.drum.diameter_at(1) + self.travel

    def turns_at(self, drawn_in: float) -> float:
        """Turns on the drum with this much of the travel wound in, when each lies close to the last."""
        if not 0 <= drawn_in <= self.travel:
            raise ValueError(f"drawn_in must be from 0 to {self.travel:g} mm")
        left = self.spare_turns * math.pi * self.drum.diameter_at(1) + drawn_in
        turns, each = 0.0, self.drum.turns_per_layer
        for layer in range(1, self.drum.layers + 1):
            around = math.pi * self.drum.diameter_at(layer)
            if left <= each * around:
                return turns + left / around
            turns, left = turns + each, left - each * around
        raise ValueError("the rope does not fit on the drum")

    @property
    def crush_mpa(self) -> float:
        """Squeeze in the tube's wall at that hardest pull, if the hubs and the core did not help.

        Cut the drum in half lengthwise: each turn pulls the halves together with twice its tension, and the
        two walls under that turn push back.
        """
        wall = (BARREL - INSIDE) / 2
        return (LAYERED if self.layers > 1 else 1.0) * self.pull_at_limit_n / (self.drum.rope * wall)

    @property
    def problems(self) -> list[str]:
        """What a person should change or accept."""
        out = []
        if self.gearbox.gearbox.brake == "none":
            out.append("there is no brake, so the load comes down when the power goes off")
        crush = self.crush_mpa
        holds = Strength.of("6061-T6").yield_strength.value
        if holds is not None and crush > holds:
            limit = math.floor(self.gearbox.current_limit_a * holds / crush)
            out.append(
                f"the rope squeezes the drum's wall to {crush:.0f} MPa and 6061-T6 yields at {holds:.0f}, so "
                f"the tube may settle on its core: try current_limit_a={limit}"
            )
        if self.layers > 1:
            out.append(
                "with more than one layer the rope can dig in between the turns below it, and the pull and "
                "the speed change from layer to layer"
            )
        return out

    # The size

    @property
    def gap(self) -> float:
        """The least distance between the inside faces of the two plates."""
        return KNOT_ROOM + 2 * FLANGE + self.drum.width + SHIM + flange_thickness()

    def text(self) -> str:
        breaks, screws = self.breaks_at_n, line_pull_n(peak_torque_nm(self.gearbox), self.drum.barrel)
        assert breaks.value is not None
        lines = [
            f"{self.gearbox.gearbox.title}, limit {self.gearbox.current_limit_a:g} A",
            f"load {self.load_n:.0f} N; at the current limit the winch pulls {self.pull_at_limit_n:.0f} N",
            f"{self.rope.name}, {self.rope.diameter:g} mm: with a knot it breaks at about "
            f"{breaks.value:.0f} N, {breaks.value / self.load_n:.1f} times the load ({breaks.status.value})",
            f"drum {self.drum.barrel:.2f} mm, {self.drum.width:.0f} mm between {self.drum.flange:.0f} mm "
            f"flanges, for {self.layers} x {self.drum.turns_per_layer} turns",
            f"{self.turns_at(0):.1f} turns stay on ({self.wrap_deg:.0f} degrees of wrap) and "
            f"{self.turns_at(self.travel):.1f} are on when it is wound in; {self.on_drum:.0f} mm of rope",
            f"plates at least {self.gap:.1f} mm apart inside",
            f"not checked: the screws that hold the hubs in the tube. Together they carry {screws:.0f} N",
        ]  # fmt: skip
        return "\n".join([*lines, *self.problems])

    # Building

    def install(
        self,
        assembly: Assembly,
        *,
        near: Ref,
        far: Ref,
        to: tuple[float, float],
        wound: Way = "ccw",
        drawn_in: float = 0.0,
        turn: float = 0.0,
        name: str = "winch",
    ) -> Node:
        """Build it between two plates that are already placed, and return the rope.

        ``near`` is the point on the **outside** face of the first plate where the shaft goes, and ``far``
        names the **inside** face of the other. ``to`` is where the rope goes, a hook or a pulley, in the x
        and y of the ``near`` face, and ``wound`` the way it goes round the drum as seen there. ``drawn_in``
        is how much of the travel is wound in, in the drawing. ``turn`` spins the gearbox.
        """
        plate, axis_at = near.node.item, near.local.origin
        if not isinstance(plate, Plate):
            raise TypeError(f"{near} must be a face of a Plate, because the gearbox's shaft goes through it")
        opposite = near.node[{"top": "bottom", "bottom": "top"}[near.name]]
        inside = crossing(assembly, near, opposite)
        across = crossing(assembly, near, far)
        gap = height_above(assembly, inside, across)
        if gap < self.gap - 0.05:
            raise ValueError(
                f"{near.node.name} and {far.node.name} are {gap:.1f} mm apart inside, and this winch needs "
                f"{self.gap:.1f} mm"
            )
        bearing, flange, thick = half_hex_bearing(), flange_thickness(), plate.thickness
        end = thick + gap  # of the shaft's free length, at the far plate
        first = thick + KNOT_ROOM + (gap - self.gap) / 2  # where the near flange starts

        drillable(near).drill(near.name, axis_at[0], axis_at[1], SHAFT_HOLE, reason=f"{name} shaft")
        option = _with_shaft(self.gearbox, end - flange + bearing.width)
        box = assembly.add(option.assembly(), f"{name}_gearbox")
        mount_and_fasten(assembly, box["mount"], near, turn=turn, reason=f"{name} gearbox")

        def put(part: Part, label: str, z: float, *, flip: bool = False) -> Node:
            node = assembly.add(part, f"{name}_{label}")
            assembly.on_shaft(node["bore"], box["output"], at=z, flip=flip)
            return node

        low, high = first + FLANGE, first + FLANGE + self.drum.width
        put(hex_spacer(first), "near_spacer", 0.0)
        side = self._flange(anchor=True)
        put(side, "near_flange", first)
        tube = self._drum(assembly, put, low, high, name)
        put(self._flange(anchor=False), "far_flange", high)
        put(hex_spacer(end - flange - PLAY - high - FLANGE), "far_spacer", high + FLANGE)

        x, y, _ = across.local.origin
        drillable(across).drill(across.name, x, y, bearing.housing_hole(), reason=f"{name} bearing")
        last = put(bearing, "bearing", end - flange + bearing.width, flip=True)
        assembly.mount(last["mount"], across)

        # Seen along the shaft, the near face's y and its sense of turning are the other way round.
        cord = WoundRope(
            component_id=self.rope_id[0], part_number=self.rope_id[1], drum=self.drum,
            turns=self.turns_at(drawn_in), to=(to[0], -to[1]), wound="cw" if wound == "ccw" else "ccw",
        )  # fmt: skip
        rope = assembly.add(cord, f"{name}_rope", tags={"retained: a knot at the drum"})
        plane = assembly.locate(near.node) @ near.frame
        barrel = assembly.locate(tube) @ tube["axis"].frame
        ax, ay, _ = barrel.inverse().direction(plane.x_axis)
        assembly.on_shaft(
            rope["drum"], tube["axis"], at=-self._hub_flange, turn=math.degrees(math.atan2(ay, ax))
        )
        self._declare(assembly, rope, cord, name)
        whole = self.on_drum - self.travel + drawn_in + math.hypot(*cord.run)
        assembly.notes += [
            *(f"{name}: {problem}" for problem in self.problems),
            f"{name}: cut the rope {whole:.0f} mm long, and longer by what the knots at both ends take",
            f"{name}: hold both hubs in the drum's tube with radial 10-32 screws; they are not modelled, "
            "because the maker does not publish where they go",
            f"{name}: keep {self.spare_turns:g} turns on the drum at all times, and stop the winch in "
            "software before they come off",
        ]
        return rope

    @property
    def _hub_flange(self) -> float:
        return RollerHub().interface("plug").frame.origin[2]

    def _flange(self, *, anchor: bool) -> DrumFlange:
        hole = self.rope.diameter + 1 if anchor else 0.0
        return DrumFlange(
            length=FLANGE, outside_diameter=self.drum.flange, rope_hole=hole,
            rope_at=(self.drum.barrel + hole) / 2, name=f"Winch flange, {'near' if anchor else 'far'}",
        )  # fmt: skip

    def _drum(self, assembly: Assembly, put, low: float, high: float, name: str) -> Node:
        """The tube on its two hubs, and the core between them."""
        body, hub, _ = RollerDrum(
            length=self.drum.width, tube=TUBE, outside_diameter=BARREL, inside_diameter=INSIDE
        ).build()
        body.name = f"{name} drum".capitalize()
        near = put(hub, "near_hub", low)
        tube = assembly.add(body, f"{name}_drum", tags={"load"})
        assembly.on_shaft(tube["bore"], near["plug"])
        far = put(RollerHub(), "far_hub", high, flip=True)
        assembly.on_shaft(far["plug"], tube["bore"], at=body.length, flip=True)
        plug = along_shaft(hub) - self._hub_flange
        between = body.length - 2 * plug
        if between > SHIM:
            core = TurnedSpacer(
                length=round(between, 3), bore=SPACER_BORE, outside_diameter=INSIDE - 0.05,
                material="6061-T6", name=f"{name} drum core".capitalize(),
            )  # fmt: skip
            put(core, "core", low + self._hub_flange + plug)
        return tube

    def _declare(self, assembly: Assembly, rope: Node, cord: WoundRope, name: str) -> None:
        """Tell the shaft checks about the hardest pull, all of it at one hub and then all at the other."""
        frame, (dx, dy) = assembly.locate(rope), cord.run
        pull = self.pull_at_limit_n
        x, y, z = (pull * v / math.hypot(dx, dy) for v in frame.direction((dx, dy, 0)))
        shaft = component(OUTPUT_SHAFT)
        section = hex_bar(
            shaft.get("across_flats"), corner_diameter=shaft.get("round_diameter"), bore=tap_drill("10-32")
        )
        torque = peak_torque_nm(self.gearbox)
        for hub in ("near_hub", "far_hub"):
            declare(
                assembly,
                ShaftDuty(
                    shaft=f"{name}_gearbox/output_shaft",
                    loads=(
                        PartLoad(f"{name}_{hub}", (x, y, z), -torque),
                        PartLoad(f"{name}_gearbox/base_kit", torque_nm=torque),
                    ),
                    speed_rpm=0,
                    # Three times the weight, because a failure drops it, or 1.5 times the hardest pull.
                    safety_factor=max(1.5, 3 * self.load_n / pull),
                    max_deflection_mm=1.0,  # nothing that turns is nearer than this to anything still
                    section=section,
                    material=SHAFT_MATERIAL,
                ),
            )


def plan_winch(
    *,
    mass_kg: float,
    travel: float,
    seconds: float,
    rope: tuple[str, str | None] = CORD,
    layers: int = 1,
    spare_turns: float = SPARE_TURNS,
    safety_factor: float = 3.0,
    hold_unpowered: bool = True,
    motors: Sequence[str] | None = None,
    current_limit_a: float | None = None,
) -> WinchPlan:
    """Choose a gearbox and size the drum for a load that hangs on one run of rope.

    ``travel`` is how much rope the winch draws in, in ``seconds``. ``rope`` is a catalog id and part number.
    ``layers`` is how many layers of rope the drum may hold; one keeps the pull and the position exact.
    ``safety_factor`` is the least breaking load over the weight, after the loss in a knot. ``hold_unpowered``
    puts in a brake. ``current_limit_a`` lowers the hardest pull.
    """
    if min(mass_kg, travel, seconds) <= 0 or layers < 1:
        raise ValueError("mass_kg, travel and seconds must be above zero, and layers at least 1")
    if spare_turns < 3:
        raise ValueError("keep at least 3 turns on the drum, and 8 with slippery rope: a knot alone can slip")
    cord = Rope.of(*rope)
    drum = _size_drum(cord.diameter, travel, layers, spare_turns)
    allowed = cord.working_load_n(end="knot", bend_diameter=drum.barrel, safety_factor=safety_factor)
    most = allowed.require("working load", rope[0])
    load = mass_kg * STANDARD_GRAVITY
    if load > most:
        raise ValueError(
            f"{cord.name} may carry {most:.0f} N with a knot and a safety factor of {safety_factor:g}, and "
            f"the load is {load:.0f} N: use thicker rope, two winches, or a pulley that doubles the rope"
        )
    move = Move.lift(mass_kg=mass_kg, drum_diameter=drum.diameter_at(layers), travel=travel, seconds=seconds)
    best = select_gearbox(
        move=move,
        use="climber",
        motors=motors,
        current_limit_a=current_limit_a,
        hold_unpowered=hold_unpowered,
    ).best
    plan = WinchPlan(
        rope=cord, rope_id=rope, drum=drum, gearbox=best, mass_kg=mass_kg, travel=travel, layers=layers,
        spare_turns=spare_turns, safety_factor=safety_factor,
    )  # fmt: skip
    breaks = plan.breaks_at_n.require("breaking load", rope[0])
    if plan.pull_at_limit_n > breaks:
        limit = best.current_limit_a * breaks / plan.pull_at_limit_n
        raise ValueError(
            f"a jammed winch would pull {plan.pull_at_limit_n:.0f} N and break the rope at {breaks:.0f} N: "
            f"give current_limit_a={math.floor(limit)} or less, or use thicker rope"
        )
    return plan


def _size_drum(rope: float, travel: float, layers: int, spare_turns: float) -> Drum:
    """The narrowest drum that holds everything in so many layers when it is only 80 % full."""
    flange = math.ceil(BARREL + 2 * rope * (layers + RIM))
    for turns in range(1, 400):
        drum = Drum(barrel=BARREL, flange=flange, width=turns * rope, rope=rope)
        wound = spare_turns * math.pi * drum.diameter_at(1) + travel
        room = FILL * drum.length_on(layers)
        if room >= wound and drum.width > 2 * RollerHub().length:
            return drum
    raise ValueError(f"{travel:.0f} mm of rope needs a drum over {400 * rope:.0f} mm wide: allow more layers")
