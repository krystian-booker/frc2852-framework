"""A winch: rope on a drum between two plates, turned by a MAXPlanetary.

    from frccad.generators.winch import plan_winch

    plan = plan_winch(mass_kg=55, travel=500, seconds=3)
    print(plan.text())                # gearbox, rope, turns, forces, and what nobody has checked
    plan.install(robot, near=left["bottom"], far=right["top"], to=(0, 700))

The gearbox bolts to the outside of the ``near`` plate. Its output shaft carries the drum and ends in a
bearing in the ``far`` plate. The drum is 1-1/4 in roller tube on two hex hubs, with a turned core between
them so that the rope cannot crush the tube.

Radial screws hold the hubs in the tube, and rope must never lie on their heads. So the tube goes on past the
rope at both ends, over the whole of each hub. A printed flange slides over each end. Its collar covers the
hub, and the screw heads stand in holes that the shop drills in that collar, which also keeps the flange in
its place. The rope starts through a notch in the near flange. Its knot lies in a slot in that collar.

The rope never comes off the drum completely. The turns that stay on hold it by friction, because the knot
alone is far weaker than the rope. By default the winch has a brake that holds the load with the robot off.
"""

from __future__ import annotations

import math
import re
from collections.abc import Iterator, Mapping, Sequence
from dataclasses import dataclass, replace
from fractions import Fraction
from typing import TYPE_CHECKING, Any, Literal

from frccad.calc.beams import Strength, hex_bar
from frccad.calc.loads import Carries
from frccad.calc.rope import Drum, Rope, line_pull_n
from frccad.calc.shafts import PartLoad, ShaftDuty, declare
from frccad.catalog.registry import component
from frccad.core.assembly import Assembly, Node, Ref
from frccad.core.frames import Frame
from frccad.core.interfaces import Bore, Face, Interface, Profile, Shaft
from frccad.core.part import LOD, Part
from frccad.generators.drives import (
    HEAD_ROOM,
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
from frccad.select.gearbox import (
    AFTER,
    SHAFT_MATERIAL,
    GearboxOption,
    Move,
    NoGearboxError,
    select_gearbox,
)
from frccad.units import STANDARD_GRAVITY, inch, to_inch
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
COLLAR = 4.0  # mm: wall of a flange's collar, about as high as the head of a 10-32 screw
KNOT = 5.0  # rope diameters: width of the slot that the knot lies in. An estimate
SLIP = 0.3  # mm that a printed hole is larger than what goes in it (clearance_slip_mm in team/profile.yaml)
# The two sources of generic.hmpe-rope-rules. US Sailing: a figure 8 and a water bowline do not slip in this
# rope, and a plain bowline does. RYA: a simple overhand knot can take 80 % of the strength.
KNOTS = "a figure 8 or a water bowline"
OVERHAND = 0.2
Way = Literal["ccw", "cw"]


@dataclass(eq=False, kw_only=True)
class WoundRope(BoughtPart):
    """Rope on a drum, and the run from there to the load.

    It lies on the drum along +Z from z=0. ``to`` is where the run ends, in x and y from the drum's axis, and
    ``turns`` how much is on the drum now. ``wound`` is the way that the rope goes round, seen from +Z, on its
    way from the drum's surface to the load. ``beyond`` is rope past ``to``, which is not drawn. The part does
    not follow a joint: it shows one moment.
    """

    component_id: str = CORD[0]
    part_number: str | None = CORD[1]
    drum: Drum
    turns: float
    to: tuple[float, float]
    wound: Way = "ccw"
    beyond: float = 0.0
    color: str = "#f8fafc"

    def __post_init__(self) -> None:
        if math.hypot(*self.to) <= self.drum.flange / 2:
            raise ValueError("the rope has to end outside the drum's flanges")
        if not 0 < self.turns <= self.drum.layers * self.drum.turns_per_layer:
            raise ValueError(f"{self.turns:.1f} turns of rope do not fit on this drum")

    @property
    def nominal_length(self) -> float:
        """All of the rope in mm, on the drum and off it, with nothing added for the knots."""
        drum, each = self.drum, self.drum.turns_per_layer
        wound = sum(
            math.pi * drum.diameter_at(n) * min(each, self.turns - (n - 1) * each)
            for n in range(1, self.layer + 1)
        )
        return wound + math.hypot(*self.run) + self.beyond

    @property
    def cut_to(self) -> str:
        return f"{self.nominal_length:.0f} mm ({to_inch(self.nominal_length):.1f} in)"

    @property
    def description(self) -> str:
        thick = f"{self.component.name} {self.drum.rope:g} mm"
        return self.name or f"{thick}, cut {self.cut_to} long plus the knots"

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
    """A printed disc that keeps the rope on the drum, with a collar over the end of the drum's tube.

    The disc stands on z=0, which is the side of the rope, and the collar points up. ``rope`` is the diameter
    of a rope that starts here: it gets a notch in the disc, and a slot in the collar for its knot.
    """

    bore: float = BARREL + SLIP
    printed: bool = True
    material: str = "PETG"
    rope: float = 0.0

    def build(self, lod: LOD) -> Body:
        from build123d import Box, Cylinder, Pos

        def rod(diameter: float, low: float, high: float) -> Any:
            return Pos(0, 0, (low + high) / 2) * Cylinder(diameter / 2, high - low)

        def cut(wide: float, to: float, low: float, high: float) -> Any:
            """A channel from the bore outwards along +X."""
            start = self.bore / 2 - 1
            return Pos((start + to) / 2, 0, (low + high) / 2) * Box(to - start, wide, high - low)

        body = rod(self.outside_diameter, 0, FLANGE) + rod(self.bore + 2 * COLLAR, 0, self.length)
        body -= rod(self.bore, -1, self.length + 1)
        if self.rope:
            body -= cut(self.rope + 1, self.bore / 2 + self.rope + 1, -1, FLANGE + 1)
            body -= cut(KNOT * self.rope, self.bore / 2 + COLLAR + 1, FLANGE, self.length + 1)
        return body


@dataclass(eq=False, kw_only=True)
class DrumHub(RollerHub):
    """The hub in the end of a winch's drum. Nobody can drill the drum before its threaded holes are found."""

    def guesses(self) -> list[str]:
        return ["threaded holes: not drawn; mark them from the hub itself before you drill"]

    @property
    def screws(self) -> str:
        """Which screws hold it in the drum: those of its kit, or shorter ones when those reach the shaft."""
        kit = self.component.text("tube_screws") or ""
        said = re.search(r"x (\S+) in ", kit)
        if said is None or inch(float(Fraction(said[1]))) <= self.longest_screw:
            return kit
        fits = Fraction(math.floor(to_inch(self.longest_screw) * 16), 16)
        return kit.replace(said[0], f"x {fits} in ").replace(" from its kit", "")

    @property
    def held_by(self) -> str:
        return f"{self.screws}, in each hub"

    @property
    def fitting(self) -> str:
        kit = self.component.text("tube_screws")
        short = "" if self.screws == kit else ". Those in its kit are longer and reach the shaft: buy these"
        return (
            f"{self.component.text('tube_hole_marking')}. Hold each hub with {self.screws}{short}. The maker "
            "does not say how far the holes are from the flange, so mark them from the hub"
        )

    @property
    def longest_screw(self) -> float:
        """Under the head, for a screw through the drum's tube that must not reach the shaft."""
        plug, bore = self.interface("plug").spec, self.bore_size
        assert isinstance(plug, Shaft)
        return (BARREL - INSIDE) / 2 + (plug.size - bore.size / math.cos(math.radians(30))) / 2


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
    eased_a: float | None = None  # a lower current limit at which some gearbox lifts it without that squeeze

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
        """Where the rope breaks with a good knot in it, on this drum. See ``knots``."""
        return self.rope.working_load_n(end="knot", bend_diameter=self.drum.barrel, safety_factor=1)

    @property
    def knots(self) -> str:
        """Which knots to tie, and what the wrong one does."""
        weak = self.rope.breaking_n.require("breaking load", self.rope.name) * OVERHAND
        return (
            f"tie {KNOTS}. Not a simple overhand knot: the rope may then break at {weak:.0f} N, "
            f"{weak / self.load_n:.1f} times the load. Not a plain bowline: it slips in this rope"
        )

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
    def _gentler_a(self) -> float | None:
        """The current limit at which this gearbox does not crush the drum, or None when it does not now."""
        holds = Strength.of("6061-T6").yield_strength.value
        if holds is None or self.crush_mpa <= holds:
            return None
        return math.floor(self.gearbox.current_limit_a * holds / self.crush_mpa)

    @property
    def problems(self) -> list[str]:
        """What a person should change or accept."""
        out = list(self.gearbox.warnings)
        if self.gearbox.gearbox.brake == "none":
            out.append("there is no brake, so the load comes down when the power goes off")
        holds = Strength.of("6061-T6").yield_strength.value
        if holds is not None and self._gentler_a is not None:
            out.append(
                f"the rope squeezes the drum's wall to {self.crush_mpa:.0f} MPa and 6061-T6 yields at "
                f"{holds:.0f}, so the tube may settle on its core: "
                + (
                    f"try current_limit_a={self.eased_a:g}"
                    if self.eased_a
                    else "no lower current limit helps"
                )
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
        return HEAD_ROOM + self._over_hubs + SHIM + flange_thickness()

    @property
    def _end(self) -> float:
        """Tube past the rope at each end: over the whole plug of a hub, and through the flange."""
        return RollerHub().length - self._hub_flange + FLANGE

    @property
    def _over_hubs(self) -> float:
        """The drum with both its hubs."""
        return self.drum.width + 2 * (self._end + self._hub_flange)

    def text(self) -> str:
        breaks, screws = self.breaks_at_n, line_pull_n(peak_torque_nm(self.gearbox), self.drum.barrel)
        assert breaks.value is not None
        lines = [
            f"{self.gearbox.gearbox.title}, limit {self.gearbox.current_limit_a:g} A",
            self.limit_note,
            f"load {self.load_n:.0f} N; at the current limit the winch pulls {self.pull_at_limit_n:.0f} N",
            f"{self.rope.name}, {self.rope.diameter:g} mm: with a good knot it breaks at about "
            f"{breaks.value:.0f} N, {breaks.value / self.load_n:.1f} times the load ({breaks.status.value})",
            f"knots: {self.knots}",
            f"drum {self.drum.barrel:.2f} mm, {self.drum.width:.0f} mm between {self.drum.flange:.0f} mm "
            f"flanges, for {self.layers} x {self.drum.turns_per_layer} turns",
            f"{self.turns_at(0):.1f} turns stay on ({self.wrap_deg:.0f} degrees of wrap) and "
            f"{self.turns_at(self.travel):.1f} are on when it is wound in; {self.on_drum:.0f} mm of rope",
            f"plates at least {self.gap:.1f} mm apart inside",
            f"not checked: the screws that hold the hubs in the tube. Together they carry {screws:.0f} N",
        ]  # fmt: skip
        return "\n".join([*lines, *self.problems])

    # Building

    @property
    def limit_note(self) -> str:
        """What to set in the motor controller, and why."""
        return self.gearbox.limit_note.replace(AFTER, "rope")

    def install(
        self,
        assembly: Assembly,
        *,
        near: Ref,
        far: Ref,
        to: tuple[float, float],
        beyond: float = 0.0,
        wound: Way = "ccw",
        drawn_in: float = 0.0,
        turn: float = 0.0,
        name: str = "winch",
    ) -> Node:
        """Build it between two plates that are already placed, and return the rope.

        ``near`` is the point on the **outside** face of the first plate where the shaft goes, and ``far``
        names the **inside** face of the other. ``to`` is where the rope goes, a hook or a pulley, in the x
        and y of the ``near`` face, and ``wound`` the way it goes round the drum as seen there. When ``to`` is
        a pulley, give ``beyond``: the rope from there to the load. Either way the load has to be further off
        than what the winch still draws in. ``drawn_in`` is how much of the travel is
        wound in, in the drawing. ``turn`` spins the gearbox.

        ``name`` starts the name of every part. Give each winch in one robot its own.
        """
        # Seen along the shaft, the near face's y and its sense of turning are the other way round.
        cord = WoundRope(
            component_id=self.rope_id[0], part_number=self.rope_id[1], drum=self.drum,
            turns=self.turns_at(drawn_in), to=(to[0], -to[1]), wound="cw" if wound == "ccw" else "ccw",
            beyond=beyond,
        )  # fmt: skip
        run, more = math.hypot(*cord.run), self.travel - drawn_in
        if 0 < beyond < more:
            raise ValueError(
                f"the load is {beyond:.0f} mm from the pulley and the winch still draws in {more:.0f} mm, so "
                "it would pull the load into the pulley"
            )
        if not beyond and run < more:
            raise ValueError(
                f"the rope ends {run:.0f} mm from the drum and the winch still draws in {more:.0f} mm. If a "
                "pulley is there, give beyond: the rope from the pulley to the load. If the load is there, "
                "start with it further away"
            )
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
        first = thick + HEAD_ROOM + (gap - self.gap) / 2  # where the drum starts, with its near hub

        drillable(near).drill(near.name, axis_at[0], axis_at[1], SHAFT_HOLE, reason=f"{name} shaft")
        unit = _with_shaft(self.gearbox, end - flange + bearing.width).assembly()
        unit.notes.insert(0, self.limit_note)
        box = assembly.add(unit, f"{name}_gearbox")
        mount_and_fasten(assembly, box["mount"], near, turn=turn, reason=f"{name} gearbox")

        def put(part: Part, label: str, z: float, *, flip: bool = False) -> Node:
            node = assembly.add(part, f"{name}_{label}")
            assembly.on_shaft(node["bore"], box["output"], at=z, flip=flip)
            return node

        put(hex_spacer(first), "near_spacer", 0.0)
        tube = self._drum(assembly, put, first, name)
        last = first + self._over_hubs
        put(hex_spacer(end - flange - PLAY - last), "far_spacer", last)

        x, y, _ = across.local.origin
        drillable(across).drill(across.name, x, y, bearing.housing_hole(), reason=f"{name} bearing")
        seat = put(bearing, "bearing", end - flange + bearing.width, flip=True)
        assembly.mount(seat["mount"], across)

        rope = assembly.add(cord, f"{name}_rope", tags={"retained: a knot at the drum"})
        plane = assembly.locate(near.node) @ near.frame
        barrel = assembly.locate(tube) @ tube["axis"].frame
        ax, ay, _ = barrel.inverse().direction(plane.x_axis)
        assembly.on_shaft(rope["drum"], tube["axis"], at=self._end, turn=math.degrees(math.atan2(ay, ax)))
        self._declare(assembly, rope, cord, name)
        what = "what the winch was planned for"
        declare(assembly, Carries(rope["load"], mass_kg=self.mass_kg, what=what, planned=True))
        assembly.notes += [f"{name}: {note}" for note in (*self.problems, *self._notes(cord, drawn_in))]
        return rope

    def _notes(self, cord: WoundRope, drawn_in: float) -> Iterator[str]:
        run = math.hypot(*cord.run)
        yield f"cut the rope {cord.cut_to} long, and longer by what the knots at both ends take"
        if cord.beyond:
            yield f"that is with {run:.0f} mm to the pulley, and {cord.beyond:.0f} mm from there to the load"
        else:
            yield (
                f"that is up to the point {run:.0f} mm from the drum where the drawing ends. If a pulley is "
                "there, and not the hook, add the rope from the pulley to the load"
            )
        left, place = (cord.beyond or run) - (self.travel - drawn_in), "pulley" if cord.beyond else "drum"
        yield f"with all {self.travel:.0f} mm wound in, the load is {left:.0f} mm from the {place}"
        yield f"at both ends of the rope, {self.knots}"
        yield (
            f"{DrumHub().fitting}. Drill the collar of the printed flange at the same places, so wide that "
            "the head of a screw goes through and sits on the tube. No screw may be between the flanges, "
            "because the rope lies there"
        )
        yield (
            "the rope starts through the notch in the near flange, and its knot lies in the wide slot in the "
            "collar of that flange. Turn the flange so that no hub screw is in that slot before you drill "
            "the collar"
        )
        yield (
            f"keep {self.spare_turns:g} turns on the drum at all times, and stop the winch in software "
            "before they come off"
        )

    @property
    def _hub_flange(self) -> float:
        return RollerHub().interface("plug").frame.origin[2]

    def _drum(self, assembly: Assembly, put, first: float, name: str) -> Node:
        """The tube on its two hubs, the core between them, and the two flanges. It starts at ``first``."""
        title = name.replace("_", " ").capitalize()
        body, hub, _ = RollerDrum(
            length=self._over_hubs, tube=TUBE, outside_diameter=BARREL, inside_diameter=INSIDE, hub=DrumHub
        ).build()
        body.name = f"{title} drum (drill it from its hubs)"  # its job card shows a tube without holes
        near = put(hub, "near_hub", first)
        held = f"retained: {near.item.held_by}"
        tube = assembly.add(body, f"{name}_drum", tags={"load", held})
        assembly.on_shaft(tube["bore"], near["plug"])
        far = put(DrumHub(), "far_hub", first + self._over_hubs, flip=True)
        assembly.on_shaft(far["plug"], tube["bore"], at=body.length, flip=True)
        plug = along_shaft(hub) - self._hub_flange
        core = TurnedSpacer(
            length=round(body.length - 2 * plug, 3), bore=SPACER_BORE, outside_diameter=INSIDE - 0.05,
            material="6061-T6", name=f"{title} drum core",
        )  # fmt: skip
        put(core, "core", first + along_shaft(hub))
        for end, at, rope in (("near", self._end, self.rope.diameter), ("far", body.length - self._end, 0.0)):
            flange = DrumFlange(
                length=self._end, outside_diameter=self.drum.flange, rope=rope, name=f"{title} flange, {end}"
            )
            node = assembly.add(flange, f"{name}_{end}_flange", tags={held})
            assembly.on_shaft(node["bore"], tube["axis"], at=at, flip=end == "near")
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
    puts in a brake. ``current_limit_a`` lowers the hardest pull. It is cut further when a jammed winch would
    break the rope, so read it from the result.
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
    breaks = cord.working_load_n(end="knot", bend_diameter=drum.barrel, safety_factor=1)
    best = select_gearbox(
        move=move,
        use="climber",
        motors=motors,
        current_limit_a=current_limit_a,
        hold_unpowered=hold_unpowered,
        max_output_nm=breaks.require("breaking load", rope[0]) * drum.diameter_at(1) / 2000,
    ).best
    plan = WinchPlan(
        rope=cord, rope_id=rope, drum=drum, gearbox=best, mass_kg=mass_kg, travel=travel, layers=layers,
        spare_turns=spare_turns, safety_factor=safety_factor,
    )  # fmt: skip
    if (limit := plan._gentler_a) is None:
        return plan
    try:  # another gearbox may be the best one at that limit, and squeeze harder, so plan it
        eased = plan_winch(
            mass_kg=mass_kg, travel=travel, seconds=seconds, rope=rope, layers=layers,
            spare_turns=spare_turns, safety_factor=safety_factor, hold_unpowered=hold_unpowered,
            motors=motors, current_limit_a=limit,
        )  # fmt: skip
    except NoGearboxError:
        return plan
    return replace(plan, eased_a=eased.eased_a if eased._gentler_a else limit)


def _size_drum(rope: float, travel: float, layers: int, spare_turns: float) -> Drum:
    """The narrowest drum that holds everything in so many layers when it is only 80 % full."""
    flange = math.ceil(BARREL + 2 * rope * (layers + RIM))
    for turns in range(1, 400):
        drum = Drum(barrel=BARREL, flange=flange, width=turns * rope, rope=rope)
        wound = spare_turns * math.pi * drum.diameter_at(1) + travel
        room = FILL * drum.length_on(layers)
        if room >= wound:
            return drum
    raise ValueError(f"{travel:.0f} mm of rope needs a drum over {400 * rope:.0f} mm wide: allow more layers")
