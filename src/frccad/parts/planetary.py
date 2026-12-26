"""REV MAXPlanetary: describe a gearbox, find out what is wrong with it, and get its geometry.

    arm = MaxPlanetary(motor="rev.neo-v1-1", stages=(5, 4), current_limit_a=40, use="arm")
    arm.ratio, arm.turns_same_way, arm.length.value        # 20, True, 63.5
    for problem in arm.problems():
        print(problem.severity, problem.message, "->", problem.fix)

    robot.add(arm.assembly(), "arm_gearbox")               # has mount, top, bottom, output interfaces
    print(arm.screws())

``stages`` is written **motor side first**. REV's rule is highest ratio first, except that a 2:1 always goes
nearest the motor; :func:`best_order` sorts them.

Things that surprise people:

* The four face holes are **not** evenly spaced, so a mirrored plate holds the gearbox turned 45 degrees from
  where you drew it. See ``face_points``.
* REV's torque figures are where parts *broke*. :meth:`MaxPlanetary.loads` divides them by a safety factor.
* A NEO Vortex uses its own short input stage: the gearbox is shorter, with no side holes at the motor end.
* A 2:1 cartridge turns the output backwards.
* The brake is mechanical. It has no wire and no release, and REV advises against it on arms and flywheels.
* With no cartridge, the shaft of a NEO reaches the output shaft and must be cut: see ``motor_shaft_cut_to``.

To have a gearbox chosen for you, use :func:`frccad.select.gearbox.select_gearbox`.
"""

from __future__ import annotations

import math
import re
from collections.abc import Iterator, Mapping
from dataclasses import dataclass
from enum import StrEnum
from typing import TYPE_CHECKING, Any, Literal, get_args

from frccad.catalog.registry import component
from frccad.core.assembly import Assembly, Node
from frccad.core.frames import Frame
from frccad.core.interfaces import Bore, Face, Hole, HolePattern, Interface, Profile, Shaft
from frccad.core.part import Part
from frccad.parts.bought import BoughtPart
from frccad.parts.controllers import drill_pattern, flat_sided_disc, measure, measure_or_none, tap_drill
from frccad.parts.fasteners import Screw as Fastener
from frccad.parts.motors import VORTEX, Motor, mass_of, motor
from frccad.units import gram, inch, to_inch, to_internal
from frccad.values import MissingDataError, Sourced, Status, weakest

if TYPE_CHECKING:
    from build123d.topology import Compound, Solid

    Body = Solid | Compound

KIT = "rev.maxplanetary-base-kit"
CARTRIDGE = "rev.maxplanetary-cartridge"
BRAKE = "rev.maxplanetary-brake-cartridge"
OUTPUT_STAGE = "rev.maxplanetary-output-stage"
INPUT_V1 = "rev.maxplanetary-universal-input-v1"
INPUT_V2 = "rev.maxplanetary-universal-input-v2"
VORTEX_KIT = "rev.maxplanetary-vortex-input-kit"
NEO2_KIT = "rev.maxplanetary-neo-2-input-kit"
NEO550 = "rev.neo-550"
NEO550_KIT = "rev.maxplanetary-neo-550-input-kit"
OUTPUT_SHAFT = "rev.half-inch-rounded-hex-shaft"
HARDWARE = "rev.maxplanetary-hardware"
CLAMP, TO_MOTOR = "clamp the stack together", "motor to input stage"
MAX_REDUCTIONS = 3  # REV's chart and screw list stop at three, plus the brake
SHAFT_AIR = 0.5  # mm between the motor's shaft and the screw behind the output shaft. Estimated

Use = Literal["arm", "flywheel", "elevator", "climber", "roller", "other"]
BrakePlace = Literal["none", "motor_end", "output_end"]
InputStage = Literal["v1", "v2"]
NO_BRAKE_USES = ("arm", "flywheel")  # REV: not for long lever arms, flywheels or launchers

# Other words people use, and the rule that fits each.
USE_WORDS = {
    "launcher": "flywheel", "shooter": "flywheel",
    "wrist": "arm", "pivot": "arm", "shoulder": "arm", "elbow": "arm", "four_bar": "arm", "linkage": "arm",
    "lift": "elevator", "climb": "climber", "hanger": "climber", "winch": "climber",
    "feeder": "roller", "indexer": "roller", "conveyor": "roller",
}  # fmt: skip
BRAKE_WORDS = {
    "motor": "motor_end", "motor_side": "motor_end", "input": "motor_end", "input_end": "motor_end",
    "output": "output_end", "output_side": "output_end",
    "no": "none", "off": "none",
}  # fmt: skip


class Rating(StrEnum):
    """What REV's allowed-stack chart says about a motor and a set of cartridges."""

    ALLOWED = "allowed"
    NOT_RECOMMENDED = "not_recommended"
    NOT_ALLOWED = "not_allowed"
    NO_DATA = "no_data"  # the chart does not list it. This is never a pass.


@dataclass(frozen=True, slots=True)
class Problem:
    """Something wrong, or not known, about a gearbox. ``check`` turns these into findings."""

    severity: Literal["error", "warning", "unresolved"]
    message: str
    fix: str = ""
    about: Literal["stack", "brake"] = "stack"


@dataclass(frozen=True, slots=True)
class Screw:
    """A screw needed to build the gearbox."""

    size: str  # "10-32 x 1.5 in socket head"
    quantity: int
    purpose: str
    supplied: bool  # True when it comes in one of the REV kits
    length: float | None = None  # mm, for the ones to buy

    def to_buy(self) -> BoughtScrew:
        """One of these screws as a part, for the parts list."""
        assert self.length is not None
        return BoughtScrew(length=self.length)

    def __str__(self) -> str:
        where = "" if self.supplied else ". NOT in a REV kit, so buy them"
        return f"{self.quantity} x {self.size}: {self.purpose}{where}"


@dataclass(frozen=True, slots=True)
class StageLoad:
    """Torque on one element, compared with what it can take."""

    name: str
    torque_nm: float
    breaks_at_nm: float  # REV's static test figure, or the brake's working limit
    limit_nm: float  # after the safety factor
    note: str = ""

    @property
    def utilisation(self) -> float:
        """1.0 is exactly at the limit."""
        return self.torque_nm / self.limit_nm

    @property
    def ok(self) -> bool:
        return self.torque_nm <= self.limit_nm


def _choice(name: str, word: object, choices: tuple[str, ...], also: Mapping[str, str]) -> str:
    """The choice that a word stands for. Any other word is refused, because it would switch a rule off."""
    said = re.sub(r"[\s-]+", "_", str(word).strip().lower())
    said = also.get(said, said)
    if said not in choices:
        raise ValueError(f"{name}={word!r} is not one of the choices: {', '.join(map(repr, choices))}")
    return said


def ratios_sold() -> tuple[int, ...]:
    """The cartridge ratios REV sells, smallest first."""
    return tuple(sorted(int(o["ratio"]) for o in component(CARTRIDGE).record.options))


def best_order(*ratios: int) -> tuple[int, ...]:
    """Cartridges in REV's order, motor side first: any 2:1, then the highest ratio down to the lowest."""
    return tuple(sorted(ratios, key=lambda r: (r != 2, -r)))


@dataclass(frozen=True, kw_only=True)
class MaxPlanetary:
    """One MAXPlanetary gearbox with its motor.

    ``stages``: cartridge ratios, motor side first. ``()`` gives 1:1.
    ``brake``: adds the mechanical brake cartridge at the motor end (longest brake life) or the output end.
    ``output_shaft``: length in mm of a REV shaft fitted to the output. Leave it out to plug in your own.
    ``current_limit_a``: the limit set in the motor controller. The torque check needs it.
    ``use``: what the gearbox moves. The brake and support rules need it. Common words such as "launcher" or
    "wrist" are read as the choice with the same rules; an unknown word is refused.
    ``load_torque_nm``: the largest torque the load puts on the output when standing still, 0 or more.
    ``universal_input``: which universal stage holds a NEO. ``"v1"`` is in the base kit; ``"v2"`` is stronger.
    ``motor_shaft_cut_to``: length in mm, from the motor's face, that a NEO's shaft is cut to. A gearbox with
    no cartridge needs it; :meth:`problems` gives the length.
    ``vortex_spacer``: fits spacer REV-21-3249 behind a Vortex input stage. Kits with a shallow coupler need
    it, and it makes the gearbox 1 mm longer.
    ``motor_turn``: how far the motor is turned about the shaft, from :meth:`motor_turns`. It sets where the
    wires come out. By default the motor lies as flat as it can.
    ``controller``: for a Vortex, ``rev.spark-flex`` or ``rev.vortex-solo-adapter``.
    """

    motor: str
    stages: tuple[int, ...]
    brake: BrakePlace = "none"
    output_shaft: float | None = None
    current_limit_a: float | None = None
    use: Use | None = None
    load_torque_nm: float | None = None
    universal_input: InputStage | None = None
    motor_turn: float | None = None
    controller: str = "rev.spark-flex"
    motor_shaft_cut_to: float | None = None
    vortex_spacer: bool = False

    def __post_init__(self) -> None:
        if component(self.motor).category != "motor":
            raise ValueError(f"{self.motor} is not a motor")
        self._read_words()
        sold = ratios_sold()
        for s in self.stages:
            if s not in sold:
                raise ValueError(f"REV sells no {s}:1 cartridge; choose from {', '.join(map(str, sold))}")
        object.__setattr__(self, "stages", tuple(int(s) for s in self.stages))
        if len(self.stages) > MAX_REDUCTIONS:
            raise ValueError(
                f"at most {MAX_REDUCTIONS} reductions fit; add a belt or chain stage after the gearbox"
            )
        if self.universal_input and self.motor == VORTEX:
            raise ValueError("a NEO Vortex uses its own input stage, so leave universal_input out")
        if self.output_shaft is not None:
            _shaft_option(self.output_shaft)
        if self.current_limit_a is not None and not 0 < self.current_limit_a < math.inf:
            raise ValueError(f"current_limit_a={self.current_limit_a} must be more than zero amps")
        if self.load_torque_nm is not None and not 0 <= self.load_torque_nm < math.inf:
            raise ValueError(
                f"load_torque_nm={self.load_torque_nm} must be zero or more: give its size, not its direction"
            )
        if self.vortex_spacer and self.motor != VORTEX:
            raise ValueError("vortex_spacer is for a NEO Vortex only")
        if self.motor_shaft_cut_to is not None:
            if self.motor in (VORTEX, NEO550):
                raise ValueError(
                    f"{component(self.motor).name} needs no cut shaft: leave motor_shaft_cut_to out"
                )
            self._motor()  # refuses a length that this shaft cannot be cut to

    def _read_words(self) -> None:
        """Replace each word by the choice it stands for."""
        object.__setattr__(self, "brake", _choice("brake", self.brake, get_args(BrakePlace), BRAKE_WORDS))
        if self.use is not None:
            object.__setattr__(self, "use", _choice("use", self.use, get_args(Use), USE_WORDS))
        if self.universal_input is not None:
            stage = _choice("universal_input", self.universal_input, get_args(InputStage), {})
            object.__setattr__(self, "universal_input", stage)

    # Ratio and direction ----------------------------------------------------------------------------

    @property
    def ratio(self) -> int:
        """Motor turns for each output turn. Exact, because every cartridge is a whole number."""
        return math.prod(self.stages)

    @property
    def turns_same_way(self) -> bool:
        """False when the output turns opposite to the motor, seen from one side."""
        return sum(bool(_cartridge(s)["reverses_direction"]) for s in self.stages) % 2 == 0

    @property
    def stack(self) -> tuple[int | str, ...]:
        """Everything between the input and output stages, motor side first, with ``"brake"`` in its place."""
        if self.brake == "motor_end":
            return ("brake", *self.stages)
        return (*self.stages, "brake") if self.brake == "output_end" else self.stages

    @property
    def cartridges(self) -> int:
        """Cartridges in the stack, counting the brake."""
        return len(self.stack)

    @property
    def title(self) -> str:
        stack = " + ".join("brake" if s == "brake" else f"{s}:1" for s in self.stack) or "no cartridge"
        return f"MAXPlanetary {self.ratio}:1 ({stack}) on {component(self.motor).name}"

    # What it is made of -----------------------------------------------------------------------------

    @property
    def input_stage(self) -> str:
        """Catalog id of the input stage that holds the motor."""
        if self.motor == VORTEX:
            return VORTEX_KIT
        if self.universal_input:
            return INPUT_V2 if self.universal_input == "v2" else INPUT_V1
        return INPUT_V2 if self.motor == "rev.neo-2-0" else INPUT_V1

    @property
    def input_kits(self) -> tuple[str, ...]:
        """Kits to buy as well as the base kit."""
        if self.motor == VORTEX:
            return (VORTEX_KIT,)
        if self.motor == "rev.neo-2-0":
            return (NEO2_KIT,)
        out = (INPUT_V2,) if self.input_stage == INPUT_V2 else ()
        return (*out, NEO550_KIT) if self.motor == NEO550 else out

    @property
    def input_length(self) -> Sourced:
        """How much length the input stage adds. The Vortex stage is far shorter than the universal ones."""
        name = "input_stage_length" if self.motor == VORTEX else "length"
        return component(self.input_stage).value(name)

    @property
    def _stack_length(self) -> Sourced:
        """From the back of the input stage to the output face, without the shaft."""
        ahead, pitch = component(OUTPUT_STAGE).value("body_length"), component(CARTRIDGE).value("stack_pitch")
        values = (ahead, pitch, self.input_length)
        if any(v.value is None for v in values):
            return Sourced.unknown(f"the length of {self.input_stage} is not in the catalog")
        total = ahead.require("") + self.cartridges * pitch.require("") + self.input_length.require("")
        return Sourced(
            total, max(Status.CALCULATED, weakest(*values), key=lambda s: s.rank),
            note="output stage + cartridges + input stage",
        )  # fmt: skip

    @property
    def spacer(self) -> float:
        """Thickness of the plate between motor and input stage: a NEO 550 has one, and some Vortexes do."""
        kit = NEO550_KIT if self.motor == NEO550 else VORTEX_KIT if self.vortex_spacer else ""
        return component(kit).get("motor_spacer_thickness") if kit else 0.0

    @property
    def length(self) -> Sourced:
        """From the motor's face to the output face, without the shaft. It counts the spacer, if any."""
        stack = self._stack_length
        if stack.value is None or not self.spacer:
            return stack
        return Sourced(stack.value + self.spacer, stack.status, note=f"{stack.note} + spacer")

    @property
    def overall_length(self) -> Sourced:
        """From the back of the motor to the output face, without the shaft."""
        if self.length.value is None:
            return self.length
        behind = component(self.motor).value("docked_length" if self.motor == VORTEX else "body_length")
        if behind.value is None:
            return Sourced.unknown(f"the length of {self.motor} is not in the catalog")
        status = weakest(self.length, behind)
        return Sourced(self.length.value + behind.value, status, note="gearbox + motor")

    def mass(self, *, with_motor: bool = True) -> Sourced:
        """Mass as built. It is an estimate for a Vortex or NEO 2.0, and slightly high.

        REV gives the base kit's mass with its own input stage, and no mass for that stage alone. When another
        input stage takes its place the kit still counts both.
        """
        parts: list[Part | Assembly] = [
            PlanetaryBase(cartridges=self.cartridges, stage=self.input_stage, length=0.0),
            *(_cartridge_part(s) for s in self.stack),
            *(PlanetaryInput(component_id=k, stage=self.input_stage, length=0.0) for k in self.input_kits),
            *(s.to_buy() for s in self.screws() if not s.supplied for _ in range(s.quantity)),
        ]
        if self.output_shaft is not None:
            parts.append(_shaft_part(self.output_shaft))
        if with_motor:
            parts.append(self._motor())
        masses = [mass_of(p) for p in parts]
        if missing := [m.note for m in masses if not m.known]:
            return Sourced.unknown("; ".join(missing))
        return Sourced(sum(m.value or 0.0 for m in masses), weakest(*masses), note="sum of its parts")

    def _motor(self) -> Part | Assembly:
        if self.motor != VORTEX:
            return Motor(
                component_id=self.motor, current_limit_a=self.current_limit_a,
                shaft_cut_to=self.motor_shaft_cut_to,
            )  # fmt: skip
        # The input kit's own coupler takes the place of a Vortex shaft.
        return motor(VORTEX, current_limit_a=self.current_limit_a, shaft=None, controller=self.controller)

    def screws(self) -> tuple[Screw, ...]:
        """Every screw needed to assemble it. Mounting screws depend on your plate, so they are not here."""
        row = component(HARDWARE).option(cartridges_including_brake=self.cartridges)
        length = inch(row["screw_length_in"])
        out = [Screw(row["screw"], row["quantity"], CLAMP, bool(row["in_base_kit"]), length)]
        if self.motor == VORTEX:
            text = component(VORTEX_KIT).text("mounting_screw") or "see REV's guide"
            out.append(
                Screw(text.removeprefix("four "), 4, "input stage to SPARK Flex or Solo Adapter", True)
            )
            out.append(Screw("shaft end screw REV-21-2805", 1, "coupler to the Vortex, from its back", True))
        elif self.motor == NEO550:
            size = component(NEO550_KIT).text("motor_screw") or "M3 socket head"
            out.append(Screw(size, 2, TO_MOTOR, True))
        else:
            length = component(HARDWARE).get("motor_screw_length")
            size = f"10-32 x {to_inch(length):g} in socket head"
            out.append(Screw(size, 2, TO_MOTOR, False, length))
        out.append(
            Screw("10-32 x 0.5 in button head", 1, "hold the output shaft from behind; fit it FIRST", True)
        )
        return tuple(out)

    def build_notes(self) -> tuple[str, ...]:
        """What the person assembling it must know, in order."""
        out = []
        if self.motor_shaft_cut_to is not None or self._shaft_too_long():
            cut = self.motor_shaft_cut_to or math.floor(self._shaft_room())
            out.append(
                f"FIRST cut the motor's shaft to {cut:g} mm, measured from the motor's mounting face. Keep "
                "chips out of the motor. A longer shaft hits the output shaft's screw and ruins the motor."
            )
        out.append("Fit the output shaft and its screw before stacking anything: it cannot be reached later.")
        if self.cartridges:
            order = ", then ".join("the brake" if s == "brake" else f"{s}:1" for s in self.stack)
            out.append(f"From the motor: {order}.")
        out.append("Close every gap between stages by hand before tightening the two long screws.")
        if self.vortex_spacer:
            out.append(
                f"Put the {self.spacer:g} mm spacer REV-21-3249 between the controller and the input stage. "
                "Newer kits include it; for others print REV's STL file, in a rigid plastic."
            )
        elif self.motor == VORTEX:
            thick = component(VORTEX_KIT).get("motor_spacer_thickness")
            out.append(
                "Kits sold after November 2024 may leave a gap at the input stage. If yours does, fit spacer "
                f"REV-21-3249. The gearbox is then {thick:g} mm longer, so pass vortex_spacer=True."
            )
        if self.motor == NEO550:
            out.append("Press the shaft adapter on straight with an arbor press or vice.")
        out.append(
            "Hold the far end of the output shaft in a bearing: REV warns that a sideways load on an "
            "unsupported shaft lowers the torque the gearbox can take."
        )
        if self.brake != "none":
            out.append("Seat the coupler fully in the brake: teams report binding when it is not.")
        return tuple(out)

    # Is it allowed? ---------------------------------------------------------------------------------

    def rating(self) -> tuple[Rating, str]:
        """REV's chart entry for this stack and motor, and the reason in words."""
        return self._rate(self.stages)

    def _rate(self, stages: tuple[int, ...]) -> tuple[Rating, str]:
        if not stages:
            return Rating.NO_DATA, "REV's chart starts at one cartridge"
        column = "neo_550" if self.motor == NEO550 else "neo_and_vortex"
        colours = {tuple(o["stages_motor_side_first"]): o[column] for o in _chart()}
        name = "-".join(map(str, stages))
        if stages not in colours:
            if 2 in stages:
                return Rating.NO_DATA, "REV has not published a chart for stacks with a 2:1 cartridge"
            for other, colour in colours.items():
                milder = len(other) == len(stages) and all(a <= b for a, b in zip(other, stages, strict=True))
                if colour == "red" and milder:
                    known = "-".join(map(str, other))
                    return Rating.NOT_ALLOWED, (
                        f"REV does not allow a {known} stack on this motor, and {name} loads its gears more"
                    )
            return Rating.NO_DATA, f"REV's chart has no {name} stack in this order"
        said = {
            "green": (Rating.ALLOWED, "allows"),
            "yellow": (Rating.NOT_RECOMMENDED, "says it works but does not recommend"),
            "red": (Rating.NOT_ALLOWED, "does not allow"),
        }
        rating, verb = said[colours[stages]]
        return rating, f"REV {verb} a {name} stack on this motor, at the default SPARK current limit"

    def problems(self) -> tuple[Problem, ...]:
        """Everything wrong with the choice of parts. Torque is separate: see :meth:`loads`."""
        return (*self._stack_problems(), *self._shaft_problems(), *self._brake_problems())

    def _stack_problems(self) -> Iterator[Problem]:
        if not self.stages:
            return
        want = best_order(*self.stages)
        rating, why = self._rate(want)
        if rating is Rating.NOT_ALLOWED:
            again = "" if self.stages == want else ". No other order of these cartridges is allowed either"
            yield Problem("error", why + again, "use a lower ratio here, then a belt or chain")
            return
        if self.stages != want:
            yield Problem(
                "error",
                f"cartridges are in the wrong order: {_arrow(self.stages)} from the motor",
                f"use stages={want}. The highest ratio goes nearest the motor, but a 2:1 goes before it",
            )
        if rating is Rating.NOT_RECOMMENDED:
            yield Problem("warning", why, "use another stack with a similar ratio")
        elif rating is Rating.NO_DATA:
            yield Problem("unresolved", why, "use a stack that is on REV's chart")

    def _shaft_problems(self) -> Iterator[Problem]:
        if self._shaft_too_long():
            yield Problem(
                "error",
                f"the motor's shaft is {self._shaft_length():g} mm long and hits the screw behind the output "
                f"shaft; it must be cut shorter, to {self._shaft_room():.1f} mm or less from its face",
                f"pass motor_shaft_cut_to={math.floor(self._shaft_room())} and cut the shaft to that length, "
                "or use a cartridge",
            )
        elif self.motor_shaft_cut_to is not None and self._shaft_length() < (least := self._shaft_needed()):
            yield Problem(
                "error",
                f"a motor shaft cut to {self._shaft_length():g} mm does not fill its coupler, which needs "
                f"{least:.1f} mm from the motor's face",
                f"pass motor_shaft_cut_to={math.ceil(least)} or more",
            )

    def _brake_problems(self) -> Iterator[Problem]:
        if self.brake == "none":
            return
        if self.use in NO_BRAKE_USES:
            what = "an arm" if self.use == "arm" else f"a {self.use}"
            yield Problem(
                "error",
                f"REV does not recommend the brake cartridge for {what}: its inertia overloads it",
                'set brake="none" and hold the load another way, such as springs or a hard stop',
                "brake",
            )
        elif self.use in (None, "other"):
            said = "use is not given" if self.use is None else 'use="other" does not say which this is'
            yield Problem(
                "unresolved",
                f"the brake suits climbers and elevators but not arms or flywheels, and {said}",
                'say what it moves, such as use="climber"',
                "brake",
            )

    # The motor's shaft ------------------------------------------------------------------------------

    def _shaft_length(self) -> float:
        """From the motor's face to the tip of its shaft."""
        shaft = self._motor().interface("output").spec
        assert isinstance(shaft, Shaft)
        return shaft.length

    def _shaft_room(self) -> float:
        """The longest motor shaft, from its face, that clears the screw behind the output shaft."""
        seat = component(OUTPUT_STAGE).get("retaining_screw_seat_depth")
        head = Fastener(length=inch(0.5), head="button").head_height
        return self.length.require("length", self.input_stage) - seat - head - SHAFT_AIR

    def _shaft_too_long(self) -> bool:
        # A Vortex has no shaft of its own here: its input kit brings a coupler of the right length.
        return self.motor != VORTEX and self._shaft_length() > self._shaft_room()

    def _shaft_needed(self) -> float:
        """The shortest motor shaft that fills its coupler, which is pushed right up to the motor's pilot."""
        number = "REV-21-2138" if self.motor == "rev.neo-2-0" else "REV-21-2108"
        grip = component("rev.maxplanetary-input-coupler").option(part_number=number)["bore_length_mm"]
        return component(self.motor).get("pilot_height") + self.spacer + grip

    # Torque -----------------------------------------------------------------------------------------

    def loads(self, motor_torque_nm: float, *, safety_factor: float) -> tuple[StageLoad, ...]:
        """Torque at each element when the motor gives ``motor_torque_nm``, taking no credit for friction.

        REV's figures are static loads at which a stage broke, or the highest load tested when none did. They
        are divided by ``safety_factor``. No source gives a factor, so it must be chosen and shown; shock and
        side load both lower what the parts can take. The brake's figure is already a working limit.
        """
        if safety_factor < 1:
            raise ValueError("a safety factor below 1 allows loads past the point where parts broke")
        out, torque = [], motor_torque_nm
        for i, stage in enumerate(self.stack, 1):
            if isinstance(stage, str):
                working = component(BRAKE).get("working_output_torque")
                out.append(StageLoad(f"{i}: brake", torque, working, working, "REV's working limit"))
                continue
            torque *= stage
            row = _cartridge(stage)
            broke = float(row["static_ultimate_output_torque_nm"])
            out.append(
                StageLoad(f"{i}: {stage}:1", torque, broke, broke / safety_factor, row.get("note", ""))
            )
        socket = component(OUTPUT_STAGE).get("static_failure_torque")
        out.append(StageLoad("output hex socket", torque, socket, socket / safety_factor))
        return tuple(out)

    def motor_torque_limit(self, *, safety_factor: float) -> float:
        """The most motor torque that keeps every element within its limit."""
        return min(s.limit_nm / s.torque_nm for s in self.loads(1.0, safety_factor=safety_factor))

    # Holding a load ---------------------------------------------------------------------------------

    @property
    def ratio_after_brake(self) -> int:
        """Reduction between the brake and the output."""
        return self.ratio if self.brake == "motor_end" else 1

    def brake_torque(self, load_torque_nm: float) -> float:
        """What the brake feels when the load turns the output with this torque. Losses are ignored."""
        if self.brake == "none":
            raise ValueError(f"{self.title} has no brake cartridge")
        return load_torque_nm / self.ratio_after_brake

    def holding_limit(self, *, safety_factor: float) -> float:
        """The most load torque the brake and gears hold with the power off: 0 without a brake.

        Every stage between the brake and the output carries the load too, so each one is counted. The output
        shaft is NOT, though it is often the weakest part: the check ``power.planetary-brake`` adds it. REV
        publishes no back-drive torque, so without a brake no holding is claimed.
        """
        if self.brake == "none":
            return 0.0
        rows = self.loads(1.0, safety_factor=safety_factor)
        start = 0 if self.brake == "motor_end" else len(self.stages)
        return min(s.limit_nm / (s.torque_nm / self.ratio) for s in rows[start:])

    def release_torque(self, load_torque_nm: float) -> float:
        """Motor torque needed to unlock the brake under this load, even to let it down."""
        share = component(BRAKE).get("unlock_torque_fraction_of_load")
        before = self.ratio // self.ratio_after_brake
        return share * self.brake_torque(load_torque_nm) / before

    # Mounting ---------------------------------------------------------------------------------------

    @property
    def face_points(self) -> tuple[tuple[float, float], ...]:
        """The four 10-32 face holes at (x, y), **looking at the output face** with the ears left and right.

        Drill a plate from the output side with these numbers. A plate made as the mirror image takes the
        gearbox only when that is turned 45 degrees, which moves the side holes and the wires.
        """
        return _points(OUTPUT_STAGE, "face_mount")

    def motor_turns(self) -> tuple[float, ...]:
        """The angles at which the motor's holes meet the input stage's, nearest to zero first.

        Degrees counter-clockwise looking at the output face, for ``motor_turn``. The wires turn with it.
        """
        stage = _stage_motor_holes(self.input_stage, self.motor)
        spec = _motor_interface(self.motor, "mount").spec
        assert isinstance(spec, HolePattern)
        angles = [math.degrees(math.atan2(y, x)) for x, y in spec.points]
        found: set[float] = set()
        for a in angles:
            turn = stage[0] - a
            rotated = [a + turn for a in angles]
            if all(any(_same_angle(s, r) for r in rotated) for s in stage):
                found.add(round(180 - (180 - turn) % 360, 1) + 0.0)  # above -180, up to 180
        if not found:
            raise ValueError(f"no way to turn {self.motor} lines its holes up with {self.input_stage}")
        return tuple(sorted(found, key=lambda t: (abs(t), -t)))

    def assembly(self, name: str | None = None) -> PlanetaryGearbox:
        """The whole gearbox with its motor, as parts you can place, check and order."""
        return PlanetaryGearbox(self, name or self.title.replace("/", "-"))


# Reading the catalog --------------------------------------------------------------------------------


def _chart() -> list[dict[str, Any]]:
    return component(KIT).record.options


def _cartridge(ratio: int) -> dict[str, Any]:
    return component(CARTRIDGE).option(ratio=ratio)


def _arrow(stages: tuple[int, ...]) -> str:
    return " then ".join(f"{s}:1" for s in stages)


def _points(component_id: str, interface: str) -> tuple[tuple[float, float], ...]:
    c = component(component_id)
    record = next((i for i in c.record.interfaces if i.name == interface), None)
    if record is None or "hole_xy" not in record.values:
        raise MissingDataError(f"{interface}.hole_xy", component_id)
    v = record.values["hole_xy"]
    assert isinstance(v.value, list)
    return tuple((to_internal(x, v.unit), to_internal(y, v.unit)) for x, y in v.value)


def _same_angle(a: float, b: float, tol: float = 0.5) -> bool:
    return abs((a - b + 180) % 360 - 180) < tol


def _motor_interface(motor_id: str, name: str) -> Interface:
    return motor(motor_id, shaft=None).interface(name)


def _stage_motor_holes(stage: str, motor_id: str) -> list[float]:
    """Angles of the input stage's motor holes, looking at the output face.

    The catalog gives ``clocking`` from the width axis without saying which way. Both input stages put these
    holes on the diagonal *away* from the two long assembly screws, whose positions are known, so the sign is
    the opposite of theirs.
    """
    names = {
        (INPUT_V1, False): "neo_mount", (INPUT_V1, True): "550_mount",
        (INPUT_V2, False): "motor_2in", (INPUT_V2, True): "motor_550",
        (VORTEX_KIT, False): "motor_mount",
    }  # fmt: skip
    name = names[stage, motor_id == NEO550]
    c = component(stage)
    record = next((i for i in c.record.interfaces if i.name == name), None)
    if record is None or record.count is None:
        raise MissingDataError(f"interface {name!r} with its hole count", stage)
    clocking = measure(c, name, "clocking")
    screw_x, screw_y = _points(OUTPUT_STAGE, "assembly_screws")[0]
    first = -math.copysign(clocking, screw_x * screw_y)
    return [first + 360 * i / record.count for i in range(record.count)]


def _shaft_option(length: float) -> dict[str, Any]:
    """The REV pre-tapped shaft of this length. The 36 in one has no thread for the screw that holds it."""
    options = [o for o in component(OUTPUT_SHAFT).record.options if o["ends"].startswith("10-32 tapped")]
    for o in options:
        if abs(inch(o["length_in"]) - length) < 0.05:
            return o
    sizes = ", ".join(f"{o['length_in']:g}" for o in options)
    raise ValueError(
        f"REV sells no tapped shaft {to_inch(length):.2f} in long; it has {sizes} in. For another length "
        "leave output_shaft out and join your own HexShaft, tapped 10-32, to the gearbox's output"
    )


# Geometry -------------------------------------------------------------------------------------------
#
# Every part uses the gearbox's own frame: the output face is z=0 and faces +Z, X runs along the width towards
# the screw ears, and Y is up. The motor is at the far end, below z=0.


def _housing(thickness: float, *, ear: float | None = None, drilled: bool = True) -> Any:
    """The outline all stages share, from z=0 down: a square, plus an ear round each long screw.

    ``ear`` is the thickness of the ears when they are thinner than the stage. ``drilled`` adds clearance
    holes for the long screws.
    """
    from build123d import Box, Cylinder, Pos

    height, width = component(CARTRIDGE).get("height"), component(CARTRIDGE).get("width")
    ear = ear or thickness
    screws = _points(OUTPUT_STAGE, "assembly_screws")
    body: Any = Pos(0, 0, -thickness / 2) * Box(height, height, thickness)
    for x, y in screws:
        reach = width / 2 - abs(x)
        inner = height / 4
        side = Box(width / 2 - inner, 2 * reach, ear)
        body += Pos(math.copysign((width / 2 + inner) / 2, x), y, -ear / 2) * side
    if not drilled:
        return body
    return body - [Pos(x, y, 0) * Cylinder(_clearance_10() / 2, 3 * thickness) for x, y in screws]


def _clearance_10() -> float:
    table = component("generic.thread-and-hole-table-inch")
    return inch(table.option(thread="10-32")["clearance_shop_close_in"])


def _side_rows(stage: str) -> dict[str, tuple[float, ...]]:
    """Distance across the gearbox of an input stage's side holes, for ``top`` and ``bottom``.

    The Vortex stage has none. The V2 stage has two on each side, and the two sides differ.
    """
    if stage == VORTEX_KIT:
        return {"top": (), "bottom": ()}
    if stage == INPUT_V1:
        kit = component(KIT)
        pitch = measure(kit, "side_mount_input_stage", "pitch")
        return dict.fromkeys(("top", "bottom"), (-pitch, 0.0, pitch))
    c = component(stage)
    out = {}
    for side in ("top", "bottom"):
        record = next((i for i in c.record.interfaces if i.name == "side_mount"), None)
        value = record.values.get(f"{side}_x") if record else None
        if value is None or not isinstance(value.value, list):
            raise MissingDataError(f"side_mount.{side}_x", stage)
        out[side] = tuple(to_internal(x, value.unit) for x in value.value)
    return out


@dataclass(eq=False, kw_only=True)
class PlanetaryBase(BoughtPart):
    """The base kit as built: the output stage, and the V1 input stage when the gearbox uses it.

    Both are one part because they are bought as one kit. ``stage`` is the input stage in use, ``cartridges``
    how many cartridges lie between, and ``length`` the whole gearbox. ``motor`` adds the ``input`` interface,
    the bore of the kit's coupler that takes that motor's shaft.
    """

    component_id: str = KIT
    cartridges: int
    stage: str
    length: float
    motor: str = ""
    color: str = "#475569"

    @property
    def _own_input(self) -> bool:
        return self.stage == INPUT_V1

    def interfaces(self) -> Mapping[str, Interface]:
        half = component(CARTRIDGE).get("height") / 2
        socket = component(OUTPUT_STAGE).get("socket_depth")
        flats = component(OUTPUT_STAGE).get("socket_across_flats")
        setback = measure(self.component, "side_mount_output_stage", "setback_from_output_face")
        deep = measure_or_none(component(OUTPUT_STAGE), "face_mount", "max_screw_depth")
        shallow = "" if deep else "; hole depth is not in the catalog, so measure it before choosing screws"
        face = Hole(tap_drill("10-32"), deep, "10-32")
        note = "four uneven holes: a mirrored plate holds the gearbox 45 degrees off" + shallow
        out = {
            "mount": Interface("mount", Frame.identity(), HolePattern(_face(), face), note),
            "output": Interface(
                "output", Frame.at(z=-socket), Bore(Profile.HEX, flats, socket, drives=True),
                "starts at the bottom of the socket, so a shaft joined at=0 is fully seated. A screw from "
                'behind holds the shaft: write contact="thread" on the join to say it is fitted',
            ),
        }  # fmt: skip
        out["stack_screws"] = Interface(
            "stack_screws", Frame.looking((0, 0, -component(OUTPUT_STAGE).get("body_length")), "-Z", "+X"),
            HolePattern(
                tuple((x, -y) for x, y in _points(OUTPUT_STAGE, "assembly_screws")),
                Hole(
                    tap_drill("10-32"),
                    measure(component(OUTPUT_STAGE), "assembly_screws", "max_screw_depth"),
                    "10-32",
                ),
            ),
            "for the two long screws that clamp the stack, in the back of the output stage",
        )  # fmt: skip
        if self.motor:
            out["input"] = self._coupler()
        for side, way in (("top", 1), ("bottom", -1)):
            frame = Frame.looking((0, way * half, -setback), (0, way, 0), "+Z")
            out[side] = Interface(
                side, frame, self._side(side), "frame sits at the middle hole nearest the output"
            )
        return out

    def _coupler(self) -> Interface:
        """Where the motor's shaft goes in. REV makes a coupler or adapter for each motor's own shaft."""
        shaft = _motor_interface(self.motor, "output").spec
        assert isinstance(shaft, Shaft)
        gap = component(NEO550_KIT).get("motor_spacer_thickness") if self.motor == NEO550 else 0.0
        # It ends where the output shaft begins, however long the motor's shaft is.
        reach = min(shaft.length - gap, self.length - component(OUTPUT_STAGE).get("socket_depth"))
        bore = Bore(shaft.profile, shaft.size, reach, drives=True, standard=shaft.standard)
        return Interface(
            "input", Frame.at(z=-self.length), bore, "drawn as long as the shaft; the real coupler is shorter"
        )

    def _side(self, side: str) -> HolePattern:
        """Side holes at (along, across): X points at the output, and Y follows from the outward Z."""
        kit = self.component
        pitch = measure(kit, "side_mount_output_stage", "pitch")
        setback = measure(kit, "side_mount_output_stage", "setback_from_output_face")
        points = [(0.0, y) for y in (-pitch, 0.0, pitch)]
        # REV's drawing gives this distance between the rows: the input row is one setback from the motor.
        apart = self.length - 2 * setback
        across = 1 if side == "top" else -1
        points += [(-apart, across * x) for x in sorted(_side_rows(self.stage)[side])]
        deep = measure_or_none(component(OUTPUT_STAGE), "side_mount", "max_screw_depth")
        return HolePattern(tuple(points), Hole(tap_drill("10-32"), deep, "10-32"))

    def guesses(self) -> list[str]:
        out = []
        for name, what in (("face_mount", "face"), ("side_mount", "side")):
            if measure_or_none(component(OUTPUT_STAGE), name, "max_screw_depth") is None:
                out.append(f"depth of the {what} mounting holes is not in the catalog")
        return out

    def mass(self) -> Sourced:
        whole = self.component.value("mass_without_shaft_or_cartridges")
        if self._own_input or whole.value is None:
            return whole
        coupler = component("rev.maxplanetary-input-coupler").option(part_number="REV-21-2108")
        return Sourced.estimated(
            whole.value - gram(coupler["mass_g"]),
            "base kit less its unused coupler. It still counts the unused V1 input stage, whose mass REV "
            "does not give, so it is a little high",
        )

    def model(self) -> Body:
        from build123d import Cylinder, Pos, RegularPolygon, extrude

        stage = component(OUTPUT_STAGE)
        thick, socket = stage.get("body_length"), stage.get("socket_depth")
        body = _housing(thick, drilled=False)
        reach = component(CARTRIDGE).get("width") / 2 - abs(_points(OUTPUT_STAGE, "assembly_screws")[0][0])
        for x, y in _face():  # two of the holes are on the edge of the square, so each gets a boss
            body += Pos(x, y, -thick / 2) * Cylinder(reach, thick)
        section = RegularPolygon(stage.get("socket_across_flats") / 2, 6, major_radius=False, rotation=30)
        body -= Pos(0, 0, -socket) * extrude(section, 2 * socket)
        body -= Cylinder(_clearance_10() / 2, 3 * thick)
        if self._own_input:
            body += Pos(0, 0, self._input_length() - self.length) * _input_body(
                INPUT_V1, self._input_length()
            )
        for name in ("mount", "top", "bottom", "stack_screws"):
            i = self.interface(name)
            spec = i.spec
            assert isinstance(spec, HolePattern)
            if name in ("top", "bottom") and not self._own_input:
                # The other row belongs to a separate input stage part, which drills its own.
                spec = HolePattern(spec.points[:3], spec.hole)
            body = drill_pattern(body, spec, i.frame, 2 * spec.hole.diameter)
        return body

    def _input_length(self) -> float:
        return component(INPUT_V1).get("length")


def _face() -> tuple[tuple[float, float], ...]:
    return _points(OUTPUT_STAGE, "face_mount")


def _motor_screw_points(stage: str) -> list[tuple[float, float]]:
    """Where the two 10-32 screws that hold a NEO go through a universal input stage."""
    name = "neo_mount" if stage == INPUT_V1 else "motor_2in"
    r = measure(component(stage), name, "diameter") / 2
    angles = [math.radians(a) for a in _stage_motor_holes(stage, "rev.neo-v1-1")]
    return [(r * math.cos(a), r * math.sin(a)) for a in angles]


def _input_body(stage: str, thick: float) -> Any:
    """An input stage from z=0 down to the motor's face. The couplings inside are not drawn."""
    from build123d import Cylinder, Pos

    c = component(stage)
    bore = measure_or_none(c, "pilot", "diameter")
    if bore is None:
        raise MissingDataError("pilot.diameter", stage)
    ear, pocket = c.get("screw_ear_thickness"), Cylinder(c.get("screw_pocket_diameter") / 2, 2 * thick)
    body = _housing(thick, ear=ear) - Cylinder(bore / 2, 3 * thick)
    body -= [Pos(x, y, -ear - thick) * pocket for x, y in _points(OUTPUT_STAGE, "assembly_screws")]
    if stage != VORTEX_KIT:
        for x, y in _motor_screw_points(stage):
            body -= Pos(x, y, c.get("motor_tab_thickness")) * pocket
            body -= Pos(x, y, 0) * Cylinder(_clearance_10() / 2, 3 * thick)
    return body


@dataclass(eq=False, kw_only=True)
class PlanetaryInput(BoughtPart):
    """A separately bought input stage. z=0 is the side that meets the first cartridge.

    ``spacer`` is the thickness of the plate behind a Vortex stage, or 0 for none. It turns with the motor, by
    ``motor_turn``. The couplings inside are not drawn, nor the screw holes of a Vortex.
    """

    stage: str  # the catalog entry that has the dimensions, when the kit has none of its own
    length: float
    spacer: float = 0.0
    motor_turn: float = 0.0
    color: str = "#64748b"

    def interfaces(self) -> Mapping[str, Interface]:
        half = component(CARTRIDGE).get("height") / 2
        size = Face(component(CARTRIDGE).get("width"), 2 * half)
        return {
            "front": Interface("front", Frame.identity(), size),
            "motor": Interface("motor", Frame.looking((0, 0, -self.length - self.spacer), "-Z", "+X"), size),
        }

    def mass(self) -> Sourced:
        for name in ("mass", "mass_total"):
            if self.component.value(name).known:
                return self.component.value(name)
        if self.component_id != NEO2_KIT:
            return Sourced.unknown(f"no mass for {self.component_id}")
        coupler = component("rev.maxplanetary-input-coupler").option(part_number="REV-21-2138")
        stage = component(INPUT_V2).get("mass")
        return Sourced.calculated(stage + gram(coupler["mass_g"]), "V2 input stage + 15T coupler")

    def model(self) -> Body:
        body = _input_body(self.stage, self.length)
        if self.spacer:
            body += self._spacer_plate()
        half = component(CARTRIDGE).get("height") / 2
        setback = measure(component(KIT), "side_mount_output_stage", "setback_from_output_face")
        for side, way in (("top", 1), ("bottom", -1)):
            points = tuple((0.0, way * x) for x in _side_rows(self.stage)[side])
            if not points:
                continue
            hole = Hole(tap_drill("10-32"), None, "10-32")
            frame = Frame.looking((0, way * half, setback - self.length), (0, way, 0), "+Z")
            body = drill_pattern(body, HolePattern(points, hole), frame, 2 * hole.diameter)
        return body

    def _spacer_plate(self) -> Any:
        from build123d import Cylinder, Pos, Rot

        across, flats = self.dim("motor_spacer_round"), self.dim("motor_spacer_flats")
        plate = flat_sided_disc(across, flats, self.spacer)
        plate -= Cylinder(self.dim("motor_spacer_bore") / 2, 3 * self.spacer)
        return Pos(0, 0, -self.length) * Rot(0, 0, self.motor_turn) * plate


@dataclass(eq=False, kw_only=True)
class PlanetaryCartridge(BoughtPart):
    """One cartridge, from z=0 down to the next one. The gears are not drawn, so the middle is open."""

    component_id: str = CARTRIDGE
    color: str = "#94a3b8"

    def interfaces(self) -> Mapping[str, Interface]:
        size = Face(component(CARTRIDGE).get("width"), component(CARTRIDGE).get("height"))
        pitch = self.dim("stack_pitch")
        return {
            "front": Interface("front", Frame.identity(), size, "towards the output"),
            "back": Interface("back", Frame.looking((0, 0, -pitch), "-Z", "+X"), size, "towards the motor"),
        }

    def mass(self) -> Sourced:
        if not self.option:
            return self.component.value("mass")
        return Sourced(gram(self.option["mass_g"]), Status(self.option["status"]), note="REV product page")

    @property
    def description(self) -> str:
        ratio = f"MAXPlanetary {self.option['ratio']}:1 cartridge" if self.option else self.component.name
        return self.name or ratio

    def model(self) -> Body:
        from build123d import Cylinder

        gears = component(CARTRIDGE)
        ring = gears.get("gear_module") * gears.get("ring_gear_teeth")
        pitch = self.dim("stack_pitch")
        return _housing(pitch) - Cylinder(ring / 2, 3 * pitch)


def _cartridge_part(stage: int | str) -> PlanetaryCartridge:
    if isinstance(stage, str):
        return PlanetaryCartridge(component_id=BRAKE, color="#b91c1c")
    return PlanetaryCartridge(part_number=_cartridge(stage)["part_number"])


@dataclass(eq=False, kw_only=True)
class PlanetaryShaft(BoughtPart):
    """A REV rounded hex shaft in the output socket. z=0 is its inner end, at the bottom of the socket."""

    component_id: str = OUTPUT_SHAFT
    color: str = "#111827"

    @property
    def description(self) -> str:
        return self.name or f"{self.component.name}, {self.option['length_in']:g} in long"

    def interfaces(self) -> Mapping[str, Interface]:
        length, across = inch(self.option["length_in"]), self.dim("across_flats")
        socket = component(OUTPUT_STAGE).get("socket_depth")
        shaft = Shaft(Profile.ROUNDED_HEX, across, length)
        outside = Shaft(Profile.ROUNDED_HEX, across, length - socket)
        return {
            "axis": Interface("axis", Frame.identity(), shaft),
            "output": Interface("output", Frame.at(z=socket), outside, "measured from the output face"),
        }

    def mass(self) -> Sourced:
        known = self.component.value("mass_3in")
        if known.value is None:
            return known
        return Sourced.calculated(known.value * self.option["length_in"] / 3, "scaled from the 3 in shaft")

    def model(self) -> Body:
        from build123d import Cylinder, Pos, RegularPolygon, extrude

        length = inch(self.option["length_in"])
        section = RegularPolygon(self.dim("across_flats") / 2, 6, major_radius=False, rotation=30)
        round_part = Pos(0, 0, length / 2) * Cylinder(self.dim("round_diameter") / 2, length)
        return extrude(section, length) & round_part  # pyright: ignore[reportReturnType]


def _shaft_part(length: float) -> PlanetaryShaft:
    return PlanetaryShaft(part_number=_shaft_option(length)["part_number"])


@dataclass(eq=False, kw_only=True)
class Neo550Spacer(BoughtPart):
    """The plate between a NEO 550 and the input stage, from the 550 kit. z=0 is the motor's side.

    Its screw holes are not drawn.
    """

    component_id: str = NEO550_KIT
    color: str = "#9ca3af"

    def interfaces(self) -> Mapping[str, Interface]:
        t = self.dim("motor_spacer_thickness")
        return {
            "motor": Interface("motor", Frame.looking((0, 0, 0), "-Z", "+X"), Face()),
            "stage": Interface("stage", Frame.at(z=t), Face()),
        }

    def model(self) -> Body:
        from build123d import Axis, Box, Cylinder, Pos, fillet

        t, width = self.dim("motor_spacer_thickness"), self.dim("motor_spacer_width")
        plate: Any = Box(width, width, t)
        plate = fillet(plate.edges().filter_by(Axis.Z), self.dim("motor_spacer_corner_radius"))
        return Pos(0, 0, t / 2) * (plate - Cylinder(self.dim("motor_spacer_bore") / 2, 3 * t))


@dataclass(eq=False, kw_only=True)
class BoughtScrew(BoughtPart):
    """A 10-32 socket head screw that builds the gearbox and that no REV kit includes.

    REV's guide sets its place and length, so it is not a :class:`frccad.parts.fasteners.Screw` for the
    fastening checks to judge. The parts list counts it with those.
    """

    component_id: str = ""  # found from the thread and head
    thread: str = "10-32"
    length: float
    head: Literal["socket"] = "socket"
    material: Literal["alloy"] = "alloy"

    def __post_init__(self) -> None:
        self.component_id = self._screw.component_id

    @property
    def _screw(self) -> Fastener:
        return Fastener(thread=self.thread, length=self.length, head=self.head, material=self.material)

    @property
    def description(self) -> str:
        return self.name or self._screw.description

    def interfaces(self) -> Mapping[str, Interface]:
        return {"mount": self._screw.interface("mount")}

    def mass(self) -> Sourced:
        return self._screw.mass()

    def model(self) -> Body:
        return self._screw.model()


class PlanetaryGearbox(Assembly):
    """A built MAXPlanetary. ``spec`` is the :class:`MaxPlanetary` it came from.

    Screws that no REV kit includes are placed as parts, so that they are ordered. The others are not drawn.

    Its origin is the middle of the output face, with +Z pointing out along the shaft, X towards the screw
    ears and Y up. Interfaces: ``mount`` (four face holes), ``top`` and ``bottom`` (side holes) and ``output``
    (the shaft when there is one, otherwise the hex socket).
    """

    def __init__(self, spec: MaxPlanetary, name: str) -> None:
        super().__init__(name)
        self.spec = spec
        length = spec._stack_length.require("length", spec.input_stage)
        pitch = component(CARTRIDGE).get("stack_pitch")
        body = PlanetaryBase(
            cartridges=spec.cartridges, stage=spec.input_stage, length=length,
            motor="" if spec.motor == VORTEX else spec.motor,
        )  # fmt: skip
        base = self.add(body, "base_kit", at=Frame.identity())

        turns = spec.motor_turns()
        turn = turns[0] if spec.motor_turn is None else spec.motor_turn
        if not any(_same_angle(turn, t, 0.6) for t in turns):
            raise ValueError(
                f"the motor's holes do not line up at motor_turn={turn:g}; choose from "
                f"{', '.join(f'{t:g}' for t in turns)}"
            )

        z = -component(OUTPUT_STAGE).get("body_length")
        for i, stage in reversed(list(enumerate(spec.stack, 1))):
            label = "brake" if isinstance(stage, str) else f"{stage}to1"
            self.add(_cartridge_part(stage), f"stage{i}_{label}", at=Frame.at(z=z))
            z -= pitch

        if spec.input_stage != INPUT_V1:
            kit = next(k for k in spec.input_kits if k != NEO550_KIT)
            size = spec.input_length.require("length", spec.input_stage)
            plate = spec.spacer if spec.vortex_spacer else 0.0
            piece = PlanetaryInput(
                component_id=kit, stage=spec.input_stage, length=size, spacer=plate,
                motor_turn=turn if plate else 0.0,
            )  # fmt: skip
            self.add(piece, "input_stage", at=Frame.at(z=z))
        if spec.motor == NEO550:
            self.add(Neo550Spacer(), "motor_spacer", at=Frame.at(z=-length - spec.spacer))

        drive = self.add(spec._motor(), "motor", at=Frame.at(z=-length - spec.spacer).turned(turn))
        if spec.motor != VORTEX:
            note = "in the coupler. The shaft may reach into the output stage, whose hollow back is not drawn"
            self.on_shaft(drive["output"], base["input"], contact="mesh", note=note)

        for screw in spec.screws():
            if not screw.supplied:
                self._place(screw, base, drive, turn)

        self.expose("mount", base["mount"])
        self.expose("top", base["top"])
        self.expose("bottom", base["bottom"])
        if spec.output_shaft is None:
            self.expose("output", base["output"])
        else:
            rod = self.add(_shaft_part(spec.output_shaft), "output_shaft")
            self.on_shaft(rod["axis"], base["output"], contact="thread", note="held by the screw behind it")
            self.expose("output", rod["output"])
        self.notes += [*spec.build_notes(), *map(str, spec.screws())]

    def _place(self, screw: Screw, base: Node, drive: Node, turn: float) -> None:
        """Put screws that must be bought where they go: through the whole stack, or into the motor."""
        stage, pitch = component(self.spec.input_stage), component(CARTRIDGE).get("stack_pitch")
        if screw.purpose == CLAMP:
            spec = base["stack_screws"].interface.spec
            assert isinstance(spec, HolePattern)
            seat, points = base["stack_screws"], spec.points
            grip = self.spec.cartridges * pitch + stage.get("screw_ear_thickness")
        else:
            seat, points = drive["mount"].turned(-turn), _motor_screw_points(self.spec.input_stage)
            grip = stage.get("motor_tab_thickness")
        for i, (x, y) in enumerate(points, 1):
            node = self.add(screw.to_buy(), f"{'clamp' if screw.purpose == CLAMP else 'motor'}_screw{i}")
            self.mount(node["mount"], seat.shifted(x=x, y=y), gap=grip, contact="thread")
