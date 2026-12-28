"""Bumpers for a rectangular frame: two U-shaped halves of plywood and foam that bolt to the frame rails.

    from frccad.generators.bumpers import BumperRules, bumpers
    from frccad.rules import load_season
    from frccad.units import inch

    rules = BumperRules.from_season(load_season(2026))
    pair = bumpers(length=inch(27.25), width=inch(27.25), rules=rules, bolt_height=inch(2.75),
                   front_bolts=[-inch(5), inch(5)], side_bolts=[inch(5.5)])
    robot.add(pair, "bumpers", at=Frame.identity())

``generators.drivetrain`` calls this and drills the frame rails to match. Nothing here is a rule: every limit
comes from :class:`BumperRules`, which a season fills in. The origin is on the floor in the middle of the
frame. Not modelled: the cloth, the team numbers, and the wood screws that join the boards.

**Taking them off.** A tee nut in the outer side of each board takes a screw that comes from **inside** the
frame. Take the screws out and each half slides straight away from the robot. Screws from the outside would
not allow that: the ones in the side boards would hold the half, and the foam would cover their heads. The
threads are exposed as ``front_front_bolt_1``, ``front_left_bolt_1``, ``back_front_bolt_1`` and so on: first
the half, then its board. Each faces the frame, at the mouth of the thread.
"""

from __future__ import annotations

import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass, fields
from typing import TYPE_CHECKING

from frccad.core.assembly import Assembly
from frccad.core.frames import Frame
from frccad.core.interfaces import Face, Hole, HolePattern, Interface
from frccad.core.part import LOD
from frccad.parts.battery import PrintedPart
from frccad.parts.bought import BoughtPart
from frccad.parts.fasteners import TeeNut, thread
from frccad.parts.spacers import printed_slip
from frccad.parts.stock import Plate
from frccad.units import inch, to_inch, to_internal
from frccad.values import MissingDataError, Sourced, Status

if TYPE_CHECKING:
    from build123d.topology import Compound, Solid

    from frccad.rules.limits import Limit
    from frccad.rules.package import Season

    Body = Solid | Compound

# Where each number is found in a season package: evaluator, its argument, and the field here.
_FROM_SEASON = {
    ("bumper_zone", "bottom"): "zone_bottom",
    ("bumper_zone", "top"): "zone_top",
    ("bumper_section", "padding_depth"): "foam_depth_min",
    ("bumper_section", "padding_height"): "foam_height_min",
    ("bumper_section", "backing_height"): "backing_height_min",
    ("bumper_extension", "limit"): "depth_max",
    ("bumper_hard_parts", "limit"): "hard_depth_max",
    ("bumper_hard_parts", "padding_beyond"): "foam_beyond_hard_min",
    ("bumper_coverage", "small_gap"): "gap_max",
}


@dataclass(frozen=True, slots=True, kw_only=True)
class BumperRules:
    """The season's bumper limits, in mm. ``None`` means that the season sets no such limit.

    Heights are above the floor and depths are outwards from the frame perimeter. ``estimates`` names the
    limits that are our own planning values and not rules of the season.
    """

    zone_bottom: float
    zone_top: float
    foam_depth_min: float | None
    foam_height_min: float | None
    backing_height_min: float | None
    depth_max: float | None
    hard_depth_max: float | None
    foam_beyond_hard_min: float | None
    gap_max: float | None
    estimates: tuple[str, ...] = ()

    def __post_init__(self) -> None:
        if self.zone_top <= self.zone_bottom:
            raise ValueError("the top of the bumper zone must be above its bottom")

    @classmethod
    def from_season(cls, season: Season, *, allow_estimates: bool = False) -> BumperRules:
        """Read the limits from a season package. A limit nobody knows yet raises ``MissingDataError``.

        So does one that is only our planning estimate, unless ``allow_estimates`` is given. A limit that the
        season's manual does not give, written as ``{unknown: true}``, is then planned as in the last season
        that has it. Bumpers made from estimates say so in their notes and in the names of their boards, and
        the rule itself stays "not checked".
        """
        limits = _limits(season)
        owner = f"the {season.year} season package"
        if missing := [f.name for f in fields(cls) if f.name not in limits and f.name != "estimates"]:
            raise MissingDataError(
                f"the rule for {', '.join(missing)} of the bumpers (if the manual does not say, write "
                "{unknown: true, unit: in} in rules.yaml, with the check that uses it)",
                owner,
            )
        found: dict[str, float | None] = {}
        guessed: set[str] = set()
        for name, (limit, rules) in limits.items():
            if limit.unknown:
                found[name], year = _planned(season, name)
                as_then = "no limit" if (then := found[name]) is None else f"{to_inch(then):.2f} in"
                guessed.add(f"{limit.name} ({as_then}, as in {year})")
            else:
                found[name] = None if limit.none else limit.value
                guessed |= {i for i in rules if season.rule(i).standing == "estimate"}
                guessed |= {f"{i} (still last year's)" for i in rules if i in season.copied}
        if guessed and not allow_estimates:
            names = ", ".join(sorted(guessed))
            raise MissingDataError(
                f"the official size of the bumpers (it has only our planning estimates, {names}; pass "
                "allow_estimates=True to draw a practice layout, and do not cut bumpers from it)",
                owner,
            )
        return cls(**found, estimates=tuple(sorted(guessed)))  # type: ignore[arg-type]


def _limits(season: Season) -> dict[str, tuple[Limit, set[str]]]:
    """Each bumper limit by its name here, with the rules that it comes from."""
    return {
        name: (limit, {rule_id, limit.name.rpartition(".")[0]})
        for rule_id in season.rules
        for bound in season.checks(rule_id)
        for argument, limit in bound.arguments.items()
        if (name := _FROM_SEASON.get((bound.evaluator.name, argument)))
    }


def _planned(season: Season, name: str) -> tuple[float | None, int]:
    """What the newest earlier manual said about a limit that this season's does not give, and its year."""
    from frccad.rules.package import available_seasons, load_season

    for year in sorted(available_seasons(), reverse=True):
        if year < season.year and not (earlier := load_season(year)).provisional:
            limit, _ = _limits(earlier).get(name, (None, set()))
            if limit is not None and not limit.unknown:
                return (None if limit.none else limit.value), year
    raise MissingDataError(f"{name} of the bumpers, now and in every earlier season", "seasons/")


@dataclass(eq=False, kw_only=True)
class BumperFoam(BoughtPart):
    """A length of bumper foam lying along X, with its inner face at z=0 and its height along Y."""

    component_id: str = "wcp.bumper-foam"
    length: float

    def __post_init__(self) -> None:
        self.color = self.color or "#b03a2e"
        if self.length > self.sold_length + 1e-6:
            raise ValueError(
                f"{self.component.name} is sold in {to_inch(self.sold_length):g} in lengths; use two"
            )

    def _section(self) -> tuple[float, float, float]:
        record = self.component.record.values.get("size") or self.component.record.values.get("section")
        if record is None or not isinstance(record.value, list):
            raise MissingDataError("size", self.component_id)
        sizes = [to_internal(float(v), record.unit) for v in record.value]
        if len(sizes) == 2:
            sizes.append(self.dim("length"))
        return sizes[0], sizes[1], sizes[2]

    @property
    def depth(self) -> float:
        return self._section()[0]

    @property
    def height(self) -> float:
        return self._section()[1]

    @property
    def sold_length(self) -> float:
        return self._section()[2]

    @property
    def description(self) -> str:
        return self.name or f"{self.component.name}, {to_inch(self.length):.2f} in"

    def interfaces(self) -> Mapping[str, Interface]:
        size = Face(self.length, self.height)
        return {
            "back": Interface(
                "back", Frame.looking((0, 0, 0), "-Z", "+X"), size, "glue or staple to the board"
            ),
            "front": Interface("front", Frame.at(z=self.depth), size),
        }

    def mass(self) -> Sourced:
        density = self.component.value("density")
        if density.value is None:
            return Sourced.unknown("no foam density")
        volume = self.length * self.height * self.depth
        return Sourced(volume * 1e-9 * density.value, Status.CALCULATED, density.source, "volume x density")

    def model(self) -> Body:
        from build123d import Box, Pos

        return Pos(0, 0, self.depth / 2) * Box(self.length, self.height, self.depth)


@dataclass(eq=False, kw_only=True)
class GapPad(PrintedPart):
    """A printed pad that fills the gap between the frame and the board at a bolt."""

    thickness: float
    hole: float
    size: float = 40.0

    def __post_init__(self) -> None:
        self.color = self.color or "#4a90a4"

    def interfaces(self) -> Mapping[str, Interface]:
        spec = HolePattern(((0.0, 0.0),), Hole(self.hole))
        faces = {"frame": Frame.looking((0, 0, 0), "-Z", "+X"), "board": Frame.at(z=self.thickness)}
        return {n: Interface(n, f, spec) for n, f in faces.items()}

    def build(self, lod: LOD) -> Body:
        from build123d import Box, Cylinder, Pos

        t = self.thickness
        return Pos(0, 0, t / 2) * (Box(self.size, self.size, t) - Cylinder(self.hole / 2, t + 2))


@dataclass(eq=False, kw_only=True)
class BumperBoard(Plate):
    """A board of a bumper. ``estimate`` says that its size is only planned, so nobody may cut it yet."""

    estimate: bool = False


def bumpers(
    *,
    length: float,
    width: float,
    rules: BumperRules,
    front_bolts: Sequence[float],
    side_bolts: Sequence[float],
    bolt_height: float,
    foam: str = "wcp.bumper-foam",
    backing: float = inch(0.75),
    gap: float = inch(0.25),
    split: float = 6.0,
    backing_material: str = "plywood",
) -> Assembly:
    """Two equal halves, front and back, round a ``length`` x ``width`` frame (outside sizes, X and Y).

    ``front_bolts`` are Y positions on the front board. ``side_bolts`` are X positions on the front half's
    side boards, so they are above zero. The back half is the front half turned round. ``gap`` is the space
    between frame and board, filled by a pad at each bolt. ``split`` is the opening between the halves. The
    bolts are 1/4-20, into tee nuts.

    Raises ``ValueError`` when these sizes break a limit in ``rules``.
    """
    strip = BumperFoam(component_id=foam, length=10)
    _refuse(rules, strip, backing, gap, split)
    slack = strip.height - (rules.zone_top - rules.zone_bottom)
    bottom = rules.zone_bottom - slack / 2
    if bottom <= 0:
        raise ValueError("this foam would touch the floor; choose a lower foam")
    middle = bottom + strip.height / 2
    if not all(split / 2 < x < length / 2 for x in side_bolts):
        raise ValueError(
            "side_bolts are on the front half, so give X positions between the split and the front"
        )
    if not bottom < bolt_height < bottom + strip.height:
        raise ValueError("bolt_height is above or below the boards; it is measured from the floor")

    nut = TeeNut.for_board(backing)
    plan = _Plan(length / 2, width / 2, gap, backing, strip.depth, split / 2, middle, strip.height)

    def half(name: str) -> Assembly:
        unit = Assembly(name)
        _half(
            unit, plan, foam, front_bolts, side_bolts, bolt_height, nut, backing_material,
            estimate=bool(rules.estimates),
        )  # fmt: skip
        return unit

    both = Assembly("bumpers")
    if rules.estimates:
        both.notes.append(
            "PLANNING ESTIMATE, NOT A RULE. Do not cut boards or order foam from this design. These numbers "
            f"are not from this season's manual: {', '.join(rules.estimates)}."
        )
    for name, turn in (("front", 0), ("back", 180)):
        node = both.add(half(f"{name} bumper"), name, at=Frame.identity().turned(turn))
        assert isinstance(node.item, Assembly)
        for bolt in node.item.exposed:
            both.expose(f"{name}_{bolt}", node[bolt])
    both.notes.append(
        "Press a tee nut into the outer side of each board, over its hole, before the foam goes on. "
        "The screws go in from inside the frame. Take them out and each half slides straight off."
    )
    both.notes.append(
        "Glue or staple the foam to its board. Glue and screw the boards together at the corners, and cover "
        "both halves with cloth."
    )
    return both


@dataclass(frozen=True, slots=True)
class _Plan:
    """Half sizes and stack-up of one half, in mm."""

    x: float  # half the frame length
    y: float  # half the frame width
    gap: float
    board: float
    foam: float
    start: float  # where the side boards begin
    z: float  # middle height
    height: float


def _refuse(rules: BumperRules, foam: BumperFoam, backing: float, gap: float, split: float) -> None:
    """Stop when the chosen sizes cannot meet the season's limits."""
    checks = (
        ("foam depth", foam.depth, rules.foam_depth_min, 1),
        ("foam height", foam.height, rules.foam_height_min, 1),
        ("height of the foam over the bumper zone", foam.height, rules.zone_top - rules.zone_bottom, 1),
        ("backing height", foam.height, rules.backing_height_min, 1),
        ("foam beyond the board", foam.depth, rules.foam_beyond_hard_min, 1),
        ("bumper depth", gap + backing + foam.depth, rules.depth_max, -1),
        ("depth of hard parts", gap + backing, rules.hard_depth_max, -1),
        ("gap between the halves", split, rules.gap_max, -1),
    )
    for what, have, limit, sign in checks:
        if limit is not None and sign * (have - limit) < -1e-6:
            word = "at least" if sign > 0 else "at most"
            raise ValueError(
                f"the {what} is {to_inch(have):.2f} in, but must be {word} {to_inch(limit):.2f} in"
            )


def _half(
    unit: Assembly, p: _Plan, foam: str, front: Sequence[float], side: Sequence[float], height: float,
    nut: TeeNut, material: str, *, estimate: bool,
) -> None:  # fmt: skip
    """The front half. Boards butt against the front board; foam overlaps at the corners."""
    wall_x, wall_y = p.x + p.gap, p.y + p.gap
    wide, deep = 2 * (wall_y + p.board), wall_x - p.start
    centre = (wall_x + p.start) / 2
    seats = {
        # name: (size along the board, where its inner face is, the foam's length and shift along it)
        "front": (wide, Frame.looking((wall_x, 0, p.z), "+X", "+Y"), wide + 2 * p.foam, 0.0),
        "left": (deep, Frame.looking((centre, wall_y, p.z), "+Y", "-X"), deep + p.board, -p.board / 2),
        "right": (deep, Frame.looking((centre, -wall_y, p.z), "-Y", "+X"), deep + p.board, p.board / 2),
    }
    hole = thread("1/4-20").hole("free").diameter + printed_slip()
    pad = GapPad(thickness=p.gap, hole=hole, name="bumper gap pad")
    for name, (run, seat, soft, shift) in seats.items():
        board = BumperBoard(
            thickness=p.board, size=(run, p.height), material=material, color="#c49a6c", estimate=estimate
        )
        mark = " (ESTIMATE, DO NOT CUT)" if estimate else ""
        # Left and right have their holes at opposite ends, so they need names that tell them apart.
        board.name = (
            f"{name if name == 'front' else f'{name} side'} bumper board, {to_inch(run):.2f} in{mark}"
        )
        along = {
            "front": list(front),
            "left": [centre - x for x in side],
            "right": [x - centre for x in side],
        }[name]
        for i, x in enumerate(along):
            board.drill("top", x, height - p.z, nut.hole, reason="tee nut for a bumper bolt")
            unit.add(pad, f"{name}_pad_{i + 1}", at=seat.shifted(x, height - p.z, -p.gap), tags={"bumper"})
        node = unit.add(board, f"{name}_board", at=seat, tags={"bumper_backing"})
        nuts = []
        for i, x in enumerate(along):
            nuts.append(unit.add(nut, f"{name}_tee_nut_{i + 1}", tags={"bumper"}))
            unit.mount(nuts[-1]["mount"], node["top"].shifted(x, height - p.z), contact="press")
            unit.expose(f"{name}_bolt_{i + 1}", nuts[-1]["thread"])
        pieces = math.ceil(soft / BumperFoam(component_id=foam, length=1).sold_length - 1e-9)
        for i in range(pieces):
            length = soft / pieces
            strip = unit.add(
                BumperFoam(component_id=foam, length=length),
                f"{name}_foam" + (f"_{i + 1}" if pieces > 1 else ""),
                tags={"bumper_padding", "retained: glued or stapled to its board"},
            )  # fmt: skip
            middle = shift + (i + 0.5) * length - soft / 2
            unit.mount(strip["back"], node["top"].shifted(middle))
            for x, held in zip(along, nuts, strict=True):
                if abs(x - middle) < length / 2 + nut.dim("flange_diameter") / 2:  # the foam gives way
                    unit.mount(
                        held["top"], strip["back"].shifted(x - middle, p.z - height),
                        gap=-nut.dim("flange_thickness"), contact="compress",
                    )  # fmt: skip
