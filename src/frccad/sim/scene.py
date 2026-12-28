"""What to simulate: a mechanism, how its joints move, the game pieces, and how those grip and squash.

    from datetime import date

    from frccad.sim.scene import Feel, Measured, Piece, Scene, Squash, Surface

    feel = Feel(
        squash=Squash(force_n=20, mm=6),            # between two flat boards
        bounce=0.35,                                # height after a drop, over the height before it
        friction=0.6,                               # one ball on another
        surfaces={
            "arm/roller/wheel*": Surface(friction=1.1, squash=Squash(force_n=20, mm=9)),
            "*": Surface(friction=0.35),            # everything else: hard, and smooth plastic
        },
        measured_by=Measured(who="Sam and Ada", how="luggage scale, 3 balls", on=date(2027, 1, 9)),
    )
    scene = Scene(mechanism(robot), feel=feel, pose="extended", speeds={"arm/roller/shaft": 1300},
                  pieces=[Piece(game_piece(2026, "FUEL"), at=(330, 0, 76))])

None of these numbers has a default, because the answer depends on them and no supplier publishes them.
``docs/guides/simulation.md`` tells a student how to measure each one with a luggage scale. To try a layout
before that, write ``measured_by=NOT_MEASURED``. Every result then says that it is a trial.
``print(scene.grips())`` shows which grip each part got.
"""

from __future__ import annotations

import math
from collections.abc import Callable, Collection, Mapping, Sequence
from dataclasses import dataclass, field
from datetime import date
from fnmatch import fnmatchcase

from frccad.calc.motors import NOMINAL_VOLTAGE
from frccad.core.frames import Frame, Vec3
from frccad.core.part import Part
from frccad.sim.mechanism import Actuator, Mass, Mechanism, mass_of
from frccad.sim.shapes import Shape, shapes_of
from frccad.values import MissingDataError

RECORD = 0.01  # s between recorded moments
LONGEST_STEP = 0.0005  # s
STEPS_IN_CONTACT = 40  # at least this many while a piece bounces once, so that it bounces as measured

Control = Callable[[float, float, float], float]  # (seconds, deg or mm, rpm or mm/s) -> volts


@dataclass(frozen=True, slots=True)
class Measured:
    """Who measured the grip and squash, how, and on what day. It is printed with every result."""

    who: str
    how: str
    on: date

    def __post_init__(self) -> None:
        for name, words in (("who has", self.who), ("how it was", self.how)):
            if not isinstance(words, str) or not any(c.isalpha() for c in words):
                raise ValueError(f"say in words {name} measured. If nobody did, use NOT_MEASURED")
        if not isinstance(self.on, date):
            raise TypeError("on must be the day of the measurement, such as date(2027, 1, 12)")
        if self.on > date.today():
            raise ValueError(f"{self.on} is still to come. Until somebody has measured, use NOT_MEASURED")

    def __str__(self) -> str:
        return f"{self.who}, {self.how}, {self.on}"


NOT_MEASURED = None  # for Feel(measured_by=...): the numbers are made up, and every result says TRIAL


@dataclass(frozen=True, slots=True)
class Squash:
    """A push and how much flatter it made the piece. Measure near the squeeze that the robot gives it."""

    force_n: float
    mm: float

    def __post_init__(self) -> None:
        if self.force_n <= 0 or self.mm <= 0:
            raise ValueError("the force and the squash must both be more than zero")

    @property
    def mm_per_n(self) -> float:
        return self.mm / self.force_n


@dataclass(frozen=True, slots=True)
class Surface:
    """One surface that pieces touch. ``friction`` is the pull that makes a piece slide, over the push on it.

    ``squash`` is for a soft surface: press the piece on it, with a flat board on the piece's other side, and
    write down how much closer the board came. Leave it out for a hard surface, where only the piece gives.
    """

    friction: float
    squash: Squash | None = None

    def __post_init__(self) -> None:
        if not 0 <= self.friction < 5:
            raise ValueError("friction is a plain number, usually from 0.1 to 1.5")


@dataclass(frozen=True, kw_only=True)
class Feel:
    """How a game piece grips, squashes and bounces: numbers that a person has measured.

    ``surfaces`` maps a pattern for part paths to a :class:`Surface`. The first pattern that matches counts,
    so put ``"*"`` last. A pattern that no part gets is an error: the wheels that you measured would then have
    some other grip. ``measured_by`` is a :class:`Measured`, or :data:`NOT_MEASURED` for numbers to try.
    """

    squash: Squash
    bounce: float
    friction: float
    surfaces: Mapping[str, Surface]
    measured_by: Measured | None

    def __post_init__(self) -> None:
        if not 0 < self.bounce < 1:
            raise ValueError("bounce is the height after a drop over the height before it: between 0 and 1")
        if not self.surfaces:
            raise ValueError('name at least one surface, such as {"*": Surface(friction=...)}')
        if not isinstance(self.measured_by, Measured | None):
            raise TypeError(
                "measured_by must be Measured(who=..., how=..., on=date(...)), or NOT_MEASURED for a trial"
            )
        for name, s in self.surfaces.items():
            self.stiffness(s, name)

    @property
    def is_measured(self) -> bool:
        return self.measured_by is not None

    def pattern(self, part: str) -> str | None:
        """The first pattern that a part's path matches."""
        return next((p for p in self.surfaces if fnmatchcase(part, p)), None)

    def surface(self, part: str) -> Surface:
        if (pattern := self.pattern(part)) is None:
            raise MissingDataError(
                f"the friction of a piece on {part} (no pattern in Feel.surfaces matches it)", "Feel"
            )
        return self.surfaces[pattern]

    def stiffness(self, surface: Surface | None = None, name: str = "") -> float:
        """N for each metre that one side of a piece gives way on a surface; on a hard one when not given.

        Two boards squash both sides of a piece, so one side gives half as much. A soft surface adds its own.
        """
        side = self.squash.mm_per_n / 2
        give = side if surface is None or surface.squash is None else surface.squash.mm_per_n - side
        if give < side * 0.999:
            raise ValueError(
                f"the piece squashed less on {name or 'a surface'} than between two hard boards, which "
                "cannot be. Measure both again with the same force"
            )
        return 1000 / give

    @property
    def damping_ratio(self) -> float:
        """Of a piece on a hard floor: 0 bounces for ever and 1 hardly at all. It follows from ``bounce``."""
        low, high = 0.0, 5.0
        for _ in range(60):
            middle = (low + high) / 2
            low, high = (middle, high) if _speed_kept(middle) ** 2 > self.bounce else (low, middle)
        return low


def _speed_kept(z: float) -> float:
    """Speed after over speed before for a mass that lands on a spring and damper which only push.

    Schwager and Poschel, "Coefficient of restitution and linear-dashpot model revisited", 2007.
    """
    if z < 1e-9:
        return 1.0
    if z < 1:
        w = math.sqrt(1 - z * z)
        return math.exp(-z / w * math.atan2(2 * z * w, 2 * z * z - 1))
    if z == 1:
        return math.exp(-2.0)
    w = math.sqrt(z * z - 1)
    return math.exp(-z / w * math.log((z + w) / (z - w)))


@dataclass(frozen=True, slots=True)
class Piece:
    """A game piece that starts with its own origin ``at`` a point, in robot coordinates in mm.

    ``speed_m_s`` is its speed along X, Y and Z when it starts. With ``when`` it appears later, or as soon
    after that as its place is free.
    """

    part: Part
    at: Vec3
    speed_m_s: Vec3 = (0.0, 0.0, 0.0)
    when: float = 0.0


@dataclass(kw_only=True)
class Scene:
    """Everything that a simulator needs. Joints not named in it are held still in ``pose``.

    ``speeds`` turns rollers at a set speed in rpm, whatever pushes on them: an endlessly strong motor. A
    positive speed turns right-handed about the joint's Z axis. ``volts`` uses the real motors instead, with a
    number or a :data:`Control` such as :func:`hold_speed`; plus volts push the joint towards plus. ``free``
    joints swing or turn as they like. ``obstacles`` are extra solids that do not move, in robot coordinates,
    such as the floor or a bumper.

    ``exit`` is a flat gate. A piece leaves the simulation, as when a shooter takes it, at the moment that its
    middle crosses the gate from its -Z side to its +Z side, ``exit_radius`` mm or less from the frame's
    origin. Give the radius when pieces may be beyond the gate elsewhere, such as in a hopper that is higher
    than the exit: about half the width of the exit. Without one the gate has no edges. It may stand clear of
    the parts, such as a goal that a shooter aims at.
    """

    mechanism: Mechanism
    feel: Feel | None = None
    pose: str | Mapping[str, float] | None = None
    speeds: Mapping[str, float] = field(default_factory=dict)
    volts: Mapping[str, float | Control] = field(default_factory=dict)
    free: Collection[str] = ()
    pieces: Sequence[Piece] = ()
    obstacles: Mapping[str, Shape] = field(default_factory=dict)
    exit: Frame | None = None
    exit_radius: float = math.inf
    gravity_m_s2: Vec3 = (0.0, 0.0, -9.80665)

    def __post_init__(self) -> None:
        self.held = self.mechanism.pose(self.pose)
        if self.pieces and self.feel is None:
            raise MissingDataError("how the pieces grip and squash (pass feel=Feel(...))", "Scene")
        if self.pieces and self.feel is not None:
            self._refuse_lost_grip(self.feel)
        self._refuse_start_past_exit()
        named = [*self.speeds, *self.volts, *self.free]
        for joint in named:
            if joint not in self.mechanism.moving:
                raise KeyError(f"no joint {joint!r}; known: {', '.join(self.mechanism.moving) or 'none'}")
            motion = self.mechanism[joint].motion
            assert motion is not None
            if motion.follows:
                raise ValueError(f"{joint} follows {motion.follows}; set that one")
            if named.count(joint) > 1:
                raise ValueError(f"{joint} is named twice; choose one of speeds, volts and free")
        for joint in self.volts:
            if not self.actuators(joint):
                raise MissingDataError(f"a motor for {joint} (see Mechanism.problems)", self.mechanism.name)
        driven = {a.joint for a in self.mechanism.actuators}
        for link in self.mechanism.links:
            motion = link.motion
            if motion is None or motion.follows or link.name in named or not math.isinf(motion.upper):
                continue
            if link.name in driven:
                raise ValueError(
                    f"say what {link.name} does: speeds={{{link.name!r}: 900}} in rpm, 0 to keep it still, "
                    f"or volts={{{link.name!r}: 12}} to use its real motor"
                )

    @property
    def touchable(self) -> list[str]:
        """Path of every part and obstacle that a piece can touch."""
        parts = [c.part for link in self.mechanism.links for c in link.colliders]
        return list(dict.fromkeys([*self.obstacles, *parts]))

    def grips(self) -> str:
        """Which parts got which surface, for a person to read."""
        assert self.feel is not None
        lines = []
        for pattern, s in self.feel.surfaces.items():
            own = [p for p in self.touchable if self.feel.pattern(p) == pattern]
            some = ", ".join(own[:4]) + (f" and {len(own) - 4} more" if len(own) > 4 else "")
            lines.append(f"friction {s.friction:g} ({pattern!r}): {some or 'nothing'}")
        return "\n".join(lines)

    def _refuse_lost_grip(self, feel: Feel) -> None:
        paths = self.touchable
        for path in paths:
            feel.surface(path)  # raises when it has none
        got = {feel.pattern(p) for p in paths}
        for pattern in feel.surfaces:
            if pattern in got or pattern == "*":
                continue
            if first := next((p for p in paths if fnmatchcase(p, pattern)), None):
                raise ValueError(
                    f"the surface {pattern!r} is never used: {feel.pattern(first)!r} stands before it and "
                    f"takes {first} first. Put the narrower pattern first"
                )
            inside = next((p for p in paths if fnmatchcase(p, f"*/{pattern}")), None)
            hint = (
                f"Write '*/{pattern}', which finds {inside}" if inside
                else f"Some of the paths here: {', '.join(paths[:: max(1, len(paths) // 8)]) or 'none'}"
            )  # fmt: skip
            raise ValueError(
                f"no part matches the surface {pattern!r}, so its grip would be lost. A pattern must fit the "
                f"whole path of a part. {hint}"
            )

    def _refuse_start_past_exit(self) -> None:
        if self.exit is None:
            return
        for i, piece in enumerate(self.pieces):
            x, y, past = self.exit.inverse().point(piece.at)
            if past > 0 and math.hypot(x, y) <= self.exit_radius:
                raise ValueError(
                    f"piece {i} starts {past:.0f} mm past the exit, so it could never go out through it. "
                    "Turn or move exit, or give exit_radius= so that only pieces near its middle count"
                )

    def moves(self, joint: str) -> str:
        """``"set"``, ``"volts"``, ``"free"`` or ``"held"``. A follower does what its leader does."""
        motion = self.mechanism[joint].motion
        assert motion is not None
        if motion.follows:
            return self.moves(motion.follows)
        if joint in self.speeds:
            return "set" if self.speeds[joint] else "held"
        if joint in self.volts:
            return "volts"
        return "free" if joint in self.free or math.isinf(motion.upper) else "held"

    def speed(self, joint: str) -> float:
        """The set speed in rpm, or mm/s for a slide, worked out for a follower."""
        motion = self.mechanism[joint].motion
        assert motion is not None
        return motion.ratio * self.speed(motion.follows) if motion.follows else self.speeds.get(joint, 0.0)

    def actuators(self, joint: str) -> list[Actuator]:
        return [a for a in self.mechanism.actuators if a.joint == joint]

    def mass_of_piece(self, piece: Piece) -> Mass:
        """A solid piece of even density: a ball then resists spinning with 2/5 m r^2."""
        found = mass_of(piece.part)
        if isinstance(found, str):
            raise MissingDataError(f"its mass ({found})", piece.part.description)
        return found

    def shapes_of_piece(self, piece: Piece) -> tuple[Shape, ...]:
        return shapes_of(piece.part)

    @property
    def step_s(self) -> float:
        """Short enough for the stiffest contact in the scene, and a whole number of them in each record."""
        step = LONGEST_STEP
        if self.pieces and self.feel is not None:
            lightest = min(self.mass_of_piece(p).kg for p in self.pieces)
            step = min(step, math.pi * math.sqrt(lightest / self.feel.stiffness()) / STEPS_IN_CONTACT)
        return RECORD / math.ceil(RECORD / step - 1e-9)


def hold_speed(actuator: Actuator, rpm: float) -> Control:
    """Volts that keep a joint near ``rpm``, as a simple speed loop in robot code does.

    It gives the volts that this speed needs with no load, plus full volts when the speed is 10 % off.
    """
    if rpm == 0:
        raise ValueError("hold_speed needs a speed; use speeds={joint: 0} to keep a joint still")
    steady = NOMINAL_VOLTAGE * rpm * abs(actuator.turns) / actuator.curve.free_speed_rpm

    def volts(_seconds: float, _value: float, now: float) -> float:
        return steady + NOMINAL_VOLTAGE * (rpm - now) / (0.1 * abs(rpm))

    return volts
