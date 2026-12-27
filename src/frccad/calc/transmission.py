"""Belt, chain and gear geometry, belt tension, and belt load ratings.

Belts and chain are sold in fixed lengths, so the centre distance is a *result*::

    c = belt_center_distance(24, 48, belt_teeth=90, pitch=5)      # 133.63 mm
    wrap = wrap_angle(pulley_pitch_diameter(24, 5), pulley_pitch_diameter(48, 5), c)
    teeth_in_mesh(24, wrap)                                       # 10

Lengths are mm, angles degrees, torque N-m and speed rpm. Anything with three or more wheels, such as an
idler, goes through :func:`wrap_loop`.
"""

from __future__ import annotations

import math
from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass, replace
from functools import cached_property, partial
from itertools import pairwise

from frccad.catalog.registry import catalog, component
from frccad.core.assembly import Ref
from frccad.units import inch, lbf_in
from frccad.values import MissingDataError, Sourced

# Diameters ------------------------------------------------------------------------------------------------


def pulley_pitch_diameter(teeth: int, pitch: float) -> float:
    """Timing pulley pitch diameter: ``teeth x pitch / pi``. The belt's cord runs on this circle."""
    return teeth * pitch / math.pi


def sprocket_pitch_diameter(teeth: int, pitch: float) -> float:
    """Chain sprocket pitch diameter: ``pitch / sin(180 / teeth)``. The chain pins sit on this circle."""
    return pitch / math.sin(math.pi / teeth)


def sprocket_outside_diameter(teeth: int, pitch: float) -> float:
    """Approximate diameter over sprocket teeth: ``pitch x (0.6 + cot(180 / teeth))``.

    The usual ANSI B29.1 approximation. It is within 0.03 in of the sizes REV publishes from 9 to 80 teeth.
    """
    return pitch * (0.6 + 1 / math.tan(math.pi / teeth))


def chain_clearance_diameter(teeth: int, pitch: float) -> float:
    """Space to keep clear round a sprocket with its chain on: pitch diameter + pitch.

    Rule from the WCP documentation, "Sprockets and chain".
    """
    return sprocket_pitch_diameter(teeth, pitch) + pitch


def gear_pitch_diameter(teeth: int, diametral_pitch: float) -> float:
    """Spur gear pitch diameter in mm. ``diametral_pitch`` is teeth per inch, 20 for FRC gears."""
    return inch(teeth / diametral_pitch)


def gear_outside_diameter(spacing_teeth: int, diametral_pitch: float) -> float:
    """Diameter over the teeth of a full-depth gear in mm: ``(teeth + 2) / diametral pitch``.

    For an oversize pinion give the tooth count it is *spaced* as. REV's 14T and 15T gears, both spaced as
    16T, are published at 0.900 in, which is (16 + 2) / 20.
    """
    return inch((spacing_teeth + 2) / diametral_pitch)


def gear_center_distance(
    spacing_teeth_a: int, spacing_teeth_b: int, diametral_pitch: float, extra: float = 0.0
) -> float:
    """Centre distance of two spur gears in mm.

    Use ``spacing_teeth`` from the catalog, not the real tooth count. Small FRC pinions are cut oversize:
    REV's 10T, 11T and 12T NEO pinions all have a 0.600 in pitch diameter and are all spaced as 12T. The
    ratio still uses the real count. ``extra`` adds running clearance; WCP suggests 0.0015 to 0.003 in.
    """
    return inch((spacing_teeth_a + spacing_teeth_b) / (2 * diametral_pitch)) + extra


# How far the shafts of a belt or a chain may be from where it is exactly tight. The comment says where each
# number comes from.
BELT_TIGHT = inch(0.003)  # mm further apart: Gates' tolerance for fixed centres
BELT_SLACK = inch(0.020)  # mm closer: the most WCP suggests, for short roller belts
CHAIN_TIGHT = inch(0.018)  # mm further apart: the most Spectrum adds for chain
CHAIN_SLACK = inch(0.060)  # mm closer: our estimate of where #25 chain starts to jump
# mm closer than exact, in the middle of what a chain allows: a hole may then be as far off either way
CHAIN_CLOSER = (CHAIN_SLACK - CHAIN_TIGHT) / 2

# Loops round any number of wheels -------------------------------------------------------------------------

Point = tuple[float, float]


@dataclass(frozen=True, slots=True)
class Adjuster:
    """An idler that can be moved to tighten its belt or chain. Hand it to :func:`frccad.calc.shafts.declare`.

    ``wheel`` is the face that the belt runs on. ``travel`` is how far it can be moved, in mm, from where it
    is drawn: against the belt, and just as far back.
    """

    wheel: Ref
    travel: float


@dataclass(frozen=True, slots=True)
class Wheel:
    """One wheel in a belt or chain loop, in the plane of the loop.

    ``radius`` is where the belt's pitch line runs. Set ``outside`` for an idler that presses on the back
    of the belt. ``length_radius`` is only needed for chain, whose links are chords: a full turn takes
    exactly ``teeth`` links, which is slightly less than the pitch circle's circumference.
    """

    x: float
    y: float
    radius: float
    outside: bool = False
    length_radius: float | None = None

    @classmethod
    def pulley(cls, x: float, y: float, teeth: int, pitch: float) -> Wheel:
        return cls(x, y, pulley_pitch_diameter(teeth, pitch) / 2)

    @classmethod
    def sprocket(cls, x: float, y: float, teeth: int, pitch: float) -> Wheel:
        r = sprocket_pitch_diameter(teeth, pitch) / 2
        return cls(x, y, r, length_radius=teeth * pitch / (2 * math.pi))


@dataclass(frozen=True, slots=True)
class Contact:
    """How a loop touches one wheel. Angles are degrees from +X, in the direction the loop is drawn."""

    start_deg: float
    wrap_deg: float
    enter: Point
    leave: Point

    def covers(self, wheel: Wheel, angle_deg: float) -> bool:
        """Whether the belt lies on the wheel in this direction from its centre."""
        way = -1 if wheel.outside else 1
        return (way * (angle_deg - self.start_deg)) % 360 <= self.wrap_deg


@dataclass(frozen=True, slots=True)
class Pass:
    """Where a loop goes past a wheel that it does not touch there."""

    between: tuple[int, int]  # the wheels at both ends of this piece of belt; twice the same for an arc
    wheel: int
    gap: float  # mm from this piece's pitch line to the wheel's; negative when it runs through the wheel
    covered: bool  # the belt also lies on this side of the wheel, so two pieces of belt face each other


@dataclass(frozen=True)
class Loop:
    """A closed belt or chain path, drawn anticlockwise, with one contact per wheel in the order given."""

    wheels: tuple[Wheel, ...]
    contacts: tuple[Contact, ...]
    spans: tuple[float, ...]  # straight lengths, in drawing order: spans[k] leaves wheel order[k]
    order: tuple[int, ...]  # wheel indices in the order the loop visits them

    @cached_property
    def length(self) -> float:
        arcs = (
            math.radians(c.wrap_deg) * (w.length_radius or w.radius)
            for w, c in zip(self.wheels, self.contacts, strict=True)
        )
        return sum(self.spans) + sum(arcs)

    @property
    def wraps(self) -> tuple[float, ...]:
        """Degrees of contact on each wheel, in the order the wheels were given."""
        return tuple(c.wrap_deg for c in self.contacts)

    def teeth_off(self, first: int, second: int, seats: tuple[float, float], pitch: float) -> float:
        """How far a chain's rollers miss the teeth of one wheel when they sit in another's, in pitches.

        Zero is a fit, and half a pitch, either way, is the worst. Only the part of the loop that goes from
        ``first`` to ``second``, in drawing order, is looked at. ``seats`` is the direction, in degrees from
        +X, from the middle of each of the two to a place where a roller sits. A turn of a sprocket takes as
        many links as it has teeth, and the runs between are straight, so whole links have to fit from seat
        to seat. The bend in the link where a run begins is left out: at most p (1 - cos(180/T)) at each end,
        which is 0.01 mm for #25 chain on 48 teeth and 0.12 mm on 16.
        """

        def arc(i: int, start: float, end: float) -> float:
            w = self.wheels[i]
            return (-1 if w.outside else 1) * math.radians(end - start) * (w.length_radius or w.radius)

        def leaves(i: int) -> float:
            c = self.contacts[i]
            return c.start_deg + (-1 if self.wheels[i].outside else 1) * c.wrap_deg

        k = self.order.index(first)
        gone = arc(first, seats[0], leaves(first)) + self.spans[k]
        while (i := self.order[k := (k + 1) % len(self.order)]) != second:
            gone += arc(i, self.contacts[i].start_deg, leaves(i)) + self.spans[k]
        gone = (gone + arc(second, self.contacts[second].start_deg, seats[1])) / pitch
        return gone - round(gone)

    @cached_property
    def passes(self) -> tuple[Pass, ...]:
        """How near each straight and each arc comes to every wheel that it does not touch."""
        out = []
        for i, j in pairwise((*self.order, self.order[0])):
            start, end = self.contacts[i].leave, self.contacts[j].enter
            for k, w in enumerate(self.wheels):
                if k not in (i, j):
                    out.append(self._pass((i, j), k, _nearest(start, end, (w.x, w.y))))
        for i, (a, contact) in enumerate(zip(self.wheels, self.contacts, strict=True)):
            for k, w in enumerate(self.wheels):
                towards = math.atan2(w.y - a.y, w.x - a.x)
                if k != i and contact.covers(a, math.degrees(towards)):
                    spot = a.x + a.radius * math.cos(towards), a.y + a.radius * math.sin(towards)
                    out.append(self._pass((i, i), k, spot))
        return tuple(out)

    def _pass(self, between: tuple[int, int], wheel: int, spot: Point) -> Pass:
        w = self.wheels[wheel]
        angle = math.degrees(math.atan2(spot[1] - w.y, spot[0] - w.x))
        gap = math.hypot(spot[0] - w.x, spot[1] - w.y) - w.radius
        return Pass(between, wheel, gap, self.contacts[wheel].covers(w, angle))


class LoopError(ValueError):
    """No belt can run round these wheels as described. ``depth`` is how far it runs into one of them."""

    def __init__(self, message: str, depth: float = math.inf) -> None:
        super().__init__(message)
        self.depth = depth


NO_LOOP = (
    "a belt cannot run round these wheels in this order; check that each idler really presses on the belt, "
    "and that outside=True is set only for wheels on its back"
)


def wrap_loop(wheels: Sequence[Wheel], length: float | None = None) -> Loop:
    """The path of a tight belt or chain round two or more wheels, in the order it visits them.

    Exact plane geometry: straight tangents and circular arcs. It ignores belt stiffness and chain sag. The
    order may go either way round. When an idler sits so deep that a belt could pass on either side of it,
    this takes the path nearest to ``length``, or the shorter one.
    """
    if len(wheels) < 2:
        raise LoopError("a loop needs at least two wheels")
    found, problems = [], []
    for order in _directions(wheels):
        try:
            found.append(wrap_in_order(wheels, order))
        except LoopError as problem:
            problems.append(problem)
    if not found:  # say what is wrong with the direction that comes nearest to fitting
        raise min(problems, key=lambda p: (str(p) == NO_LOOP, p.depth))
    return min(found, key=lambda loop: loop.length if length is None else abs(loop.length - length))


def _directions(wheels: Sequence[Wheel]) -> tuple[tuple[int, ...], tuple[int, ...]]:
    forward = tuple(range(len(wheels)))
    return forward, forward[::-1]


def wrap_in_order(wheels: Sequence[Wheel], order: tuple[int, ...]) -> Loop:
    """Like :func:`wrap_loop`, for wheel indices in the order an anticlockwise loop visits them."""
    loop = trace_loop(wheels, order)
    worst = min(loop.passes, key=lambda p: p.gap, default=None)
    if worst is not None and worst.gap < -1e-6:
        i, j = worst.between
        piece = f"on wheel {i + 1}" if i == j else f"between wheels {i + 1} and {j + 1}"
        raise LoopError(
            f"the belt {piece} would run {-worst.gap:.2f} mm into wheel {worst.wheel + 1}, or into the belt "
            "on it. A belt touches each wheel on one side only: move a wheel, or use a second belt",
            depth=-worst.gap,
        )
    return loop


def trace_loop(wheels: Sequence[Wheel], order: tuple[int, ...]) -> Loop:
    """The tangents and arcs in this order, without looking whether they run into a wheel further on."""
    n = len(order)
    heading: list[float] = []
    spans: list[float] = []
    for i, j in pairwise((*order, order[0])):
        a, b = wheels[i], wheels[j]
        dx, dy = b.x - a.x, b.y - a.y
        distance = math.hypot(dx, dy)
        offset = _signed(a) - _signed(b)
        if distance <= abs(offset):
            raise LoopError(
                f"wheels {i + 1} and {j + 1} are {distance:.2f} mm apart, so no straight belt fits between "
                "them"
            )
        lean = math.asin(offset / distance)
        heading.append(math.atan2(dy, dx) + lean)
        spans.append(distance * math.cos(lean))
    contacts: list[Contact | None] = [None] * n
    turned = 0.0
    for i in range(n):
        w = wheels[order[i]]
        arrive, depart = heading[i - 1], heading[i]
        way = -1 if w.outside else 1
        wrap = (way * (depart - arrive)) % (2 * math.pi)
        if wrap > 2 * math.pi - 1e-9:
            wrap = 0.0
        turned += way * wrap
        contacts[order[i]] = Contact(
            math.degrees(arrive) - way * 90, math.degrees(wrap), _touch(w, arrive), _touch(w, depart)
        )
    done = tuple(c for c in contacts if c is not None)
    lines = [(done[i].leave, done[j].enter) for i, j in pairwise((*order, order[0]))]
    crossed = any(_cross(*lines[i], *lines[j]) for i in range(n) for j in range(i + 1, n))
    if abs(turned - 2 * math.pi) > 1e-6 or crossed:
        raise LoopError(NO_LOOP)
    return Loop(tuple(wheels), done, tuple(spans), order)


def _nearest(a: Point, b: Point, to: Point) -> Point:
    """The point of segment ab that is nearest to ``to``."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    size = dx * dx + dy * dy
    along = ((to[0] - a[0]) * dx + (to[1] - a[1]) * dy) / size if size else 0.0
    along = min(1.0, max(0.0, along))
    return a[0] + along * dx, a[1] + along * dy


def _cross(a: Point, b: Point, c: Point, d: Point) -> bool:
    """Whether segment ab crosses segment cd."""

    def side(p: Point, q: Point, r: Point) -> float:
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])

    return side(a, b, c) * side(a, b, d) < 0 and side(c, d, a) * side(c, d, b) < 0


def _signed(w: Wheel) -> float:
    return -w.radius if w.outside else w.radius


def _touch(w: Wheel, heading: float) -> Point:
    r = _signed(w)
    return w.x + r * math.sin(heading), w.y - r * math.cos(heading)


def fit_loop(
    wheels: Sequence[Wheel],
    length: float,
    move: int,
    along: tuple[float, float],
    limit: float = 200.0,
    order: tuple[int, ...] | None = None,
) -> float:
    """How far wheel ``move`` must travel along a direction for the loop to have exactly ``length``.

    Use it to place an idler or a sliding motor mount. The answer is the smallest move, and is negative
    when it goes against ``along``. The belt stays on the side of each wheel where it is at the start. When it
    could be on either side there, ``order`` says which: that of the :class:`Loop` it comes from. Raises
    :class:`LoopError` when nothing within ``limit`` mm fits.
    """
    size = math.hypot(*along)
    if size == 0:
        raise LoopError("the direction to move in cannot be zero")
    ux, uy = along[0] / size, along[1] / size

    def error(order: tuple[int, ...], distance: float) -> float | None:
        moved = list(wheels)
        w = moved[move]
        moved[move] = replace(w, x=w.x + ux * distance, y=w.y + uy * distance)
        try:
            return wrap_in_order(moved, order).length - length
        except LoopError:
            return None

    both = _directions(wheels)
    orders = [o for o in both if error(o, 0.0) is not None] or both
    orders = [order] if order else orders
    found = list[float]()
    for o in orders:
        off = partial(error, o)
        # First the way in which it gets better: past what that finds, the other one need not be tried.
        for way in sorted((limit, -limit), key=lambda w, off=off: abs(off(w / STEPS) or math.inf)):
            fit = _first_zero(off, way, min(map(abs, found), default=limit))
            if fit is not None:
                found.append(fit)
    if not found:
        raise LoopError(f"moving wheel {move + 1} up to {limit:g} mm does not give a {length:.2f} mm loop")
    return min(found, key=abs)


STEPS = 200  # in which fit_loop looks for a place


def _first_zero(error: Callable[[float], float | None], limit: float, most: float) -> float | None:
    """The first distance on the way from 0 to ``limit`` where ``error`` is zero, if it is near enough.

    None means that no loop fits before ``most`` mm.
    """
    a, ea = 0.0, error(0.0)
    for i in range(1, STEPS + 1):
        if abs(a) > most:
            return None
        b = limit * i / STEPS
        eb = error(b)
        low, high, start, end = a, b, ea, eb
        if start is None and end is not None:  # the loop becomes possible somewhere in this step
            low = _halve(a, b, lambda d: error(d) is None)[1]
            start = error(low)
        elif start is not None and end is None:
            high = _halve(a, b, lambda d: error(d) is not None)[0]
            end = error(high)
        if start == 0:
            return low
        if start is not None and end is not None and start * end <= 0:
            rising = end > start
            spot = _halve(low, high, lambda d, up=rising: ((error(d) or 0.0) < 0) == up)[1]
            if abs(error(spot) or 0.0) < 1e-6:
                return spot
        a, ea = b, eb
    return None


def _halve(a: float, b: float, like_a: Callable[[float], bool], times: int = 60) -> tuple[float, float]:
    """Closes in on the place between a and b where ``like_a`` stops being true."""
    for _ in range(times):
        middle = (a + b) / 2
        if like_a(middle):
            a = middle
        else:
            b = middle
    return a, b


# Adjusters ------------------------------------------------------------------------------------------------


def pushes(loop: Loop, wheel: int) -> Point:
    """The way in which a wheel pushes on its loop, as a unit vector from its middle."""
    contact, way = loop.contacts[wheel], -1 if loop.wheels[wheel].outside else 1
    middle = math.radians(contact.start_deg + way * contact.wrap_deg / 2)
    return math.cos(middle), math.sin(middle)


def take_up(
    wheels: Sequence[Wheel],
    idler: int,
    length: float,
    pressed: Point,
    released: Point,
    room: Callable[[Pass], float] = lambda past: 0.0,
    *,
    slack: float = 0.0,
    tight: float = 0.0,
    order: tuple[int, ...] | None = None,
) -> tuple[float, float]:
    """How much closer together, and how much further apart, two wheels may be than given, in mm.

    ``wheels`` are those two and an ``idler``, which can go from ``released`` to where it is ``pressed``
    furthest into the loop. Further back than where the idler just touches the loop it makes no difference.
    On the way in it may bring the loop too near to a wheel or to the rest of itself: it is of no use past
    there. ``room`` is how much each :class:`Pass` needs.

    ``slack`` and ``tight`` are what the loop allows by itself: how much closer together and further apart
    two wheels may be than where it is exactly tight. That is twice as much length, one time for each run, and
    an idler takes none of it away. So the loop may be that much too long with the idler pressed in, and that
    much too short with the idler back. An idler can also be taken off, so it never makes the answer smaller.
    ``order`` is as in :func:`fit_loop`.
    """
    first, last = (w for i, w in enumerate(wheels) if i != idler)
    second, drawn = wheels.index(last), wheels[idler]
    way = last.x - first.x, last.y - first.y
    order = order or wrap_loop(wheels, length).order

    def there(at: Point) -> list[Wheel]:
        return [replace(w, x=at[0], y=at[1]) if i == idler else w for i, w in enumerate(wheels)]

    def presses(share: float) -> float | None:
        """How far the last wheel moves away, with the idler this far on its way in. None: it cannot be."""
        at = drawn.x + share * (pressed[0] - drawn.x), drawn.y + share * (pressed[1] - drawn.y)
        try:
            far = fit_loop(there(at), length - 2 * slack, second, way, order=order)
            each = far / math.hypot(*way)
            moved = replace(last, x=last.x + each * way[0], y=last.y + each * way[1])
            loop = wrap_in_order([moved if i == second else w for i, w in enumerate(there(at))], order)
        except LoopError:
            return None
        return None if any(p.gap < room(p) for p in loop.passes) else far

    try:
        alone = fit_loop([first, last], length, 1, way)
    except LoopError:
        alone = 200.0  # mm: further than fit_loop looks
    try:
        apart = min(alone + tight, fit_loop(there(released), length + 2 * tight, second, way, order=order))
    except LoopError:  # there it does not touch the loop
        apart = alone + tight
    if (nearer := presses(1.0)) is None:
        nearer = presses(_halve(0.0, 1.0, lambda s: presses(s) is not None, 12)[0])
    closer = -(nearer or 0.0)
    if alone - slack <= apart and alone + tight >= -closer:  # no gap between with the idler and without it
        closer, apart = max(closer, slack - alone), max(apart, alone + tight)
    return closer, apart


# Two wheels -----------------------------------------------------------------------------------------------


def belt_length(teeth_a: int, teeth_b: int, pitch: float, center_distance: float) -> float:
    """Pitch length of the belt that is exactly tight at this centre distance. Divide by pitch for teeth."""
    return wrap_loop(
        [Wheel.pulley(0, 0, teeth_a, pitch), Wheel.pulley(center_distance, 0, teeth_b, pitch)]
    ).length


def belt_center_distance(teeth_a: int, teeth_b: int, belt_teeth: float, pitch: float) -> float:
    """Exact centre distance for two pulleys and one belt.

    Solves ``N p = 2 C cos(f) + pi (D + d) / 2 + f (D - d)`` with ``sin(f) = (D - d) / 2C`` (Gates, Light
    Power and Precision manual). This adds nothing for tension. REV cuts its ratio plates at this distance.
    """
    small, large = sorted((pulley_pitch_diameter(teeth_a, pitch), pulley_pitch_diameter(teeth_b, pitch)))
    c = _solve_center(small, large, small, large, belt_teeth * pitch)
    if c is None:
        raise LoopError(f"a {belt_teeth:g}-tooth belt is too short for {teeth_a}T and {teeth_b}T pulleys")
    return c


def chain_length(teeth_a: int, teeth_b: int, pitch: float, center_distance: float) -> float:
    """Chain length in pitches (links, counting inner and outer) for a tight loop. Usually not whole."""
    loop = wrap_loop(
        [Wheel.sprocket(0, 0, teeth_a, pitch), Wheel.sprocket(center_distance, 0, teeth_b, pitch)]
    )
    return loop.length / pitch


def chain_center_distance(teeth_a: int, teeth_b: int, links: int, pitch: float) -> float:
    """Exact centre distance for two sprockets and a chain of ``links`` pitches.

    Counts one link per tooth passed. It agrees with the closed form in the REV documentation to 0.001 in.
    ``links`` must be even unless the chain has a half link.
    """
    n, big = sorted((teeth_a, teeth_b))
    c = _solve_center(
        sprocket_pitch_diameter(n, pitch),
        sprocket_pitch_diameter(big, pitch),
        n * pitch / math.pi,
        big * pitch / math.pi,
        links * pitch,
    )
    if c is None:
        raise LoopError(f"{links} links of chain are too short for {teeth_a}T and {teeth_b}T sprockets")
    return c


def even_links(links: float) -> int:
    """The nearest even number of links. A chain without a half link must have an even count."""
    return 2 * round(links / 2)


def _solve_center(d: float, big: float, arc_d: float, arc_big: float, length: float) -> float | None:
    """Newton's method from the right, where the length is a convex, rising function of C."""
    lowest = (big - d) / 2
    if length <= math.pi * arc_big + 1e-9:
        return None
    c = length / 2 + lowest
    for _ in range(100):
        lean = math.asin(min(1.0, lowest / c))
        error = 2 * c * math.cos(lean) + math.pi * (arc_big + arc_d) / 2 + lean * (arc_big - arc_d) - length
        step = error / (2 * math.cos(lean))
        c -= step
        if c <= lowest:
            return None
        if abs(step) < 1e-10:
            return c
    return c


def wrap_angle(diameter: float, other_diameter: float, center_distance: float) -> float:
    """Degrees of belt or chain contact on the wheel of ``diameter``. It is under 180 on the smaller one."""
    lean = (diameter - other_diameter) / (2 * center_distance)
    if abs(lean) >= 1:
        raise LoopError(f"a centre distance of {center_distance:.2f} mm puts one wheel inside the other")
    return 180 + 2 * math.degrees(math.asin(lean))


def teeth_in_mesh(teeth: int, wrap_deg: float) -> int:
    """Whole teeth touching the belt or chain, rounded down as Gates does."""
    return math.floor(teeth * wrap_deg / 360 + 1e-6)


# Belt tension ---------------------------------------------------------------------------------------------


@dataclass(frozen=True, slots=True)
class BeltTension:
    """Forces in newtons for a belt under load."""

    effective: float  # the pull that carries the torque: tight side minus slack side
    static: float  # set this in each span before running
    tight: float
    slack: float
    shaft_load: float  # pull on each shaft, towards the other one


def belt_tension(
    torque_nm: float,
    pitch_diameter: float,
    *,
    wrap_deg: float = 180.0,
    static: float | None = None,
    minimum_static: float = 0.0,
) -> BeltTension:
    """Belt forces for a torque at the pulley of ``pitch_diameter``.

    Without ``static``, uses Gates' installation tension ``1.21 Q / d`` per span (Formula 1 in the Light
    Power and Precision manual), but not less than ``minimum_static``. Gates adds a term for belt speed that
    is left out here: 1.2 N at 1000 ft/min for a 15 mm HTD 5M belt, growing with speed squared. When running,
    one span gains half the effective pull and the other loses it. A negative ``slack`` means the belt has
    gone slack and can jump teeth.
    """
    if pitch_diameter <= 0:
        raise ValueError("the pitch diameter must be positive")
    pull = 2 * abs(torque_nm) * 1000 / pitch_diameter
    installed = static if static is not None else max(1.21 * pull / 2, minimum_static)
    tight, slack = installed + pull / 2, installed - pull / 2
    load = math.sqrt(max(0.0, tight**2 + slack**2 - 2 * tight * slack * math.cos(math.radians(wrap_deg))))
    return BeltTension(pull, installed, tight, slack, load)


# Ratings --------------------------------------------------------------------------------------------------

HTD_5M, GT2_3M, RT25 = "HTD 5M", "GT2 3M", "RT25"

RATING_TABLES: Mapping[str, str] = {HTD_5M: "gates.5m-htd-rating", GT2_3M: "gates.3mgt-rating"}


RT25_GUIDE = 2.0  # how far RT25 may be over the guide before it is called overloaded. Our estimate


@dataclass(frozen=True, slots=True)
class BeltRating:
    """``utilisation`` is load over rating, 1.0 at the limit. It is None when ``problem`` says why.

    ``guide`` then compares the load with the nearest rating there is, which ``guide_basis`` names.
    ``overloaded`` is None when neither of them can tell.
    """

    utilisation: float | None
    allowed_torque_nm: float | None  # at the small pulley, after the service factor
    basis: str
    problem: str = ""
    note: str = ""
    guide: float | None = None
    guide_basis: str = ""
    overloaded: bool | None = None


def rate_belt(
    profile: str,
    *,
    width: float,
    belt_teeth: int,
    small_teeth: int,
    teeth_meshed: int,
    torque_nm: float,
    speed_rpm: float,
    service_factor: float | None = None,
) -> BeltRating:
    """Compare a load with the Gates torque table. ``torque_nm`` and speed are at the *small* pulley.

    Rating = table x width factor x length factor x teeth-in-mesh factor / service factor. The table is
    interpolated between tooth counts and speeds, and the lowest speed row is used below it. The service
    factor defaults to the top of Gates' recommended range.

    A drive outside the table has no rating. Its ``guide`` uses the nearest entry that is certain to be too
    high: ratings fall with a smaller pulley, a shorter or narrower belt, fewer teeth in mesh and more speed.

    These ratings are for industrial drives that run for years, so a value over 1 means short life and not
    sudden failure. The belts FRC suppliers sell are not all made by Gates. RT25 has no published rating, so
    its guide is a slightly wider HTD 5M belt on pulleys of the same diameter.
    """
    table_id = RATING_TABLES.get(profile)
    if table_id is None or table_id not in catalog():
        none = BeltRating(
            None, None, "no vendor rating", f"nobody publishes a load rating for {profile} belts"
        )
        if profile != RT25:
            return none
        size = component("rev.rt25-belt").get("pitch") / component(RATING_TABLES[HTD_5M]).get("pitch")
        like = rate_belt(
            HTD_5M, width=width, belt_teeth=round(belt_teeth * size), small_teeth=round(small_teeth * size),
            teeth_meshed=math.floor(teeth_meshed * size), torque_nm=torque_nm, speed_rpm=speed_rpm,
            service_factor=service_factor,
        )  # fmt: skip
        guide = like.guide if like.utilisation is None else like.utilisation
        if guide is None:
            return none
        far = True if guide > RT25_GUIDE else False if guide <= 1 else None
        basis = "what Gates allows for a wider HTD 5M belt on pulleys of this size"
        return replace(none, guide=guide, guide_basis=basis, overloaded=far)
    table = component(table_id)
    gaps: list[str] = []
    smallest = table.get("minimum_recommended_grooves")
    if small_teeth < smallest:
        gaps.append(
            f"Gates rates nothing smaller than {smallest:.0f}T; this drive has a {small_teeth}T pulley"
        )
    if teeth_meshed < 3:
        gaps.append(f"only {teeth_meshed} teeth in mesh; Gates says to redesign the drive")
    widths = {float(k): v for k, v in table.table("width_multipliers").items()}
    if width not in widths:
        gaps.append(f"Gates lists no {width:g} mm wide belt in this table")
    lengths = table.table("length_factors")
    length = in_range(lengths, belt_teeth)
    if length is None:
        ends = [int(n) for k in lengths for n in str(k).rstrip("+").split("-")]
        limit = f"starts at {min(ends)}T" if belt_teeth < min(ends) else f"ends at {max(ends)}T"
        gaps.append(f"Gates gives no length factor for a {belt_teeth}T belt; its table {limit}")
        length = in_range(lengths, min(ends)) if belt_teeth < min(ends) else None
    base = _table_torque(table_id, small_teeth, speed_rpm)
    if base is None:
        gaps.append(f"{small_teeth}T at {speed_rpm:.0f} rpm is outside the Gates table")
        speeds = [0, *(r["rpm"] for r in table.record.options if r["rpm"] <= abs(speed_rpm))]
        rows = (_table_torque(table_id, max(small_teeth, int(smallest)), rpm) for rpm in speeds)
        base = min(t for t in rows if t is not None)
    meshed = {int(k): v for k, v in table.table("teeth_in_mesh_factors").items()}
    mesh = meshed[min(max(teeth_meshed, min(meshed)), max(meshed))]
    across = min((v for w, v in widths.items() if w >= width), default=None)
    service = service_factor or max(table.table("recommended_service_factor"))
    note = (
        "upper guide: the supplier does not say its GT2 belt is this Gates belt" if profile == GT2_3M else ""
    )
    used = allowed = None
    if length is not None and across is not None:
        allowed = base * across * length * mesh / service
        used = abs(torque_nm) / allowed
    if not gaps:
        over = used is not None and used > 1
        basis = f"{table.name}, service factor {service:g}"
        return BeltRating(used, allowed, basis, "", note, overloaded=over)
    over = True if used is not None and used > 1 else None  # the real rating is lower still
    most = "the most that the Gates table could allow this belt"
    return BeltRating(None, None, table.name, gaps[0], note, used, most if used else "", over)


def _table_torque(table_id: str, teeth: int, speed_rpm: float) -> float | None:
    """Table torque in N-m, interpolated. None outside the table; the largest pulley covers bigger ones."""
    table = component(table_id)
    grooves = [float(g) for g in table.table("small_sprocket_grooves_of_table")]
    rows = sorted(table.record.options, key=lambda r: r["rpm"])
    if teeth < grooves[0] or abs(speed_rpm) > rows[-1]["rpm"]:
        return None

    def at(row: Mapping) -> float | None:
        torques = row["torque_lb_in"]
        i = 0
        while i + 1 < len(grooves) and grooves[i + 1] <= teeth:
            i += 1
        if i >= len(torques):
            return None
        if i + 1 == len(grooves) or grooves[i] == teeth:
            return lbf_in(torques[i])
        if i + 1 >= len(torques):
            return None
        part = (teeth - grooves[i]) / (grooves[i + 1] - grooves[i])
        return lbf_in(torques[i] + part * (torques[i + 1] - torques[i]))

    speed = max(abs(speed_rpm), rows[0]["rpm"])
    low = max((r for r in rows if r["rpm"] <= speed), key=lambda r: r["rpm"])
    high = min((r for r in rows if r["rpm"] >= speed), key=lambda r: r["rpm"])
    a, b = at(low), at(high)
    if a is None or b is None:
        return None
    if high["rpm"] == low["rpm"]:
        return a
    return a + (b - a) * (speed - low["rpm"]) / (high["rpm"] - low["rpm"])


def in_range(table: Mapping, value: float) -> float | None:
    """The entry of a ``{"70-87": 0.8, "219+": 1.2}`` table whose range holds ``value``.

    Each range starts at its first number and runs to where the next one starts, so no value falls
    between two ranges.
    """
    starts = sorted((float(str(k).rstrip("+").split("-")[0]), str(k), v) for k, v in table.items())
    found = None
    for start, key, entry in starts:
        if value >= start:
            end = float(key.split("-")[1]) if "-" in key else math.inf
            found = entry
            last = key == starts[-1][1]
            if last and value > end:
                return None
    return found


def center_distance_tolerance(belt_pitch_length: float) -> Sourced:
    """How much the centre distance can vary, plus or minus, because belts are not all exactly as long.

    From Gates table 11. The catalog table is keyed by belt length in mm.
    """
    source = component(RATING_TABLES[HTD_5M])
    try:
        found = in_range(source.table("center_distance_tolerance"), belt_pitch_length)
    except MissingDataError:
        return Sourced.unknown("the Gates centre distance tolerance table is not in the catalog")
    if found is None:
        return Sourced.unknown(f"Gates gives no tolerance for a {belt_pitch_length:.0f} mm belt")
    record = source.record.values["center_distance_tolerance"]
    cited = source.record.sources.get(record.source or "")
    from frccad.values import Source

    where = Source(cited.url, cited.kind, cited.retrieved.isoformat()) if cited else None
    return Sourced(float(found), record.status, where, "Gates, centre distance tolerance", "length")


def static_tension(profile: str, width: float, which: str = "general") -> Sourced:
    """Gates' installation tension per span in newtons. ``which`` is ``"general"`` or ``"minimum"``."""
    table_id = RATING_TABLES.get(profile)
    if table_id is None:
        return Sourced.unknown(f"nobody publishes an installation tension for {profile} belts")
    name = f"{which}_static_tension_per_span"
    values = {float(k): v for k, v in component(table_id).table(name).items()}
    if width not in values:
        return Sourced.unknown(f"Gates lists no tension for a {width:g} mm wide {profile} belt")
    return Sourced(values[width], component(table_id).record.values[name].status, note="Gates, per span")
