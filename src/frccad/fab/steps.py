"""The words of a job card: what to fetch, what to do in which order, and what to check at the end.

``plan_work(part, guides, team)`` returns a :class:`WorkPlan`. The order is chosen so that nothing done
later spoils something done earlier: holes are drilled while both ends are still square, because the end is
what every guide is pushed against, and angled ends are cut after that. Lathe work comes before drilling,
because facing an end moves the place that every hole is measured from. A plate is drilled as a square blank
and gets its shape last. A shaft is marked before the lathe, while its two ends still have to be told apart.
"""

from __future__ import annotations

import math
from collections.abc import Iterator, Mapping, Sequence
from dataclasses import dataclass, field
from typing import Any

from frccad.checks.manufacturing import (
    LARGE_HOLE,
    drill_for,
    family,
    fastener_words,
    position_needed,
    thread,
)
from frccad.core.features import MadePart
from frccad.fab.drawings import miter_words, stock_lines
from frccad.fab.fits import Loop, PartUse, Seat, Through, called, tags_of
from frccad.fab.fixtures import MiterGuide
from frccad.fab.guides import DrillGuide, PlateGuide, Setup, Station, TubeGuide
from frccad.fab.planning import (
    clamps_reach,
    drilled_by,
    far_wall_error,
    group_error,
    not_drilled,
    place_error,
    placed_errors,
    shafts_error,
    turned_error,
    why_no_guide,
    work_depth,
)
from frccad.fab.sheets import both, inches
from frccad.fab.shop import (
    HoleRow,
    as_drilled,
    datum,
    face_limits,
    hole_table,
    is_drilled_on_lathe,
    is_drilled_with_guide,
    is_shaped,
    place_list,
    tag_list,
)
from frccad.fab.templates import has_template
from frccad.generators.fastening import roomy_hole
from frccad.parts.curved_sheet import FlatSheet
from frccad.parts.rollers import SiliconeSleeve
from frccad.parts.spacers import TurnedSpacer
from frccad.parts.stock import HexShaft, Plate, RectTube, TappedEnd, TurnedEnd
from frccad.team.profile import Accuracy, TeamProfile
from frccad.units import inch, to_inch

# Minutes, guessed by the author and not measured in any shop. They only help to plan an evening.
ANY_PRESS = inch(3)  # a hole nearer to an edge than this is within reach of every drill press
FETCH, PER_CUT, PER_GUIDE_SETUP, PER_HOLE, PER_LARGE_HOLE, PER_TAP, PER_LATHE_FEATURE = 10, 6, 5, 1, 6, 2, 12


@dataclass(frozen=True, slots=True)
class Step:
    """One thing to do. ``picture`` names the picture that belongs beside it."""

    title: str
    words: str
    picture: str = ""


@dataclass(frozen=True, slots=True)
class WorkPlan:
    tools: list[str]
    drills: list[str]
    taps: list[str]
    printed: list[str]  # guides and what goes into them
    steps: list[Step]
    checks: list[tuple[str, str]]  # (what to measure, what it must be)
    safety: list[str]
    minutes: int
    unguided: list[str] = field(default_factory=list)  # holes, or walls of holes, that no guide covers
    said: list[str] = field(default_factory=list)  # what the part itself says to whoever makes it
    stop: list[str] = field(default_factory=list)  # why some holes must not be drilled in any way we have


def plan_work(
    part: MadePart,
    guides: Sequence[tuple[str, DrillGuide | MiterGuide]],
    team: TeamProfile,
    use: PartUse | None = None,
) -> WorkPlan:
    """``guides`` are (file name, guide) pairs, in the order they are used.

    ``use`` says what the part is bolted to. With it the plan names the holes that are drilled through another
    part. Without it the plan can only ask whether there is one.
    """
    rows = hole_table(part)
    through = drilled_through(part, use, team)
    later = {t for x in through for t in x.later}
    drilling = [(n, g) for n, g in guides if isinstance(g, DrillGuide)]
    miters = [(n, g) for n, g in guides if isinstance(g, MiterGuide)]
    turned = {r.tag for r in rows if is_drilled_on_lathe(part, r.hole)}
    done = {d for _, g in drilling for s in g.setups for d in drilled_by(part, g, s)}
    loose = [(tag, face) for tag, face in not_drilled(part, done) if tag not in turned | later]
    too_far = _too_far(part, use, [g for _, g in drilling], {tag for tag, _ in loose}, team)
    loose = [(tag, face) for tag, face in loose if tag not in too_far]
    steps = [*_cut(part, bool(drilling)), *_mark(part, rows)]
    steps += _lathe(part, [r for r in rows if r.tag in turned])
    if rows and family(part.material) == "polycarbonate":
        steps.append(_speeds())
    if use is None:
        steps += _through_the_mate(rows, drilling, {tag for tag, _ in loose}, team)
    centers = [
        g.setups[0].tags[0] for _, g in drilling
        if g.setups[0].locate == "hole" and not _pin(g, g.setups[0])
    ]  # fmt: skip
    errors = placed_errors(part, [g for _, g in drilling], team)
    if centers:
        steps.append(_centers([*centers, *(tag for tag, _ in loose)]))
    for place in _in_order(drilling):
        steps.append(
            _on_a_line(part, rows, team, use, errors, *place)
            if place[2].locate == "hole"
            else _guided(part, rows, team, *place)
        )
    finish = _finish(part, rows, drilling)
    steps += finish if not through else []
    pins = _pins(through, {tag for tag, _ in loose})
    if loose:
        steps.append(_by_hand(part, rows, loose, team, pins, punched=bool(centers)))
    if through:  # another part is pinned at a hole that still has its pilot size
        steps += [*(_through(part, x) for x in through), *_open_pins(rows, pins), *finish]
    steps += _tap(part, rows)
    steps += _outline(part)
    steps += _miters(part, miters)
    if not isinstance(part, SiliconeSleeve):
        holes = " and both sides of every hole" if rows else ""
        inside = ", inside the tube too where you can reach" if _form(part).endswith("tube") else ""
        words = f"File or deburr every edge{holes}{inside}. Blow or brush the chips out."
        steps.append(Step("Take off the sharp edges", words))
    if use:
        steps += _with_others(part, rows, use, [g for _, g in drilling], team)
    if isinstance(part, FlatSheet):
        words = (
            f"{part.how_it_curves} Put the screws in one row at a time, from one end to the other. Have a "
        )
        words += "second person hold the free end, because it springs back."
        steps.append(Step("Leave it flat until it goes on the robot", words))
    check = "Go through the checklist. Write the part number and version on the part."
    if firsts := [x.other for x in (use.plan if use else ()) if x.how == "first"]:
        check += (
            f" Then give it to whoever makes {_and(firsts)}: that is drilled through the holes of this part."
        )
    steps.append(Step("Check it", check))
    threads = {r.hole.hole.thread for r in rows if r.hole.hole.thread}
    end_taps = [t for t in (part.start_tap, part.end_tap) if t] if isinstance(part, HexShaft) else []
    return WorkPlan(
        tools=_tools(part, rows, [g for _, g in guides], bool(loose), use),
        drills=_drills(part, rows, drilling, end_taps, use, through),
        taps=[f"{t} tap, with {_coolant(part)}" for t in sorted(threads | {t.thread for t in end_taps})],
        printed=_printed(guides), steps=steps,
        checks=_checks(part, rows, team, use, [g for _, g in drilling]),
        safety=_safety(part, rows, use),
        minutes=_minutes(part, rows, drilling), unguided=[place_list([p]) for p in loose],
        said=shop_notes(part),
        stop=[*dict.fromkeys(too_far.values()), *_loose_loops(part, use, [g for _, g in drilling], team)],
    )  # fmt: skip


def shop_notes(part: MadePart) -> list[str]:
    """The lines that a part has for its own job card. One text counts as one line."""
    said: Any = part.shop_notes()
    return [said] if isinstance(said, str) else [str(line) for line in said]


def _form(part: MadePart) -> str:
    return str(part.stock().get("form", ""))


@dataclass(frozen=True, slots=True)
class DrilledThrough:
    """Holes that get their place from another part, because no guide is good enough for their screws."""

    rule: Through
    # Each time: a hole that is there, those drilled then, and how the other part lies
    places: list[tuple[HoleRow, list[HoleRow], Seat]]

    @property
    def later(self) -> list[str]:
        """The labels of the holes that no guide drills."""
        return [r.tag for _, rows, _ in self.places for r in rows]


def drilled_through(part: MadePart, use: PartUse | None, team: TeamProfile) -> list[DrilledThrough]:
    """The holes to drill through a part that is made first.

    The first hole of each group is drilled like any other, and shows where the other part goes.
    """
    if use is None:
        return []
    rows = hole_table(part)
    guide = team.accuracy[Accuracy.GUIDE].value
    plan = []
    for t in use.plan:
        needs = [w for g in t.groups for i in g if (w := use.holes[i].within) is not None]
        if t.how == "through" and needs and min(needs) < guide:
            plan.append((t, [tags_of(part, rows, g) for g in t.groups]))
    of = {r.tag: r for r in rows}
    done = {tags[0] for _, groups in plan for tags in groups}
    out = []
    for t, groups in plan:
        places = []
        seats = t.seats or [Seat()] * len(groups)
        for tags, seat in zip(groups, seats, strict=True):
            rest = [of[x] for x in tags if x not in done]
            done |= set(tags)
            if rest:
                places.append((of[tags[0]], rest, seat))
        if places:
            out.append(DrilledThrough(t, places))
    return out


def must_fit(part: MadePart, use: PartUse) -> list[tuple[float, list[str], Through, int]]:
    """Every bolt pattern that meets threads that a maker has cut: how far each of its holes may be off, the
    labels of its holes, its rule, and which group of that rule it is."""
    rows = hole_table(part)
    return [
        (room, tags_of(part, rows, g), t, n)
        for t in use.plan
        if t.how == "try" and (room := use.room(t)) is not None
        for n, g in enumerate(t.groups)
    ]


def _too_far(
    part: MadePart, use: PartUse | None, guides: Sequence[DrillGuide], by_hand: set[str], team: TeamProfile
) -> dict[str, str]:
    """Why holes for bought threads must not be made, by label: only hand marks would place them.

    Nobody should find that out when the plate is drilled and a screw does not start.
    """
    out: dict[str, str] = {}
    paper = team.accuracy[Accuracy.HAND].value
    for room, tags, t, _ in must_fit(part, use) if use else ():
        if room < group_error(part, guides, tags, team) and not by_hand.isdisjoint(tags):
            why, what = why_no_guide(part, tags, team)
            words = (
                f"Do not make {tag_list(tags)} by hand marks alone. They must fit the threads of {t.other}: "
                f"each must be within {both(room)} of its place, and a hand mark is only good to "
                f"{both(paper)}. No printed guide holds them{f': {why}' if why else ''}. Show this to a "
                f"mentor before you cut anything. The designer has to {what or 'find out why'}."
            )
            out |= dict.fromkeys(tags, words)
    return out


def _loose_loops(
    part: MadePart, use: PartUse | None, guides: Sequence[DrillGuide], team: TeamProfile
) -> list[str]:  # fmt: skip
    """Belts and chains whose shafts these holes may put further from their place than anything takes up."""
    rows, out = hole_table(part), []
    for loop in (x for x in use.loops if x.needs) if use else ():
        kind, least = "belt" if loop.belt else "chain", min(loop.low, loop.high)
        holds = [tags_of(part, rows, s) for s in loop.shafts]
        if least < 0:
            way = "far apart" if loop.high < loop.low else "close together"
            why = f"Its two shafts are drawn {both(-least)} too {way}"
            what = "move one of them"
        elif len(holds) < 2:  # another part has the other shaft, and nobody knows how well the two meet
            if loop.by:
                continue  # the checklist says how far it reaches
            why, what = "Nothing can adjust it, and one of its shafts sits in another part", _cure(loop)
        elif (off := shafts_error(part, guides, holds[0], holds[1], team)) > least:
            by = f"Its {_short_name(loop.by)} takes up no more" if loop.by else "Nothing can adjust it"
            why = f"{by}, and these holes can put them {both(off)} off"
            what = _cure(loop)
        else:
            continue
        out.append(
            f"The {kind} {loop.name!r} may not fit. Its two shafts must be {loop.needs} apart. {why}. Show "
            f"this to a mentor before you cut anything. The designer has to {what}: see "
            "docs/guides/mechanisms.md."
        )
    return out


def _cure(loop: Loop) -> str:
    """What a designer can do about a belt or a chain that does not surely fit."""
    if loop.by:
        return "bring its two shafts nearer together, so that one printed guide drills the holes for both"
    if loop.belt:
        return "give it an idler on a screw that can move"
    return (
        "bring its two shafts nearer together, so that one printed guide drills the holes for both, or to "
        "give it something that takes up its slack, such as a printed cam"
    )


def _pins(through: Sequence[DrilledThrough], by_hand: set[str]) -> dict[str, float]:
    """Holes marked by hand where a part with smaller holes is pinned, each with the size that it gets first.

    In a hole of its full size the pin, which fits the other part, would be loose.
    """
    out: dict[str, float] = {}
    for x in through:
        for first, _, _ in x.places:
            if x.rule.then == "open" and x.rule.hole and first.tag in by_hand:
                out[first.tag] = min(x.rule.hole, out.get(first.tag, x.rule.hole))
    return out


def _open_pins(rows: Sequence[HoleRow], pins: Mapping[str, float]) -> list[Step]:
    if not pins:
        return []
    text = "; ".join(f"{r.tag} to {r.drill}, {r.how_deep}" for r in rows if r.tag in pins)
    return [Step(f"Open {tag_list(list(pins))} to size", f"Nothing is pinned there any more. Drill {text}.")]


def _on_lathe(part: MadePart) -> bool:
    return any(p.value.startswith("lathe") for p in part.processes())


def _coolant(part: MadePart) -> str:
    """What goes on a drill or a tap. Oil makes polycarbonate crack, often days later."""
    known = {"aluminum": "cutting fluid", "polycarbonate": "water or air, and no oil"}
    return known.get(family(part.material), f"the coolant that suits {part.material}")


# Steps ------------------------------------------------------------------------------------------------


def _cut(part: MadePart, guides: bool) -> list[Step]:
    lines = dict(stock_lines(part))
    form = _form(part)
    if form == "sheet":
        words = f"Take {lines['Stock']}. Cut a blank {lines['Blank size']}."
        if family(part.material) == "polycarbonate":
            words += " Leave the film on until the part goes on the robot."
        words += " Two edges that meet must be straight and square: every hole is measured from them."
        if is_shaped(part):
            words += " Do not cut the shape yet, because the blank is easier to measure and to clamp."
        return [Step("Cut the blank", words)]
    if isinstance(part, SiliconeSleeve):
        return [
            Step(
                "Cut the sleeve",
                f"Take {lines['Stock']}. Cut a piece {lines['Cut length']} long, square, with a sharp knife "
                "on a board. This length is an estimate, so cut it a little long.",
            ),
            Step("Fit it", f"Pull it over the roller. Trim it to {both(part.length)} on the roller."),
        ]
    if form == "round bar":
        words = (
            f"Take {lines['Stock']}. Saw off a piece {lines['Saw to']} long. The lathe takes the rest off."
        )
        return [Step("Cut a piece of bar", words)]
    long = " The length is to the long point of the angled end." if _angled(part) else ""
    size = f"{lines.get('Saw to') or lines['Cut length']} long"
    if "Saw to" in lines:
        long = f" The lathe takes it down to {both(float(part.stock()['length']))} when it faces the ends."
    return [
        Step(
            "Cut it square to length",
            f"Take {lines['Stock']}. Check its size with calipers. Clamp a stop block to the saw fence and "
            f"cut it square, {size}.{long} Take the burr off both ends"
            f"{', or the end stop of a guide will not sit flat.' if guides else '.'}",
        )
    ]


def _angled(part: MadePart) -> bool:
    return isinstance(part, RectTube) and any(c and c.angle for c in (part.start_cut, part.end_cut))


def _mark(part: MadePart, rows: Sequence[HoleRow]) -> list[Step]:
    form = _form(part)
    title = "Mark the ends and the faces"
    if form == "sheet":
        d = datum(part, "top")
        words = (
            f"Pick the good face and write TOP on it. Write {d.end.upper()} and {d.edge.upper()} on the two "
            "square edges that match the drawing. Everything is measured from those two edges."
        )
        (left, right), (low, high) = face_limits(part, "top")
        if abs((right - left) - (high - low)) > 0.5:  # else nobody can tell the sides apart by measuring
            long, size = (d.edge, right - left) if right - left > high - low else (d.end, high - low)
            words += f" The {long.upper()} is a longer side, {both(size)} long."
        if isinstance(part, FlatSheet):
            words += " TOP will be the inside of the curve."
        return [Step("Mark the edges", words)]
    if form == "rectangular tube":
        words = (
            "Write START on one end. Look at the tube from that end and write TOP, LEFT, RIGHT and BOTTOM as "
            "the small end view on the drawing shows. A mirrored part is the usual mistake, and it "
            "happens here."
        )
        return [Step(title, words)]
    if isinstance(part, HexShaft):
        words = f"{_shaft_ends(part)} {_round_the_part(rows, 'flat')}".strip()
        if _on_lathe(part):
            words += " Write on the flats, clear of the parts that the lathe cuts."
        return [Step(title, words)]
    if form == "round tube" and rows:
        words = (
            f"Write START on one end. {_round_the_part(rows, 'quarter turn')} Scribe each of these lines "
            "along the tube, with a piece of angle laid on it as a ruler."
        )
        return [Step(title, words)]
    return []


def _shaft_ends(part: HexShaft) -> str:
    """Which end is START, by what the lathe makes of it."""

    def will_be(turn: TurnedEnd | None, tap: TappedEnd | None) -> str:
        out = [f"turned to {inches(turn.diameter)} in for {inches(turn.length)} in"] if turn else []
        out += [f"tapped {tap.thread}"] if tap else []
        return " and ".join(out)

    start, end = will_be(part.start_turn, part.start_tap), will_be(part.end_turn, part.end_tap)
    if start == end:
        return "Write START on one end and END on the other."
    first = f"the end that will be {start}" if start else "the end that stays plain"
    last = f"the end that will be {end}" if end else "the end that stays plain"
    return f"Write START on {first}, and END on {last}."


def _round_the_part(rows: Sequence[HoleRow], step: str) -> str:
    """How to number the flats or the sides that have holes. They count clockwise, seen from START."""
    faces = list(dict.fromkeys(r.face for r in rows))
    if not faces:
        return ""
    first, *others = sorted(faces, key=lambda f: int(f[-1]))
    words = f"Write {first.upper()} on any flat." if step == "flat" else f"Write {first.upper()} anywhere."
    if others:
        far = []
        for f in others:
            n = int(f[-1]) - int(first[-1])
            far.append(f"{f.upper()} is {n} {step}{'s' if n > 1 else ''} further")
        words += f" Then look at it from START and count clockwise: {', '.join(far)}."
    return words


def _speeds() -> Step:
    """From docs/research/09 section 3.3, with the slower end of each range."""
    return Step(
        "Set the drill speed",
        "Polycarbonate melts under a fast drill, and it cracks where oil or cutting fluid touches it. Use "
        "1750 rpm up to 1/8 in, 1000 rpm up to 1/4 in, 350 rpm up to 1/2 in, and slower for larger holes. "
        "Cool with water or air only, and lift the drill often to clear the chips.",
    )


def _through_the_mate(
    rows: Sequence[HoleRow], guides: Sequence[tuple[str, DrillGuide]], by_hand: set[str], team: TeamProfile
) -> list[Step]:
    """For holes that must meet the holes of another part more closely than our own way of placing them."""
    paper = team.accuracy[Accuracy.HAND].value
    off = dict.fromkeys(by_hand, paper)
    for _, g in guides:
        for i, s in enumerate(g.setups):
            for station, t in zip(g.stations, s.tags, strict=True):
                if station.use != "pin":
                    off[t] = max(off.get(t, 0.0), place_error(g, i, team))
    needs = {r.tag: n for r in rows if (n := position_needed(r.hole)) and 0 < n < off.get(r.tag, 0.0)}
    if not needs:
        return []
    meets = "the holes they meet" if len(needs) > 1 else "the hole it meets"
    ways = []
    if needs.keys() - by_hand:
        ways.append(f"a guide only gives {both(min(off[t] for t in needs))} at best")
    if needs.keys() & by_hand:
        ways.append(f"marking from paper only {both(paper)}")
    return [Step(
        "Is the part that bolts on already drilled?",
        f"{tag_list(list(needs))} must be within {both(min(needs.values()))} of {meets}, and "
        f"{', and '.join(ways)}. So if the other part has its holes already, clamp it on in its place, and "
        "drill through its holes instead. If its holes are threaded, do not drill through them: "
        "mark their centers on this part. If it is not drilled yet, go on, and drill that part through this "
        "one later.",
    )]  # fmt: skip


Use = tuple[str, DrillGuide, Setup, int]


def _in_order(guides: Sequence[tuple[str, DrillGuide]]) -> list[Use]:
    """Every place of every guide, with the hole for a pin always drilled before the pin goes in."""
    todo = [(name, g, s, i) for name, g in guides for i, s in enumerate(g.setups, 1)]
    out: list[Use] = []
    drilled: set[tuple[str, str]] = set()
    while todo:
        ready = (u for u in todo if (p := _pin(u[1], u[2])) is None or (u[2].face, p[1]) in drilled)
        use = next(ready, todo[0])
        todo.remove(use)
        out.append(use)
        _, g, s, _ = use
        drilled |= {(s.face, t) for x, t in zip(g.stations, s.tags, strict=True) if x.use != "pin"}
    return out


def _pin(g: DrillGuide, s: Setup) -> tuple[Station, str] | None:
    return next((p for p in zip(g.stations, s.tags, strict=True) if p[0].use == "pin"), None)


def _guided(
    part: MadePart, rows: Sequence[HoleRow], team: TeamProfile, name: str, g: DrillGuide, s: Setup, n: int
) -> Step:  # fmt: skip
    of = {r.tag: r for r in rows}
    more = ""
    if isinstance(g, TubeGuide) and g.style == "slip_on" and any(x.wall == "-Z" for x in g.stations):
        more = " Then turn it all over and drill from the far side, without moving the guide."
    where = f", place {n}" if len(g.setups) > 1 else ""
    what = "the version and the face" if isinstance(g, PlateGuide) else "the version, the face and the end"
    pin = _pin(g, s)
    hold = _hold(part, g) + (_pull(pin) if pin else "")
    return Step(
        f"Drill with guide {name}{where}",
        f"{_put(part, g, s)}{_locate(part, g, s)}. Check {what} engraved on it. {hold}. "
        f"Drill {_which_drills(g, s, of)}.{more} {_how_close(part, of, team, g, s)}",
        picture=f"{name}-{n}",
    )


def _which_drills(g: DrillGuide, s: Setup, rows: Mapping[str, HoleRow], but: str = "") -> str:
    drills: dict[str, list[str]] = {}
    for station, tag in zip(g.stations, s.tags, strict=True):
        if station.use != "pin" and tag != but:
            use = " as a pilot" if station.use == "pilot" else ""
            how = f"with {drill_for(station.part.bore).name}{use}, {_how_far(rows[tag], station)}"
            drills.setdefault(how, []).append(tag)
    return "; ".join(f"{tag_list(tags)} {how}" for how, tags in drills.items())


def _on_a_line(
    part: MadePart, rows: Sequence[HoleRow], team: TeamProfile, use: PartUse | None,
    errors: Mapping[str, float], name: str, g: DrillGuide, s: Setup, n: int,
) -> Step:  # fmt: skip
    """A guide that is put on one hole, which is made by hand or with another guide, and turned to a line."""
    assert isinstance(g, PlateGuide)
    assert g.line is not None
    of, first = {r.tag: r for r in rows}, s.tags[0]
    d, drill = datum(part, s.face), drill_for(g.stations[0].part.bore).name
    edge = g.edges[g.line].upper()
    away = abs(g.corner[g.line] - (d.x0, d.y0)[g.line])
    pinned = _pin(g, s) is not None
    begin = f"Drill {first} with {drill}, right through, at its center mark."
    shank = f"Put the shank of a second {drill} drill through its bushing {first} into the hole."
    if pinned:
        begin = f"Hole {first} is there already, from another guide. It must still have the size of {drill}."
        shank = f"Put the shank of the {drill} drill through the bushing marked PIN into hole {first}."
    todo = [
        begin,
        f"Measure {both(away)} from {edge} near both ends of the plate, and draw a straight line through the "
        "two marks.",
        f"Put the guide on the {s.face.upper()} face with its LINE side towards {edge}. {shank} "
        "Check the version and the face engraved on it.",
        "Turn the guide until its LINE side lies on the line, or is equally far from it at both ends. "
        f"{_hold(part, g)}{_pull((g.stations[0], first))}.",
        f"Drill {_which_drills(g, s, of, but=first)}.",
    ]
    words = (
        f"No guide that is pushed against {d.end.upper()} and {d.edge.upper()} holds all these holes. "
        f"This guide goes on one hole {'that is there already' if pinned else 'that you drill by hand'}, and "
        "that puts all the others in their places beside it:\n"
    )
    words += "\n".join(f"- {t}" for t in todo)
    among, x, y = group_error(part, [g], s.tags, team), g.stations[0].x, g.stations[0].y
    slip = max(math.hypot(o.x - x, o.y - y) for o in g.stations) / max(g.size)
    words += (
        f"\nEach hole is then within {both(among)} of its place beside the others. All of them together may "
        f"be {both(turned_error(part, g, team, errors[first]))} from their place on the plate. That does not "
        "count how well the guide lies on the line: if one end of the LINE side is 1 mm further from it than "
        f"the other, the farthest hole moves {slip:.1f} mm. {_moved_together(part, use, s)}"
    )
    return Step(f"Drill with guide {name}", words.rstrip(), picture=f"{name}-{n}")


def _centers(tags: Sequence[str]) -> Step:
    """All center marks of a plate at once, so that the template is printed and taped on one time."""
    words = (
        f"Print the paper template at 100 %, measure both 6 in bars, and tape it on. Center punch "
        f"{tag_list(tags)} through it, and no other hole. Take the template off."
    )
    return Step("Mark the centers", words)


def _moved_together(part: MadePart, use: PartUse | None, s: Setup) -> str:
    """What a bolt pattern does that is right in itself, but not quite in its place on the plate."""
    here = [(t, n) for _, tags, t, n in must_fit(part, use) if not {*tags} - {*s.tags}] if use else []
    out = []
    if any(t.behind for t, _ in here):
        out.append(
            "A tube between two plates then leans a little. That does no harm if you put in all its screws "
            "before you tighten any."
        )
    return " ".join(out)


def _how_close(
    part: MadePart, rows: Mapping[str, HoleRow], team: TeamProfile, g: DrillGuide, s: Setup
) -> str:  # fmt: skip
    """How large the error can be, so that nobody trusts a guide more than it deserves."""
    near = place_error(g, g.setups.index(s), team)
    lean = [
        far_wall_error(g, station, work_depth(part, rows[tag].hole, both=True))
        for station, tag in zip(g.stations, s.tags, strict=True)
        if station.both
    ]
    holes = "Each hole is" if len(s.tags) - bool(_pin(g, s)) > 1 else "The hole is"
    words = f"{holes} then within {both(near)} of its place"
    if lean:
        words += f", and within {both(near + max(lean))} in the far wall"
    if s.end == "end":
        off = team.accuracy[Accuracy.HAND].value - near
        words += (
            ", measured from END. From START it is also off by the error in the cut length. So if the part "
            f"is not within {both(off)} of its length, mark these holes by hand from START instead"
        )
    return f"{words}."


def _how_far(row: HoleRow, station: Station) -> str:
    if row.hole.hole.depth is not None:
        return row.how_deep
    if row.hollow:
        return "right through BOTH walls" if station.both else "through this wall only"
    return "right through"


def _put(part: MadePart, g: DrillGuide, s: Setup) -> str:
    face = s.face.upper()
    if isinstance(g, TubeGuide):
        wall = _wall_name(part, g, s).upper()
        if any(x.wall == g.datum_wall for x in g.stations):
            return f"Put the guide on with one row of bushings over the {face} face and one over {wall}"
        return f"Put the guide on the {face} face, with its engraved side against the {wall} face"
    if isinstance(g, PlateGuide):
        edges = [e.upper() for e, there in zip(g.edges, g.fences, strict=True) if there]
        tight = f"its two inside edges tight against {' and '.join(edges)}"
        if len(edges) == 1:
            tight = f"its inside edge tight against {edges[0]}"
        return f"Put the guide on the {face} face, with {tight}"
    return f"Slide the guide on so that the bushing is over {face}"


def _pull(pin: tuple[Station, str]) -> str:
    """The shank of a drill stands far out of its bushing, where the chuck has to come down beside it."""
    return f". The guide is held now, so take the drill out of {pin[1]} again: the drill chuck needs its room"


def _hold(part: MadePart, g: DrillGuide) -> str:
    vise = "hold the work and the guide together in a vise with soft jaws"
    if isinstance(g, TubeGuide):
        if g.style == "corner":
            clamp = "Clamp it with two clamps, one across the tube to keep the engraved side tight"
            return clamp if g.pads else f"With the engraved side tight, {vise}"
        clamp = "put a shop clamp on the CLAMP mark" if g.pads else vise
        return f"Tighten the clamp screws by hand, then {clamp}"
    if isinstance(g, PlateGuide):
        marks = "both CLAMP marks" if len(g.pads) > 1 else "the CLAMP mark"
        clamp = f"Clamp it on {marks}, with scrap wood under the plate. The clamps must reach "
        return f"{clamp}{_far_in(clamps_reach(part, g))}" if g.pads else vise.capitalize()
    return "Tighten the screw by hand, so that the shaft sits down in the V"


def _far_in(reach: float) -> str:
    """Rounded up, for somebody who picks a clamp."""
    return f"{math.ceil(to_inch(reach) * 4) / 4:g} in from the edge of the plate"


def _locate(part: MadePart, g: DrillGuide, s: Setup) -> str:
    pin = _pin(g, s)
    if not pin:
        end = f", and push it along until the end marked {s.end.upper()} touches the stop"
        return "" if isinstance(g, PlateGuide) else end
    station, tag = pin
    d = station.part.bore
    text = (
        f". Slide it along until the bushing marked PIN is over hole {tag}, and put the shank of a "
        f"{drill_for(d).name} drill through both"
    )
    if station.finished > d + 0.01:
        text += f". {tag} must still have its pilot size here"
    if s.chain > 1:  # small errors add up from place to place, so catch them on the way
        row = next(r for r in hole_table(part) if r.tag == tag)
        along = isinstance(g, PlateGuide) and g.fences[1]
        start = g.edges[0 if along else 1].upper() if isinstance(g, PlateGuide) else "START"
        at = row.from_edge if isinstance(g, PlateGuide) and not along else row.from_end
        text += f". Measure from {start} to the pin: it must be {both(at)}"
    return text


def _wall_name(part: MadePart, g: TubeGuide, s: Setup) -> str:
    way = g.place(part, s).direction((0, 1 if g.datum_wall == "+Y" else -1, 0))
    faces = part.faces()
    return max(faces, key=lambda f: sum(a * b for a, b in zip(faces[f].z_axis, way, strict=True)))


def _finish(part: MadePart, rows: Sequence[HoleRow], guides: Sequence[tuple[str, DrillGuide]]) -> list[Step]:
    """Holes that only got a pilot from their guide."""
    pilots = {
        tag
        for _, g in guides
        for s in g.setups
        for station, tag in zip(g.stations, s.tags, strict=True)
        if station.use == "pilot"
    }
    small = [r for r in rows if r.tag in pilots and r.hole.hole.diameter <= LARGE_HOLE]
    big = [r for r in rows if r.tag in pilots and r.hole.hole.diameter > LARGE_HOLE]
    out = []
    if small:
        text = "; ".join(f"{r.tag} to {r.drill}, {r.how_deep}" for r in small)
        out.append(
            Step("Drill the pilots to size", f"Take the guide off. Drill {text}, following the pilots.")
        )
    if big:
        sizes = "; ".join(f"{r.tag} to {r.drill.name}" for r in big)
        words = (
            f"Take the guide off. Open {sizes}, following the pilot, with a hole saw or step drill. Clamp "
            f"the work, run slowly, and use {_coolant(part)}."
        )
        if any(r.hollow and r.hole.through == "all" for r in big):
            words += " Do each wall from its own face."
        if any("bearing" in r.hole.reason.lower() for r in big):
            words += " This does not make a press fit, so try the bearing in scrap first."
        out.append(Step("Open the large holes", words))
    return out


def _by_hand(
    part: MadePart, rows: Sequence[HoleRow], loose: Sequence[tuple[str, str]], team: TeamProfile,
    pins: Mapping[str, float], *, punched: bool = False,
) -> Step:  # fmt: skip
    """Holes that no guide covers: marked from paper, or with a rule where paper does not lie flat.

    ``punched``: the centers of the plate were marked before the first guide.
    """
    of = {r.tag: r for r in rows}
    names = place_list(loose)
    jobs: dict[str, list[tuple[str, str]]] = {}
    for tag, face in loose:
        row = of[tag]
        job = f"{row.work}, through this wall only" if face else row.action
        if tag in pins:
            job = f"drill {drill_for(pins[tag])} for now, {row.how_deep}. It is opened to {row.drill} later, "
            job += "because the next part is pinned here first"
        jobs.setdefault(job, []).append((tag, face))
    if punched:
        words = "Their centers are marked already."
    elif has_template(part):
        words = "Print the paper template at 100 %, measure both 6 in bars, and tape it on."
    else:
        words = "Measure every hole from START along its line, with the distances in the list of holes."
        if _form(part) == "round tube":
            words += " Hold the tube in a V-block."
    paper = both(team.accuracy[Accuracy.HAND].value)
    words += "" if punched else " Center punch every hole."
    words += f" A hole marked this way is within {paper} of its place. "
    if any(is_drilled_with_guide(of[t].hole) and of[t].hole.hole.diameter > inch(0.125) for t, _ in loose):
        words += "Drill a small pilot first in every hole over 1/8 in. "
    words += ". ".join(f"{place_list(these)}: {job}" for job, these in jobs.items()) + "."
    n = len({t for t, _ in loose})
    title = f"Mark and drill {names}" if len(names) < 40 else f"Mark and drill {n} holes"
    why = "a guide would not fit there, or would be no more accurate than your marks"
    return Step(title, f"No guide covers {names}: {why}. {words}")


def _and(words: Sequence[str]) -> str:
    return " and ".join(dict.fromkeys(words))


def _place(part: MadePart, r: HoleRow) -> str:
    side = f"on the {r.edge}" if r.edge == "centreline" else f"{both(r.from_edge)} from {r.edge.upper()}"
    return f"{both(r.from_end)} from {datum(part, r.face).end.upper()} and {side}"


def _through(part: MadePart, x: DrilledThrough) -> Step:
    """Drill the rest of a pattern through the part that is bolted on here."""
    if x.rule.then == "pen":
        return _with_a_pen(part, x)
    other, verb = x.rule.other, "mark" if x.rule.then == "mark" else "drill"
    where = [
        f"{_lay(part, seat, first, rest, 'Pin it')} Clamp it, and {verb} {tag_list([r.tag for r in rest])}."
        for first, rest, seat in x.places
    ]
    how = "; ".join(dict.fromkeys(r.action for _, rest, _ in x.places for r in rest))
    words = f"You need {other} for this, with its holes finished. "
    if x.rule.then == "mark":
        words += (
            "Its holes are larger than these, so they do not guide the drill. Mark the centers through them, "
            f"take it off, center punch the marks, and {how}. "
        )
    elif x.rule.then == "open":
        words += f"Its holes are smaller than these. Drill with {_fits(x.rule)}, take it off, and {how}. "
    else:
        words += f"Its holes guide the drill: {how}. "
        words += "Put a loose screw or rivet in each new hole before you drill the next. "
    if any(first.hole.hole.thread for first, _, _ in x.places):
        words += "To pin it, tap the hole that is here already, and put a screw through it into the thread. "
    else:
        words += "To pin it, put the shank of the drill through its hole and the hole that is here already. "
    verb = "Mark the holes of" if x.rule.then == "mark" else "Drill through"
    return Step(f"{verb} {_short_name(other)}", words + _each(where))


def _lay(part: MadePart, seat: Seat, first: HoleRow, rest: Sequence[HoleRow], pin: str) -> str:
    """How the other part goes on: which side is up, the hole for the pin, one to turn it by, one to check."""

    def apart(a: HoleRow, b: HoleRow) -> tuple[float, float]:
        return b.from_end - a.from_end, b.from_edge - a.from_edge

    theirs = {r.tag: tag for i, tag in seat.tags for r in (first, *rest) if r.is_for(part, part.holes[i])}
    far = max(rest, key=lambda r: math.hypot(*apart(first, r)))
    (ax, ay), long = apart(first, far), math.hypot(*apart(first, far))
    side = f"Lay it on the {first.face.upper()} FACE with {seat.side}. " if seat.side else ""
    at = f" with its hole {theirs[first.tag]}" if first.tag in theirs else ""
    mine = f"its hole {theirs[far.tag]}, for {far.tag}," if far.tag in theirs else f"its hole for {far.tag}"
    words = f"{side}{pin} at {first.tag}{at}. Turn it until {mine} is {_place(part, far)}."

    def off_line(r: HoleRow) -> float:
        bx, by = apart(first, r)
        return abs(ax * by - ay * bx) / long

    if long and (more := [r for r in rest if off_line(r) > 3]):
        third = max(more, key=off_line)
        whose = f"its hole {theirs[third.tag]}" if third.tag in theirs else "its next hole"
        words += (
            f" Before you go on, measure {whose}, for {third.tag}: it must be {_place(part, third)}. If "
            "it is not, the part is the wrong way round."
        )
    return words


def _each(where: Sequence[str]) -> str:
    if len(where) == 1:
        return where[0]
    return f"It goes on in {len(where)} places:\n" + "\n".join(f"- {w}" for w in where)


def _fits(rule: Through) -> str:
    return f"{drill_for(rule.hole)}, which fits its holes" if rule.hole else "the drill that fits its holes"


def _with_a_pen(part: MadePart, x: DrilledThrough) -> Step:
    """Take the holes over from something that must never lie under a drill."""
    where = [
        f"{_lay(part, seat, first, rest, 'Put a loose screw through it')} Hold it still and mark "
        f"{tag_list([r.tag for r in rest])}."
        for first, rest, seat in x.places
    ]
    how = "; ".join(dict.fromkeys(r.action for _, rest, _ in x.places for r in rest))
    name = _short_name(x.rule.other)
    words = (
        f"You need {x.rule.other} for this. Never drill through it: the drill would cut its holes larger, "
        "and chips would get into it. Mark the holes at a clean table, away from the drill press, with a "
        f"fine pen through its holes. {_each(where)}\nThen put it away. Center punch the marks, and {how}. "
        "Clean the part, and try it on: each screw must go in by hand. If one does not, do not force it. "
        "Stop and show it to a mentor."
    )
    return Step(f"Mark the holes of {name} with a pen", words)


def _short_name(other: str) -> str:
    return other.partition(",")[0].partition(" (")[0]


def _with_others(
    part: MadePart, rows: Sequence[HoleRow], use: PartUse, guides: Sequence[DrillGuide], team: TeamProfile
) -> list[Step]:
    """Try a bought part that has its threads already, and drill what only a part that goes in can show."""
    out = [_try(part, rows, use, t, guides, team) for t in use.plan if t.how == "try"]
    for m in use.marked:
        words = f"{m.words} The drill is {drill_for(m.hole)}. These holes are not on the drawing."
        out.append(Step("Mark and drill the holes for the hub screws", words))
    return out


def _try(
    part: MadePart, rows: Sequence[HoleRow], use: PartUse, t: Through, guides: Sequence[DrillGuide],
    team: TeamProfile,
) -> Step:  # fmt: skip
    groups = [tags_of(part, rows, g) for g in t.groups]
    tags = tags_of(part, rows, [i for g in t.groups for i in g])
    room, off = use.room(t), max(group_error(part, guides, g, team) for g in groups)
    words = f"Put {t.other} in its place and turn a screw by hand through each of {tag_list(tags)} into it. "
    if t.behind:
        words += "Do it before the plug goes into its tube. "
    words += "If a screw does not start, do not force it. "
    if room is not None and room < off:
        words += (
            f"That can happen here: each of these holes may be only {both(room)} off, and ours may be "
            f"{both(off)} off. "
        )
        size = roomy_hole(next(r.hole.hole.for_fastener or "" for r in rows if r.tag in tags))
        gap = (size.diameter - thread(size.for_fastener or "").major) / 2
        if gap >= off:
            words += (
                f"With a mentor, open them to {drill_for(size.diameter)}. Then each may be {both(gap)} off, "
                "and the head of the screw still covers the hole. "
            )
    if t.behind:
        words += (
            "Hold the plug on with the screws that do start, and push a fine pen from behind through the "
            "empty thread: it goes right through the plug. The mark shows which way the hole is off. "
        )
    else:
        words += "Do not drill through its threads either: that spoils them. "
    words += "Stop and show it to a mentor."
    for plate in dict.fromkeys(name for name, _ in t.outer if name):
        where = f"Its shaft also runs in a bearing in {plate}. When that is on"
        if plate == called(part):
            where = "The shaft through its middle runs in a bearing of this plate. When both are in"
        words += (
            f"\n{where}, turn the shaft by hand before you tighten any screw: it must turn freely. If it "
            "does not, loosen the screws of both, and tighten them a little at a time while somebody turns "
            "the shaft. If it still binds, stop and show it to a mentor."
        )
    return Step(f"Try {_short_name(t.other)}", words)


def _tap(part: MadePart, rows: Sequence[HoleRow]) -> list[Step]:
    tapped = [r for r in rows if r.hole.hole.thread]
    if not tapped:
        return []
    text = "; ".join(f"{r.tag} {r.hole.hole.thread}" for r in tapped)
    return [Step(
        "Tap the threads",
        f"Tap {text}. Keep the tap square to the face, use {_coolant(part)}, and turn back half a turn for "
        "every turn forward. Stop if it binds: a broken tap spoils the part.",
    )]  # fmt: skip


def _outline(part: MadePart) -> list[Step]:
    if not is_shaped(part):
        return []
    d = datum(part, "top")
    words = (
        f"Tape the paper template on, against {d.end.upper()} and {d.edge.upper()} and with its marks "
        "over the holes. Saw just outside the line, then file down to it. The drawing lists every corner."
    )
    if isinstance(part, Plate) and part.cutouts:
        words += " Drill a hole inside each window first, so that the jigsaw blade goes in."
    if isinstance(part, Plate) and part.corner_radius:
        words += f" Round the outside corners to a radius of {both(part.corner_radius)}."
    return [Step("Cut the outline", words)]


def _miters(part: MadePart, miters: Sequence[tuple[str, MiterGuide]]) -> list[Step]:
    if not isinstance(part, RectTube):
        return []
    names = {g.end: n for n, g in miters}
    out = []
    for end, cut in (("start", part.start_cut), ("end", part.end_cut)):
        if cut and cut.angle:
            use = (
                f"Push guide {names[end]} against the {end.upper()} end on the {cut.face.upper()} face, "
                "scribe along the slot, and take the guide off. "
                if end in names
                else f"Mark the line on the {cut.face.upper()} face from the drawing. "
            )
            out.append(Step(
                f"Cut the {end} at an angle",
                f"{use}{miter_words(part, cut.angle, cut.face)} "
                "Set the saw to the line and cut on the waste side.",
                picture=f"{names[end]}-1" if end in names else "",
            ))  # fmt: skip
    return out


def _lathe(part: MadePart, middle: Sequence[HoleRow]) -> list[Step]:
    """``middle`` are the holes in the middle of the ends of a round bar."""
    if _form(part) == "round bar":
        size = {head: words.removesuffix(" diameter") for head, words in stock_lines(part)}
        drills = [size["Hole"]] if "Hole" in size else []
        drills += [f"{r.drill} for {r.tag}, {r.how_deep}" for r in middle]
        words = f"Face one end square. Turn the bar to {size['Outside']} in diameter, if it is not that size "
        words += "already."
        if drills:
            words += f" Center drill, then drill {'; '.join(drills)}."
        return [
            Step("Lathe: outside and hole" if drills else "Lathe: outside", words),
            Step("Lathe: length", f"Turn it round and face the other end, to a length of {size['Length']}."),
        ]
    if not isinstance(part, HexShaft):
        return []
    lines = [(h, w) for h, w in stock_lines(part) if h.split()[0] in {"Turn", "Tap", "Groove"}]
    out: list[Step] = []
    faced: set[str] = set()
    ends = [h.partition(" ")[2] for h, _ in lines if h != "Groove"]
    for head, words in lines:
        kind, _, end = head.partition(" ")
        if kind == "Groove":
            out.append(Step("Lathe: groove", f"Cut the ring groove with a tool of the right width: {words}."))
            continue
        face = ""
        if end not in faced:
            final = f", to the final length of {both(part.length)}" if end == ends[-1] else ""
            face = f"Face the {end.upper()} end square{final}. "
            faced.add(end)
        if kind == "Turn":
            text = f"{face}Turn {words}. Measure before the last cut."
        else:
            text = f"{face}Center drill first. Then {words}. Turn the tap by hand."
        out.append(Step(f"Lathe: {head.lower()}", text))
    if out:
        out.append(Step(
            "Look at the marks",
            "The lathe may have rubbed off START, END or the names of the flats. Write them again where they "
            "were. Every hole is measured from START.",
        ))  # fmt: skip
    return out if part.holes else out[:-1]


# Lists ------------------------------------------------------------------------------------------------


SAWS = {
    "sheet": "bandsaw or jigsaw",
    "silicone tube": "sharp knife and a board",
    "round bar": "bandsaw or hacksaw",
}


def machines(part: MadePart, use: PartUse | None = None) -> list[str]:
    """What the part has to be taken to, for a list of the work."""
    out = [SAWS.get(_form(part), "chop saw")]
    out += ["lathe"] if _on_lathe(part) else []
    drilled = any(not is_drilled_on_lathe(part, r.hole) for r in hole_table(part))
    return [*out, "drill press"] if drilled or (use and use.marked) else out


def _tools(
    part: MadePart, rows: Sequence[HoleRow], guides: Sequence[DrillGuide | MiterGuide], loose: bool,
    use: PartUse | None,
) -> list[str]:  # fmt: skip
    form = _form(part)
    out = ["safety glasses", "calipers", "tape measure", "marker and scriber"]
    out.append(SAWS.get(form, "chop saw with a stop block"))
    marked = bool(use and use.marked)
    drilled = [r for r in rows if not is_drilled_on_lathe(part, r.hole)]
    if drilled or marked:
        press = "drill press or hand drill" if form == "rectangular tube" else "drill press"
        out.append(_press(part, drilled) if form == "sheet" else press)
        reach = max((clamps_reach(part, g) for g in guides if isinstance(g, PlateGuide)), default=0.0)
        out.append(f"two clamps that reach {_far_in(reach)}" if reach else "two clamps")
    if guides:
        out.append("the printed guides listed below")
    by_line = any(isinstance(g, PlateGuide) and g.line is not None for g in guides)
    if loose or marked or by_line:
        out.append("center punch and hammer")
    if by_line:
        out.append("long straight ruler")
    if form == "round tube" and (rows or marked):
        out.append("V-block")
    if any(r.hole.hole.diameter > LARGE_HOLE for r in rows):
        out.append(f"hole saw or step drill, with {_coolant(part)}")
    if _on_lathe(part):
        out.append("lathe")
    return out if form == "silicone tube" else [*out, "file and deburring tool"]


def _press(part: MadePart, rows: Sequence[HoleRow]) -> str:
    """A drill press with the reach that the hole furthest from every edge of a plate needs."""
    deep = 0.0
    for r in rows:
        (x0, x1), (y0, y1) = face_limits(as_drilled(part), r.face)
        deep = max(deep, min(r.hole.x - x0, x1 - r.hole.x, r.hole.y - y0, y1 - r.hole.y))
    if deep < ANY_PRESS:
        return "drill press"
    return f"drill press that reaches {_far_in(deep)}, or a hand drill, held square to it"


def _drills(
    part: MadePart, rows: Sequence[HoleRow], guides: Sequence[tuple[str, DrillGuide]],
    end_taps: Sequence[TappedEnd], uses: PartUse | None, through: Sequence[DrilledThrough],
) -> list[str]:  # fmt: skip
    out = {f"{drill_for(t.diameter)}, tap drill for {t.thread}": t.diameter for t in end_taps}
    out |= {str(drill_for(m.hole)): m.hole for m in (uses.marked if uses else ())}
    if isinstance(part, TurnedSpacer):
        out[str(drill_for(part.bore))] = part.bore
    if out or any(is_drilled_on_lathe(part, r.hole) for r in rows):
        out["center drill"] = 0.0
    for r in rows:
        size = r.hole.hole.diameter
        if is_drilled_with_guide(r.hole):
            kind = " hole saw or step drill" if size > LARGE_HOLE else ""
            use = f", tap drill for {r.hole.hole.thread}" if r.hole.hole.thread else ""
            out[f"{r.drill}{kind}{use}"] = size
        else:
            out[f"{r.tag}: tool to {r.work}"] = size
    for x in through:
        if x.rule.then == "open" and x.rule.hole:
            out.setdefault(str(drill_for(x.rule.hole)), x.rule.hole)
    firsts = {g.stations[0].part.bore for _, g in guides if g.setups[0].locate == "hole"}
    second = ", and a second one as a pin"
    for _, g in guides:
        for s in g.stations:
            if s.use == "pilot":
                pin = second if s.part.bore in firsts else ""
                out[f"{drill_for(s.part.bore)}, pilot{pin}"] = s.part.bore
    for bore in firsts:
        if not any(second in k and abs(v - bore) < 0.01 for k, v in out.items()):
            words = next((k for k, v in out.items() if abs(v - bore) < 0.01), str(drill_for(bore)))
            out.pop(words, None)
            out[f"{words}{second}"] = bore
    return sorted(out, key=lambda k: out[k])


def _printed(guides: Sequence[tuple[str, DrillGuide | MiterGuide]]) -> list[str]:
    out = []
    for name, g in guides:
        parts = "; ".join(g.hardware()) if isinstance(g, DrillGuide) else "no hardware"
        out.append(f"{name}.stl, in {g.material}: {parts}")
    return out


def _sizes(part: MadePart, team: TeamProfile) -> list[tuple[str, str]]:
    saw, lathe = team.accuracy[Accuracy.SAW].value, team.accuracy[Accuracy.LATHE].value
    s = part.stock()
    if isinstance(part, SiliconeSleeve):
        return [("Length on the roller", both(part.length))]
    if s.get("form") == "round bar":
        out = [
            ("Overall length", f"{both(float(s['length']))}, within {both(lathe)}"),
            ("Outside diameter", both(float(s["diameter"]))),
        ]
        return [*out, ("Hole", both(part.bore))] if isinstance(part, TurnedSpacer) else out
    out = [("Overall length", f"{both(float(s['length']))}, within {both(saw)}")]
    if s.get("form") == "sheet":
        out.append(("Width", f"{both(float(s['width']))}, within {both(saw)}"))
    if is_shaped(part):
        out.append(("Outline", "Matches the paper template all round"))
    if isinstance(part, HexShaft):
        for end, t in (("START", part.start_turn), ("END", part.end_turn)):
            if t:
                out.append((f"Turned {end} diameter", f"{both(t.diameter)}, within {both(lathe)}"))
        out += [("Ring groove", words) for head, words in stock_lines(part) if head == "Groove"]
    return out


def _checks(
    part: MadePart, rows: Sequence[HoleRow], team: TeamProfile, use: PartUse | None,
    guides: Sequence[DrillGuide],
) -> list[tuple[str, str]]:  # fmt: skip
    out = _sizes(part, team)
    middle = [r for r in rows if is_drilled_on_lathe(part, r.hole)]
    out += [(f"Hole {r.tag}", f"In the middle of the {r.face} face, {r.how_deep}") for r in middle]
    if len(middle) < len(rows):
        out.append(("Faces and ends", "The hole pattern matches the drawing and is not mirrored"))
    # One hole per face and size, at the far end, shows every kind of mistake without measuring them all.
    shown: dict[tuple[str, float], HoleRow] = {}
    for r in rows:
        key = (r.face, round(r.hole.hole.diameter, 2))
        if r in middle:
            continue
        if key not in shown or r.from_end + r.from_edge > shown[key].from_end + shown[key].from_edge:
            shown[key] = r
    for r in shown.values():
        place = f"{both(r.from_end)} from {datum(part, r.face).end}"
        side = "" if r.edge == "centreline" else f", {both(r.from_edge)} from {r.edge}"
        out.append((f"Hole {r.tag}, {r.face} face", f"{place}{side}"))
    for screw in sorted({r.hole.hole.for_fastener for r in rows if r.hole.hole.for_fastener}):
        n = sum(r.hole.hole.for_fastener == screw for r in rows)
        holes = "its hole" if n == 1 else "both of its holes" if n == 2 else f"all {n} of its holes"
        out.append((fastener_words(screw), f"Drops through {holes}"))
    threads = {r.hole.hole.thread for r in rows if r.hole.hole.thread}
    if isinstance(part, HexShaft):
        threads |= {t.thread for t in (part.start_tap, part.end_tap) if t}
    for t in sorted(threads):
        out.append((f"{t} threads", f"A {thread(t).name} screw turns in by hand"))
    if not isinstance(part, SiliconeSleeve):
        out.append(("Edges", "No burr or sharp corner anywhere"))
    return [*out, *_distances(part, use, team, guides)]


def _distances(
    part: MadePart, use: PartUse | None, team: TeamProfile, guides: Sequence[DrillGuide]
) -> Iterator[tuple[str, str]]:  # fmt: skip
    """How far apart the two shafts of each belt and chain have to be."""
    rows = hole_table(part)
    for loop in use.loops if use else ():
        if not loop.needs:
            words = "Nobody said how far what tightens it can move, so this is not checked. Ask a mentor"
            yield f"Shafts of the {loop.name}", words
            continue
        words = f"{loop.needs}, measured when both are in"
        if loop.by:
            words += f": the {_short_name(loop.by)} takes that up"
        holds = [tags_of(part, rows, s) for s in loop.shafts]
        off = shafts_error(part, guides, holds[0], holds[1], team) if len(holds) == 2 else 0.0
        if loop.play and off + loop.play > min(loop.low, loop.high):
            words += (
                f". What is screwed on here has {both(loop.play)} of room in its holes: push it until the "
                "distance is right, and only then tighten its screws"
            )
        words += ". If not, do not run it: show it to a mentor"
        yield f"Shafts of the {loop.name}, middle to middle", words


def _safety(part: MadePart, rows: Sequence[HoleRow], use: PartUse | None) -> list[str]:
    form = _form(part)
    out = ["Wear safety glasses. Tie back long hair and loose sleeves."]
    if form == "silicone tube":
        return [*out, "Cut away from your hands and your body."]
    if rows or _on_lathe(part) or (use and use.marked):
        out += [
            "No gloves at the drill press or the lathe: a spinning drill catches them.",
            "Clamp the work. A drill guide does not replace a clamp.",
            "Before you switch on, bring the drill down: the chuck must not touch a clamp or a guide.",
            "Take the chuck key out before you switch on.",
            "Ease off just before the drill breaks through. That is when it grabs.",
            "Clear chips with a brush, never with your hand.",
        ]
    if form not in {"sheet", "round bar"}:
        out.append("Wear hearing protection at the chop saw. Let the blade stop before you lift it.")
    if _on_lathe(part):
        out.append("Lathe: someone trained must be there. Never file or measure while it turns.")
    return out


def _minutes(part: MadePart, rows: Sequence[HoleRow], guides: Sequence[tuple[str, DrillGuide]]) -> int:
    """A rough planning number, rounded up to five minutes. Printing time is not in it."""
    cuts = 1 + (2 if _angled(part) else 0) + (1 if _form(part) == "sheet" else 0)
    cuts += 2 if is_shaped(part) else 0
    big = sum(r.hole.hole.diameter > LARGE_HOLE for r in rows)
    total = FETCH + PER_CUT * cuts + PER_GUIDE_SETUP * sum(len(g.setups) for _, g in guides)
    total += PER_HOLE * (len(rows) - big) + PER_LARGE_HOLE * big
    total += PER_TAP * sum(bool(r.hole.hole.thread) for r in rows)
    if isinstance(part, HexShaft):
        features = (part.start_turn, part.end_turn, part.start_tap, part.end_tap, *part.grooves)
        total += PER_LATHE_FEATURE * sum(f is not None for f in features)
    if _form(part) == "round bar":
        total += PER_LATHE_FEATURE * 2
    return int(-(-total // 5) * 5)


__all__ = [
    "DrilledThrough", "Step", "WorkPlan", "drilled_through", "machines", "must_fit", "plan_work",
    "shop_notes",
]  # fmt: skip
