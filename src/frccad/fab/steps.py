"""The words of a job card: what to fetch, what to do in which order, and what to check at the end.

``plan_work(part, guides, team)`` returns a :class:`WorkPlan`. The order is chosen so that nothing done
later spoils something done earlier: holes are drilled while both ends are still square, because the end is
what every guide is pushed against, and angled ends are cut after that. Lathe work comes before drilling,
because facing an end moves the place that every hole is measured from. A plate is drilled as a square blank
and gets its shape last. A shaft is marked before the lathe, while its two ends still have to be told apart.
"""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from dataclasses import dataclass, field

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
from frccad.fab.fixtures import MiterGuide
from frccad.fab.guides import DrillGuide, PlateGuide, Setup, Station, TubeGuide
from frccad.fab.planning import drilled_by, far_wall_error, not_drilled, place_error, work_depth
from frccad.fab.sheets import both, inches
from frccad.fab.shop import (
    HoleRow,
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
from frccad.parts.curved_sheet import FlatSheet
from frccad.parts.rollers import SiliconeSleeve
from frccad.parts.spacers import TurnedSpacer
from frccad.parts.stock import HexShaft, Plate, RectTube, TappedEnd, TurnedEnd
from frccad.team.profile import Accuracy, TeamProfile
from frccad.units import inch

# Minutes, guessed by the author and not measured in any shop. They only help to plan an evening.
FETCH, PER_CUT, PER_GUIDE_SETUP, PER_HOLE, PER_LARGE_HOLE, PER_TAP, PER_LATHE_FEATURE = 10, 6, 5, 1, 6, 2, 12


MATE = "Is the part that bolts on already drilled?"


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

    @property
    def before_printing(self) -> int | None:
        """The number of the step that may make the guides unnecessary."""
        return next((i for i, s in enumerate(self.steps, 1) if s.title == MATE), None)


def plan_work(
    part: MadePart, guides: Sequence[tuple[str, DrillGuide | MiterGuide]], team: TeamProfile
) -> WorkPlan:
    """``guides`` are (file name, guide) pairs, in the order they are used."""
    rows = hole_table(part)
    drilling = [(n, g) for n, g in guides if isinstance(g, DrillGuide)]
    miters = [(n, g) for n, g in guides if isinstance(g, MiterGuide)]
    turned = {r.tag for r in rows if is_drilled_on_lathe(part, r.hole)}
    done = {d for _, g in drilling for s in g.setups for d in drilled_by(part, g, s)}
    loose = [(tag, face) for tag, face in not_drilled(part, done) if tag not in turned]
    steps = [*_cut(part, bool(drilling)), *_mark(part, rows)]
    steps += _lathe(part, [r for r in rows if r.tag in turned])
    if rows and family(part.material) == "polycarbonate":
        steps.append(_speeds())
    steps += _through_the_mate(rows, drilling, {tag for tag, _ in loose}, team)
    steps += [_guided(part, rows, team, *use) for use in _in_order(drilling)]
    steps += _finish(part, rows, drilling)
    if loose:
        steps.append(_by_hand(part, rows, loose, team))
    steps += _tap(part, rows)
    steps += _outline(part)
    steps += _miters(part, miters)
    if not isinstance(part, SiliconeSleeve):
        holes = " and both sides of every hole" if rows else ""
        inside = ", inside the tube too where you can reach" if _form(part).endswith("tube") else ""
        words = f"File or deburr every edge{holes}{inside}. Blow or brush the chips out."
        steps.append(Step("Take off the sharp edges", words))
    if isinstance(part, FlatSheet):
        words = (
            f"{part.how_it_curves} Put the screws in one row at a time, from one end to the other. Have a "
        )
        words += "second person hold the free end, because it springs back."
        steps.append(Step("Leave it flat until it goes on the robot", words))
    steps.append(Step("Check it", "Go through the checklist. Write the part number and version on the part."))
    threads = {r.hole.hole.thread for r in rows if r.hole.hole.thread}
    end_taps = [t for t in (part.start_tap, part.end_tap) if t] if isinstance(part, HexShaft) else []
    return WorkPlan(
        tools=_tools(part, rows, bool(guides), bool(loose)), drills=_drills(part, rows, drilling, end_taps),
        taps=[f"{t} tap, with {_coolant(part)}" for t in sorted(threads | {t.thread for t in end_taps})],
        printed=_printed(guides), steps=steps, checks=_checks(part, rows, team), safety=_safety(part, rows),
        minutes=_minutes(part, rows, drilling), unguided=[place_list([p]) for p in loose],
    )  # fmt: skip


def _form(part: MadePart) -> str:
    return str(part.stock().get("form", ""))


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
        words = f"Take {lines['Stock']}. Saw off a piece a little longer than {lines['Length']}."
        return [Step("Cut a piece of bar", words)]
    long = " The length is to the long point of the angled end." if _angled(part) else ""
    size = f"{lines['Cut length']} long"
    if isinstance(part, HexShaft) and any((part.start_turn, part.end_turn, part.start_tap, part.end_tap)):
        size = f"1/16 in longer than {lines['Cut length']}"
        long = " The lathe takes the rest off when it faces the ends."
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
            off |= {t: max(off.get(t, 0.0), place_error(g, i, team)) for t in s.tags}
    needs = {r.tag: n for r in rows if (n := position_needed(r.hole)) and 0 < n < off.get(r.tag, 0.0)}
    if not needs:
        return []
    meets = "the holes they meet" if len(needs) > 1 else "the hole it meets"
    ways = (
        [f"a guide only gives {both(min(off[t] for t in needs))} at best"] if needs.keys() - by_hand else []
    )
    ways += [f"marking from paper only {both(paper)}"] if needs.keys() & by_hand else []
    return [Step(
        MATE,
        f"{tag_list(list(needs))} must be within {both(min(needs.values()))} of {meets}, and "
        f"{', and '.join(ways)}. So if the other part has its holes already, clamp it on in its place, and "
        "drill through its holes instead. If its holes are threaded, do not drill "
        "through them: mark their centers on this part. If it is not drilled yet, go on, and drill that "
        "part through this one later.",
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
    drills: dict[str, list[str]] = {}
    for station, tag in zip(g.stations, s.tags, strict=True):
        if station.use != "pin":
            use = " as a pilot" if station.use == "pilot" else ""
            how = f"with {drill_for(station.part.bore).name}{use}, {_how_far(of[tag], station)}"
            drills.setdefault(how, []).append(tag)
    do = "; ".join(f"{tag_list(tags)} {how}" for how, tags in drills.items())
    more = ""
    if isinstance(g, TubeGuide) and g.style == "slip_on" and any(x.wall == "-Z" for x in g.stations):
        more = " Then turn it all over and drill from the far side, without moving the guide."
    where = f", place {n}" if len(g.setups) > 1 else ""
    what = "the version and the face" if isinstance(g, PlateGuide) else "the version, the face and the end"
    return Step(
        f"Drill with guide {name}{where}",
        f"{_put(part, g, s)}{_locate(part, g, s)}. Check {what} engraved on it. {_hold(g)}. "
        f"Drill {do}.{more} {_how_close(part, of, team, g, s)}",
        picture=f"{name}-{n}",
    )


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
            ", measured from END. From START it is also off by the error in the cut length. So if the tube "
            f"is not within {both(off)} of its length, mark these holes from the paper template instead"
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


def _hold(g: DrillGuide) -> str:
    vise = "hold the work and the guide together in a vise with soft jaws"
    if isinstance(g, TubeGuide):
        if g.style == "corner":
            clamp = "Clamp it with two clamps, one across the tube to keep the engraved side tight"
            return clamp if g.pads else f"With the engraved side tight, {vise}"
        clamp = "put a shop clamp on the CLAMP mark" if g.pads else vise
        return f"Tighten the clamp screws by hand, then {clamp}"
    if isinstance(g, PlateGuide):
        clamp = "Clamp it on the CLAMP marks, with scrap wood under the plate"
        return clamp if g.pads else vise.capitalize()
    return "Tighten the screw by hand, so that the shaft sits down in the V"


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
    part: MadePart, rows: Sequence[HoleRow], loose: Sequence[tuple[str, str]], team: TeamProfile
) -> Step:  # fmt: skip
    """Holes that no guide covers: marked from paper, or with a rule where paper does not lie flat."""
    of = {r.tag: r for r in rows}
    names = place_list(loose)
    jobs: dict[str, list[tuple[str, str]]] = {}
    for tag, face in loose:
        row = of[tag]
        job = f"{row.work}, through this wall only" if face else row.action
        jobs.setdefault(job, []).append((tag, face))
    if has_template(part):
        words = "Print the paper template at 100 %, measure both 6 in bars, and tape it on."
    else:
        words = "Measure every hole from START along its line, with the distances in the list of holes."
        if _form(part) == "round tube":
            words += " Hold the tube in a V-block."
    paper = both(team.accuracy[Accuracy.HAND].value)
    words += f" Center punch every hole. A hole marked this way is within {paper} of its place. "
    if any(is_drilled_with_guide(of[t].hole) and of[t].hole.hole.diameter > inch(0.125) for t, _ in loose):
        words += "Drill a small pilot first in every hole over 1/8 in. "
    words += ". ".join(f"{place_list(these)}: {job}" for job, these in jobs.items()) + "."
    n = len({t for t, _ in loose})
    title = f"Mark and drill {names}" if len(names) < 40 else f"Mark and drill {n} holes"
    why = "a guide would not fit there, or would be no more accurate than your marks"
    return Step(title, f"No guide covers {names}: {why}. {words}")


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


def _tools(part: MadePart, rows: Sequence[HoleRow], guides: bool, loose: bool) -> list[str]:
    form = _form(part)
    out = ["safety glasses", "calipers", "tape measure", "marker and scriber"]
    saws = {
        "sheet": "bandsaw or jigsaw",
        "silicone tube": "sharp knife and a board",
        "round bar": "bandsaw or hacksaw",
    }
    out.append(saws.get(form, "chop saw with a stop block"))
    drilled = [r for r in rows if not is_drilled_on_lathe(part, r.hole)]
    if drilled:
        out.append("drill press or hand drill" if form == "rectangular tube" else "drill press")
        out.append("two clamps")
    if guides:
        out.append("the printed guides listed below")
    if loose:
        out.append("center punch and hammer")
    if form == "round tube" and rows:
        out.append("V-block")
    if any(r.hole.hole.diameter > LARGE_HOLE for r in rows):
        out.append(f"hole saw or step drill, with {_coolant(part)}")
    if _on_lathe(part):
        out.append("lathe")
    return out if form == "silicone tube" else [*out, "file and deburring tool"]


def _drills(
    part: MadePart, rows: Sequence[HoleRow], guides: Sequence[tuple[str, DrillGuide]],
    end_taps: Sequence[TappedEnd],
) -> list[str]:  # fmt: skip
    out = {f"{drill_for(t.diameter)}, tap drill for {t.thread}": t.diameter for t in end_taps}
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
    for _, g in guides:
        for s in g.stations:
            if s.use == "pilot":
                out[f"{drill_for(s.part.bore)}, pilot"] = s.part.bore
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


def _checks(part: MadePart, rows: Sequence[HoleRow], team: TeamProfile) -> list[tuple[str, str]]:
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
    return out


def _safety(part: MadePart, rows: Sequence[HoleRow]) -> list[str]:
    form = _form(part)
    out = ["Wear safety glasses. Tie back long hair and loose sleeves."]
    if form == "silicone tube":
        return [*out, "Cut away from your hands and your body."]
    if rows or _on_lathe(part):
        out += [
            "No gloves at the drill press or the lathe: a spinning drill catches them.",
            "Clamp the work. A drill guide does not replace a clamp.",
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


__all__ = ["Step", "WorkPlan", "plan_work"]
