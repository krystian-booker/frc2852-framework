"""The words of a job card: what to fetch, what to do in which order, and what to check at the end.

``plan_work(part, guides, team)`` returns a :class:`WorkPlan`. The order is chosen so that nothing done
later spoils something done earlier: holes are drilled while both ends are still square, because the end is
what every guide is pushed against, and angled ends are cut after that. Lathe work comes before drilling,
because facing an end moves the place that every hole is measured from.
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass, field

from frccad.checks.manufacturing import LARGE_HOLE, drill_for, family, thread
from frccad.core.features import MadePart, Process
from frccad.fab.drawings import miter_words, stock_lines
from frccad.fab.fixtures import MiterGuide
from frccad.fab.guides import DrillGuide, PlateGuide, Setup, TubeGuide
from frccad.fab.sheets import both
from frccad.fab.shop import HoleRow, datum, hole_table
from frccad.parts.stock import HexShaft, RectTube, TappedEnd
from frccad.team.profile import Accuracy, TeamProfile

# Minutes, guessed by the author and not measured in any shop. They only help to plan an evening.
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
    unguided: list[str] = field(default_factory=list)  # holes that no guide covers


def plan_work(
    part: MadePart, guides: Sequence[tuple[str, DrillGuide | MiterGuide]], team: TeamProfile
) -> WorkPlan:
    """``guides`` are (file name, guide) pairs, in the order they are used."""
    rows = hole_table(part)
    drilling = [(n, g) for n, g in guides if isinstance(g, DrillGuide)]
    miters = [(n, g) for n, g in guides if isinstance(g, MiterGuide)]
    guided = {t for _, g in drilling for s in g.setups for t in s.tags}
    loose = [r for r in rows if r.tag not in guided]
    steps = _cut(part) + (_lathe(part) if isinstance(part, HexShaft) else []) + [_mark(part)]
    for name, g in drilling:
        for i, setup in enumerate(g.setups, 1):
            steps.append(_guided(part, rows, name, g, setup, i))
    steps += _finish(rows, drilling)
    if loose:
        steps.append(_by_template(loose))
    steps += _tap(rows)
    steps += _miters(part, miters)
    steps.append(Step(
        "Take off the sharp edges",
        "File or deburr every edge and both sides of every hole, inside the tube too where you can reach. "
        "Blow or brush the chips out." if part.stock().get("form") == "rectangular tube" else
        "File or deburr every edge and both sides of every hole.",
    ))  # fmt: skip
    steps.append(Step("Check it", "Go through the checklist. Write the part number and version on the part."))
    threads = {r.hole.hole.thread for r in rows if r.hole.hole.thread}
    end_taps = [t for t in (part.start_tap, part.end_tap) if t] if isinstance(part, HexShaft) else []
    return WorkPlan(
        tools=_tools(part, rows, bool(guides), bool(loose)), drills=_drills(rows, drilling, end_taps),
        taps=[f"{t} tap, with cutting fluid" for t in sorted(threads | {t.thread for t in end_taps})],
        printed=_printed(guides), steps=steps, checks=_checks(part, rows, team), safety=_safety(part, rows),
        minutes=_minutes(part, rows, drilling), unguided=[r.tag for r in loose],
    )  # fmt: skip


# Steps ------------------------------------------------------------------------------------------------


def _cut(part: MadePart) -> list[Step]:
    lines = dict(stock_lines(part))
    form = part.stock().get("form")
    if form == "sheet":
        curved = Process.SHEET_CUT_CURVED in part.processes()
        words = f"Take {lines['Stock']}. Cut a blank {lines['Blank size']}."
        if family(part.material) == "polycarbonate":
            words += " Leave the film on until the last step."
        if curved:
            words += " Tape the paper template on, saw outside the line, and file down to it."
        return [Step("Cut the blank", words + " Two edges that meet must be straight and square: "
                     "every hole is measured from them.")]  # fmt: skip
    long = " The length is to the long point of the angled end." if _angled(part) else ""
    if isinstance(part, HexShaft) and any((part.start_turn, part.end_turn, part.start_tap, part.end_tap)):
        long = " Leave 1/16 in extra, because the lathe faces it to its final length."
    return [
        Step(
            "Cut it square to length",
            f"Take {lines['Stock']}. Check its size with calipers. Clamp a stop block to the saw fence and "
            f"cut it square, {lines['Cut length']} long.{long} Take the burr off both ends, or the end stop "
            "of a guide will not sit flat.",
        )
    ]


def _angled(part: MadePart) -> bool:
    return isinstance(part, RectTube) and any(c and c.angle for c in (part.start_cut, part.end_cut))


def _mark(part: MadePart) -> Step:
    form = part.stock().get("form")
    if form == "sheet":
        words = (
            "Pick the good face and write TOP on it. Write LEFT and LOWER on the two square edges that match "
            "the drawing. Everything is measured from those two edges."
        )
    elif form == "rectangular tube":
        words = (
            "Write START on one end. Look at the tube from that end and write TOP, LEFT, RIGHT and BOTTOM as "
            "the small end view on the drawing shows. A mirrored part is the usual mistake, and it "
            "happens here."
        )
    else:
        words = "Write START on one end, and put a dot on the flat named in the drawing."
    return Step("Mark the edges" if form == "sheet" else "Mark the ends and the faces", words)


def _guided(part: MadePart, rows: Sequence[HoleRow], name: str, g: DrillGuide, s: Setup, n: int) -> Step:
    drills: dict[str, list[str]] = {}
    for station, tag in zip(g.stations, s.tags, strict=True):
        if station.use != "pin":
            use = " as a pilot" if station.use == "pilot" else ""
            drills.setdefault(f"{drill_for(station.part.bore).name}{use}", []).append(tag)
    do = "; ".join(f"{', '.join(dict.fromkeys(tags))} with {d}" for d, tags in drills.items())
    more = ""
    if isinstance(g, TubeGuide):
        more = " Drill through this wall only."
        if g.style == "slip_on" and any(x.wall == "-Z" for x in g.stations):
            more += " Then turn it all over and drill from the far side, without moving the guide."
    where = f", place {n}" if len(g.setups) > 1 else ""
    what = "the version and the face" if isinstance(g, PlateGuide) else "the version, the face and the end"
    return Step(
        f"Drill with guide {name}{where}",
        f"{_put(part, g, s)}{_locate(part, g, s)}. Check {what} engraved on it. {_hold(g)}. "
        f"Drill {do}.{more}",
        picture=f"{name}-{n}",
    )


def _put(part: MadePart, g: DrillGuide, s: Setup) -> str:
    face = s.face.upper()
    if isinstance(g, TubeGuide):
        wall = _wall_name(part, g, s).upper()
        if any(x.wall == g.datum_wall for x in g.stations):
            return f"Put the guide on with one row of bushings over the {face} face and one over {wall}"
        return f"Put the guide on the {face} face, with its engraved side against the {wall} face"
    if isinstance(g, PlateGuide):
        return f"Put the guide on the {face} face, with its two inside edges tight against the marked edges"
    return f"Slide the guide on so that the bushing is over {face}"


def _hold(g: DrillGuide) -> str:
    if isinstance(g, TubeGuide):
        if g.style == "corner":
            return "Clamp it with two clamps, one across the tube to keep the engraved side tight"
        return "Tighten the clamp screws by hand, then put a shop clamp on the CLAMP mark"
    if isinstance(g, PlateGuide):
        if g.pads:
            return "Clamp it on the CLAMP marks, with scrap wood under the plate"
        return "Hold the plate and the guide together in a vise with soft jaws"
    return "Tighten the screw by hand, so that the shaft sits down in the V"


def _locate(part: MadePart, g: DrillGuide, s: Setup) -> str:
    if isinstance(g, PlateGuide):
        return ""
    if s.locate == "stop":
        return f", and push it along until the end marked {s.end.upper()} touches the stop"
    if s.locate == "pin":
        d = next(x.part.bore for x in g.stations if x.use == "pin")
        text = (
            f". Slide it along until the bushing marked PIN is over hole {s.tags[0]}, and put the shank of a "
            f"{drill_for(d).name} drill through both"
        )
        if s.chain > 1:  # small errors add up from place to place, so catch them on the way
            at = next(r.from_end for r in hole_table(part) if r.tag == s.tags[0])
            text += f". Measure from START to the pin: it must be {both(at)}"
        return text
    at = f"{both(s.shift)} from the end marked {s.end.upper()}"
    return f". Scribe a line {at}, and set the near end of the guide to it"


def _wall_name(part: MadePart, g: TubeGuide, s: Setup) -> str:
    way = g.place(part, s).direction((0, 1 if g.datum_wall == "+Y" else -1, 0))
    faces = part.faces()
    return max(faces, key=lambda f: sum(a * b for a, b in zip(faces[f].z_axis, way, strict=True)))


def _finish(rows: Sequence[HoleRow], guides: Sequence[tuple[str, DrillGuide]]) -> list[Step]:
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
        text = "; ".join(f"{r.tag} to {r.drill}" for r in small)
        out.append(
            Step("Drill the pilots to size", f"Take the guide off. Drill {text}, following the pilots.")
        )
    if big:
        sizes = "; ".join(f"{r.tag} to {r.drill.name}" for r in big)
        words = (
            f"Take the guide off. Open {sizes}, following the pilot, with a hole saw or step drill. Clamp "
            "the work, run slowly, and use cutting fluid."
        )
        if any(r.hollow and r.hole.through == "all" for r in big):
            words += " Do each wall from its own face."
        if any("bearing" in r.hole.reason.lower() for r in big):
            words += " This does not make a press fit, so try the bearing in scrap first."
        out.append(Step("Open the large holes", words))
    return out


def _by_template(rows: Sequence[HoleRow]) -> Step:
    tags = ", ".join(r.tag for r in rows)
    return Step(
        f"Mark and drill {tags}",
        f"No guide covers {tags}. Print the paper template at 100 %, measure both 6 in bars, and tape it on. "
        "Center punch, then drill a small pilot before the full size.",
    )


def _tap(rows: Sequence[HoleRow]) -> list[Step]:
    tapped = [r for r in rows if r.hole.hole.thread]
    if not tapped:
        return []
    text = "; ".join(f"{r.tag} {r.hole.hole.thread}" for r in tapped)
    return [Step(
        "Tap the threads",
        f"Tap {text}. Keep the tap square to the face, use cutting fluid, and turn back half a turn for "
        "every turn forward. Stop if it binds: a broken tap spoils the part.",
    )]  # fmt: skip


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


def _lathe(part: HexShaft) -> list[Step]:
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
    return out


# Lists ------------------------------------------------------------------------------------------------


def _tools(part: MadePart, rows: Sequence[HoleRow], guides: bool, loose: bool) -> list[str]:
    form = part.stock().get("form")
    out = ["safety glasses", "calipers", "tape measure", "marker and scriber"]
    out.append("bandsaw or jigsaw" if form == "sheet" else "chop saw with a stop block")
    if rows:
        out.append("drill press" if form != "rectangular tube" else "drill press or hand drill")
        out.append("two clamps")
    if guides:
        out.append("the printed guides listed below")
    if loose:
        out.append("center punch and hammer")
    if any(r.hole.hole.diameter > LARGE_HOLE for r in rows):
        out.append("hole saw or step drill, with cutting fluid")
    if isinstance(part, HexShaft) and any(p.value.startswith("lathe") for p in part.processes()):
        out.append("lathe")
    return [*out, "file and deburring tool"]


def _drills(
    rows: Sequence[HoleRow], guides: Sequence[tuple[str, DrillGuide]], end_taps: Sequence[TappedEnd]
) -> list[str]:
    out = {f"{drill_for(t.diameter)}, tap drill for {t.thread}": t.diameter for t in end_taps}
    if end_taps:
        out["center drill"] = 0.0
    for r in rows:
        kind = " hole saw or step drill" if r.hole.hole.diameter > LARGE_HOLE else ""
        use = f", tap drill for {r.hole.hole.thread}" if r.hole.hole.thread else ""
        out[f"{r.drill}{kind}{use}"] = r.hole.hole.diameter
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


def _checks(part: MadePart, rows: Sequence[HoleRow], team: TeamProfile) -> list[tuple[str, str]]:
    saw = team.accuracy[Accuracy.SAW].value
    s = part.stock()
    out = [("Overall length", f"{both(float(s['length']))}, within {both(saw)}")]
    if s.get("form") == "sheet":
        out.append(("Width", f"{both(float(s['width']))}, within {both(saw)}"))
    if isinstance(part, HexShaft):
        lathe = team.accuracy[Accuracy.LATHE].value
        for end, t in (("START", part.start_turn), ("END", part.end_turn)):
            if t:
                out.append((f"Turned {end} diameter", f"{both(t.diameter)}, within {both(lathe)}"))
    out.append(("Faces and ends", "The hole pattern matches the drawing and is not mirrored"))
    # One hole per face and size, at the far end, shows every kind of mistake without measuring them all.
    shown: dict[tuple[str, float], HoleRow] = {}
    for r in rows:
        key = (r.face, round(r.hole.hole.diameter, 2))
        if key not in shown or r.from_end > shown[key].from_end:
            shown[key] = r
    for r in shown.values():
        place = f"{both(r.from_end)} from {datum(part, r.face).end}"
        side = "" if r.edge == "centreline" else f", {both(r.from_edge)} from {r.edge}"
        out.append((f"Hole {r.tag}, {r.face} face", f"{place}{side}"))
    for screw in sorted({r.hole.hole.for_fastener for r in rows if r.hole.hole.for_fastener}):
        n = sum(r.hole.hole.for_fastener == screw for r in rows)
        out.append(
            (f"{screw} screw", f"Drops through all {n} of its holes" if n > 1 else "Drops through its hole")
        )
    for t in sorted({r.hole.hole.thread for r in rows if r.hole.hole.thread}):
        out.append((f"{t} threads", f"A {thread(t).name} screw turns in by hand"))
    out.append(("Edges", "No burr or sharp corner anywhere"))
    return out


def _safety(part: MadePart, rows: Sequence[HoleRow]) -> list[str]:
    out = ["Wear safety glasses. Tie back long hair and loose sleeves."]
    if rows:
        out += [
            "No gloves at the drill press or the lathe: a spinning drill catches them.",
            "Clamp the work. A drill guide does not replace a clamp.",
            "Take the chuck key out before you switch on.",
            "Ease off just before the drill breaks through. That is when it grabs.",
            "Clear chips with a brush, never with your hand.",
        ]
    if part.stock().get("form") != "sheet":
        out.append("Wear hearing protection at the chop saw. Let the blade stop before you lift it.")
    if isinstance(part, HexShaft) and any(p.value.startswith("lathe") for p in part.processes()):
        out.append("Lathe: someone trained must be there. Never file or measure while it turns.")
    return out


def _minutes(part: MadePart, rows: Sequence[HoleRow], guides: Sequence[tuple[str, DrillGuide]]) -> int:
    """A rough planning number, rounded up to five minutes. Printing time is not in it."""
    cuts = 1 + (2 if _angled(part) else 0) + (1 if part.stock().get("form") == "sheet" else 0)
    big = sum(r.hole.hole.diameter > LARGE_HOLE for r in rows)
    total = FETCH + PER_CUT * cuts + PER_GUIDE_SETUP * sum(len(g.setups) for _, g in guides)
    total += PER_HOLE * (len(rows) - big) + PER_LARGE_HOLE * big
    total += PER_TAP * sum(bool(r.hole.hole.thread) for r in rows)
    if isinstance(part, HexShaft):
        features = (part.start_turn, part.end_turn, part.start_tap, part.end_tap, *part.grooves)
        total += PER_LATHE_FEATURE * sum(f is not None for f in features)
    return int(-(-total // 5) * 5)


__all__ = ["Step", "WorkPlan", "plan_work"]
