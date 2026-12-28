"""Dimensioned shop drawings, one PDF per made part.

::

    drawing(tube, Path("out/INT-003-drawing.pdf"), name="Left intake support")

Each drilled face is drawn from outside, so what is on the paper is what lies on the bench. Every hole is
measured from the same two edges, never from the hole before it, and so is every corner of a shaped plate. The
tolerances are what the team profile says this shop can hold, not a drafting default.
"""

from __future__ import annotations

import math
from collections.abc import Mapping, Sequence
from pathlib import Path
from typing import Any

from frccad.checks.manufacturing import drill_for, position_needed
from frccad.core.features import MadePart
from frccad.core.frames import Frame
from frccad.export.bom import saw_length
from frccad.fab.fits import PartUse
from frccad.fab.sheets import (
    GREY,
    MARGIN,
    Drawing2,
    Sheet,
    both,
    inches,
    look,
    spread,
    wrap,
)
from frccad.fab.shop import (
    Datum,
    HoleRow,
    datum,
    hole_table,
    is_drilled_on_lathe,
    is_shaped,
    stamp,
    tag_list,
    tag_words,
)
from frccad.parts.curved_sheet import FlatSheet
from frccad.parts.rollers import SiliconeSleeve
from frccad.parts.spacers import TurnedSpacer
from frccad.parts.stock import HexShaft, Plate, RectTube
from frccad.team.profile import Accuracy, TeamProfile, load_profile
from frccad.units import to_inch

SCALES = ((4, "4:1"), (2, "2:1"), (1, "1:1"), (1 / 1.5, "1:1.5"), (0.5, "1:2"), (0.4, "1:2.5"),
          (1 / 3, "1:3"), (0.25, "1:4"), (0.2, "1:5"), (1 / 6, "1:6"), (0.125, "1:8"), (0.1, "1:10"),
          (1 / 15, "1:15"), (0.05, "1:20"))  # fmt: skip
LEFT = 30.0  # mm at the left of a view for dimensions across the part
BELOW = 24.0  # mm under a view for distances along it
KEY = 40.0  # mm: the square for the end view
TITLE = 23.0  # mm: height of the title block


def drawing(
    part: MadePart,
    path: Path,
    *,
    name: str = "",
    revision: str = "",
    quantity: int = 1,
    team: TeamProfile | None = None,
    use: PartUse | None = None,
) -> Path:
    """Write the drawing. ``revision`` is the letter from the part package, when there is one.

    ``use`` is what :func:`~frccad.fab.fits.find_uses` knows about the part: what goes in each hole.
    """
    team, part = team or load_profile(), part.as_cut()
    rows = hole_table(part)
    label = part.part_id or part.description
    sheet = Sheet(path, f"{label} drawing, {stamp(part)}", landscape=True, foot="Break all sharp edges.")
    if _seen_from_the_side(part):
        view = view_frame(part)
        views = {"": look(part, view.z_axis, view.y_axis, view.origin)}
    else:
        views = {f: _face_view(part, f) for f in _faces(part, rows)}
    scale, text = _scale(views, sheet)
    _title(sheet, part, team, name or part.description, revision, quantity, text)
    y = sheet.top - TITLE - 9
    for face, view in views.items():
        left, low, _, high = view.limits()
        tall = scale * (high - low)
        if y - tall - BELOW < MARGIN + 4:
            sheet.next_page()
            y = sheet.top - 14
        x = MARGIN + LEFT
        at = (x - scale * left, y - tall - scale * low)
        _face(sheet, part, face, view, at, scale, [r for r in rows if r.face == face])
        y -= tall + BELOW + 9
    y = _notes(sheet, part, team, rows, y + 5, use)
    if isinstance(part, Plate) and is_shaped(part):
        y = _corner_table(sheet, part, y)
    if rows:
        _table(sheet, part, rows, y, use.by_label(part, rows) if use else {})
    return sheet.save()


def _faces(part: MadePart, rows: Sequence[HoleRow]) -> list[str]:
    """The faces to draw: those with holes or with an angled cut, or the first one."""
    faces = list(dict.fromkeys(r.face for r in rows))
    if isinstance(part, RectTube):  # an angled cut is drawn on the face that shows its angle
        faces += [c.face for c in (part.start_cut, part.end_cut) if c and c.angle and c.face not in faces]
    return [f for f in part.faces() if f in faces] or [next(iter(part.faces()))]


def _seen_from_the_side(part: MadePart) -> bool:
    """Round parts whose named faces, if any, are only their ends."""
    return str(part.stock().get("form")) in {"round bar", "silicone tube"} or not part.faces()


def view_frame(part: MadePart) -> Frame:
    """Where to look at a part from: Z towards the eye, and X along the part."""
    if _seen_from_the_side(part):
        return Frame.looking((0, 0, 0), "+X", "+Z")
    return next(iter(part.faces().values()))


def _face_view(part: MadePart, face: str) -> Drawing2:
    """A face from outside: X along the part to the right, Y across it upwards."""
    f = part.faces()[face]
    return look(part, f.z_axis, f.y_axis, f.origin)


def _scale(views: dict[str, Drawing2], sheet: Sheet) -> tuple[float, str]:
    """The largest usual scale at which every view fits across the page, and two fit down it."""
    room = sheet.right - MARGIN - LEFT - 4
    limits = [v.limits() for v in views.values()]
    wide = max(r - x for x, _, r, _ in limits)
    tall = max(t - b for _, b, _, t in limits)
    high = (sheet.top - TITLE - 9 - MARGIN) / min(len(views), 2) - BELOW - 12
    fits = [s for s in SCALES if s[0] * wide <= room and s[0] * tall <= high]
    return fits[0] if fits else (min(room / wide, high / tall), "not to a standard scale")


def _title(
    sheet: Sheet, part: MadePart, team: TeamProfile, name: str, revision: str, quantity: int, scale: str
) -> None:
    x, y, w = MARGIN, sheet.top - TITLE, sheet.right - MARGIN
    sheet.box(x, y, w, TITLE, width=0.4)
    label = part.part_id or name
    sheet.text(x + 3, y + TITLE - 8, label, size=18 if len(label) < 24 else 12, bold=True)
    if part.part_id:
        sheet.text(x + 3, y + TITLE - 14.5, name, size=11)
    sheet.text(x + 3, y + 3, f"Team {team.team}   Inches first, mm in brackets", size=8, color=GREY)
    cells = (
        ("Material", f"{part.material}"), ("Make", str(quantity)), ("Revision", revision or "-"),
        ("Version", stamp(part)), ("Scale", scale),
    )  # fmt: skip
    widths = (34.0, 14.0, 20.0, 24.0, 22.0)
    left = x + w - sum(widths)
    for (head, value), wide in zip(cells, widths, strict=True):
        sheet.line([(left, y), (left, y + TITLE)], width=0.2)
        sheet.text(left + 2, y + TITLE - 5, head, size=7.5, color=GREY)
        sheet.paragraph(
            left + 2, y + TITLE - 12, value, wide - 3, size=10 if len(value) < 12 else 8, bold=True
        )
        left += wide


def _face(
    sheet: Sheet, part: MadePart, face: str, view: Drawing2, at: tuple[float, float], scale: float,
    rows: Sequence[HoleRow],
) -> None:  # fmt: skip
    to_page = sheet.draw(view, at, scale)
    left, low, right, high = view.limits()
    d = datum(part, face) if face else Datum("start", "centreline", 0.0, 0.0, 1)
    (x0, y0), (x1, y1) = to_page(left, low), to_page(right, high)
    sheet.text(x0, y1 + 2.5, f"{face.upper()} FACE" if face else "SIDE VIEW", size=10, bold=True)
    for r in rows:
        x, y = to_page(r.hole.x, r.hole.y)
        reach = scale * r.hole.hole.diameter / 2 + 1.2
        sheet.line([(x - reach, y), (x + reach, y)], width=0.1, color=GREY)
        sheet.line([(x, y - reach), (x, y + reach)], width=0.1, color=GREY)
    if face and isinstance(part, Plate) and is_shaped(part):
        _corner_labels(sheet, part, face, to_page)
    _along(sheet, part, rows, (x0, y0, x1, y1), d, right - left)
    _across(sheet, rows, to_page, (x0, y0, y1), d)
    if d.edge != "centreline":  # the two datum edges are heavy lines, on the paper as on the metal
        here = to_page(0, d.y0)[1]
        sheet.line([(x0, here), (x0 + 14, here)] if d.way > 0 else [(x1 - 14, here), (x1, here)], width=0.7)


def _along(
    sheet: Sheet, part: MadePart, rows: Sequence[HoleRow], box: tuple[float, float, float, float], d: Datum,
    length: float,
) -> None:  # fmt: skip
    """Distances from the datum end, on upright labels under the view."""
    x0, y0, x1, y1 = box
    marks: dict[float, list[str]] = {}
    for r in rows:
        marks.setdefault(round(r.from_end, 3), []).append(r.tag)
    items = [
        (0.0, "0"),
        *((v, f"{inches(v)}  {tag_words(t)}") for v, t in marks.items()),
        (length, inches(length)),
    ]
    items += [(v, words) for v, words in _shaft_steps(part) if all(abs(v - i[0]) > 0.01 for i in items)]
    items.sort()
    zero, one = (x0, x1) if d.way > 0 else (x1, x0)
    where = [zero + (one - zero) * v / length for v, _ in items]
    place = spread(where, 3.4, x0 - 3, sheet.right - 2)
    for (v, words), x, label in zip(items, where, place, strict=True):
        sheet.line([(x, y0 - 0.8), (x, y0 - 2.6), (label, y0 - 5.0)], width=0.12)
        bold = v in (0.0, length)
        sheet.text(label + 1.0, y0 - 5.6, words, size=7.5, turn=90, align="right", bold=bold)
    beside = min(place) - 2.5 if d.way > 0 else max(place) + 5.5
    sheet.text(beside, y0 - 5.6, d.end.upper(), size=8, bold=True, turn=90, align="right")
    x = zero - 0.3 * d.way
    sheet.line([(x, y0), (x, y1)], width=0.7)


def _shaft_steps(part: MadePart) -> list[tuple[float, str]]:
    """Shoulders and grooves of a turned shaft, from its start end."""
    if not isinstance(part, HexShaft):
        return []
    out = []
    if part.start_turn:
        out.append((part.start_turn.length, f"{inches(part.start_turn.length)}  shoulder"))
    if part.end_turn:
        at = part.length - part.end_turn.length
        out.append((at, f"{inches(at)}  shoulder"))
    out += [(g.at, f"{inches(g.at)}  groove") for g in part.grooves]
    return out


def _across(
    sheet: Sheet, rows: Sequence[HoleRow], to_page: Any, box: tuple[float, float, float], d: Datum
) -> None:
    """Distances from the datum edge, at the left of the view."""
    x0, y0, y1 = box
    edge, zero = d.edge, d.y0
    values = {round(r.from_edge, 3): r.hole.y for r in rows}
    if edge == "centreline":
        values = {k: v for k, v in values.items() if abs(k) > 0.001}
        if not values:
            return
    items = [(to_page(0, zero)[1], "0"), *((to_page(0, y)[1], inches(v)) for v, y in values.items())]
    items.sort()
    middle = (y0 + y1) / 2
    room = max((y1 - y0) / 2 + 3, 1.75 * len(items))
    place = spread([i[0] for i in items], 3.3, middle - room, middle + room)
    for (y, words), label in zip(items, place, strict=True):
        sheet.line([(x0 - 1.2, y), (x0 - 3.0, y), (x0 - 6.0, label)], width=0.12)
        sheet.text(x0 - 6.8, label - 0.9, words, size=7.5, align="right", bold=words == "0")
    side = "" if "edge" in edge or edge == "centreline" else " side"
    sheet.text(x0 - 17.5, middle, f"from {edge}{side}", size=7, turn=90, align="center", color=GREY)


def _loops(part: Plate) -> list[tuple[str, tuple[tuple[float, float], ...]]]:
    """The outline and the windows of the top face, each with the first part of its corners' names."""
    return [("c", part.outline), *((f"w{k}-", w) for k, w in enumerate(part.cutouts, 1))]


def _corner_labels(sheet: Sheet, part: Plate, face: str, to_page: Any) -> None:
    """Each corner's name, a little towards the middle."""
    up = 1 if face == "top" else -1
    for name, loop in _loops(part):
        middle = [sum(p[k] for p in loop) / len(loop) for k in (0, 1)]
        for i, p in enumerate(loop, 1):
            away = math.dist(p, middle) or 1.0
            u, v = ((m - q) / away for m, q in zip(middle, p, strict=True))
            x, y = to_page(p[0], up * p[1])
            sheet.text(x + 4 * u, y + 4 * up * v - 1, f"{name}{i}", size=7, align="center", color=GREY)


def _corner_table(sheet: Sheet, part: Plate, y: float) -> float:
    """Where to cut: every corner measured from the two datum edges."""
    d = datum(part, "top")
    rows = [
        [f"{name}{i}", *map(both, d.measure(*p))]
        for name, loop in _loops(part)
        for i, p in enumerate(loop, 1)
    ]
    if y - 18 - 6 * min(len(rows), 4) < MARGIN + 6:
        sheet.next_page()
        y = sheet.top - 14
    words = "Corners of the outline"
    if part.corner_radius:
        words += f", before they are rounded to a radius of {both(part.corner_radius)}"
    if part.cutouts:
        words += "; w1-1 is corner 1 of window 1"
    sheet.text(MARGIN, y - 4, words, size=10, bold=True)
    heads = ["Corner", f"From {d.end}", f"From {d.edge}"]
    return sheet.table(MARGIN, y - 6.5, heads, rows, [20, 48, 48], size=8) - 4


def _notes(
    sheet: Sheet, part: MadePart, team: TeamProfile, rows: Sequence[HoleRow], y: float, use: PartUse | None
) -> float:
    """Stock, end cuts, lathe work and tolerances."""
    lines = stock_lines(part) + tolerance_lines(part, team, rows)
    lines += [("Not drawn here", m.words) for m in (use.marked if use else ())]
    key = part.stock().get("form") != "sheet" and not _seen_from_the_side(part)
    wide = sheet.right - MARGIN - 36 - (KEY if key else 0)
    need = max(5 * sum(len(wrap(t, wide, 8.5)) for _, t in lines) + 10, KEY if key else 0)
    if y - need < MARGIN + 4:
        sheet.next_page()
        y = sheet.top - 14
    if key:
        _end_view(sheet, part, sheet.right - KEY / 2, y - KEY / 2)
    bottom = y - need
    sheet.text(MARGIN, y - 4, "Stock and tolerances", size=10, bold=True)
    y -= 9.5
    for head, words in lines:
        sheet.text(MARGIN, y, head, size=8.5, color=GREY)
        y = sheet.paragraph(MARGIN + 34, y, words, wide, size=8.5) - 0.7
    return min(y - 3, bottom) if key else y - 3


def _end_view(sheet: Sheet, part: MadePart, x: float, y: float) -> None:
    """The start end with the name of every face, so that nobody has to guess which side is TOP."""
    faces = part.faces()
    first = next(iter(faces.values()))
    along = first.x_axis
    view = look(part, (-along[0], -along[1], -along[2]), first.z_axis)
    left, low, right, high = view.limits()
    scale = 0.4 * KEY / max(right - left, high - low)
    sheet.draw(Drawing2(view.visible), (x, y), scale, width=0.3)
    side = tuple(-v for v in first.y_axis)  # to the right, seen from the start end
    for name, f in faces.items():
        u = sum(a * b for a, b in zip(f.z_axis, side, strict=True))
        v = sum(a * b for a, b in zip(f.z_axis, first.z_axis, strict=True))
        reach = scale * abs(sum(a * b for a, b in zip(f.origin, f.z_axis, strict=True))) + 1.6
        turn = 90 if abs(u) > 0.9 else 0
        shift = 1.0 if v < -0.1 and not turn else 0.0
        px, py = x + u * (reach + (1.0 if turn else 0.0)), y + v * reach - 2.0 * shift
        align = "center" if abs(u) < 0.1 or turn else ("left" if u > 0 else "right")
        sheet.text(px + (1.0 if turn and u > 0 else 0.0), py, name.upper(), size=7, turn=turn, align=align)
    sheet.text(x, y - KEY / 2 + 1.5, "seen from START", size=7, align="center", color=GREY)


def stock_lines(part: MadePart) -> list[tuple[str, str]]:
    """What to take from the rack, and how to cut and turn it."""
    s = part.stock()
    form, length, saw = str(s.get("form", "stock")), float(s["length"]), saw_length(part)
    out = []
    if form == "rectangular tube":
        size = " x ".join(f"{to_inch(float(s[k])):g}" for k in ("width", "height", "wall"))
        out.append(("Stock", f"{size} in tube, {part.material}"))
        out.append(("Cut length", both(length)))
    elif form == "sheet":
        out.append(("Stock", f"{to_inch(float(s['thickness'])):g} in sheet, {part.material}"))
        out.append(("Blank size", f"{both(length)} x {both(float(s['width']))}"))
        if isinstance(part, FlatSheet):
            out.append(("Keep it flat", part.how_it_curves))
        if isinstance(part, Plate) and part.corner_radius:
            out.append(("Corners", f"rounded to a radius of {both(part.corner_radius)}"))
    elif form == "round bar":
        d = float(s["diameter"])
        out.append(("Stock", f"round bar, {round(to_inch(d), 3):g} in or larger, {part.material}"))
        out.append(("Outside", f"{both(d)} diameter"))
        out += [("Saw to", both(saw)), ("Length", both(length))]
        if isinstance(part, TurnedSpacer):
            out.append(("Hole", f"{drill_for(part.bore)}, right through"))
    elif isinstance(part, SiliconeSleeve):
        out.append(("Stock", f"silicone tube, {to_inch(part.free_inside):g} in inside diameter"))
        out.append(("Cut length", both(length)))
        out.append(("On the roller", f"{both(part.length)} long. The tube gets shorter as it stretches"))
    else:
        out.append(("Stock", f"{_round_size(s)}{form}, {part.material}"))
        if saw > length:
            out += [("Saw to", both(saw)), ("Finished", f"{both(length)} long, after the lathe")]
        else:
            out.append(("Cut length", both(length)))
    if isinstance(part, RectTube):
        ends = (("Start cut", part.start_cut), ("End cut", part.end_cut))
        out += [(name, miter_words(part, cut.angle, cut.face)) for name, cut in ends if cut and cut.angle]
    if isinstance(part, HexShaft):
        out += _lathe_lines(part)
    return out


def _round_size(s: Mapping[str, str | float]) -> str:
    if s.get("form") == "round tube":
        sizes = (to_inch(float(s[k])) for k in ("outside_diameter", "inside_diameter"))
        return "{:g} in OD x {:g} in ID ".format(*sizes)
    return f"{to_inch(float(s['across_flats'])):g} in " if "across_flats" in s else ""


def miter_words(part: RectTube, angle: float, face: str) -> str:
    """Which side keeps the long point, in the words painted on the tube."""
    side = {"top": ("right", "left"), "left": ("bottom", "top")}[face][0 if angle > 0 else 1]
    return (
        f"{abs(angle):g} degrees from square, seen from the {face} face. The long point is on the {side} "
        "side, and the cut length is measured to it."
    )


def _lathe_lines(part: HexShaft) -> list[tuple[str, str]]:
    out = []
    for end, turn, tap in (("start", part.start_turn, part.start_tap), ("end", part.end_turn, part.end_tap)):
        if turn:
            out.append((f"Turn {end}", f"{both(turn.diameter)} diameter, {both(turn.length)} long"))
        if tap:
            out.append(
                (
                    f"Tap {end}",
                    f"drill {drill_for(tap.diameter)}, {both(tap.depth)} deep, then tap {tap.thread}",
                )
            )
    out += [
        ("Groove", f"{both(g.diameter)} diameter, {both(g.width)} wide, near edge {both(g.at)} from START")
        for g in part.grooves
    ]
    return out


def tolerance_lines(part: MadePart, team: TeamProfile, rows: Sequence[HoleRow]) -> list[tuple[str, str]]:
    """What the shop can hold, what the screws need, and which of those numbers is still a guess."""
    a = team.accuracy
    keys = [Accuracy.LATHE if part.stock().get("form") == "round bar" else Accuracy.SAW]
    drilled = [r for r in rows if not is_drilled_on_lathe(part, r.hole)]
    keys += [Accuracy.GUIDE, Accuracy.HAND] if drilled else []
    if isinstance(part, HexShaft):
        keys.append(Accuracy.LATHE)
    words = {
        Accuracy.SAW: "cut length", Accuracy.GUIDE: "hole position with a printed guide",
        Accuracy.HAND: "hole position marked by hand", Accuracy.LATHE: "turned diameter",
    }  # fmt: skip
    out = [("This shop holds", "; ".join(f"{words[k]} within {_small(a[k].value)}" for k in keys) + ".")]
    if any(not a[k].confirmed for k in keys):
        out.append(("Not confirmed", "The team has not measured these yet. Check the first part made."))
    needs = [(n, r.tag) for r in rows if (n := position_needed(r.hole)) is not None]
    if needs:
        least = min(needs)[0]
        some = tag_list([t for n, t in needs if n < least + 0.01])
        text = (
            f"The screws still fit if a hole is up to {_small(least)} out of place ({some}), and half of "
            "that where a screw goes into a thread and not into a nut."
        )
        guide = a[Accuracy.GUIDE].value
        if tight := [t for n, t in needs if n < guide]:
            text += (
                f" A guide holds {_small(guide)}, so drill {tag_list(tight)} through the mating part, if "
                "that has plain holes and no threads."
            )
        out.append(("Holes need", text))
    return out


def _small(length: float) -> str:
    return f"{to_inch(length):.3f} in ({length:.2f} mm)"


def _table(sheet: Sheet, part: MadePart, rows: Sequence[HoleRow], y: float, uses: Mapping[str, str]) -> float:
    if y - 12 - 6 * min(len(rows), 4) < MARGIN + 6:
        sheet.next_page()
        y = sheet.top - 14
    sheet.text(MARGIN, y - 4, "Holes", size=10, bold=True)
    end = datum(part, rows[0].face).end
    heads, body, widths = hole_cells(rows, end, uses)
    return sheet.table(MARGIN, y - 6.5, heads, body, widths, size=8)


def hole_cells(
    rows: Sequence[HoleRow], end: str, uses: Mapping[str, str] | None = None
) -> tuple[list[str], list[list[str]], list[float]]:
    """Headings, cells and column widths of the hole table, for drawings and job cards.

    ``uses`` says by label what goes in each hole. Without it the table says why the hole was drilled.
    """
    heads = ["Hole", "Face", f"From {end}", "From side", "Do this", "For"]
    body = []
    for r in rows:
        middle = r.edge in {"centreline", "middle"}
        edge = f"{both(r.from_edge)}, {r.edge}"
        body.append([
            r.tag, r.face, both(r.from_end), "on the centre" if middle and abs(r.from_edge) < 1e-3 else edge,
            r.action, (uses or {}).get(r.tag) or r.hole.reason or "-",
        ])  # fmt: skip
    return heads, body, [13.0, 16.0, 39.0, 54.0, 72.0, 63.0]


__all__ = ["drawing", "hole_cells", "miter_words", "stock_lines", "tolerance_lines", "view_frame"]
