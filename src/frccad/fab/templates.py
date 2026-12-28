"""Full-size paper templates: tape one on, line up two edges, and punch the hole centres.

::

    paper_template(tube, Path("out/INT-003-template.pdf"))              # every face that has holes
    paper_template(plate, Path("out/plate.pdf"), faces=["top"])

Printers and print dialogs quietly change the scale, and paper changes size with damp air. So every page
has a 6 in bar in **both** directions, with a box for what it really measures. A page that is off by more
than 0.015 in over 6 in is not used. Each piece of a long part is placed from the datum edges with a tape
measure, never from the piece before it, so errors do not add up. A plate that takes several pages starts with
a map that shows where each page goes.

A plate that is not a plain rectangle gets a template of its whole outline, to cut it by. Paper does not lie
flat on round stock, so round tube has no template. The end of a round bar is flat, so holes beside its middle
get one, to cut out along its circle.
"""

from __future__ import annotations

import math
from collections.abc import Callable, Sequence
from dataclasses import dataclass
from pathlib import Path

from frccad.checks.manufacturing import Circle, Line, drill_for, face_outline
from frccad.core.features import MadePart
from frccad.fab.planning import shots
from frccad.fab.sheets import GREY, MARGIN, Point, Sheet, inches, text_width
from frccad.fab.shop import (
    Datum,
    FabError,
    datum,
    face_limits,
    hole_table,
    is_drilled_on_lathe,
    is_drilled_with_guide,
    is_shaped,
    stamp,
)
from frccad.units import inch, to_inch

BAR = inch(6)
ACCEPT_IN = 0.015  # over 6 in: a quarter of one percent, or a third of a hand layout error at the far end
# Room on one landscape page beside the bars and the heading.
TILE = (inch(9), inch(5.5))
ToPage = Callable[[float, float], Point]
GUTTER = 13.0  # mm between two strips on one page, for the labels
AIR = 5.0  # mm between the edge of a page and a hole, when the holes leave room for it
ROUND = {"round tube", "silicone tube"}


@dataclass(frozen=True, slots=True)
class Mark:
    """A hole as it is seen on one face."""

    tag: str
    x: float
    y: float
    diameter: float
    words: str


@dataclass(frozen=True, slots=True)
class Piece:
    """One rectangle of a face that fits on a page, in the face's coordinates."""

    face: str
    x: tuple[float, float]
    y: tuple[float, float]


def has_template(part: MadePart) -> bool:
    """Whether there is anything to print: holes in a flat face, or the shape of a plate."""
    form = str(part.stock().get("form", ""))
    holes = [h for h in part.holes if not is_drilled_on_lathe(part, h)]
    return form not in ROUND and (bool(holes) or is_shaped(part))


def paper_template(
    part: MadePart, path: Path, *, faces: Sequence[str] | None = None, title: str = ""
) -> Path:
    """Write a 1:1 PDF of every face with holes, and of the outline of a shaped plate.

    Holes through both walls appear on both faces.
    """
    part = part.as_cut()
    marks = _marks(part)
    if unknown := set(faces or ()) - set(part.faces()):
        raise FabError(f"no face named {', '.join(sorted(unknown))}; use {', '.join(part.faces())}")
    form = str(part.stock().get("form", ""))
    if form in ROUND:
        raise FabError(
            f"paper does not lie flat on {form}; measure the holes of {part.description} from its START end, "
            "along a scribed line"
        )
    if is_shaped(part):
        marks.setdefault("top", [])
    wanted = [f for f in part.faces() if f in marks and (faces is None or f in faces)]
    if not wanted:
        raise FabError(f"{part.description} has no holes to mark on {', '.join(faces or ['any face'])}")
    name = title or part.part_id or part.description
    foot = "Cut the paper along the heavy lines. Those edges of the paper meet the edges of the metal."
    sheet = Sheet(path, f"{name} template, {stamp(part)}", landscape=True, foot=foot)
    pages = _pages([p for f in wanted for p in pieces(part, f, marks[f])])
    maps = wanted if part.stock().get("form") == "sheet" and len(pages) > 1 else []
    for n, face in enumerate(maps):
        if n:
            sheet.next_page()
        _map(sheet, name, part, face, marks[face], pages, len(maps) + 1)
    for n, page in enumerate(pages):
        if n or maps:
            sheet.next_page()
        _frame(sheet, name, part, first=sheet.page == 1)
        y = sheet.top - 21.0
        for piece in page:
            tall = piece.y[1] - piece.y[0]
            _piece(sheet, part, piece, marks[piece.face], (MARGIN + 13.0, y - tall))
            y -= tall + GUTTER
    return sheet.save()


def _marks(part: MadePart) -> dict[str, list[Mark]]:
    """Every hole by face, whatever tool makes it."""
    rows = {r.tag: r for r in hole_table(part)}
    out: dict[str, list[Mark]] = {}
    for s in shots(part):
        d, tap = s.hole.hole.diameter, s.hole.hole.thread
        words = drill_for(d).name + (f", tap {tap}" if tap else "")
        if not is_drilled_with_guide(s.hole):
            words = rows[s.tag].work
        out.setdefault(s.face, []).append(Mark(s.tag, s.x, s.y, d, words))
    return out


def pieces(part: MadePart, face: str, marks: Sequence[Mark]) -> list[Piece]:
    """Cut a face into page-size rectangles, moving a boundary that would cut through a hole.

    Only pieces with a hole in them are used, and for a shaped plate those that its outline passes too.
    """
    xs, ys = face_limits(part, face)
    form = part.stock().get("form")
    if form not in {"sheet", "round bar"}:  # a flat stops at a turned end, and the part goes on
        xs = (0.0, float(part.stock()["length"]))
    d = datum(part, face)
    across = _cuts(*xs, TILE[0], [(m.x, m.diameter / 2) for m in marks], d.way)
    up = _cuts(*ys, TILE[1], [(m.y, m.diameter / 2) for m in marks], d.side)
    spots = [(m.x, m.y) for m in marks]
    if is_shaped(part) and face == "top":
        spots += [p for e in face_outline(part, face) for p in _points_along(e)]
    out = [Piece(face, x, y) for y in up for x in across]
    return [p for p in out if any(p.x[0] <= x <= p.x[1] and p.y[0] <= y <= p.y[1] for x, y in spots)]


def _points_along(e: Line | Circle) -> list[Point]:
    """Points on an edge of the outline, a few mm apart. A hole is not part of the outline."""
    if isinstance(e, Line):
        n = int(math.dist(e.a, e.b) / 3) + 2
        (ax, ay), (bx, by) = e.a, e.b
        return [(ax + (bx - ax) * i / n, ay + (by - ay) * i / n) for i in range(n + 1)]
    turns = [math.radians(i) for i in range(360)] if e.rim else []
    return [(e.center[0] + e.radius * math.cos(t), e.center[1] + e.radius * math.sin(t)) for t in turns]


def _cuts(
    low: float, high: float, room: float, holes: Sequence[tuple[float, float]], way: int
) -> list[tuple[float, float]]:
    """Stretches of at most ``room``, measured from the low end, or from the high end when ``way`` is -1.

    Every cut is a whole number of eighths of an inch from there, which is easy to measure. It is the furthest
    one with :data:`AIR` round every hole. Holes can leave no such place. Then it is the one with the most
    air, and may cross a hole. That does no harm: a hole is drawn whole on the page that has its centre. Each
    stretch takes at least a quarter of the room, so this always ends.
    """
    if way < 0:
        back = _cuts(-high, -low, room, [(-x, r) for x, r in holes], 1)
        return [(-b, -a) for a, b in back]
    most, at = int(to_inch(room) * 8 + 1e-6), 0  # in eighths of an inch

    def place(k: int) -> float:
        return low + inch(k / 8)

    def air(k: int) -> tuple[float, int]:
        """Between this place and the nearest hole, up to what is needed. Of equal ones, the further."""
        return min([AIR, *(abs(x - place(k)) - r for x, r in holes)]), k

    out = []
    while high - place(at) > room + 1e-6:
        cut = max(range(at + most // 4, at + most + 1), key=air)
        out.append((place(at), place(cut)))
        at = cut
    return [*out, (place(at), high)]


def _pages(items: Sequence[Piece]) -> list[list[Piece]]:
    """Stack low strips on one page."""
    out: list[list[Piece]] = []
    room = 0.0
    for p in items:
        tall = p.y[1] - p.y[0]
        if out and tall + GUTTER <= room:
            out[-1].append(p)
        else:
            out.append([p])
            room = TILE[1] + GUTTER
        room -= tall + GUTTER
    return out


def _heading(sheet: Sheet, name: str, part: MadePart, *, first: bool) -> None:
    top = sheet.top
    if not first:
        sheet.box(MARGIN - 1, top - 9, sheet.width, 12, width=0.01, color=(1, 1, 1), fill=(1, 1, 1))
    wide = sheet.text(MARGIN, top - 5, name, size=15, bold=True)
    sheet.text(MARGIN + wide + 4, top - 5, f"version {stamp(part)}", size=10)
    sheet.text(sheet.right, top - 5, f"Page {sheet.page}", size=15, bold=True, align="right")


def _map(
    sheet: Sheet, name: str, part: MadePart, face: str, marks: Sequence[Mark],
    pages: Sequence[Sequence[Piece]], first: int,
) -> None:  # fmt: skip
    """The whole plate, small, with the number of the page that goes on each place."""
    _heading(sheet, name, part, first=sheet.page == 1)
    d = datum(part, face)
    words = f"{face.upper()} FACE. Do not measure on this page. The pages after it are full size."
    sheet.text(MARGIN, sheet.top - 11, words, size=9)
    sheet.text(
        MARGIN, sheet.top - 16,
        f"Place every page from {d.end.upper()} and {d.edge.upper()} with a tape measure, never from the "
        "page beside it.", size=9,
    )  # fmt: skip
    xs, ys = face_limits(part, face)
    room = (sheet.right - MARGIN - 30, sheet.top - MARGIN - 34)
    scale = min(room[0] / (max(xs) - min(xs)), room[1] / (max(ys) - min(ys)))
    left, low = MARGIN + 15, MARGIN + 10

    def to_page(x: float, y: float) -> Point:
        return left + scale * (x - min(xs)), low + scale * (y - min(ys))

    for number, page in enumerate(pages, first):
        for piece in page:
            if piece.face == face:
                (x0, y0), (x1, y1) = to_page(piece.x[0], piece.y[0]), to_page(piece.x[1], piece.y[1])
                sheet.box(x0, y0, x1 - x0, y1 - y0, width=0.15, color=GREY)
                sheet.text((x0 + x1) / 2, (y0 + y1) / 2 - 3, str(number), size=24, align="center", color=GREY)
    for e in face_outline(part, face):
        if isinstance(e, Line):
            sheet.line([to_page(*e.a), to_page(*e.b)], width=0.35)
        elif e.rim:
            sheet.circle(*to_page(*e.center), scale * e.radius, width=0.35)
    for m in marks:
        x, y = to_page(m.x, m.y)
        sheet.circle(x, y, max(scale * m.diameter / 2, 0.6), width=0.15)
        sheet.text(x + scale * m.diameter / 2 + 1, y + 0.6, m.tag, size=7)
    (x0, y0), (x1, y1) = to_page(min(xs), min(ys)), to_page(max(xs), max(ys))
    x = x0 - 0.6 if d.way > 0 else x1 + 0.6
    sheet.line([(x, y0), (x, y1)], width=0.8)
    sheet.text(
        x - 3 if d.way > 0 else x + 5,
        (y0 + y1) / 2,
        d.end.upper(),
        size=10,
        bold=True,
        turn=90,
        align="center",
    )
    y = y0 - 0.6 if d.side > 0 else y1 + 0.6
    sheet.line([(x0, y), (x1, y)], width=0.8)
    sheet.text(
        (x0 + x1) / 2, y - 4.5 if d.side > 0 else y + 2, d.edge.upper(), size=10, bold=True, align="center"
    )


def _frame(sheet: Sheet, name: str, part: MadePart, *, first: bool) -> None:
    """The heading and the two scale bars."""
    top = sheet.top
    _heading(sheet, name, part, first=first)
    sheet.text(MARGIN, top - 10, 'Print at 100 % ("Actual size", not "Fit"). Center punch only.', size=9)
    # The bar along X, low on the page.
    x, y = MARGIN + 13.0, MARGIN + 10.0
    _bar(sheet, (x, y), (x + BAR, y))
    sheet.text(x, y - 5.5, "This bar must measure 6.000 in.", size=8)
    _measured(sheet, x + 62, y - 7.0)
    sheet.text(
        x + 100,
        y - 5.5,
        f"Accept {6 - ACCEPT_IN:.3f} to {6 + ACCEPT_IN:.3f}. Else fix the print settings.",
        size=8,
    )
    # The bar along Y, at the right-hand side.
    x, y = sheet.right - 8.0, MARGIN + 10.0
    _bar(sheet, (x, y), (x, y + BAR))
    sheet.text(x + 5, y, "This bar must measure 6.000 in too.", size=8, turn=90)
    sheet.text(x + 5, y + 55, "Measured:", size=8, turn=90)
    sheet.box(x + 1.4, y + 70, 5.4, 22, width=0.25)


def _bar(sheet: Sheet, a: tuple[float, float], b: tuple[float, float]) -> None:
    upright = a[0] == b[0]
    sheet.line([a, b], width=0.25)
    for i in range(7):
        t = i / 6
        x, y = a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])
        size = 3.0 if i in (0, 6) else 1.6
        sheet.line([(x - size, y), (x, y)] if upright else [(x, y), (x, y + size)], width=0.15)


def _measured(sheet: Sheet, x: float, y: float) -> None:
    sheet.text(x - 15, y + 1.5, "Measured:", size=8)
    sheet.box(x, y, 22, 5.4, width=0.25)


def _piece(
    sheet: Sheet, part: MadePart, piece: Piece, marks: Sequence[Mark], at: tuple[float, float]
) -> None:
    (x0, x1), (y0, y1) = piece.x, piece.y
    d = datum(part, piece.face)

    def to_page(x: float, y: float) -> tuple[float, float]:
        return at[0] + x - x0, at[1] + y - y0

    sheet.pdf.saveState()
    clip = sheet.pdf.beginPath()
    mm = 72 / 25.4
    clip.rect((at[0] - 0.5) * mm, (at[1] - 0.5) * mm, (x1 - x0 + 1) * mm, (y1 - y0 + 1) * mm)
    sheet.pdf.clipPath(clip, stroke=0)
    for e in face_outline(part, piece.face):
        if isinstance(e, Line):
            sheet.line([to_page(*e.a), to_page(*e.b)], width=0.18)
        elif e.rim or not _is_mark(e, marks):
            sheet.circle(*to_page(*e.center), e.radius, width=0.12)
    sheet.pdf.restoreState()
    end = part.stock().get("form") == "round bar"
    if end:
        words = "Cut along the circle, and line it up with the rim of the bar."
        sheet.text(at[0] + x1 - x0 + 4, at[1] + (y1 - y0) / 2, words, size=8, bold=True)
    else:
        _edges(sheet, part, piece, to_page)
    inside = [m for m in marks if x0 <= m.x <= x1 and y0 <= m.y <= y1]
    for m in inside:
        x, y = to_page(m.x, m.y)
        sheet.circle(x, y, m.diameter / 2, width=0.12)
        reach = m.diameter / 2 + 2.0
        sheet.line([(x - reach, y), (x + reach, y)], width=0.1)
        sheet.line([(x, y - reach), (x, y + reach)], width=0.1)
        _tag(sheet, m, (x, y), inside, to_page, (at[0], at[0] + x1 - x0))
    where = f"{piece.face.upper()} FACE"
    if part.stock().get("form") == "sheet":
        (a, c), (b, e) = d.measure(x0, y0), d.measure(x1, y1)
        where += f", {inches(min(a, b))} to {inches(max(a, b))} in from the {d.end}"
        where += f", {inches(min(c, e))} to {inches(max(c, e))} in from the {d.edge}"
    elif not end and (x0, x1) != (0.0, float(part.stock()["length"])):
        where += f", from {inches(x0)} to {inches(x1)} in"
    # The name of a datum edge along the top goes between the piece and its heading.
    y = at[1] + y1 - y0 + (6.2 if d.side < 0 and part.stock().get("form") == "sheet" else 2.2)
    wide = sheet.text(at[0], y, where, size=10, bold=True)
    sheet.text(at[0] + wide + 3, y, f"{part.part_id} {stamp(part)}   " + _legend(inside), size=8)


def _legend(marks: Sequence[Mark]) -> str:
    """``A = #9``: which drill each letter needs."""
    found = {m.tag.rstrip("0123456789"): m.words for m in marks}
    return "   ".join(f"{k} = {v}" for k, v in sorted(found.items()))


def _is_mark(e: Circle, marks: Sequence[Mark]) -> bool:
    return any(abs(e.center[0] - m.x) < 0.02 and abs(e.center[1] - m.y) < 0.02 for m in marks)


def _edges(sheet: Sheet, part: MadePart, piece: Piece, to_page: ToPage) -> None:
    """Heavy lines on the edges that are lined up with the metal, and dashed lines where the tape goes."""
    d = datum(part, piece.face)
    tube = part.stock().get("form") != "sheet"
    _end_line(sheet, piece, d, to_page)
    (x0, x1), (y0, y1) = piece.x, piece.y
    low = d.side > 0
    edge = y0 if low else y1
    a, b = to_page(x0, edge), to_page(x1, edge)
    y = a[1] - 4.6 if low else a[1] + 1.8
    if abs(edge - d.y0) < 0.01:
        shift = -0.4 if low else 0.4
        sheet.line([(a[0], a[1] + shift), (b[0], b[1] + shift)], width=0.8)
        word = f"{d.edge.upper()} SIDE" if tube and d.edge != "centreline" else d.edge.upper()
        text = f"{word}: line this edge up"
    elif tube:
        return
    else:
        sheet.line([(a[0] - 3, a[1]), (b[0] + 1, b[1])], width=0.18, dash=(2, 1))
        text = f"{inches(d.measure(0, edge)[1])} in from {d.edge.upper()}"
    if low:
        sheet.text((a[0] + b[0]) / 2, y, text, size=8, bold=True, align="center")
    else:
        sheet.text(b[0], y, text, size=8, bold=True, align="right")


def _end_line(sheet: Sheet, piece: Piece, d: Datum, to_page: ToPage) -> None:
    """The side of the piece that is nearer to the datum end, with its distance from there."""
    (y0, y1), first = piece.y, d.way > 0
    x = piece.x[0] if first else piece.x[1]
    a, b = to_page(x, y0), to_page(x, y1)
    middle, out = (a[1] + b[1]) / 2, -1 if first else 1

    def label(words: str, size: float, line: int = 0) -> None:
        away = 3.0 + 4.0 * line if first else 5.5 + 3.5 * line
        sheet.text(a[0] + out * away, middle, words, size=size, bold=True, align="center", turn=90)

    away = d.measure(x, 0)[0]
    if abs(away) < 0.01:
        sheet.line([(a[0] + 0.4 * out, a[1]), (b[0] + 0.4 * out, b[1])], width=0.8)
        label(d.end.upper(), 10)
        return
    sheet.line([(a[0], a[1] - 3), (b[0], b[1] + 1)], width=0.18, dash=(2, 1))
    words = f"{inches(away)} in from {d.end.upper()}"
    if text_width(words, 8, bold=True) > y1 - y0 + 8:
        label(f"{inches(away)} in", 8, 1 if first else 0)
        label(f"from {d.end.upper()}", 8, 0 if first else 1)
    else:
        label(words, 8)


def _tag(
    sheet: Sheet, m: Mark, at: tuple[float, float], near: Sequence[Mark], to_page, limits: tuple[float, float]
) -> None:
    """The hole's name where it covers no other hole."""
    r = m.diameter / 2
    wide = text_width(m.tag, 8, bold=True)
    spots = [
        (r + 1.0, 1.0),
        (-r - 1.0 - wide, 1.0),
        (r + 1.0, -3.4),
        (-r - 1.0 - wide, -3.4),
        (-wide / 2, r + 2.4),
    ]
    others = [(*to_page(o.x, o.y), o.diameter / 2) for o in near if o is not m]

    def clear(s: tuple[float, float]) -> float:
        cx, cy = at[0] + s[0] + wide / 2, at[1] + s[1] + 1.0
        if not limits[0] <= cx - wide / 2 or not cx + wide / 2 <= limits[1]:
            return -1.0
        return min((((cx - x) ** 2 + (cy - y) ** 2) ** 0.5 - q for x, y, q in others), default=99.0)

    s = next((s for s in spots if clear(s) > 3.5), None) or max(spots, key=clear)
    sheet.text(at[0] + s[0], at[1] + s[1], m.tag, size=8, bold=True, halo=False)


__all__ = ["ACCEPT_IN", "Mark", "Piece", "has_template", "paper_template", "pieces"]
