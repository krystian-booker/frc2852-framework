"""Full-size paper templates: tape one on, line up two edges, and punch the hole centres.

::

    paper_template(tube, Path("out/INT-003-template.pdf"))              # every face that has holes
    paper_template(plate, Path("out/plate.pdf"), faces=["top"])

Printers and print dialogs quietly change the scale, and paper changes size with damp air. So every page
has a 6 in bar in **both** directions, with a box for what it really measures. A page that is off by more
than 0.015 in over 6 in is not used. Each piece of a long part is placed from the datum end with a tape
measure, never from the piece before it, so errors do not add up.
"""

from __future__ import annotations

from collections.abc import Callable, Sequence
from dataclasses import dataclass
from pathlib import Path

from frccad.checks.manufacturing import Circle, Line, drill_for, face_outline
from frccad.core.features import MadePart
from frccad.fab.planning import shots
from frccad.fab.sheets import MARGIN, Point, Sheet, inches, text_width
from frccad.fab.shop import FabError, datum, hole_table, stamp
from frccad.units import inch, to_inch

BAR = inch(6)
ACCEPT_IN = 0.015  # over 6 in: a quarter of one percent, or a third of a hand layout error at the far end
# Room on one landscape page beside the bars and the heading.
TILE = (inch(9), inch(5.5))
ToPage = Callable[[float, float], Point]
GUTTER = 13.0  # mm between two strips on one page, for the labels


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


def paper_template(
    part: MadePart, path: Path, *, faces: Sequence[str] | None = None, title: str = ""
) -> Path:
    """Write a 1:1 PDF of every face with holes. Holes through both walls appear on both faces."""
    marks = _marks(part)
    if unknown := set(faces or ()) - set(part.faces()):
        raise FabError(f"no face named {', '.join(sorted(unknown))}; use {', '.join(part.faces())}")
    wanted = [f for f in part.faces() if f in marks and (faces is None or f in faces)]
    if not wanted:
        raise FabError(f"{part.description} has no holes to mark on {', '.join(faces or ['any face'])}")
    name = title or part.part_id or part.description
    foot = "Cut the paper along the heavy lines. Those edges of the paper meet the edges of the metal."
    sheet = Sheet(path, f"{name} template, {stamp(part)}", landscape=True, foot=foot)
    pages = _pages([p for f in wanted for p in pieces(part, f, marks[f])])
    for n, page in enumerate(pages):
        if n:
            sheet.next_page()
        _frame(sheet, name, part, first=n == 0)
        y = sheet.top - 21.0
        for piece in page:
            tall = piece.y[1] - piece.y[0]
            _piece(sheet, part, piece, marks[piece.face], (MARGIN + 13.0, y - tall))
            y -= tall + GUTTER
    return sheet.save()


def _marks(part: MadePart) -> dict[str, list[Mark]]:
    """Holes by face. Countersinks, slots and anything else that is not drilled stays out."""
    actions = {r.tag: r.hole.hole.thread for r in hole_table(part)}
    out: dict[str, list[Mark]] = {}
    for s in shots(part):
        d = s.hole.hole.diameter
        words = drill_for(d).name + (f", tap {actions[s.tag]}" if actions[s.tag] else "")
        out.setdefault(s.face, []).append(Mark(s.tag, s.x, s.y, d, words))
    return out


def pieces(part: MadePart, face: str, marks: Sequence[Mark]) -> list[Piece]:
    """Cut a face into page-size rectangles, moving a boundary that would cut through a hole."""
    points = [p for e in face_outline(part, face) if isinstance(e, Line) for p in (e.a, e.b)]
    xs, ys = [p[0] for p in points], [p[1] for p in points]
    across = _cuts(min(xs), max(xs), TILE[0], [(m.x, m.diameter / 2) for m in marks])
    up = _cuts(min(ys), max(ys), TILE[1], [(m.y, m.diameter / 2) for m in marks])
    out = [Piece(face, x, y) for y in up for x in across]
    used = [p for p in out if any(p.x[0] <= m.x <= p.x[1] and p.y[0] <= m.y <= p.y[1] for m in marks)]
    return used


def _cuts(
    low: float, high: float, room: float, holes: Sequence[tuple[float, float]]
) -> list[tuple[float, float]]:
    out, at = [], low
    while high - at > room:
        cut = at + room
        for _ in holes:
            for x, r in holes:
                if abs(x - cut) < r + 5:
                    cut = x - r - 5
        if cut <= at + 1:
            raise FabError("the holes are too close together to cut this template into pages")
        cut = low + inch(int(to_inch(cut - low) * 8) / 8)  # an even eighth of an inch is easy to measure
        out.append((at, cut))
        at = cut
    return [*out, (at, high)]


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


def _frame(sheet: Sheet, name: str, part: MadePart, *, first: bool) -> None:
    """The heading and the two scale bars."""
    top = sheet.top
    if not first:
        sheet.box(MARGIN - 1, top - 9, sheet.width, 12, width=0.01, color=(1, 1, 1), fill=(1, 1, 1))
    wide = sheet.text(MARGIN, top - 5, name, size=15, bold=True)
    sheet.text(MARGIN + wide + 4, top - 5, f"version {stamp(part)}", size=10)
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
        elif not _is_mark(e, marks):
            sheet.circle(*to_page(*e.center), e.radius, width=0.12)
    sheet.pdf.restoreState()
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
        where += f", {inches(x0 - d.x0)} to {inches(x1 - d.x0)} in from the {d.end}"
    elif (x0, x1) != (0.0, float(part.stock()["length"])):
        where += f", from {inches(x0)} to {inches(x1)} in"
    y = at[1] + y1 - y0 + 2.2
    wide = sheet.text(at[0], y, where, size=10, bold=True)
    sheet.text(at[0] + wide + 3, y, f"{part.part_id} {stamp(part)}   " + _legend(inside), size=8)


def _legend(marks: Sequence[Mark]) -> str:
    """``A = #9``: which drill each letter needs."""
    found = {m.tag.rstrip("0123456789"): m.words for m in marks}
    return "   ".join(f"{k} = {v}" for k, v in sorted(found.items()))


def _is_mark(e: Circle, marks: Sequence[Mark]) -> bool:
    return any(abs(e.center[0] - m.x) < 0.02 and abs(e.center[1] - m.y) < 0.02 for m in marks)


def _edges(sheet: Sheet, part: MadePart, piece: Piece, to_page: ToPage) -> None:
    """Heavy lines on the edges that are lined up with the metal, with their names."""
    (x0, x1), (y0, y1) = piece.x, piece.y
    d = datum(part, piece.face)
    tube = part.stock().get("form") != "sheet"
    if x0 == d.x0 or abs(x0 - d.x0) < 0.01:
        a, b = to_page(x0, y0), to_page(x0, y1)
        sheet.line([(a[0] - 0.4, a[1]), (b[0] - 0.4, b[1])], width=0.8)
        word = d.end.upper()
        sheet.text(a[0] - 3, (a[1] + b[1]) / 2, word, size=10, bold=True, align="center", turn=90)
    else:
        a, b = to_page(x0, y0), to_page(x0, y1)
        sheet.line([(a[0], a[1] - 3), (b[0], b[1] + 1)], width=0.18, dash=(2, 1))
        words = f"{inches(x0 - d.x0)} in from {d.end.upper()}"
        if text_width(words, 8, bold=True) > y1 - y0 + 8:
            sheet.text(
                a[0] - 7,
                (a[1] + b[1]) / 2,
                f"{inches(x0 - d.x0)} in",
                size=8,
                bold=True,
                align="center",
                turn=90,
            )
            sheet.text(
                a[0] - 3,
                (a[1] + b[1]) / 2,
                f"from {d.end.upper()}",
                size=8,
                bold=True,
                align="center",
                turn=90,
            )
        else:
            sheet.text(a[0] - 3, (a[1] + b[1]) / 2, words, size=8, bold=True, align="center", turn=90)
    low = d.side > 0
    edge = y0 if low else y1
    if abs(edge - d.y0) < 0.01:
        shift = -0.4 if low else 0.4
        a, b = to_page(x0, edge), to_page(x1, edge)
        sheet.line([(a[0], a[1] + shift), (b[0], b[1] + shift)], width=0.8)
        word = f"{d.edge.upper()} SIDE" if tube and d.edge != "centreline" else d.edge.upper()
        y = a[1] - 4.6 if low else a[1] + 1.8
        text = f"{word}: line this edge up"
        if low:
            sheet.text((a[0] + b[0]) / 2, y, text, size=8, bold=True, align="center")
        else:
            sheet.text(b[0], y, text, size=8, bold=True, align="right")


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


__all__ = ["ACCEPT_IN", "Mark", "Piece", "paper_template", "pieces"]
