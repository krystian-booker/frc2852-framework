"""Letter-size PDF pages for the shop, drawn in millimetres, black on white so any printer will do.

::

    sheet = Sheet(Path("out/INT-003.pdf"), "INT-003 drawing", landscape=True)
    sheet.text(20, 180, "TOP", size=12, bold=True)
    sheet.draw(outline(tube, "top"), at=(20, 120), scale=0.5)
    sheet.save()

The origin is the lower left corner of the page. The same input always gives the same file.
"""

from __future__ import annotations

from collections.abc import Callable, Iterable, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Literal

from frccad.core.frames import Vec3
from frccad.core.part import Part
from frccad.units import to_inch

MM = 72 / 25.4  # PDF points per millimetre
LETTER = (215.9, 279.4)
MARGIN = 11.0  # mm; most printers cannot print the outer 6 mm
Align = Literal["left", "center", "right"]
Point = tuple[float, float]
Path2 = tuple[Point, ...]
INK, GREY, PALE = (0, 0, 0), (0.45, 0.45, 0.45), (0.9, 0.9, 0.9)


@dataclass(frozen=True, slots=True)
class Drawing2:
    """Lines of a view, in mm of the real part, with the view's origin at (0, 0)."""

    visible: tuple[Path2, ...]
    hidden: tuple[Path2, ...] = ()

    def limits(self) -> tuple[float, float, float, float]:
        """(left, bottom, right, top)."""
        points = [p for line in self.visible for p in line]
        xs, ys = [p[0] for p in points], [p[1] for p in points]
        return min(xs), min(ys), max(xs), max(ys)


def look(part: Part, eye: Vec3, up: Vec3, at: Vec3 = (0.0, 0.0, 0.0)) -> Drawing2:
    """The part's edges seen from the direction ``eye``, with hidden edges apart. ``at`` becomes (0, 0)."""
    point = tuple(a + 2000 * e for a, e in zip(at, eye, strict=True))
    visible, hidden = part.shape().drawing_view(point, up, at)
    return Drawing2(tuple(_flat(e) for e in visible), tuple(_flat(e) for e in hidden))


def _flat(edge: Any) -> Path2:
    from build123d import GeomType

    steps = 1 if edge.geom_type == GeomType.LINE else 32
    points = [edge.position_at(i / steps) for i in range(steps + 1)]
    return tuple((round(p.X, 4), round(p.Y, 4)) for p in points)


class Sheet:
    """A PDF being written. Every page gets the same heading and a page number."""

    def __init__(
        self, path: Path, title: str, *, landscape: bool = False, foot: str = "", mark: str = ""
    ) -> None:
        """``mark`` is written into the file where :func:`has_mark` finds it."""
        from reportlab.pdfgen.canvas import Canvas

        self.width, self.height = (LETTER[1], LETTER[0]) if landscape else LETTER
        path.parent.mkdir(parents=True, exist_ok=True)
        self.path, self.title, self.foot, self.page = path, title, foot, 1
        size = (self.width * MM, self.height * MM)
        self.pdf: Any = Canvas(str(path), pagesize=size, invariant=1, pageCompression=1)
        self.pdf.setTitle(title)
        self.pdf.setAuthor("frccad")
        self.pdf.setSubject(mark)
        # Ask the print dialog not to shrink the page. Not every program obeys, so templates measure it.
        self.pdf.setViewerPreference("PrintScaling", "None")

    @property
    def right(self) -> float:
        return self.width - MARGIN

    @property
    def top(self) -> float:
        return self.height - MARGIN

    # Drawing ------------------------------------------------------------------------------------------

    def text(
        self, x: float, y: float, words: str, *, size: float = 9, bold: bool = False, align: Align = "left",
        turn: float = 0, color: tuple[float, float, float] = INK, halo: bool = False,
    ) -> float:  # fmt: skip
        """Write one line. Returns its width in mm. ``halo`` clears the lines behind it."""
        c, font = self.pdf, "Helvetica-Bold" if bold else "Helvetica"
        long = text_width(words, size, bold=bold)
        c.saveState()
        c.translate(x * MM, y * MM)
        c.rotate(turn)
        left = {"left": 0.0, "center": -long / 2, "right": -long}[align]
        if halo:
            c.setFillColorRGB(1, 1, 1)
            tall = size / MM
            c.rect((left - 0.4) * MM, -0.28 * tall * MM, (long + 0.8) * MM, 1.1 * tall * MM, stroke=0, fill=1)
        c.setFillColorRGB(*color)
        c.setFont(font, size)
        c.drawString(left * MM, 0, words)
        c.restoreState()
        return long

    def paragraph(
        self, x: float, y: float, words: str, width: float, *, size: float = 9, bold: bool = False
    ) -> float:
        """Write wrapped text from its first baseline down. Returns the y below it."""
        step = line_step(size)
        for line in wrap(words, width, size, bold=bold):
            self.text(x, y, line, size=size, bold=bold)
            y -= step
        return y

    def line(
        self, points: Iterable[Point], *, width: float = 0.2, dash: tuple[float, ...] = (),
        closed: bool = False,
        color: tuple[float, float, float] = INK, fill: tuple[float, float, float] | None = None,
    ) -> None:  # fmt: skip
        c, points = self.pdf, list(points)
        c.saveState()
        c.setLineWidth(width * MM)
        c.setLineJoin(1)
        c.setStrokeColorRGB(*color)
        c.setDash([d * MM for d in dash] if dash else [])
        path = c.beginPath()
        path.moveTo(points[0][0] * MM, points[0][1] * MM)
        for x, y in points[1:]:
            path.lineTo(x * MM, y * MM)
        if closed:
            path.close()
        if fill:
            c.setFillColorRGB(*fill)
        c.drawPath(path, stroke=1, fill=1 if fill else 0)
        c.restoreState()

    def box(self, x: float, y: float, w: float, h: float, **style: Any) -> None:
        self.line([(x, y), (x + w, y), (x + w, y + h), (x, y + h)], closed=True, **style)

    def circle(self, x: float, y: float, r: float, *, width: float = 0.2, fill: bool = False) -> None:
        self.pdf.saveState()
        self.pdf.setLineWidth(width * MM)
        self.pdf.circle(x * MM, y * MM, r * MM, stroke=1, fill=int(fill))
        self.pdf.restoreState()

    def arrow(self, a: Point, b: Point, *, width: float = 0.35, head: float = 2.4) -> None:
        """A line from ``a`` to ``b`` with a filled head at ``b``."""
        dx, dy = b[0] - a[0], b[1] - a[1]
        long = (dx * dx + dy * dy) ** 0.5 or 1.0
        ux, uy = dx / long, dy / long
        back = (b[0] - head * ux, b[1] - head * uy)
        self.line([a, back], width=width)
        side = 0.32 * head
        self.line(
            [b, (back[0] - side * uy, back[1] + side * ux), (back[0] + side * uy, back[1] - side * ux)],
            closed=True, width=0.05, fill=INK,
        )  # fmt: skip

    def draw(
        self, view: Drawing2, at: Point, scale: float, *, hidden: bool = True, width: float = 0.35
    ) -> Callable[[float, float], Point]:
        """Draw a view with its origin at ``at``. Returns the function from view to page coordinates."""

        def to_page(x: float, y: float) -> Point:
            return at[0] + scale * x, at[1] + scale * y

        for line in view.hidden if hidden else ():
            self.line([to_page(*p) for p in line], width=0.13, dash=(1.2, 0.8), color=GREY)
        for line in view.visible:
            self.line([to_page(*p) for p in line], width=width)
        return to_page

    def image(self, path: Path, x: float, y: float, w: float, h: float) -> None:
        """Fit a picture into a box, centred, without stretching it."""
        from PIL import Image
        from reportlab.lib.utils import ImageReader

        with Image.open(path) as picture:  # given a path, the library would write its name into the file
            found = ImageReader(picture.convert("RGB"))
        self.pdf.drawImage(
            found, x * MM, y * MM, w * MM, h * MM, preserveAspectRatio=True, anchor="c", mask=None
        )

    def pixels(self, pixels: Any, x: float, y: float, w: float, h: float) -> None:
        """A picture as rows of (red, green, blue) bytes, stretched to a box of the same shape."""
        from PIL import Image
        from reportlab.lib.utils import ImageReader

        self.pdf.drawImage(ImageReader(Image.fromarray(pixels)), x * MM, y * MM, w * MM, h * MM)

    def qr(self, data: str, x: float, y: float, size: float) -> None:
        """A QR code with its lower left corner at (x, y), including the quiet border it needs."""
        import segno

        rows = [list(r) for r in segno.make(data, error="m", micro=False).matrix]
        cell = size / (len(rows) + 8)
        self.pdf.saveState()
        for i, row in enumerate(rows):
            start = None
            for j, dark in enumerate([*row, 0]):
                if dark and start is None:
                    start = j
                elif not dark and start is not None:
                    left, low = x + (4 + start) * cell, y + size - (5 + i) * cell
                    # A hair of overlap keeps white lines from showing between the rows.
                    self.pdf.rect(
                        left * MM, low * MM, (j - start) * cell * MM, 1.02 * cell * MM, stroke=0, fill=1
                    )
                    start = None
        self.pdf.restoreState()

    def table(
        self, x: float, y: float, heads: Sequence[str], rows: Sequence[Sequence[str]],
        widths: Sequence[float], *, size: float = 8.5, floor: float | None = None, pad: float = 1.1,
    ) -> float:  # fmt: skip
        """A ruled table from its top edge down. Long cells wrap, and long tables go on to new pages.

        Returns the y under the table, which may be on a later page than the start.
        """
        floor = MARGIN + 8 if floor is None else floor
        step = line_step(size)

        def height(cells: Sequence[Sequence[str]]) -> float:
            return max(len(c) for c in cells) * step + 2 * pad

        def row(y: float, cells: Sequence[Sequence[str]], *, bold: bool) -> float:
            h, left = height(cells), x
            if bold:
                self.box(x, y - h, sum(widths), h, width=0.2, fill=PALE)
            for cell, w in zip(cells, widths, strict=True):
                self.box(left, y - h, w, h, width=0.15)
                for i, words in enumerate(cell):
                    self.text(left + pad + 0.3, y - pad - 0.76 * step - i * step, words, size=size, bold=bold)
                left += w
            return y - h

        def cells(items: Sequence[str], *, bold: bool) -> list[list[str]]:
            return [wrap(t, w - 2 * pad - 0.6, size, bold=bold) for t, w in zip(items, widths, strict=True)]

        head = cells(heads, bold=True)
        if rows and y - height(head) - height(cells(rows[0], bold=False)) < floor:
            self.next_page()  # no heads alone at the foot of a page
            y = self.top - 12
        y = row(y, head, bold=True)
        for items in rows:
            body = cells(items, bold=False)
            if y - height(body) < floor:
                self.text(x, y - 4, "This list goes on on the next page.", size=7.5, color=GREY)
                self.next_page()
                y = row(self.top - 12, head, bold=True)
            y = row(y, body, bold=False)
        return y

    # Pages --------------------------------------------------------------------------------------------

    def next_page(self, heading: str | None = None) -> None:
        """Go on, on a new page. An empty heading leaves the top of it free."""
        self._foot()
        self.pdf.showPage()
        self.page += 1
        words = f"{self.title}, continued" if heading is None else heading
        self.text(MARGIN, self.top - 4, words, size=11, bold=True)

    def save(self) -> Path:
        self._foot()
        self.pdf.save()
        return self.path

    def _foot(self) -> None:
        self.text(MARGIN, MARGIN - 4, self.foot, size=7, color=GREY)
        self.text(
            self.right, MARGIN - 4, f"{self.title}, page {self.page}", size=7, align="right", color=GREY
        )


def has_mark(path: Path, mark: str) -> bool:
    """Whether a file is there that was written with this mark."""
    return path.exists() and mark.encode() in path.read_bytes()


def text_width(words: str, size: float, *, bold: bool = False) -> float:
    from reportlab.pdfbase.pdfmetrics import stringWidth

    return stringWidth(words, "Helvetica-Bold" if bold else "Helvetica", size) / MM


def line_step(size: float) -> float:
    return 1.22 * size / MM


def wrap(words: str, width: float, size: float, *, bold: bool = False) -> list[str]:
    """Split text into lines no wider than ``width`` mm. A single long word is broken."""
    out: list[str] = []
    for part in words.split("\n"):
        line = ""
        for whole in part.split(" "):
            word = whole
            while text_width(word, size, bold=bold) > width and len(word) > 1:
                n = len(word) - 1
                while n > 1 and text_width(word[:n], size, bold=bold) > width:
                    n -= 1
                if line:
                    out.append(line)
                    line = ""
                out.append(word[:n])
                word = word[n:]
            trial = f"{line} {word}" if line else word
            if line and text_width(trial, size, bold=bold) > width:
                out.append(line)
                line = word
            else:
                line = trial
        out.append(line)
    return out


def inches(length: float) -> str:
    """``1.000``: three decimals, because that is what a digital caliper shows."""
    text = f"{to_inch(length):.3f}"
    return "0.000" if text == "-0.000" else text


def both(length: float) -> str:
    """``0.250 in (6.35 mm)``."""
    return f"{inches(length)} in ({round(length, 2) + 0.0:.2f} mm)"


def spread(wanted: Sequence[float], gap: float, low: float, high: float) -> list[float]:
    """Positions close to the wanted ones, at least ``gap`` apart, for labels beside a view."""
    order = sorted(range(len(wanted)), key=lambda i: wanted[i])
    place = [wanted[i] for i in order]
    for _ in range(200):
        moved = False
        for k in range(len(place) - 1):
            short = gap - (place[k + 1] - place[k])
            if short > 1e-6:
                place[k] -= short / 2
                place[k + 1] += short / 2
                moved = True
        place = [min(max(p, low + k * gap), high - (len(place) - 1 - k) * gap) for k, p in enumerate(place)]
        if not moved:
            break
    out = [0.0] * len(wanted)
    for k, i in enumerate(order):
        out[i] = place[k]
    return out


__all__ = [
    "LETTER", "MARGIN", "Drawing2", "Sheet", "both", "has_mark", "inches", "look", "spread", "text_width",
    "wrap",
]  # fmt: skip
