"""READ-FIRST.pdf: everything there is to make, with a picture of each part, and what the design says.

It is the page that a student opens first. The job card of a part is in the folder with the part's number,
and ``ASSEMBLY.pdf`` shows how the parts go together.
"""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np
from numpy.typing import NDArray

from frccad.checks.context import Context
from frccad.checks.fastening import _study
from frccad.core.assembly import Assembly, Placed
from frccad.core.features import MadePart
from frccad.core.part import Origin, Part
from frccad.export.bom import SET_LIMITS, current_limits, limit_lines
from frccad.export.step import shop_number
from frccad.fab.assembly_sheets import ASSEMBLY, EYES
from frccad.fab.fits import PartUse
from frccad.fab.pictures import NEW, OLD, Item, draw, fit, show
from frccad.fab.sheets import GREY, MARGIN, Sheet, line_step, wrap
from frccad.fab.steps import machines
from frccad.parts.fasteners import HARDWARE

READ_FIRST = "READ-FIRST.pdf"
WHERE = (680, 330)  # pixels of the picture that shows where a part goes
SMALL = (240, 130)  # and of the one in the list
DOT = 26  # pixels: a part that looks smaller than this gets a ring round it
RING = (224, 90, 0)


@dataclass(frozen=True, slots=True)
class Entry:
    """A line of the list of parts."""

    part: Part
    quantity: int
    use: PartUse | None = None
    picture: NDArray[Any] | None = None

    @property
    def number(self) -> str:
        return shop_number(self.part) or self.part.description


class Pictures:
    """Pictures of single parts, and of the whole robot with one part in orange."""

    def __init__(self, ctx: Context) -> None:
        self.study = _study(ctx)
        self.parts = [p for p in self.study.parts if not isinstance(p.part, HARDWARE)]
        items = [Item(self._corners(p), OLD) for p in self.parts]
        self.view = fit([i.corners for i in items], EYES[0], WHERE)
        self.robot = draw(items, self.view)
        self.number = {p.path: i for i, p in enumerate(self.parts)}

    def _corners(self, p: Placed) -> NDArray[Any]:
        mesh = self.study.scene.mesh(p)
        return p.frame.points(mesh.vertices)[mesh.faces]

    def where(self, placed: Sequence[Placed]) -> NDArray[Any]:
        """The robot from the front left, with these parts in orange. One sees them through the others."""
        items = [Item(self._corners(p), NEW) for p in placed]
        pixels = show(self.robot, items, self.view, [self.number[p.path] for p in placed]).pixels
        for item in items:
            seen = self.view.project(item.corners.reshape(-1, 3))[:, :2]
            low, high = seen.min(axis=0), seen.max(axis=0)
            if max(high - low) < DOT:
                _ring(pixels, (low + high) / 2)
        return pixels

    def alone(self, p: Placed) -> NDArray[Any]:
        """A part by itself, lying along the page."""
        mesh = self.study.scene.mesh(p)
        points = np.asarray(mesh.vertices)
        order = np.argsort(points.min(axis=0) - points.max(axis=0), kind="stable")  # the longest way first
        corners = points[:, order][mesh.faces]
        if np.linalg.det(np.eye(3)[order]) < 0:
            corners = corners[:, ::-1]
        view = fit([corners], (-0.45, -1.0, 0.75), SMALL)
        return draw([Item(corners, NEW)], view).pixels


def _ring(pixels: NDArray[Any], middle: NDArray[Any]) -> None:
    y, x = np.ogrid[: pixels.shape[0], : pixels.shape[1]]
    far = np.hypot(x - middle[0], y - middle[1])
    pixels[(far > DOT - 2) & (far < DOT + 2)] = RING


def read_first(
    assembly: Assembly, folder: Path, entries: Sequence[Entry] = (), *,
    settings: str = "", without: Mapping[str, str] | None = None, sheets: bool = False,
) -> Path | None:  # fmt: skip
    """The list of parts, and the notes of the design with a box to tick for each.

    ``without`` are the parts that have no job card, each with the reason. None when there is nothing to say.
    """
    path, notes = folder / READ_FIRST, assembly.all_notes()
    if not (notes or entries or without or any(current_limits(assembly))):
        path.unlink(missing_ok=True)
        return None
    s = Sheet(path, f"{assembly.name}: read this first", foot=f"Built with {settings}" if settings else "")
    wide = s.right - MARGIN
    s.text(MARGIN, s.top - 10, "Read this first", size=22, bold=True)
    y = s.top - 19
    if entries:
        words = "Each part has a folder with its number. Start with the PDF in it that has the same name."
        if sheets:
            words += f" {ASSEMBLY} shows how the parts go together."
        if settings:
            words += f" This {assembly.name} was made with: {settings}."
        y = s.paragraph(MARGIN, y, words, wide, size=10) - 1
        y = _drill_once(s, y, entries)
        y = _parts(s, y, entries)
    if without:
        y = _without(s, y, without)
    y = _limits(s, y, assembly)
    if notes:
        y = _heading(s, y - 4, f"What the design of {assembly.name} says")
        y = s.paragraph(MARGIN, y, "Tick what is done or clear.", wide, size=10) - 2
    for note in map(str, notes):
        if y - line_step(10) * len(wrap(note, wide - 7, 10)) < MARGIN + 3:
            s.next_page()
            y = s.top - 14
        s.box(MARGIN, y - 0.5, 3, 3)
        y = s.paragraph(MARGIN + 7, y, note, wide - 7, size=10) - 2
    s.save()
    return path


def _limits(s: Sheet, y: float, assembly: Assembly) -> float:
    """The current limit of every motor, for whoever writes the robot code."""
    given, none = current_limits(assembly)
    if not (given or none):
        return y
    lines = limit_lines(given, none)
    y = _heading(s, y - 4, SET_LIMITS)
    words = "The design counts on these. Set them in each motor controller before the first run."
    y = s.paragraph(MARGIN, y, words, s.right - MARGIN, size=10) - 2
    for line in lines:
        if y - line_step(10) * len(wrap(line, s.right - MARGIN - 7, 10)) < MARGIN + 3:
            s.next_page()
            y = s.top - 14
        s.box(MARGIN, y - 0.5, 3, 3)
        y = s.paragraph(MARGIN + 7, y, line, s.right - MARGIN - 7, size=10) - 2
    return y


def _heading(s: Sheet, y: float, words: str) -> float:
    if y - 24 < MARGIN:
        s.next_page()
        y = s.top - 14
    s.text(MARGIN, y - 3, words, size=13, bold=True)
    return y - 10


def _drill_once(s: Sheet, y: float, entries: Sequence[Entry]) -> float:
    """Which part is drilled first, said once for the whole robot."""
    if not any(_first(e) for e in entries):
        return y
    words = (
        "A printed guide is not good enough for two screws that must also meet the holes of another part. So "
        "of two parts that are bolted together, one is drilled first, and the other is drilled through it. "
        "The column \u201cNeeds first\u201d says which parts must lie finished beside you before you start. "
        "The job card says which holes."
    )
    return s.paragraph(MARGIN, y, words, s.right - MARGIN, size=10) - 1


def _first(e: Entry) -> list[str]:
    return list(dict.fromkeys(t.other for t in (e.use.plan if e.use else ()) if t.how == "through"))


def _parts(s: Sheet, y: float, entries: Sequence[Entry]) -> float:
    wide, high = 30.0, 16.25
    widths = [wide + 2, 62.0, 12.0, 32.0, 55.9]
    heads = ["", "Part", "Make", "Machines", "Needs first"]
    y = s.table(MARGIN, y, heads, [], widths, size=9)
    for e in entries:
        part = e.part
        printed = part.origin is Origin.PRINTED
        assert isinstance(part, MadePart)
        does = ["3D printer"] if printed else machines(part, e.use)
        name = part.name or part.description
        cells = [
            name if name == e.number else f"{e.number}\n{name}", str(e.quantity), ", ".join(does),
            "; ".join(_first(e)) or "nothing",
        ]  # fmt: skip
        texts = [wrap(t, w - 3, 9) for t, w in zip(cells, widths[1:], strict=True)]
        tall = max(high + 2, max(map(len, texts)) * line_step(9) + 3)
        if y - tall < MARGIN + 3:
            s.next_page()
            y = s.table(MARGIN, s.top - 12, heads, [], widths, size=9)
        x = MARGIN
        for w, lines in zip(widths, [[], *texts], strict=True):
            s.box(x, y - tall, w, tall, width=0.15)
            for i, line in enumerate(lines):
                bold = i == 0 and w == widths[1] and line == e.number
                s.text(x + 1.5, y - 4.5 - i * line_step(9), line, size=9, bold=bold)
            x += w
        if e.picture is not None:
            s.pixels(e.picture, MARGIN + 1, y - tall / 2 - high / 2, wide, high)
        y -= tall
    if any(e.part.origin is Origin.PRINTED for e in entries):
        words = "Printed parts have no folder. Their files come from: frc-cad export <design> --to stl"
        y -= 5
        s.text(MARGIN, y, words, size=8.5, color=GREY)
    return y - 3


def _without(s: Sheet, y: float, without: Mapping[str, str]) -> float:
    y = _heading(s, y - 4, "Do not make these yet")
    for name, why in without.items():
        lines = wrap(f"{name}: {why}", s.right - MARGIN - 4, 10)
        if y - line_step(10) * len(lines) < MARGIN + 3:
            s.next_page()
            y = s.top - 14
        s.text(MARGIN, y, "-", size=10)
        y = s.paragraph(MARGIN + 4, y, f"{name}: {why}", s.right - MARGIN - 4, size=10) - 1.5
    return y


__all__ = ["READ_FIRST", "Entry", "Pictures", "read_first"]
