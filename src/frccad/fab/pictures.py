"""Pictures of parts for paper: flat colours and black edges, drawn here, so no browser is needed.

::

    picture = draw([Item(mesh, frame, NEW)], eye=(-1, -1, 0.7), size=(900, 600))
    picture.spot(0)      # a pixel in the middle of what one sees of the first item, for a label

There is no perspective. Equal parts look equally long wherever they are, and lines that are parallel on the
robot are parallel on paper. The same input always gives the same pixels.
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass
from typing import Any

import numpy as np
from numpy.typing import NDArray

from frccad.core.frames import Vec3

Color = tuple[float, float, float]
NEW: Color = (0.98, 0.72, 0.30)  # what this step is about
SCREW: Color = (0.35, 0.62, 0.90)
OLD: Color = (0.93, 0.94, 0.95)
LINE, FAINT = (0.05, 0.05, 0.05), (0.62, 0.64, 0.66)
FINE = 2  # pixels drawn for each pixel of the picture, in both directions
SHARP = 0.86  # cosine of the angle from which two faces have a line between them


@dataclass(frozen=True, slots=True)
class Item:
    """One thing to draw: triangles in world coordinates, mm."""

    corners: NDArray[Any]  # (n, 3, 3)
    color: Color = OLD


@dataclass(frozen=True, slots=True)
class View:
    """A direction to look from, and the part of the world that the picture shows."""

    eye: Vec3
    center: Vec3
    scale: float  # pixels per mm
    size: tuple[int, int]

    def axes(self) -> NDArray[Any]:
        """Right, up and towards the viewer, as rows. Z is up, unless one looks straight along it."""
        toward = np.asarray(self.eye, dtype=float) / np.linalg.norm(self.eye)
        up = np.array((0.0, 0.0, 1.0)) if abs(toward[2]) < 0.99 else np.array((1.0, 0.0, 0.0))
        right = np.cross(up, toward)
        right /= np.linalg.norm(right)
        return np.array([right, np.cross(toward, right), toward])

    def project(self, points: NDArray[Any]) -> NDArray[Any]:
        """Pixels from the top left corner, and the distance towards the viewer in mm."""
        seen = (points - np.asarray(self.center)) @ self.axes().T
        seen[..., 0] = self.size[0] / 2 + seen[..., 0] * self.scale
        seen[..., 1] = self.size[1] / 2 - seen[..., 1] * self.scale
        return seen


@dataclass(frozen=True, slots=True)
class Picture:
    pixels: NDArray[np.uint8]  # (height, width, 3)
    shown: NDArray[np.int32]  # which item one sees at each pixel, or -1

    def spot(self, item: int) -> tuple[int, int] | None:
        """A pixel well inside what one sees of an item, or None when it is hidden."""
        from scipy.ndimage import distance_transform_edt

        mask = self.shown == item
        rows, columns = np.flatnonzero(mask.any(axis=1)), np.flatnonzero(mask.any(axis=0))
        if not len(rows):
            return None
        top, left = rows[0], columns[0]
        inside = np.pad(mask[top : rows[-1] + 1, left : columns[-1] + 1], 1)
        deep: Any = distance_transform_edt(inside)
        middle = np.array(inside.shape) / 2
        y, x = np.nonzero(deep >= 0.8 * deep.max())
        best = int(np.argmin((y - middle[0]) ** 2 + (x - middle[1]) ** 2))
        return int(left + x[best] - 1), int(top + y[best] - 1)


def fit(corners: Sequence[NDArray[Any]], eye: Vec3, size: tuple[int, int], sides: float = 0.04) -> View:
    """The view that shows all of these triangles. ``sides`` is the share left free at the left and right."""
    trial = View(eye, (0.0, 0.0, 0.0), 1.0, (0, 0))
    seen = np.concatenate([c.reshape(-1, 3) for c in corners]) @ trial.axes().T
    low, high = seen.min(axis=0), seen.max(axis=0)
    room = np.maximum(high - low, 1.0)[:2]
    scale = min((1 - 2 * sides) * size[0] / room[0], 0.92 * size[1] / room[1])
    x, y, z = (low + high) / 2 @ trial.axes()
    return View(eye, (float(x), float(y), float(z)), float(scale), size)


def look_at(items: Sequence[Item], view: View) -> NDArray[np.int32]:
    """Which item one sees at each pixel, or -1."""
    face, owner, _ = _rasterize(items, view)
    return np.where(face >= 0, owner[face], -1).astype(np.int32)


def draw(items: Sequence[Item], view: View, *, through: Sequence[int] = ()) -> Picture:
    """A picture of the items as they stand. One sees those in ``through`` also where others hide them."""
    picture = _draw(items, view)
    return show(picture, [items[i] for i in through], view, through) if through else picture


def show(picture: Picture, items: Sequence[Item], view: View, which: Sequence[int]) -> Picture:
    """The same picture with these items on top, paler where something hides them.

    ``which`` are the numbers that the items have in the picture.
    """
    alone = _draw(items, view)
    there = alone.shown >= 0
    behind = there & ~np.isin(picture.shown, which)
    pixels, shown = picture.pixels.copy(), picture.shown.copy()
    pixels[there] = alone.pixels[there]
    pixels[behind] = (0.4 * picture.pixels[behind] + 0.6 * alone.pixels[behind]).astype(np.uint8)
    shown[there] = np.asarray(which)[alone.shown[there]]
    return Picture(pixels, shown)


def _draw(items: Sequence[Item], view: View) -> Picture:
    fine = View(view.eye, view.center, view.scale * FINE, (view.size[0] * FINE, view.size[1] * FINE))
    face, owner, (depth, slope, normals) = _rasterize(items, fine)
    light = np.array((-0.35, 0.55, 0.76))
    shade = np.clip(0.8 + 0.24 * (normals @ light), 0.74, 1.0)
    colors = np.array([i.color for i in items] or [OLD])
    seen = face >= 0
    depth[~seen] = 0.0
    who = np.where(seen, owner[face], -1)
    out = np.ones((*face.shape, 3))
    out[seen] = colors[who[seen]] * shade[face[seen]][:, None]
    strong = np.zeros(face.shape, dtype=bool)
    edge = np.zeros(face.shape, dtype=bool)
    bright = np.array([i.color != OLD for i in items] or [False])
    is_new = np.where(seen, bright[who], False)
    for axis in (0, 1):
        a = tuple(slice(None, -1) if k == axis else slice(None) for k in range(2))
        b = tuple(slice(1, None) if k == axis else slice(None) for k in range(2))
        both = seen[a] & seen[b]
        fa, fb = face[a], face[b]
        turn = both & (np.einsum("...i,...i", normals[fa], normals[fb]) < SHARP)
        gap = depth[b] - depth[a] - slope[fa][..., 1 - axis]  # how far the next pixel is off this one's plane
        jump = both & (np.abs(gap) > 1.0) & (np.abs(depth[a] - depth[b] + slope[fb][..., 1 - axis]) > 1.0)
        line = (who[a] != who[b]) | turn | jump
        edge[a] |= line
        strong[a] |= line & (is_new[a] | is_new[b])
    out[edge] = FAINT
    out[strong] = LINE
    wide = np.zeros_like(strong)  # a line of what is new is two pixels wide
    wide[:, 1:] |= strong[:, :-1]
    wide[1:, :] |= strong[:-1, :]
    out[wide] = LINE
    h, w = view.size[1], view.size[0]
    small = out.reshape(h, FINE, w, FINE, 3).mean(axis=(1, 3))
    return Picture((small * 255 + 0.5).astype(np.uint8), who[::FINE, ::FINE].astype(np.int32))


def _rasterize(items: Sequence[Item], view: View) -> tuple[NDArray[Any], NDArray[Any], Any]:
    """The nearest triangle at each pixel, whose item each triangle is, and (depth, slopes, normals)."""
    w, h = view.size
    depth = np.full(h * w, -np.inf)
    nearest = np.full(h * w, -1, dtype=np.int64)
    counts = [len(i.corners) for i in items]
    owner = np.repeat(np.arange(len(items)), counts)
    if not sum(counts):
        nothing = depth.reshape(h, w), np.zeros((1, 2)), np.zeros((1, 3))
        return nearest.reshape(h, w), np.zeros(1, dtype=np.int64), nothing
    corners = view.project(np.concatenate([i.corners for i in items]))
    a, b, c = corners[:, 0], corners[:, 1], corners[:, 2]
    cross = np.cross(b - a, c - a)  # in pixels, with y down, so a face towards us has a negative z
    flat = cross / np.array((view.scale, view.scale, 1.0))
    long = np.maximum(np.linalg.norm(flat * (1, 1, 1 / view.scale**2), axis=1), 1e-12)
    normals = -(flat * (1, 1, 1 / view.scale**2)) / long[:, None]
    normals[:, 1] *= -1  # y up again
    with np.errstate(divide="ignore", invalid="ignore"):
        slope = np.nan_to_num(-cross[:, :2] / cross[:, 2:3], posinf=0.0, neginf=0.0)  # mm for each pixel
    front = np.flatnonzero((cross[:, 2] < -1e-9) & _on_page(corners, w, h))
    for part in np.array_split(front, max(1, len(front) // 200_000 + 1)):
        tri, pixel, z = _fill(corners[part], slope[part], w, h)
        np.maximum.at(depth, pixel, z)
        won = depth[pixel] == z
        nearest[pixel[won]] = part[tri[won]]
    return nearest.reshape(h, w), owner, (depth.reshape(h, w), slope, normals)


def _on_page(corners: NDArray[Any], w: int, h: int) -> NDArray[Any]:
    low, high = corners.min(axis=1), corners.max(axis=1)
    return (high[:, 0] >= 0) & (low[:, 0] < w) & (high[:, 1] >= 0) & (low[:, 1] < h)


def _fill(corners: NDArray[Any], slope: NDArray[Any], w: int, h: int) -> tuple[Any, Any, Any]:
    """Every pixel of every triangle, row by row: (triangle, pixel, depth)."""
    order = np.argsort(corners[:, :, 1], axis=1, kind="stable")
    p = np.take_along_axis(corners, order[:, :, None], axis=1)
    top, middle, low = p[:, 0], p[:, 1], p[:, 2]
    first = np.clip(np.ceil(top[:, 1] - 0.5), 0, h).astype(np.int64)
    last = np.clip(np.ceil(low[:, 1] - 0.5), 0, h).astype(np.int64)
    tri, row = _runs(first, last)
    y = row + 0.5
    t, m, b = top[tri], middle[tri], low[tri]
    with np.errstate(divide="ignore", invalid="ignore"):
        long_side = t[:, 0] + (b[:, 0] - t[:, 0]) * (y - t[:, 1]) / (b[:, 1] - t[:, 1])
        upper = t[:, 0] + (m[:, 0] - t[:, 0]) * (y - t[:, 1]) / (m[:, 1] - t[:, 1])
        under = m[:, 0] + (b[:, 0] - m[:, 0]) * (y - m[:, 1]) / (b[:, 1] - m[:, 1])
    short_side = np.nan_to_num(np.where(y < m[:, 1], upper, under), nan=0.0)
    long_side = np.nan_to_num(long_side, nan=0.0)
    start = np.clip(np.ceil(np.minimum(long_side, short_side) - 0.5), 0, w).astype(np.int64)
    stop = np.clip(np.ceil(np.maximum(long_side, short_side) - 0.5), 0, w).astype(np.int64)
    run, column = _runs(start, stop)
    tri, row = tri[run], row[run]
    at = corners[tri, 0]
    z = at[:, 2] + slope[tri, 0] * (column + 0.5 - at[:, 0]) + slope[tri, 1] * (row + 0.5 - at[:, 1])
    return tri, row * w + column, z


def _runs(start: NDArray[Any], stop: NDArray[Any]) -> tuple[Any, Any]:
    """Every whole number from each start up to its stop, and which pair it is from."""
    count = np.maximum(stop - start, 0)
    which = np.repeat(np.arange(len(count)), count)
    before = np.concatenate([[0], np.cumsum(count)[:-1]]) if len(count) else count
    return which, start[which] + np.arange(len(which)) - before[which]


__all__ = ["NEW", "OLD", "SCREW", "Item", "Picture", "View", "draw", "fit", "look_at", "show"]
