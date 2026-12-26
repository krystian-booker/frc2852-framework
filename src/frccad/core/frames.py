"""Rigid placement in space, without loading the CAD kernel.

A :class:`Frame` is a position and an orientation. Every named interface on a part is a frame, and an
assembly is a tree of frames, so placing, checking and moving thousands of parts is plain matrix maths.

Two conventions hold everywhere:

* The robot frame has **+X forward, +Y left, +Z up**, with the origin on the floor under the centre of
  the frame. This matches WPILib.
* An interface's **+Z points out of the part**, away from its material. Mating two interfaces turns
  their Z axes to face each other.
"""

from __future__ import annotations

import math
from collections.abc import Iterable, Sequence
from dataclasses import dataclass
from typing import TYPE_CHECKING

import numpy as np
from numpy.typing import NDArray

if TYPE_CHECKING:
    from build123d import Location

Vec3 = tuple[float, float, float]
_EPS = 1e-9

AXES: dict[str, Vec3] = {
    "+X": (1, 0, 0), "-X": (-1, 0, 0),
    "+Y": (0, 1, 0), "-Y": (0, -1, 0),
    "+Z": (0, 0, 1), "-Z": (0, 0, -1),
}  # fmt: skip


def _unit(vector: Sequence[float] | NDArray[np.float64]) -> NDArray[np.float64]:
    array = np.asarray(vector, dtype=float)
    length = float(np.linalg.norm(array))
    if length < _EPS:
        raise ValueError("a direction cannot be a zero vector")
    return array / length


@dataclass(frozen=True, eq=False)
class Frame:
    """An immutable rigid transform. ``a @ b`` applies ``b`` inside ``a``."""

    matrix: NDArray[np.float64]

    @classmethod
    def identity(cls) -> Frame:
        return _IDENTITY

    @classmethod
    def at(cls, x: float = 0, y: float = 0, z: float = 0) -> Frame:
        m = np.eye(4)
        m[:3, 3] = (x, y, z)
        return cls(m)

    @classmethod
    def looking(
        cls, origin: Sequence[float], z: Sequence[float] | str, x: Sequence[float] | str | None = None
    ) -> Frame:
        """A frame at ``origin`` whose Z axis points along ``z``.

        ``x`` sets the roll and is squared up against ``z``. Leave it out to get a repeatable default:
        world X, or world Y when Z already lies along X.
        """
        z_axis = _unit(AXES[z] if isinstance(z, str) else z)
        if x is None:
            x_hint = np.array((1.0, 0, 0)) if abs(z_axis[0]) < 0.9 else np.array((0, 1.0, 0))
        else:
            x_hint = _unit(AXES[x] if isinstance(x, str) else x)
        x_axis = x_hint - z_axis * float(x_hint @ z_axis)
        if float(np.linalg.norm(x_axis)) < 1e-6:
            raise ValueError("x and z cannot be parallel")
        x_axis = _unit(x_axis)
        (a, b, c), (d, e, f) = z_axis.tolist(), x_axis.tolist()
        y_axis = b * f - c * e, c * d - a * f, a * e - b * d  # np.cross, which is slow for one pair
        m = np.eye(4)
        m[:3, 0], m[:3, 1], m[:3, 2], m[:3, 3] = x_axis, y_axis, z_axis, origin
        return cls(m)

    @classmethod
    def rotation(cls, axis: str | Sequence[float], degrees: float) -> Frame:
        """A rotation about an axis through the origin, by the right-hand rule."""
        u = _unit(AXES[axis] if isinstance(axis, str) else axis)
        c, s = math.cos(math.radians(degrees)), math.sin(math.radians(degrees))
        k = np.array([[0, -u[2], u[1]], [u[2], 0, -u[0]], [-u[1], u[0], 0]])
        m = np.eye(4)
        m[:3, :3] = np.eye(3) * c + s * k + (1 - c) * np.outer(u, u)
        return cls(m)

    def __matmul__(self, other: Frame) -> Frame:
        return Frame(self.matrix @ other.matrix)

    def inverse(self) -> Frame:
        r = self.matrix[:3, :3].T
        m = np.eye(4)
        m[:3, :3] = r
        m[:3, 3] = -r @ self.matrix[:3, 3]
        return Frame(m)

    def shifted(self, x: float = 0, y: float = 0, z: float = 0) -> Frame:
        """Moved along this frame's own axes."""
        return self @ Frame.at(x, y, z)

    def turned(self, degrees: float, axis: str | Sequence[float] = "+Z") -> Frame:
        """Rotated about one of this frame's own axes."""
        return self @ Frame.rotation(axis, degrees)

    def flipped(self) -> Frame:
        """Turned over about its own X axis, so Z points the other way."""
        return self.turned(180, "+X")

    def mirrored(self, plane: str = "XZ") -> Frame:
        """The position reflected in a world plane, kept right-handed so it is still a real placement.

        Use this for where a part goes on the other side of the robot. It does not make a mirror-image
        *part*: a part with handedness needs its own mirrored version.
        """
        normal = {"XZ": 1, "YZ": 0, "XY": 2}[plane]
        s = np.eye(4)
        s[normal, normal] = -1
        m = s @ self.matrix
        m[:3, 1] = np.cross(m[:3, 2], m[:3, 0])
        return Frame(m)

    @property
    def origin(self) -> Vec3:
        x, y, z = self.matrix[:3, 3]
        return float(x), float(y), float(z)

    @property
    def x_axis(self) -> Vec3:
        return _vec(self.matrix[:3, 0])

    @property
    def y_axis(self) -> Vec3:
        return _vec(self.matrix[:3, 1])

    @property
    def z_axis(self) -> Vec3:
        return _vec(self.matrix[:3, 2])

    def point(self, p: Sequence[float]) -> Vec3:
        return _vec(self.matrix[:3, :3] @ np.asarray(p, dtype=float) + self.matrix[:3, 3])

    def points(self, p: NDArray[np.float64]) -> NDArray[np.float64]:
        return p @ self.matrix[:3, :3].T + self.matrix[:3, 3]

    def direction(self, v: Sequence[float]) -> Vec3:
        return _vec(self.matrix[:3, :3] @ np.asarray(v, dtype=float))

    def is_close(self, other: Frame, tol_mm: float = 1e-6, tol_deg: float = 1e-4) -> bool:
        return self.distance_to(other) <= tol_mm and self.angle_to(other) <= tol_deg

    def distance_to(self, other: Frame) -> float:
        return float(np.linalg.norm(self.matrix[:3, 3] - other.matrix[:3, 3]))

    def angle_to(self, other: Frame) -> float:
        """The single rotation, in degrees, that separates two orientations."""
        r = self.matrix[:3, :3].T @ other.matrix[:3, :3]
        skew = np.array([r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1]])
        return math.degrees(math.atan2(float(np.linalg.norm(skew)), float(np.trace(r)) - 1))

    def axis_offset(self, other: Frame) -> tuple[float, float]:
        """How far two Z axes are from being one line: (distance in mm, tilt in degrees).

        The distance is measured from ``other``'s origin to this frame's axis. Direction is ignored, so
        two shafts pointing opposite ways along one line are concentric.
        """
        z = self.matrix[:3, 2]
        d = other.matrix[:3, 3] - self.matrix[:3, 3]
        cross = float(np.linalg.norm(np.cross(z, other.matrix[:3, 2])))
        dot = abs(float(z @ other.matrix[:3, 2]))
        return float(np.linalg.norm(d - z * float(d @ z))), math.degrees(math.atan2(cross, dot))

    def to_location(self) -> Location:
        """The same placement as a build123d ``Location``. This loads the CAD kernel."""
        from build123d import Location, Plane

        return Location(Plane(origin=self.origin, x_dir=self.x_axis, z_dir=self.z_axis))

    def rounded(self, places: int = 6) -> tuple[float, ...]:
        """A stable, hashable form for cache keys and comparisons."""
        return tuple(float(v) + 0.0 for v in np.round(self.matrix[:3, :].ravel(), places))

    def __repr__(self) -> str:
        o = ", ".join(f"{v:.3f}" for v in self.origin)
        z = ", ".join(f"{v:.3f}" for v in self.z_axis)
        return f"Frame(origin=({o}), z=({z}))"


def _vec(array: Iterable[float]) -> Vec3:
    x, y, z = array
    return float(x), float(y), float(z)


_IDENTITY = Frame(np.eye(4))
