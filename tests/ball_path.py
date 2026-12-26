"""Follow a ball from the floor into a robot, by geometry and in the simulator. Used by two test files.

Positions are the intake's: x is 0 at the front of the frame and grows forward, z is 0 on the floor.
"""

from collections.abc import Sequence
from dataclasses import replace

import numpy as np
import pytest
import trimesh

from frccad.core.assembly import Assembly, Placed
from frccad.core.frames import Frame
from frccad.core.geometry import mesh
from frccad.core.part import Origin
from frccad.generators.conveyor import GRIP
from frccad.rules.field import game_piece
from frccad.sim.mechanism import FIXED, Collider, Link, Mechanism, Motion
from frccad.sim.scene import NOT_MEASURED, Feel, Piece, Scene, Squash, Surface
from frccad.sim.shapes import Box
from frccad.units import inch

FUEL = game_piece(2026, "FUEL")
RADIUS = inch(5.91) / 2
STEP = 2.0  # mm of the ball's way between two looks
TOUCH = 0.6  # mm of overlap that counts as touching: the drawn rollers and tubes are many-sided
BUMPER = ((-10.0, inch(3.5)), (inch(1.625), inch(6.625)))  # x and z, as generators/bumpers.py makes it
FLOOR = trimesh.creation.box(bounds=[(-900, -900, -100), (900, 900, 0)])


def bumper(top: float = BUMPER[1][1]) -> trimesh.Trimesh:
    (x0, x1), (z0, _) = BUMPER
    return trimesh.creation.box(bounds=[(x0, -450, z0), (x1, 450, top)])


def solid(placed: Placed) -> trimesh.Trimesh:
    m = mesh(placed.part)
    return trimesh.Trimesh(placed.frame.points(m.vertices), m.faces, process=False)


def solids(robot: Assembly, pose: str) -> dict[str, trimesh.Trimesh]:
    parts = [p for p in robot.parts(pose) if p.part.origin is not Origin.REFERENCE]
    return {p.path: solid(p) for p in parts}


def nearest(shape: trimesh.Trimesh, point: np.ndarray) -> tuple[np.ndarray, float]:
    """The place on a solid that is nearest to a point outside it, and how far that is."""
    spots = trimesh.triangles.closest_point(shape.triangles, np.tile(point, (len(shape.faces), 1)))
    gaps = np.linalg.norm(spots - point, axis=1)
    return spots[gaps.argmin()], float(gaps.min())


def way_in(rests_on: Sequence[trimesh.Trimesh], start_x: float, y: float) -> np.ndarray:
    """The middle of a ball that rolls into the robot along whatever it rests on: floor, ramp and bumper."""
    at, out = np.array([start_x, y, RADIUS]), []
    while at[0] > 0:
        out.append(at)
        near = [nearest(s, at) for s in rests_on]
        touched = [n for n in near if n[1] < RADIUS + 0.2]
        spot, gap = max(touched, key=lambda n: n[0][2])  # in a corner it climbs what it has just reached
        up = (at - spot) / gap
        at = at + STEP * np.array([-up[2], 0, up[0]])
        for _ in range(8):  # down onto what it rests on, and out of what it has run into
            spot, gap = min((nearest(s, at) for s in rests_on), key=lambda n: n[1])
            at = spot + (at - spot) / gap * RADIUS
        assert len(out) < 1000, "the ball goes nowhere"
    return np.array(out)


def trouble(
    robot: dict[str, trimesh.Trimesh], y: float, *, over: trimesh.Trimesh | None = None, start_x: float = 330
) -> list[str]:
    """What is wrong on a ball's way from the floor to just inside the frame, ``y`` mm to the side.

    Between the first grip and the frame, the sleeve of some roller must press at least GRIP mm into the ball
    at every step, and nothing else may be in its way. ``over`` is the bumper.
    """
    ramp = [shape for name, shape in robot.items() if name.endswith("arm/ramp") or name == "ramp"]
    path = way_in([FLOOR, over or bumper(), *ramp], start_x, y)
    low, high = path.min(axis=0) - RADIUS, path.max(axis=0) + RADIUS
    pressed, out = np.full(len(path), -np.inf), []
    for name, shape in robot.items():
        if (shape.bounds[1] < low).any() or (shape.bounds[0] > high).any():
            continue
        deep = RADIUS - np.array([nearest(shape, at)[1] for at in path])
        if "_sleeve" in name:
            pressed = np.maximum(pressed, deep)
        elif deep.max() > TOUCH and "roller/" not in name:  # what is inside a roller cannot be in the way
            x, _, z = path[int(deep.argmax())]
            out.append(f"{name} is {deep.max():.1f} mm in the way at ({x:.0f}, {z:.0f})")
    held = np.flatnonzero(pressed >= GRIP)
    if not len(held):
        return [*out, f"no roller presses on it: the nearest is {-pressed.max():.0f} mm away"]
    x, _, z = path[held[0]]
    if z > RADIUS + 1:
        out.append(f"nothing takes it off the floor: the first roller holds it at ({x:.0f}, {z:.0f})")
    for i in range(held[0], len(path)):
        if pressed[i] < GRIP:
            out.append(f"nothing drives it at ({path[i][0]:.0f}, {path[i][2]:.0f})")
            break
    return out


# In the simulator -----------------------------------------------------------------------------------------


def without(model: Mechanism, name: str) -> Mechanism:
    """The same robot, but balls pass through the parts with this in their names."""
    links = (replace(k, colliders=tuple(c for c in k.colliders if name not in c.part)) for k in model.links)
    return replace(model, links=tuple(links))


def drive_at_balls(
    model: Mechanism, roller: str, *, at: Sequence[tuple[float, float]], drive_m_s: float, rpm: float,
    grip: float, wall: float, push_n: float, front: float = 0.0, stays: bool = False, seconds: float = 2.0,
):  # fmt: skip
    """Drive the robot at balls that lie still on the carpet, and give back the run.

    The robot is what stays still here: the carpet slides under it, and the balls come with it. ``at`` are
    the balls' x and y. ``front`` is where the front of the frame is on the robot. ``push_n`` squashes a ball
    by 12 mm. A ball leaves the run inside the frame, unless it ``stays``.

    **Nobody has measured any of these numbers.** They are a range to try, not what FUEL does.
    """
    pytest.importorskip("mujoco", reason="needs `uv sync --extra sim`")
    from frccad.sim.run import simulate

    slab = Collider("carpet", Box(Frame.at(-50, 0, -4000), (100, 3000, 10000)))
    slides = Motion("prismatic", Frame.looking((front, 0, 0), "-X", "+Z"))
    robot = replace(model, links=(*model.links, Link("carpet", FIXED, slides, colliders=(slab,))))
    (x0, x1), (z0, z1) = BUMPER
    box = Box(Frame.at(front + (x0 + x1) / 2, 0, (z0 + z1) / 2), (x1 - x0, 876, z1 - z0))
    feel = Feel(
        squash=Squash(push_n, 12), bounce=0.3, friction=0.5, measured_by=NOT_MEASURED,
        surfaces={"*_sleeve": Surface(grip), "carpet": Surface(0.6), "*": Surface(wall)},
    )  # fmt: skip
    axis = robot.place("extended")[roller]
    inwards = rpm if axis.z_axis[1] > 0 else -rpm  # the low side of a roller then moves to the robot
    scene = Scene(
        mechanism=robot, feel=feel, pose="extended", obstacles={"bumper": box},
        speeds={roller: inwards, "carpet": drive_m_s * 1000},
        pieces=[Piece(FUEL, (front + x, y, RADIUS), (-drive_m_s, 0, 0)) for x, y in at],
        exit=None if stays else Frame.looking((front - 8, 0, 0), "-X"),
    )  # fmt: skip
    return simulate(scene, seconds)
