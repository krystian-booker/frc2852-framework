"""Runs a scene in MuJoCo and records what moved.

    from frccad.sim.run import simulate

    run = simulate(scene, seconds=2)
    run.left                                    # when each piece went through scene.exit
    run.where[:, 0]                             # the first piece's path, one row for each of run.times
    contact_sheet(run.picture(robot), Path("out/run.png"))       # the pieces every 0.1 s

MuJoCo is an optional extra: ``uv sync --extra sim``. It is free software under the Apache 2.0 licence.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from importlib import import_module
from typing import Any

import numpy as np
from numpy.typing import NDArray

from frccad.calc.motors import NOMINAL_VOLTAGE
from frccad.core.assembly import Assembly
from frccad.core.frames import Frame, Vec3
from frccad.core.part import Origin
from frccad.sim.mechanism import Actuator, as_placed
from frccad.sim.mjcf import PARKED, drive_ratio, to_mjcf
from frccad.sim.scene import RECORD, Scene
from frccad.sim.shapes import Ball, Shape, ShapePart, corners
from frccad.units import rad_s_to_rpm

Series = NDArray[np.float64]
TOO_DEEP = 0.25  # of a piece's size: a start that overlaps something by more is a wrong starting place
OBSTACLE, SIMPLE = "#b0b7c3", "#8fb3dd"  # colours in a picture
FREE = 0  # MuJoCo's number for a body that floats, which only a piece does
TOO_FAST = 100.0  # m/s: no game piece goes this fast, so the simulation has blown up


class SimulationError(RuntimeError):
    """The simulation could not start, or its result is not physical."""


@dataclass(frozen=True, eq=False)
class Run:
    """What happened. Row i of every series belongs to ``times[i]``.

    ``where`` holds the middle of each piece in mm, and ``speed_m_s`` its speed. Both are NaN while a piece is
    not there: before it is released, and after it went out through ``scene.exit``. ``values`` are joint
    positions in degrees or mm, ``rates`` are in rpm or mm/s, and ``amps`` is the current in each motor that
    was simulated.
    """

    scene: Scene
    times: Series
    where: Series
    speed_m_s: Series
    values: dict[str, Series]
    rates: dict[str, Series]
    amps: dict[str, Series]
    released: Series  # s for each piece; NaN when it never found a free place
    left: Series  # s when each piece went out through ``scene.exit``; NaN when it did not
    notes: tuple[str, ...]

    def joint(self, name: str) -> Series:
        if name not in self.values:
            raise KeyError(f"no moving joint {name!r}; these moved: {', '.join(self.values) or 'none'}")
        return self.values[name]

    def picture(
        self, assembly: Assembly | None = None, *, every: float = 0.1, at: float | None = None
    ) -> Assembly:
        """The design with the pieces drawn where they were, as in a photograph with a flashing light.

        ``at`` draws one moment instead. The joints stand where they were at the end, or at ``at``. A game
        piece that the design itself holds, to show where one goes, is left out. Without an assembly it draws
        the simple shapes that the simulator used: look at those once for each design.
        """
        last = len(self.times) - 1 if at is None else int(np.argmin(np.abs(self.times - at)))
        step = max(1, round(every / RECORD))
        rows = range(0, last + 1, step) if at is None else [last]
        pose = {**self.scene.held, **{n: float(v[last]) for n, v in self.values.items()}}
        robot = self.scene.mechanism
        if assembly is None:
            out = Assembly(robot.name)
            place = robot.place(pose)
            for link in robot.links:
                for i, c in enumerate(link.colliders):
                    shape = ShapePart.of(c.shape, SIMPLE)
                    out.add(shape, f"{c.part}#{i}".replace("/", "."), at=place[link.name] @ c.shape.frame)
        else:
            free = {n for n, j in assembly.joints().items() if j.follows is None}
            real = [
                p for p in assembly.parts({n: pose[n] for n in free}) if p.part.origin is not Origin.REFERENCE
            ]
            out = as_placed(assembly.name, real)
        for name, shape in self.scene.obstacles.items():
            out.add(ShapePart.of(shape, OBSTACLE), name, at=shape.frame)
        for i, piece in enumerate(self.scene.pieces):
            for k in rows:
                if np.isfinite(self.where[k, i, 0]):
                    name = f"piece{i}_at_{self.times[k]:.2f}s"
                    out.add(piece.part, name, at=Frame.at(*map(float, self.where[k, i])))
        return out


def engine() -> Any:
    """The ``mujoco`` module, or an error that says how to install it."""
    try:
        return import_module("mujoco")
    except ModuleNotFoundError as missing:
        raise SimulationError("MuJoCo is not installed: run `uv sync --extra sim`") from missing


def load(scene: Scene) -> tuple[Any, Any]:
    """The scene as MuJoCo's ``MjModel`` and ``MjData``, at its start.

    Use it when :func:`simulate` does not record what you need.
    """
    mujoco = engine()
    model = mujoco.MjModel.from_xml_string(to_mjcf(scene))
    # The push that MuJoCo makes of a contact setting depends on how easily both bodies move. The file only
    # counts the piece, so add what a link that moves under load adds.
    ease = model.body_invweight0[:, 0]
    for k in range(model.npair):
        bodies = [int(model.geom_bodyid[g[k]]) for g in (model.pair_geom1, model.pair_geom2)]
        links = [
            b for b in bodies if model.body_jntnum[b] == 0 or model.jnt_type[model.body_jntadr[b]] != FREE
        ]
        if links:
            piece = ease[sum(bodies) - links[0]]
            model.pair_solref[k] *= (piece + ease[links[0]]) / piece
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, 0)
    mujoco.mj_forward(model, data)
    return model, data


def simulate(scene: Scene, seconds: float) -> Run:
    """Run a scene for a time, recording it 100 times a second."""
    if seconds <= 0:
        raise ValueError("seconds must be more than zero")
    return _Runner(scene, seconds).run()


class _Runner:
    def __init__(self, scene: Scene, seconds: float) -> None:
        self.scene, self.seconds = scene, seconds
        self.model, self.data = load(scene)
        m, robot, count = self.model, scene.mechanism, range(len(scene.pieces))
        self.joints = {j: m.joint(j) for j in robot.moving if scene.moves(j) != "held"}
        self.turning = {k.name for k in robot.links if k.motion and k.motion.kind == "revolute"}
        self.at = [int(m.joint(f"piece{i}").qposadr[0]) for i in count]  # where each piece is in qpos
        self.way = [int(m.joint(f"piece{i}").dofadr[0]) for i in count]  # and in qvel
        self.sizes = [_size(scene.shapes_of_piece(p)) for p in scene.pieces]
        self.waiting = [i for i in count if scene.pieces[i].when > 0]
        self.parked = set(self.waiting)
        self.released = np.array([math.nan if i in self.waiting else 0.0 for i in count])
        self.left = np.full(len(scene.pieces), math.nan)
        self.motors = [
            (a, m.actuator(a.motor).id) for a in robot.actuators if scene.moves(a.joint) == "volts"
        ]
        self.deepest = 0.0  # m: the most that a piece and something else have been pushed into each other

    def run(self) -> Run:
        mujoco, m, d = engine(), self.model, self.data
        for i in range(len(self.scene.pieces)):
            if i not in self.waiting:
                self._refuse_overlap(i)
        every = round(RECORD / m.opt.timestep)
        self._push()
        mujoco.mj_forward(m, d)
        rows = [self._record()]
        for step in range(1, round(self.seconds / m.opt.timestep) + 1):
            self._come_and_go()
            self._push()
            mujoco.mj_step(m, d)
            if d.ncon:
                self.deepest = max(self.deepest, -float(d.contact.dist.min()))
            if step % every == 0:
                self._refuse_nonsense()
                rows.append(self._record())
        times, where, speed, values, rates, amps = (np.array(c) for c in zip(*rows, strict=True))
        return Run(
            self.scene, times, where, speed,
            {n: values[:, i] for i, n in enumerate(self.joints)},
            {n: rates[:, i] for i, n in enumerate(self.joints)},
            {a.motor: amps[:, i] for i, (a, _) in enumerate(self.motors)},
            self.released, self.left, self._notes(),
        )  # fmt: skip

    # Every step ---------------------------------------------------------------------------------------------

    def _joint(self, name: str) -> tuple[float, float]:
        """Its place and speed: degrees and rpm, or mm and mm/s."""
        j, d = self.joints[name], self.data
        q, v = float(d.qpos[j.qposadr[0]]), float(d.qvel[j.dofadr[0]])
        return (math.degrees(q), rad_s_to_rpm(v)) if name in self.turning else (q * 1000, v * 1000)

    def _push(self) -> None:
        """Set the volts of every motor."""
        for actuator, k in self.motors:
            told = self.scene.volts[actuator.joint]
            volts = told(self.data.time, *self._joint(actuator.joint)) if callable(told) else told
            self.data.ctrl[k] = max(-NOMINAL_VOLTAGE, min(NOMINAL_VOLTAGE, float(volts)))

    def _middle(self, i: int) -> Series:
        """Where a piece's own origin is, in m."""
        return self.data.qpos[self.at[i] : self.at[i] + 3]

    def _come_and_go(self) -> None:
        """Take away what is past the exit, and let go of each piece whose time and place have come."""
        d, gate = self.data, self.scene.exit
        for i in range(len(self.sizes)):
            if i in self.parked or gate is None:
                continue
            if np.dot(self._middle(i) * 1000 - gate.origin, gate.z_axis) > 0:
                self.parked.add(i)
                self.left[i] = d.time
        for i in list(self.waiting):
            start = np.array(self.scene.pieces[i].at) / 1000
            room = [
                np.linalg.norm(self._middle(j) - start) * 2000 >= self.sizes[i] + self.sizes[j]
                for j in range(len(self.sizes)) if j not in self.parked
            ]  # fmt: skip
            if d.time >= self.scene.pieces[i].when and all(room):
                self._put(i, start, self.scene.pieces[i].speed_m_s)
                self.waiting.remove(i)
                self.parked.remove(i)
                self.released[i] = d.time
                self._refuse_overlap(i)
        for i in self.parked:
            self._put(i, (PARKED[0] + i, *PARKED[1:]), (0.0, 0.0, 0.0))

    def _put(self, i: int, at: Any, speed: Vec3) -> None:
        self._middle(i)[:] = at
        self.data.qvel[self.way[i] : self.way[i] + 6] = [*speed, 0, 0, 0]

    def _record(self) -> tuple[Any, ...]:
        d, count = self.data, range(len(self.sizes))
        here = np.array([self._middle(i) * 1000 for i in count]).reshape(-1, 3)
        speed = np.array([d.qvel[self.way[i] : self.way[i] + 3] for i in count]).reshape(-1, 3)
        gone = list(self.parked)
        here[gone], speed[gone] = math.nan, math.nan
        joints = [self._joint(n) for n in self.joints]
        amps = [self._amps(a, float(d.actuator_force[k])) for a, k in self.motors]
        return d.time, here, speed, [v for v, _ in joints], [r for _, r in joints], amps

    def _amps(self, a: Actuator, push: float) -> float:
        """Current in each motor, from the push at the joint."""
        per = drive_ratio(a, self.scene.mechanism[a.joint])
        at_motor = abs(push) * per / a.efficiency / a.curve.count
        return a.curve.free_current_a + at_motor / a.curve.torque_per_amp

    # Results that must not be believed ----------------------------------------------------------------------

    def _refuse_overlap(self, i: int) -> None:
        mujoco, m, d = engine(), self.model, self.data
        mujoco.mj_forward(m, d)
        for c in d.contact:
            names = [m.geom(int(g)).name for g in c.geom]
            if any(n.startswith(f"piece{i}#") for n in names) and -c.dist * 1000 > TOO_DEEP * self.sizes[i]:
                other = next((n for n in names if not n.startswith(f"piece{i}#")), names[0])
                raise SimulationError(
                    f"piece {i} starts {-c.dist * 1000:.0f} mm inside {other.partition('#')[0]}: move its "
                    f"start {self.scene.pieces[i].at}, or the joints, so that it has room"
                )

    def _refuse_nonsense(self) -> None:
        d = self.data
        fast = max((float(np.linalg.norm(d.qvel[k : k + 3])) for k in self.way), default=0.0)
        if any(w.number for w in d.warning) or fast > TOO_FAST:
            raise SimulationError(
                f"the simulation went wrong at {d.time:.2f} s: something moved impossibly fast. Look for a "
                "piece wedged in a gap much smaller than itself"
            )

    def _notes(self) -> tuple[str, ...]:
        notes, feel = [], self.scene.feel
        if self.waiting:
            notes.append(f"{len(self.waiting)} pieces never found a free place to start")
        notes += [
            f"the rotor inertia of {a.motor} is not known and counted as 0, so {a.joint} sped up too quickly"
            for a, _ in self.motors if a.rotor_inertia_kg_m2 is None
        ]  # fmt: skip
        if feel is not None and self.sizes:
            softest = max(1000 / feel.stiffness(s) for s in feel.surfaces.values())  # mm for each N
            tested = max(s.squash.force_n if s.squash else 0.0 for s in feel.surfaces.values())
            tested = max(tested, feel.squash.force_n)
            deep = self.deepest * 1000
            if deep > 1.5 * softest * tested:
                notes.append(
                    f"a piece was squashed {deep:.0f} mm on one side, far more than was measured "
                    f"({softest * tested:.0f} mm): foam gets stiffer, so the real push is higher"
                )
        return tuple(notes)


def _size(shapes: tuple[Shape, ...]) -> float:
    """The largest distance across a piece, in mm: the diameter of a ball."""
    if len(shapes) == 1 and isinstance(shapes[0], Ball):
        return shapes[0].diameter
    points = np.concatenate([corners(s) for s in shapes])
    return float(np.linalg.norm(points.max(axis=0) - points.min(axis=0)))
