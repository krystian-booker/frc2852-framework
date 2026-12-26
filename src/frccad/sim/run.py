"""Runs a scene in MuJoCo and records what moved.

    from frccad.sim.run import simulate

    run = simulate(scene, seconds=2)
    run.left                                    # when each piece went through scene.exit
    run.where[:, 0]                             # the first piece's path, one row for each of run.times
    run.touching(3, 1.5, 2.0)                   # what the fourth piece pressed on in that time, in newtons
    print(*run.lost, sep="\n")                  # what fell or flew out, when, and what it touched last
    contact_sheet(run.picture(robot), Path("out/run.png"))       # the pieces every 0.1 s

MuJoCo is an optional extra: ``uv sync --extra sim``. It is free software under the Apache 2.0 licence.

**One touch, counted once.** A ball that presses on a wall made of several flat shapes, or on a thin sheet
with a tube behind it, overlaps all of them at once. MuJoCo gives each its own spring, so the wall would push
back several times too hard. :meth:`_Runner._share` divides one spring among them. Wheels on a
shaft with a gap between them keep one spring each: that is what "squash on one wheel" measures.
"""

from __future__ import annotations

import math
import re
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
from frccad.sim.shapes import HOLLOW, Ball, Shape, ShapePart, corners, depth, filled
from frccad.units import rad_s_to_rpm

Series = NDArray[np.float64]
TOO_DEEP = 0.25  # of a piece's size: a start that overlaps something by more is a wrong starting place
OBSTACLE, SIMPLE = "#b0b7c3", "#8fb3dd"  # colours in a picture
FREE = 0  # MuJoCo's number for a body that floats, which only a piece does
TOO_FAST = 100.0  # m/s: no game piece goes this fast, so the simulation has blown up
STRAY = 1.0  # mm: a run names every part whose simple shape stood further than this from the real one
ONE_TOUCH = {True: (25.0, 35.0), False: (3.0, 8.0)}  # degrees between two pushes from flat, and round, shapes
# of one link: up to the first they are one touch, and from the second on two
DEEPEST = 8  # the power that gives nearly all of one touch to the shape that is overlapped most


class SimulationError(RuntimeError):
    """The simulation could not start, or its result is not physical."""


@dataclass(frozen=True, slots=True)
class Lost:
    """A piece that fell or flew out somewhere else than the exit. It was taken away ``at_s``, when it was
    outside everything and could not come back, nor fly to the exit.

    ``touched`` is the last thing that it touched, ``touched_s`` when, and ``where`` its middle was then. That
    is the place to look for a gap or a low wall. ``speed_m_s`` is how it went off, along X, Y and Z.
    """

    piece: int
    at_s: float
    touched: str
    touched_s: float
    where: Vec3
    speed_m_s: Vec3

    def __str__(self) -> str:
        what = f"it last touched {self.touched} at" if self.touched else "it touched nothing. It started at"
        return (
            f"piece {self.piece} was gone at {self.at_s:.1f} s: {what} {self.touched_s:.1f} s, "
            f"with its middle at {spot(self.where)}"
        )


@dataclass(frozen=True, eq=False)
class Run:
    """What happened. Row i of every series belongs to ``times[i]``.

    ``where`` holds the middle of each piece in mm, and ``speed_m_s`` its speed. Both are NaN while a piece is
    not there: before it is released, and after it went out through ``scene.exit`` or was lost. ``values`` are
    joint positions in degrees or mm, ``rates`` are in rpm or mm/s, and ``amps`` is the current in each motor
    that was simulated. ``pushes`` holds, for each moment, the newtons between a piece and what it touches.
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
    lost: tuple[Lost, ...]  # pieces that fell or flew out somewhere else
    notes: tuple[str, ...]
    pushes: tuple[dict[tuple[int, str], float], ...] = ()  # (piece, the part or "piece 7") -> N

    def joint(self, name: str) -> Series:
        if name not in self.values:
            raise KeyError(f"no moving joint {name!r}; these moved: {', '.join(self.values) or 'none'}")
        return self.values[name]

    def rows(self, start_s: float, end_s: float) -> slice:
        """The rows of every series from one time to another, at least one."""
        a, b = (int(np.searchsorted(self.times, t - RECORD / 2)) for t in (start_s, end_s))
        return slice(min(a, len(self.times) - 1), max(b, a) + 1)

    def touching(self, piece: int, start_s: float, end_s: float) -> dict[str, float]:
        """What a piece pressed on for at least half of that time, and how hard on average, the hardest first.

        The newtons hold for the grip and squash in the scene. Another piece is called ``piece 7``.
        """
        found = self.contacts(piece, start_s, end_s)
        mean = {name: share * newtons for name, (share, newtons) in found.items() if share >= 0.5}
        return dict(sorted(mean.items(), key=lambda item: -item[1]))

    def contacts(self, piece: int, start_s: float, end_s: float) -> dict[str, tuple[float, float]]:
        """For each thing that a piece touched: in what share of that time, and how hard while it did."""
        found = self.pushes[self.rows(start_s, end_s)]
        own: dict[str, list[float]] = {}
        for moment in found:
            for (i, name), newtons in moment.items():
                if i == piece:
                    own.setdefault(name, []).append(newtons)
        return {name: (len(n) / len(found), sum(n) / len(n)) for name, n in own.items()}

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


def spot(at: Vec3) -> str:
    """A place in robot coordinates, for a person to look up in a picture."""
    return "x={}, y={}, z={}".format(*(round(v) for v in at))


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
        own = [scene.shapes_of_piece(p) for p in scene.pieces]
        self.sizes = [size_of(s) for s in own]
        self.is_ball = [len(s) == 1 and isinstance(s[0], Ball) for s in own]
        self.waiting = [i for i in count if scene.pieces[i].when > 0]
        self.parked = set(self.waiting)
        self.released = np.array([math.nan if i in self.waiting else 0.0 for i in count])
        self.left = np.full(len(scene.pieces), math.nan)
        self.motors = [
            (a, m.actuator(a.motor).id) for a in robot.actuators if scene.moves(a.joint) == "volts"
        ]
        self.deepest = 0.0  # m: the most that a piece and something else have been pushed into each other
        self.spots = np.array(self.at, dtype=int)[:, None] + np.arange(3)  # of every piece's middle, in qpos
        self.gate = None if scene.exit is None else scene.exit.inverse().matrix
        self.before = self._past_gate()[0]
        self.missed = np.full(len(scene.pieces), math.nan)  # mm from the gate's middle, at the last miss
        # What each solid is: the piece it belongs to or -1, whether it is flat, and the part it stands for.
        names = [m.geom(g).name for g in range(m.ngeom)]
        self.piece_of = np.array([_piece_of(n) for n in names], dtype=int)
        self.part_of = [n.rpartition("#")[0] or n for n in names]
        kinds = engine().mjtGeom
        self.is_flat = np.isin(m.geom_type, (int(kinds.mjGEOM_BOX), int(kinds.mjGEOM_MESH)))
        self.touches: dict[str, list[tuple[int, Series, float]]] = {}
        self.pushes: list[dict[tuple[int, str], float]] = [{}]
        self.last: dict[int, tuple[str, float, Vec3]] = {}  # what each piece touched last, when and where
        self.lost: list[Lost] = []
        self.solids = np.flatnonzero(self.piece_of < 0)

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
            mujoco.mj_step1(m, d)
            if d.ncon:
                self._share()
                self.deepest = max(self.deepest, -float(d.contact.dist.min()))
                if step % every == 0:
                    self._note_touches()
            mujoco.mj_step2(m, d)
            if step % every == 0:
                self._note_pushes()
                self._refuse_nonsense()
                self._lose()
                rows.append(self._record())
        times, where, speed, values, rates, amps = (np.array(c) for c in zip(*rows, strict=True))
        return Run(
            self.scene, times, where, speed,
            {n: values[:, i] for i, n in enumerate(self.joints)},
            {n: rates[:, i] for i, n in enumerate(self.joints)},
            {a.motor: amps[:, i] for i, (a, _) in enumerate(self.motors)},
            self.released, self.left, tuple(self.lost), self._notes(), tuple(self.pushes),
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

    def _past_gate(self) -> tuple[Series, Series]:
        """For each piece: mm beyond the plane of the exit, and mm from the middle of the exit along it."""
        if self.gate is None or not self.at:
            return np.full(len(self.at), -1.0), np.zeros(len(self.at))
        x, y, past = self.gate[:3, :3] @ self.data.qpos[self.spots].T * 1000 + self.gate[:3, 3:]
        return past, np.hypot(x, y)

    def _share(self) -> None:
        """Divide one spring among the solids of a link that a piece touches with one side of itself."""
        d = self.data
        n = d.ncon
        geom, dist = d.contact.geom, d.contact.dist
        own = self.piece_of[geom]
        i = np.flatnonzero((own.max(axis=1) >= 0) & (own.min(axis=1) < 0) & (dist < 0))
        if len(i) < 2:
            return
        first = own[i, 0] >= 0
        piece, other = np.where(first, own[i, 0], own[i, 1]), np.where(first, geom[i, 1], geom[i, 0])
        link = self.model.geom_bodyid[other]
        same = (piece[:, None] == piece) & (link[:, None] == link)
        if same.sum() == len(i):
            return
        way = d.contact.frame.reshape(n, 9)[i, :3] * np.where(first, 1, -1)[:, None]
        apart = np.degrees(np.arccos(np.clip(way @ way.T, -1, 1)))
        flat = self.is_flat[other]
        near, far = (
            np.where(flat[:, None] & flat, *(ONE_TOUCH[k][j] for k in (True, False))) for j in (0, 1)
        )
        one = same * np.clip((far - apart) / (far - near), 0, 1)
        deep = (-dist[i] / -dist[i].min()) ** DEEPEST
        share = deep / (one @ deep)
        row = d.contact.efc_address[i]
        d.efc_KBIP[row, :2] *= share[:, None]
        engine().mj_referenceConstraint(self.model, d)

    def _come_and_go(self) -> None:
        """Take away what went out, and let go of each piece whose time and place have come."""
        d = self.data
        past, aside = self._past_gate()
        out = (self.before <= 0) & (past > 0)
        for i in np.flatnonzero(out):
            if i in self.parked:
                continue
            if aside[i] <= self.scene.exit_radius:
                self.parked.add(int(i))
                self.left[i] = d.time
            else:
                self.missed[i] = aside[i]
        self.missed[past <= 0] = math.nan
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
        self.before = self._past_gate()[0]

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

    def _note_touches(self) -> None:
        """Remember where balls touch parts, to compare the simple shapes with the real ones afterwards."""
        d, deepest = self.data, {}
        for (a, b), dist in zip(d.contact.geom.tolist(), d.contact.dist.tolist(), strict=True):
            piece, solid = (self.piece_of[a], b) if self.piece_of[a] >= 0 else (self.piece_of[b], a)
            part = self.part_of[solid]
            if self.piece_of[solid] < 0 and part in self.scene.mechanism.solids:
                old = deepest.get((piece, part), (0.0, solid))
                deepest[piece, part] = max(old, (-dist * 1000, solid))
        for (piece, part), (deep, solid) in deepest.items():
            body = self.model.geom_bodyid[solid]
            turn, at = d.xmat[body].reshape(3, 3), d.xpos[body]
            here = turn.T @ (self._middle(piece) - at) * 1000
            self.touches.setdefault(part, []).append((int(piece), here, deep))

    def _note_pushes(self) -> None:
        """How hard each piece presses on each thing that it touches."""
        d, now, newtons = self.data, dict[tuple[int, str], float](), np.zeros(6)
        for k, (a, b) in enumerate(d.contact.geom.tolist()):
            engine().mj_contactForce(self.model, d, k, newtons)
            for one, other in ((a, b), (b, a)):
                i = int(self.piece_of[one])
                if i >= 0 and newtons[0] > 0:
                    what = self.part_of[other]
                    if self.piece_of[other] >= 0:
                        what = f"piece {self.piece_of[other]}"
                    now[i, what] = now.get((i, what), 0.0) + float(newtons[0])
        self.pushes.append(now)
        for i, what in now:
            self.last[i] = what, float(d.time), _vec(self._middle(i) * 1000)

    def _lose(self) -> None:
        """Take away every piece that is outside everything, with a piece of room, and cannot come back.

        Outside there is nothing to touch, so a piece comes back only when gravity turns it round. One that
        flies to an exit which stands clear of the parts stays.
        """
        d, m = self.data, self.model
        there = [i for i in range(len(self.at)) if i not in self.parked]
        if not there or not len(self.solids):
            return
        turn = np.abs(d.geom_xmat[self.solids].reshape(-1, 3, 3))
        box = m.geom_aabb[self.solids]
        middle = d.geom_xpos[self.solids] + np.einsum(
            "ijk,ik->ij", d.geom_xmat[self.solids].reshape(-1, 3, 3), box[:, :3]
        )
        reach = np.einsum("ijk,ik->ij", turn, box[:, 3:])
        low, high = (middle - reach).min(axis=0), (middle + reach).max(axis=0)
        for i in there:
            at, speed = self._middle(i), d.qvel[self.way[i] : self.way[i] + 3]
            room, pull = self.sizes[i] / 1000, m.opt.gravity
            below = (at < low - room) & (speed <= 0) & (pull <= 0)
            above = (at > high + room) & (speed >= 0) & (pull >= 0)
            if (below | above).any() and not self._flies_out(i, low, high):
                touched, when, where = self.last.get(
                    i, ("", float(self.released[i]), self.scene.pieces[i].at)
                )
                self.lost.append(Lost(i, float(d.time), touched, when, where, _vec(speed)))
                self.parked.add(i)

    def _flies_out(self, i: int, low: Series, high: Series) -> bool:
        """Whether a piece in free flight will go through the exit.

        An exit without edges reaches as far from its middle as the furthest part does. Otherwise a piece that
        fell beside the robot would go through it some day, far below.
        """
        gate = self.scene.exit
        if gate is None:
            return False
        middle, way = np.array(gate.origin) / 1000, np.array(gate.z_axis)
        edge = self.scene.exit_radius / 1000
        if math.isinf(edge):
            edge = float(np.linalg.norm(np.maximum(np.abs(low - middle), np.abs(high - middle))))
        at, speed, pull = self._middle(i) - middle, self.data.qvel[self.way[i] :][:3], self.model.opt.gravity
        for t in np.roots([pull @ way / 2, speed @ way, at @ way]):
            if np.isreal(t) and t.real > 0 and (speed + pull * t.real) @ way > 0:
                return bool(np.linalg.norm(at + speed * t.real + pull * t.real**2 / 2) <= edge)
        return False

    # Results that must not be believed ----------------------------------------------------------------------

    def _strays(self) -> list[str]:
        """Parts whose simple shape was not where the real part is, at places where a ball touched them."""
        out = []
        for part, touches in self.touches.items():
            real, frame = self.scene.mechanism.solids[part]
            for size in {self.sizes[i] for i, _, _ in touches if self.is_ball[i]}:
                own = {  # balls that lie still touch the same place again and again
                    tuple(np.round(at, 1)): (at, deep) for i, at, deep in touches if self.sizes[i] == size
                }
                middles = frame.inverse().points(np.array([at for at, _ in own.values()]))
                off = np.array([deep for _, deep in own.values()]) - depth(real, middles, size)
                worst = float(off[np.argmax(np.abs(off))])
                if abs(worst) > STRAY:
                    way = "further out than" if worst > 0 else "behind"
                    out.append(
                        f"the simple shape of {part} stood {abs(worst):.1f} mm {way} the real part where a "
                        "ball touched it"
                    )
        return out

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
        fast = [float(np.linalg.norm(d.qvel[k : k + 3])) for k in self.way]
        if any(w.number for w in d.warning) or max(fast, default=0.0) > TOO_FAST:
            who = ""
            if fast:
                i = int(np.argmax(np.nan_to_num(fast, nan=math.inf)))
                what, when, where = self.last.get(i, ("nothing", 0.0, self.scene.pieces[i].at))
                who = f": piece {i} went {fast[i]:.0f} m/s. It last touched {what} at {when:.2f} s, "
                who += f"with its middle at {spot(where)}"
            raise SimulationError(
                f"the simulation went wrong at {d.time:.2f} s{who}. Look there for a gap much smaller than "
                "the piece, where it was wedged"
            )

    def _notes(self) -> tuple[str, ...]:
        notes, feel = self._strays(), self.scene.feel
        kinds = zip(self.scene.pieces, self.is_ball, strict=True)
        for name, part in {p.part.description: p.part for p, ball in kinds if not ball}.items():
            notes.append(
                f"{name} is no ball. Only a box that lies or slides was compared with sums by hand, so "
                "do not trust how it tips, rolls or bounces. Nothing compared its shape with the real parts"
            )
            if (empty := filled(part)) > HOLLOW:
                notes.append(
                    f"a hollow in {name} is filled in, up to {empty:.0f} mm from the real surface, so "
                    "nothing can go into it"
                )
        if len(wide := self.missed[np.isfinite(self.missed)]):
            notes.append(
                f"{len(wide)} pieces crossed the plane of the exit {wide.min():.0f} mm or more from its "
                f"middle and do not count, because exit_radius is {self.scene.exit_radius:g}. Make it larger "
                "if that was the way out"
            )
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
                    f"a piece was squashed {deep:.0f} mm on one side, and the Squash you gave covers only "
                    f"{softest * tested:.0f} mm. Foam gets stiffer, so the real push is higher. Measure with "
                    "more force"
                )
        return tuple(notes)


def _vec(values: Any) -> Vec3:
    x, y, z = map(float, values)
    return x, y, z


def _piece_of(name: str) -> int:
    """The number of the piece that a solid belongs to, or -1 for a part or an obstacle."""
    head, _, _ = name.partition("#")
    return int(head.removeprefix("piece")) if re.fullmatch(r"piece\d+", head) else -1


def size_of(shapes: tuple[Shape, ...]) -> float:
    """The largest distance across a piece, in mm: the diameter of a ball."""
    if len(shapes) == 1 and isinstance(shapes[0], Ball):
        return shapes[0].diameter
    points = np.concatenate([corners(s) for s in shapes])
    return float(np.linalg.norm(points.max(axis=0) - points.min(axis=0)))
