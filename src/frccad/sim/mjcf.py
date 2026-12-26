"""A scene as an MJCF file, the format of the MuJoCo physics engine.

    from frccad.sim.mjcf import to_mjcf

    Path("out/intake.xml").write_text(to_mjcf(scene))

This needs no MuJoCo. The file is in metres, kilograms and radians, as MuJoCo wants. Its key frame ``start``
holds the pose, the roller speeds and the pieces' starting speeds. A piece that appears later is parked far
below the robot, because only :mod:`frccad.sim.run` can release it.

**Contact.** MuJoCo's own contact settings have no physical units. They are worked out here so that a piece
squashes, bounces and slides as measured. With impedance d and a piece of mass m, MuJoCo's ``solref="-S -B"``
gives a spring of S m / (1 - d) and a damper of B m / (1 - d) (from "Solver parameters" in its manual), so
S = K (1 - d) / m. A small d keeps the push that a contact needs from depending on the piece's own weight.

**Motors.** A brushless motor is a straight line from stall torque to free speed, scaled by the voltage, and
the current limit caps the torque. MuJoCo's ``general`` actuator is exactly that.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from xml.etree import ElementTree as ET

import numpy as np

from frccad.calc.motors import NOMINAL_VOLTAGE
from frccad.core.frames import Frame
from frccad.sim.mechanism import FIXED, Actuator, Link, Mass
from frccad.sim.scene import Feel, Scene, Surface
from frccad.sim.shapes import Ball, Box, Cylinder, Hull, Shape, corners
from frccad.units import rpm_to_rad_s
from frccad.values import MissingDataError

IMPEDANCE = 0.05  # d in the text above
SET_SPEED = 1e4  # kg-m^2 or kg: so much inertia that nothing a piece does can change the speed
PARKED = (0.0, 0.0, -100.0)  # m
ROBOT, PIECE = 1, 2  # collision groups: pieces hit everything, and the robot's own parts never hit each other


def to_mjcf(scene: Scene) -> str:
    """The scene as MJCF text. Raises ``MissingDataError`` when a moving part's mass or a motor's limit is not
    known and the result would depend on it."""
    return _Writer(scene).text()


def contact(feel: Feel, kg: float, surface: Surface | None = None) -> dict[str, str]:
    """MuJoCo's contact attributes for a piece of this mass on a surface, or on another piece."""
    stiffness = feel.stiffness(surface)
    # The damping that a hard floor showed. It belongs to the piece, so a softer surface keeps it.
    damping = 2 * feel.damping_ratio * math.sqrt(feel.stiffness() * kg / (1 - IMPEDANCE))
    scale = (1 - IMPEDANCE) / kg
    friction = feel.friction if surface is None else surface.friction
    return {
        "friction": f"{friction:.9g} 0 0",
        "solref": f"{-stiffness * scale:.9g} {-damping * scale:.9g}",
        "solimp": f"{IMPEDANCE} {IMPEDANCE} 0.001 0.5 2",
        "condim": "3",
    }


class _Writer:
    def __init__(self, scene: Scene) -> None:
        self.scene = scene
        self.robot = scene.mechanism
        self.root = ET.Element("mujoco", model=self.robot.name)
        ET.SubElement(self.root, "compiler", angle="radian", autolimits="true", balanceinertia="false")
        ET.SubElement(
            self.root, "option", timestep=f"{scene.step_s:.6g}", cone="elliptic", impratio="100",
            integrator="implicitfast", gravity=_numbers(scene.gravity_m_s2),
        )  # fmt: skip
        self.assets = ET.SubElement(self.root, "asset")
        self.world = ET.SubElement(self.root, "worldbody")
        self.ties = ET.SubElement(self.root, "equality")
        self.motors = ET.SubElement(self.root, "actuator")
        self.position: list[float] = []  # MuJoCo's qpos and qvel at the start, in its own order
        self.speed: list[float] = []
        self.pieces = [(p, scene.mass_of_piece(p)) for p in scene.pieces]

    def text(self) -> str:
        for name, shape in self.scene.obstacles.items():
            self._geom(self.world, name, shape, name)
        self._link(self.world, self.robot.links[0], loose=False)
        for i, (piece, mass) in enumerate(self.pieces):
            at = PARKED if piece.when > 0 else tuple(v / 1000 for v in piece.at)
            if piece.when > 0:
                at = (at[0] + i, *at[1:])
            body = ET.SubElement(self.world, "body", name=f"piece{i}", pos=_numbers(at))
            ET.SubElement(body, "freejoint", name=f"piece{i}")
            self._inertia(body, mass)
            for k, shape in enumerate(self.scene.shapes_of_piece(piece)):
                self._geom(body, f"piece{i}#{k}", shape, None)
            self.position += [*at, 1, 0, 0, 0]
            self.speed += [*((0, 0, 0) if piece.when > 0 else piece.speed_m_s), 0, 0, 0]
        for actuator in self.robot.actuators:
            if self.scene.moves(actuator.joint) == "volts":
                self._motor(actuator)
        key = ET.SubElement(self.root, "keyframe")
        ET.SubElement(key, "key", name="start", qpos=_numbers(self.position), qvel=_numbers(self.speed))
        for empty in [e for e in self.root if len(e) == 0 and not e.attrib]:
            self.root.remove(empty)
        ET.indent(self.root)
        notes = [
            *self.robot.notes,
            *(f"not known: {t}" for t in (*self.robot.unweighed, *self.robot.problems)),
        ]
        if self.scene.feel is not None:
            notes.append(f"grip and squash: {self.scene.feel.measured_by}")
        head = "".join(f"<!-- {n.replace('--', '- -')} -->\n" for n in notes)
        return head + ET.tostring(self.root, encoding="unicode") + "\n"

    # Links ------------------------------------------------------------------------------------------------

    def _link(self, inside: ET.Element, link: Link, *, loose: bool) -> None:
        """Write a link and everything that it carries. ``loose``: something above it moves under load."""
        body = inside
        if link.motion is not None:
            how = self.scene.moves(link.name)
            held = how == "held"
            at = link.motion.frame(self.scene.held[link.name]) if held else link.motion.at
            body = ET.SubElement(inside, "body", {"name": link.name, **_place(at)})
            loose = loose or how in ("free", "volts")
            if not held:
                self._joint(body, link, how)
            if loose or not held:
                self._inertia(body, self._mass(link, needed=loose))
        elif link.name != FIXED and link.parent is not None:
            body = ET.SubElement(inside, "body", name=link.name)
        for i, c in enumerate(link.colliders):
            self._geom(body, f"{c.part}#{i}", c.shape, c.part)
        for child in self.robot.links:
            if child.parent == link.name:
                self._link(body, child, loose=loose)

    def _mass(self, link: Link, *, needed: bool) -> Mass:
        if needed and (link.unweighed or link.mass is None):
            raise MissingDataError(
                f"the mass of {len(link.unweighed) or 'all'} parts of {link.name}, which moves under load. "
                f"Weigh them and pass masses={{path: kg}} to mechanism(): {'; '.join(link.unweighed)}",
                self.robot.name,
            )
        # At a set speed the mass changes nothing, but MuJoCo wants one.
        return link.mass or Mass(1.0, (0.0, 0.0, 0.0), np.eye(3) * 1e-3)

    def _joint(self, body: ET.Element, link: Link, how: str) -> None:
        motion = link.motion
        assert motion is not None
        turning = motion.kind == "revolute"
        inertia = SET_SPEED if how == "set" else sum(map(_felt, self.scene.actuators(link.name)))
        more: dict[str, str] = {}
        if math.isfinite(motion.lower) and math.isfinite(motion.upper) and how != "set":
            # A limit is a hard stop here. MuJoCo's own default for it is as soft as a cushion.
            more = {"range": _numbers([_si(v, turning) for v in (motion.lower, motion.upper)]),
                    "solreflimit": "0.002 1", "solimplimit": "0.99 0.999 0.001"}  # fmt: skip
        kind = "hinge" if turning else "slide"
        fixed = {"name": link.name, "type": kind, "axis": "0 0 1", "armature": f"{inertia:.9g}"}
        ET.SubElement(body, "joint", {**fixed, **more})
        self.position.append(_si(self.scene.held[link.name], turning))
        now = self.scene.speed(link.name) if how == "set" else 0.0
        self.speed.append(rpm_to_rad_s(now) if turning else now / 1000)
        if motion.follows and how in ("free", "volts"):
            leader = self.robot[motion.follows].motion
            assert leader is not None
            unit = _si(1, turning) / _si(1, leader.kind == "revolute")
            line = (_si(motion.offset, turning), motion.ratio * unit, 0, 0, 0)
            ET.SubElement(
                self.ties, "joint", joint1=link.name, joint2=motion.follows, solref="0.002 1",
                solimp="0.99 0.999 0.001", polycoef=_numbers(line),
            )  # fmt: skip

    def _motor(self, a: Actuator) -> None:
        if a.current_limit_a is None:
            raise MissingDataError(f"the current limit of {a.motor} (pass current_limit_a)", self.robot.name)
        c, per = a.curve, drive_ratio(a, self.robot[a.joint])
        stall, free = c.stall_torque_nm * c.count, rpm_to_rad_s(c.free_speed_rpm)
        push = a.efficiency / per
        cap = c.torque_at(0, a.current_limit_a) * push
        ET.SubElement(
            self.motors, "general", name=a.motor, joint=a.joint, biastype="affine",
            ctrlrange=f"{-NOMINAL_VOLTAGE} {NOMINAL_VOLTAGE}", forcerange=f"{-cap:.9g} {cap:.9g}",
            gainprm=f"{stall / NOMINAL_VOLTAGE * push:.9g}", biasprm=f"0 0 {-stall / free * push / per:.9g}",
        )  # fmt: skip

    # Small pieces of XML ------------------------------------------------------------------------------------

    def _inertia(self, body: ET.Element, m: Mass) -> None:
        i = m.inertia
        full = (i[0, 0], i[1, 1], i[2, 2], i[0, 1], i[0, 2], i[1, 2])
        ET.SubElement(
            body, "inertial", pos=_numbers([v / 1000 for v in m.centre]), mass=f"{m.kg:.9g}",
            fullinertia=_numbers(full),
        )  # fmt: skip

    def _geom(self, body: ET.Element, name: str, shape: Shape, part: str | None) -> None:
        """``part`` is None for a piece. A robot part decides how a contact feels, so it has priority."""
        feel = self.scene.feel
        look: dict[str, str] = {}
        if feel is not None and self.pieces:
            look = contact(feel, self.pieces[0][1].kg, None if part is None else feel.surface(part))
        groups = {"contype": str(PIECE), "conaffinity": str(ROBOT | PIECE)} if part is None else {
            "contype": str(ROBOT), "conaffinity": "0", "priority": "1"}  # fmt: skip
        if isinstance(shape, Hull):
            points = corners(shape) / 1000
            ET.SubElement(self.assets, "mesh", name=name, vertex=_numbers(points.ravel()))
            size, place = {"type": "mesh", "mesh": name}, {}
        else:
            place = _place(shape.frame)
            half = [v / 2000 for v in _sizes(shape)]
            size = {
                "type": {Box: "box", Cylinder: "cylinder", Ball: "sphere"}[type(shape)],
                "size": _numbers(half),
            }
        ET.SubElement(body, "geom", {"name": name, "mass": "0", **size, **place, **groups, **look})


def _sizes(shape: Box | Cylinder | Ball) -> Sequence[float]:
    if isinstance(shape, Box):
        return shape.size
    return (shape.diameter,) if isinstance(shape, Ball) else (shape.diameter, shape.length)


def drive_ratio(a: Actuator, link: Link) -> float:
    """Radians, or metres, that the joint moves for each radian of the motor."""
    assert link.motion is not None
    if link.motion.kind == "revolute":
        return 1 / abs(a.turns)
    if a.diameter is None:
        raise MissingDataError(f"the diameter of what pulls {a.joint}", a.motor)
    return a.diameter / 2000 / abs(a.turns)


def _felt(a: Actuator) -> float:
    """Inertia of the rotor and the drive shafts, as the joint feels it. An unknown rotor counts as 0."""
    turns = abs(a.turns)
    felt = a.inertia_kg_m2 + a.curve.count * (a.rotor_inertia_kg_m2 or 0.0) * turns**2
    return felt if a.diameter is None else felt / (a.diameter / 2000) ** 2


def _si(value: float, turning: bool) -> float:
    return math.radians(value) if turning else value / 1000


def _place(frame: Frame) -> dict[str, str]:
    x, y = frame.x_axis, frame.y_axis
    out = {"pos": _numbers([v / 1000 for v in frame.origin])}
    if not np.allclose(frame.matrix[:3, :3], np.eye(3), atol=1e-12):
        out["xyaxes"] = _numbers([*x, *y])
    return out


def _numbers(values: Sequence[float] | np.ndarray) -> str:
    return " ".join(f"{float(v) + 0.0:.9g}" for v in values)
