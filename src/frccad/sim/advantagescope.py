"""The robot as a 3D model for AdvantageScope, with one moving piece for each joint in the design.

    from frccad.sim.advantagescope import write_robot, component_poses

    write_robot(robot, Path("out"), name="Dozer")        # out/Robot_Dozer/config.json, model.glb, model_0.glb
    component_poses(robot, {"deploy": 90})               # what the robot code must publish for that pose

Copy the folder into AdvantageScope's assets folder (App > Show Assets Folder). The folder also holds
``components.txt``, which says which component is which joint, and how the robot code works out its pose.

Rollers are drawn standing still, because only the design's own joints become components. AdvantageScope first
brings each component's joint to the robot's origin with its ``zeroed`` settings, then moves it by the pose
that the robot code publishes. That pose is where the joint is, and how far it has turned from home.
"""

from __future__ import annotations

import json
import math
from collections.abc import Mapping
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from frccad.checks.geometry import end_of
from frccad.core.assembly import Assembly, Joint, Placed
from frccad.core.frames import Frame
from frccad.core.part import LOD, Origin
from frccad.export.glb import write_glb
from frccad.sim.mechanism import as_placed

UPRIGHT = [{"axis": "x", "degrees": 90}]  # glTF has Y up, and AdvantageScope has Z up like WPILib


@dataclass(frozen=True, slots=True)
class ComponentPose:
    """A WPILib ``Pose3d`` in the robot's coordinates: metres, and a rotation as a quaternion."""

    joint: str
    x: float
    y: float
    z: float
    quaternion: tuple[float, float, float, float]  # w, x, y, z


def write_robot(assembly: Assembly, folder: Path, *, name: str, lod: LOD = LOD.MECHANICAL) -> Path:
    """Write ``Robot_<name>`` in a folder and return it. Game pieces drawn in the design are left out."""
    if not name.replace("-", "").replace("_", "").isalnum():
        raise ValueError(f"{name!r} becomes a folder name: use letters, numbers, - and _")
    out = folder / f"Robot_{name}"
    groups, home = _groups(assembly), _joints_at(assembly, assembly.pose())
    write_glb(as_placed(name, groups.pop("")), out / "model.glb", lod=lod)
    components = []
    lines = [
        "AdvantageScope shows these components in this order. Publish one Pose3d for each, in metres, in the",
        "robot's coordinates: where the joint is, and how far it has turned about its axis from home.",
        "",
    ]
    for i, (joint, parts) in enumerate(groups.items()):
        write_glb(as_placed(joint, parts), out / f"model_{i}.glb", lod=lod)
        zeroed = [round(-v / 1000, 6) + 0.0 for v in home[joint].origin]
        components.append({"zeroedRotations": UPRIGHT, "zeroedPosition": zeroed})
        lines.append(f"model_{i}.glb  {_explain(assembly.joints()[joint], joint, home[joint])}")
    config: dict[str, Any] = {
        "name": name, "isFTC": False, "disableSimplification": False, "rotations": UPRIGHT,
        "position": [0, 0, 0], "cameras": [], "components": components,
    }  # fmt: skip
    (out / "config.json").write_text(json.dumps(config, indent=2) + "\n", "utf-8")
    (out / "components.txt").write_text("\n".join(lines) + "\n", "utf-8")
    return out


def component_poses(assembly: Assembly, pose: str | Mapping[str, float] | None = None) -> list[ComponentPose]:
    """What to publish for each component, in order, with the joints at ``pose``."""
    home, now = _joints_at(assembly, assembly.pose()), _joints_at(assembly, assembly.pose(pose))
    out = []
    for joint in _groups(assembly):
        if joint:
            x, y, z = (v / 1000 for v in now[joint].origin)
            out.append(ComponentPose(joint, x, y, z, _quaternion(now[joint] @ home[joint].inverse())))
    return out


def _groups(assembly: Assembly) -> dict[str, list[Placed]]:
    """Parts at the home pose by the last joint that moves them, in the design's order. ``""`` is fixed."""
    out: dict[str, list[Placed]] = {"": [], **{j: [] for j in assembly.joints()}}
    for p in assembly.parts():
        if p.part.origin is not Origin.REFERENCE:
            out[p.moves_with[-1] if p.moves_with else ""].append(p)
    return {j: parts for j, parts in out.items() if parts or not j}


def _joints_at(assembly: Assembly, pose: Mapping[str, float]) -> dict[str, Frame]:
    """Each joint's frame in robot coordinates, moved by the joint itself."""
    frames, out = {p.path: p.frame for p in assembly.parts(pose)}, {}
    for prefix, join in assembly.all_joins():
        if join.joint is not None:
            base, name = end_of(prefix, join.fixed), prefix + join.joint.name
            out[name] = frames[base.path] @ base.frame @ join.joint.motion(pose[name])
    return out


def _explain(joint: Joint, name: str, home: Frame) -> str:
    place = ", ".join(f"{v / 1000:.4f}" for v in home.origin)
    way = ", ".join(f"{v + 0.0:.4g}" for v in home.z_axis)
    if joint.kind == "revolute":
        text = f"{name}: turns about ({way}) at ({place}), {joint.lower:g} to {joint.upper:g} deg"
        text += f", and home is {joint.home:g} deg"
    else:
        text = f"{name}: slides along ({way}) from ({place}), which is home, at {joint.home / 1000:g} m"
        text += f" of its {joint.lower / 1000:g} to {joint.upper / 1000:g} m"
    return f"{text}; it follows {joint.follows} x {joint.ratio:g}" if joint.follows else text


def _quaternion(frame: Frame) -> tuple[float, float, float, float]:
    from scipy.spatial.transform import Rotation

    x, y, z, w = Rotation.from_matrix(frame.matrix[:3, :3]).as_quat()
    sign = math.copysign(1.0, w)
    return float(w * sign), float(x * sign), float(y * sign), float(z * sign)
