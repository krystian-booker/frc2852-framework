"""``frc-cad simulate``: a design as links, joints and motors, and the files that other programs open."""

from __future__ import annotations

import re
from collections.abc import Mapping
from dataclasses import dataclass, field
from pathlib import Path
from typing import TYPE_CHECKING, Any

from frccad.cli.output import Answer
from frccad.design import Design, DesignError
from frccad.values import MissingDataError

if TYPE_CHECKING:
    from frccad.sim.mechanism import Mechanism
    from frccad.sim.run import Run
    from frccad.sim.scene import Scene

NOT_A_PROOF = (
    "Nothing here has been compared with a real robot. Use it to find mistakes and to compare two layouts, "
    "and not to promise a time, a force or a number of game pieces."
)


@dataclass(frozen=True, slots=True)
class Request:
    """What to do with the joints. Speeds are rpm, or mm/s for a slide."""

    pose: str | Mapping[str, float] | None = None
    speeds: Mapping[str, float] = field(default_factory=dict)
    volts: Mapping[str, float] = field(default_factory=dict)
    masses: Mapping[str, float] = field(default_factory=dict)  # kg
    seconds: float | None = None  # None: only write the files


def simulated(design: Design, want: Request, folder: Path) -> Answer:
    """Describe the mechanism, write its files, and run it when ``want.seconds`` is given."""
    from frccad.sim.advantagescope import write_robot

    files = [write_robot(design.assembly, folder, name=re.sub(r"\W+", "_", design.name).strip("_"))]
    try:
        model, scene = _scene(design, want)
    except NotImplementedError as limit:
        text = f"{design.name}: no physics model. {limit}.\nThe folder for AdvantageScope is complete."
        return Answer({"design": design.name, "not_modelled": str(limit)}, text, 3, files)
    from frccad.sim.mjcf import to_mjcf

    try:
        written = to_mjcf(scene)
    except MissingDataError as missing:
        if unweighed := _to_weigh(model, scene):
            raise DesignError(
                "a motor has to move these parts, and nobody has recorded what they weigh. Weigh them, and "
                f"add --mass part=kg for each, or use --speed instead: {', '.join(unweighed)}"
            ) from missing
        raise
    file = folder / f"{design.name}.xml"
    file.write_text(written, "utf-8")
    files.insert(0, file)
    data: dict[str, Any] = {
        "design": design.name, "compared_with_a_real_robot": False, "links": [_link(k) for k in model.links],
        "motors": [
            {"motor": a.motor, "type": a.curve.motor, "turns": a.joint, "ratio": abs(a.turns),
             "current_limit_a": a.current_limit_a} for a in model.actuators
        ],
        "not_known": [*model.unweighed, *model.problems], "left_out": list(model.notes),
        "joints": {j: scene.moves(j) for j in model.moving},
    }  # fmt: skip
    lines = [model.describe(), "", *_joints(model, scene)]
    if want.seconds is not None:
        from frccad.sim.run import simulate

        run = simulate(scene, want.seconds)
        data["run"], text = _result(run)
        lines += ["", *text]
    return Answer(data, "\n".join([*lines, "", NOT_A_PROOF]), files=files)


def _scene(design: Design, want: Request) -> tuple[Mechanism, Scene]:
    """Every joint that nobody asked for stands still."""
    from frccad.sim.mechanism import mechanism
    from frccad.sim.scene import Scene

    model = mechanism(design.assembly, masses=want.masses)
    asked = {*want.speeds, *want.volts}
    still = {a.joint: 0.0 for a in model.actuators if a.joint not in asked and model[a.joint].motion}
    return model, Scene(mechanism=model, pose=want.pose, speeds={**still, **want.speeds}, volts=want.volts)


def _to_weigh(model: Mechanism, scene: Scene) -> list[str]:
    """The parts without a mass that a motor or gravity moves."""
    loose: set[str | None] = set()
    for link in model.links:
        if link.parent in loose or (link.motion and scene.moves(link.name) in ("free", "volts")):
            loose.add(link.name)
    return [row.partition(": ")[0] for k in model.links if k.name in loose for row in k.unweighed]


def _link(link: Any) -> dict[str, Any]:
    return {
        "name": link.name, "parent": link.parent, "parts": len(link.parts),
        "mass_kg": round(link.mass.kg, 4) if link.mass else None, "without_mass": list(link.unweighed),
    }  # fmt: skip


def _joints(model: Mechanism, scene: Scene) -> list[str]:
    """How each joint moves in the MuJoCo file, and how to say otherwise."""
    words = {"set": "turns at a set speed", "volts": "is driven by its motor", "held": "is held still",
             "free": "moves freely"}  # fmt: skip
    if not model.moving:
        return ["Nothing in this design moves."]
    lines = ["In the MuJoCo file:", *(f"  {j} {words[scene.moves(j)]}" for j in model.moving)]
    return [*lines, "  Change that with --speed joint=rpm or --volts joint=12"]


def _result(run: Run) -> tuple[dict[str, Any], list[str]]:
    """Where each joint ended, how fast it was going, and the most current that each motor took."""
    slides = {k.name for k in run.scene.mechanism.links if k.motion and k.motion.kind == "prismatic"}
    data: dict[str, Any] = {"seconds": float(run.times[-1]), "joints": {}, "amps": {}, "notes": run.notes}
    lines = [f"After {run.times[-1]:g} s, with no game piece:"]
    for name, values in run.values.items():
        start, end, rate = float(values[0]), float(values[-1]), float(run.rates[name][-1])
        data["joints"][name] = {"start": start, "end": end, "rate": rate}
        unit = ("mm", "mm/s") if name in slides else ("deg", "rpm")
        lines.append(f"  {name}: from {start:.1f} to {end:.1f} {unit[0]}, now {rate:.1f} {unit[1]}")
    for motor, amps in run.amps.items():
        data["amps"][motor] = float(amps.max())
        lines.append(f"  {motor}: up to {amps.max():.0f} A")
    return data, [*lines, *(f"  note: {n}" for n in run.notes)]
