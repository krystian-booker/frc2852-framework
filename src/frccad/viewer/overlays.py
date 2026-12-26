"""Extra things the viewer draws: findings, size limits and keep-out zones.

They travel in the GLB beside the parts. Write them with ``write_glb(..., extras=viewer_extras(...))``.
``docs/guides/viewer-and-rendering.md`` documents the stored form.
"""

from __future__ import annotations

from collections.abc import Iterable, Mapping
from dataclasses import dataclass, field
from typing import Any, Literal

from frccad.checks.findings import REGISTRY, Finding, Report, Severity
from frccad.core.assembly import Assembly
from frccad.core.frames import Frame, Vec3
from frccad.core.interfaces import Zone


@dataclass(frozen=True, slots=True)
class Overlay:
    """A see-through box from corner ``low`` to corner ``high``, in mm.

    ``envelope`` is a limit to stay inside, such as the starting size. ``keep_out`` is space that must stay
    empty. The corners are in ``frame``, which is the robot's own unless given. With ``part`` set to a part's
    path, the frame is in that part's coordinates and the box moves with it.
    """

    name: str
    low: Vec3
    high: Vec3
    kind: Literal["envelope", "keep_out"] = "envelope"
    frame: Frame = field(default_factory=Frame.identity)
    part: str | None = None

    def __post_init__(self) -> None:
        if any(a >= b for a, b in zip(self.low, self.high, strict=True)):
            raise ValueError(
                f"overlay {self.name!r}: every value of low must be below the same value of high"
            )

    def to_dict(self) -> dict[str, Any]:
        return {
            "name": self.name, "kind": self.kind, "min": list(self.low), "max": list(self.high),
            "frame": self.frame.matrix[:3, :].ravel().tolist(), "part": self.part,
        }  # fmt: skip


def zones(assembly: Assembly) -> list[Overlay]:
    """A keep-out overlay for every :class:`Zone` interface that a part declares."""
    return [
        Overlay(i.spec.why, (-x / 2, -y / 2, 0), (x / 2, y / 2, z), "keep_out", i.frame, p.path)
        for p in assembly.parts()
        for i in p.part.interfaces().values()
        if isinstance(i.spec, Zone)
        for x, y, z in [i.spec.size]
    ]


def viewer_extras(
    findings: Report | Iterable[Finding] | None = None,
    overlays: Iterable[Overlay] = (),
    *,
    settings: Mapping[str, str] | None = None,
    design: str = "",
) -> dict[str, Any]:
    """The ``extras`` argument for :func:`frccad.export.glb.write_glb`.

    Pass the whole :class:`Report`, so that the page can say which checks ran. Without ``findings`` the page
    says that the design was not checked. ``settings`` are the parameters that somebody changed. ``design`` is
    what somebody typed to get it, because two designs can hold an assembly of one name.
    """
    out: dict[str, Any] = {"overlays": [o.to_dict() for o in overlays]}
    if settings is not None:
        out["settings"] = dict(settings)
    if design:
        out["design"] = design
    if findings is None:
        return out
    if isinstance(findings, Report):
        ran = {r.id: r.examined for r in findings.results}
        out["checks"] = {"ran": ran, "not_run": sorted(set(REGISTRY) - set(ran))}
        findings = [f for f in findings.findings() if f.severity is not Severity.INFO]
    out["findings"] = [
        {
            "severity": f.severity.value, "message": f.message, "parts": list(f.parts), "fix": f.fix,
            "at": f.at, "pose": f.pose, "check": f.check,
        }
        for f in findings
    ]  # fmt: skip
    return out
