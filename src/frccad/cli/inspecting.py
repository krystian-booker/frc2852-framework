"""What ``frc-cad inspect`` says about a whole design, one part, or two parts."""

from __future__ import annotations

import difflib
from collections import Counter
from collections.abc import Iterable, Mapping
from dataclasses import fields
from typing import Any

from frccad.checks.context import Context
from frccad.checks.geometry import counted, model_of
from frccad.cli.output import Answer, note_data, note_lines, table
from frccad.core.assembly import HOME, Assembly, Placed
from frccad.core.features import DrilledHole, MadePart, made
from frccad.core.interfaces import Interface
from frccad.core.part import LOD, Mirrored, Origin, Part
from frccad.design import Design, DesignError
from frccad.units import format_length
from frccad.values import MissingDataError

At = str | Mapping[str, float] | None  # a configuration, joint values, or home


def _round(values: Iterable[float], places: int = 3) -> list[float]:
    return [round(float(v), places) + 0.0 for v in values]


def part_summary(p: Placed) -> dict[str, Any]:
    mass = p.part.mass_properties().mass
    return {
        "path": p.path, "description": p.part.description, "type": type(p.part).__name__,
        "origin": p.part.origin.value, "catalog_id": p.part.catalog_id,
        "position_mm": _round(p.frame.origin),
        "mass_kg": None if mass.value is None else round(mass.value, 5),
        "shape": p.part.representation(LOD.MECHANICAL).value, "moves_with": list(p.moves_with),
        "tags": sorted(p.tags), "key": p.part.key,
    }  # fmt: skip


def whole(design: Design, pose: At = None) -> Answer:
    """Every part, every joint, and what can be joined from outside."""
    a = design.assembly
    parts = a.parts(pose)
    joints = {
        name: {"kind": j.kind, "lower": j.lower, "upper": j.upper, "home": j.home, "follows": j.follows}
        for name, j in a.joints().items()
    }
    rows = [part_summary(p) for p in parts]
    known = [r["mass_kg"] for r in rows if r["mass_kg"] is not None]
    data = {
        "design": a.name, "parts": rows, "joints": joints, "configurations": a.configurations,
        "exposed": sorted(a.exposed), "notes": note_data(a), "mass_kg_known": round(sum(known), 3),
        "parts_without_mass": len(rows) - len(known),
    }  # fmt: skip
    inside = {n: node.item for n, node in a.nodes.items() if isinstance(node.item, Assembly)}
    about = {path: text for path, sub in {"": a, **inside}.items() if (text := sub.describe())}
    data["how_to_build_on_it"] = about
    kinds = Counter(p.part.origin.value for p in parts)
    lines = [f"{a.name}: {counted(len(parts), 'part')} ({', '.join(f'{n} {k}' for k, n in kinds.items())})"]
    lines += [_tree(a)]
    if joints:
        unit = {"revolute": "deg", "prismatic": "mm"}
        lines.append("\nJoints")
        lines += [
            f"  {name}: {j['kind']}, {j['lower']:g} to {j['upper']:g} {unit.get(j['kind'], '')}, "
            f"home {j['home']:g}" + (f", follows {j['follows']}" if j["follows"] else "")
            for name, j in joints.items()
        ]
    if a.configurations:
        lines.append(f"\nPoses: {', '.join([HOME, *a.configurations])}")
    if a.exposed:
        lines.append(f"\nInterfaces to join from outside: {', '.join(sorted(a.exposed))}")
    lines += [f"\n{path or a.name}: how to build on it\n{text}" for path, text in about.items()]
    unknown = data["parts_without_mass"]
    lines.append(
        f"\nKnown mass {data['mass_kg_known']:g} kg"
        + (f"; the mass of {counted(unknown, 'part')} is not known" if unknown else "")
    )
    lines += note_lines(a)
    return Answer(data, "\n".join(lines))


def _tree(a: Assembly, indent: str = "  ") -> str:
    """The parts, with runs of the same part in one assembly on one line."""
    lines: list[str] = []
    alike: dict[tuple[str, str], list[str]] = {}
    for name, node in a.nodes.items():
        if isinstance(node.item, Assembly):
            lines.append(f"{indent}{name}/")
            lines.append(_tree(node.item, indent + "  "))
        else:
            alike.setdefault((node.item.description, node.item.origin.value), []).append(name)
    for (what, origin), names in alike.items():
        shown = names[0] if len(names) == 1 else f"{names[0]} and {len(names) - 1} more"
        lines.append(f"{indent}{shown}: {what} ({origin})")
    return "\n".join(line for line in lines if line)


def _find(design: Design, path: str, pose: At) -> Placed:
    parts = design.assembly.parts(pose)
    exact = [p for p in parts if p.path == path]
    if exact:
        return exact[0]
    near = [p.path for p in parts if path in p.path]
    if len(near) == 1:
        return next(p for p in parts if p.path == near[0])
    if not near:
        last = {p.path: p.path.rpartition("/")[2] for p in parts}
        words = set(path.lower().replace("-", "_").split("_"))
        near = [full for full, name in last.items() if words == set(name.lower().split("_"))]
        near = near or difflib.get_close_matches(path, list(last), n=5, cutoff=0.5)
    hint = f"; did you mean {', '.join(near[:8])}?" if near else ". Run inspect without a part to list them"
    raise DesignError(f"no part at {path!r} in {design.name}{hint}")


def one_part(design: Design, path: str, pose: At = None) -> Answer:
    """Everything about one part: parameters, interfaces in robot coordinates, holes, and its joins."""
    p = _find(design, path, pose)
    part, whose = _as_made(p.part)
    low, high = p.part.bounds()
    interfaces = {n: _interface(p, i) for n, i in p.part.interfaces().items()}
    joins = []
    for prefix, join in design.assembly.all_joins():
        ends = [f"{prefix}{ref.node.name}" for ref in (join.moving, join.fixed)]
        if any(e == p.path or p.path.startswith(e + "/") for e in ends):
            fit = join.fit()
            joins.append({"join": str(join.moving) + " -> " + str(join.fixed), "contact": join.contact,
                          "fits": fit.ok, "reason": fit.reason, "note": join.note})  # fmt: skip
    holes, holes_text = _holes(part, whose)
    data = {
        **part_summary(p), "parameters": _parameters(part), "parameters_note": whose,
        "mirrored": isinstance(p.part, Mirrored),
        "size_mm": _round(b - a for a, b in zip(low, high, strict=True)), "interfaces": interfaces,
        "holes": holes, "holes_note": holes_text if holes is None else "", "joins": joins,
        "guesses": list(getattr(part, "guesses", list)()),
    }  # fmt: skip
    lines = [
        f"{p.path}: {p.part.description} ({data['origin']}, {data['shape']})",
        f"  at {data['position_mm']} mm, size {data['size_mm']} mm"
        + (f", {data['mass_kg']:g} kg" if data["mass_kg"] is not None else ", mass unknown"),
        "\nParameters" + (f" ({whose})" if whose else ""),
        *(f"  {k} = {v}" for k, v in data["parameters"].items()),
        "\nInterfaces (robot coordinates)",
        table([(f"  {n}", i["kind"], i["at"], "runs" if i["axial"] else "faces", i["direction"], i["detail"])
               for n, i in interfaces.items()]),
    ]  # fmt: skip
    lines += ["\n" + holes_text] if holes_text else []
    if joins:
        lines += ["\nJoins", *(f"  {j['join']} ({j['contact']}): {j['reason']}" for j in joins)]
    lines += [f"Estimated: {g}" for g in data["guesses"]]
    return Answer(data, "\n".join(lines))


def _as_made(part: Part) -> tuple[Part, str]:
    """The part that has the numbers to print, and what to say when they are those of the other hand."""
    try:
        if (own := made(part)) is not None:
            return own, ""
    except MissingDataError as missing:
        assert isinstance(part, Mirrored)
        return part.base, f"of the other hand, because this is unknown: {missing}"
    if isinstance(part, Mirrored):
        return part.base, "of the other hand; this is its mirror image"
    return part, ""


def _parameters(part: Part) -> dict[str, Any]:
    out = {}
    for f in fields(part):  # type: ignore[arg-type]
        value = getattr(part, f.name)
        if f.name != "holes" and value not in (None, "", (), []):
            out[f.name] = value if isinstance(value, (int, float, str, bool)) else str(value)
    return out


def _interface(p: Placed, i: Interface) -> dict[str, Any]:
    world = p.frame @ i.frame
    text = str(i.spec)
    return {
        "kind": type(i.spec).__name__, "at": _round(world.origin), "direction": _round(world.z_axis),
        "axial": i.is_axial, "detail": text[text.index("(") + 1 : -1][:110], "note": i.note,
    }  # fmt: skip


def _holes(part: Part, whose: str) -> tuple[list[dict[str, Any]] | None, str]:
    """The holes as data and as text, measured as on the job card. None when their places are not known."""
    if not isinstance(part, MadePart) or not part.holes:
        return [], ""
    if whose:
        return None, f"Holes: NOT KNOWN. What is recorded is {whose}"
    if part.origin is Origin.PRINTED:  # nobody marks these out, so there is no job card to agree with
        printed = [_hole(h) for h in part.holes]
        rows = [tuple(h.values()) for h in printed]
        return printed, "Holes, printed. X and Y are the place on the face\n" + table(rows, tuple(printed[0]))
    from frccad.fab.drawings import hole_cells
    from frccad.fab.shop import datum, hole_table

    try:
        flat = part.as_cut()
        found = hole_table(flat)
    except MissingDataError as problem:
        return None, f"Holes: NOT KNOWN. {problem}"
    ends = {r.face: datum(flat, r.face).end for r in found}
    data = [
        {
            "hole": r.tag, "from_end_mm": _mm(r.from_end), "end": ends[r.face],
            "from_side_mm": _mm(r.from_edge), "side": r.edge, **_hole(r.hole),
        }
        for r in found
    ]  # fmt: skip
    about = "" if flat is part else ", on the flat sheet before it is bent"
    lines = [f"Holes, measured as on the job card{about}. X and Y are the place on the face, in mm"]
    for end in dict.fromkeys(ends.values()):
        some = [r for r in found if ends[r.face] == end]
        heads, body, _ = hole_cells(some, end)
        places = [f"{_mm(r.hole.x):g}, {_mm(r.hole.y):g}" for r in some]
        lines.append(table([(*b, at) for b, at in zip(body, places, strict=True)], (*heads, "X, Y")))
    return data, "\n".join(lines)


def _hole(h: DrilledHole) -> dict[str, Any]:
    return {
        "face": h.face, "x_mm": _mm(h.x), "y_mm": _mm(h.y), "diameter_mm": _mm(h.hole.diameter),
        "for": h.hole.thread or h.hole.for_fastener or "", "through": h.through, "reason": h.reason,
    }  # fmt: skip


def _mm(value: float) -> float:
    return round(value, 3) + 0.0


def between(design: Design, first: str, second: str, pose: At = None) -> Answer:
    """The gap between the surfaces of two parts, and the offset between their origins."""
    a, b = _find(design, first, pose), _find(design, second, pose)
    model = model_of(Context(design.assembly))
    for p in (a, b):
        if not model.usable(p.part):
            raise DesignError(f"{p.path} has no solid geometry to measure")
    gap = round(float(model.distance(a, b)), 3)
    offset = _round(y - x for x, y in zip(a.frame.origin, b.frame.origin, strict=True))
    data = {"a": a.path, "b": b.path, "gap_mm": gap, "origin_offset_mm": offset, "pose": pose or "home"}
    words = f"{format_length(gap)} apart" if gap > 0 else "touching or overlapping"
    return Answer(data, f"{a.path} and {b.path} are {words}\n  origin to origin: {offset} mm")
