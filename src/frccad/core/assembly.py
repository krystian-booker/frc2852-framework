"""Assemblies: parts joined by their interfaces.

The rules are few:

* ``add`` puts a part, or another assembly, into the tree and returns a :class:`Node`.
* ``mount`` joins two faces. ``on_shaft`` joins a bore and a shaft. The first join made for a node
  *places* it. Every later join on an already placed node is a *claim*, which validation checks. That is
  how a second bearing, or a belt loop, gets verified instead of being quietly forced into place.
* A join may carry a :class:`Joint`, which lets the node turn or slide between limits.
* Nothing here builds geometry, so placing and moving an assembly is fast.
"""

from __future__ import annotations

import math
from collections.abc import Iterator, Mapping
from dataclasses import dataclass, field, replace
from typing import Any, Literal

from frccad.core.frames import Frame
from frccad.core.interfaces import Bore, Fit, Interface, Shaft, check_fit
from frccad.core.part import Part

JointKind = Literal["revolute", "prismatic"]
Contact = Literal["touch", "press", "thread", "mesh", "compress", "clear"]
HOME = "home"  # the pose with every joint at its own home


class AssemblyError(ValueError):
    """The assembly was described in a way that cannot be built."""


@dataclass(frozen=True, slots=True)
class Joint:
    """A powered or free motion about, or along, the Z axis of the interface that is joined *to*.

    ``lower`` and ``upper`` are degrees for revolute joints and millimetres for prismatic ones.
    ``follows`` ties this joint to another: value = ratio x other + offset. Cascade elevator stages and
    geared arms use it. Give the followed joint's name relative to the same assembly.
    """

    name: str
    kind: JointKind
    lower: float
    upper: float
    home: float = 0.0
    follows: str | None = None
    ratio: float = 1.0
    offset: float = 0.0

    def __post_init__(self) -> None:
        if not all(math.isfinite(v) for v in (self.lower, self.upper, self.home)):
            raise AssemblyError(
                f"joint {self.name}: give finite limits and home, not {self.lower:g} to {self.upper:g} and "
                f"{self.home:g}. For a shaft that keeps turning, write 0, 360"
            )
        if self.lower > self.upper:
            raise AssemblyError(
                f"joint {self.name}: lower limit {self.lower} is above upper limit {self.upper}"
            )

    @property
    def unit(self) -> str:
        return "deg" if self.kind == "revolute" else "mm"

    def motion(self, value: float) -> Frame:
        return Frame.rotation("+Z", value) if self.kind == "revolute" else Frame.at(z=value)

    def curve(self) -> list[tuple[float, float]] | None:
        """(value, real degrees or mm) in small steps, when :meth:`motion` is not simply the value.

        A joint that follows through a formula, such as the rocker of a four-bar linkage, overrides both. The
        viewer cannot call Python, so it reads this table.
        """
        return None


@dataclass(frozen=True, slots=True)
class Ref:
    """One interface of one node, optionally moved along its own axes.

    ``tube["top"].shifted(x=inch(5))`` is the point five inches along the top face.
    """

    node: Node
    name: str
    local: Frame = field(default_factory=Frame.identity)

    @property
    def interface(self) -> Interface:
        return self.node.item.interface(self.name)

    @property
    def frame(self) -> Frame:
        """The interface in its node's coordinates."""
        return self.interface.frame @ self.local

    def shifted(self, x: float = 0, y: float = 0, z: float = 0) -> Ref:
        return replace(self, local=self.local.shifted(x, y, z))

    def turned(self, degrees: float) -> Ref:
        return replace(self, local=self.local.turned(degrees))

    def __str__(self) -> str:
        return f"{self.node.name}[{self.name}]"


@dataclass(frozen=True, slots=True)
class Join:
    """A relationship between two interfaces. ``places`` is False for a claim that is only checked."""

    moving: Ref
    fixed: Ref
    link: Frame  # moving interface's frame, as seen from the fixed interface, with the joint at zero
    style: Literal["face", "axis"]
    places: bool
    joint: Joint | None = None
    contact: Contact = "touch"
    note: str = ""

    def fit(self) -> Fit:
        return check_fit(self.moving.interface, self.fixed.interface)


@dataclass(eq=False, slots=True)
class Node:
    """A part or subassembly in its place in the tree."""

    name: str
    item: Part | Assembly
    parent: Assembly
    fixed_at: Frame | None = None
    placed_by: Join | None = None
    tags: frozenset[str] = frozenset()

    def __getitem__(self, interface: str) -> Ref:
        self.item.interface(interface)  # fail here, with the list of real names, not later
        return Ref(self, interface)

    @property
    def is_placed(self) -> bool:
        return self.fixed_at is not None or self.placed_by is not None

    def __repr__(self) -> str:
        return f"Node({self.name!r}, {type(self.item).__name__})"


@dataclass(frozen=True, slots=True)
class Placed:
    """One part instance in world coordinates, at one pose."""

    path: str  # "intake/roller/shaft"
    part: Part
    frame: Frame
    node: Node
    moves_with: tuple[str, ...]  # joints between this part and the root; equal tuples move as one body
    tags: frozenset[str]


@dataclass(frozen=True, slots=True)
class Note:
    """Something a person must know, and the assemblies that say it: ``"fl/drive"``, or ``""`` for the top."""

    text: str
    said_by: tuple[str, ...]

    def __str__(self) -> str:
        if "" in self.said_by:
            return self.text
        more = len(self.said_by) - 3
        return ", ".join(self.said_by[:3]) + (f" and {more} more" if more > 0 else "") + f": {self.text}"


class Assembly:
    """A named group of parts and other assemblies.

    ``notes`` is for what the person who builds it must know and no check can say. :meth:`all_notes` collects
    those of the assemblies inside, so there is no need to copy them.
    """

    def __init__(self, name: str) -> None:
        self.name = name
        self.nodes: dict[str, Node] = {}
        self.joins: list[Join] = []
        self.exposed: dict[str, Ref] = {}
        self.configurations: dict[str, dict[str, float]] = {}
        self.notes: list[str] = []
        self.duties: list[Any] = []  # how it is loaded and used; see frccad.calc.shafts.declare

    # Building ---------------------------------------------------------------------------------------

    def add(
        self,
        item: Part | Assembly,
        name: str | None = None,
        *,
        at: Frame | None = None,
        tags: set[str] | None = None,
    ) -> Node:
        """Put a part or subassembly in the tree. ``at`` fixes it directly; otherwise join it to something."""
        if item is self:
            raise AssemblyError(f"{self.name} cannot contain itself")
        base = name or (item.name or type(item).__name__).lower().replace(" ", "_").replace("/", "-")
        if "/" in base:
            raise AssemblyError(f"node name {base!r} may not contain '/'; it separates levels in a path")
        if name is not None and name in self.nodes:
            raise AssemblyError(f"{self.name} already has a node named {name!r}")
        unique, n = base, 2
        while unique in self.nodes:
            unique, n = f"{base}_{n}", n + 1
        node = Node(unique, item, self, fixed_at=at, tags=frozenset(tags or ()))
        self.nodes[unique] = node
        return node

    def mount(
        self,
        moving: Ref,
        onto: Ref,
        *,
        gap: float = 0.0,
        turn: float = 0.0,
        joint: Joint | None = None,
        contact: Contact = "touch",
        note: str = "",
    ) -> Join:
        """Put one face against another, their Z axes opposed. ``turn`` spins the moving part."""
        link = Frame.at(z=gap).turned(turn).flipped()
        return self._join(moving, onto, link, "face", joint, contact, note)

    def on_shaft(
        self,
        moving: Ref,
        along: Ref,
        *,
        at: float = 0.0,
        turn: float = 0.0,
        flip: bool = False,
        joint: Joint | None = None,
        contact: Contact = "touch",
        note: str = "",
    ) -> Join:
        """Put two axial interfaces on one line: a bearing on a shaft, or a shaft in a bearing.

        ``at`` is the distance along the fixed interface's Z axis. ``flip`` turns the moving part end for
        end. A hex shaft turns with the inner ring of its bearing, so a ``joint`` belongs between the shaft
        and its first bearing, and not between the shaft and a hub.
        """
        if not (moving.interface.is_axial and along.interface.is_axial):
            raise AssemblyError(f"{moving} and {along} must both be shafts or bores; use mount() for faces")
        link = Frame.at(z=at).turned(turn)
        return self._join(moving, along, link.flipped() if flip else link, "axis", joint, contact, note)

    def _join(
        self, moving: Ref, fixed: Ref, link: Frame, style, joint: Joint | None, contact: Contact, note: str
    ) -> Join:
        for ref in (moving, fixed):
            if ref.node.parent is not self:
                raise AssemblyError(
                    f"{ref} belongs to {ref.node.parent.name}, not {self.name}; "
                    f"expose() the interface on {ref.node.parent.name} and join that"
                )
        if moving.node is fixed.node:
            raise AssemblyError(f"cannot join {moving} to itself")
        places = not moving.node.is_placed
        if not places and joint is not None:
            raise AssemblyError(
                f"{moving.node.name} is already placed, so a second joint {joint.name!r} cannot move it"
            )
        if joint is not None and joint.name in {j.name for j in self._own_joints()}:
            raise AssemblyError(f"{self.name} already has a joint named {joint.name!r}")
        if places and (inner := self._moved_by(moving)):
            raise AssemblyError(
                f"{moving} is moved by {moving.node.name}'s own joint {', '.join(inner)}, so it cannot place "
                f"{moving.node.name}. Place it by a side that stays still, and join the moving side later"
            )
        join = Join(moving, fixed, link, style, places, joint, contact, note)
        if places:
            self._refuse_loop(moving.node, fixed.node)
            moving.node.placed_by = join
        self.joins.append(join)
        return join

    def _moved_by(self, ref: Ref) -> tuple[str, ...]:
        """The joints inside a subassembly that move one of its exposed interfaces."""
        item = ref.node.item
        if not isinstance(item, Assembly) or not item.joints():
            return ()
        return self._ref_frame(ref, {f"{ref.node.name}/{n}": v for n, v in item.pose().items()}, "")[1]

    def _refuse_loop(self, moving: Node, fixed: Node) -> None:
        current: Node | None = fixed
        while current is not None:
            if current is moving:
                raise AssemblyError(f"{moving.name} would be placed by a chain that depends on itself")
            current = current.placed_by.fixed.node if current.placed_by else None

    def expose(self, name: str, ref: Ref) -> None:
        """Offer an inner interface to whoever uses this assembly."""
        if ref.node.parent is not self:
            raise AssemblyError(f"{ref} is not directly inside {self.name}")
        self.exposed[name] = ref

    def configure(self, name: str, **joints: float) -> None:
        """Name a pose, such as ``configure("deployed", pivot=95)``. Use a dict for nested joint paths."""
        if name == HOME:
            raise AssemblyError(
                '"home" is every joint at its own home; set Joint(home=...), or use another name'
            )
        self.configurations[name] = dict(joints)

    # Reading ----------------------------------------------------------------------------------------

    def interface(self, name: str) -> Interface:
        """An exposed interface, in this assembly's coordinates with all joints at home."""
        if name not in self.exposed:
            known = ", ".join(sorted(self.exposed)) or "none"
            raise KeyError(f"{self.name} exposes no interface {name!r}; it has: {known}")
        ref = self.exposed[name]
        return Interface(name, self.locate(ref.node) @ ref.frame, ref.interface.spec, ref.interface.note)

    def _own_joints(self) -> Iterator[Joint]:
        return (j.joint for j in self.joins if j.joint is not None)

    def joints(self, prefix: str = "") -> dict[str, Joint]:
        """Every joint in the tree by path, such as ``"intake/pivot"``."""
        out = {prefix + j.name: j for j in self._own_joints()}
        for node in self.nodes.values():
            if isinstance(node.item, Assembly):
                out |= node.item.joints(f"{prefix}{node.name}/")
        return out

    def pose(self, values: str | Mapping[str, float] | None = None) -> dict[str, float]:
        """The value of every joint for ``"home"``, a named configuration, or a partial set of values."""
        if values == HOME:
            values = None
        if isinstance(values, str):
            if values not in self.configurations:
                known = ", ".join([HOME, *self.configurations])
                raise KeyError(f"no configuration {values!r}; known: {known}")
            values = self.configurations[values]
        given = dict(values or {})
        joints = self.joints()
        if unknown := set(given) - set(joints):
            raise KeyError(
                f"no joint named {', '.join(sorted(unknown))}; known: {', '.join(joints) or 'none'}"
            )
        out: dict[str, float] = {}

        def resolve(path: str, seen: tuple[str, ...] = ()) -> float:
            if path in out:
                return out[path]
            if path in seen:
                raise AssemblyError(f"joints follow each other in a circle: {' -> '.join((*seen, path))}")
            joint = joints[path]
            if joint.follows is None:
                out[path] = given.get(path, joint.home)
            else:
                leader = path[: len(path) - len(joint.name)] + joint.follows
                if leader not in joints:
                    raise AssemblyError(f"joint {path} follows {leader}, which does not exist")
                out[path] = joint.ratio * resolve(leader, (*seen, path)) + joint.offset
                if abs(given.get(path, out[path]) - out[path]) > 1e-6:
                    raise AssemblyError(
                        f"joint {path} follows {joint.follows}, so it cannot be set directly. "
                        f"It is at {out[path]:g} there, not {given[path]:g}"
                    )
            return out[path]

        for path in joints:
            resolve(path)
        return out

    def beyond_limits(self, values: str | Mapping[str, float] | None = None) -> list[str]:
        """What to say about each joint that this pose puts outside its limits."""
        joints, pose = self.joints(), self.pose(values)
        return [
            f"{name} is at {pose[name]:g} {j.unit}, but its limits are {j.lower:g} to {j.upper:g} {j.unit}"
            for name, j in joints.items()
            if not j.lower - 1e-6 <= pose[name] <= j.upper + 1e-6
        ]

    def locate(self, node: Node, pose: Mapping[str, float] | None = None, prefix: str = "") -> Frame:
        """Where a direct child sits in this assembly's coordinates."""
        values = self.pose() if pose is None else pose
        return self._locate(node, values, prefix, {})[0]

    def _locate(
        self,
        node: Node,
        pose: Mapping[str, float],
        prefix: str,
        done: dict[str, tuple[Frame, tuple[str, ...]]],
    ) -> tuple[Frame, tuple[str, ...]]:
        if node.name in done:
            return done[node.name]
        if node.fixed_at is not None:
            result = (node.fixed_at, ())
        elif node.placed_by is None:
            raise AssemblyError(
                f"{self.name}/{node.name} is not placed; give add(at=...) or join it to another part"
            )
        else:
            join = node.placed_by
            base, moves = self._locate(join.fixed.node, pose, prefix, done)
            fixed, inner = self._ref_frame(join.fixed, pose, prefix)
            frame, moves = base @ fixed, moves + inner
            if join.joint is not None:
                path = prefix + join.joint.name
                frame, moves = frame @ join.joint.motion(pose[path]), (*moves, path)
            moving, inner = self._ref_frame(join.moving, pose, prefix)
            result = (frame @ join.link @ moving.inverse(), moves + inner)
        done[node.name] = result
        return result

    def _ref_frame(self, ref: Ref, pose: Mapping[str, float], prefix: str) -> tuple[Frame, tuple[str, ...]]:
        """A ref in its node's coordinates, plus the joints inside that node which move it."""
        item = ref.node.item
        if not isinstance(item, Assembly):
            return ref.frame, ()
        inner = item.exposed[ref.name]
        deeper = f"{prefix}{ref.node.name}/"
        node_frame, moves = item._locate(inner.node, pose, deeper, {})
        inner_frame, more = item._ref_frame(inner, pose, deeper)
        return node_frame @ inner_frame @ ref.local, moves + more

    def parts(self, pose: str | Mapping[str, float] | None = None, at: Frame | None = None) -> list[Placed]:
        """Every part instance in world coordinates."""
        return list(self._walk(self.pose(pose), at or Frame.identity(), "", (), frozenset()))

    def _walk(
        self,
        pose: Mapping[str, float],
        base: Frame,
        prefix: str,
        moves: tuple[str, ...],
        tags: frozenset[str],
    ) -> Iterator[Placed]:
        done: dict[str, tuple[Frame, tuple[str, ...]]] = {}
        for node in self.nodes.values():
            local, own = self._locate(node, pose, prefix, done)
            frame, chain, labels = base @ local, moves + own, tags | node.tags
            if isinstance(node.item, Assembly):
                yield from node.item._walk(pose, frame, f"{prefix}{node.name}/", chain, labels)
            else:
                yield Placed(prefix + node.name, node.item, frame, node, chain, labels)

    def find(self, path: str) -> Node:
        """The node at a path such as ``"intake/roller/shaft"``."""
        head, _, rest = path.partition("/")
        if head not in self.nodes:
            raise KeyError(f"{self.name} has no node {head!r}; it has: {', '.join(self.nodes)}")
        node = self.nodes[head]
        if not rest:
            return node
        if not isinstance(node.item, Assembly):
            raise KeyError(f"{head} is a part, so {path!r} does not exist")
        return node.item.find(rest)

    def all_joins(self, prefix: str = "") -> Iterator[tuple[str, Join]]:
        """Every join in the tree, with the path of the assembly that owns it."""
        for join in self.joins:
            yield prefix, join
        for node in self.nodes.values():
            if isinstance(node.item, Assembly):
                yield from node.item.all_joins(f"{prefix}{node.name}/")

    def describe(self) -> str:
        """What someone who builds on this has to know, for generators that can tell. Otherwise nothing."""
        return ""

    def all_notes(self) -> list[Note]:
        """The notes of this assembly and of every one inside it. Equal ones are listed once."""
        said: dict[str, list[str]] = {}
        for path, text in self._notes():
            if path not in said.setdefault(text, []):
                said[text].append(path)
        return [Note(text, tuple(paths)) for text, paths in said.items()]

    def _notes(self, path: str = "") -> Iterator[tuple[str, str]]:
        yield from ((path, text) for text in self.notes)
        for node in self.nodes.values():
            if isinstance(node.item, Assembly):
                yield from node.item._notes(f"{path}/{node.name}".lstrip("/"))

    def claim_error(
        self, join: Join, pose: Mapping[str, float] | None = None, prefix: str = ""
    ) -> tuple[float, float]:
        """How far a join is from being true: (distance in mm, angle in degrees).

        Face joins compare position on the face and whether the faces are parallel. Axis joins compare
        only the line, because parts may sit anywhere along a shaft. A join that placed its part is exact.
        """
        values = self.pose() if pose is None else pose
        done: dict[str, tuple[Frame, tuple[str, ...]]] = {}

        def world(ref: Ref) -> Frame:
            return self._locate(ref.node, values, prefix, done)[0] @ self._ref_frame(ref, values, prefix)[0]

        moving, fixed = world(join.moving), world(join.fixed)
        if join.joint is not None:
            fixed = fixed @ join.joint.motion(values[prefix + join.joint.name])
        target = fixed @ join.link
        if join.style == "axis":
            return target.axis_offset(moving)
        _, tilt = target.axis_offset(moving)
        facing = sum(a * b for a, b in zip(target.z_axis, moving.z_axis, strict=True))
        return target.distance_to(moving), tilt if facing > 0 else 180 - tilt

    def axial_overlap(self, join: Join) -> float | None:
        """Length of shaft actually inside the bore, or None when the join is not a shaft in a bore."""
        pair = {type(r.interface.spec): r for r in (join.moving, join.fixed)}
        if set(pair) != {Shaft, Bore}:
            return None
        frames = {t: self.locate(r.node) @ r.frame for t, r in pair.items()}
        shaft, bore = pair[Shaft].interface.spec, pair[Bore].interface.spec
        assert isinstance(shaft, Shaft)
        assert isinstance(bore, Bore)
        local = frames[Shaft].inverse() @ frames[Bore]
        start = local.origin[2]
        end = start + math.copysign(bore.length, local.z_axis[2])
        return max(0.0, min(shaft.length, max(start, end)) - max(0.0, min(start, end)))
