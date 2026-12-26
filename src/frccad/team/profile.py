"""The team profile: what the team can make, and which hardware it may use."""

from __future__ import annotations

from enum import StrEnum
from functools import cache
from pathlib import Path
from typing import Literal

import yaml
from pydantic import BaseModel, ConfigDict, Field, model_validator

from frccad.core.features import Process
from frccad.units import inch


class Strict(BaseModel):
    model_config = ConfigDict(extra="forbid", frozen=True)


class Ability(Strict):
    can: Literal["yes", "limited", "no"]
    note: str = ""


class Assumed(Strict):
    """A number the team may not have confirmed yet."""

    value: float
    confirmed: bool = False
    note: str = ""


class TubeStock(Strict):
    width_in: float
    height_in: float
    wall_in: float
    material: str
    length_in: float
    confirmed: bool = False
    note: str = ""


class ShaftStock(Strict):
    across_flats_in: float
    material: str
    length_in: float
    confirmed: bool = False
    note: str = ""


class RoundStock(Strict):
    """A round bar, or a round tube when it has a bore. The lathe can turn a bar down to any smaller size."""

    diameter_in: float
    material: str
    length_in: float
    bore_in: float | None = None
    confirmed: bool = False
    note: str = ""


class SheetStock(Strict):
    thickness_in: float
    confirmed: bool = False
    note: str = ""


class Stock(Strict):
    tube: list[TubeStock]
    hex_shaft: list[ShaftStock]
    aluminum_sheet: list[SheetStock]
    polycarbonate: list[SheetStock]
    round: list[RoundStock] | None = None  # None: nobody has said. An empty list: the team has none


class Printer(Strict):
    name: str
    build_mm: tuple[float, float, float]
    materials: list[str]
    nozzle_mm: float = 0.4
    clearance_slip_mm: float
    clearance_press_mm: float
    confirmed: bool = False
    note: str = ""


class Fasteners(Strict):
    primary_thread: str
    allowed: list[str]


class AllowList(Strict):
    allowed: list[str]


class Drivetrain(Strict):
    module: str


class Suppliers(Strict):
    preferred: list[str]
    ship_to: str


class Accuracy(StrEnum):
    HAND = "hand_layout"
    GUIDE = "printed_guide"
    SAW = "saw_length"
    LATHE = "lathe"


class TeamProfile(Strict):
    team: int
    revision: int = Field(ge=1)
    processes: dict[Process, Ability]
    accuracy: dict[Accuracy, Assumed]
    stock: Stock
    limits: dict[str, Assumed]
    printers: list[Printer] = Field(min_length=1)
    fasteners: Fasteners
    motors: AllowList
    controllers: AllowList
    drivetrain: Drivetrain
    suppliers: Suppliers

    @model_validator(mode="after")
    def _complete(self) -> TeamProfile:
        if missing := set(Process) - set(self.processes):
            raise ValueError(f"say whether the team can do: {', '.join(sorted(missing))}")
        if self.fasteners.primary_thread not in self.fasteners.allowed:
            raise ValueError("the primary thread must also be in the allowed list")
        return self

    def can(self, process: Process) -> Ability:
        return self.processes[process]

    def tube_stock(self, width: float, height: float, wall: float, tol: float = 0.05) -> TubeStock | None:
        """The rack tube with this section, in either orientation, or None."""
        for t in self.stock.tube:
            wanted = (*sorted((width, height)), wall)
            offered = (*sorted((inch(t.width_in), inch(t.height_in))), inch(t.wall_in))
            if all(abs(a - b) <= tol for a, b in zip(wanted, offered, strict=True)):
                return t
        return None

    def round_stock(self, diameter: float, bore: float | None, tol: float = 0.05) -> RoundStock | None:
        """The rack tube with this section, or the thinnest bar that this diameter can be turned from."""
        rack = sorted(self.stock.round or (), key=lambda r: r.diameter_in)
        for r in rack:
            if bore is None and r.bore_in is None and inch(r.diameter_in) >= diameter - tol:
                return r
            sizes = ((r.diameter_in, diameter), (r.bore_in, bore))
            if all(a is not None and b is not None and abs(inch(a) - b) <= tol for a, b in sizes):
                return r
        return None

    def assumptions(self) -> list[str]:
        """Everything in the profile the team has not confirmed."""
        out = [f"accuracy.{k}: {v.value} mm" for k, v in self.accuracy.items() if not v.confirmed]
        out += [f"limits.{k}: {v.value}" for k, v in self.limits.items() if not v.confirmed]
        for t in self.stock.tube:
            if not t.confirmed:
                size = f"{t.width_in:g} x {t.height_in:g} x {t.wall_in:g} in"
                out.append(f"stock.tube: {size} {t.material}, {t.length_in:g} in long")
        for s in self.stock.hex_shaft:
            if not s.confirmed:
                out.append(f"stock.hex_shaft: {s.across_flats_in:g} in {s.material}, {s.length_in:g} in long")
        if self.stock.round is None:
            out.append("stock.round: nobody has said which round bar and round tube the team has")
        for name in ("aluminum_sheet", "polycarbonate"):
            thin = [f"{s.thickness_in:g}" for s in getattr(self.stock, name) if not s.confirmed]
            if thin:
                out.append(f"stock.{name}: {', '.join(thin)} in thick")
        for p in self.printers:
            if not p.confirmed:
                out.append(f"printer {p.name}: {' x '.join(f'{b:g}' for b in p.build_mm)} mm")
        return out


def find_profile(start: Path | None = None) -> Path:
    """``team/profile.yaml`` in this folder or the nearest folder above it."""
    here = (start or Path.cwd()).resolve()
    for folder in (here, *here.parents):
        candidate = folder / "team" / "profile.yaml"
        if candidate.exists():
            return candidate
    raise FileNotFoundError(f"no team/profile.yaml in {here} or any folder above it")


@cache
def load_profile(path: Path | None = None) -> TeamProfile:
    return TeamProfile.model_validate(yaml.safe_load((path or find_profile()).read_text("utf-8")))
