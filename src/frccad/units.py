"""Units: one internal system, explicit conversion at the edges.

Inside the framework a bare number always means:

    length  millimetre        mass    kilogram          angle   degree
    area    mm^2              force   newton            speed   rpm (rotation), m/s (linear)
    volume  mm^3              torque  newton-metre      time    second

Write ``inch(1.5)`` or ``mm(38.1)`` where a length enters the code. A parameter in any other unit
carries it in its name, for example ``torque_nm``, ``speed_rpm`` or ``current_a``.
"""

from __future__ import annotations

import math
import re
from fractions import Fraction

MM_PER_INCH = 25.4
KG_PER_LB = 0.45359237
N_PER_LBF = 4.4482216152605
STANDARD_GRAVITY = 9.80665  # m/s^2


def mm(value: float) -> float:
    return float(value)


def inch(value: float) -> float:
    return float(value) * MM_PER_INCH


def foot(value: float) -> float:
    return float(value) * 12 * MM_PER_INCH


def to_inch(length_mm: float) -> float:
    return length_mm / MM_PER_INCH


def kg(value: float) -> float:
    return float(value)


def gram(value: float) -> float:
    return float(value) / 1000


def lb(value: float) -> float:
    return float(value) * KG_PER_LB


def oz(value: float) -> float:
    return float(value) * KG_PER_LB / 16


def to_lb(mass_kg: float) -> float:
    return mass_kg / KG_PER_LB


def lbf(value: float) -> float:
    return float(value) * N_PER_LBF


def lbf_in(value: float) -> float:
    """Pound-force inches to newton-metres."""
    return float(value) * N_PER_LBF * MM_PER_INCH / 1000


def lbf_ft(value: float) -> float:
    return lbf_in(value * 12)


def psi(value: float) -> float:
    """Pounds per square inch to megapascals (N/mm^2)."""
    return float(value) * N_PER_LBF / MM_PER_INCH**2


def rpm_to_rad_s(speed_rpm: float) -> float:
    return speed_rpm * 2 * math.pi / 60


def rad_s_to_rpm(speed_rad_s: float) -> float:
    return speed_rad_s * 60 / (2 * math.pi)


# Factors into the internal unit, keyed by the unit text used in catalog data files.
_TO_INTERNAL: dict[str, tuple[str, float]] = {
    "mm": ("length", 1.0),
    "cm": ("length", 10.0),
    "m": ("length", 1000.0),
    "in": ("length", MM_PER_INCH),
    "ft": ("length", 12 * MM_PER_INCH),
    "mm2": ("area", 1.0),
    "in2": ("area", MM_PER_INCH**2),
    "mm3": ("volume", 1.0),
    "in3": ("volume", MM_PER_INCH**3),
    "kg": ("mass", 1.0),
    "g": ("mass", 1e-3),
    "lb": ("mass", KG_PER_LB),
    "oz": ("mass", KG_PER_LB / 16),
    "N": ("force", 1.0),
    "lbf": ("force", N_PER_LBF),
    "N*m": ("torque", 1.0),
    "lbf*in": ("torque", N_PER_LBF * MM_PER_INCH / 1000),
    "lbf*ft": ("torque", N_PER_LBF * 12 * MM_PER_INCH / 1000),
    "MPa": ("stress", 1.0),
    "GPa": ("stress", 1000.0),
    "psi": ("stress", N_PER_LBF / MM_PER_INCH**2),
    "ksi": ("stress", 1000 * N_PER_LBF / MM_PER_INCH**2),
    "kg/m3": ("density", 1.0),
    "g/cm3": ("density", 1000.0),
    "lb/in3": ("density", KG_PER_LB / (MM_PER_INCH / 1000) ** 3),
    "kg*m2": ("inertia", 1.0),
    "lb*in2": ("inertia", KG_PER_LB * (MM_PER_INCH / 1000) ** 2),
    "N/mm": ("stiffness", 1.0),
    "lbf/in": ("stiffness", N_PER_LBF / MM_PER_INCH),
    "deg": ("angle", 1.0),
    "rad": ("angle", 180 / math.pi),
    "rpm": ("speed", 1.0),
    "m/s": ("linear_speed", 1.0),
    "ft/s": ("linear_speed", 0.3048),
    "A": ("current", 1.0),
    "V": ("voltage", 1.0),
    "W": ("power", 1.0),
    "hp": ("power", 745.6998715822702),
    "ohm": ("resistance", 1.0),
    "s": ("time", 1.0),
    "ms": ("time", 1e-3),
    "degC": ("temperature", 1.0),
    "rpm/V": ("velocity_constant", 1.0),
    "N*m/A": ("torque_constant", 1.0),
    "": ("ratio", 1.0),
    "%": ("ratio", 0.01),
    "mA": ("current", 1e-3),
    "Msi": ("stress", 1e6 * N_PER_LBF / MM_PER_INCH**2),
    "us": ("time", 1e-6),
    "mohm": ("resistance", 1e-3),
    "Hz": ("frequency", 1.0),
    "A*h": ("charge", 1.0),
    "Mbit/s": ("data_rate", 1.0),
    "lb/ft3": ("density", KG_PER_LB / 0.3048**3),
    "kg/m": ("linear_density", 1.0),
    "lb/ft": ("linear_density", KG_PER_LB / 0.3048),
    "oz/ft": ("linear_density", KG_PER_LB / 16 / 0.3048),
    "lb/1000ft": ("linear_density", KG_PER_LB / 304.8),
    "ohm/1000ft": ("linear_resistance", 1 / 304.8),
    "um/(m*K)": ("thermal_expansion", 1e-6),
    "in/in/degF": ("thermal_expansion", 1.8),
    "mm/rev": ("feed", 1.0),
    "twists/m": ("twist_rate", 1.0),
    # Scales with no conversion. The number is kept as written.
    "AWG": ("wire_gauge", 1.0),
    "HRC": ("hardness", 1.0),
    "teeth/in": ("tooth_pitch", 1.0),
    "text": ("text", 1.0),
}

_UNIT_ALIASES = {
    "inch": "in", "inches": "in", '"': "in", "lbs": "lb", "pound": "lb", "grams": "g", "Nm": "N*m",
    "N-m": "N*m", "N·m": "N*m", "in-lb": "lbf*in", "in-lbs": "lbf*in", "in*lbf": "lbf*in", "ft-lb":
    "lbf*ft", "ft-lbs": "lbf*ft", "RPM": "rpm", "Kv": "rpm/V", "degree": "deg", "degrees": "deg", "C":
    "degC", "teeth": "", "cycles": "", "bit": "", "counts/rev": "", "cycles/rev": "", "percent": "%",
    "fps": "Hz", "bool": "text", "ratio": "", "count": "", "none": "", "mm^2": "mm2", "in^2": "in2",
    "g/cc": "g/cm3", "kg/m^3": "kg/m3", "kg*m^2": "kg*m2", "lb*in^2": "lb*in2", "Ohm": "ohm", "volt":
    "V", "amp": "A",
}  # fmt: skip


class UnitError(ValueError):
    """A unit was unknown, or did not measure the expected kind of quantity."""


def unit_dimension(unit: str) -> str:
    """The kind of quantity a unit measures, for example ``"length"``."""
    key = _UNIT_ALIASES.get(unit.strip(), unit.strip())
    if key not in _TO_INTERNAL:
        raise UnitError(f"unknown unit {unit!r}; known units: {', '.join(u for u in _TO_INTERNAL if u)}")
    return _TO_INTERNAL[key][0]


def to_internal(value: float, unit: str, expect: str | None = None) -> float:
    """Convert ``value`` in ``unit`` to the internal system, optionally checking its dimension."""
    dimension = unit_dimension(unit)
    if expect is not None and dimension != expect:
        raise UnitError(f"expected a {expect}, but {unit!r} measures {dimension}")
    return value * _TO_INTERNAL[_UNIT_ALIASES.get(unit.strip(), unit.strip())][1]


_LENGTH_TEXT = re.compile(
    r"^\s*(?P<sign>-)?(?:(?P<whole>\d+)[\s-]+)?(?P<number>\d+/\d+|\d*\.?\d+)\s*(?P<unit>[a-zA-Z\"]+)\s*$"
)


def parse_length(text: str) -> float:
    """Read ``"1/2 in"``, ``"1-1/2in"``, ``"0.5in"`` or ``"12.7 mm"`` as millimetres.

    The unit is required, so an ambiguous bare number is an error rather than a guess.
    """
    match = _LENGTH_TEXT.match(text)
    if not match:
        raise UnitError(f"cannot read {text!r} as a length; write a number and a unit, such as '1/2 in'")
    number = float(Fraction(match["number"])) + float(match["whole"] or 0)
    return to_internal(-number if match["sign"] else number, match["unit"], expect="length")


def format_length(length_mm: float, places: int = 3) -> str:
    """Show a length the way the shop reads it: inches first, millimetres alongside."""
    return f"{to_inch(length_mm):.{places}f} in ({length_mm:.2f} mm)"
