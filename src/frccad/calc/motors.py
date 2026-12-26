"""What a motor can do: torque, current, speed and power, and how fast it moves a load.

    vortex = MotorCurve.from_catalog("rev.neo-vortex", count=2)
    vortex.torque_at(3000, current_limit_a=60)      # N-m from both motors together
    vortex.speed_at(2.0)                            # rpm while the pair delivers 2 N-m
    time_to_speed(vortex, inertia_kg_m2=0.004, ratio=1, speed_rpm=4000, efficiency=0.95).seconds

**Constant sets.** REV publishes several sets of numbers for one motor, and they disagree: the NEO V1.1 has
2.6 N-m of stall torque in one set and 3.75 N-m in another. A curve is built from one named set and never
from a mixture. :func:`require_same_constants` refuses to compare curves from different sets.

* ``design`` (default): the product-page values that WPILib also uses. REV labels the NEO V1.1's as empirical.
  It does not say how the Vortex and NEO 550 values were found. The NEO 2.0's are carried over from the V1.1.
* ``theoretical``: published for the NEO V1.1 and NEO 2.0 only. Too optimistic to design with.
* ``dyno``: REV's later dynamometer test of the NEO V1.1.

**Current limits** are motor (phase) current for one motor, which is what a SPARK's smart current limit sets.
Battery current is lower whenever the controller runs below full voltage.
"""

from __future__ import annotations

import math
import re
from collections.abc import Callable
from dataclasses import dataclass, replace
from typing import Literal

import numpy as np

from frccad.catalog.registry import Component, component
from frccad.units import rad_s_to_rpm, rpm_to_rad_s
from frccad.values import MissingDataError, Sourced, Status, weakest

ConstantSet = Literal["design", "theoretical", "dyno"]
NOMINAL_VOLTAGE = 12.0  # REV states every motor value at 12 V

# Catalog names of (free speed, free current, stall torque, stall current) in each set. REV gives the
# theoretical set no free speed or free current of its own, so it shares the pair from the same page.
_NAMES: dict[str, tuple[str, str, str, str]] = {
    "design": ("free_speed", "free_current", "stall_torque", "stall_current"),
    "theoretical": ("free_speed", "free_current", "stall_torque_theoretical", "stall_current_theoretical"),
    "dyno": ("dyno_free_speed", "dyno_free_current", "dyno_stall_torque", "dyno_stall_current"),
}


class OverloadError(ValueError):
    """More was asked of the motor than it can give."""


class MixedConstantsError(ValueError):
    """Curves built from different constant sets were compared."""


@dataclass(frozen=True, slots=True)
class MotorCurve:
    """One or more identical motors sharing a load, as the usual straight-line DC motor model.

    The four published numbers are for one motor at 12 V. ``voltage`` is what the motor really gets, and
    ``count`` the number of motors. Torque and power are totals; currents are for **each** motor.

    The line passes through both published end points: no torque left at free speed, and full torque at stall.
    WPILib instead uses torque = (stall torque / stall current) x current, which leaves a little torque at
    free speed. At 40 A that reads 3 % higher for a NEO and 8 % higher for a Vortex. This line is the closer
    one to REV's published 375 W for a Vortex at 40 A (370 W here, 400 W there). Heat is ignored; it lowers
    torque in a long push.
    """

    motor: str
    constants: str
    free_speed_rpm: float
    free_current_a: float
    stall_torque_nm: float
    stall_current_a: float
    voltage: float = NOMINAL_VOLTAGE
    count: int = 1
    status: Status = Status.ESTIMATED
    note: str = ""  # what the catalog says about where the stall torque comes from

    def __post_init__(self) -> None:
        if self.count < 1 or self.voltage <= 0:
            raise ValueError("a motor curve needs at least one motor and a positive voltage")
        if not 0 < self.free_current_a < self.stall_current_a:
            raise ValueError(f"{self.motor}: free current must be between zero and stall current")

    @classmethod
    def from_catalog(
        cls,
        motor: str,
        *,
        count: int = 1,
        voltage: float = NOMINAL_VOLTAGE,
        constants: ConstantSet = "design",
    ) -> MotorCurve:
        """The curve of a catalog motor such as ``"rev.neo-vortex"``.

        Raises ``MissingDataError`` when the source does not publish the set you ask for.
        """
        found = component(motor)
        if found.category != "motor":
            raise ValueError(f"{motor} is a {found.category.replace('_', ' ')}, not a motor")
        if constants not in _NAMES:
            raise ValueError(f"no constant set {constants!r}; choose from {', '.join(_NAMES)}")
        names = _NAMES[constants]
        values = [found.value(n) for n in names]
        numbers = [
            v.require(f"{n} (constant set {constants!r})", motor) for v, n in zip(values, names, strict=True)
        ]
        return cls(
            motor, constants, *numbers, voltage=voltage, count=count, status=weakest(*values),
            note=values[2].note,
        )  # fmt: skip

    # The straight-line model ------------------------------------------------------------------------

    @property
    def resistance_ohm(self) -> float:
        return NOMINAL_VOLTAGE / self.stall_current_a

    @property
    def torque_per_amp(self) -> float:
        """N-m for each amp above free current, for one motor."""
        return self.stall_torque_nm / (self.stall_current_a - self.free_current_a)

    @property
    def _rpm_per_volt(self) -> float:
        """Speed for each volt of back-EMF."""
        return self.free_speed_rpm / (NOMINAL_VOLTAGE - self.resistance_ohm * self.free_current_a)

    @property
    def top_speed_rpm(self) -> float:
        """No-load speed at this curve's voltage."""
        return max(0.0, self.voltage - self.resistance_ohm * self.free_current_a) * self._rpm_per_volt

    def _full_voltage_current(self, speed_rpm: float) -> float:
        return (self.voltage - speed_rpm / self._rpm_per_volt) / self.resistance_ohm

    # Questions --------------------------------------------------------------------------------------

    def draw_at(self, speed_rpm: float, current_limit_a: float | None = None) -> float:
        """Amps in each motor when it pushes as hard as it can at this speed."""
        _check(speed_rpm, current_limit_a)
        current = max(0.0, self._full_voltage_current(speed_rpm))
        return current if current_limit_a is None else min(current, current_limit_a)

    def torque_at(self, speed_rpm: float, current_limit_a: float | None = None) -> float:
        """The most torque all motors together give at this speed. It is 0 above the no-load speed."""
        amps = self.draw_at(speed_rpm, current_limit_a)
        return self.count * self.torque_per_amp * max(0.0, amps - self.free_current_a)

    def current_at(self, torque_nm: float) -> float:
        """Amps in **each** motor while all motors together give ``torque_nm``, at any speed."""
        if torque_nm < 0:
            raise ValueError("torque must be zero or more")
        amps = self.free_current_a + torque_nm / self.count / self.torque_per_amp
        most = self._full_voltage_current(0)
        if amps > most * (1 + 1e-9):
            raise OverloadError(
                f"{self.count} x {self.motor} cannot give {torque_nm:.3g} N-m; stall is "
                f"{self.torque_at(0):.3g} N-m at {self.voltage:g} V. Add reduction or motors"
            )
        return amps

    def speed_at(self, torque_nm: float, current_limit_a: float | None = None) -> float:
        """The fastest the motors turn while giving ``torque_nm`` in total."""
        amps = self.current_at(torque_nm)
        if current_limit_a is not None and amps > current_limit_a * (1 + 1e-9):
            raise OverloadError(
                f"{torque_nm:.3g} N-m needs {amps:.0f} A in each {self.motor}, over the {current_limit_a:g} "
                "A limit. Add reduction or motors, or raise the limit"
            )
        return max(0.0, self.voltage - amps * self.resistance_ohm) * self._rpm_per_volt

    def corner_speed_rpm(self, current_limit_a: float | None) -> float:
        """Up to this speed the current limit holds torque level; above it the voltage is what runs out."""
        if current_limit_a is None:
            return 0.0
        return max(0.0, self.voltage - current_limit_a * self.resistance_ohm) * self._rpm_per_volt

    def power_at(self, speed_rpm: float, current_limit_a: float | None = None) -> float:
        """Most mechanical watts from all motors at this speed."""
        return self.torque_at(speed_rpm, current_limit_a) * rpm_to_rad_s(speed_rpm)

    def peak_power(self, current_limit_a: float | None = None) -> float:
        """Most mechanical watts at any speed."""
        half = self.top_speed_rpm / 2
        if current_limit_a is None:
            return self.power_at(half)
        # Below the corner the limit holds torque flat, so power rises with speed up to that corner.
        return self.power_at(max(half, self.corner_speed_rpm(current_limit_a)), current_limit_a)

    def efficiency_at(self, speed_rpm: float, current_limit_a: float | None = None) -> float:
        """Mechanical watts out over electrical watts in, when pushing as hard as possible at this speed.

        This is only as good as the four published numbers. The NEO V1.1 set gives a best value of 96 %, which
        no motor of this size reaches, so do not predict heat with it. The Vortex set gives 79 %, against the
        77 % that REV publishes.
        """
        amps = self.draw_at(speed_rpm, current_limit_a)
        volts = speed_rpm / self._rpm_per_volt + amps * self.resistance_ohm
        if amps <= 0 or volts <= 0:
            return 0.0
        return self.power_at(speed_rpm, current_limit_a) / (self.count * amps * volts)

    def battery_current_at(self, torque_nm: float, speed_rpm: float) -> float:
        """Amps from the battery for **all** motors at one operating point, with the controller lossless."""
        amps = self.current_at(torque_nm)
        volts = speed_rpm / self._rpm_per_volt + amps * self.resistance_ohm
        if volts > self.voltage * (1 + 1e-6):
            raise OverloadError(
                f"{self.motor} cannot turn {speed_rpm:.0f} rpm while giving {torque_nm:.3g} N-m; "
                f"at that torque it reaches {self.speed_at(torque_nm):.0f} rpm"
            )
        return self.count * amps * volts / self.voltage

    def changed(self, *, count: int | None = None, voltage: float | None = None) -> MotorCurve:
        """The same motor with another count or voltage."""
        return replace(
            self,
            count=self.count if count is None else count,
            voltage=self.voltage if voltage is None else voltage,
        )

    def describe(self) -> str:
        """One line saying which numbers this is, for reports."""
        return (
            f"{self.count} x {self.motor}, {self.constants!r} constants ({self.status.value}): "
            f"{self.stall_torque_nm:g} N-m and {self.stall_current_a:g} A at stall, "
            f"{self.free_speed_rpm:g} rpm free, run at {self.voltage:g} V"
        )


def _check(speed_rpm: float, current_limit_a: float | None) -> None:
    if speed_rpm < 0:
        raise ValueError("speed must be zero or more; torque_at describes a motor pushing the way it turns")
    if current_limit_a is not None and current_limit_a <= 0:
        raise ValueError("a current limit must be more than zero amps")


def require_same_constants(*curves: MotorCurve) -> str:
    """The constant set shared by all curves. Raises ``MixedConstantsError`` when they differ."""
    sets = {c.constants for c in curves}
    if len(sets) > 1:
        used = ", ".join(f"{c.motor}: {c.constants}" for c in curves)
        raise MixedConstantsError(
            f"motors from different constant sets cannot be compared ({used}); "
            'build every curve with constants="design"'
        )
    return next(iter(sets), "")


# Limits the maker publishes -------------------------------------------------------------------------


def suggested_current_limit(motor: str) -> tuple[float, float]:
    """REV's suggested smart current limit for one motor, as (lowest, highest) amps."""
    found = component(motor)
    text = found.text("suggested_current_limit")
    if text is None:
        # REV gives the NEO 2.0 no figure of its own.
        raise MissingDataError("suggested_current_limit", motor)
    numbers = [float(n) for n in re.findall(r"\d+(?:\.\d+)?", text)]
    return min(numbers), max(numbers)


def stall_tests(motor: str) -> dict[float, Sourced]:
    """Seconds a stopped motor lasted in REV's tests, by current in amps. Empty when it was not tested."""
    found: Component = component(motor)
    tested = {}
    for name in found.record.values:
        match = re.fullmatch(r"stall_time_to_failure_(\d+)a", name)
        if match and found.value(name).known:
            tested[float(match[1])] = found.value(name)
    return tested


def stall_time(motor: str, current_a: float) -> Sourced:
    """Seconds a stopped motor lasted in REV's test at this current, or at the next higher one tested.

    Unknown when nothing that high was tested; the motor then fails sooner than in any of the
    :func:`stall_tests`. Motors warmed by earlier work fail sooner too.
    """
    tested = stall_tests(motor)
    enough = [amps for amps in tested if amps >= current_a - 1e-9]
    if not enough:
        return Sourced.unknown(f"no stall test of {motor} at {current_a:g} A or more")
    return tested[min(enough)]


# Moving a load ---------------------------------------------------------------------------------------


@dataclass(frozen=True, slots=True)
class Motion:
    """How long a move takes. ``notes`` lists what was left out, so read them before trusting ``seconds``."""

    seconds: float
    peak_speed_rpm: float  # at the load
    notes: tuple[str, ...] = ()


def _rotor(curve: MotorCurve, given: float | None) -> tuple[float, tuple[str, ...]]:
    """Rotor inertia of one motor, and a warning when nobody publishes it."""
    if given is not None:
        return given, ()
    known = component(curve.motor).value("rotor_inertia")
    if known.value is not None:
        return known.value, ()
    return 0.0, (
        f"the rotor inertia of {curve.motor} is not published, so it is left out and the real time is "
        "longer. It counts ratio squared times, so it matters most at a high ratio with a light load",
    )


def _drive(
    curve: MotorCurve, ratio: float, efficiency: float, limit: float | None
) -> Callable[[float], float]:
    """Torque at the load from the motors, as a function of the load's speed in rad/s.

    Above the no-load speed the motors brake, so it is negative there.
    """
    if ratio <= 0:
        raise ValueError("ratio is motor turns for each turn of the load, so it must be more than zero")
    if not 0 < efficiency <= 1:
        raise ValueError("efficiency is a fraction: above 0 and at most 1")
    slope = curve.stall_torque_nm * curve.count / curve.free_speed_rpm  # N-m for each rpm

    def torque(w: float) -> float:
        rpm = rad_s_to_rpm(w) * ratio
        if rpm > curve.top_speed_rpm:
            return (curve.top_speed_rpm - rpm) * slope * ratio / efficiency  # friction helps to brake
        return curve.torque_at(rpm, limit) * ratio * efficiency

    return torque


def time_to_speed(
    curve: MotorCurve,
    *,
    inertia_kg_m2: float,
    ratio: float,
    speed_rpm: float,
    efficiency: float,
    load_torque_nm: float = 0.0,
    current_limit_a: float | None = None,
    start_rpm: float = 0.0,
    rotor_inertia_kg_m2: float | None = None,
) -> Motion:
    """Time to bring a load to ``speed_rpm`` with the motors pushing as hard as they can.

    ``inertia_kg_m2`` and ``load_torque_nm`` are at the load. The load torque opposes the motion. ``ratio``
    is motor turns per turn of the load. ``efficiency`` is that of the gearing, as a fraction; there is no
    default because REV publishes none. The rotor's own inertia counts ``ratio`` squared times.

    Newton's second law integrated exactly over the two parts of the curve: constant torque at the current
    limit, then torque falling in a straight line. Battery voltage is taken as steady.
    """
    if speed_rpm < start_rpm or start_rpm < 0:
        raise ValueError("speed_rpm must be above start_rpm, and both zero or more")
    torque = _drive(curve, ratio, efficiency, current_limit_a)
    rotor, notes = _rotor(curve, rotor_inertia_kg_m2)
    inertia = inertia_kg_m2 + curve.count * rotor * ratio**2
    if inertia <= 0:
        raise ValueError("the inertia must be more than zero")
    start, end = rpm_to_rad_s(start_rpm), rpm_to_rad_s(speed_rpm)
    if torque(end) - load_torque_nm <= 0 < end:
        reach = _settling_speed(torque, load_torque_nm, end)
        raise OverloadError(
            f"the load never reaches {speed_rpm:.0f} rpm: it levels off at {rad_s_to_rpm(reach):.0f} rpm. "
            "Use a lower ratio, more motors or a higher current limit"
        )
    corner = rpm_to_rad_s(curve.corner_speed_rpm(current_limit_a)) / ratio
    seconds = 0.0
    if start < corner:
        flat_end = min(corner, end)
        seconds += inertia * (flat_end - start) / (torque(start) - load_torque_nm)
        start = flat_end
    free = max(start, min(end, rpm_to_rad_s(curve.top_speed_rpm) / ratio))
    for low, high in ((start, free), (free, end)):
        if low < high:
            a, b = torque(low) - load_torque_nm, torque(high) - load_torque_nm
            # Torque falls in a straight line from a to b, so time is a logarithmic mean.
            seconds += inertia * (high - low) * (math.log(a / b) / (a - b) if a - b > 1e-12 * a else 1 / a)
    return Motion(seconds, speed_rpm, notes)


def _settling_speed(torque: Callable[[float], float], load: float, top: float) -> float:
    """Where drive torque equals the load torque, by bisection. 0 when the load cannot be started."""
    if torque(0.0) <= load:
        return 0.0
    low, high = 0.0, top
    for _ in range(60):
        middle = (low + high) / 2
        low, high = (middle, high) if torque(middle) > load else (low, middle)
    return low


def time_to_move(
    curve: MotorCurve,
    *,
    inertia_kg_m2: float,
    ratio: float,
    travel_deg: float,
    efficiency: float,
    load_torque_nm: float = 0.0,
    current_limit_a: float | None = None,
    rotor_inertia_kg_m2: float | None = None,
) -> Motion:
    """Shortest time to turn a load through ``travel_deg``, starting and ending at rest.

    The motors push as hard as they can, then brake as hard as they could push at the same speed. A constant
    ``load_torque_nm`` opposes the motion throughout; for an arm, use its largest value. A real controller
    follows a gentler profile, so allow a margin. Accurate to about 0.1 %, by numerical integration.
    """
    if travel_deg <= 0:
        raise ValueError("travel_deg must be more than zero")
    torque = _drive(curve, ratio, efficiency, current_limit_a)
    rotor, notes = _rotor(curve, rotor_inertia_kg_m2)
    inertia = inertia_kg_m2 + curve.count * rotor * ratio**2
    if inertia <= 0:
        raise ValueError("the inertia must be more than zero")
    # A load that helps must still be stopped, so the speed ends where the motors could no longer do that.
    top = _settling_speed(torque, abs(load_torque_nm), rpm_to_rad_s(curve.top_speed_rpm) / ratio)
    if top <= 0:
        verb = "lift" if load_torque_nm > 0 else "stop"
        raise OverloadError(
            f"the motors give {torque(0.0):.3g} N-m at the load, which does not {verb} the "
            f"{abs(load_torque_nm):.3g} N-m load torque. Use a higher ratio, more motors or a higher current "
            "limit"
        )
    speeds = np.linspace(0, top * 0.999, 1500)
    drive = np.array([torque(float(w)) for w in speeds])
    up, down = (drive - load_torque_nm) / inertia, (drive + load_torque_nm) / inertia
    slow = 1 / up + 1 / down
    step = np.diff(speeds)
    seconds = np.concatenate(([0.0], np.cumsum((slow[1:] + slow[:-1]) / 2 * step)))
    path = speeds * slow
    travelled = np.concatenate(([0.0], np.cumsum((path[1:] + path[:-1]) / 2 * step)))
    travel = math.radians(travel_deg)
    if travel >= travelled[-1]:
        peak = float(speeds[-1])
        total = float(seconds[-1]) + (travel - float(travelled[-1])) / peak
    else:
        peak = float(np.interp(travel, travelled, speeds))
        total = float(np.interp(peak, speeds, seconds))
    return Motion(total, rad_s_to_rpm(peak), notes)
