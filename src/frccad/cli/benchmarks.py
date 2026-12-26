"""Times for the work that people and agents wait for. Run with ``frc-cad benchmark``."""

from __future__ import annotations

import datetime as dt
import json
import os
import platform
import shutil
import subprocess
import sys
import tempfile
import time
from collections.abc import Callable, Iterator
from contextlib import contextmanager
from pathlib import Path
from typing import Any

from frccad.cli.output import Answer, table
from frccad.core import geometry
from frccad.core.assembly import Assembly
from frccad.core.frames import Frame
from frccad.core.sources import FRAMEWORK
from frccad.units import inch

SLOWER = 1.5  # times the saved result, before it counts as a slowdown
BUSY = 0.5  # programs that want to run, for each core of the computer


def _seconds(work: Callable[[], object], before: Callable[[], object] = lambda: None) -> float:
    """The best of several tries, because other programs can only make one slower. Long work gets one try."""
    times: list[float] = []
    while not times or (len(times) < 5 and sum(times) < 1):
        before()
        start = time.perf_counter()
        work()
        times.append(time.perf_counter() - start)
    return min(times)


def _fresh_process(code: str) -> Callable[[], object]:
    return lambda: subprocess.run([sys.executable, "-c", code], check=True, capture_output=True)


@contextmanager
def _empty_cache() -> Iterator[None]:
    old = os.environ.get("FRCCAD_CACHE")
    with tempfile.TemporaryDirectory(prefix="frccad-benchmark-") as folder:
        os.environ["FRCCAD_CACHE"] = folder
        geometry.forget()
        try:
            yield
        finally:
            geometry.forget()
            if old is None:
                del os.environ["FRCCAD_CACHE"]
            else:
                os.environ["FRCCAD_CACHE"] = old


def _rack(count: int = 1000) -> Assembly:
    """Many drilled tubes in rows, 5 mm apart."""
    from frccad.parts.stock import RectTube

    tubes = []
    for n in range(10):
        t = RectTube(length=inch(10 + n))
        for i in range(8):
            t.drill("top", inch(1 + i), 0, 5.0)
        tubes.append(t)
    a = Assembly("rack")
    for i in range(count):
        a.add(tubes[i % 10], f"t{i}", at=Frame.at(0, (i % 40) * (inch(1) + 5), (i // 40) * (inch(2) + 5)))
    return a


def measure() -> dict[str, float]:
    from frccad.checks import parallel
    from frccad.checks.interference import find_overlaps
    from frccad.checks.suite import validate
    from frccad.design import available, load_design
    from frccad.export.glb import write_glb
    from frccad.export.step import write_step
    from frccad.generators.drivetrain import swerve_drivetrain
    from frccad.viewer.browser import BrowserNotFoundError
    from frccad.viewer.headless import contact_sheet

    def drive(side: float = 27.5) -> Assembly:
        return swerve_drivetrain(length=inch(side), width=inch(side), ratio="L2", motor="rev.neo-vortex")

    def make(a: Assembly) -> None:
        for p in a.parts():
            p.part.shape()

    def empty() -> None:
        shutil.rmtree(geometry.cache_dir(), ignore_errors=True)
        geometry.forget()

    def only_shapes() -> None:
        empty()
        make(robot)

    out: dict[str, float] = {}
    out["start the framework"] = _seconds(_fresh_process("import frccad.core.assembly, frccad.design"))
    out["load the geometry kernel"] = _seconds(_fresh_process("import build123d"))
    with _empty_cache(), tempfile.TemporaryDirectory() as folder:
        make(_rack(1))  # the first use of the kernel is slow, and is measured above
        out["drivetrain, design it"] = _seconds(drive)
        robot, wider = drive(), drive(28.5)
        out["drivetrain, every part new"] = _seconds(lambda: make(robot), before=empty)
        out["drivetrain, from the cache"] = _seconds(lambda: make(robot), before=geometry.forget)
        out["drivetrain, 1 in wider"] = _seconds(lambda: make(wider), before=only_shapes)
        out["drivetrain, all checks"] = _seconds(lambda: validate(robot))
        out["drivetrain, viewer model"] = _seconds(
            lambda: write_glb(robot, Path(folder) / "a.glb"), before=only_shapes
        )
        out["drivetrain, STEP file read back"] = _seconds(lambda: write_step(robot, Path(folder) / "a.step"))
        try:
            contact_sheet(robot, Path(folder) / "a.png")  # starts the browser
            out["drivetrain, four pictures"] = _seconds(lambda: contact_sheet(robot, Path(folder) / "a.png"))
        except BrowserNotFoundError:
            pass
        if "demo_robot" in available():
            out["whole robot, load it"] = _seconds(lambda: load_design("demo_robot"))
            whole = load_design("demo_robot")
            make(whole.assembly)
            out["whole robot, all checks"] = _seconds(lambda: parallel.validate(whole))
        rack = _rack()
        out["1,000 tubes, find overlaps"] = _seconds(lambda: find_overlaps(rack.parts()))
    return {name: round(s, 3) for name, s in out.items()}


def _load() -> float:
    """How many programs want to run, for each core. 0 on Windows, which does not say."""
    return os.getloadavg()[0] / (os.cpu_count() or 1) if hasattr(os, "getloadavg") else 0.0


def _commit() -> str:
    asked = ["git", "describe", "--always", "--dirty"]
    try:
        return subprocess.run(asked, cwd=FRAMEWORK, capture_output=True, text=True, check=True).stdout.strip()
    except (OSError, subprocess.CalledProcessError):
        return "unknown"


def _saved(kept: Path) -> tuple[dict[str, float], dict[str, Any]]:
    """The times that --save wrote there, and when that was. Raises ValueError when the file is no use."""
    if not kept.exists():
        return {}, {}
    try:
        about = json.loads(kept.read_text("utf-8"))
        about["load"] = float(about["load"])
        return {name: float(s) for name, s in about.pop("seconds").items()}, about
    except (OSError, ValueError, KeyError, TypeError, AttributeError) as problem:
        raise ValueError(f"{kept} is damaged or from an older version. --save writes a new one") from problem


def _save(kept: Path, content: dict[str, Any]) -> None:
    kept.parent.mkdir(parents=True, exist_ok=True)
    whole = kept.with_suffix(".new")
    whole.write_text(json.dumps(content, indent=2) + "\n", "utf-8")
    whole.replace(kept)


def run(*, save: bool = False) -> Answer:
    """Measure, compare with the saved times, and save when asked. Times differ between computers.

    A run that has nothing to compare with, or only times from a busy computer, ends with exit code 3, because
    it cannot say "not slower". A time that got much slower is not saved over the good one.
    """
    kept, load, unsure = geometry.cache_dir() / "benchmark.json", _load(), []
    before, about = {}, {}
    try:
        before, about = _saved(kept)
    except ValueError as problem:
        unsure.append(f"NOT COMPARED: {problem}")
    now = measure()
    slower = {n: (before[n], s) for n, s in now.items() if n in before and s > before[n] * SLOWER}
    new = [n for n in now if n not in before]
    rows = [(f"  {n}", f"{s:.2f} s", f"was {before[n]:.2f} s" if n in before else "") for n, s in now.items()]
    lines = [f"{platform.system()} {platform.machine()}, Python {platform.python_version()}", table(rows)]
    if about:
        lines.append(f"The times to compare with are of {about['day']}, commit {about['commit']}")
    lines += [f"SLOWER: {n} took {b:.2f} s, was {a:.2f} s" for n, (a, b) in slower.items()]
    if save:
        best = now | {n: was for n, (was, _) in slower.items()}
        day = dt.date.today().isoformat()
        _save(kept, {"seconds": best, "load": round(load, 2), "day": day, "commit": _commit()})
        new, unsure = [], []
        if slower:
            lines.append(f"NOT SAVED: the slower times. To accept them, delete {kept} and save again")
    elif new and not unsure:
        what = f"no time is saved for {', '.join(new)}" if before else "no times are saved on this computer"
        unsure.append(f"NOT COMPARED: {what}. Run it once with --save, and later runs compare with that")
    if about.get("load", 0) > BUSY and not save:
        unsure.append(
            "NOT SURE: the computer was busy when those times were saved, so they are too long, and hide a "
            "slowdown. Save again when it is quiet"
        )
    lines += unsure
    if load > BUSY:
        lines.append(
            f"The computer is busy now, with {load:.1f} programs for each core, so all this took longer"
        )
    data = {"seconds": now, "before": before, "slower": sorted(slower), "not_compared": new, "load": load}
    return Answer(data, "\n".join(lines), 1 if slower else 3 if unsure else 0)
