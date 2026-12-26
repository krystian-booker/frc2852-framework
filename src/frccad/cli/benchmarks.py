"""Times for the work that people and agents wait for. Run with ``frc-cad benchmark``."""

from __future__ import annotations

import json
import os
import platform
import subprocess
import sys
import tempfile
import time
from collections.abc import Callable, Iterator
from contextlib import contextmanager
from pathlib import Path

from frccad.cli.output import Answer, table
from frccad.core import geometry
from frccad.core.assembly import Assembly
from frccad.core.frames import Frame
from frccad.units import inch

SLOWER = 1.5  # times the saved result, and more than 0.2 s, before it counts as a slowdown


def _seconds(work: Callable[[], object], tries: int = 1) -> float:
    best = float("inf")
    for _ in range(tries):
        start = time.perf_counter()
        work()
        best = min(best, time.perf_counter() - start)
    return best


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

    out: dict[str, float] = {}
    out["start the framework"] = _seconds(_fresh_process("import frccad.core.assembly, frccad.design"), 2)
    out["load the geometry kernel"] = _seconds(_fresh_process("import build123d"), 2)
    with _empty_cache(), tempfile.TemporaryDirectory() as folder:
        make(_rack(1))  # the first use of the kernel is slow, and is measured above
        out["drivetrain, design it"] = _seconds(drive)
        robot, wider = drive(), drive(28.5)
        out["drivetrain, every part new"] = _seconds(lambda: make(robot))
        geometry.forget()
        out["drivetrain, from the cache"] = _seconds(lambda: make(robot))
        out["drivetrain, 1 in wider"] = _seconds(lambda: make(wider))
        out["drivetrain, all checks"] = _seconds(lambda: validate(robot))
        out["drivetrain, viewer model"] = _seconds(lambda: write_glb(robot, Path(folder) / "a.glb"))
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


def run(*, save: bool = False) -> Answer:
    """Measure, compare with the saved times, and save when asked. Times differ between computers.

    A run that has nothing to compare with ends with exit code 3, because it cannot say "not slower".
    """
    kept = geometry.cache_dir() / "benchmark.json"
    before = json.loads(kept.read_text("utf-8")) if kept.exists() else {}
    now = measure()
    slower = {
        n: (before[n], s)
        for n, s in now.items()
        if n in before and s > before[n] * SLOWER and s - before[n] > 0.2
    }
    new = [] if save else [n for n in now if n not in before]
    if save:
        kept.parent.mkdir(parents=True, exist_ok=True)
        kept.write_text(json.dumps(now, indent=2) + "\n", "utf-8")
    rows = [(f"  {n}", f"{s:.2f} s", f"was {before[n]:.2f} s" if n in before else "") for n, s in now.items()]
    lines = [f"{platform.system()} {platform.machine()}, Python {platform.python_version()}", table(rows)]
    lines += [f"SLOWER: {n} took {b:.2f} s, was {a:.2f} s" for n, (a, b) in slower.items()]
    if new:
        what = f"no time is saved for {', '.join(new)}" if before else "no times are saved on this computer"
        lines.append(f"NOT COMPARED: {what}. Run it once with --save, and later runs compare with that")
    data = {"seconds": now, "before": before, "slower": sorted(slower), "not_compared": new}
    return Answer(data, "\n".join(lines), 1 if slower else 3 if new else 0)
