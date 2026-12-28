"""Build a design for the viewer, and build it again whenever one of its files is saved."""

from __future__ import annotations

import contextlib
import json
import re
import subprocess
import sys
import threading
import time
from collections.abc import Callable, Iterable, Sequence
from pathlib import Path
from typing import Any

from frccad.checks.geometry import counted
from frccad.design import DesignError, _path_of, stamp
from frccad.viewer.server import ViewerServer

EVERY = 0.7  # seconds between looks
LONG = 60  # seconds. A build that takes longer may never end, and the page says so


def described(target: str, settings: Sequence[str]) -> str:
    return f"{target} with {', '.join(settings)}" if settings else target


def watch(server: ViewerServer, target: str, settings: Sequence[str], *, check: bool) -> threading.Thread:
    """Build ``server.model`` now, and again after each change to the design, the team files or the seasons.

    The server knows how that goes at every moment, so the page never takes an older model for the newest. The
    model's file belongs to this viewer alone, so what other commands write is never shown. A version that is
    corrected before it is ready is given up, because it may never be. The thread ends with the server.
    """
    building = f"Building {described(target, settings)}."
    server.status = "building", building

    def loop() -> None:
        seen: dict[Path, tuple[int, ...]] | None = None
        why = ""
        while True:
            now = stamp(target)
            if now != seen:
                if seen:
                    changed = sorted(f.name for f in now.keys() | seen.keys() if now.get(f) != seen.get(f))
                    why = f"{', '.join(changed[:3])} changed. "
                    print(f"\n{why.strip()}", flush=True)
                seen = now
                server.status = "building", why + building
                try:
                    said = _build(server, target, settings, check, seen)
                    server.status = "ready", ""
                except _OutdatedError:
                    continue
                except Exception as problem:  # whatever it is, the page has to say that there is no new model
                    said = f"This version does not build: {problem}"
                    server.status = "failed", said
                if not server.stopping.is_set():
                    print(said, flush=True)
            if server.stopping.wait(EVERY):
                return

    thread = threading.Thread(target=loop, daemon=True)
    thread.start()
    return thread


class _OutdatedError(Exception):
    """Somebody saved a newer version while this one was built."""


def _build(
    server: ViewerServer, target: str, settings: Sequence[str], check: bool, seen: dict[Path, tuple[int, ...]]
) -> str:
    """Replace the server's model, and say in one line what came out. ``seen`` is the version to build.

    It runs as a separate process, so changed code is really loaded again. The new file takes its place only
    when it is finished and checked.
    """
    assert server.model is not None
    command = [sys.executable, "-m", "frccad.cli.main", "validate" if check else "build", target, "--json"]
    command += [f"--out={server.model.parent / 'new'}", *(f"--set={s}" for s in settings)]
    concerns, message = _concerns(target), server.status[1]
    start = looked = time.monotonic()
    with subprocess.Popen(
        command, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, errors="replace"
    ) as child:
        while True:
            try:
                out, noise = child.communicate(timeout=0.2)
                break
            except subprocess.TimeoutExpired:
                now = time.monotonic()
            if server.stopping.is_set():
                _stop(child)
            elif now - looked > EVERY:
                looked, newer = now, stamp(target)
                changed = {f for f in newer.keys() | seen.keys() if newer.get(f) != seen.get(f)}
                if changed and (concerns(changed) or now - start > 5 * LONG):
                    _stop(child)
                    raise _OutdatedError
                server.status = "building", message + _so_far(now - start)
    try:
        answer: dict[str, Any] = json.loads(out)
    except ValueError:  # it was stopped, or Python itself broke down
        last = noise.strip().splitlines()[-1:] or [f"exit code {child.returncode}"]
        raise RuntimeError(f"it stopped without an answer. {last[0]}") from None
    if error := answer.get("error"):
        raise RuntimeError(error["message"] + (f"\n  at {error['where']}" if error["where"] else ""))
    Path(next(f for f in answer["files"] if f.endswith(".glb"))).replace(server.model)
    if not check:
        return f"{answer['design']}: {counted(answer['parts'], 'part')}. No checks were run"
    n = answer["counts"]
    errors, warnings = counted(n["error"], "error"), counted(n["warning"], "warning")
    return f"{answer['subject']}: {errors}, {counted(n['unresolved'], 'thing')} not checked, {warnings}"


def _concerns(target: str) -> Callable[[Iterable[Path]], bool]:
    """Tells whether a change makes the build of a design useless: in its own file, or in one that it names.

    Any other change waits for the end of the build: somebody may be at work on another design all the time.
    """
    own = text = None
    with contextlib.suppress(DesignError, OSError):
        if own := _path_of(target.partition(":")[0]):
            text = own.read_text("utf-8")
    if text is None:
        return any
    return lambda changed: any(f == own or re.search(rf"\b{re.escape(f.stem)}\b", text) for f in changed)


def _so_far(seconds: float) -> str:
    tens = int(seconds) // 10 * 10
    if tens < 20:
        return ""
    advice = (
        " If the design never ends, correct it and save it: then it starts again." if tens >= LONG else ""
    )
    return f" It has taken {tens} s so far.{advice}"


def _stop(child: subprocess.Popen[str]) -> None:
    child.terminate()  # so that it can stop its own helpers
    try:
        child.wait(3)
    except subprocess.TimeoutExpired:
        child.kill()


__all__ = ["described", "watch"]
