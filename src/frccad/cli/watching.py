"""Build a design for the viewer, and build it again whenever one of its files is saved."""

from __future__ import annotations

import contextlib
import json
import subprocess
import sys
import threading
from collections.abc import Sequence
from pathlib import Path
from typing import Any

from frccad.checks.geometry import counted
from frccad.design import project_root, source_folder
from frccad.viewer.server import ViewerServer

EVERY = 0.7  # seconds between looks


def _stamp(folders: list[Path]) -> dict[Path, int]:
    out = {}
    for f in (f for folder in folders for kind in ("*.py", "*.yaml", "*.csv") for f in folder.rglob(kind)):
        with contextlib.suppress(FileNotFoundError):  # an editor may replace it at this moment
            out[f] = f.stat().st_mtime_ns
    return out


def described(target: str, settings: Sequence[str]) -> str:
    return f"{target} with {', '.join(settings)}" if settings else target


def watch(server: ViewerServer, target: str, settings: Sequence[str], *, check: bool) -> threading.Thread:
    """Build ``server.model`` now, and again after each change to the design, the team files or the seasons.

    The server knows how that goes at every moment, so the page never takes an older model for the newest. The
    model's file belongs to this viewer alone, so what other commands write is never shown. The thread ends
    with the server.
    """
    own, root = source_folder(target), project_root()
    folders = [f for f in {own, root / "designs", root / "team", root / "seasons"} if f and f.is_dir()]
    building = f"Building {described(target, settings)}."
    server.status = "building", building

    def loop() -> None:
        seen: dict[Path, int] | None = None
        why = ""
        while True:
            now = _stamp(folders)
            if now != seen:
                if seen:
                    changed = sorted(f.name for f in now.keys() | seen.keys() if now.get(f) != seen.get(f))
                    why = f"{', '.join(changed[:3])} changed. "
                    print(f"\n{why.strip()}", flush=True)
                seen = now
                server.status = "building", why + building
                try:
                    said = _build(server, target, settings, check)
                    server.status = "ready", ""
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


def _build(server: ViewerServer, target: str, settings: Sequence[str], check: bool) -> str:
    """Replace the server's model, and say in one line what came out.

    It runs as a separate process, so changed code is really loaded again. The new file takes its place only
    when it is finished and checked.
    """
    assert server.model is not None
    command = [sys.executable, "-m", "frccad.cli.main", "validate" if check else "build", target, "--json"]
    command += [f"--out={server.model.parent / 'new'}", *(f"--set={s}" for s in settings)]
    with subprocess.Popen(
        command, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, errors="replace"
    ) as child:
        while True:
            try:
                out, noise = child.communicate(timeout=0.2)
                break
            except subprocess.TimeoutExpired:
                if server.stopping.is_set():
                    child.terminate()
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


__all__ = ["described", "watch"]
