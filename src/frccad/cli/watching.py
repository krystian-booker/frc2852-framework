"""Rebuild a design's model whenever one of its files is saved."""

from __future__ import annotations

import subprocess
import threading
import time
from pathlib import Path

from frccad.design import project_root, source_folder

EVERY = 0.7  # seconds between looks


def _stamp(folders: list[Path]) -> dict[Path, int]:
    files = (f for folder in folders for kind in ("*.py", "*.yaml", "*.csv") for f in folder.rglob(kind))
    return {f: f.stat().st_mtime_ns for f in files if f.exists()}


def watch(target: str, command: list[str]) -> threading.Thread:
    """Run ``command`` now, and again after each change to the design, the team files or the seasons.

    It runs as a separate process, so changed code is really loaded again, and an error in a half-written
    file is printed without stopping the viewer.
    """
    root = project_root()
    own = source_folder(target)
    folders = [f for f in {own, root / "designs", root / "team", root / "seasons"} if f and f.is_dir()]

    def loop() -> None:
        seen: dict[Path, int] = {}
        while True:
            now = _stamp(folders)
            if now != seen:
                changed = [f.name for f in now if seen.get(f) != now[f]] if seen else []
                if changed:
                    print(f"\n{', '.join(changed[:3])} changed", flush=True)
                seen = now
                done = subprocess.run(command, capture_output=True, text=True, check=False)
                lines = (done.stdout or done.stderr).strip().splitlines()
                print("\n".join(lines[:2]) if done.returncode != 2 else done.stderr, flush=True)
            time.sleep(EVERY)

    thread = threading.Thread(target=loop, daemon=True)
    thread.start()
    return thread


__all__ = ["watch"]
