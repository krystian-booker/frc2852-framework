"""Runs a browser and guarantees that it ends. Started as a small separate process by ``browser.py``.

It stops the browser and deletes its temporary profile when standard input closes. The operating system
closes that pipe however the parent ends, so even a killed script leaves nothing behind.

Usage: ``python keeper.py <profile folder> <browser command...>``
"""

from __future__ import annotations

import contextlib
import shutil
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path


def main() -> int:
    profile, command = Path(sys.argv[1]), sys.argv[2:]
    signal.signal(signal.SIGINT, signal.SIG_IGN)  # Ctrl+C reaches the parent, which then closes our input
    with (profile / "browser.log").open("wb") as log:
        browser = subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=log, stderr=log)

    def stop_when_parent_ends() -> None:
        sys.stdin.buffer.read()
        browser.terminate()
        with contextlib.suppress(subprocess.TimeoutExpired):
            browser.wait(3)
        browser.kill()

    threading.Thread(target=stop_when_parent_ends, daemon=True).start()
    code = browser.wait()
    for _ in range(20):  # helper processes may hold files for a moment longer
        shutil.rmtree(profile, ignore_errors=True)
        if not profile.exists():
            break
        time.sleep(0.1)
    return code


if __name__ == "__main__":
    sys.exit(main())
