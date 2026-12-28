"""A private headless browser, controlled through the Chrome DevTools protocol.

Rendering uses whatever Chromium-based browser is already installed. It runs with its own temporary
profile, so the user's own browser windows and data are never touched.
"""

from __future__ import annotations

import contextlib
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
import threading
import time
from collections.abc import Iterator
from pathlib import Path
from typing import Any

from websockets.exceptions import ConnectionClosed
from websockets.sync.client import connect

_FLAGS = (
    "--headless=new",
    "--remote-debugging-port=0",
    "--no-first-run",
    "--no-default-browser-check",
    "--disable-extensions",
    "--disable-sync",
    "--disable-background-networking",
    "--disable-component-update",
    "--disable-dev-shm-usage",
    "--password-store=basic",  # these two avoid asking for access to the user's keychain
    "--use-mock-keychain",
    "--hide-scrollbars",
    "--mute-audio",
    "--enable-unsafe-swiftshader",  # lets WebGL run in software on a computer without a usable GPU
)
_MAC_APPS = ("Google Chrome", "Chromium", "Microsoft Edge", "Brave Browser")
_COMMANDS = (
    "google-chrome-stable", "google-chrome", "chromium", "chromium-browser", "microsoft-edge-stable",
    "microsoft-edge", "brave-browser",
)  # fmt: skip
_WINDOWS_APPS = (
    r"Google\Chrome\Application\chrome.exe", r"Chromium\Application\chrome.exe",
    r"Microsoft\Edge\Application\msedge.exe",
)  # fmt: skip


class BrowserError(RuntimeError):
    """The browser could not start, stopped, or reported an error from the page."""


class BrowserNotFoundError(BrowserError):
    """No Chromium-based browser is installed."""


def _candidates() -> Iterator[Path]:
    if sys.platform == "darwin":
        for folder in (Path("/Applications"), Path.home() / "Applications"):
            for app in _MAC_APPS:
                yield folder / f"{app}.app" / "Contents" / "MacOS" / app
    elif sys.platform == "win32":
        for variable in ("PROGRAMFILES", "PROGRAMFILES(X86)", "LOCALAPPDATA"):
            if root := os.environ.get(variable):
                yield from (Path(root) / app for app in _WINDOWS_APPS)
    for command in _COMMANDS:
        if found := shutil.which(command):
            yield Path(found)


def find_browser() -> Path:
    """The browser to use: ``$FRCCAD_BROWSER`` when set, otherwise the first installed one."""
    if chosen := os.environ.get("FRCCAD_BROWSER"):
        if not Path(chosen).is_file():
            raise BrowserNotFoundError(f"FRCCAD_BROWSER is set to {chosen}, which does not exist")
        return Path(chosen)
    for path in _candidates():
        if path.is_file():
            return path
    raise BrowserNotFoundError(
        "Rendering needs Google Chrome, Chromium or Microsoft Edge, and none was found. Install one "
        "(Fedora: 'sudo dnf install chromium'; Ubuntu: Chrome from google.com/chrome; Windows already has "
        "Edge), or set FRCCAD_BROWSER to the full path of its program."
    )


class Browser:
    """One browser process with one page. Use it in a ``with`` block, or call :meth:`close`.

    ``folder`` holds its temporary profile. Anything else put there is deleted with it.
    """

    def __init__(self, *, software: bool = False, timeout: float = 120) -> None:
        self.timeout = timeout
        self._lock = threading.Lock()
        self._last_id = 0
        self._session: str | None = None
        self._connection = contextlib.ExitStack()
        self.page_errors: list[str] = []
        flags = [*_FLAGS, *(["--use-angle=swiftshader"] if software else [])]
        if hasattr(os, "geteuid") and os.geteuid() == 0:
            flags.append("--no-sandbox")  # Chromium refuses to run as root with its sandbox, as in containers
        browser = find_browser()
        self.folder = Path(tempfile.mkdtemp(prefix="frccad-browser-"))
        keeper = str(Path(__file__).with_name("keeper.py"))
        command = [str(browser), *flags, f"--user-data-dir={self.folder}", "about:blank"]
        self._keeper = subprocess.Popen(
            [sys.executable, "-I", "-S", keeper, str(self.folder), *command], stdin=subprocess.PIPE
        )
        try:
            # No proxy, because a school network's proxy setting must not capture traffic to this computer.
            # No pings, because a browser busy with a large picture answers late, and that is not a failure.
            link = connect(self._address(browser), max_size=None, proxy=None, ping_interval=None)
            self._socket = self._connection.enter_context(link)
            target = self.send("Target.createTarget", url="about:blank")["targetId"]
            attached = self.send("Target.attachToTarget", targetId=target, flatten=True)
            self._session = attached["sessionId"]
            for domain in ("Page", "Runtime", "Inspector"):
                self.send(f"{domain}.enable")
        except BaseException:
            self.close()
            raise

    def _address(self, browser: Path) -> str:
        """Wait for the browser to say where it listens."""
        log, text = self.folder / "browser.log", ""
        deadline = time.monotonic() + 30
        while time.monotonic() < deadline:
            text = log.read_text("utf-8", errors="replace") if log.exists() else text
            if found := re.search(r"DevTools listening on (ws://\S+)", text):
                return found[1]
            if self._keeper.poll() is not None:
                break
            time.sleep(0.02)
        raise BrowserError(f"{browser} did not start. Its last messages were:\n{text[-1500:] or '(none)'}")

    def __enter__(self) -> Browser:
        return self

    def __exit__(self, *_: object) -> None:
        self.close()

    @property
    def alive(self) -> bool:
        return self._keeper.poll() is None

    def close(self) -> None:
        """Stop the browser and delete its profile. Calling this twice is harmless."""
        self._connection.close()
        if self._keeper.stdin and not self._keeper.stdin.closed:
            self._keeper.stdin.close()
        try:
            self._keeper.wait(10)
        except subprocess.TimeoutExpired:
            self._keeper.kill()

    # Talking to the page ----------------------------------------------------------------------------

    def send(self, method: str, **parameters: Any) -> dict[str, Any]:
        """Send one DevTools command and wait for its answer."""
        with self._lock:
            self._last_id += 1
            message: dict[str, Any] = {"id": self._last_id, "method": method, "params": parameters}
            if self._session:
                message["sessionId"] = self._session
            try:
                self._socket.send(json.dumps(message))
                deadline = time.monotonic() + self.timeout
                while True:
                    answer = json.loads(self._socket.recv(timeout=max(deadline - time.monotonic(), 0.01)))
                    if answer.get("id") == self._last_id:
                        break
                    self._note(answer)
            except TimeoutError:
                raise BrowserError(f"the browser did not answer {method} within {self.timeout:g} s") from None
            except ConnectionClosed:
                raise BrowserError("the browser stopped unexpectedly") from None
        if "error" in answer:
            raise BrowserError(f"{method}: {answer['error']['message']}")
        return answer["result"]

    def _note(self, event: dict[str, Any]) -> None:
        details = event.get("params", {})
        if event.get("method") == "Inspector.targetCrashed":
            raise BrowserError("the page crashed, probably because it ran out of memory")
        if event.get("method") == "Runtime.exceptionThrown":
            self.page_errors.append(_explain(details["exceptionDetails"]))
        if event.get("method") == "Runtime.consoleAPICalled" and details["type"] == "error":
            words = (str(a.get("value", a.get("description", ""))) for a in details["args"])
            self.page_errors.append(" ".join(words))

    def open(self, url: str, ready: str) -> None:
        """Go to a page and wait until the JavaScript expression ``ready`` is true."""
        self.page_errors.clear()
        self.send("Page.navigate", url=url)
        deadline = time.monotonic() + 30
        while not self.evaluate(f"Boolean({ready})"):
            if self.page_errors:
                raise BrowserError(f"the page failed to start: {self.page_errors[0]}")
            if time.monotonic() > deadline:
                raise BrowserError(f"the page at {url} did not become ready")
            time.sleep(0.02)

    def evaluate(self, expression: str) -> Any:
        """The value of a JavaScript expression. Promises are awaited, and errors are raised here."""
        answer = self.send("Runtime.evaluate", expression=expression, awaitPromise=True, returnByValue=True)
        if "exceptionDetails" in answer:
            raise BrowserError(_explain(answer["exceptionDetails"]))
        return answer["result"].get("value")


def _explain(details: dict[str, Any]) -> str:
    text = details.get("exception", {}).get("description") or details.get("text", "unknown page error")
    return text.partition("\n    at ")[0].removeprefix("Error: ")
