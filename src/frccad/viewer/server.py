"""A small web server for the interactive viewer and one GLB file. It answers this computer only."""

from __future__ import annotations

import json
import os
import secrets
import threading
import time
import webbrowser
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Literal
from urllib.parse import unquote, urlsplit

STATIC = Path(__file__).parent / "static"
# Written out because Windows can be configured to call .js files plain text, which browsers refuse to run.
_TYPES = {
    ".html": "text/html; charset=utf-8",
    ".js": "text/javascript; charset=utf-8",
    ".css": "text/css; charset=utf-8",
    ".svg": "image/svg+xml",
}
_POLL_SECONDS = 0.25
DEFAULT_PORT = 2852


class ViewerServer(ThreadingHTTPServer):
    """Serves in a background thread from the moment it is made. ``model`` may be changed at any time.

    ``status`` is a phase and a message from whoever makes the model. The page shows both, so nobody takes
    an older model for the newest one. ``id`` tells a page that was left open that this is another viewer.
    """

    daemon_threads = True
    allow_reuse_address = os.name != "nt"  # on Windows this would let two servers share one port
    request_queue_size = 128  # the page asks for many files at once, and a queue of 5 loses some of them

    def __init__(self, model: Path | None = None, port: int = 0) -> None:
        super().__init__(("127.0.0.1", port), _Handler)
        self.model = model
        self.id = secrets.token_hex(4)
        self.status: tuple[Literal["building", "failed", "ready"], str] = ("ready", "")
        self.stopping = threading.Event()
        self._thread = threading.Thread(target=self.serve_forever, args=(0.05,), daemon=True)
        self._thread.start()

    @property
    def url(self) -> str:
        return f"http://127.0.0.1:{self.server_port}/"

    def version(self) -> str:
        """Changes whenever the model file is replaced. Empty while there is no file."""
        try:
            info = (self.model or Path("/nonexistent")).stat()
        except OSError:
            return ""
        return f"{info.st_mtime_ns}-{info.st_size}"

    def state(self) -> dict[str, Any]:
        """What the page has to know: is the model the newest, which one is it, and when was it made."""
        (phase, message), version = self.status, self.version()
        return {
            "viewer": self.id, "phase": phase, "message": message, "version": version,
            "built": int(version.partition("-")[0] or 0) / 1e9,
        }  # fmt: skip

    def close(self) -> None:
        self.stopping.set()
        self.shutdown()
        self.server_close()

    def handle_error(self, request: object, client_address: object) -> None:
        """A closed browser tab is normal, so say nothing about dropped connections."""


class _Handler(BaseHTTPRequestHandler):
    server: ViewerServer  # pyright: ignore[reportIncompatibleVariableOverride] - only it makes handlers
    protocol_version = "HTTP/1.1"

    def do_GET(self) -> None:
        if self.server.stopping.is_set():  # a connection from before: the browser then asks the next viewer
            self.close_connection = True
            return
        # Refusing other host names stops a web page elsewhere from reading the CAD through DNS tricks.
        if self.headers.get("Host", "").rpartition(":")[0] not in {"127.0.0.1", "localhost"}:
            self._send(HTTPStatus.FORBIDDEN, b"open the viewer as http://127.0.0.1", "text/plain")
            return
        path = unquote(urlsplit(self.path).path)
        if path == "/model.glb":
            self._send_model()
        elif path == "/events":
            self._send_events()
        else:
            self._send_static(path)

    def _send_static(self, path: str) -> None:
        file = (STATIC / (path.lstrip("/") or "index.html")).resolve()
        if file.is_relative_to(STATIC.resolve()) and file.is_file() and file.suffix in _TYPES:
            self._send(HTTPStatus.OK, file.read_bytes(), _TYPES[file.suffix])
        else:
            self._send(HTTPStatus.NOT_FOUND, b"not found", "text/plain")

    def _send_model(self) -> None:
        try:
            data = (self.server.model or Path("/nonexistent")).read_bytes()
        except OSError:
            self._send(HTTPStatus.NOT_FOUND, f"{self.server.model} does not exist yet".encode(), "text/plain")
            return
        self._send(HTTPStatus.OK, data, "model/gltf-binary")

    def _send_events(self) -> None:
        """Tell the page the state, now and after every change."""
        self.send_response(HTTPStatus.OK)
        self.send_header("Content-Type", "text/event-stream")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Connection", "close")
        self.end_headers()
        self.close_connection = True
        sent, last = {}, 0.0
        try:
            while not self.server.stopping.is_set():
                state, now = self.server.state(), time.monotonic()
                if state != sent:
                    self.wfile.write(f"event: state\ndata: {json.dumps(state)}\n\n".encode())
                    sent, last = state, now
                elif now - last > 10:  # a comment line, so that a closed tab is noticed
                    self.wfile.write(b": still here\n\n")
                    last = now
                self.server.stopping.wait(_POLL_SECONDS)
        except OSError:
            return

    def _send(self, status: HTTPStatus, body: bytes, kind: str) -> None:
        self.send_response(status)
        self.send_header("Content-Type", kind)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, format: str, *args: object) -> None:
        """Requests are not interesting."""


def start(model: Path, port: int = DEFAULT_PORT) -> ViewerServer:
    """A server for one model, on a free port when somebody else has this one."""
    try:
        return ViewerServer(model, port)
    except OSError:
        return ViewerServer(model)


def keep_open(server: ViewerServer, showing: str, *, open_browser: bool = True) -> None:
    """Say where the page is, open it, and serve it until Ctrl+C."""
    print(f"Viewer: {server.url}  (showing {showing}; press Ctrl+C to stop)", flush=True)
    if open_browser:
        webbrowser.open(server.url)
    try:
        server.stopping.wait()
    except KeyboardInterrupt:
        pass
    finally:
        server.close()


def serve(glb: Path, *, port: int = DEFAULT_PORT, open_browser: bool = True) -> None:
    """Show a GLB file and reload the page whenever the file is replaced. Runs until Ctrl+C.

    The file does not have to exist yet. If the port is taken, a free one is used and printed.
    """
    keep_open(start(Path(glb).resolve(), port), str(glb), open_browser=open_browser)
