"""The interactive viewer and the automatic renderer. Both draw with the same code."""

from frccad.viewer.browser import BrowserError, BrowserNotFoundError, find_browser
from frccad.viewer.headless import (
    VIEWS,
    Section,
    View,
    close_up,
    contact_sheet,
    render,
    stop_rendering,
    travel,
)
from frccad.viewer.overlays import Overlay, viewer_extras, zones
from frccad.viewer.server import serve

__all__ = [
    "VIEWS", "BrowserError", "BrowserNotFoundError", "Overlay", "Section", "View", "close_up",
    "contact_sheet", "find_browser", "render", "serve", "stop_rendering", "travel", "viewer_extras", "zones",
]  # fmt: skip
