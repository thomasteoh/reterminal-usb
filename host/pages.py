"""Rotate through a list of pages on the display; buttons page through them.

pages.json:

    {
      "interval_s": 300,
      "pages": [
        {"url": "http://localhost:3000/dashboard", "wait_ms": 500},
        {"html": "<h1 style='font-size:120px'>Hello</h1>"},
        {"image": "~/Pictures/frame.png", "grey": true},
        {"text": "Back at 3pm", "size": 96},
        {"url": "http://localhost:8123/weather", "interval_s": 60}
      ]
    }

Each page may set "interval_s" (how long it stays up), "grey" (4-level
grey, full refresh), "dither" (default true) and "mode". Buttons: left =
previous, green = next, middle = redraw the current page now. A page that
fails to render is skipped (logged), so one dead URL does not stop the rotation.
The file is re-read when it changes.
"""
from __future__ import annotations

import json
import logging
import threading
from pathlib import Path

from PIL import Image

import reterminal as rt

log = logging.getLogger("reterminal.pages")

MODES = {"auto": rt.MODE_AUTO, "full": rt.MODE_FULL, "partial": rt.MODE_PARTIAL}


def load_pages(path: Path) -> dict:
    cfg = json.loads(path.read_text())
    if not isinstance(cfg, dict) or not isinstance(cfg.get("pages"), list) or not cfg["pages"]:
        raise ValueError(f"{path}: needs a non-empty \"pages\" list")
    for i, page in enumerate(cfg["pages"]):
        kinds = [k for k in ("url", "html", "image", "text") if k in page]
        if len(kinds) != 1:
            raise ValueError(f"{path}: page {i} needs exactly one of url, html, image, text")
        if "mode" in page and page["mode"] not in MODES:
            raise ValueError(f"{path}: page {i} mode must be one of {', '.join(MODES)}")
    return cfg


class PageRotator(threading.Thread):
    def __init__(self, path: str | Path, worker, renderer):
        super().__init__(daemon=True, name="pages")
        self.path = Path(path).expanduser()
        self.worker, self.renderer = worker, renderer
        self.cfg = load_pages(self.path)  # fail at startup on a bad file
        self._mtime = self.path.stat().st_mtime
        self.index = 0
        self.wake = threading.Event()
        self.stop = threading.Event()
        self._step = 0  # set by buttons: -1 previous, +1 next, 0 redraw

    def render(self, page: dict) -> Image.Image:
        if "url" in page or "html" in page:
            return self.renderer.render(page.get("html"), page.get("url"), int(page.get("wait_ms", 0)))
        if "image" in page:
            return Image.open(Path(page["image"]).expanduser())
        return rt.render_text(str(page["text"]), int(page.get("size", 64)))

    def show(self, i: int) -> bool:
        page = self.cfg["pages"][i]
        try:
            img = self.render(page)
            result = self.worker.draw(img, MODES[page.get("mode", "auto")], dither=bool(page.get("dither", True)),
                                      grey=bool(page.get("grey", False)))
            log.info("page %d/%d: %s", i + 1, len(self.cfg["pages"]), result)
            return True
        except Exception as e:  # noqa: BLE001 - a bad page must not stop the rotation
            log.warning("page %d failed: %s", i + 1, e)
            return False

    def _reload_if_changed(self):
        try:
            mtime = self.path.stat().st_mtime
            if mtime != self._mtime:
                self.cfg = load_pages(self.path)
                self._mtime = mtime
                self.index %= len(self.cfg["pages"])
                log.info("reloaded %s (%d pages)", self.path, len(self.cfg["pages"]))
        except (OSError, ValueError) as e:
            log.warning("keeping the old pages: %s", e)

    def _on_button(self, q):
        while not self.stop.is_set():
            ev = q.get()
            if ev.get("type") != "button" or ev.get("kind") not in ("short", "long", "double"):
                continue
            self._step = {"left": -1, "green": 1}.get(ev.get("key"), 0)
            self.wake.set()

    def run(self):
        threading.Thread(target=self._on_button, args=(self.worker.subscribe(),), daemon=True).start()
        while not self.stop.is_set():
            if not self.worker.connected.wait(5):
                continue
            self._reload_if_changed()
            pages = self.cfg["pages"]
            # Skip failing pages, but give up after one full round.
            for _ in range(len(pages)):
                if self.show(self.index):
                    break
                self.index = (self.index + 1) % len(pages)
            interval = int(pages[self.index].get("interval_s", self.cfg.get("interval_s", 300)))
            if self.wake.wait(max(interval, 5)):
                self.wake.clear()
                self.index = (self.index + self._step) % len(pages)
            else:
                self.index = (self.index + 1) % len(pages)
