#!/usr/bin/env python3
"""reTerminal USB display daemon.

Holds the serial port open and serves a small local HTTP API:

    GET  /                 preview page
    GET  /status           device status (sensors, battery, counters) + link state
    GET  /info             device info
    GET  /screen.png       what the daemon believes is on the panel
    GET  /events           Server-Sent Events: button, connected, disconnected, rebooted
    POST /screen           body = image bytes; query: mode, dither, x, y, w, h
    POST /text             {"text": "...", "size": 64, "mode": "auto"}
    POST /html             {"html": "..."} or {"url": "..."}; optional "wait_ms", "mode"
    POST /led              {"on": true}
    POST /buzz             {"hz": 2700, "ms": 100}
    POST /refresh          {"mode": "full"}
    POST /clear

    daemon.py [--port 8787] [--bind 127.0.0.1] [--trmnl http://server:4567]
"""
from __future__ import annotations

import argparse
import io
import json
import logging
import queue
import struct
import os
import threading
import time
import zlib
from concurrent.futures import Future
from pathlib import Path
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse, urlsplit

import serial
from PIL import Image

import reterminal as rt

log = logging.getLogger("reterminal")

MODES = {"auto": rt.MODE_AUTO, "full": rt.MODE_FULL, "partial": rt.MODE_PARTIAL, "none": rt.MODE_NONE}
HEARTBEAT_S = 15
OFFLINE_AFTER_S = 60
STATE_DIR = Path(os.environ.get("XDG_STATE_HOME", Path.home() / ".local" / "state")) / "reterminal-usb"


class NotConnected(Exception):
    pass


class DeviceWorker(threading.Thread):
    """Owns the serial port. Everything that touches the device runs here."""

    def __init__(self, port: str | None, baud: int, full_every: int = 10,
                 state_file: Path | None = STATE_DIR / "screen.png"):
        super().__init__(daemon=True, name="device")
        self.port, self.baud, self.full_every = port, baud, full_every
        self.jobs: queue.Queue = queue.Queue()
        self.dev: rt.Device | None = None
        self.connected = threading.Event()
        self.info: dict = {}
        self.last_error = ""
        # What we believe is on the panel: L mode, only rt.GREY_LEVELS values.
        self.composite = Image.new("L", (rt.W, rt.H), 255)
        self.has_content = False
        self.state_file = state_file
        self._load_composite()
        self._lock = threading.Lock()
        self._subscribers: list[queue.Queue] = []
        self._last_io = 0.0
        self._offset = 0

    # -- public API (any thread) --
    def submit(self, fn, timeout: float = 60):
        if not self.connected.is_set():
            raise NotConnected(self.last_error or "device not connected")
        fut: Future = Future()
        self.jobs.put((fn, fut))
        return fut.result(timeout)

    def subscribe(self) -> queue.Queue:
        q: queue.Queue = queue.Queue(maxsize=100)
        with self._lock:
            self._subscribers.append(q)
        return q

    def unsubscribe(self, q: queue.Queue):
        with self._lock:
            if q in self._subscribers:
                self._subscribers.remove(q)

    def publish(self, event: dict):
        event.setdefault("ts", time.time())
        with self._lock:
            subs = list(self._subscribers)
        for q in subs:
            try:
                q.put_nowait(event)
            except queue.Full:
                pass

    def supports_grey(self) -> bool:
        return int((self.info or {}).get("proto", 0)) >= rt.GREY_PROTO

    def draw(self, img: Image.Image, mode=rt.MODE_AUTO, dither=True, x=0, y=0, w=rt.W, h=rt.H,
             grey=False) -> dict:
        """Render on this thread's caller, send on the device thread. grey:
        4-level full-screen draw (falls back to dithered 1bpp on a region or
        on firmware without grey support)."""
        if img.size != (w, h):
            img = rt.fit_image(img, (w, h))
        if grey and (x, y, w, h) == (0, 0, rt.W, rt.H) and self.supports_grey():
            q = rt.quantize_grey(img, dither)
            data = rt.to_grey2(q, dither=False)

            def grey_job(d: rt.Device):
                result = d.draw_grey(data, mode)
                with self._lock:
                    self.composite = q
                    self.has_content = True
                self._save_composite()
                return result

            return self.submit(grey_job, timeout=60)
        bits = rt.to_bits(img, dither or grey)

        def job(d: rt.Device):
            result = d.draw_bits(bits, x, y, w, h, mode)
            region = Image.frombytes("1", (w, h), bytes(b ^ 0xFF for b in bits))
            with self._lock:
                self.composite.paste(region.convert("L"), (x, y))
                self.has_content = True
            self._save_composite()
            return result

        return self.submit(job, timeout=60)

    def _load_composite(self):
        """Restore the last screen across daemon restarts."""
        if not self.state_file:
            return
        try:
            img = Image.open(self.state_file)
            if img.size == (rt.W, rt.H):
                self.composite = rt.quantize_grey(img, dither=False)
                self.has_content = True
        except (OSError, ValueError):
            pass

    def _save_composite(self):
        if not self.state_file:
            return
        try:
            self.state_file.parent.mkdir(parents=True, exist_ok=True)
            tmp = self.state_file.with_suffix(".tmp")
            with self._lock:
                self.composite.save(tmp, "PNG")
            tmp.replace(self.state_file)
        except OSError as e:
            log.warning("could not save screen state: %s", e)

    def clear_composite(self):
        with self._lock:
            self.composite = Image.new("L", (rt.W, rt.H), 255)
            self.has_content = False
        if self.state_file:
            self.state_file.unlink(missing_ok=True)

    def in_sync(self, d: rt.Device) -> bool | None:
        """Does the device framebuffer equal our composite? Call on the device
        thread. None when there is nothing to compare (nothing drawn yet, so
        the panel may show the boot screen) or the firmware predates FB_CRC.
        Other device errors (timeouts, reboots) propagate to _serve."""
        # Handle pending events first: a request after the offline banner
        # triggers T_ONLINE, and the restore it causes must happen before we
        # compare, or we report a transient mismatch.
        while d.events:
            self._handle_unsolicited(d.events.popleft())
        with self._lock:
            if not self.has_content:
                return None
            bits = rt.to_bits(self.composite, dither=False)  # threshold, as the firmware does
            grey = rt.to_grey2(self.composite, dither=False) \
                if self.supports_grey() and rt.has_grey(self.composite) else None
        try:
            if d.fb_crc() != zlib.crc32(bits):
                return False
            return grey is None or d.fb_crc(grey=True) == zlib.crc32(grey)
        except rt.DeviceError as e:
            if e.code == rt.ST_UNKNOWN:
                return None
            raise

    def screen_png(self) -> bytes:
        with self._lock:
            img = self.composite.copy()
        buf = io.BytesIO()
        img.save(buf, "PNG")
        return buf.getvalue()

    # -- device thread --
    def run(self):
        while True:
            try:
                self._connect()
                self._serve()
            except (serial.SerialException, OSError) as e:
                self._disconnected(f"serial: {e}")
            except rt.DeviceError as e:
                self._disconnected(str(e))
            except Exception as e:  # noqa: BLE001 - the thread must survive anything
                log.exception("device thread error")
                self._disconnected(f"{type(e).__name__}: {e}")
            time.sleep(2)

    def _connect(self):
        port = self.port or rt.find_port()
        d = rt.Device(port, self.baud, timeout=10)
        d.open()
        time.sleep(0.2)
        try:
            self.info = d.info()
        except rt.DeviceError:
            # Board was mid-boot (e.g. just plugged in). request() may already
            # have consumed its HELLO; otherwise wait for it once.
            if d.hello:
                self.info = d.hello
            else:
                f = d.read_frame(8)
                if not f or f.type != rt.T_HELLO:
                    d.close()
                    raise
                self.info = json.loads(f.text)
        self.dev = d
        self._configure()
        self.connected.set()
        self.last_error = ""
        log.info("connected to %s on %s", self.info.get("mac"), port)
        self.publish({"type": "connected", "info": self.info})
        banner = any(f.type == rt.T_ONLINE for f in d.events)
        # One redraw covers both our saved screen and a leftover offline banner.
        d.events = type(d.events)(f for f in d.events if f.type != rt.T_ONLINE)
        self._restore(clear_banner=banner)

    @staticmethod
    def _utc_offset_min() -> int:
        return -time.altzone // 60 if time.localtime().tm_isdst > 0 else -time.timezone // 60

    def _configure(self):
        self._offset = self._utc_offset_min()
        self.dev.set_time()
        self.dev.set_config(self.full_every, OFFLINE_AFTER_S, self._offset)
        self._last_io = time.monotonic()

    def _restore(self, clear_banner: bool = False):
        """Redraw our composite after a reboot, a restart or the offline banner.
        With no saved content, repaint only to remove the banner."""
        with self._lock:
            if not self.has_content and not clear_banner:
                return
            img = self.composite.copy()
        if self.supports_grey() and rt.has_grey(img):
            self.dev.draw_grey(rt.to_grey2(img, dither=False), mode=rt.MODE_FULL)
        else:
            self.dev.draw_bits(rt.to_bits(img, dither=False), mode=rt.MODE_FULL)
        log.info("restored screen")

    def _disconnected(self, why: str):
        if self.connected.is_set():
            log.warning("device disconnected: %s", why)
            self.publish({"type": "disconnected", "reason": why})
        self.connected.clear()
        self.last_error = why
        if self.dev:
            try:
                self.dev.close()
            except Exception:
                pass
        self.dev = None
        # Fail queued jobs rather than leaving callers hanging.
        while True:
            try:
                _, fut = self.jobs.get_nowait()
            except queue.Empty:
                break
            fut.set_exception(NotConnected(why))

    def _serve(self):
        d = self.dev
        while True:
            try:
                fn, fut = self.jobs.get(timeout=0.05)
            except queue.Empty:
                fn = None
            if fn:
                if not fut.set_running_or_notify_cancel():
                    continue
                try:
                    fut.set_result(fn(d))
                except rt.DeviceError as e:
                    fut.set_exception(e)
                    if "rebooted" in str(e):
                        self._handle_reboot(d.hello)
                except (serial.SerialException, OSError) as e:
                    fut.set_exception(NotConnected(str(e)))
                    raise
                except Exception as e:  # noqa: BLE001 - surface to the HTTP caller
                    fut.set_exception(e)
                self._last_io = time.monotonic()
            else:
                f = d.read_frame(0)
                if f:
                    self._handle_unsolicited(f)
                elif time.monotonic() - self._last_io > HEARTBEAT_S:
                    if self._utc_offset_min() != self._offset:  # DST change
                        self._configure()
                    else:
                        d.ping()
                    self._last_io = time.monotonic()
            while d.events:
                self._handle_unsolicited(d.events.popleft())

    def _handle_unsolicited(self, f: rt.Frame):
        if f.type == rt.T_EVENT_BUTTON:
            if len(f.payload) < 4:
                log.warning("ignoring short button frame: %r", f.payload)
                return
            key, kind, ms = struct.unpack("<BBH", f.payload[:4])
            self.publish({"type": "button", "key": rt.KEY_NAMES.get(key, key), "long": bool(kind), "ms": ms})
        elif f.type == rt.T_HELLO:
            self._handle_reboot(json.loads(f.text))
        elif f.type == rt.T_LOG:
            log.warning("device: %s", f.text)
        elif f.type == rt.T_ONLINE:
            log.info("device was showing the offline banner; restoring")
            self._last_io = time.monotonic()
            self._restore(clear_banner=True)

    def _handle_reboot(self, hello: dict | None):
        log.warning("device rebooted")
        self.publish({"type": "rebooted", "info": hello})
        self._configure()
        self._restore()


# ---- HTML rendering (Playwright is not thread-safe: one thread owns it) ----

class HtmlRenderer(threading.Thread):
    def __init__(self):
        super().__init__(daemon=True, name="html")
        self.jobs: queue.Queue = queue.Queue()

    def render(self, html: str | None = None, url: str | None = None, wait_ms: int = 0,
               size=(rt.W, rt.H)) -> Image.Image:
        fut: Future = Future()
        self.jobs.put(((html, url, wait_ms, size), fut))
        return fut.result(60)

    def run(self):
        try:
            from playwright.sync_api import sync_playwright
        except ImportError:
            err = RuntimeError("playwright not installed: pip install playwright && playwright install chromium-headless-shell")
            while True:
                _, fut = self.jobs.get()
                fut.set_exception(err)
        with sync_playwright() as p:
            browser = None
            while True:
                (html, url, wait_ms, size), fut = self.jobs.get()
                try:
                    if browser is None or not browser.is_connected():
                        browser = p.chromium.launch()
                    page = browser.new_page(viewport={"width": size[0], "height": size[1]})
                    try:
                        if url:
                            page.goto(url, wait_until="networkidle", timeout=30000)
                        else:
                            page.set_content(html or "", wait_until="networkidle", timeout=30000)
                        if wait_ms:
                            page.wait_for_timeout(min(wait_ms, 10000))
                        png = page.screenshot()
                    finally:
                        page.close()
                    fut.set_result(Image.open(io.BytesIO(png)))
                except Exception as e:  # noqa: BLE001
                    fut.set_exception(e)


# ---- HTTP ----------------------------------------------------------------

PREVIEW_PAGE = """<!doctype html><meta charset=utf-8><title>reTerminal</title>
<style>body{font:14px system-ui;margin:24px;background:#f4f4f4}img{border:1px solid #999;background:#fff;
image-rendering:pixelated;max-width:100%}pre{background:#fff;padding:8px;border:1px solid #ddd}</style>
<h2>reTerminal USB display</h2><img id=s src=/screen.png width=800 height=480>
<h3>Status</h3><pre id=st>loading</pre><h3>Events</h3><pre id=ev></pre>
<script>
async function st(){try{document.getElementById('st').textContent=JSON.stringify(await (await fetch('/status')).json(),null,1)}catch(e){}}
st();setInterval(st,10000);
const es=new EventSource('/events');es.onmessage=e=>{const p=document.getElementById('ev');
p.textContent=e.data+'\\n'+p.textContent;document.getElementById('s').src='/screen.png?'+Date.now()};
</script>"""


LOOPBACK_NAMES = frozenset({"localhost", "127.0.0.1", "::1"})


def _hostname(value: str | None) -> str | None:
    """'127.0.0.1:8787' / '[::1]:8787' / 'http://localhost:8787' -> hostname."""
    if not value:
        return None
    try:
        return urlsplit(value if "//" in value else "//" + value).hostname
    except ValueError:
        return None


def make_handler(worker: DeviceWorker, renderer: HtmlRenderer, max_body: int = 20 << 20,
                 allowed_hosts: frozenset[str] | None = LOOPBACK_NAMES):
    """allowed_hosts: names accepted in Host/Origin headers. Blocks other web
    pages (CSRF) and DNS rebinding from driving the daemon. None disables the
    Host check (LAN bind); Origin must then still match Host."""
    class Handler(BaseHTTPRequestHandler):
        server_version = "reterminal/0.2"

        def log_message(self, fmt, *args):
            log.debug("%s %s", self.address_string(), fmt % args)

        # -- helpers --
        def _send(self, code: int, body: bytes, ctype="application/json"):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def _json(self, code: int, obj):
            self._send(code, json.dumps(obj).encode())

        def _body(self) -> bytes:
            n = int(self.headers.get("Content-Length") or 0)
            if n > max_body:
                raise ValueError(f"body too large ({n} bytes)")
            return self.rfile.read(n) if n else b""

        def _jbody(self) -> dict:
            raw = self._body()
            return json.loads(raw) if raw else {}

        def _mode(self, value) -> int:
            if value is None:
                return rt.MODE_AUTO
            if str(value) not in MODES:
                raise ValueError(f"mode must be one of {', '.join(MODES)}")
            return MODES[str(value)]

        def _run(self, fn):
            try:
                self._json(200, fn())
            except NotConnected as e:
                self._json(503, {"error": "device not connected", "detail": str(e)})
            except (ValueError, KeyError, json.JSONDecodeError, Image.UnidentifiedImageError) as e:
                self._json(400, {"error": str(e)})
            except rt.DeviceError as e:
                self._json(502, {"error": str(e)})
            except TimeoutError:
                self._json(504, {"error": "timeout"})
            except Exception as e:  # noqa: BLE001
                log.exception("request failed")
                self._json(500, {"error": f"{type(e).__name__}: {e}"})

        # -- routes --
        def _forbidden(self) -> bool:
            host = _hostname(self.headers.get("Host"))
            if allowed_hosts is not None and host not in allowed_hosts:
                self._json(403, {"error": f"host {host!r} not allowed"})
                return True
            origin = self.headers.get("Origin")
            if origin is not None:
                o = _hostname(origin)
                ok = o in allowed_hosts if allowed_hosts is not None else o == host
                if not ok:
                    self._json(403, {"error": f"cross-origin request from {origin!r} refused"})
                    return True
            return False

        def do_GET(self):
            if self._forbidden():
                return
            path = urlparse(self.path).path
            if path == "/":
                self._send(200, PREVIEW_PAGE.encode(), "text/html; charset=utf-8")
            elif path == "/screen.png":
                self._send(200, worker.screen_png(), "image/png")
            elif path == "/status":
                def status():
                    out = {"connected": worker.connected.is_set(), "last_error": worker.last_error}
                    if worker.connected.is_set():
                        out["device"], out["in_sync"] = worker.submit(lambda d: (d.status(), worker.in_sync(d)))
                    return out
                self._run(status)
            elif path == "/info":
                self._run(lambda: worker.submit(lambda d: d.info()))
            elif path == "/events":
                self._events()
            else:
                self._json(404, {"error": "not found"})

        def do_POST(self):
            if self._forbidden():
                return
            url = urlparse(self.path)
            q = {k: v[-1] for k, v in parse_qs(url.query).items()}
            path = url.path
            if path == "/screen":
                def screen():
                    body = self._body()
                    if not body:
                        raise ValueError("empty body: POST the image bytes")
                    img = Image.open(io.BytesIO(body))
                    x, y = int(q.get("x", 0)), int(q.get("y", 0))
                    w, h = int(q.get("w", rt.W - x)), int(q.get("h", rt.H - y))
                    return worker.draw(img, self._mode(q.get("mode")), q.get("dither", "1") != "0", x, y, w, h,
                                       grey=q.get("grey", "0") == "1")
                self._run(screen)
            elif path == "/text":
                def text():
                    b = self._jbody()
                    img = rt.render_text(str(b["text"]), int(b.get("size", 64)))
                    return worker.draw(img, self._mode(b.get("mode")), dither=False)
                self._run(text)
            elif path == "/html":
                def html():
                    b = self._jbody()
                    if not (b.get("html") or b.get("url")):
                        raise ValueError("need 'html' or 'url'")
                    if b.get("url") and urlsplit(str(b["url"])).scheme not in ("http", "https"):
                        raise ValueError("url must be http or https")
                    img = renderer.render(b.get("html"), b.get("url"), int(b.get("wait_ms", 0)))
                    return worker.draw(img, self._mode(b.get("mode")), dither=bool(b.get("dither", True)),
                                       grey=bool(b.get("grey", False)))
                self._run(html)
            elif path == "/led":
                def led():
                    on = bool(self._jbody().get("on", True))
                    worker.submit(lambda d: d.led(on))
                    return {"ok": True}
                self._run(led)
            elif path == "/buzz":
                def buzz():
                    b = self._jbody()
                    worker.submit(lambda d: d.buzz(int(b.get("hz", 2700)), int(b.get("ms", 100))))
                    return {"ok": True}
                self._run(buzz)
            elif path == "/refresh":
                def refresh():
                    mode = self._mode(self._jbody().get("mode", "full"))
                    worker.submit(lambda d: d.refresh(mode))
                    return {"ok": True}
                self._run(refresh)
            elif path == "/clear":
                def clear():
                    def job(d):
                        d.clear()
                        worker.clear_composite()  # same job: no draw can slip in between
                    worker.submit(job)
                    return {"ok": True}
                self._run(clear)
            else:
                self._json(404, {"error": "not found"})

        def _events(self):
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            q = worker.subscribe()
            try:
                self.wfile.write(b": connected\n\n")
                self.wfile.flush()
                while True:
                    try:
                        ev = q.get(timeout=20)
                        self.wfile.write(f"data: {json.dumps(ev)}\n\n".encode())
                    except queue.Empty:
                        self.wfile.write(b": keepalive\n\n")
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError):
                pass
            finally:
                worker.unsubscribe(q)

    return Handler


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--serial", help="serial port (default: first /dev/cu.usbserial-*)")
    ap.add_argument("--baud", type=int, default=1000000)
    ap.add_argument("--bind", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8787)
    ap.add_argument("--full-every", type=int, default=10, choices=range(1, 1001), metavar="1-1000")
    ap.add_argument("--allow-host", action="append", default=[], metavar="NAME",
                    help="extra hostname accepted in Host/Origin (e.g. this Mac's LAN name)")
    ap.add_argument("--trmnl", metavar="URL", help="act as a TRMNL device for this BYOS server")
    ap.add_argument("-v", "--verbose", action="store_true")
    args = ap.parse_args(argv)
    logging.basicConfig(level=logging.DEBUG if args.verbose else logging.INFO,
                        format="%(asctime)s %(levelname)s %(name)s: %(message)s")
    for noisy in ("PIL", "asyncio"):
        logging.getLogger(noisy).setLevel(logging.INFO)

    worker = DeviceWorker(args.serial, args.baud, args.full_every)
    worker.start()
    renderer = HtmlRenderer()
    renderer.start()
    if args.trmnl:
        from trmnl_bridge import TrmnlBridge
        TrmnlBridge(args.trmnl, worker).start()

    loopback = args.bind in LOOPBACK_NAMES
    allowed = LOOPBACK_NAMES | set(args.allow_host) if (loopback or args.allow_host) else None
    if not loopback:
        log.warning("listening on %s: anyone on the network can drive the display "
                    "and read /screen.png", args.bind)
    httpd = ThreadingHTTPServer((args.bind, args.port), make_handler(worker, renderer, allowed_hosts=allowed))
    httpd.daemon_threads = True
    log.info("listening on http://%s:%d", args.bind, args.port)
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
