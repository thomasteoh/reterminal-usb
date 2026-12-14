"""Act as a TRMNL device for a BYOS server (LaraPaper, Terminus, ...), over USB.

Implements the device side of the TRMNL API as the official firmware does
(lib/trmnl/src/api-client/request_headers.cpp in usetrmnl/trmnl-firmware):

    GET /api/setup    headers ID (MAC), Model, FW-Version, Width, Height
                      -> {"status": 200, "api_key": ..., "friendly_id": ...}
    GET /api/display  headers ID, Access-Token, Refresh-Rate, Battery-Voltage, ...
                      -> {"status": 0, "image_url", "filename", "refresh_rate", "reset_firmware"}
                         status 202: device not registered yet (poll again soon)

A new image is fetched only when "filename" changes. A button press (short,
long or double; not hold/repeat) triggers an immediate /api/display call, which
advances the server playlist, as a button press does on TRMNL hardware.

With firmware 0.5+ the bridge also gives the device the server URL and API
key, so the device can poll the server over Wi-Fi by itself while the host is
away (its offline "wifi" mode; Wi-Fi credentials are set separately with
`reterminal.py wifi`). Both use the same identity, never at the same time.
"""
from __future__ import annotations

import io
import json
import logging
import os
import threading
import time
import urllib.error
import urllib.request
import zlib
from pathlib import Path

from PIL import Image

import reterminal as rt

log = logging.getLogger("reterminal.trmnl")

FW_VERSION = "1.6.10"   # what we report; servers gate features on it
MODEL = "reterminal_e1001"
# LaraPaper picks the device model (size, bit depth, palettes) from this
# header at auto-join; seeed_e1001 is its 800x480 2-bit model for this panel.
MODEL_ID = "seeed_e1001"
STATE_FILE = Path(os.environ.get("XDG_CONFIG_HOME", Path.home() / ".config")) / "reterminal-usb" / "trmnl.json"
FAST_POLL_S = 30        # not registered / server error
TRIGGER_KINDS = ("short", "long", "double")  # button kinds that fetch the next screen
MIN_REFRESH_S = 30
MAX_REFRESH_S = 24 * 3600


class TrmnlBridge(threading.Thread):
    def __init__(self, base_url: str, worker, state_file: Path = STATE_FILE, http_timeout: float = 30,
                 provision_device: bool = True):
        super().__init__(daemon=True, name="trmnl")
        self.base = base_url.rstrip("/")
        self.worker = worker
        self.state_file = state_file
        self.http_timeout = http_timeout
        self.api_key: str | None = self._load_state().get("api_key")
        self.last_filename: str | None = None
        self.refresh_rate = 900  # last rate the server gave; sent back as Refresh-Rate
        self.wake = threading.Event()
        self.stop = threading.Event()
        self.provision_device = provision_device
        self._provisioned = None  # (connection, url, key) last given to the device

    # -- persistence (api_key per server) --
    def _load_state(self) -> dict:
        try:
            return json.loads(self.state_file.read_text()).get(self.base, {})
        except (OSError, ValueError):
            return {}

    def _save_state(self, state: dict):
        try:
            all_state = json.loads(self.state_file.read_text())
        except (OSError, ValueError):
            all_state = {}
        all_state[self.base] = state
        self.state_file.parent.mkdir(parents=True, exist_ok=True)
        tmp = self.state_file.with_suffix(".tmp")
        tmp.write_text(json.dumps(all_state, indent=2))
        os.chmod(tmp, 0o600)  # holds the device's api_key
        tmp.replace(self.state_file)

    # -- HTTP --
    def _get(self, path: str, headers: dict) -> tuple[int, bytes]:
        url = path if path.startswith(("http://", "https://")) else self.base + path
        req = urllib.request.Request(url, headers={k: str(v) for k, v in headers.items()})
        try:
            with urllib.request.urlopen(req, timeout=self.http_timeout) as r:
                return r.status, r.read()
        except urllib.error.HTTPError as e:
            return e.code, e.read()

    def _mac(self) -> str:
        return self.worker.info.get("mac", "")

    def _battery_v(self) -> float:
        try:
            return round(self.worker.submit(lambda d: d.status())["battery_mv"] / 1000, 2)
        except Exception:  # noqa: BLE001 - battery is informational
            return 0.0

    # -- protocol --
    def setup(self) -> bool:
        code, body = self._get("/api/setup", {
            "ID": self._mac(), "Model": MODEL, "Model-Id": MODEL_ID, "FW-Version": FW_VERSION,
            "Width": rt.W, "Height": rt.H, "RSSI": 0, "Content-Type": "application/json",
        })
        data = _json(body)
        if code == 200 and data.get("api_key"):
            self.api_key = data["api_key"]
            self._save_state({"api_key": self.api_key, "friendly_id": data.get("friendly_id")})
            log.info("registered with %s as %s", self.base, data.get("friendly_id") or self._mac())
            return True
        log.warning("setup refused (%s): %s. Add MAC %s on the server or enable auto-join.",
                    code, data.get("message") or body[:120], self._mac())
        return False

    def poll(self, refresh_rate: int) -> int:
        """One /api/display round. Returns seconds until the next poll.
        A successful response also updates self.refresh_rate."""
        code, body = self._get("/api/display", {
            "ID": self._mac(), "Access-Token": self.api_key, "Refresh-Rate": refresh_rate,
            "Battery-Voltage": self._battery_v(), "FW-Version": FW_VERSION, "Model": MODEL,
            "RSSI": 0, "Width": rt.W, "Height": rt.H, "USB-Connected": "true",
            "Update-Source": "usb-bridge", "Content-Type": "application/json",
        })
        data = _json(body)
        status = data.get("status", code if code != 200 else 0)
        if code in (401, 403, 404) or data.get("reset_firmware"):
            log.warning("server rejected api key (http %s); re-running setup", code)
            self.api_key = None
            return 1
        if code != 200 or status == 500:
            log.warning("display request failed: http %s status %s", code, status)
            return FAST_POLL_S
        if status == 202:
            log.info("device not registered yet on %s (MAC %s)", self.base, self._mac())
            return FAST_POLL_S
        rate = max(MIN_REFRESH_S, min(int(data.get("refresh_rate") or refresh_rate), MAX_REFRESH_S))
        self.refresh_rate = rate
        image_url, filename = data.get("image_url") or "", data.get("filename") or image_url
        if image_url and filename != self.last_filename:
            self._show(image_url)
            self.last_filename = filename
        return rate

    def _show(self, image_url: str):
        code, body = self._get(image_url, {"ID": self._mac(), "Access-Token": self.api_key})
        if code != 200:
            raise IOError(f"image download failed: http {code}")
        img = Image.open(io.BytesIO(body))
        # Server images are already quantised: 1-bit ones go through as-is,
        # 2-bit ones as 4-level grey (dithered to 1-bit on firmware without
        # grey). Only a wrong-size image is resampled, and so dithered.
        resized = img.size != (rt.W, rt.H)
        result = self.worker.draw(img, rt.MODE_AUTO, dither=resized, grey=rt.has_grey(img))
        log.info("drew %s (%s)", image_url.rsplit("/", 1)[-1], result)

    def provision(self):
        """Give the device our server and key for its Wi-Fi fallback, once per connection."""
        if not (self.provision_device and self.api_key and self.worker.supports_v4()):
            return
        marker = (self.worker.connections, self.base, self.api_key)
        if marker == self._provisioned:
            return
        if not self.base.startswith("http://"):
            log.warning("device Wi-Fi fallback needs an http:// server URL; not provisioning %s", self.base)
            self._provisioned = marker
            return
        want_crc = f"{zlib.crc32(self.api_key.encode()):08x}"

        def job(d):
            cur = d.settings()
            if cur.get("trmnl_url") != self.base or cur.get("trmnl_key_crc") != want_crc:
                d.settings({"trmnl_url": self.base, "trmnl_key": self.api_key})
                log.info("gave the device %s for its Wi-Fi fallback", self.base)

        self.worker.submit(job)
        self._provisioned = marker

    def _on_button(self, q):
        while not self.stop.is_set():
            ev = q.get()
            if ev.get("type") == "button" and ev.get("kind", "short") in TRIGGER_KINDS:
                self.wake.set()

    def run(self):
        threading.Thread(target=self._on_button, args=(self.worker.subscribe(),), daemon=True).start()
        while not self.stop.is_set():
            wait = FAST_POLL_S
            try:
                if not self.worker.connected.wait(5):
                    continue
                if not self.api_key and not self.setup():
                    wait = FAST_POLL_S
                else:
                    # Backoff waits never feed back into the reported refresh rate.
                    wait = self.poll(self.refresh_rate) if self.api_key else 1
                    self.provision()
            except Exception as e:  # noqa: BLE001 - keep polling through server/network errors
                log.warning("trmnl poll error: %s", e)
            self.wake.wait(wait)
            self.wake.clear()


def _json(body: bytes) -> dict:
    try:
        v = json.loads(body or b"{}")
        return v if isinstance(v, dict) else {}
    except ValueError:
        return {}
