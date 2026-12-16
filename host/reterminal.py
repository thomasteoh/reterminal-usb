#!/usr/bin/env python3
"""Host-side client for the reTerminal E1001 USB-serial display firmware.

Library:
    from reterminal import Device
    with Device() as d:
        d.draw_image("photo.png")
        print(d.status())

CLI:
    reterminal.py info | status | ping | reset
    reterminal.py draw IMAGE [--full|--partial] [--no-dither] [--grey]
    reterminal.py text "Hello" [--size 64]
    reterminal.py test | clear | settime | events
    reterminal.py led on|off|blink [--on-ms N --off-ms N --count N]
    reterminal.py buzz [HZ] [MS] | melody NAME|"HZ:MS,HZ:MS,..."
    reterminal.py settings [KEY=VALUE ...]
    reterminal.py wifi                      (prompts; goes through the daemon if it runs)
    reterminal.py slides SRC_DIR DEST_DIR   (convert pictures for the SD card's /slides)
"""
from __future__ import annotations

import argparse
import glob
import json
import struct
import sys
import time
import zlib
from collections import deque
from dataclasses import dataclass

import serial
from PIL import Image, ImageDraw, ImageFont, ImageOps

W, H = 800, 480

T_PING, T_INFO, T_STATUS, T_FB_CRC = 0x01, 0x02, 0x03, 0x04
T_DRAW, T_REFRESH, T_CLEAR = 0x10, 0x11, 0x12
T_LED, T_BUZZ, T_SET_TIME, T_CONFIG, T_SETTINGS = 0x20, 0x21, 0x22, 0x23, 0x24
T_ACK, T_INFO_R, T_STATUS_R, T_HELLO, T_ONLINE, T_SETTINGS_R = 0x80, 0x82, 0x83, 0x84, 0x85, 0x86
T_EVENT_BUTTON, T_LOG = 0x90, 0x91

MODE_AUTO, MODE_FULL, MODE_PARTIAL, MODE_NONE = 0, 1, 2, 3
REFRESH_GREY = 4  # reported in DRAW/REFRESH ACKs when a grey screen was refreshed
REFRESH_AREA = 5       # full waveform on the cells around the draw only (protocol 6)
REFRESH_GREY_AREA = 6  # grey waveform on the draw's region only (protocol 6)
FLAG_PACKBITS, FLAG_GREY2, FLAG_XOR, FLAG_ZLIB = 0x01, 0x02, 0x04, 0x08
GREY_PROTO = 3  # first protocol version with 4-level grey
V4_PROTO = 4    # XOR draws, gestures, melodies, LED patterns, SETTINGS
ZLIB_PROTO = 5  # zlib-compressed draws
AREA_PROTO = 6  # area cleans, grey region draws
STATUS_NAMES = {0: "ok", 1: "bad crc", 2: "bad length", 3: "unknown command",
                4: "bad args", 5: "decode error", 6: "no memory", 7: "stale"}
KEY_NAMES = {0: "green", 1: "middle", 2: "left"}
KIND_NAMES = {0: "short", 1: "long", 2: "double", 3: "hold", 4: "repeat", 5: "combo"}
KIND_COMBO = 5

ST_UNKNOWN, ST_STALE = 3, 7

# A few tunes for melody(); notes are (hz, ms), hz 0 = rest.
MELODIES = {
    "chime": [(1319, 120), (1568, 120), (2093, 220)],
    "alert": [(2700, 150), (0, 80), (2700, 150), (0, 80), (2700, 150)],
    "error": [(880, 200), (0, 60), (622, 350)],
    "success": [(1047, 90), (1319, 90), (1568, 90), (2093, 250)],
}


def decode_button(payload: bytes) -> dict:
    """BUTTON frame payload -> {"key", "kind", "long", "ms"} (+ "keys" for combos).
    Firmware before protocol 4 only sends kinds 0 (short) and 1 (long)."""
    key, kind, ms = struct.unpack("<BBH", payload[:4])
    ev = {"kind": KIND_NAMES.get(kind, kind), "long": kind == 1, "ms": ms}
    if kind == KIND_COMBO:
        keys = [name for bit, name in KEY_NAMES.items() if key & (1 << bit)]
        ev["key"], ev["keys"] = "+".join(keys), keys
    else:
        ev["key"] = KEY_NAMES.get(key, key)
    return ev


def parse_notes(spec: str) -> list[tuple[int, int]]:
    """A melody name, or "HZ:MS,HZ:MS,..."."""
    if spec in MELODIES:
        return MELODIES[spec]
    notes = []
    for part in spec.split(","):
        hz, ms = part.split(":")
        notes.append((int(hz), int(ms)))
    return notes


class DeviceError(Exception):
    """code: the device's ACK status code when it NAKed the request, else None
    (timeouts, reboots, malformed replies)."""

    def __init__(self, message: str, code: int | None = None):
        super().__init__(message)
        self.code = code


@dataclass
class Frame:
    type: int
    seq: int
    payload: bytes

    @property
    def text(self) -> str:
        return self.payload.decode("utf-8", "replace")


def find_port() -> str:
    ports = sorted(glob.glob("/dev/cu.usbserial-*") + glob.glob("/dev/cu.wchusbserial*"))
    if not ports:
        raise DeviceError("no CH340 serial port found (/dev/cu.usbserial-*)")
    return ports[0]


# ---- Image helpers --------------------------------------------------------

def to_bits(img: Image.Image, dither: bool = True) -> bytes:
    """1bpp, MSB first, 1 = black, rows padded to whole bytes."""
    gray = img.convert("L")
    mono = gray.convert("1", dither=Image.Dither.FLOYDSTEINBERG if dither else Image.Dither.NONE)
    # PIL "1" mode packs 1 = white; the device wants 1 = black.
    return bytes(b ^ 0xFF for b in mono.tobytes())


GREY_LEVELS = (0, 85, 170, 255)
_GREY_PALETTE = Image.new("P", (1, 1))
_INDEX_TO_LEVEL = bytes(GREY_LEVELS[min(i, 3)] for i in range(256))
_GREY_PALETTE.putpalette([v for g in GREY_LEVELS for v in (g, g, g)] + [255, 255, 255] * 252)


def quantize_grey(img: Image.Image, dither: bool = True) -> Image.Image:
    """Map to the panel's 4 grey levels. Returns an L image holding only GREY_LEVELS."""
    q = img.convert("RGB").quantize(
        palette=_GREY_PALETTE,
        dither=Image.Dither.FLOYDSTEINBERG if dither else Image.Dither.NONE)
    return Image.frombytes("L", q.size, q.tobytes().translate(_INDEX_TO_LEVEL))


def to_grey2(img: Image.Image, dither: bool = True) -> bytes:
    """2bpp, 4 pixels per byte, MSB first, 0 = black .. 3 = white."""
    lv = quantize_grey(img, dither).tobytes()
    idx = lv.translate(bytes(i // 85 for i in range(256)))
    return bytes((idx[i] << 6) | (idx[i + 1] << 4) | (idx[i + 2] << 2) | idx[i + 3]
                 for i in range(0, len(idx), 4))


def has_grey(img: Image.Image) -> bool:
    """True if the image has any pixel that is neither black nor white."""
    colors = img.convert("L").getcolors(256) or [(0, 128)]
    return any(0 < c < 255 for _, c in colors)


def fit_image(img: Image.Image, size=(W, H)) -> Image.Image:
    img = ImageOps.exif_transpose(img).convert("RGB")
    canvas = Image.new("RGB", size, "white")
    fitted = ImageOps.contain(img, size, Image.Resampling.LANCZOS)
    canvas.paste(fitted, ((size[0] - fitted.width) // 2, (size[1] - fitted.height) // 2))
    return canvas


def packbits(data: bytes) -> bytes:
    out = bytearray()
    i, n = 0, len(data)
    while i < n:
        run = 1
        while i + run < n and run < 128 and data[i + run] == data[i]:
            run += 1
        if run >= 3:
            out += bytes([(257 - run) & 0xFF, data[i]])
            i += run
            continue
        start = i
        while i < n and i - start < 128:
            if i + 2 < n and data[i] == data[i + 1] == data[i + 2]:
                break
            i += 1
        out.append(i - start - 1)
        out += data[start:i]
    return bytes(out)


# ---- Device ---------------------------------------------------------------

class Device:
    def __init__(self, port: str | None = None, baud: int = 1000000, timeout: float = 15.0):
        self.port = port or find_port()
        self.baud = baud
        self.timeout = timeout
        self.seq = 0
        self.events: deque[Frame] = deque()
        # Whether DRAW may carry zlib data: learned from INFO and HELLO, so a
        # reboot into older firmware turns it off again.
        self.zlib_ok = False
        self.hello: dict | None = None
        # Called with button frames as soon as they arrive, also while a request
        # waits for its reply (a draw can take seconds). Others queue in events.
        self.on_event = None
        self._buf = bytearray()
        self.ser = serial.Serial()
        self.ser.port = self.port
        self.ser.baudrate = baud
        self.ser.timeout = 0.05
        # Keep DTR and RTS both asserted. The macOS CH340 driver asserts both
        # on open; dropping them one at a time pulses EN through the
        # auto-reset circuit and reboots the board (measured: 4/4 resets with
        # False/False, 0/8 with True/True or the driver default).
        self.ser.dtr = True
        self.ser.rts = True

    @property
    def hello(self) -> dict | None:
        return self._hello

    @hello.setter
    def hello(self, value: dict | None):
        self._hello = value
        if value:
            self._learn(value)

    def _learn(self, info: dict):
        self.zlib_ok = "zlib" in info.get("features", ())

    def __enter__(self):
        self.open()
        return self

    def __exit__(self, *exc):
        self.close()

    def open(self):
        self.ser.open()
        self.ser.reset_input_buffer()

    def close(self):
        self.ser.close()

    # -- framing --
    def _send(self, type_: int, payload: bytes = b"") -> int:
        self.seq = (self.seq + 1) & 0xFF or 1
        head = struct.pack("<BBI", type_, self.seq, len(payload))
        crc = zlib.crc32(payload, zlib.crc32(head)) & 0xFFFFFFFF
        self.ser.write(b"\xA5\x5A" + head + payload + struct.pack("<I", crc))
        return self.seq

    def read_frame(self, timeout: float | None = None) -> Frame | None:
        deadline = time.monotonic() + (self.timeout if timeout is None else timeout)
        while True:
            frame = self._parse()
            if frame:
                return frame
            # Drain whatever has already arrived before looking at the
            # deadline, so read_frame(0) is a working non-blocking poll.
            waiting = self.ser.in_waiting
            if waiting:
                self._buf += self.ser.read(waiting)
                continue
            if time.monotonic() >= deadline:
                return None
            chunk = self.ser.read(1)  # blocks up to ser.timeout
            if chunk:
                self._buf += chunk

    def _parse(self) -> Frame | None:
        buf = self._buf
        while True:
            i = buf.find(b"\xA5\x5A")
            if i < 0:
                del buf[:-1]  # keep a possible trailing 0xA5
                return None
            if i:
                del buf[:i]   # boot ROM text and other noise
            if len(buf) < 8:
                return None
            type_, seq, length = struct.unpack_from("<BBI", buf, 2)
            if length > 1 << 20:
                del buf[:2]
                continue
            total = 8 + length + 4
            if len(buf) < total:
                return None
            payload = bytes(buf[8:8 + length])
            (want,) = struct.unpack_from("<I", buf, 8 + length)
            got = zlib.crc32(payload, zlib.crc32(bytes(buf[2:8]))) & 0xFFFFFFFF
            if want != got:
                del buf[:2]
                continue
            del buf[:total]
            return Frame(type_, seq, payload)

    def request(self, type_: int, payload: bytes = b"", timeout: float | None = None) -> Frame:
        seq = self._send(type_, payload)
        deadline = time.monotonic() + (self.timeout if timeout is None else timeout)
        while True:
            left = deadline - time.monotonic()
            frame = self.read_frame(max(left, 0))
            if frame is None:
                raise DeviceError(f"timeout waiting for reply to 0x{type_:02x}")
            if frame.type == T_HELLO:
                self.hello = json.loads(frame.text)
                raise DeviceError("device rebooted during request (got HELLO)")
            if frame.seq == seq and frame.type != T_EVENT_BUTTON:
                if frame.type == T_ACK and frame.payload and frame.payload[0] != 0:
                    code = frame.payload[0]
                    raise DeviceError(f"device error: {STATUS_NAMES.get(code, code)} {frame.payload[1:].decode(errors='replace')}", code)
                return frame
            if frame.type == T_EVENT_BUTTON and self.on_event:
                self.on_event(frame)
            else:
                self.events.append(frame)

    # -- commands --
    def ping(self) -> float:
        t = time.monotonic()
        self.request(T_PING, timeout=2)
        return (time.monotonic() - t) * 1000

    def info(self) -> dict:
        info = json.loads(self.request(T_INFO).text)
        self._learn(info)
        return info

    def status(self) -> dict:
        return json.loads(self.request(T_STATUS).text)

    def fb_crc(self, grey: bool = False) -> int:
        """CRC32 of the device framebuffer (1 = black), comparable with
        zlib.crc32(to_bits(image)) for a full 800x480 image. grey=True: CRC32 of
        the 2bpp grey buffer, comparable with zlib.crc32(to_grey2(image)); only
        meaningful while a grey screen is up (protocol 3+)."""
        reply = self.request(T_FB_CRC, b"\x01" if grey else b"")
        if reply.type != T_ACK or len(reply.payload) < 5:
            raise DeviceError(f"malformed FB_CRC reply: type 0x{reply.type:02x}, {len(reply.payload)} bytes")
        return struct.unpack("<I", reply.payload[1:5])[0]

    def draw_grey(self, data: bytes, mode=MODE_AUTO, compress=True, x=0, y=0, w=W, h=H) -> dict:
        """4-level grey from to_grey2() output. Always a grey (full-waveform)
        refresh unless mode is MODE_NONE. Needs protocol 3+; a region (x and w
        multiples of 8) needs the "grey_region" feature (protocol 6), and
        refreshes only that window when the panel already shows grey."""
        return self.draw_bits(data, x, y, w, h, mode=mode, compress=compress, _flags=FLAG_GREY2)

    def draw_bits(self, bits: bytes, x=0, y=0, w=W, h=H, mode=MODE_AUTO, compress=True, _flags=0,
                  xor_crc: int | None = None) -> dict:
        """xor_crc: bits is an XOR delta against the device's current buffer,
        and xor_crc the CRC32 of the whole buffer after applying it (protocol 4).
        The device refuses with ST_STALE if its buffer was not what we think."""
        data, flags = bits, _flags
        if compress:
            # zlib (protocol 5) is about half the size of PackBits on grey
            # pictures; send whichever is smallest.
            for flag, packed in ((FLAG_PACKBITS, packbits(bits)),
                                 (FLAG_ZLIB, zlib.compress(bits, 9) if self.zlib_ok else None)):
                if packed is not None and len(packed) < len(data):
                    data, flags = packed, _flags | flag
        head = struct.pack("<HHHHBB", x, y, w, h, mode, flags | (FLAG_XOR if xor_crc is not None else 0))
        if xor_crc is not None:
            head += struct.pack("<I", xor_crc)
        reply = self.request(T_DRAW, head + data, timeout=30)
        result = json.loads(reply.payload[1:] or b"{}")
        result["bytes_sent"] = len(data)
        return result

    def draw_image(self, img, mode=MODE_AUTO, dither=True, x=0, y=0, w=W, h=H) -> dict:
        if not isinstance(img, Image.Image):
            img = Image.open(img)
        if img.size != (w, h):
            img = fit_image(img, (w, h))
        return self.draw_bits(to_bits(img, dither), x, y, w, h, mode)

    def refresh(self, mode=MODE_FULL):
        return self.request(T_REFRESH, bytes([mode]), timeout=30)

    def clear(self):
        self.request(T_CLEAR, timeout=30)

    def led(self, on: bool, on_ms: int = 0, off_ms: int = 0, count: int = 0):
        """on_ms > 0: blink (protocol 4), count times or forever (0)."""
        payload = bytes([1 if on else 0])
        if on and on_ms:
            payload += struct.pack("<HHH", on_ms, off_ms or on_ms, count)
        self.request(T_LED, payload)

    def buzz(self, hz=2700, ms=100):
        self.request(T_BUZZ, struct.pack("<HH", hz, ms))

    def melody(self, notes):
        """notes: [(hz, ms), ...], up to 64, hz 0 = rest (protocol 4)."""
        notes = list(notes)
        if not 1 <= len(notes) <= 64:
            raise ValueError("a melody has 1 to 64 notes")
        self.request(T_BUZZ, b"".join(struct.pack("<HH", hz, ms) for hz, ms in notes))

    def settings(self, changes: dict | None = None) -> dict:
        """Read the persisted settings, or merge changes and read back (protocol 4)."""
        payload = json.dumps(changes).encode() if changes else b""
        return json.loads(self.request(T_SETTINGS, payload).text)

    def reset_board(self, wait_hello: float = 6) -> dict | None:
        """Reset the ESP32 through the auto-reset circuit (EN low while IO0
        stays high), e.g. to wake it from deep sleep. Returns the HELLO info."""
        s = self.ser
        s.dtr, s.rts = False, True     # EN low
        time.sleep(0.1)
        s.rts = False                  # EN high, IO0 high: normal boot
        time.sleep(0.05)
        s.dtr, s.rts = True, True      # back to the resting state (both asserted)
        deadline = time.monotonic() + wait_hello
        while time.monotonic() < deadline:
            f = self.read_frame(max(deadline - time.monotonic(), 0))
            if f is None:
                break
            if f.type == T_HELLO:
                self.hello = json.loads(f.text)
                return self.hello
            self.events.append(f)
        return None

    def set_time(self, epoch: int | None = None):
        self.request(T_SET_TIME, struct.pack("<I", int(epoch or time.time())))

    def set_config(self, full_every: int = 10, offline_after_s: int = 0, utc_offset_min: int = 0):
        """full_every: force a full refresh after N partials.
        offline_after_s: show the offline banner after this long without a
        valid frame from the host (0 = never). utc_offset_min: for the banner clock."""
        self.request(T_CONFIG, struct.pack("<HHh", full_every, offline_after_s, utc_offset_min))

    def next_event(self, timeout: float | None = None) -> Frame | None:
        if self.events:
            return self.events.popleft()
        return self.read_frame(timeout)


# ---- Rendering helpers for the CLI ---------------------------------------

def load_font(size: int):
    for path in ("/System/Library/Fonts/Supplemental/Arial Bold.ttf",
                 "/System/Library/Fonts/Helvetica.ttc",
                 "/Library/Fonts/Arial.ttf"):
        try:
            return ImageFont.truetype(path, size)
        except OSError:
            continue
    return ImageFont.load_default(size)


def render_text(text: str, size: int = 64) -> Image.Image:
    img = Image.new("L", (W, H), 255)
    d = ImageDraw.Draw(img)
    font = load_font(size)
    box = d.multiline_textbbox((0, 0), text, font=font, align="center")
    tw, th = box[2] - box[0], box[3] - box[1]
    d.multiline_text(((W - tw) / 2 - box[0], (H - th) / 2 - box[1]), text, font=font,
                     fill=0, align="center")
    return img


def test_pattern() -> Image.Image:
    img = Image.new("L", (W, H), 255)
    d = ImageDraw.Draw(img)
    d.rectangle([0, 0, W - 1, H - 1], outline=0, width=4)
    for i in range(0, W, 40):
        d.line([(i, 0), (i, 20)], fill=0, width=2)
    for i in range(16):  # grayscale ramp, shows dithering
        d.rectangle([40 + i * 45, 360, 40 + i * 45 + 44, 440], fill=i * 17)
    d.ellipse([60, 60, 260, 260], outline=0, width=6)
    d.text((300, 90), "reTerminal E1001", font=load_font(56), fill=0)
    d.text((300, 170), "USB serial display - test pattern", font=load_font(28), fill=0)
    d.text((300, 220), time.strftime("%Y-%m-%d %H:%M:%S"), font=load_font(28), fill=0)
    return img


def parse_setting(item: str) -> tuple[str, object]:
    """KEY=VALUE from the command line; VALUE is JSON if it parses, else a string."""
    key, sep, raw = item.partition("=")
    if not sep or not key:
        raise ValueError(f"expected KEY=VALUE, got {item!r}")
    try:
        return key, json.loads(raw)
    except ValueError:
        return key, raw


def daemon_request(method: str, path: str, body: dict | None = None,
                   base: str = "http://127.0.0.1:8787") -> dict | None:
    """Call the local daemon if it runs (it holds the serial port). None if it does not."""
    import urllib.error
    import urllib.request
    data = json.dumps(body).encode() if body is not None else None
    req = urllib.request.Request(base + path, data=data, method=method,
                                 headers={"Content-Type": "application/json"})
    try:
        with urllib.request.urlopen(req, timeout=30) as r:
            return json.loads(r.read() or b"{}")
    except urllib.error.HTTPError as e:
        raise DeviceError(f"daemon: {e.code} {e.read().decode(errors='replace')}")
    except (urllib.error.URLError, ConnectionError, TimeoutError):
        return None


def export_slides(src: str, dest: str, grey: bool = True) -> list[str]:
    """Fit every picture in src to 800x480 and write PNGs the device decodes
    quickly (1-bit, or 2-bit grey). Copy dest to the card as /slides."""
    import pathlib
    out_dir = pathlib.Path(dest)
    out_dir.mkdir(parents=True, exist_ok=True)
    written = []
    for i, path in enumerate(sorted(pathlib.Path(src).iterdir())):
        try:
            img = fit_image(Image.open(path))
        except (OSError, Image.UnidentifiedImageError):
            continue
        out = out_dir / f"{i:03d}-{path.stem}.png"
        if grey and has_grey(img):
            q = quantize_grey(img)
            q.convert("P", palette=Image.Palette.ADAPTIVE, colors=4).save(out, optimize=True, bits=2)
        else:
            img.convert("L").convert("1").save(out, optimize=True)
        written.append(str(out))
    return written


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port")
    ap.add_argument("--baud", type=int, default=1000000)
    sub = ap.add_subparsers(dest="cmd", required=True)
    for name in ("info", "status", "ping", "test", "clear", "settime", "events", "reset", "wifi"):
        sub.add_parser(name)
    p = sub.add_parser("draw"); p.add_argument("image")
    p.add_argument("--full", action="store_true"); p.add_argument("--partial", action="store_true")
    p.add_argument("--no-dither", action="store_true")
    p.add_argument("--grey", action="store_true", help="4-level grey, full refresh (firmware 0.4+)")
    p = sub.add_parser("text"); p.add_argument("text"); p.add_argument("--size", type=int, default=64)
    p.add_argument("--full", action="store_true")
    p = sub.add_parser("led"); p.add_argument("state", choices=["on", "off", "blink"])
    p.add_argument("--on-ms", type=int, default=200); p.add_argument("--off-ms", type=int, default=800)
    p.add_argument("--count", type=int, default=0, help="blinks, 0 = until changed")
    p = sub.add_parser("buzz"); p.add_argument("hz", type=int, nargs="?", default=2700)
    p.add_argument("ms", type=int, nargs="?", default=100)
    p = sub.add_parser("melody"); p.add_argument("notes", help=f"{', '.join(MELODIES)} or HZ:MS,HZ:MS,...")
    p = sub.add_parser("settings"); p.add_argument("items", nargs="*", metavar="KEY=VALUE")
    p = sub.add_parser("slides"); p.add_argument("src"); p.add_argument("dest")
    p.add_argument("--no-grey", action="store_true")
    args = ap.parse_args(argv)

    if args.cmd == "slides":
        for path in export_slides(args.src, args.dest, grey=not args.no_grey):
            print(path)
        return
    if args.cmd in ("settings", "wifi"):
        if args.cmd == "settings":
            changes = dict(parse_setting(i) for i in args.items)
        else:
            import getpass
            changes = {"wifi_ssid": input("Wi-Fi network name: ").strip(),
                       "wifi_pass": getpass.getpass("Wi-Fi password (not shown): ")}
        via_daemon = daemon_request("POST" if changes else "GET", "/settings", changes or None)
        if via_daemon is not None:
            print(json.dumps(via_daemon, indent=2))
            return
        with Device(args.port, args.baud) as d:
            print(json.dumps(d.settings(changes or None), indent=2))
        return

    with Device(args.port, args.baud) as d:
        mode = MODE_FULL if getattr(args, "full", False) else MODE_PARTIAL if getattr(args, "partial", False) else MODE_AUTO
        if args.cmd == "info":
            print(json.dumps(d.info(), indent=2))
        elif args.cmd == "status":
            print(json.dumps(d.status(), indent=2))
        elif args.cmd == "ping":
            print(f"pong in {d.ping():.1f} ms")
        elif args.cmd == "reset":
            hello = d.reset_board()
            print(json.dumps(hello) if hello else "no HELLO after reset")
        elif args.cmd == "draw":
            t = time.monotonic()
            if args.grey:
                img = fit_image(Image.open(args.image))
                r = d.draw_grey(to_grey2(img, dither=not args.no_dither), mode=mode)
            else:
                r = d.draw_image(args.image, mode=mode, dither=not args.no_dither)
            print(json.dumps({**r, "total_ms": round((time.monotonic() - t) * 1000)}))
        elif args.cmd == "text":
            print(json.dumps(d.draw_image(render_text(args.text.replace("\\n", "\n"), args.size), mode=mode, dither=False)))
        elif args.cmd == "test":
            t = time.monotonic()
            r = d.draw_image(test_pattern(), mode=MODE_FULL)
            print(json.dumps({**r, "total_ms": round((time.monotonic() - t) * 1000)}))
        elif args.cmd == "clear":
            d.clear()
        elif args.cmd == "led":
            if args.state == "blink":
                d.led(True, args.on_ms, args.off_ms, args.count)
            else:
                d.led(args.state == "on")
        elif args.cmd == "buzz":
            d.buzz(args.hz, args.ms)
        elif args.cmd == "melody":
            d.melody(parse_notes(args.notes))
        elif args.cmd == "settime":
            d.set_time(); print(d.status().get("rtc"))
        elif args.cmd == "events":
            print("listening for button presses (Ctrl-C to stop)")
            while True:
                f = d.next_event(timeout=3600)
                if f and f.type == T_EVENT_BUTTON:
                    print(json.dumps(decode_button(f.payload)), flush=True)
                elif f and f.type == T_HELLO:
                    print("device rebooted:", f.text, flush=True)


if __name__ == "__main__":
    try:
        main()
    except (DeviceError, ValueError) as e:
        sys.exit(f"error: {e}")
    except KeyboardInterrupt:
        pass
