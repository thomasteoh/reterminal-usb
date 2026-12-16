"""Host-side tests that need no hardware. Run: .venv/bin/python -m unittest discover -s tests"""
import io
import json
import os
import struct
import sys
import tempfile
import threading
import unittest
import urllib.error
import urllib.request
import zlib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from PIL import Image  # noqa: E402

import daemon  # noqa: E402
import reterminal as rt  # noqa: E402
import trmnl_bridge  # noqa: E402


def unpackbits(src: bytes, n: int) -> bytes:
    """Mirror of the firmware decoder."""
    i, out = 0, bytearray()
    while i < len(src) and len(out) < n:
        c = src[i] - 256 if src[i] > 127 else src[i]
        i += 1
        if c >= 0:
            out += src[i:i + c + 1]
            i += c + 1
        elif c != -128:
            out += bytes([src[i]]) * (1 - c)
            i += 1
    return bytes(out)


def frame(type_, seq, payload=b""):
    head = struct.pack("<BBI", type_, seq, len(payload))
    return b"\xA5\x5A" + head + payload + struct.pack("<I", zlib.crc32(payload, zlib.crc32(head)))


class FakeSerial:
    """Simulates the firmware's request/reply behaviour."""

    def __init__(self, extra_before_reply=b"", error_status=None, fb=None, fb_crc_supported=True):
        self.fb = fb if fb is not None else bytes(48000)
        self.grey = b"\xff" * 96000
        self.fb_crc_supported = fb_crc_supported
        self.out = bytearray()
        self.inbox = bytearray()
        self.extra = extra_before_reply
        self.error_status = error_status
        self.timeout = 0.01
        self.port = "fake"

    @property
    def in_waiting(self):
        return len(self.inbox)

    def write(self, data):
        self.out += data
        type_, seq, length = struct.unpack_from("<BBI", data, 2)
        payload = bytes(data[8:8 + length])
        self.inbox += self.extra
        if self.error_status is not None:
            self.inbox += frame(rt.T_ACK, seq, bytes([self.error_status]) + b"nope")
        elif type_ == rt.T_FB_CRC:
            if self.fb_crc_supported:
                buf = self.grey if payload[:1] == b"\x01" else self.fb
                self.inbox += frame(rt.T_ACK, seq, b"\x00" + struct.pack("<I", zlib.crc32(buf)))
            else:
                self.inbox += frame(rt.T_ACK, seq, bytes([rt.ST_UNKNOWN]))
        elif type_ == rt.T_INFO:
            self.inbox += frame(rt.T_INFO_R, seq, b'{"mac":"AA:BB"}')
        elif type_ == rt.T_DRAW:
            x, y, w, h, mode, flags = struct.unpack_from("<HHHHBB", payload)
            self.last_draw = (x, y, w, h, mode, flags, payload[10:])
            self.inbox += frame(rt.T_ACK, seq, b'\x00{"refresh":2,"ms":5}')
        else:
            self.inbox += frame(rt.T_ACK, seq, b"\x00")

    def read(self, n):
        chunk = bytes(self.inbox[:n])
        del self.inbox[:n]
        return chunk

    def open(self): pass
    def close(self): pass
    def reset_input_buffer(self): pass


def fake_device(**kw):
    d = rt.Device.__new__(rt.Device)
    rt.Device.__init__(d, port="fake", timeout=1)
    d.ser = FakeSerial(**kw)
    return d


class Codec(unittest.TestCase):
    def test_packbits_roundtrip(self):
        cases = [b"", b"\x00" * 48000, os.urandom(4096), b"ab", b"aaab", b"abbb",
                 bytes([0, 0, 0, 255, 7] * 900), b"\x01" * 129 + b"\x02" * 130]
        for c in cases:
            self.assertEqual(unpackbits(rt.packbits(c), len(c)), c)

    def test_bit_polarity_black_is_one(self):
        self.assertEqual(set(rt.to_bits(Image.new("L", (16, 2), 0), dither=False)), {0xFF})
        self.assertEqual(set(rt.to_bits(Image.new("L", (16, 2), 255), dither=False)), {0x00})

    def test_row_padding(self):
        self.assertEqual(len(rt.to_bits(Image.new("L", (10, 3), 0), dither=False)), 2 * 3)

    def test_fit_image_letterboxes(self):
        img = rt.fit_image(Image.new("RGB", (100, 100), "black"))
        self.assertEqual(img.size, (rt.W, rt.H))
        self.assertEqual(img.getpixel((0, 0)), (255, 255, 255))
        self.assertEqual(img.getpixel((400, 240)), (0, 0, 0))


class Framing(unittest.TestCase):
    def test_parse_skips_noise_and_bad_crc(self):
        d = fake_device()
        good = frame(rt.T_ACK, 7, b"\x00")
        bad = bytearray(frame(rt.T_ACK, 8, b"\x00")); bad[-1] ^= 1
        d._buf += b"ESP-ROM boot noise\r\n\xA5" + bytes(bad) + good
        f = d._parse()
        self.assertEqual((f.type, f.seq), (rt.T_ACK, 7))

    def test_parse_partial_frame_waits(self):
        d = fake_device()
        full = frame(rt.T_INFO_R, 1, b"{}")
        d._buf += full[:5]
        self.assertIsNone(d._parse())
        d._buf += full[5:]
        self.assertEqual(d._parse().text, "{}")

    def test_request_reply_and_event_interleaving(self):
        button = frame(rt.T_EVENT_BUTTON, 0, bytes([0, 1, 0x10, 0x04]))
        d = fake_device(extra_before_reply=button)
        self.assertEqual(d.info(), {"mac": "AA:BB"})
        self.assertEqual(len(d.events), 1)
        self.assertEqual(d.events[0].type, rt.T_EVENT_BUTTON)

    def test_device_error_status_raises(self):
        d = fake_device(error_status=4)
        with self.assertRaisesRegex(rt.DeviceError, "bad args"):
            d.ping()

    def test_hello_mid_request_raises_reboot(self):
        d = fake_device(extra_before_reply=frame(rt.T_HELLO, 0, b'{"fw":"x"}'))
        with self.assertRaisesRegex(rt.DeviceError, "rebooted"):
            d.info()
        self.assertEqual(d.hello, {"fw": "x"})

    def test_draw_sends_compressed_region(self):
        d = fake_device()
        r = d.draw_bits(b"\x00" * (32 // 8 * 16), x=8, y=4, w=32, h=16, mode=rt.MODE_PARTIAL)
        x, y, w, h, mode, flags, data = d.ser.last_draw
        self.assertEqual((x, y, w, h, mode, flags), (8, 4, 32, 16, rt.MODE_PARTIAL, rt.FLAG_PACKBITS))
        self.assertEqual(unpackbits(data, 64), b"\x00" * 64)
        self.assertEqual(r["refresh"], 2)


class ReadFrame(unittest.TestCase):
    def test_zero_timeout_still_reads_waiting_bytes(self):
        d = fake_device()
        d.ser.inbox += frame(rt.T_EVENT_BUTTON, 0, bytes([0, 0, 50, 0]))
        f = d.read_frame(0)
        self.assertIsNotNone(f, "read_frame(0) must drain bytes already waiting")
        self.assertEqual(f.type, rt.T_EVENT_BUTTON)

    def test_zero_timeout_returns_none_when_idle(self):
        self.assertIsNone(fake_device().read_frame(0))


class InSync(unittest.TestCase):
    def worker(self, dev, content=True):
        w = daemon.DeviceWorker(None, 1000000, state_file=None)
        w.has_content = content
        w.dev = dev
        return w

    def test_fb_crc_polarity_matches_to_bits(self):
        img = Image.new("L", (rt.W, rt.H), 255)
        img.paste(0, (0, 0, 64, 32))
        dev = fake_device(fb=rt.to_bits(img, dither=False))
        self.assertEqual(dev.fb_crc(), zlib.crc32(rt.to_bits(img, dither=False)))

    def test_in_sync_true_and_false(self):
        w = self.worker(fake_device())          # device all white, composite all white
        self.assertTrue(w.in_sync(w.dev))
        w.dev.ser.fb = b"\xff" + bytes(47999)   # one byte differs
        self.assertFalse(w.in_sync(w.dev))

    def test_in_sync_none_without_content(self):
        w = self.worker(fake_device(fb=b"\xff" * 48000), content=False)
        self.assertIsNone(w.in_sync(w.dev))

    def test_in_sync_none_on_old_firmware(self):
        w = self.worker(fake_device(fb_crc_supported=False))
        self.assertIsNone(w.in_sync(w.dev))

    def test_in_sync_propagates_reboot(self):
        dev = fake_device(extra_before_reply=frame(rt.T_HELLO, 0, b'{"fw":"x"}'))
        w = self.worker(dev)
        with self.assertRaisesRegex(rt.DeviceError, "rebooted"):
            w.in_sync(dev)

    def test_malformed_fb_crc_reply_is_device_error(self):
        dev = fake_device()
        dev.ser.write = lambda data, s=dev.ser: s.inbox.extend(frame(rt.T_ACK, struct.unpack_from("<BBI", data, 2)[1], b"\x00"))
        with self.assertRaisesRegex(rt.DeviceError, "malformed"):
            dev.fb_crc()

    def test_device_error_carries_code(self):
        with self.assertRaises(rt.DeviceError) as cm:
            fake_device(error_status=4).ping()
        self.assertEqual(cm.exception.code, 4)


def grey_image():
    img = Image.new("L", (rt.W, rt.H), 255)
    for i, v in enumerate(rt.GREY_LEVELS):
        img.paste(v, (i * 200, 0, i * 200 + 200, 240))
    return img


class Grey(unittest.TestCase):
    def worker(self, proto=3, dev=None):
        w = daemon.DeviceWorker(None, 1000000, state_file=None)
        w.info = {"proto": proto}
        w.dev = dev or fake_device()
        w.submit = lambda fn, timeout=60: fn(w.dev)
        return w

    def test_to_grey2_levels_and_order(self):
        img = Image.new("L", (8, 1))
        img.putdata([0, 85, 170, 255, 255, 170, 85, 0])
        self.assertEqual(rt.to_grey2(img, dither=False), bytes([0b00011011, 0b11100100]))

    def test_quantize_maps_to_nearest_level(self):
        img = Image.new("L", (4, 1))
        img.putdata([30, 100, 200, 250])
        self.assertEqual(list(rt.quantize_grey(img, dither=False).getdata()), [0, 85, 170, 255])

    def test_has_grey(self):
        self.assertTrue(rt.has_grey(grey_image()))
        self.assertFalse(rt.has_grey(Image.new("1", (8, 8))))
        self.assertFalse(rt.has_grey(Image.new("L", (8, 8), 255)))

    def test_draw_grey_sets_flag_and_full_region(self):
        dev = fake_device()
        data = rt.to_grey2(grey_image(), dither=False)
        dev.draw_grey(data)
        x, y, w, h, mode, flags, body = dev.ser.last_draw
        self.assertEqual((x, y, w, h), (0, 0, rt.W, rt.H))
        self.assertTrue(flags & rt.FLAG_GREY2)
        self.assertEqual(unpackbits(body, len(data)) if flags & rt.FLAG_PACKBITS else body, data)

    def test_zlib_only_when_device_offers_it(self):
        data = rt.to_grey2(grey_image(), dither=False)
        dev = fake_device()
        dev.draw_grey(data)
        self.assertFalse(dev.ser.last_draw[5] & rt.FLAG_ZLIB)
        dev.hello = {"fw": "0.5.1", "proto": 5, "features": ["grey", "zlib"]}
        dev.draw_grey(data)
        flags, body = dev.ser.last_draw[5], dev.ser.last_draw[6]
        self.assertTrue(flags & rt.FLAG_ZLIB)
        self.assertFalse(flags & rt.FLAG_PACKBITS)
        self.assertEqual(zlib.decompress(body), data)
        dev.hello = {"fw": "0.5.0", "proto": 4, "features": ["grey"]}  # rebooted into older firmware
        dev.draw_grey(data)
        self.assertFalse(dev.ser.last_draw[5] & rt.FLAG_ZLIB)

    def test_worker_grey_sends_only_changed_box(self):
        w = self.worker(proto=6)
        w.info["features"] = ["grey", "xor", "grey_region"]
        first = grey_image()
        w.draw(first, dither=False, grey=True)
        self.assertEqual(w.dev.ser.last_draw[:4], (0, 0, rt.W, rt.H))
        second = first.copy()
        second.paste(0, (203, 300, 250, 333))  # x 203..249 -> box 200..256
        r = w.draw(second, dither=False, grey=True)
        x, y, wd, h, mode, flags, body = w.dev.ser.last_draw
        self.assertEqual((x, y, wd, h), (200, 300, 56, 33))
        self.assertEqual(r["region"], [200, 300, 56, 33])
        self.assertTrue(flags & rt.FLAG_GREY2)
        if flags & rt.FLAG_XOR:
            body = body[4:]
        if flags & rt.FLAG_PACKBITS:
            body = unpackbits(body, wd // 4 * h)
        crop = (x, y, x + wd, y + h)
        new = rt.to_grey2(second.crop(crop), dither=False)
        if flags & rt.FLAG_XOR:
            old = rt.to_grey2(first.crop(crop), dither=False)
            body = bytes(a ^ b for a, b in zip(body, old))
        self.assertEqual(body, new)

    def test_worker_grey_whole_screen_without_region_feature(self):
        w = self.worker(proto=5)
        first = grey_image()
        w.draw(first, dither=False, grey=True)
        second = first.copy()
        second.paste(0, (203, 300, 250, 333))
        w.draw(second, dither=False, grey=True)
        self.assertEqual(w.dev.ser.last_draw[:4], (0, 0, rt.W, rt.H))

    def test_worker_grey_draw_on_grey_firmware(self):
        w = self.worker(proto=3)
        w.draw(grey_image(), dither=False, grey=True)
        self.assertTrue(w.dev.ser.last_draw[5] & rt.FLAG_GREY2)
        self.assertEqual(sorted(c for _, c in w.composite.getcolors()), list(rt.GREY_LEVELS))

    def test_worker_grey_falls_back_on_old_firmware(self):
        w = self.worker(proto=2)
        w.draw(grey_image(), dither=False, grey=True)
        flags = w.dev.ser.last_draw[5]
        self.assertFalse(flags & rt.FLAG_GREY2)
        self.assertFalse(rt.has_grey(w.composite))

    def test_worker_grey_region_falls_back_to_1bpp(self):
        w = self.worker(proto=3)
        w.draw(Image.new("L", (64, 32), 128), x=16, y=8, w=64, h=32, grey=True)
        self.assertFalse(w.dev.ser.last_draw[5] & rt.FLAG_GREY2)

    def test_in_sync_checks_grey_buffer(self):
        img = rt.quantize_grey(grey_image(), dither=False)
        dev = fake_device(fb=rt.to_bits(img, dither=False))
        dev.ser.grey = rt.to_grey2(img, dither=False)
        w = self.worker(dev=dev)
        w.composite, w.has_content = img, True
        self.assertTrue(w.in_sync(dev))
        # Same threshold, different grey: 1bpp CRC matches, grey CRC must not.
        other = img.copy()
        other.paste(85, (0, 0, 200, 240))  # level 0 -> 1, both black after threshold
        w.composite = other
        self.assertFalse(w.in_sync(dev))

    def test_threshold_matches_firmware(self):
        # Firmware: levels 0,1 black; 2,3 white.
        img = Image.new("L", (8, 1))
        img.putdata([0, 85, 170, 255] * 2)
        self.assertEqual(rt.to_bits(img, dither=False), bytes([0b11001100]))

    def test_restore_uses_grey_when_supported(self):
        for proto, expect_grey in ((3, True), (2, False)):
            w = self.worker(proto=proto)
            w.composite, w.has_content = rt.quantize_grey(grey_image(), dither=False), True
            w._restore()
            self.assertEqual(bool(w.dev.ser.last_draw[5] & rt.FLAG_GREY2), expect_grey)

    def test_old_1bit_state_file_loads(self):
        path = Path(tempfile.mkdtemp()) / "screen.png"
        Image.new("1", (rt.W, rt.H), 0).save(path)
        w = daemon.DeviceWorker(None, 1000000, state_file=path)
        self.assertEqual(w.composite.mode, "L")
        self.assertEqual(w.composite.getcolors(), [(rt.W * rt.H, 0)])


class WorkerRestore(unittest.TestCase):
    class Dev:
        def __init__(self):
            self.draws = []
            self.events = __import__("collections").deque()
        def draw_bits(self, bits, *a, **kw):
            self.draws.append((len(bits), kw.get("mode")))

    def worker(self):
        w = daemon.DeviceWorker(None, 1000000, state_file=None)
        w.dev = self.Dev()
        return w

    def test_online_with_no_content_still_clears_banner(self):
        w = self.worker()
        w._handle_unsolicited(rt.Frame(rt.T_ONLINE, 0, b""))
        self.assertEqual(w.dev.draws, [(48000, rt.MODE_FULL)])

    def test_reboot_with_no_content_does_not_redraw(self):
        w = self.worker()
        w._restore()
        self.assertEqual(w.dev.draws, [])

    def test_short_button_payload_is_ignored(self):
        w = self.worker()
        q = w.subscribe()
        w._handle_unsolicited(rt.Frame(rt.T_EVENT_BUTTON, 0, b"\x00"))
        self.assertTrue(q.empty())

    def test_button_event_published(self):
        w = self.worker()
        q = w.subscribe()
        w._handle_unsolicited(rt.Frame(rt.T_EVENT_BUTTON, 0, bytes([2, 1, 0xE8, 0x03])))
        ev = q.get_nowait()
        self.assertEqual((ev["key"], ev["long"], ev["ms"]), ("left", True, 1000))


# ---- daemon HTTP API with a fake worker ----------------------------------

class FakeWorker:
    def __init__(self, connected=True):
        self.connected = threading.Event()
        if connected:
            self.connected.set()
        self.last_error = "" if connected else "unplugged"
        self.info = {"mac": "AA:BB:CC:DD:EE:FF"}
        self.draws = []
        self.composite = Image.new("1", (rt.W, rt.H), 1)
        self.has_content = False
        self._lock = threading.Lock()
        self.subs = []

    def draw(self, img, mode=rt.MODE_AUTO, dither=True, x=0, y=0, w=rt.W, h=rt.H, grey=False):
        if not self.connected.is_set():
            raise daemon.NotConnected("unplugged")
        self.draws.append((img.size, mode, dither, x, y, w, h))
        self.grey_draws = getattr(self, "grey_draws", []) + [grey]
        return {"refresh": mode}

    def submit(self, fn, timeout=60):
        if not self.connected.is_set():
            raise daemon.NotConnected("unplugged")
        return fn(self)

    def status(self):
        return {"battery_mv": 3700}

    def in_sync(self, d):
        return True

    def screen_png(self):
        buf = io.BytesIO(); self.composite.save(buf, "PNG"); return buf.getvalue()

    def subscribe(self):
        import queue
        q = queue.Queue(); self.subs.append(q); return q

    def unsubscribe(self, q): pass

    def clear_composite(self):
        self.composite = Image.new("1", (rt.W, rt.H), 1)


def png_bytes(size=(100, 50), color=0):
    buf = io.BytesIO(); Image.new("L", size, color).save(buf, "PNG"); return buf.getvalue()


class DaemonApi(unittest.TestCase):
    def serve(self, worker):
        srv = ThreadingHTTPServer(("127.0.0.1", 0), daemon.make_handler(worker, renderer=None))
        threading.Thread(target=srv.serve_forever, daemon=True).start()
        self.addCleanup(srv.shutdown)
        return f"http://127.0.0.1:{srv.server_address[1]}"

    def call(self, url, data=None, ctype="application/json", headers=None):
        h = {"Content-Type": ctype, **(headers or {})}
        req = urllib.request.Request(url, data=data, headers=h, method="POST" if data is not None else "GET")
        try:
            with urllib.request.urlopen(req, timeout=5) as r:
                return r.status, r.read()
        except urllib.error.HTTPError as e:
            with e:
                return e.code, e.read()

    def test_screen_post_draws(self):
        w = FakeWorker(); base = self.serve(w)
        code, body = self.call(base + "/screen?mode=full&dither=0", png_bytes())
        self.assertEqual(code, 200, body)
        self.assertEqual(w.draws[0][1:3], (rt.MODE_FULL, False))

    def test_screen_region(self):
        w = FakeWorker(); base = self.serve(w)
        code, _ = self.call(base + "/screen?x=16&y=8&w=64&h=32", png_bytes((64, 32)))
        self.assertEqual(code, 200)
        self.assertEqual(w.draws[0][3:], (16, 8, 64, 32))

    def test_bad_inputs_are_400(self):
        base = self.serve(FakeWorker())
        self.assertEqual(self.call(base + "/screen", b"")[0], 400)
        self.assertEqual(self.call(base + "/screen", b"not an image")[0], 400)
        self.assertEqual(self.call(base + "/screen?mode=bogus", png_bytes())[0], 400)
        self.assertEqual(self.call(base + "/text", b"{}")[0], 400)

    def test_disconnected_is_503(self):
        base = self.serve(FakeWorker(connected=False))
        self.assertEqual(self.call(base + "/screen", png_bytes())[0], 503)
        code, body = self.call(base + "/status")
        self.assertEqual(code, 200)
        self.assertEqual(json.loads(body)["connected"], False)

    def test_text_and_screen_png(self):
        w = FakeWorker(); base = self.serve(w)
        self.assertEqual(self.call(base + "/text", json.dumps({"text": "hi"}).encode())[0], 200)
        code, body = self.call(base + "/screen.png")
        self.assertEqual(code, 200)
        self.assertEqual(Image.open(io.BytesIO(body)).size, (rt.W, rt.H))

    def test_cross_origin_post_refused(self):
        w = FakeWorker(); base = self.serve(w)
        code, _ = self.call(base + "/screen", png_bytes(), headers={"Origin": "https://evil.example"})
        self.assertEqual(code, 403)
        self.assertEqual(w.draws, [])

    def test_same_origin_post_allowed(self):
        base = self.serve(FakeWorker())
        self.assertEqual(self.call(base + "/screen", png_bytes(), headers={"Origin": base})[0], 200)

    def test_dns_rebinding_host_refused(self):
        base = self.serve(FakeWorker())
        self.assertEqual(self.call(base + "/screen.png", headers={"Host": "attacker.example:8787"})[0], 403)

    def test_html_rejects_non_http_urls(self):
        base = self.serve(FakeWorker())
        code, body = self.call(base + "/html", json.dumps({"url": "file:///etc/passwd"}).encode())
        self.assertEqual(code, 400)
        self.assertIn(b"http", body)

    def test_unknown_route_404(self):
        base = self.serve(FakeWorker())
        self.assertEqual(self.call(base + "/nope")[0], 404)


# ---- TRMNL bridge against a mock BYOS server -----------------------------

class MockByos:
    def __init__(self, register=True):
        self.register = register
        self.requests = []
        self.filename = "screen-1"
        self.image = None
        outer = self

        class H(BaseHTTPRequestHandler):
            def log_message(self, *a): pass

            def do_GET(self):
                outer.requests.append((self.path, {k.lower(): v for k, v in self.headers.items()}))
                if self.path == "/api/setup":
                    if outer.register:
                        return self._json(200, {"status": 200, "api_key": "k123", "friendly_id": "ABC"})
                    return self._json(404, {"status": 404, "message": "MAC not registered"})
                if self.path == "/api/display":
                    if self.headers.get("Access-Token") != "k123":
                        return self._json(401, {"status": 401})
                    return self._json(200, {"status": 0, "image_url": f"{outer.base}/img/{outer.filename}.png",
                                            "filename": outer.filename, "refresh_rate": 600})
                if self.path.startswith("/img/"):
                    body = outer.image or png_bytes((rt.W, rt.H))
                    self.send_response(200); self.send_header("Content-Length", str(len(body))); self.end_headers()
                    self.wfile.write(body)
                    return
                self._json(404, {})

            def _json(self, code, obj):
                body = json.dumps(obj).encode()
                self.send_response(code); self.send_header("Content-Length", str(len(body))); self.end_headers()
                self.wfile.write(body)

        self.srv = ThreadingHTTPServer(("127.0.0.1", 0), H)
        self.base = f"http://127.0.0.1:{self.srv.server_address[1]}"
        threading.Thread(target=self.srv.serve_forever, daemon=True).start()


class Bridge(unittest.TestCase):
    def make(self, server):
        self.addCleanup(server.srv.shutdown)
        tmp = Path(tempfile.mkdtemp()) / "trmnl.json"
        return trmnl_bridge.TrmnlBridge(server.base, FakeWorker(), state_file=tmp), tmp

    def test_grey_server_image_drawn_as_grey(self):
        server = MockByos()
        buf = io.BytesIO()
        grey_image().save(buf, "PNG")
        server.image = buf.getvalue()
        b, _ = self.make(server)
        b.setup()
        b.poll(900)
        self.assertEqual(b.worker.grey_draws, [True])
        setup_headers = next(h for p, h in server.requests if p == "/api/setup")
        self.assertEqual(setup_headers.get("model-id"), "seeed_e1001")
        self.assertFalse(b.worker.draws[0][2], "already-quantised image must not be dithered")

    def test_setup_then_display_draws_once_per_filename(self):
        server = MockByos()
        b, state = self.make(server)
        self.assertTrue(b.setup())
        self.assertEqual(json.loads(state.read_text())[server.base]["api_key"], "k123")
        self.assertEqual(oct(state.stat().st_mode & 0o777), "0o600")
        self.assertEqual(b.poll(900), 600)
        self.assertEqual(b.poll(600), 600)
        self.assertEqual(len(b.worker.draws), 1, "same filename must not redraw")
        server.filename = "screen-2"
        b.poll(600)
        self.assertEqual(len(b.worker.draws), 2)
        setup_headers = server.requests[0][1]
        self.assertEqual(setup_headers["id"], "AA:BB:CC:DD:EE:FF")
        self.assertEqual(setup_headers["model"], "reterminal_e1001")
        display_headers = server.requests[1][1]
        self.assertEqual(display_headers["battery-voltage"], "3.7")

    def test_unregistered_setup_fails_cleanly(self):
        b, _ = self.make(MockByos(register=False))
        self.assertFalse(b.setup())
        self.assertIsNone(b.api_key)

    def test_server_error_does_not_change_reported_refresh_rate(self):
        server = MockByos()
        b, _ = self.make(server)
        b.setup()
        b.poll(b.refresh_rate)
        self.assertEqual(b.refresh_rate, 600)
        b.api_key = "stale"           # 401 -> backoff of 1 s
        self.assertEqual(b.poll(b.refresh_rate), 1)
        self.assertEqual(b.refresh_rate, 600)

    def test_rejected_key_triggers_resetup(self):
        b, _ = self.make(MockByos())
        b.api_key = "stale"
        b.poll(900)
        self.assertIsNone(b.api_key)


if __name__ == "__main__":
    unittest.main()
