"""Tests for the protocol 4 host features (no hardware needed)."""
import json
import queue
import struct
import sys
import tempfile
import threading
import unittest
import urllib.request
import zlib
from http.server import ThreadingHTTPServer
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from PIL import Image, ImageDraw  # noqa: E402

import daemon  # noqa: E402
import mqtt_bridge  # noqa: E402
import pages  # noqa: E402
import reterminal as rt  # noqa: E402
import trmnl_bridge  # noqa: E402
from test_host import FakeSerial, FakeWorker, frame, unpackbits  # noqa: E402


class FirmwareSim(FakeSerial):
    """FakeSerial that applies draws like firmware 0.5: regions, PackBits,
    grey, and XOR deltas checked against a CRC of the result."""

    def __init__(self, fb=None, grey_active=False):
        super().__init__(fb=bytearray(fb or bytes(48000)))
        self.grey = bytearray(b"\xff" * 96000)
        self.grey_active = grey_active
        self.draw_log = []

    def write(self, data):
        type_, seq, length = struct.unpack_from("<BBI", data, 2)
        payload = bytes(data[8:8 + length])
        if type_ == rt.T_STATUS:
            self.out += data
            self.inbox += frame(rt.T_STATUS_R, seq, json.dumps({"grey_active": self.grey_active}).encode())
            return
        if type_ != rt.T_DRAW:
            return super().write(data)
        self.out += data
        x, y, w, h, mode, flags = struct.unpack_from("<HHHHBB", payload)
        off, want = 10, None
        if flags & rt.FLAG_XOR:
            (want,) = struct.unpack_from("<I", payload, 10)
            off = 14
        grey = bool(flags & rt.FLAG_GREY2)
        need = 96000 if grey else ((w + 7) // 8) * h
        bits = payload[off:]
        if flags & rt.FLAG_PACKBITS:
            bits = unpackbits(bits, need)
        self.draw_log.append({"region": (x, y, w, h), "flags": flags, "bytes": len(payload) - off})
        if grey:
            old = bytes(self.grey)
            if flags & rt.FLAG_XOR:
                self.grey[:] = bytes(a ^ b for a, b in zip(self.grey, bits))
                if zlib.crc32(self.grey) != want:
                    self.grey[:] = old
                    self.inbox += frame(rt.T_ACK, seq, bytes([rt.ST_STALE]) + b"stale")
                    return
            else:
                self.grey[:] = bits
            self.grey_active = True
        else:
            old = bytes(self.fb)
            stride = (w + 7) // 8
            for row in range(h):
                for i in range(stride):
                    j = (y + row) * 100 + x // 8 + i
                    b = bits[row * stride + i]
                    self.fb[j] = self.fb[j] ^ b if flags & rt.FLAG_XOR else b
            if flags & rt.FLAG_XOR and zlib.crc32(self.fb) != want:
                self.fb[:] = old
                self.inbox += frame(rt.T_ACK, seq, bytes([rt.ST_STALE]) + b"stale")
                return
            if (x, y, w, h) == (0, 0, 800, 480):
                self.grey_active = False
        self.inbox += frame(rt.T_ACK, seq, b'\x00{"refresh":2,"ms":5}')


def sim_device(**kw):
    d = rt.Device.__new__(rt.Device)
    rt.Device.__init__(d, port="fake", timeout=1)
    d.ser = FirmwareSim(**kw)
    return d


def worker_for(dev, proto=4):
    w = daemon.DeviceWorker(None, 1000000, state_file=None)
    w.info = {"proto": proto, "mac": "AA:BB:CC:DD:EE:FF"}
    w.dev = dev
    w.submit = lambda fn, timeout=60: fn(w.dev)
    return w


def noisy(outline=None):
    """Random 1bpp background: plain data does not compress, so a sparse
    change (a rectangle outline) is cheaper as an XOR delta."""
    import random
    rnd = random.Random(7)
    img = Image.frombytes("L", (rt.W, rt.H), bytes(rnd.choice((0, 255)) for _ in range(rt.W * rt.H)))
    if outline:
        ImageDraw.Draw(img).rectangle(outline, outline=0, width=1)
        ImageDraw.Draw(img).rectangle([outline[0] + 1, outline[1] + 1, outline[2] - 1, outline[3] - 1],
                                      outline=255, width=1)
    return img


def picture(box=None):
    img = Image.new("L", (rt.W, rt.H), 255)
    d = ImageDraw.Draw(img)
    d.rectangle([40, 40, 300, 200], fill=0)
    if box:
        d.rectangle(box, fill=0)
    return img


class Buttons(unittest.TestCase):
    def test_decode_kinds(self):
        self.assertEqual(rt.decode_button(bytes([0, 0, 50, 0])),
                         {"key": "green", "kind": "short", "long": False, "ms": 50})
        self.assertEqual(rt.decode_button(bytes([2, 2, 80, 0]))["kind"], "double")
        self.assertTrue(rt.decode_button(bytes([1, 1, 0xE8, 3]))["long"])
        combo = rt.decode_button(bytes([0b101, 5, 0, 1]))
        self.assertEqual((combo["key"], combo["keys"], combo["kind"]), ("green+left", ["green", "left"], "combo"))

    def test_button_callback_fires_mid_request(self):
        d = sim_device()
        got = []
        d.on_event = got.append
        d.ser.extra = frame(rt.T_EVENT_BUTTON, 0, bytes([1, 0, 40, 0]))
        d.ping()
        self.assertEqual(len(got), 1)
        self.assertFalse(d.events)

    def test_worker_publishes_kind(self):
        w = worker_for(sim_device())
        q = w.subscribe()
        w._on_button_frame(rt.Frame(rt.T_EVENT_BUTTON, 0, bytes([2, 3, 0xE8, 3])))
        ev = q.get_nowait()
        self.assertEqual((ev["type"], ev["key"], ev["kind"]), ("button", "left", "hold"))


class Notes(unittest.TestCase):
    def test_parse(self):
        self.assertEqual(rt.parse_notes("440:100,0:50"), [(440, 100), (0, 50)])
        self.assertEqual(rt.parse_notes("chime"), rt.MELODIES["chime"])
        with self.assertRaises(ValueError):
            rt.parse_notes("440")

    def test_melody_payload(self):
        d = sim_device()
        d.melody([(440, 100), (0, 50)])
        type_, _, length = struct.unpack_from("<BBI", d.ser.out, 2)
        self.assertEqual((type_, d.ser.out[8:8 + length]), (rt.T_BUZZ, struct.pack("<HHHH", 440, 100, 0, 50)))

    def test_led_pattern_payload(self):
        d = sim_device()
        d.led(True, 100, 200, 3)
        self.assertEqual(bytes(d.ser.out[8:15]), b"\x01" + struct.pack("<HHH", 100, 200, 3))


class Drawing(unittest.TestCase):
    def synced_worker(self, img=None):
        """Worker and device that both hold img (1bpp)."""
        img = img or picture()
        dev = sim_device(fb=rt.to_bits(img, dither=False))
        w = worker_for(dev)
        w.composite = img.convert("1", dither=Image.Dither.NONE).convert("L")
        w.has_content, w.fb_trusted, w.device_grey = True, True, False
        return w, dev

    def test_unchanged_screen_is_skipped(self):
        w, dev = self.synced_worker()
        r = w.draw(picture(), dither=False)
        self.assertTrue(r["skipped"])
        self.assertEqual(dev.ser.draw_log, [])

    def test_untrusted_buffer_is_not_skipped(self):
        w, dev = self.synced_worker()
        w.fb_trusted = False
        w.draw(picture(), dither=False)
        self.assertEqual(len(dev.ser.draw_log), 1)

    def test_full_mode_is_never_skipped(self):
        w, dev = self.synced_worker()
        w.draw(picture(), mode=rt.MODE_FULL, dither=False)
        self.assertEqual(dev.ser.draw_log[0]["region"], (0, 0, 800, 480))

    def test_change_sent_as_xor_of_changed_box(self):
        w, dev = self.synced_worker(noisy())
        new = noisy(outline=(403, 300, 450, 330))
        r = w.draw(new, dither=False)
        x, y, rw, rh = dev.ser.draw_log[0]["region"]
        self.assertEqual(x % 8, 0)
        self.assertTrue(x <= 403 and x + rw >= 451 and y >= 300 and y + rh <= 331, (x, y, rw, rh))
        self.assertTrue(dev.ser.draw_log[0]["flags"] & rt.FLAG_XOR)
        self.assertTrue(r["xor"])
        self.assertEqual(bytes(dev.ser.fb), rt.to_bits(new, dither=False))
        self.assertEqual(w.stats["xor"], 1)

    def test_stale_device_falls_back_to_plain_draw(self):
        w, dev = self.synced_worker(noisy())
        dev.ser.fb[5000] ^= 0xFF  # device differs from what we think
        new = noisy(outline=(0, 400, 799, 479))
        w.draw(new, dither=False)
        self.assertEqual(len(dev.ser.draw_log), 2)
        self.assertFalse(dev.ser.draw_log[1]["flags"] & rt.FLAG_XOR)
        self.assertEqual(w.stats["stale"], 1)
        self.assertFalse(w.fb_trusted)  # a region draw cannot vouch for the rest

    def test_full_screen_plain_draw_restores_trust(self):
        w, dev = self.synced_worker()
        w.fb_trusted = False
        w.draw(picture(box=(0, 0, 10, 10)), dither=False)
        self.assertTrue(w.fb_trusted)
        self.assertFalse(w.device_grey)

    def test_unrelated_picture_goes_plain(self):
        w, dev = self.synced_worker()
        import random
        rnd = random.Random(1)
        noise = Image.frombytes("L", (rt.W, rt.H), bytes(rnd.choice((0, 255)) for _ in range(rt.W * rt.H)))
        w.draw(noise, dither=False)
        self.assertFalse(dev.ser.draw_log[0]["flags"] & rt.FLAG_XOR)
        self.assertEqual(bytes(dev.ser.fb), rt.to_bits(noise, dither=False))

    def test_old_firmware_gets_plain_draws(self):
        w, dev = self.synced_worker()
        w.info["proto"] = 3
        w.draw(picture(box=(400, 300, 450, 330)), dither=False)
        self.assertFalse(dev.ser.draw_log[0]["flags"] & rt.FLAG_XOR)

    def test_grey_change_sent_as_xor(self):
        base = Image.new("L", (rt.W, rt.H), 255)
        base.paste(85, (0, 0, 400, 480))
        dev = sim_device(grey_active=True)
        dev.ser.grey[:] = rt.to_grey2(base, dither=False)
        w = worker_for(dev)
        w.composite = rt.quantize_grey(base, dither=False)
        w.has_content, w.fb_trusted, w.device_grey = True, True, True
        new = base.copy()
        new.paste(170, (500, 100, 600, 200))
        r = w.draw(new, dither=False, grey=True)
        self.assertTrue(r["xor"])
        self.assertEqual(dev.ser.draw_log[0]["flags"] & (rt.FLAG_GREY2 | rt.FLAG_XOR), rt.FLAG_GREY2 | rt.FLAG_XOR)
        self.assertLess(dev.ser.draw_log[0]["bytes"], 3000)
        self.assertEqual(bytes(dev.ser.grey), rt.to_grey2(new, dither=False))

    def test_restore_skipped_when_device_in_sync(self):
        w, dev = self.synced_worker()
        w.fb_trusted = False
        w._restore()
        self.assertEqual(dev.ser.draw_log, [])
        self.assertTrue(w.fb_trusted)

    def test_restore_draws_when_device_differs(self):
        w, dev = self.synced_worker()
        dev.ser.fb[0] ^= 1
        w._restore()
        self.assertEqual(len(dev.ser.draw_log), 1)

    def test_connect_wakes_sleeping_device_with_reset(self):
        class Sleepy:
            def __init__(self, *a, **kw):
                self.hello, self.events, self.on_event = None, __import__("collections").deque(), None
                self.resets = 0
            def open(self): pass
            def close(self): pass
            def info(self): raise rt.DeviceError("timeout waiting for reply to 0x02")
            def reset_board(self):
                self.resets += 1
                return {"fw": "0.5.0", "proto": 4, "mac": "AA"}
            def status(self): return {"grey_active": False}
            def set_time(self): pass
            def set_config(self, *a): pass
        w = daemon.DeviceWorker("fake", 1000000, state_file=None)
        orig = daemon.rt.Device
        daemon.rt.Device = Sleepy
        try:
            w._connect()
        finally:
            daemon.rt.Device = orig
        self.assertEqual((w.info["fw"], w.dev.resets, w.device_grey), ("0.5.0", 1, False))


class Metrics(unittest.TestCase):
    def test_render(self):
        w = FakeWorker()
        w.status_cache = {"temp_c": 21.5, "battery_mv": 4100, "usb_power": True, "offline": False}
        w.stats = {"draws": 3, "skipped": 1, "xor": 2, "stale": 0, "bytes_sent": 900}
        text = daemon.render_metrics(w)
        self.assertIn("reterminal_temperature_celsius 21.5", text)
        self.assertIn("reterminal_battery_volts 4.1", text)
        self.assertIn("reterminal_usb_power 1", text)
        self.assertIn("reterminal_daemon_xor_total 2", text)
        self.assertIn("# TYPE reterminal_daemon_draws_total counter", text)


class SettingsWorker(FakeWorker):
    def __init__(self):
        super().__init__()
        self.applied = []
        self.melodies, self.leds = [], []
        self.stats = {"draws": 0, "skipped": 0, "xor": 0, "stale": 0, "bytes_sent": 0}
        self.status_cache = {}

    def settings(self, changes=None):
        if changes:
            self.applied.append(changes)
        return {"full_every": 10, **(changes or {})}

    def melody(self, notes): self.melodies.append(notes)
    def led(self, *a): self.leds.append(a)


class Api(unittest.TestCase):
    def serve(self, worker, loopback=True):
        handler = daemon.make_handler(worker, renderer=None)
        if not loopback:
            handler._from_loopback = lambda self: False
        srv = ThreadingHTTPServer(("127.0.0.1", 0), handler)
        threading.Thread(target=srv.serve_forever, daemon=True).start()
        self.addCleanup(srv.shutdown)
        self.addCleanup(srv.server_close)
        return f"http://127.0.0.1:{srv.server_address[1]}"

    def call(self, url, body=None):
        data = json.dumps(body).encode() if body is not None else None
        req = urllib.request.Request(url, data=data, method="POST" if data else "GET",
                                     headers={"Content-Type": "application/json"})
        try:
            with urllib.request.urlopen(req, timeout=5) as r:
                return r.status, json.loads(r.read())
        except urllib.error.HTTPError as e:
            with e:
                return e.code, json.loads(e.read())

    def test_settings_get_and_post(self):
        w = SettingsWorker(); base = self.serve(w)
        self.assertEqual(self.call(base + "/settings")[0], 200)
        code, body = self.call(base + "/settings", {"temp_offset": -1})
        self.assertEqual((code, body["temp_offset"]), (200, -1))

    def test_secret_settings_need_loopback(self):
        w = SettingsWorker(); base = self.serve(w, loopback=False)
        code, body = self.call(base + "/settings", {"wifi_pass": "x", "clock": True})
        self.assertEqual(code, 403)
        self.assertIn("wifi_pass", body["error"])
        self.assertEqual(w.applied, [])
        self.assertEqual(self.call(base + "/settings", {"clock": True})[0], 200)

    def test_secret_settings_from_loopback(self):
        w = SettingsWorker(); base = self.serve(w)
        self.assertEqual(self.call(base + "/settings", {"trmnl_url": "http://x"})[0], 200)

    def test_buzz_melody_and_validation(self):
        w = SettingsWorker(); base = self.serve(w)
        self.assertEqual(self.call(base + "/buzz", {"melody": "chime"})[0], 200)
        self.assertEqual(self.call(base + "/buzz", {"notes": [[440, 100]]})[0], 200)
        self.assertEqual(self.call(base + "/buzz", {"notes": [[440, 99999]]})[0], 400)
        self.assertEqual(self.call(base + "/buzz", {"notes": "nope"})[0], 400)
        self.assertEqual(w.melodies, [rt.MELODIES["chime"], [(440, 100)]])

    def test_led_pattern(self):
        w = SettingsWorker(); base = self.serve(w)
        self.assertEqual(self.call(base + "/led", {"on": True, "on_ms": 100, "count": 2})[0], 200)
        self.assertEqual(w.leds, [(True, 100, 0, 2)])
        self.assertEqual(self.call(base + "/led", {"on": True, "on_ms": -1})[0], 400)

    def test_metrics_endpoint(self):
        w = SettingsWorker(); base = self.serve(w)
        with urllib.request.urlopen(base + "/metrics", timeout=5) as r:
            self.assertIn(b"reterminal_connected 1", r.read())


class BridgeV4(unittest.TestCase):
    class Worker(SettingsWorker):
        connections = 1
        def supports_v4(self): return True

    def test_hold_and_repeat_do_not_wake(self):
        b = trmnl_bridge.TrmnlBridge("http://x", self.Worker(), state_file=Path(tempfile.mkdtemp()) / "s.json")
        q = queue.Queue()
        for kind in ("hold", "repeat", "short"):
            q.put({"type": "button", "key": "green", "kind": kind})
        t = threading.Thread(target=b._on_button, args=(q,), daemon=True)
        t.start()
        self.assertTrue(b.wake.wait(2))
        b.stop.set()

    def test_hold_alone_does_not_wake(self):
        b = trmnl_bridge.TrmnlBridge("http://x", self.Worker(), state_file=Path(tempfile.mkdtemp()) / "s.json")
        q = queue.Queue()
        q.put({"type": "button", "key": "green", "kind": "hold"})
        threading.Thread(target=b._on_button, args=(q,), daemon=True).start()
        self.assertFalse(b.wake.wait(0.3))
        b.stop.set()

    def test_provision_once_per_connection(self):
        w = self.Worker()
        b = trmnl_bridge.TrmnlBridge("http://srv:4567", w, state_file=Path(tempfile.mkdtemp()) / "s.json")
        b.api_key = "secret"
        b.provision()
        b.provision()
        self.assertEqual(w.applied, [{"trmnl_url": "http://srv:4567", "trmnl_key": "secret"}])
        w.connections = 2  # reconnect: check again; device already has it
        w.settings = lambda changes=None: (w.applied.append(changes) if changes else None) or {
            "trmnl_url": "http://srv:4567", "trmnl_key_crc": f"{zlib.crc32(b'secret'):08x}"}
        b.provision()
        self.assertEqual(len(w.applied), 1)

    def test_no_provision_for_https_or_when_disabled(self):
        w = self.Worker()
        b = trmnl_bridge.TrmnlBridge("https://srv", w, state_file=Path(tempfile.mkdtemp()) / "s.json")
        b.api_key = "k"
        b.provision()
        b2 = trmnl_bridge.TrmnlBridge("http://srv", w, state_file=Path(tempfile.mkdtemp()) / "s.json",
                                      provision_device=False)
        b2.api_key = "k"
        b2.provision()
        self.assertEqual(w.applied, [])


class Pages(unittest.TestCase):
    def write(self, cfg):
        f = Path(tempfile.mkdtemp()) / "pages.json"
        f.write_text(json.dumps(cfg))
        return f

    def test_validation(self):
        for bad in ({}, {"pages": []}, {"pages": [{"url": "a", "text": "b"}]}, {"pages": [{"text": "a", "mode": "x"}]}):
            with self.assertRaises(ValueError):
                pages.load_pages(self.write(bad))

    def test_failing_page_is_reported_not_raised(self):
        w = FakeWorker()
        r = pages.PageRotator(self.write({"pages": [{"image": "/nonexistent.png"}, {"text": "hi"}]}), w, None)
        self.assertFalse(r.show(0))
        self.assertTrue(r.show(1))
        self.assertEqual(len(w.draws), 1)

    def test_buttons_step(self):
        r = pages.PageRotator(self.write({"pages": [{"text": "a"}]}), FakeWorker(), None)
        q = queue.Queue()
        threading.Thread(target=r._on_button, args=(q,), daemon=True).start()
        q.put({"type": "button", "key": "left", "kind": "short"})
        self.assertTrue(r.wake.wait(2))
        self.assertEqual(r._step, -1)
        r.wake.clear()
        q.put({"type": "button", "key": "green", "kind": "repeat"})  # ignored
        q.put({"type": "button", "key": "middle", "kind": "short"})
        self.assertTrue(r.wake.wait(2))
        self.assertEqual(r._step, 0)


class Mqtt(unittest.TestCase):
    class Client:
        def __init__(self): self.published = []
        def publish(self, topic, payload, retain=False): self.published.append((topic, payload, retain))

    def test_discovery(self):
        msgs = mqtt_bridge.discovery_messages("aabb", "reterminal/aabb", {"fw": "0.5.0"})
        topics = [t for t, _ in msgs]
        self.assertIn("homeassistant/sensor/reterminal_aabb/temperature/config", topics)
        self.assertIn("homeassistant/binary_sensor/reterminal_aabb/usb_power/config", topics)
        triggers = [p for t, p in msgs if "device_automation" in t]
        self.assertEqual(len(triggers), 9)
        self.assertEqual(triggers[0]["payload"], "green_short")

    def test_state_and_events(self):
        b = mqtt_bridge.MqttBridge("mqtt://broker", FakeWorker(), None)
        b.client, b.base = self.Client(), "reterminal/aabb"
        b.on_event({"type": "button", "key": "left", "kind": "double"})
        b.on_event({"type": "button", "key": "left", "kind": "repeat"})  # not published
        b.on_event({"type": "status", "status": {"temp_c": 20.0, "battery_pct": 80, "usb_power": True}})
        self.assertEqual(b.client.published[0][:2], ("reterminal/aabb/button", "left_double"))
        state = json.loads(b.client.published[1][1])
        self.assertEqual((state["temperature"], state["battery"], state["usb_power"]), (20.0, 80, "ON"))
        self.assertEqual(len(b.client.published), 2)

    def test_commands(self):
        w = SettingsWorker()
        b = mqtt_bridge.MqttBridge("mqtt://broker", w, None)
        b.handle_command("text", "hello")
        b.handle_command("buzz", "alert")
        b.handle_command("led", "blink")
        self.assertEqual(len(w.draws), 1)
        self.assertEqual(w.melodies, [rt.MELODIES["alert"]])
        self.assertEqual(w.leds, [(True, 200, 800)])
        with self.assertRaises(ValueError):
            b.handle_command("url", "file:///etc/passwd")

    def test_rejects_tls_url(self):
        with self.assertRaises(ValueError):
            mqtt_bridge.MqttBridge("mqtts://broker", FakeWorker(), None)


if __name__ == "__main__":
    unittest.main()
