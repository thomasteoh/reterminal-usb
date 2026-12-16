#!/usr/bin/env python3
"""Hardware tests for firmware 0.5 (protocol 4) features.

Needs the device and exclusive use of the port (stop the daemon first).
Unlike hwtest.py these refresh the panel, reboot the board and (with
--sleep) put it into deep sleep, so the screen changes while they run.
Settings are restored at the end.

    hwtest_v4.py [--sleep]
"""
import argparse
import os
import struct
import sys
import time
import zlib

import reterminal as rt

results = []


def check(name, cond, detail=""):
    results.append(bool(cond))
    print(f"{'PASS' if cond else 'FAIL'}  {name}{'  ' + str(detail) if detail else ''}", flush=True)


def xor(a: bytes, b: bytes) -> bytes:
    return bytes(x ^ y for x, y in zip(a, b))


def wait_for(d, pred, timeout):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        s = d.status()
        if pred(s):
            return s
        time.sleep(0.5)
    return None


def test_xor(d):
    base = os.urandom(48000)
    d.draw_bits(base, mode=rt.MODE_NONE)
    new = bytearray(base)
    new[1000:1100] = os.urandom(100)
    delta = xor(base, new)
    r = d.draw_bits(delta, mode=rt.MODE_NONE, xor_crc=zlib.crc32(bytes(new)))
    check("xor full-frame delta applied", d.fb_crc() == zlib.crc32(bytes(new)), f"{r['bytes_sent']} bytes sent")
    # Region delta.
    region = os.urandom(10 * 20)
    old_region = b"".join(bytes(new[(100 + row) * 100 + 20:(100 + row) * 100 + 30]) for row in range(20))
    for row in range(20):
        new[(100 + row) * 100 + 20:(100 + row) * 100 + 30] = region[row * 10:(row + 1) * 10]
    d.draw_bits(xor(old_region, region), x=160, y=100, w=80, h=20, mode=rt.MODE_NONE,
                xor_crc=zlib.crc32(bytes(new)))
    check("xor region delta applied", d.fb_crc() == zlib.crc32(bytes(new)))
    # Wrong expectation: refused and undone.
    before = d.fb_crc()
    try:
        d.draw_bits(os.urandom(48000), mode=rt.MODE_NONE, xor_crc=0x12345678)
        check("stale xor refused", False)
    except rt.DeviceError as e:
        check("stale xor refused", e.code == rt.ST_STALE, e)
    check("stale xor left buffer unchanged", d.fb_crc() == before)
    d.draw_bits(bytes(48000), mode=rt.MODE_NONE)


def test_led_buzz(d):
    d.led(True, 50, 50, 3)
    d.melody([(1000, 30), (0, 20), (1500, 30)])
    check("melody and led pattern accepted", True)
    for name, payload in [("melody of 3 bytes", b"\x00\x01\x02"), ("melody of 65 notes", b"\x10\x00\x05\x00" * 65)]:
        try:
            d.request(rt.T_BUZZ, payload)
            check(f"{name} rejected", False)
        except rt.DeviceError as e:
            check(f"{name} rejected", e.code == 2)


def test_settings(d):
    before = d.settings()
    s = d.settings({"temp_offset": -1.25, "clock_full_every": 30})
    check("settings merge", s["temp_offset"] == -1.25 and s["clock_full_every"] == 30 and s["full_every"] == before["full_every"])
    for bad in ({"full_every": 0}, {"sleep": "sometimes"}, {"nope": 1}, {"trmnl_url": "https://x"}):
        try:
            d.settings(bad)
            check(f"bad setting {bad} rejected", False)
        except rt.DeviceError as e:
            check(f"bad setting {list(bad)[0]} rejected", e.code == 4, e.args[0].split("args ")[-1])
    hello = d.reset_board()
    check("reset via DTR/RTS", hello is not None and str(hello.get("fw", "")).startswith("0.5."))
    time.sleep(3)
    s = d.settings()
    check("settings persist across reset", s["temp_offset"] == -1.25 and s["clock_full_every"] == 30)
    st = d.status()
    check("status applies temp offset", st["temp_offset"] == -1.25)
    d.settings({"temp_offset": before["temp_offset"], "clock_full_every": before["clock_full_every"]})


def test_persistence(d):
    img = rt.to_bits(rt.test_pattern(), dither=True)
    d.draw_bits(img, mode=rt.MODE_FULL)
    print("      waiting 17 s for the frame to be saved")
    time.sleep(17)
    t = time.monotonic()
    d.reset_board()
    s = d.status()
    check("framebuffer restored from flash after reset", d.fb_crc() == zlib.crc32(img))
    check("no redraw at boot", s["frames_drawn"] == 0 and time.monotonic() - t < 3,
          f"{time.monotonic() - t:.1f} s to first status")


def test_ghost_and_power(d):
    d.set_config(full_every=3, offline_after_s=0)
    img = bytearray(rt.to_bits(rt.test_pattern(), dither=True))
    d.draw_bits(bytes(img), mode=rt.MODE_FULL)
    kinds = []
    for i in range(4):  # same cell, 4 partials: P P P F
        block = os.urandom(8 * 40)
        kinds.append(d.draw_bits(block, x=80, y=80, w=64, h=40)["refresh"])
    check("repeated partials in one cell force a full refresh", kinds == [2, 2, 2, 1], kinds)
    kinds = []
    for i in range(4):  # 4 partials in different cells: all partial
        block = os.urandom(8 * 40)
        kinds.append(d.draw_bits(block, x=160 + 160 * i, y=320, w=64, h=40)["refresh"])
    check("scattered partials stay partial", kinds == [2, 2, 2, 2], kinds)
    check("panel powered right after a partial", d.status()["panel_powered"])
    time.sleep(3.5)
    check("panel powered off after idle", not d.status()["panel_powered"])
    d.set_config(full_every=10, offline_after_s=0)


def test_offline(d):
    d.settings({"sleep": "never", "offline_source": "clock", "clock": True})
    d.set_config(10, 5, 660)
    img = rt.to_bits(rt.test_pattern())
    d.draw_bits(img, mode=rt.MODE_FULL)
    print("      staying quiet 7 s")
    d.events.clear()
    time.sleep(7)
    d.ping()  # the first frame after the banner gets ONLINE before its reply
    check("ONLINE sent when the host returns", any(f.type == rt.T_ONLINE for f in d.events))
    check("banner drawn into the framebuffer", d.fb_crc() != zlib.crc32(img))
    check("offline mode ended", not d.status()["offline"])
    d.set_config(10, 0, 660)


def test_sleep(d):
    """Deep sleep with USB attached: no replies while asleep, a reset wakes it,
    and a timer wake within a minute lets a pinging host claim it."""
    d.settings({"sleep": "always", "offline_source": "clock", "clock": True})
    d.set_config(10, 5, 660)
    time.sleep(8)
    try:
        d.ping()
        check("device asleep (no reply)", False)
    except rt.DeviceError:
        check("device asleep (no reply)", True)
    t = time.monotonic()
    claimed = False
    while time.monotonic() - t < 75:
        try:
            d.request(rt.T_PING, timeout=0.3)
            claimed = True
            break
        except rt.DeviceError:
            pass
    check("timer wake lets the host claim it", claimed, f"after {time.monotonic() - t:.0f} s")
    info = d.info()
    check("woke from deep sleep", info.get("wake") == "timer", info.get("wake"))
    d.set_config(10, 5, 660)
    time.sleep(8)
    hello = d.reset_board()
    check("reset wakes it from deep sleep", hello is not None)
    time.sleep(1)
    d.set_config(10, 0, 660)
    d.settings({"sleep": "battery"})


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--sleep", action="store_true", help="also test deep sleep (about 2 minutes)")
    args = ap.parse_args()
    d = rt.Device(timeout=10)
    d.open()
    time.sleep(0.2)
    if int(d.info().get("proto", 0)) < 4:
        sys.exit("needs firmware with protocol 4")
    saved = d.settings()
    try:
        test_xor(d)
        test_led_buzz(d)
        test_settings(d)
        test_persistence(d)
        test_ghost_and_power(d)
        test_offline(d)
        if args.sleep:
            test_sleep(d)
    finally:
        try:
            d.settings({k: saved[k] for k in ("sleep", "offline_source", "clock", "temp_offset")})
            d.set_config(saved["full_every"], saved["offline_after_s"], saved["utc_offset_min"])
        except rt.DeviceError as e:
            print("warning: could not restore settings:", e)
    print(f"\n{sum(results)}/{len(results)} passed")
    return 0 if all(results) else 1


if __name__ == "__main__":
    sys.exit(main())
