#!/usr/bin/env python3
"""Hardware robustness test: error paths and recovery of the firmware's parser.

Needs the device and exclusive use of the port (stop the daemon first).
Does not refresh the panel (all draws use mode "none").
"""
import os
import struct
import sys
import time
import zlib

import reterminal as rt

results = []


def check(name, cond, detail=""):
    results.append(cond)
    print(f"{'PASS' if cond else 'FAIL'}  {name}{'  ' + detail if detail else ''}")


def raw_frame(type_, seq, payload=b"", corrupt=False):
    head = struct.pack("<BBI", type_, seq, len(payload))
    crc = zlib.crc32(payload, zlib.crc32(head)) ^ (1 if corrupt else 0)
    return b"\xA5\x5A" + head + payload + struct.pack("<I", crc)


def ack_for(d, seq, timeout=3):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        f = d.read_frame(0.2)
        if f and f.seq == seq and f.type == rt.T_ACK:
            return f
    return None


def alive(d):
    try:
        d.ping()
        return True
    except rt.DeviceError:
        return False


def main():
    d = rt.Device(timeout=5)
    d.open()
    time.sleep(0.2)
    d.info()  # learns whether the firmware takes zlib draws
    try:
        return run(d)
    finally:
        # The tests leave random pixels in the (never displayed) framebuffer;
        # blank it so a later full refresh does not show them.
        try:
            d.draw_bits(bytes(48000), mode=rt.MODE_NONE)
        except rt.DeviceError as e:
            print(f"warning: could not blank framebuffer: {e}")


def run(d):
    base = d.status()

    d.ser.write(raw_frame(rt.T_PING, 201, corrupt=True))
    f = ack_for(d, 201)
    check("bad CRC is NAKed", f is not None and f.payload[:1] == bytes([1]))
    check("crc_errors counted", d.status()["crc_errors"] == base["crc_errors"] + 1)

    d.ser.write(raw_frame(rt.T_DRAW, 202, b"\x00" * 30)[:20])  # truncated mid-payload
    time.sleep(1.3)  # firmware drops a half frame after 1 s of silence
    check("recovers after truncated frame", alive(d))

    d.ser.write(os.urandom(4096).replace(b"\xA5\x5A", b"\x00\x00"))
    time.sleep(1.3)
    check("survives 4 KB of random garbage", alive(d))

    d.ser.write(b"\xA5\x5A" + struct.pack("<BBI", rt.T_DRAW, 203, 10_000_000))
    f = ack_for(d, 203)
    check("oversized length refused", f is not None and f.payload[:1] == bytes([2]), f and f.text[1:])
    check("alive after oversized length", alive(d))

    for name, args in [("x not multiple of 8", (4, 0, 8, 8)), ("region past right edge", (792, 0, 16, 8)),
                       ("region past bottom", (0, 476, 8, 8)), ("zero width", (0, 0, 0, 8))]:
        x, y, w, h = args
        payload = struct.pack("<HHHHBB", x, y, w, h, rt.MODE_NONE, 0) + b"\x00" * (((w + 7) // 8) * h)
        d.ser.write(raw_frame(rt.T_DRAW, 204, payload))
        f = ack_for(d, 204)
        check(f"bad region rejected: {name}", f is not None and f.payload[:1] == bytes([4]))

    payload = struct.pack("<HHHHBB", 0, 0, 800, 480, rt.MODE_NONE, rt.FLAG_PACKBITS) + b"\x05\x01\x02"
    d.ser.write(raw_frame(rt.T_DRAW, 205, payload))
    f = ack_for(d, 205)
    check("short PackBits data rejected", f is not None and f.payload[:1] == bytes([5]))

    # zlib draws (protocol 5): truncated or wrong-size streams are refused.
    if d.zlib_ok:
        z = zlib.compress(bytes(48000))
        for name, data in (("truncated", z[:-6]), ("wrong size", zlib.compress(bytes(47999))), ("garbage", b"\x78\x9c" + os.urandom(64))):
            payload = struct.pack("<HHHHBB", 0, 0, 800, 480, rt.MODE_NONE, rt.FLAG_ZLIB) + data
            d.ser.write(raw_frame(rt.T_DRAW, 209, payload))
            f = ack_for(d, 209)
            check(f"bad zlib data rejected: {name}", f is not None and f.payload[:1] == bytes([5]))
        payload = struct.pack("<HHHHBB", 0, 0, 800, 480, rt.MODE_NONE, rt.FLAG_ZLIB | rt.FLAG_PACKBITS) + z
        d.ser.write(raw_frame(rt.T_DRAW, 210, payload))
        f = ack_for(d, 210)
        check("zlib with PackBits rejected", f is not None and f.payload[:1] == bytes([4]))

    payload = struct.pack("<HHHHBB", 0, 0, 16, 2, rt.MODE_NONE, 0) + b"\x00" * 3
    d.ser.write(raw_frame(rt.T_DRAW, 206, payload))
    f = ack_for(d, 206)
    check("wrong raw pixel size rejected", f is not None and f.payload[:1] == bytes([2]))

    d.ser.write(raw_frame(0x7E, 207))
    f = ack_for(d, 207)
    check("unknown command NAKed", f is not None and f.payload[:1] == bytes([3]))

    d.ser.write(raw_frame(rt.T_LED, 208))  # missing payload
    f = ack_for(d, 208)
    check("short LED payload rejected", f is not None and f.payload[:1] == bytes([2]))

    # Framebuffer readback: the device canvas must equal what we sent.
    img = os.urandom(48000)
    d.draw_bits(img, mode=rt.MODE_NONE)
    check("framebuffer matches full frame", d.fb_crc() == zlib.crc32(img))
    if d.zlib_ok:
        img = bytes(48000 - 4800) + os.urandom(4800)  # compressible, so zlib is chosen
        r = d.draw_bits(img, mode=rt.MODE_NONE)
        check("framebuffer matches zlib frame", d.fb_crc() == zlib.crc32(img), f"{r['bytes_sent']} bytes sent")

    # Partial-byte region: a w=12 region must not touch pixels 12-15.
    fb = bytearray(img)
    d.draw_bits(b"\x00" * (2 * 4), x=80, y=10, w=12, h=4, mode=rt.MODE_NONE)
    for row in range(10, 14):
        i = row * 100 + 10
        fb[i] = 0x00
        fb[i + 1] &= 0x0F  # only the top 4 bits belong to the region
    check("unaligned width keeps neighbouring pixels", d.fb_crc() == zlib.crc32(bytes(fb)))

    # Region inside the frame lands at the right offset.
    d.draw_bits(b"\xff" * (3 * 2), x=400, y=200, w=24, h=2, mode=rt.MODE_NONE)
    for row in (200, 201):
        fb[row * 100 + 50: row * 100 + 53] = b"\xff\xff\xff"
    check("region offset correct", d.fb_crc() == zlib.crc32(bytes(fb)))

    heap0 = d.status()["free_heap"]
    t = time.monotonic()
    for _ in range(50):
        d.draw_bits(os.urandom(6000), x=0, y=0, w=800, h=60, mode=rt.MODE_NONE)
    heap1 = d.status()["free_heap"]
    check("heap stable over 50 draws", abs(heap1 - heap0) < 2048, f"{heap0} -> {heap1}")
    print(f"      50 x 6 KB draws in {time.monotonic() - t:.1f} s")

    s = d.status()
    check("no reboot during test", s["uptime_ms"] > base["uptime_ms"], f"uptime {s['uptime_ms']} ms")
    print(f"\n{sum(results)}/{len(results)} passed")
    return 0 if all(results) else 1


if __name__ == "__main__":
    sys.exit(main())
