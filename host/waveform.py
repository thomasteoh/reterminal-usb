#!/usr/bin/env python3
"""Measure refresh times for the panel's built-in waveforms.

The UC8179 picks a waveform from its OTP by temperature; forcing the
temperature register selects a different one. The driver forces 110 for
partials and 90 for full refreshes ("fast"); -1 uses the controller's own
sensor (the slow full-range waveform, needed when cold). Faster waveforms
ghost more, which only your eyes can judge, so use --pause to look at each.

Needs the device and exclusive use of the port (stop the daemon first).
Restores the settings afterwards.

    waveform.py [--partial 110,100,90,120,127] [--full 90,-1,70,100] [--pause]

Apply a choice with: reterminal.py settings partial_temp=N full_temp=N
"""
import argparse
import os
import time

import reterminal as rt


def ints(s):
    return [int(v) for v in s.split(",") if v]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--partial", type=ints, default=[110, 100, 90, 120, 127])
    ap.add_argument("--full", type=ints, default=[90, -1, 70, 100])
    ap.add_argument("--repeats", type=int, default=3)
    ap.add_argument("--pause", action="store_true", help="wait for Enter after each setting")
    args = ap.parse_args()
    d = rt.Device(timeout=15)
    d.open()
    time.sleep(0.2)
    saved = d.settings()
    print(f"temperature {d.status()['temp_c']} C")
    try:
        d.draw_image(rt.test_pattern(), mode=rt.MODE_FULL)
        d.settings({"adaptive": False, "full_every": 1000})
        print("\npartial refresh (240x96 region)")
        for t in args.partial:
            d.settings({"partial_temp": t})
            times = []
            for i in range(args.repeats):
                r = d.draw_bits(os.urandom(30 * 96), x=280, y=300, w=240, h=96, mode=rt.MODE_PARTIAL)
                times.append(r["refresh_ms"])
            print(f"  partial_temp={t:4d}: {min(times):5d} ms (runs {times})", flush=True)
            if args.pause:
                input("    look at the region for ghosting, then Enter ")
        print("\nfull refresh")
        for t in args.full:
            d.settings({"full_temp": t})
            r = d.draw_image(rt.test_pattern(), mode=rt.MODE_FULL)
            print(f"  full_temp={t:4d}: {r['refresh_ms']:5d} ms", flush=True)
            if args.pause:
                input("    look at the screen, then Enter ")
    finally:
        d.settings({k: saved[k] for k in ("partial_temp", "full_temp", "adaptive", "full_every")})
        d.set_config(saved["full_every"], saved["offline_after_s"], saved["utc_offset_min"])
        d.draw_image(rt.test_pattern(), mode=rt.MODE_FULL)


if __name__ == "__main__":
    main()
