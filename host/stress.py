"""Link reliability test: STATUS replies (device->host) and raw 48 KB uploads (host->device)."""
import os, sys, time
from reterminal import Device, MODE_NONE
baud = int(sys.argv[1]) if len(sys.argv) > 1 else 1000000
d = Device(baud=baud, timeout=5); d.open(); time.sleep(0.2)
ok = 0
for _ in range(40):
    try: d.status(); ok += 1
    except Exception: d._buf.clear()
print(f"status  {ok}/40")
ok = 0; t = time.monotonic()
for _ in range(10):
    try: d.draw_bits(os.urandom(48000), mode=MODE_NONE, compress=False); ok += 1
    except Exception: d._buf.clear(); time.sleep(1.2)
print(f"upload  {ok}/10  avg {(time.monotonic()-t)/10*1000:.0f} ms per 48 KB")
try: s = d.status(); print("device crc_errors", s["crc_errors"])
except Exception as e: print("final status failed", e)
