# reTerminal E1001 USB display

Custom firmware that turns a Seeed reTerminal E1001 into a USB-driven e-paper
display. The Mac renders; the device draws and reports buttons and sensors.

```
firmware/   PlatformIO project (ESP32-S3, Arduino, GxEPD2)
host/       Python client library + CLI (reterminal.py), link stress test
backup/     Verified full-flash backup of the stock SenseCraft firmware
PROTOCOL.md Wire format
```

## Setup

```bash
cd host && /opt/homebrew/bin/python3.12 -m venv .venv && .venv/bin/pip install pyserial pillow
```

Flash firmware (device on `/dev/cu.usbserial-*`):

```bash
cd firmware && pio run -t upload
```

## CLI

```bash
cd host
.venv/bin/python reterminal.py info
.venv/bin/python reterminal.py status          # temp, humidity, battery, RTC
.venv/bin/python reterminal.py draw photo.jpg  # scaled, dithered, sent
.venv/bin/python reterminal.py text "Hello\nworld" --size 80
.venv/bin/python reterminal.py test            # test pattern
.venv/bin/python reterminal.py events          # stream button presses
.venv/bin/python reterminal.py led on|off
.venv/bin/python reterminal.py buzz 2700 100
.venv/bin/python reterminal.py settime         # set RTC from the Mac clock
```

## Measured performance (1 Mbaud)

| Operation | Time |
|---|---|
| Full-screen refresh (test pattern, 16 KB compressed) | 2.5 s end to end |
| Partial update, 240x64 region (~900 bytes) | 0.95 s end to end |
| Raw 48 KB frame transfer + decode, no refresh | 0.92 s |
| Ping round trip | 3 ms |

## Link notes (macOS + CH340C)

- 1,000,000 baud is the reliable rate. 921600 garbles; 2,000,000 loses
  device-to-host bytes in the macOS driver.
- Open the port with DTR/RTS asserted (the client does). Deasserting them
  resets the board through the auto-reset circuit.
- Each CLI call opens the port; that no longer resets the board, so the
  screen keeps its contents between commands.

## Restore stock firmware

See `backup/README.md`.
