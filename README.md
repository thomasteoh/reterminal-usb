# reTerminal E1001 USB display

Custom firmware that turns a Seeed reTerminal E1001 into a USB-driven e-paper
display. The Mac renders; the device draws and reports buttons and sensors.

```
firmware/   PlatformIO project (ESP32-S3, Arduino, GxEPD2_4G)
host/       Python client (reterminal.py), daemon + HTTP API (daemon.py),
            TRMNL bridge (trmnl_bridge.py), launchd scripts, tests
backup/     Verified full-flash backup of the stock SenseCraft firmware
PROTOCOL.md Wire format
```

## Setup

```bash
cd host && /opt/homebrew/bin/python3.12 -m venv .venv && .venv/bin/pip install -r requirements.txt
.venv/bin/python -m playwright install chromium-headless-shell   # only for HTML widgets
```

Flash firmware (device on `/dev/cu.usbserial-*`):

```bash
cd firmware && pio run -t upload
```

## Daemon and HTTP API

The daemon holds the serial port, keeps the device's clock and config set,
sends a heartbeat, and restores the last screen after a reboot, a daemon
restart, or the offline banner.

```bash
cd host && .venv/bin/python daemon.py            # http://127.0.0.1:8787
host/launchd/install.sh                          # run at login (uninstall.sh to remove)
```

| Method and path | Body | Does |
|---|---|---|
| `GET /` | | Preview page: current screen, status, live events |
| `GET /status`, `GET /info` | | Device status (sensors, battery, counters) and info. `in_sync`: device framebuffer CRC equals the daemon's copy (`null` until something is drawn) |
| `GET /screen.png` | | What the daemon believes is on the panel |
| `GET /events` | | Server-Sent Events: `button`, `connected`, `disconnected`, `rebooted` |
| `POST /screen?mode=&dither=&grey=&x=&y=&w=&h=` | image bytes | Scale, dither and draw (full screen or a region; `x` multiple of 8). `grey=1`: 4 grey levels, full screen only |
| `POST /text` | `{"text", "size", "mode"}` | Centered text |
| `POST /html` | `{"html"}` or `{"url"}`, `wait_ms`, `mode`, `grey` | Render with headless Chromium at 800x480, then draw |
| `POST /led`, `/buzz`, `/refresh`, `/clear` | `{"on"}`, `{"hz","ms"}`, `{"mode"}` | |

`mode` is `auto` (partial, with a full refresh every 10), `full`, `partial` or `none`.

The API has no authentication. It listens on 127.0.0.1 only and refuses
requests whose `Host` or `Origin` names another site, so web pages open in
your browser cannot drive the display (CSRF, DNS rebinding). `/html` accepts
only `http(s)` URLs. `--bind 0.0.0.0` exposes the display and `/screen.png` to
your whole network; add `--allow-host <name>` for each hostname clients use.

```bash
curl -X POST localhost:8787/screen --data-binary @photo.jpg
curl -X POST localhost:8787/html -d '{"url":"http://localhost:3000/dashboard"}'
curl -N localhost:8787/events
```

## LaraPaper server (local container)

```bash
server/larapaper.sh up        # first run creates config, volumes and the container
server/larapaper.sh status | logs | down | update
server/larapaper.sh login-on    # start at login (login-off to remove)
```

Runs `ghcr.io/usetrmnl/larapaper` in Apple's `container` runtime
(`brew install container`), published on port 4567 on all interfaces. The
APP_KEY and APP_URL live in `~/.config/reterminal-usb/larapaper.env` (mode
600); data is in the `larapaper-db` and `larapaper-images` volumes. The
script chowns new volumes to UID 82, because Apple's runtime creates them
root-owned and LaraPaper runs as www-data.

## TRMNL / BYOS bridge

```bash
.venv/bin/python daemon.py --trmnl http://192.168.20.186:4567
```

The daemon acts as a TRMNL device (model `reterminal_e1001`, the E1001's own
MAC) for a BYOS server such as LaraPaper or Terminus: `/api/setup`, then
`/api/display` on the server's refresh rate. Any button press fetches the next
screen. The API key is stored in `~/.config/reterminal-usb/trmnl.json` (mode
600). On the server, enable auto-join or add the device by MAC.

The bridge also sends `Model-Id: seeed_e1001`, which LaraPaper uses at
auto-join to pick its 2-bit E1001 model. Set the device's palette to `gray-4`
in LaraPaper for 4-level grey screens; 2-bit images are drawn as grey, 1-bit
ones as before. Tested against a mock server and a live LaraPaper.

## CLI

For quick tests without the daemon (stop the daemon first: one process owns the port).

```bash
cd host
.venv/bin/python reterminal.py info | status | ping | test | clear | settime | events
.venv/bin/python reterminal.py draw photo.jpg [--full|--partial] [--no-dither] [--grey]
.venv/bin/python reterminal.py text "Hello\nworld" --size 80
.venv/bin/python reterminal.py led on|off
.venv/bin/python reterminal.py buzz 2700 100
```

## Tests

```bash
cd host && .venv/bin/python -m unittest discover -s tests   # no hardware needed
.venv/bin/python stress.py                                  # link soak test, needs the device
.venv/bin/python hwtest.py                                  # parser error paths + pixel readback, needs the device
```

## Measured performance (1 Mbaud)

| Operation | Time |
|---|---|
| Full-screen refresh (test pattern, 16 KB compressed) | 2.3 s panel + ~0.2 s transfer |
| Full-screen 4-level grey | 3.35 s panel + ~0.1-0.5 s transfer |
| Partial update, 240x64 region | 0.93 s, all of it the panel's partial waveform |
| Copy a frame into the device framebuffer | 2 ms |
| Raw (incompressible) 48 KB frame transfer | 0.55 s |
| Ping round trip | 3 ms |
| HTML widget via daemon (render + partial refresh) | 1.5 s device time |

Partial refresh time is the UC8179 controller busy with its OTP fast-partial
waveform (GxEPD2 quotes 450 ms; this panel takes ~930 ms). Shortening it means
custom LUTs, which trade speed for ghosting; not attempted. Full refreshes
are ~0.35 s slower than with plain GxEPD2 (1.95 s): GxEPD2_4G, needed for
grey, re-initialises the controller before each one.

## Link notes (macOS + CH340C)

- 1,000,000 baud is the reliable rate. 921600 garbles; 2,000,000 loses
  device-to-host bytes in the macOS driver.
- Open the port with DTR/RTS asserted (the client does). Deasserting them
  resets the board through the auto-reset circuit.
- Each CLI call opens the port; that no longer resets the board, so the
  screen keeps its contents between commands.

## Restore stock firmware

See `backup/README.md`.
