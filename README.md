# reTerminal E1001 USB display

Custom firmware that turns a Seeed reTerminal E1001 into a USB-driven e-paper
display. The Mac renders; the device draws and reports buttons and sensors.
When the Mac goes away the device carries on by itself (clock, SD slideshow,
or a Wi-Fi TRMNL client) and deep-sleeps on battery.

```
firmware/   PlatformIO project (ESP32-S3, Arduino, own UC8179 panel driver)
            src/: main (commands), link (framing), display (panel, refresh
            policy, saved frame), offline (clock, SD, Wi-Fi, sleep),
            buttons, hw (sensors, RTC, battery, LED, buzzer), settings (NVS)
host/       Python client (reterminal.py), daemon + HTTP API (daemon.py),
            TRMNL bridge (trmnl_bridge.py), page rotation (pages.py),
            MQTT / Home Assistant (mqtt_bridge.py), launchd scripts, tests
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
| `POST /led` | `{"on"}`, or `{"on":true,"on_ms","off_ms","count"}` to blink | |
| `POST /buzz` | `{"hz","ms"}`, `{"melody":"chime"}` or `{"notes":[[hz,ms],...]}` | Melodies: chime, alert, error, success |
| `POST /refresh`, `/clear` | `{"mode"}` | |
| `GET /settings`, `POST /settings` | JSON object | Device settings (see PROTOCOL.md). Wi-Fi and TRMNL keys only from this Mac |
| `GET /metrics` | | Prometheus metrics from the cached status (refreshed every 60 s) and draw counters |

`mode` is `auto` (partial, with a full refresh when ghosting is due), `full`, `partial` or `none`.

Draws are cheap when little changes. With firmware 0.5 the daemon knows what
the device holds (it checks the framebuffer CRC after connecting): an
unchanged screen is skipped, a 1bpp draw is cut down to the box that changed,
and the data goes as an XOR delta against the device's buffer. A small change
on a full screen sends a few hundred bytes. If the device's buffer turns out
different, it refuses the delta and the daemon sends a plain draw.

Events include every button gesture: `{"type":"button","key":"green","kind":"short"}`,
kinds `short`, `long`, `double`, `hold`, `repeat`, and `combo` (key like
`green+left`). Events arrive during refreshes, not after them. The daemon also
publishes `status` events every 60 s.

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

## Pages, MQTT, metrics

```bash
.venv/bin/python daemon.py --pages pages.json                      # rotate pages; left/green page through
RETERMINAL_MQTT_PASSWORD=... .venv/bin/python daemon.py --mqtt mqtt://user@broker.local
```

`pages.json` format is in `host/pages.py`: URLs, HTML, images or text, each
with its own interval, grey and mode. The file is re-read when it changes.
`--pages` and `--trmnl` both drive the screen, so they cannot be combined.

`--mqtt` publishes state (temperature, humidity, battery, USB power, offline)
and button presses under `reterminal/<mac>/`, with Home Assistant discovery
for sensors and device triggers, and takes commands on
`reterminal/<mac>/cmd/{text,url,buzz,led}`. Needs `pip install paho-mqtt`.

`GET /metrics` serves Prometheus metrics.

## Standalone (offline) mode

The daemon sets `offline_after_s` to 60, and the device stores it. When the
host has been quiet that long, or the device boots with no host, it shows one
of these, in order of preference (`offline_source` = `auto`):

1. **Wi-Fi**: polls the TRMNL/BYOS server itself. Run the daemon with
   `--trmnl` once (it gives the device the server URL and API key), then set
   the Wi-Fi network: `.venv/bin/python reterminal.py wifi` (prompts for the
   network name and password). The server URL must be `http://`.
2. **SD card**: pictures in `/slides` on a FAT32 microSD card. Convert a folder with
   `.venv/bin/python reterminal.py slides ~/Pictures/frame /Volumes/SD/slides`.
3. **Clock**: a strip along the bottom with when the host went away, the
   time, temperature, humidity and, on battery, the charge, updated each minute.

On battery (`sleep` = `battery`, the default) the device deep-sleeps between
updates with the panel unpowered, and wakes on its timer or any key. When the
Mac comes back the daemon wakes it with a reset and restores its screen.
Other settings (`reterminal.py settings` lists them; PROTOCOL.md explains
them): `temp_offset`, `sd_log_s` (sensor log to the card), `clock`,
`slide_s`, `full_every`, and so on.

```bash
.venv/bin/python reterminal.py settings                       # read
.venv/bin/python reterminal.py settings temp_offset=-1.5 sleep=always
```

`settings` and `wifi` go through the daemon if it is running.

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
`/api/display` on the server's refresh rate. A short, long or double press
fetches the next screen. With firmware 0.5 it also gives the device the
server URL and API key for its Wi-Fi fallback (`--no-device-trmnl` to opt out). The API key is stored in `~/.config/reterminal-usb/trmnl.json` (mode
600). On the server, enable auto-join or add the device by MAC.

The bridge also sends `Model-Id: seeed_e1001`, which LaraPaper uses at
auto-join to pick its 2-bit E1001 model. Set the device's palette to `gray-4`
in LaraPaper for 4-level grey screens; 2-bit images are drawn as grey, 1-bit
ones as before. Tested against a mock server and a live LaraPaper.

## CLI

For quick tests without the daemon (stop the daemon first: one process owns the port).

```bash
cd host
.venv/bin/python reterminal.py info | status | ping | test | clear | settime | events | reset
.venv/bin/python reterminal.py draw photo.jpg [--full|--partial] [--no-dither] [--grey]
.venv/bin/python reterminal.py text "Hello\nworld" --size 80
.venv/bin/python reterminal.py led on|off|blink [--on-ms 200 --off-ms 800 --count 3]
.venv/bin/python reterminal.py buzz 2700 100
.venv/bin/python reterminal.py melody chime          # or "880:100,0:50,1320:200"
.venv/bin/python reterminal.py settings [KEY=VALUE ...]
.venv/bin/python reterminal.py wifi
.venv/bin/python reterminal.py slides SRC_DIR DEST_DIR
```

## Tests

```bash
cd host && .venv/bin/python -m unittest discover -s tests   # no hardware needed
.venv/bin/python stress.py                                  # link soak test, needs the device
.venv/bin/python hwtest.py                                  # parser error paths + pixel readback, needs the device
.venv/bin/python hwtest_v4.py [--sleep]                     # firmware 0.5 features; refreshes and reboots the device
.venv/bin/python waveform.py [--pause]                      # refresh time per built-in waveform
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
| XOR delta for a 100-byte change on a full 1bpp frame | 851 bytes sent (16 KB before) |
| Boot with a saved frame to first STATUS reply | 0.4 s, no refresh |
| Deep sleep: timer wake to host claiming the device | within one minute (wakes on the minute) |

Partial refresh time is the UC8179 controller busy with its OTP fast-partial
waveform (GxEPD2 quotes 450 ms; this panel takes ~930 ms). `waveform.py`
measured every built-in waveform at 27 °C: forced 110 (the driver's choice
for partials) and above take 933 ms, 100 takes 2.2 s and 90 takes 1.6 s; for
full refreshes 90 (the driver's "fast") takes 2.15 s and the full-range
waveform (controller sensor, used below 10 °C) 4.4 s. So the defaults are
already the fastest; going faster needs custom LUTs, which trade speed for
ghosting and need someone watching the panel. After the panel's high voltage
has been switched off (`panel_idle_ms`, 3 s), the next partial takes ~150 ms
longer.

## Link notes (macOS + CH340C)

- 1,000,000 baud is the reliable rate. 921600 garbles; 2,000,000 loses
  device-to-host bytes in the macOS driver.
- Open the port with DTR/RTS asserted (the client does). Deasserting them
  resets the board through the auto-reset circuit.
- Each CLI call opens the port; that no longer resets the board, so the
  screen keeps its contents between commands.

## Restore stock firmware

See `backup/README.md`.
